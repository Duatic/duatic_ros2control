/*
 * Copyright 2026 Duatic AG
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 * disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 * following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 * products derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#pragma once

#include <algorithm>
#include <cassert>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include <duatic_hardware_interface_plugin_base/data_registry.hpp>
#include <duatic_hardware_interface_plugin_base/hardware_interface_plugin.hpp>
#include <duatic_hardware_interface_plugin_base/plugin_interfaces.hpp>

namespace duatic::hardware_interface_plugins
{

/**
 * Loads every installed HardwareInterfacePlugin in its constructor and calls them from the HWI, in ascending authority
 * (equal ones by name). A plugin that cannot be loaded is skipped with a warning, one that fails to initialize fails
 * the HWI. read() and write() neither allocate nor throw
 */
class HardwareInterfacePluginManager
{
public:
  // The system, logger and registry are kept by reference and must outlive the manager. package: the one that
  // exports the plugins (pluginlib_export_plugin_description_file), base_class: their base_class_type
  HardwareInterfacePluginManager(hardware_interface::SystemInterface& system, const rclcpp::Logger& logger,
                                 const DataRegistry& registry, const std::string& package,
                                 const std::string& base_class)
    : system_(system), logger_(logger), registry_(registry)
  {
    // Every declared plugin that can be loaded
    try {
      loader_ = std::make_unique<pluginlib::ClassLoader<HardwareInterfacePlugin>>(package, base_class);
      std::vector<std::string> names = loader_->getDeclaredClasses();
      std::sort(names.begin(), names.end());
      for (const std::string& name : names) {
        try {
          plugins_.push_back(loader_->createUniqueInstance(name));
          plugins_.back()->name = name;
        } catch (const std::exception& error) {
          RCLCPP_WARN(logger_, "Skipping the hardware interface plugin '%s', it cannot be loaded: %s", name.c_str(),
                      error.what());
        }
      }
    } catch (const std::exception& error) {
      RCLCPP_WARN(logger_, "Cannot look for hardware interface plugins: %s", error.what());
    }

    // FIFO within an authority: the order of the names
    std::stable_sort(plugins_.begin(), plugins_.end(),
                     [](const PluginPtr& a, const PluginPtr& b) { return a->authority() < b->authority(); });

    std::string loaded;
    for (const PluginPtr& plugin : plugins_) {
      loaded += (loaded.empty() ? "" : ", ") + plugin->name;
    }
    RCLCPP_INFO(logger_, "Hardware interface plugins: %s", loaded.empty() ? "none" : loaded.c_str());
  }
  HardwareInterfacePluginManager(const HardwareInterfacePluginManager&) = delete;
  HardwareInterfacePluginManager& operator=(const HardwareInterfacePluginManager&) = delete;

  ~HardwareInterfacePluginManager()
  {
    // The plugins before their loader (it unloads their libraries)
    plugins_.clear();
  }

  // The interfaces of all plugins
  std::vector<hardware_interface::InterfaceDescription> state_descriptions()
  {
    std::vector<hardware_interface::InterfaceDescription> descriptions;
    for (const PluginPtr& plugin : plugins_) {
      auto added = plugin->export_state_interface_descriptions();
      descriptions.insert(descriptions.end(), std::make_move_iterator(added.begin()),
                          std::make_move_iterator(added.end()));
    }
    return descriptions;
  }
  std::vector<hardware_interface::InterfaceDescription> command_descriptions()
  {
    std::vector<hardware_interface::InterfaceDescription> descriptions;
    for (const PluginPtr& plugin : plugins_) {
      auto added = plugin->export_command_interface_descriptions();
      descriptions.insert(descriptions.end(), std::make_move_iterator(added.begin()),
                          std::make_move_iterator(added.end()));
    }
    return descriptions;
  }

  // The calls of the HWI, passed on to all plugins. False on a failure (logged)
  bool on_init(const rclcpp::Clock::SharedPtr& clock)
  {
    for (const PluginPtr& plugin : plugins_) {
      if (plugin->on_init(PluginInitParams{ system_.get_hardware_info(), logger_, clock, registry_ }) !=
          HardwareInterfacePlugin::CallbackReturn::SUCCESS) {
        RCLCPP_FATAL(logger_, "The hardware interface plugin '%s' failed to initialize", plugin->name.c_str());
        return false;
      }
    }
    return true;
  }
  bool on_configure(const rclcpp_lifecycle::State& previous_state)
  {
    for (const PluginPtr& plugin : plugins_) {
      // Only the handles of what the plugin exported
      PluginInterfaces own;
      for (const auto& description : plugin->export_state_interface_descriptions()) {
        own.add_state(description.get_interface_name(), system_.get_state_interface_handle(description.get_name()));
      }
      for (const auto& description : plugin->export_command_interface_descriptions()) {
        own.add_command(description.get_interface_name(), system_.get_command_interface_handle(description.get_name()));
      }
      if (plugin->on_configure(previous_state, own) != HardwareInterfacePlugin::CallbackReturn::SUCCESS) {
        return false;
      }
    }
    return true;
  }
  bool on_activate(const rclcpp_lifecycle::State& previous_state)
  {
    return std::all_of(plugins_.begin(), plugins_.end(), [&previous_state](const PluginPtr& plugin) {
      return plugin->on_activate(previous_state) == HardwareInterfacePlugin::CallbackReturn::SUCCESS;
    });
  }
  bool on_deactivate(const rclcpp_lifecycle::State& previous_state)
  {
    bool ok = true;
    for (const PluginPtr& plugin : plugins_) {
      ok = plugin->on_deactivate(previous_state) == HardwareInterfacePlugin::CallbackReturn::SUCCESS && ok;
    }
    return ok;
  }

  // The worst result of all plugins (ERROR, DEACTIVATE, OK); all of them run
  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period)
  {
    assert(registry_.unchanged());
    hardware_interface::return_type combined = hardware_interface::return_type::OK;
    for (const PluginPtr& plugin : plugins_) {
      combined = worse(combined, plugin->read(time, period));
    }
    return combined;
  }
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period)
  {
    assert(registry_.unchanged());
    hardware_interface::return_type combined = hardware_interface::return_type::OK;
    for (const PluginPtr& plugin : plugins_) {
      combined = worse(combined, plugin->write(time, period));
    }
    return combined;
  }

private:
  using PluginPtr = pluginlib::UniquePtr<HardwareInterfacePlugin>;

  static hardware_interface::return_type worse(hardware_interface::return_type a, hardware_interface::return_type b)
  {
    using hardware_interface::return_type;
    if (a == return_type::ERROR || b == return_type::ERROR) {
      return return_type::ERROR;
    }
    return a == return_type::DEACTIVATE || b == return_type::DEACTIVATE ? return_type::DEACTIVATE : return_type::OK;
  }

  hardware_interface::SystemInterface& system_;
  const rclcpp::Logger& logger_;
  const DataRegistry& registry_;
  // The loader has to outlive the plugins that it created
  std::unique_ptr<pluginlib::ClassLoader<HardwareInterfacePlugin>> loader_;
  std::vector<PluginPtr> plugins_;
};

}  // namespace duatic::hardware_interface_plugins
