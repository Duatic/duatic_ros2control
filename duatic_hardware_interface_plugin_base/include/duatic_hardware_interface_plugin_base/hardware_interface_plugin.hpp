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

#include <string>
#include <vector>

#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

#include <duatic_hardware_interface_plugin_base/data_registry.hpp>
#include <duatic_hardware_interface_plugin_base/plugin_interfaces.hpp>

namespace duatic::hardware_interface_plugins
{

// What on_init() gets. The struct is only valid during the call, what it refers to until the plugin is destroyed
struct PluginInitParams
{
  const hardware_interface::HardwareInfo& hardware_info;
  rclcpp::Logger logger;
  rclcpp::Clock::SharedPtr clock;
  const DataRegistry& registry;  // bind the views that the plugin needs here
};

/**
 * The base class of the plugins that a hardware interface loads (see HardwareInterfacePluginManager), called at the end
 * of the HWI's own on_*, read() and write(). A plugin adds its own interfaces, gets only their handles in
 * on_configure() and binds the data it needs from the DataRegistry in on_init(). All calls come from one thread; read()
 * and write() run in the real-time loop and neither allocate nor throw
 */
class HardwareInterfacePlugin
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  virtual ~HardwareInterfacePlugin() = default;

  // The pluginlib class name, set by the manager
  std::string name;

  // Plugins run in ascending authority (equal ones by name): the highest has the last word on the commands
  virtual int authority() const
  {
    return 0;
  }

  // The first call. A plugin that does not apply to the robot returns SUCCESS and does nothing
  virtual CallbackReturn on_init(const PluginInitParams& params) = 0;

  // The interfaces it adds (always the same ones), like export_unlisted_*_interface_descriptions() of a hardware
  // interface
  virtual std::vector<hardware_interface::InterfaceDescription> export_state_interface_descriptions()
  {
    return {};
  }
  virtual std::vector<hardware_interface::InterfaceDescription> export_command_interface_descriptions()
  {
    return {};
  }

  // The interfaces exist now: keep their handles
  virtual CallbackReturn on_configure(const rclcpp_lifecycle::State& /*previous_state*/,
                                      const PluginInterfaces& /*interfaces*/)
  {
    return CallbackReturn::SUCCESS;
  }
  // After the initial read of the activation
  virtual CallbackReturn on_activate(const rclcpp_lifecycle::State& /*previous_state*/)
  {
    return CallbackReturn::SUCCESS;
  }
  virtual CallbackReturn on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/)
  {
    return CallbackReturn::SUCCESS;
  }

  // At the end of the HWI's read()
  virtual hardware_interface::return_type read(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/)
  {
    return hardware_interface::return_type::OK;
  }
  // In the HWI's write(), after the command limits and before the translation to the drives
  virtual hardware_interface::return_type write(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/)
  {
    return hardware_interface::return_type::OK;
  }
};

}  // namespace duatic::hardware_interface_plugins
