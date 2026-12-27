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

#include <map>
#include <string>
#include <utility>

#include <hardware_interface/handle.hpp>

namespace duatic::hardware_interface_plugins
{

/**
 * The handles of the interfaces that a plugin exported, by short name (e.g. "collision_state"): the only interfaces it
 * can reach. Only valid during on_configure(); the plugin keeps the handles
 */
class PluginInterfaces
{
public:
  void add_state(const std::string& name, hardware_interface::StateInterface::SharedPtr handle)
  {
    states_[name] = std::move(handle);
  }
  void add_command(const std::string& name, hardware_interface::CommandInterface::SharedPtr handle)
  {
    commands_[name] = std::move(handle);
  }

  // Null if the plugin did not export an interface of this name
  hardware_interface::StateInterface::SharedPtr state(const std::string& name) const
  {
    const auto handle = states_.find(name);
    return handle == states_.end() ? nullptr : handle->second;
  }
  hardware_interface::CommandInterface::SharedPtr command(const std::string& name) const
  {
    const auto handle = commands_.find(name);
    return handle == commands_.end() ? nullptr : handle->second;
  }

private:
  std::map<std::string, hardware_interface::StateInterface::SharedPtr> states_;
  std::map<std::string, hardware_interface::CommandInterface::SharedPtr> commands_;
};

}  // namespace duatic::hardware_interface_plugins
