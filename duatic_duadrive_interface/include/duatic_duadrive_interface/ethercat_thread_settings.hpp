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

#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>

#include "duatic_duadrive_interface/string_utils.hpp"

namespace duatic::duadrive_interface
{

/**
 * @brief Real-time settings of the EtherCAT thread that a hardware component can give
 */
struct EthercatThreadSettings
{
  // CPU the thread is pinned to, -1 to leave it unpinned
  std::optional<int> cpu;
  // real-time priority of the thread, 1 to 99
  std::optional<int> priority;
};

/**
 * @brief Read the optional parameters ethercat_thread_cpu and ethercat_thread_priority of a hardware component
 * @return The settings that are given, or nothing if one is not a whole number or is out of range
 */
[[nodiscard]] inline std::optional<EthercatThreadSettings> parse_ethercat_thread_settings(
    const std::unordered_map<std::string, std::string>& hardware_parameters, const rclcpp::Logger& logger)
{
  EthercatThreadSettings settings;
  try {
    if (const auto cpu = hardware_parameters.find("ethercat_thread_cpu"); cpu != hardware_parameters.end()) {
      settings.cpu = utils::str_to_int(cpu->second);
    }
    if (const auto priority = hardware_parameters.find("ethercat_thread_priority");
        priority != hardware_parameters.end()) {
      settings.priority = utils::str_to_int(priority->second);
    }
  } catch (const std::invalid_argument& error) {
    RCLCPP_FATAL_STREAM(logger,
                        "ethercat_thread_cpu and ethercat_thread_priority must be whole numbers: " << error.what());
    return std::nullopt;
  }
  if (settings.cpu && *settings.cpu < -1) {
    RCLCPP_FATAL_STREAM(
        logger, "ethercat_thread_cpu must be a CPU number, or -1 to leave the thread unpinned, got: " << *settings.cpu);
    return std::nullopt;
  }
  if (settings.priority && (*settings.priority < 1 || *settings.priority > 99)) {
    RCLCPP_FATAL_STREAM(logger, "ethercat_thread_priority must be between 1 and 99, got: " << *settings.priority);
    return std::nullopt;
  }
  if (settings.cpu) {
    RCLCPP_INFO_STREAM(logger, "EtherCAT thread CPU from the hardware parameters: " << *settings.cpu);
  }
  if (settings.priority) {
    RCLCPP_INFO_STREAM(logger, "EtherCAT thread priority from the hardware parameters: " << *settings.priority);
  }
  return settings;
}

}  // namespace duatic::duadrive_interface
