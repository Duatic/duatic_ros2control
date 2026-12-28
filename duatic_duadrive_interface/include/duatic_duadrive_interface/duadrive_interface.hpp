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
 * products derived from this software without  hardware_interface::CallbackReturn activate();t specific prior written
 * permission.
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

// System
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <thread>

// ros2_control hardware_interface
#include <rclcpp/rclcpp.hpp>
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"

// sdk
#include <duatic_duadrive_sdk/v1/duadrive.hpp>

#include "duatic_duadrive_interface/ethercat_bus_singleton.hpp"
#include "duatic_duadrive_interface/travel_range.hpp"
#include "duatic_duadrive_interface/duadrive_utils.hpp"
#include "duatic_duadrive_interface/duadrive_interface_base.hpp"

namespace duatic::duadrive_interface
{

/**
 * @brief the DuaDriveInterface class intends to make a single Duatic DuaDrive easier to use within ros2control hardware
 * interfaces
 *
 * It manages internally a single instance of the SDK drive object.
 * The ethercat bus is always handled asynchronously in the background
 */
class DuaDriveInterface : public DuaDriveInterfaceBase
{
public:
  explicit DuaDriveInterface(rclcpp::Logger logger);
  virtual ~DuaDriveInterface();
  using UniquePtr = std::unique_ptr<DuaDriveInterface>;
  /**
   * @brief perform initialization of the duadrive interface component
   */
  hardware_interface::CallbackReturn init(const DuaDriveInterfaceParameters& params) final;
  /**
   * @brief perform the activation procedure of this drive component
   * @note this will perform a read internally trying to obtain the current position values
   */
  hardware_interface::CallbackReturn activate() final;
  /**
   * @brief perform the configuration procedure of this drive component
   * This will simply attach the drive representation to the ethercat bus
   */
  hardware_interface::CallbackReturn configure() final;
  /**
   * @brief perform the deactivation procedure of this drive component
   * This will try to put the drive into freeze mode
   */
  hardware_interface::CallbackReturn deactivate() final;
  /**
   * @brief perform a single read on the drive component
   */
  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) final;
  /**
   * @brief perform a single write on the drive component
   */
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) final;
  /**
   * @brief reset the brake release status and the motor travel seen so far
   */
  void reset_brake_released() final;
  /**
   * @brief write the brake target state recorded by write() to the drive
   * @return true if a write was attempted, which blocks the caller for one SDO round-trip
   */
  bool write_pending_brake_target() final;

private:
  EthercatBusSingleton::Handle ecat_bus_handle_;
  std::shared_ptr<duadrive_sdk::v1::DuaDrive> drive_;

  std::optional<duadrive_sdk::v1::Statusword> last_status_word_;
  duadrive_sdk::v1::BrakeState current_brake_state_{ duadrive_sdk::v1::BrakeState::Engaged };
  TravelRange motor_travel_;

  float configured_gear_ratio_{ 0.0 };
  int current_target_brake_state{ 0 };
  // Brake target waiting for write_pending_brake_target(), the latest command wins
  std::optional<duadrive_sdk::v1::BrakeState> pending_brake_target_;

  // Gets called when the bus startup has been finished but before going into the RT loop
  void on_bus_startup_finished();
};
}  // namespace duatic::duadrive_interface
