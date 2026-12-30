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
#include <unordered_map>

// ros2_control hardware_interface
#include <rclcpp/rclcpp.hpp>
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"

// sdk

#include "duatic_duadrive_interface/duadrive_utils.hpp"
#include <duatic_duadrive_sdk/v1/duadrive.hpp>

namespace duatic::duadrive_interface
{
// Factor by which we extend the HW limits so that what an application uses as limit is a bit scaled for the drives
constexpr double hw_limits_gain = 1.01;  // default scale = 1%

struct DuaDriveInterfaceParameters
{
  std::string ethercat_bus;
  std::string joint_name;
  std::string drive_parameter_file_path;
  int device_address;
  bool has_brake{ true };
  // motor travel in [rad] that an engaged brake pin still allows
  double brake_clearance{};
  double maximum_joint_effort{};
  double maximum_joint_velocity{};
  // interval after which we assume there is a communication issue
  std::chrono::milliseconds communication_timeout{ 100 };
  // CPU the EtherCAT thread is pinned to, -1 to leave it unpinned; unset for the first isolated CPU
  std::optional<int> ethercat_thread_cpu{};
  // real-time priority of the EtherCAT thread; unset for the default of the EtherCAT master
  std::optional<int> ethercat_thread_priority{};
};
struct DuaDriveInterfaceInfo
{
  std::string drive_name;
  std::string drive_model;
  std::string drive_build_tag;
};
struct DuaDriveInterfaceState
{
  // This is the current state read from the drive
  double joint_position{};
  double joint_velocity{};
  double joint_acceleration{};
  double joint_torque{};

  double current_q{};
  double current_d{};
  double current_coil_A{};
  double current_coil_B{};
  double current_coil_C{};

  double voltage_coil_A{};
  double voltage_coil_B{};
  double voltage_coil_C{};

  double power_active{};
  double power_reactive{};

  double temperature_system{};
  double temperature_coil_A{};
  double temperature_coil_B{};
  double temperature_coil_C{};
  double bus_voltage{};
  // 1.0 once motor motion proved the brake pin is out, 0.0 otherwise
  double brake_released{};

  // These 2 fields are not exported to the outside but are just intended to be used within the coupled kinematics
  // hardware interface
  duadrive_sdk::v1::FSMState current_drive_state{};
  duadrive_sdk::v1::ControlMode current_drive_mode{};

  // This is what the drive tells us (as feedback) what we commanded
  double joint_position_commanded{};
  double joint_velocity_commanded{};
  double joint_acceleration_commanded{};
  double joint_torque_commanded{};
  double joint_freeze_mode_commanded{};
  double current_q_commanded{};
};
struct DuaDriveInterfaceCommands
{
  // This is what we shall command the drive
  double joint_position{};
  double joint_velocity{};
  double joint_acceleration{};
  double joint_torque{};
  bool joint_freeze_mode{ true };  // NOTE this is the only interface that we do not directly expose
  double p_gain{};
  double i_gain{};
  double d_gain{};

  int target_brake_state{ 0 };  // 0 engaged, 1 excite, 2 hold
};

class DuaDriveInterfaceBase
{
public:
  explicit DuaDriveInterfaceBase(rclcpp::Logger logger);
  virtual ~DuaDriveInterfaceBase();

  // As it is inherently unsafe to copy this class delete the copy ctr
  DuaDriveInterfaceBase(const DuaDriveInterfaceBase&) = delete;
  DuaDriveInterfaceBase& operator=(const DuaDriveInterfaceBase&) = delete;
  /**
   * @brief perform initialization of the duadrive interface component
   */
  virtual hardware_interface::CallbackReturn init(const DuaDriveInterfaceParameters& params) = 0;
  /**
   * @brief obtain the configured joint name of this drive
   */
  const std::string& get_name() const;
  /**
   * @brief perform the activation procedure of this drive component
   * @note this will perform a read internally trying to obtain the current position values
   */
  virtual hardware_interface::CallbackReturn activate();
  /**
   * @brief perform the configuration procedure of this drive component
   * This will simply attach the drive representation to the ethercat bus
   */
  virtual hardware_interface::CallbackReturn configure();
  /**
   * @brief perform the deactivation procedure of this drive component
   * This engages the brake, if the joint has one, and requests the Standby state
   * @return SUCCESS if the drive got its commands, FAILURE if the brake command could not be written. The drive then
   * keeps executing its last command.
   * @note blocks for one SDO access if the joint has a brake
   */
  virtual hardware_interface::CallbackReturn deactivate();
  /**
   * @brief perform a single read on the drive component
   */
  virtual hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period);
  /**
   * @brief perform a single write on the drive component
   */
  virtual hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period);
  /**
   * @brief start measuring brake release motion from the current position
   */
  virtual void reset_brake_released()
  {
  }
  /**
   * @brief write the brake target state recorded by write() to the drive
   * @return true if a write was attempted, which blocks the caller for one SDO round-trip
   */
  virtual bool write_pending_brake_target()
  {
    return false;
  }

  void stage_command(const DuaDriveInterfaceCommands command)
  {
    command_ = command;
  }
  const DuaDriveInterfaceCommands& get_last_command() const
  {
    return command_;
  }
  const DuaDriveInterfaceState& get_last_state() const
  {
    return state_;
  }

  void configure_drive_mode(duadrive_sdk::v1::ControlMode mode)
  {
    previous_mode_ = active_mode_;
    active_mode_ = mode;

    // Configure the current position as target position to avoid sudden jumps
    command_.joint_position = state_.joint_position;
  }
  duadrive_sdk::v1::ControlMode get_active_drive_mode() const
  {
    return active_mode_;
  }

  const DuaDriveInterfaceInfo& get_drive_info() const
  {
    return drive_info_;
  }

  const std::vector<hardware_interface::InterfaceDescription> get_state_interface_descriptions() const
  {
    return state_interface_descriptions_;
  }
  const std::vector<hardware_interface::InterfaceDescription> get_command_interface_descriptions() const
  {
    return command_interface_descriptions_;
  }
  auto& get_default_state_mapping()
  {
    return state_interface_mapping_;
  }
  auto& get_default_command_mapping()
  {
    return command_interface_mapping_;
  }

  bool communication_has_timeout() const
  {
    return duadrive_sdk::v1::Clock::now() - last_reading_update_ > params_.communication_timeout;
  };

protected:
  rclcpp::Logger logger_;
  rclcpp::Clock throttle_clock_{ RCL_STEADY_TIME };

  DuaDriveInterfaceState state_;
  DuaDriveInterfaceCommands command_;
  DuaDriveInterfaceParameters params_;
  DuaDriveInterfaceInfo drive_info_;

  duadrive_sdk::v1::TimeStamp last_reading_update_;

  duadrive_sdk::v1::ControlMode active_mode_{ duadrive_sdk::v1::ControlMode::Freeze };
  duadrive_sdk::v1::ControlMode previous_mode_{ duadrive_sdk::v1::ControlMode::JointPositionVelocityTorquePidGains };

  std::vector<hardware_interface::InterfaceDescription> state_interface_descriptions_;
  std::vector<hardware_interface::InterfaceDescription> command_interface_descriptions_;

  std::unordered_map<std::string, SupportedVariant> state_interface_mapping_;
  std::unordered_map<std::string, SupportedVariant> command_interface_mapping_;

  void generate_state_interface_descriptions();
  void generate_command_interface_desriptions();
};

}  // namespace duatic::duadrive_interface
