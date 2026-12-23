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

#include "duatic_duadrive_interface/duadrive_interface_mock.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include "rsl_drive_sdk/configuration/DriveConfigurationParser.hpp"

namespace duatic::duadrive_interface
{
DuaDriveInterfaceMock::DuaDriveInterfaceMock(rclcpp::Logger logger)
  : DuaDriveInterfaceBase(logger), mock_dynamics_callback_([]() { return MockDynamics{}; })  // default: NO ACCELERATION
{
}

DuaDriveInterfaceMock::~DuaDriveInterfaceMock()
{
}

hardware_interface::CallbackReturn DuaDriveInterfaceMock::init(const DuaDriveInterfaceParameters& params)
{
  params_ = params;
  logger_ = rclcpp::get_logger("DuaDriveHardwareInterfaceMock_" + params.joint_name);
  generate_state_interface_descriptions();
  generate_command_interface_desriptions();
  // Simulated drives have no brake pin that could hold the joint
  state_.brake_released = 1.0;

  // Start with the PID gains of the real drive, read from the same parameter file
  std::optional<rsl_drive_sdk::mode::PidGainsF> gains;
  try {
    const rsl_drive_sdk::configuration::Configuration configuration =
        rsl_drive_sdk::DriveConfigurationParser::fromFile(params.drive_parameter_file_path);
    const rsl_drive_sdk::mode::ModeBasePtr mode =
        configuration.getMode(rsl_drive_sdk::mode::ModeEnum::JointPositionVelocityTorquePidGains);
    if (mode) {
      gains = mode->getPidGains();
    }
  } catch (const std::exception& e) {
    RCLCPP_FATAL_STREAM(logger_, "Failed to read the drive parameter file " << params.drive_parameter_file_path << ": "
                                                                            << e.what());
    return hardware_interface::CallbackReturn::FAILURE;
  }
  if (!gains.has_value()) {
    RCLCPP_FATAL_STREAM(logger_, "No PID gains of the JointPositionVelocityTorquePidGains mode in "
                                     << params.drive_parameter_file_path);
    return hardware_interface::CallbackReturn::FAILURE;
  }
  pid_gains_mode_p_gain_ = gains->getP();
  pid_gains_mode_i_gain_ = gains->getI();
  pid_gains_mode_d_gain_ = gains->getD();
  if (!(std::isfinite(pid_gains_mode_p_gain_) && pid_gains_mode_p_gain_ >= 0.0 &&
        std::isfinite(pid_gains_mode_i_gain_) && pid_gains_mode_i_gain_ >= 0.0 &&
        std::isfinite(pid_gains_mode_d_gain_) && pid_gains_mode_d_gain_ >= 0.0)) {
    RCLCPP_FATAL_STREAM(logger_, "Invalid PID gains " << gains.value() << " in " << params.drive_parameter_file_path);
    return hardware_interface::CallbackReturn::FAILURE;
  }
  command_.p_gain = pid_gains_mode_p_gain_;
  command_.i_gain = pid_gains_mode_i_gain_;
  command_.d_gain = pid_gains_mode_d_gain_;
  RCLCPP_INFO_STREAM(logger_, "PID Gains: " << gains.value());
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DuaDriveInterfaceMock::activate()
{
  drive_info_.drive_name = "mock";
  drive_info_.drive_model = "DuaDrive_mock";
  drive_info_.drive_build_tag = "none";
  error_latched_ = false;

  // Same limits as configured on the real drive
  max_joint_velocity_ = params_.maximum_joint_velocity * hw_limits_gain;
  if (max_joint_velocity_ <= 0.0) {
    RCLCPP_FATAL_STREAM(logger_, "Implausible maximum joint velocity of " << max_joint_velocity_
                                                                          << " for drive: " << get_name());
    return hardware_interface::CallbackReturn::FAILURE;
  }
  RCLCPP_INFO_STREAM(logger_, "Maximum joint velocity: " << params_.maximum_joint_velocity << " rad/s "
                                                         << " mock limit: " << max_joint_velocity_ << " rad/s");

  max_joint_torque_ = params_.maximum_joint_effort * hw_limits_gain;
  if (max_joint_torque_ <= 0.0) {
    RCLCPP_FATAL_STREAM(logger_,
                        "Implausible maximum joint torque of " << max_joint_torque_ << " for drive: " << get_name());
    return hardware_interface::CallbackReturn::FAILURE;
  }
  RCLCPP_INFO_STREAM(logger_, "Maximum joint effort: " << params_.maximum_joint_effort << " Nm "
                                                       << " mock limit: " << max_joint_torque_ << " Nm");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DuaDriveInterfaceMock::configure()
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DuaDriveInterfaceMock::deactivate()
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DuaDriveInterfaceMock::read([[maybe_unused]] const rclcpp::Time& time,
                                                            const rclcpp::Duration& period)
{
  last_reading_update_ = std::chrono::system_clock::now();

  // Like the real drive, the reading reports the last command
  state_.joint_position_commanded = command_.joint_position;
  state_.joint_velocity_commanded = command_.joint_velocity;
  state_.joint_acceleration_commanded = command_.joint_acceleration;
  state_.joint_torque_commanded = command_.joint_torque;
  state_.joint_freeze_mode_commanded = command_.joint_freeze_mode;
  state_.current_drive_mode = active_mode_;

  // The joint moves by the commands and the applied torque of the last write
  if (error_latched_ || command_.joint_freeze_mode) {  // enforce freeze on error or if commanded
    state_.joint_velocity = 0.0;
    state_.joint_acceleration = 0.0;
  } else {
    const double dt = period.seconds();
    switch (active_mode_) {
      case rsl_drive_sdk::mode::ModeEnum::Freeze:
        state_.joint_velocity = 0.0;
        state_.joint_acceleration = 0.0;
        break;
      case rsl_drive_sdk::mode::ModeEnum::JointVelocity:
        state_.joint_velocity = command_.joint_velocity;
        state_.joint_position += command_.joint_velocity * dt;
        break;
      case rsl_drive_sdk::mode::ModeEnum::JointTorque:
        integrate_acceleration(dt);
        break;
      case rsl_drive_sdk::mode::ModeEnum::JointPositionVelocityTorquePidGains:
        // Without i gain the joint follows the PD torque, otherwise it tracks its commands
        if (pid_gains_mode_i_gain_ == 0.0) {
          integrate_acceleration(dt, pid_gains_mode_p_gain_, pid_gains_mode_d_gain_);
        } else {
          state_.joint_acceleration = command_.joint_acceleration;
          state_.joint_velocity = command_.joint_velocity;
          state_.joint_position = command_.joint_position;
        }
        break;
      default:
        state_.joint_acceleration = command_.joint_acceleration;
        state_.joint_velocity = command_.joint_velocity;
        state_.joint_position = command_.joint_position;
    }
    // Mimic the real drive: freeze + error. The hardware interface then freezes the whole robot in the next cycle
    if (std::abs(state_.joint_velocity) > max_joint_velocity_) {
      RCLCPP_ERROR_STREAM(logger_, "Maximum velocity exceeded on joint: " << get_name() << " (" << state_.joint_velocity
                                                                          << " rad/s)");
      error_latched_ = true;
      state_.joint_velocity = 0.0;
      state_.joint_acceleration = 0.0;
    }
  }
  state_.joint_torque = applied_joint_torque_;
  state_.current_drive_state =
      error_latched_ ? rsl_drive_sdk::fsm::StateEnum::Error : rsl_drive_sdk::fsm::StateEnum::ControlOp;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DuaDriveInterfaceMock::write([[maybe_unused]] const rclcpp::Time& time,
                                                             [[maybe_unused]] const rclcpp::Duration& period)
{
  // No torque unless the active mode applies one until the next read, which moves the joint
  applied_joint_torque_ = 0.0;
  // Sanitize inputs like the real drive - might result in weird behaviour otherwise
  sanitize_command_input(command_.joint_position);
  sanitize_command_input(command_.joint_velocity);
  sanitize_command_input(command_.joint_torque);

  if (error_latched_ || command_.joint_freeze_mode) {
    return hardware_interface::return_type::OK;
  }
  switch (active_mode_) {
    case rsl_drive_sdk::mode::ModeEnum::Freeze:
    case rsl_drive_sdk::mode::ModeEnum::JointVelocity:
      break;
    case rsl_drive_sdk::mode::ModeEnum::JointPositionVelocityTorquePidGains:
      // The gains reach the drive with every command, invalid ones put it into error like the real drive
      if (!(std::isfinite(command_.p_gain) && command_.p_gain >= 0.0 && std::isfinite(command_.i_gain) &&
            command_.i_gain >= 0.0 && std::isfinite(command_.d_gain) && command_.d_gain >= 0.0)) {
        RCLCPP_ERROR_STREAM(logger_, "Invalid PID gains on joint: " << get_name() << " (p " << command_.p_gain << ", i "
                                                                    << command_.i_gain << ", d " << command_.d_gain
                                                                    << ")");
        error_latched_ = true;
        break;
      }
      pid_gains_mode_p_gain_ = command_.p_gain;
      pid_gains_mode_i_gain_ = command_.i_gain;
      pid_gains_mode_d_gain_ = command_.d_gain;
      // Without i gain the drive is mocked as a PD torque controller
      if (pid_gains_mode_i_gain_ == 0.0) {
        const double pd_torque = pid_gains_mode_p_gain_ * (command_.joint_position - state_.joint_position) +
                                 pid_gains_mode_d_gain_ * (command_.joint_velocity - state_.joint_velocity);
        apply_torque(command_.joint_torque + pd_torque);
      } else {
        apply_torque(command_.joint_torque);
      }
      break;
    default:
      apply_torque(command_.joint_torque);
  }
  return hardware_interface::return_type::OK;
}

void DuaDriveInterfaceMock::integrate_acceleration(const double dt, const double stiffness, const double damping)
{
  const MockDynamics dynamics = mock_dynamics_callback_();
  // Linearly implicit (Rosenbrock) Euler step: explicit integration of the PD terms diverges for gains above about
  // 2 M / dt (d) or 4 M / dt^2 (p), which light joints like a wrist exceed, implicit it is stable for any gains
  const double acceleration =
      (dynamics.acceleration -
       (velocity_decay_rate + dt * dynamics.inverse_inertia * stiffness) * state_.joint_velocity) /
      (1.0 + dt * (velocity_decay_rate + dynamics.inverse_inertia * (damping + 0.5 * dt * stiffness)));
  // 0.5 a t^2 + v t <- using PREVIOUS velocity
  state_.joint_position += ((0.5 * acceleration * dt) + state_.joint_velocity) * dt;
  state_.joint_velocity += acceleration * dt;
  state_.joint_acceleration = acceleration;
}

void DuaDriveInterfaceMock::enforce_position(const double position)
{
  state_.joint_position = position;
  state_.joint_position_commanded = position;
  command_.joint_position = position;

  state_.joint_velocity = 0;
  state_.joint_velocity_commanded = 0;
  command_.joint_velocity = 0;
}

}  // namespace duatic::duadrive_interface
