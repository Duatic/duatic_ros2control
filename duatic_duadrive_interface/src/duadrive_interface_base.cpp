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

#include <algorithm>
#include <cmath>
#include <numbers>  // NOLINT(build/include_order)

#include "duatic_duadrive_interface/duadrive_interface_base.hpp"
#include "duatic_duadrive_interface/interface_utils.hpp"

namespace duatic::duadrive_interface
{

DuaDriveInterfaceBase::DuaDriveInterfaceBase(rclcpp::Logger logger) : logger_(logger)
{
}
DuaDriveInterfaceBase::~DuaDriveInterfaceBase()
{
}
const std::string& DuaDriveInterfaceBase::get_name() const
{
  return params_.joint_name;
}

std::optional<JointPositionJump> DuaDriveInterfaceBase::check_joint_position_jump()
{
  const PositionReading reading{ state_.joint_position, last_reading_update_ };
  if (!plausible_reading_) {
    plausible_reading_ = reading;
    return std::nullopt;
  }

  // A system clock step backwards must not turn the limit negative
  const auto elapsed = std::max(reading.stamp - plausible_reading_->stamp, std::chrono::system_clock::duration::zero());
  const double dt = std::chrono::duration<double>(elapsed).count();
  const double tolerance = std::chrono::duration<double>(position_jump_stamp_tolerance).count();
  const double limit = position_jump_velocity_gain * params_.maximum_joint_velocity * (dt + tolerance);

  double change = reading.position - plausible_reading_->position;
  // A continuous joint may report its position wrapped to a single turn, any other joint must not wrap
  if (params_.continuous_joint) {
    change = std::remainder(change, 2.0 * std::numbers::pi);
  }
  // Negated so that a NaN position counts as a jump
  if (!(std::abs(change) <= limit)) {
    return JointPositionJump{ plausible_reading_->position, reading.position, dt, limit };
  }
  plausible_reading_ = reading;
  return std::nullopt;
}

void DuaDriveInterfaceBase::generate_state_interface_descriptions()
{
  state_interface_descriptions_ = {
    create_interface_description<double>(get_name(), hardware_interface::HW_IF_POSITION, 0.0),
    create_interface_description<double>(get_name(), hardware_interface::HW_IF_VELOCITY, 0.0),
    create_interface_description<double>(get_name(), hardware_interface::HW_IF_ACCELERATION, 0.0),
    create_interface_description<double>(get_name(), hardware_interface::HW_IF_EFFORT, 0.0),

    create_interface_description<double>(get_name(), "position_commanded", 0.0),
    create_interface_description<double>(get_name(), "velocity_commanded", 0.0),
    create_interface_description<double>(get_name(), "acceleration_commanded", 0.0),
    create_interface_description<double>(get_name(), "effort_commanded", 0.0),
    create_interface_description<double>(get_name(), "current_commanded", 0.0),

    create_interface_description<double>(get_name(), "temperature_system", 0.0),
    create_interface_description<double>(get_name(), "temperature_coil_A", 0.0),
    create_interface_description<double>(get_name(), "temperature_coil_B", 0.0),
    create_interface_description<double>(get_name(), "temperature_coil_C", 0.0),

    create_interface_description<double>(get_name(), "bus_voltage", 0.0),

    create_interface_description<double>(get_name(), "current_d", 0.0),
    create_interface_description<double>(get_name(), "current_q", 0.0),
    create_interface_description<double>(get_name(), "current_coil_A", 0.0),
    create_interface_description<double>(get_name(), "current_coil_B", 0.0),
    create_interface_description<double>(get_name(), "current_coil_C", 0.0),

    create_interface_description<double>(get_name(), "voltage_coil_A", 0.0),
    create_interface_description<double>(get_name(), "voltage_coil_B", 0.0),
    create_interface_description<double>(get_name(), "voltage_coil_C", 0.0),

    create_interface_description<double>(get_name(), "brake_released", 0.0)
  };

  state_interface_mapping_.insert({ state_interface_descriptions_[0].get_name(), &state_.joint_position });
  state_interface_mapping_.insert({ state_interface_descriptions_[1].get_name(), &state_.joint_velocity });
  state_interface_mapping_.insert({ state_interface_descriptions_[2].get_name(), &state_.joint_acceleration });
  state_interface_mapping_.insert({ state_interface_descriptions_[3].get_name(), &state_.joint_torque });

  state_interface_mapping_.insert({ state_interface_descriptions_[4].get_name(), &state_.joint_position_commanded });
  state_interface_mapping_.insert({ state_interface_descriptions_[5].get_name(), &state_.joint_velocity_commanded });
  state_interface_mapping_.insert(
      { state_interface_descriptions_[6].get_name(), &state_.joint_acceleration_commanded });
  state_interface_mapping_.insert({ state_interface_descriptions_[7].get_name(), &state_.joint_torque_commanded });
  state_interface_mapping_.insert({ state_interface_descriptions_[8].get_name(), &state_.current_q_commanded });

  state_interface_mapping_.insert({ state_interface_descriptions_[9].get_name(), &state_.temperature_system });
  state_interface_mapping_.insert({ state_interface_descriptions_[10].get_name(), &state_.temperature_coil_A });
  state_interface_mapping_.insert({ state_interface_descriptions_[11].get_name(), &state_.temperature_coil_B });
  state_interface_mapping_.insert({ state_interface_descriptions_[12].get_name(), &state_.temperature_coil_C });

  state_interface_mapping_.insert({ state_interface_descriptions_[13].get_name(), &state_.bus_voltage });
  state_interface_mapping_.insert({ state_interface_descriptions_[14].get_name(), &state_.current_d });
  state_interface_mapping_.insert({ state_interface_descriptions_[15].get_name(), &state_.current_q });
  state_interface_mapping_.insert({ state_interface_descriptions_[16].get_name(), &state_.current_coil_A });
  state_interface_mapping_.insert({ state_interface_descriptions_[17].get_name(), &state_.current_coil_B });
  state_interface_mapping_.insert({ state_interface_descriptions_[18].get_name(), &state_.current_coil_C });

  state_interface_mapping_.insert({ state_interface_descriptions_[19].get_name(), &state_.voltage_coil_A });
  state_interface_mapping_.insert({ state_interface_descriptions_[20].get_name(), &state_.voltage_coil_B });
  state_interface_mapping_.insert({ state_interface_descriptions_[21].get_name(), &state_.voltage_coil_C });

  state_interface_mapping_.insert({ state_interface_descriptions_[22].get_name(), &state_.brake_released });

  assert((state_interface_mapping_.size() == state_interface_descriptions_.size()) && "Error in interface mapping "
                                                                                      "sizes");
}

void DuaDriveInterfaceBase::generate_command_interface_desriptions()
{
  command_interface_descriptions_ = {
    create_interface_description<double>(get_name(), hardware_interface::HW_IF_POSITION, 0.0),
    create_interface_description<double>(get_name(), hardware_interface::HW_IF_VELOCITY, 0.0),
    create_interface_description<double>(get_name(), hardware_interface::HW_IF_ACCELERATION, 0.0),
    create_interface_description<double>(get_name(), hardware_interface::HW_IF_EFFORT, 0.0),
    create_interface_description<double>(get_name(), "p_gain", 0.0),
    create_interface_description<double>(get_name(), "i_gain", 0.0),
    create_interface_description<double>(get_name(), "d_gain", 0.0),
    create_interface_description<int>(get_name(), "target_brake_state", 0),
  };

  command_interface_mapping_.insert({ command_interface_descriptions_[0].get_name(), &command_.joint_position });
  command_interface_mapping_.insert({ command_interface_descriptions_[1].get_name(), &command_.joint_velocity });
  command_interface_mapping_.insert({ command_interface_descriptions_[2].get_name(), &command_.joint_acceleration });
  command_interface_mapping_.insert({ command_interface_descriptions_[3].get_name(), &command_.joint_torque });
  command_interface_mapping_.insert({ command_interface_descriptions_[4].get_name(), &command_.p_gain });
  command_interface_mapping_.insert({ command_interface_descriptions_[5].get_name(), &command_.i_gain });
  command_interface_mapping_.insert({ command_interface_descriptions_[6].get_name(), &command_.d_gain });
  command_interface_mapping_.insert({ command_interface_descriptions_[7].get_name(), &command_.target_brake_state });

  assert((command_interface_mapping_.size() == command_interface_descriptions_.size()) && "Error in interface mapping "
                                                                                          "sizes");
}

hardware_interface::CallbackReturn DuaDriveInterfaceBase::configure()
{
  return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn DuaDriveInterfaceBase::activate()
{
  return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn DuaDriveInterfaceBase::deactivate()
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DuaDriveInterfaceBase::read([[maybe_unused]] const rclcpp::Time& time,
                                                            [[maybe_unused]] const rclcpp::Duration& period)
{
  return hardware_interface::return_type::OK;
}
hardware_interface::return_type DuaDriveInterfaceBase::write([[maybe_unused]] const rclcpp::Time& time,
                                                             [[maybe_unused]] const rclcpp::Duration& period)
{
  return hardware_interface::return_type::OK;
}

}  // namespace duatic::duadrive_interface
