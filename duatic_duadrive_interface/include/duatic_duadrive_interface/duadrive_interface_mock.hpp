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
#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <thread>
#include <type_traits>

// ros2_control hardware_interface
#include <rclcpp/rclcpp.hpp>
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"

// Local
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
/**
 * @brief Result of the mock dynamics model for one drive, in its coupled coordinate
 */
struct MockDynamics
{
  double acceleration{ 0.0 };     // in rad/s^2, from all applied torques
  double inverse_inertia{ 0.0 };  // in 1/(kg m^2), of the drive's own coordinate
};

class DuaDriveInterfaceMock : public DuaDriveInterfaceBase
{
public:
  explicit DuaDriveInterfaceMock(rclcpp::Logger logger);
  virtual ~DuaDriveInterfaceMock();
  using UniquePtr = std::unique_ptr<DuaDriveInterfaceMock>;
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
   * @brief Allow in the mocked hardware to explicitly enforce a specific position (e.g. at startup)
   */
  void enforce_position(const double position);
  /**
   * @brief Saturated joint torque the drive applies from the last write until the next read, in Nm
   */
  double get_applied_joint_torque() const
  {
    return applied_joint_torque_;
  }
  /**
   * @brief Register a mock dynamics model with the mock hardware
   */
  void register_mock_dynamics(const std::function<MockDynamics()>& dynamics_callback)
  {
    mock_dynamics_callback_ = dynamics_callback;
  }

private:
  double max_joint_velocity_{ 0.0 };
  double max_joint_torque_{ 0.0 };
  bool error_latched_{ false };
  std::function<MockDynamics()> mock_dynamics_callback_;
  static constexpr double velocity_decay_rate{ 0.5 };  // in 1/s, slowly removes energy from the mocked joint

  // Gains of the JointPositionVelocityTorquePidGains mode, read from the drive parameter file and updated by writes
  double pid_gains_mode_p_gain_{ 0.0 };
  double pid_gains_mode_i_gain_{ 0.0 };
  double pid_gains_mode_d_gain_{ 0.0 };

  double applied_joint_torque_{ 0.0 };  // in Nm, set by write in the active mode, reported by the next read

  /**
   * @brief Applies a joint torque until the next read, saturated to the configured limit as the real drive does.
   * @param torque Joint torque in Nm.
   */
  void apply_torque(double torque)
  {
    applied_joint_torque_ = std::clamp(torque, -max_joint_torque_, max_joint_torque_);
  }

  /**
   * @brief Moves the joint by the mock acceleration of the dynamics model.
   * @param dt Time step in s.
   * @param stiffness P gain of the active mode.
   * @param damping D gain of the active mode.
   */
  void integrate_acceleration(double dt, double stiffness = 0.0, double damping = 0.0);
};

/*
 * type trait to simplify duadrive mock interface request
 */
template <typename T>
constexpr inline bool is_dua_drive_interface_mock_v = std::is_base_of_v<DuaDriveInterfaceMock, T>;

}  // namespace duatic::duadrive_interface
