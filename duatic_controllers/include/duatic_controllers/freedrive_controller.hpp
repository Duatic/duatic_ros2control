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

/*std*/
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

/*Eigen*/
#include <Eigen/Core>  // NOLINT(build/include_order)

/*ROS2*/
#include <controller_interface/controller_interface.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>

/*project*/
#include <duatic_controllers/freedrive_controller_parameters.hpp>

namespace duatic::controllers
{
class FreeDriveController : public controller_interface::ControllerInterface
{
public:
  FreeDriveController() = default;
  ~FreeDriveController() override = default;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_init() override;

  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;

  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  std::unique_ptr<freedrive_controller::ParamListener> param_listener_;
  freedrive_controller::Params params_;

  // Each interface block holds the continuous joints first, then the restricted ones
  std::vector<std::string> continuous_joints_;  // without position limits
  std::vector<std::string> restricted_joints_;  // with position limits
  std::vector<double> preserved_gains_pid_;     // all p, then all i, then all d gains; empty while not active

  // One entry per restricted joint
  Eigen::VectorXd p_lo_;                 // in rad, lower position limits raised by the margin
  Eigen::VectorXd p_hi_;                 // in rad, upper position limits lowered by the margin
  Eigen::VectorXd position_margin_inv_;  // in 1/rad, inverse distance to the limits in which the push-back rises
  Eigen::VectorXd tau_limit_;            // in Nm, push-back effort at the position limits
#ifndef NDEBUG
  Eigen::VectorXd tau_;  // in Nm, commanded push-back efforts, debug builds only
#endif

  // One entry per joint in claim order
  Eigen::VectorXd sigma_;                // push direction in [-1, 1], 0 if continuous, read as positions first
  Eigen::VectorXd d_weight_;             // d gain weight in [0, 1], read as velocities first
  Eigen::VectorXd v_start_;              // in rad/s, start of the velocity limit damping
  Eigen::VectorXd velocity_margin_inv_;  // in s/rad, inverse width from v_start_ up to the velocity limit
  Eigen::VectorXd damping_;              // minimum d gain of the joint's drive
  Eigen::VectorXd t_;                    // velocity limit weight in [0, 1], fading with the release time

  double velocity_release_alpha_{ 1.0 };  // share of a lower velocity weight taken over per update

  static constexpr std::chrono::seconds service_timeout{ 5 };  // for the requests to the hardware nodes at configure

  // One column per drive, named and ordered as the joints
  Eigen::MatrixXd drive_joints_;  // 1 where the drive (column) turns the joint (row), else 0

  /**
   * @brief Returns the number of controlled joints.
   * @return Number of continuous and restricted joints.
   */
  std::size_t num_joints() const
  {
    return continuous_joints_.size() + restricted_joints_.size();
  }

  /**
   * @brief Reads which drive turns which joint from the hardware nodes into drive_joints_.
   * @return False if the hardware cannot be parsed, reached or read, or a drive turns no or an uncontrolled joint.
   * @note Without a published coupling every joint has its own drive.
   */
  bool read_drive_joints();

  /**
   * @brief Reads the positions of the restricted joints into sigma_ and the velocities of all joints into d_weight_.
   * @return False if a state interface has no finite value.
   * @pre The state interfaces are assigned.
   */
  bool read_states();

  /**
   * @brief Returns the damping of one drive from the d gain weights d_weight_ of the joints.
   * @param drive Index of the drive, ordered as the joints.
   * @return Damping between damping_ and the drive's preserved d gain.
   * @note The drive damps with the largest weight of the joints it turns, so a moving drive always damps.
   * @pre The controller is active and d_weight_ holds the d gain weights of this update.
   */
  double drive_damping(Eigen::Index drive) const;

  /**
   * @brief Commands the measured positions, writes the preserved gains back, forgets them and zeroes the efforts.
   * @note Does nothing without the full claim. A joint without a trackable position keeps its p and i gains at 0.
   */
  void restore_control();
};
}  // namespace duatic::controllers
