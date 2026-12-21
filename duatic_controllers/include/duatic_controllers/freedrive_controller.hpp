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
#include <rclcpp/logging.hpp>

/*project*/
#include <duatic_controllers/freedrive_controller_parameters.hpp>

namespace duatic::controllers
{
class FreeDriveController : public controller_interface::ControllerInterface
{
public:
  FreeDriveController();
  ~FreeDriveController() = default;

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
  // Access to controller parameters via generate_parameter_library
  std::unique_ptr<freedrive_controller::ParamListener> param_listener_;
  freedrive_controller::Params params_;

  // Controlled joints, each interface block holds the continuous joints first, then the restricted ones
  std::vector<std::string> continuous_joints_;  // without position limits
  std::vector<std::string> restricted_joints_;  // with position limits
  std::vector<double> preserved_gains_pid_;     // all p, then all i, then all d gains; empty while not active

  // One entry per restricted joint, in rad
  Eigen::VectorXd p_lo_;       // lower position limits raised by the position limit margin
  Eigen::VectorXd p_hi_;       // upper position limits lowered by the position limit margin
  Eigen::VectorXd p_;          // measured positions
  Eigen::VectorXd sigma_;      // position limit weight in [-1, 1], 1 at the upper and -1 at the lower limit
  Eigen::VectorXd tau_limit_;  // in Nm, push-back effort at the position limits

  // One entry per joint in claim order
  Eigen::VectorXd v_;         // in rad/s, measured velocities
  Eigen::VectorXd v_start_;   // in rad/s, velocities at which the velocity limit damping starts
  Eigen::VectorXd t_;         // velocity limit weight in [0, 1], 1 at the velocity limit, fading with the release time
  Eigen::VectorXd tau_;       // in Nm, commanded efforts on top of the gravity compensation
  Eigen::VectorXd d_weight_;  // d gain weight in [0, 1], from d_gain to the drive's preserved d gain

  double velocity_release_alpha_{ 1.0 };  // share of a lower velocity weight taken over per update

  // One entry per drive, named and ordered as the joints
  Eigen::MatrixXd drive_joints_;  // 1 where the drive (column) turns the joint (row), else 0
  Eigen::VectorXd d_drive_;       // drive damping sent to the drives

  /**
   * @brief Returns the number of controlled joints.
   * @return Number of continuous and restricted joints.
   */
  inline std::size_t num_joints() const
  {
    return continuous_joints_.size() + restricted_joints_.size();
  }

  /**
   * @brief Reads which drive turns which joint from the hardware nodes into drive_joints_.
   * @return False if a hardware node is not reachable, a drive turns a joint that is not controlled or no joint.
   * @note Without a published coupling every joint has its own drive.
   */
  bool read_drive_joints();

  /**
   * @brief Reads the positions of the restricted joints and the velocities of all joints.
   * @return False if a state interface has no finite value.
   * @pre The state interfaces are assigned.
   */
  bool read_states();

  /**
   * @brief Turns the d gain weights of the joints in d_weight_ into the damping of the drives in d_drive_.
   * @note Each drive damps with the largest weight of the joints it turns, so a moving drive always damps.
   * @pre The controller is active, so the preserved gains are available as the highest drive damping.
   */
  void map_damping_to_drives();

  /**
   * @brief Commands the measured positions, writes the preserved gains back, forgets them and unsets the efforts.
   * @note Does nothing without the full claim. A joint without a trackable position keeps its p and i gains at 0.
   */
  void restore_control();
};
}  // namespace duatic::controllers
