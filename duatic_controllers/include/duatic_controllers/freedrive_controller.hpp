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

  // One entry per restricted joint, in rad or m
  Eigen::VectorXd p_min_;  // lower position limits
  Eigen::VectorXd p_max_;  // upper position limits
  Eigen::VectorXd p_;      // measured positions

  // One entry per joint in claim order, in rad/s or m/s
  Eigen::VectorXd v_min_;  // lower velocity limits, -inf if unlimited
  Eigen::VectorXd v_max_;  // upper velocity limits, inf if unlimited
  Eigen::VectorXd v_;      // measured velocities

  /**
   * @brief Returns the number of controlled joints.
   * @return Number of continuous and restricted joints.
   */
  inline std::size_t num_joints() const
  {
    return continuous_joints_.size() + restricted_joints_.size();
  }

  /**
   * @brief Reads the positions of the restricted joints and the velocities of all joints.
   * @return False if a state interface has no value.
   * @pre The state interfaces are assigned.
   */
  bool read_states();

  /**
   * @brief Commands the measured positions, then writes the preserved gains back and forgets them.
   * @note Does nothing if no interfaces are assigned.
   */
  void restore_control();
};
}  // namespace duatic::controllers
