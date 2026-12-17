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

#include <duatic_controllers/freedrive_controller.hpp>

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <limits>
#include <optional>

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <hardware_interface/types/hardware_interface_type_values.hpp>

#include <duatic_controllers/ros2_control_compat.hpp>

#include "pluginlib/class_list_macros.hpp"
namespace duatic::controllers
{
FreeDriveController::FreeDriveController()
{
}
controller_interface::InterfaceConfiguration FreeDriveController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.reserve(6 * num_joints());

  // The interfaces are accessed by index, so this order must be kept
  for (const char* interface :
       { hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY, "p_gain", "i_gain", "d_gain" }) {
    for (const std::string& joint : continuous_joints_) {
      config.names.emplace_back(joint + "/" + interface);
    }
    for (const std::string& joint : restricted_joints_) {
      config.names.emplace_back(joint + "/" + interface);
    }
  }
  const std::string reference_prefix = params_.gravity_compensation_controller_name + "/";
  for (const std::string& joint : continuous_joints_) {
    config.names.emplace_back(reference_prefix + joint + "/" + hardware_interface::HW_IF_EFFORT);
  }
  for (const std::string& joint : restricted_joints_) {
    config.names.emplace_back(reference_prefix + joint + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return config;
};

controller_interface::InterfaceConfiguration FreeDriveController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.reserve(2 * num_joints());

  // The interfaces are accessed by index, so this order must be kept
  for (const char* interface : { hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY }) {
    for (const std::string& joint : continuous_joints_) {
      config.names.emplace_back(joint + "/" + interface);
    }
    for (const std::string& joint : restricted_joints_) {
      config.names.emplace_back(joint + "/" + interface);
    }
  }
  return config;
};

controller_interface::CallbackReturn FreeDriveController::on_init()
{
  try {
    // Obtains necessary parameters
    param_listener_ = std::make_unique<freedrive_controller::ParamListener>(get_node());
    param_listener_->refresh_dynamic_parameters();
    params_ = param_listener_->get_params();
  } catch (const std::exception& e) {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Exception during controller init: " << e.what());
    return CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
};

controller_interface::CallbackReturn
FreeDriveController::on_configure([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  // update the dynamic map parameters
  param_listener_->refresh_dynamic_parameters();

  // get parameters from the listener in case they were updated
  params_ = param_listener_->get_params();

  pinocchio::Model robot_model;
  try {
    pinocchio::urdf::buildModelFromXML(get_robot_description(), robot_model);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse the robot description: %s", e.what());
    return controller_interface::CallbackReturn::FAILURE;
  }
  // Skip Pinocchio's artificial root joint "universe"
  const std::vector<std::string> robot_joints(robot_model.names.begin() + 1, robot_model.names.end());

  continuous_joints_.clear();
  restricted_joints_.clear();
  for (const std::string& joint : params_.joints.empty() ? robot_joints : params_.joints) {
    if (std::find(robot_joints.begin(), robot_joints.end(), joint) == robot_joints.end()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Joint '%s' is not a movable joint of the robot description.",
                   joint.c_str());
      return controller_interface::CallbackReturn::FAILURE;
    }
    const pinocchio::JointModel& joint_model = robot_model.joints[robot_model.getJointId(joint)];
    if (joint_model.nv() != 1) {
      RCLCPP_ERROR(get_node()->get_logger(), "Joint '%s' has %d DoF, only 1-DoF joints are supported.", joint.c_str(),
                   joint_model.nv());
      return controller_interface::CallbackReturn::FAILURE;
    }
    // Pinocchio represents the angle of a continuous joint by two values, its cosine and sine
    if (joint_model.nq() == 2) {
      RCLCPP_INFO(get_node()->get_logger(), "Joint '%s': continuous", joint.c_str());
      continuous_joints_.push_back(joint);
    } else {
      RCLCPP_INFO(get_node()->get_logger(), "Joint '%s': position-restricted", joint.c_str());
      restricted_joints_.push_back(joint);
    }
  }
  if (num_joints() == 0) {
    RCLCPP_ERROR(get_node()->get_logger(), "The robot description has no movable joints.");
    return controller_interface::CallbackReturn::FAILURE;
  }

  const Eigen::Index restricted_count = static_cast<Eigen::Index>(restricted_joints_.size());
  p_ = Eigen::VectorXd::Zero(restricted_count);
  p_min_ = Eigen::VectorXd::Zero(restricted_count);
  p_max_ = Eigen::VectorXd::Zero(restricted_count);
  for (Eigen::Index i = 0; i < restricted_count; i++) {
    const std::string& joint = restricted_joints_[static_cast<std::size_t>(i)];
    const int q_idx = robot_model.joints[robot_model.getJointId(joint)].idx_q();
    p_min_[i] = robot_model.lowerPositionLimit[q_idx];
    p_max_[i] = robot_model.upperPositionLimit[q_idx];
    RCLCPP_INFO(get_node()->get_logger(), "Position limits of '%s': [%.3f, %.3f]", joint.c_str(), p_min_[i], p_max_[i]);
  }

  const Eigen::Index joint_count = static_cast<Eigen::Index>(num_joints());
  const Eigen::Index continuous_count = joint_count - restricted_count;
  v_ = Eigen::VectorXd::Zero(joint_count);
  v_min_ = Eigen::VectorXd::Zero(joint_count);
  v_max_ = Eigen::VectorXd::Zero(joint_count);
  for (Eigen::Index i = 0; i < joint_count; i++) {
    const std::string& joint = i < continuous_count ?
                                   continuous_joints_[static_cast<std::size_t>(i)] :
                                   restricted_joints_[static_cast<std::size_t>(i - continuous_count)];
    const int v_idx = robot_model.joints[robot_model.getJointId(joint)].idx_v();
    // The model holds one limit for both directions
    v_max_[i] = robot_model.velocityLimit[v_idx];
    v_min_[i] = -v_max_[i];
    RCLCPP_INFO(get_node()->get_logger(), "Velocity limits of '%s': [%.3f, %.3f]", joint.c_str(), v_min_[i], v_max_[i]);
  }

  preserved_gains_pid_.clear();
  preserved_gains_pid_.reserve(3 * num_joints());
  return controller_interface::CallbackReturn::SUCCESS;
};

controller_interface::CallbackReturn
FreeDriveController::on_activate([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  // INDIVIDUAL claims arrive complete and in the claimed order, so the interfaces are accessed by index
  const std::size_t joint_count = num_joints();
  if (command_interfaces_.size() != 6 * joint_count || state_interfaces_.size() != 2 * joint_count) {
    RCLCPP_ERROR(get_node()->get_logger(), "Got %zu command and %zu state interfaces, expected %zu and %zu.",
                 command_interfaces_.size(), state_interfaces_.size(), 6 * joint_count, 2 * joint_count);
    return controller_interface::CallbackReturn::FAILURE;
  }

  // Returning FAILURE calls neither on_deactivate nor on_error, so restore the control before each return
  assert(preserved_gains_pid_.empty());
  auto command_it = command_interfaces_.begin() + static_cast<std::ptrdiff_t>(joint_count);

  // Zero velocity, so the d gain only damps
  for (std::size_t i = 0; i < joint_count; i++, ++command_it) {
    if (!command_it->set_value(0.0)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to write '%s'.", command_it->get_name().c_str());
      restore_control();
      return controller_interface::CallbackReturn::FAILURE;
    }
  }

  // Preserve and replace all p, then all i, then all d gains: no position tracking, only damping
  for (const double freedrive_gain : { 0.0, 0.0, params_.d_gain }) {
    for (std::size_t i = 0; i < joint_count; i++, ++command_it) {
      const std::optional<double> gain = duatic::controllers::compat::try_get_value(*command_it);
      if (!gain.has_value()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to read '%s'.", command_it->get_name().c_str());
        restore_control();
        return controller_interface::CallbackReturn::FAILURE;
      }
      preserved_gains_pid_.push_back(gain.value());
      if (!command_it->set_value(freedrive_gain)) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to write '%s'.", command_it->get_name().c_str());
        restore_control();
        return controller_interface::CallbackReturn::FAILURE;
      }
    }
  }
  assert(preserved_gains_pid_.size() == 3 * joint_count && "all gains must be preserved");

  // No torque on top of the gravity compensation
  for (; command_it != command_interfaces_.end(); ++command_it) {
    if (!command_it->set_value(0.0)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to write '%s'.", command_it->get_name().c_str());
      restore_control();
      return controller_interface::CallbackReturn::FAILURE;
    }
  }

  return controller_interface::CallbackReturn::SUCCESS;
};

controller_interface::CallbackReturn
FreeDriveController::on_deactivate([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  restore_control();

  // NaN is the unset reference, so the gravity compensation adds nothing
  const std::size_t joint_count = num_joints();
  for (std::size_t i = 0; i < joint_count; i++) {
    (void)command_interfaces_[5 * joint_count + i].set_value(std::numeric_limits<double>::quiet_NaN());
  }

  return controller_interface::CallbackReturn::SUCCESS;
};

controller_interface::CallbackReturn
FreeDriveController::on_error([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  restore_control();
  return controller_interface::CallbackReturn::SUCCESS;
};

void FreeDriveController::restore_control()
{
  if (command_interfaces_.empty() || state_interfaces_.empty()) {
    return;  // e.g. on_error after a failed configure
  }
  assert(preserved_gains_pid_.size() <= 3 * num_joints() && "preserved gains must not exceed 3 per joint");

  // Hold the measured positions once the position tracking is back
  auto command_it = command_interfaces_.begin();
  auto state_it = state_interfaces_.begin();
  for (std::size_t i = 0; i < num_joints(); i++, ++command_it, ++state_it) {
    const std::optional<double> position = duatic::controllers::compat::try_get_value(*state_it);
    if (!position.has_value()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to read '%s'.", state_it->get_name().c_str());
      continue;
    }
    if (!command_it->set_value(position.value())) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to restore '%s'.", command_it->get_name().c_str());
    }
  }

  command_it += static_cast<std::ptrdiff_t>(num_joints());  // the velocities stay zero
  for (const double gain : preserved_gains_pid_) {
    if (!command_it->set_value(gain)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to restore '%s'.", command_it->get_name().c_str());
    }
    ++command_it;
  }
  preserved_gains_pid_.clear();
}

bool FreeDriveController::read_states()
{
  // The positions of the restricted joints are directly followed by the velocities of all joints
  auto state_it = state_interfaces_.begin() + static_cast<std::ptrdiff_t>(continuous_joints_.size());
  for (Eigen::VectorXd* values : { &p_, &v_ }) {
    for (double& value : *values) {
      const std::optional<double> reading = duatic::controllers::compat::try_get_value(*state_it);
      if (!reading.has_value()) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to read '%s'.", state_it->get_name().c_str());
        return false;
      }
      value = reading.value();
      ++state_it;
    }
  }
  assert(state_it == state_interfaces_.end() && "all velocities must be read");
  return true;
}

controller_interface::return_type FreeDriveController::update([[maybe_unused]] const rclcpp::Time& time,
                                                              [[maybe_unused]] const rclcpp::Duration& period)
{
  if (!read_states()) {
    return controller_interface::return_type::ERROR;
  }
  // The commands set in on_activate stay valid, restore_control() updates the position targets

  return controller_interface::return_type::OK;
};

}  // namespace duatic::controllers

PLUGINLIB_EXPORT_CLASS(duatic::controllers::FreeDriveController, controller_interface::ControllerInterface)
