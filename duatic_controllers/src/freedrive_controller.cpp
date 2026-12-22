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
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <optional>
#include <unordered_map>

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/introspection.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/parameter_client.hpp>

#include <duatic_controllers/ros2_control_compat.hpp>

#include "pluginlib/class_list_macros.hpp"
namespace duatic::controllers
{
controller_interface::InterfaceConfiguration FreeDriveController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.reserve(6 * num_joints());

  // Accessed by index, so this order must be kept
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
}

controller_interface::InterfaceConfiguration FreeDriveController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names.reserve(2 * num_joints());

  // Accessed by index, so this order must be kept
  for (const char* interface : { hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY }) {
    for (const std::string& joint : continuous_joints_) {
      config.names.emplace_back(joint + "/" + interface);
    }
    for (const std::string& joint : restricted_joints_) {
      config.names.emplace_back(joint + "/" + interface);
    }
  }
  return config;
}

controller_interface::CallbackReturn FreeDriveController::on_init()
{
  try {
    param_listener_ = std::make_unique<freedrive_controller::ParamListener>(get_node());
    param_listener_->refresh_dynamic_parameters();
    params_ = param_listener_->get_params();
  } catch (const std::exception& e) {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Exception during controller init: " << e.what());
    return CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
FreeDriveController::on_configure([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  param_listener_->refresh_dynamic_parameters();
  params_ = param_listener_->get_params();

  pinocchio::Model robot_model;
  try {
    pinocchio::urdf::buildModelFromXML(get_robot_description(), robot_model);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse the robot description: %s", e.what());
    return controller_interface::CallbackReturn::FAILURE;
  }
  // Skip Pinocchio's root joint "universe"
  const std::vector<std::string> robot_joints(robot_model.names.begin() + 1, robot_model.names.end());

  using JointGroup = freedrive_controller::Params::JointGroups::MapNames;
  std::unordered_map<std::string, const JointGroup*> joint_group;  // joint name -> its group
  continuous_joints_.clear();
  restricted_joints_.clear();
  for (const std::string& group_name : params_.joint_groups.names) {
    const JointGroup& group = params_.joint_groups.names_map.at(group_name);
    for (const std::string& joint : group.joints) {
      if (!joint_group.emplace(joint, &group).second) {
        RCLCPP_ERROR(get_node()->get_logger(), "Joint '%s' is in more than one joint group.", joint.c_str());
        return controller_interface::CallbackReturn::FAILURE;
      }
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
      // Linear joints would need _lin variants of the _ang parameters
      const std::string joint_type = joint_model.shortname();
      if (joint_type == "JointModelPX" || joint_type == "JointModelPY" || joint_type == "JointModelPZ" ||
          joint_type == "JointModelPrismaticUnaligned") {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Joint '%s' is linear, linear drives are not yet supported by the parameters.", joint.c_str());
        return controller_interface::CallbackReturn::FAILURE;
      }
      // Pinocchio stores the angle of a continuous joint as cosine and sine
      if (joint_model.nq() == 2) {
        RCLCPP_DEBUG(get_node()->get_logger(), "Joint '%s' of group '%s': continuous", joint.c_str(),
                     group_name.c_str());
        continuous_joints_.push_back(joint);
      } else {
        RCLCPP_DEBUG(get_node()->get_logger(), "Joint '%s' of group '%s': position-restricted", joint.c_str(),
                     group_name.c_str());
        restricted_joints_.push_back(joint);
      }
    }
  }

  const Eigen::Index restricted_count = static_cast<Eigen::Index>(restricted_joints_.size());
  p_lo_ = Eigen::VectorXd::Zero(restricted_count);
  p_hi_ = Eigen::VectorXd::Zero(restricted_count);
  position_margin_inv_ = Eigen::VectorXd::Zero(restricted_count);
  tau_limit_ = Eigen::VectorXd::Zero(restricted_count);
#ifndef NDEBUG
  tau_ = Eigen::VectorXd::Zero(restricted_count);
#endif
  for (Eigen::Index r = 0; r < restricted_count; r++) {
    const std::string& joint = restricted_joints_[static_cast<std::size_t>(r)];
    const int q_idx = robot_model.joints[robot_model.getJointId(joint)].idx_q();
    const double p_min = robot_model.lowerPositionLimit[q_idx];
    const double p_max = robot_model.upperPositionLimit[q_idx];
    const double margin = joint_group.at(joint)->position_margin_ang;
    if (!std::isfinite(p_min) || !std::isfinite(p_max) || !(p_min + margin < p_max - margin)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Joint '%s' needs finite position limits with room for motion.",
                   joint.c_str());
      return controller_interface::CallbackReturn::FAILURE;
    }
    p_lo_[r] = p_min + margin;
    p_hi_[r] = p_max - margin;
    position_margin_inv_[r] = 1.0 / margin;
    RCLCPP_INFO(get_node()->get_logger(),
                "Position limits of '%s': [%.3f, %.3f], pushed back below %.3f and above %.3f", joint.c_str(), p_min,
                p_max, p_lo_[r], p_hi_[r]);
  }

  const Eigen::Index joint_count = static_cast<Eigen::Index>(num_joints());
  const Eigen::Index continuous_count = joint_count - restricted_count;
  // The entries of the continuous joints in sigma_ stay 0
  sigma_ = Eigen::VectorXd::Zero(joint_count);
  d_weight_ = Eigen::VectorXd::Zero(joint_count);
  v_start_ = Eigen::VectorXd::Zero(joint_count);
  velocity_margin_inv_ = Eigen::VectorXd::Zero(joint_count);
  damping_ = Eigen::VectorXd::Zero(joint_count);
  t_ = Eigen::VectorXd::Zero(joint_count);
  for (Eigen::Index i = 0; i < joint_count; i++) {
    const bool is_restricted = i >= continuous_count;
    const std::string& joint = is_restricted ? restricted_joints_[static_cast<std::size_t>(i - continuous_count)] :
                                               continuous_joints_[static_cast<std::size_t>(i)];
    const JointGroup& group = *joint_group.at(joint);
    damping_[i] = group.damping;
    const int v_idx = robot_model.joints[robot_model.getJointId(joint)].idx_v();
    const double velocity_limit = robot_model.velocityLimit[v_idx];
    const double effort_limit = robot_model.effortLimit[v_idx];
    // Without a <limit> tag the model reports both limits as infinite
    if (!std::isfinite(effort_limit) || !(effort_limit > 0.0) || !std::isfinite(velocity_limit) ||
        !(velocity_limit > 0.0)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Joint '%s' needs a finite, positive effort and velocity limit.",
                   joint.c_str());
      return controller_interface::CallbackReturn::FAILURE;
    }
    if (is_restricted) {
      const Eigen::Index r = i - continuous_count;
      tau_limit_[r] = group.position_max_effort_rel * effort_limit;
      // tau_limit * sigma^2 has the stiffness 2 * tau_limit / margin at |sigma| = 1
      RCLCPP_INFO(get_node()->get_logger(), "Position limit effort of '%s': %.3f of %.3f, stiffness at most %.1f",
                  joint.c_str(), tau_limit_[r], effort_limit, 2.0 * tau_limit_[r] * position_margin_inv_[r]);
    }

    v_start_[i] = group.max_velocity_ang;
    if (!(v_start_[i] < velocity_limit)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Joint '%s' needs max_velocity_ang below its velocity limit %.3f.",
                   joint.c_str(), velocity_limit);
      return controller_interface::CallbackReturn::FAILURE;
    }
    velocity_margin_inv_[i] = 1.0 / (velocity_limit - v_start_[i]);
    RCLCPP_INFO(get_node()->get_logger(), "Velocity limit of '%s': %.3f, damped above %.3f", joint.c_str(),
                velocity_limit, v_start_[i]);
  }

  if (!read_drive_joints()) {
    return controller_interface::CallbackReturn::FAILURE;
  }

  preserved_gains_pid_.clear();
  preserved_gains_pid_.reserve(3 * num_joints());

  if (get_update_rate() == 0) {
    RCLCPP_ERROR(get_node()->get_logger(), "The velocity limit release needs a known update rate.");
    return controller_interface::CallbackReturn::FAILURE;
  }
  velocity_release_alpha_ =
      1.0 - std::exp(-1.0 / (static_cast<double>(get_update_rate()) * params_.velocity_release_time));
  RCLCPP_DEBUG(get_node()->get_logger(), "Velocity limit release: %.3f s, %.5f per update at %u Hz",
               params_.velocity_release_time, velocity_release_alpha_, get_update_rate());

  if (params_.enable_introspection) {
    RCLCPP_INFO(get_node()->get_logger(), "Configuring ROS2control Introspection for internal state monitoring.");
    for (Eigen::Index r = 0; r < restricted_count; r++) {
      const std::string& joint = restricted_joints_[static_cast<std::size_t>(r)];
      REGISTER_ROS2_CONTROL_INTROSPECTION("sigma_" + joint, &sigma_[continuous_count + r]);
#ifndef NDEBUG
      REGISTER_ROS2_CONTROL_INTROSPECTION("tau_" + joint, &tau_[r]);
#endif
    }
    for (Eigen::Index i = 0; i < joint_count; i++) {
      const std::string& joint = i < continuous_count ?
                                     continuous_joints_[static_cast<std::size_t>(i)] :
                                     restricted_joints_[static_cast<std::size_t>(i - continuous_count)];
      REGISTER_ROS2_CONTROL_INTROSPECTION("t_" + joint, &t_[i]);
    }
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
FreeDriveController::on_cleanup([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  if (params_.enable_introspection) {
    RCLCPP_INFO(get_node()->get_logger(), "Unconfiguring ROS2control Introspection.");
    // BUGFIX IN ROS2CONTROL !  UNREGISTER_ROS2_CONTROL_INTROSPECTION uses DEFAULT_REGISTRY_KEY unqualified
    using hardware_interface::DEFAULT_REGISTRY_KEY;
    for (const std::string& joint : restricted_joints_) {
      UNREGISTER_ROS2_CONTROL_INTROSPECTION("sigma_" + joint);
#ifndef NDEBUG
      UNREGISTER_ROS2_CONTROL_INTROSPECTION("tau_" + joint);
#endif
    }
    for (const std::vector<std::string>* joints : { &continuous_joints_, &restricted_joints_ }) {
      for (const std::string& joint : *joints) {
        UNREGISTER_ROS2_CONTROL_INTROSPECTION("t_" + joint);
      }
    }
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
FreeDriveController::on_activate([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  // INDIVIDUAL claims keep the claimed order, so the interfaces are accessed by index
  const std::size_t joint_count = num_joints();
  if (command_interfaces_.size() != 6 * joint_count || state_interfaces_.size() != 2 * joint_count) {
    RCLCPP_ERROR(get_node()->get_logger(), "Got %zu command and %zu state interfaces, expected %zu and %zu.",
                 command_interfaces_.size(), state_interfaces_.size(), 6 * joint_count, 2 * joint_count);
    return controller_interface::CallbackReturn::FAILURE;
  }

  // FAILURE calls neither on_deactivate nor on_error, so restore before each return
  preserved_gains_pid_.clear();
  auto command_it = command_interfaces_.begin() + static_cast<std::ptrdiff_t>(joint_count);

  // Zero velocity, so the d gain only damps
  for (std::size_t i = 0; i < joint_count; i++, ++command_it) {
    if (!command_it->set_value(0.0)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to write '%s'.", command_it->get_name().c_str());
      restore_control();
      return controller_interface::CallbackReturn::FAILURE;
    }
  }

  // Preserve and replace all p, then i, then d gains: damping only
  for (const bool is_d_gain : { false, false, true }) {
    for (std::size_t i = 0; i < joint_count; i++, ++command_it) {
      const double freedrive_gain = is_d_gain ? damping_[static_cast<Eigen::Index>(i)] : 0.0;
      const std::optional<double> gain = duatic::controllers::compat::try_get_value(*command_it);
      // The hardware does not sanitize gains, a non-finite one would be restored
      if (!gain.has_value() || !std::isfinite(gain.value())) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to read a finite value from '%s'.",
                     command_it->get_name().c_str());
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

  // The damping needs a positive preserved d gain to rise to
  for (std::size_t i = 0; i < joint_count; i++) {
    // Fifth block: d gains, prefixed with the drive name
    const std::string& drive = command_interfaces_[4 * joint_count + i].get_prefix_name();
    const double preserved_d_gain = preserved_gains_pid_[2 * joint_count + i];
    if (!(preserved_d_gain > 0.0)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Drive '%s' has no positive d gain to damp with.", drive.c_str());
      restore_control();
      return controller_interface::CallbackReturn::FAILURE;
    }
  }

  // No velocity limit release carried over from an earlier activation
  t_.setZero();

  // No torque on top of the gravity compensation
  for (; command_it != command_interfaces_.end(); ++command_it) {
    if (!command_it->set_value(0.0)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to write '%s'.", command_it->get_name().c_str());
      restore_control();
      return controller_interface::CallbackReturn::FAILURE;
    }
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
FreeDriveController::on_deactivate([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  restore_control();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FreeDriveController::on_error(const rclcpp_lifecycle::State& previous_state)
{
  restore_control();
  // Ends unconfigured without on_cleanup, so unregister the introspection here
  return on_cleanup(previous_state);
}

void FreeDriveController::restore_control()
{
  // Index access needs the full claim, missing e.g. on_error while not active
  if (command_interfaces_.size() != 6 * num_joints() || state_interfaces_.size() != 2 * num_joints()) {
    return;
  }
  assert(preserved_gains_pid_.size() <= 3 * num_joints() && "preserved gains must not exceed 3 per joint");

  // Hold the measured positions, joints still with their own p gain keep their target
  const std::size_t replaced = std::min(num_joints(), preserved_gains_pid_.size());
  auto command_it = command_interfaces_.begin();
  auto state_it = state_interfaces_.begin();
  for (std::size_t i = 0; i < replaced; i++, ++command_it, ++state_it) {
    const std::optional<double> position = duatic::controllers::compat::try_get_value(*state_it);
    if (!position.has_value() || !std::isfinite(position.value())) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to read a finite value from '%s', its position is not tracked.",
                   state_it->get_name().c_str());
    } else if (!command_it->set_value(position.value())) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to neutralize '%s', its position is not tracked.",
                   command_it->get_name().c_str());
    } else {
      continue;
    }
    // A stale target would make the joint jump, so its p and i gains stay 0
    for (const std::size_t gain : { i, num_joints() + i }) {
      if (gain < preserved_gains_pid_.size()) {
        preserved_gains_pid_[gain] = 0.0;
      }
    }
  }

  command_it = command_interfaces_.begin() + static_cast<std::ptrdiff_t>(2 * num_joints());  // velocities stay zero
  for (const double gain : preserved_gains_pid_) {
    if (!command_it->set_value(gain)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to restore '%s'.", command_it->get_name().c_str());
    }
    ++command_it;
  }
  preserved_gains_pid_.clear();

  // No torque on top of the gravity compensation
  for (command_it = command_interfaces_.begin() + static_cast<std::ptrdiff_t>(5 * num_joints());
       command_it != command_interfaces_.end(); ++command_it) {
    if (!command_it->set_value(0.0)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to clear '%s'.", command_it->get_name().c_str());
    }
  }
}

bool FreeDriveController::read_drive_joints()
{
  std::vector<std::string> joints = continuous_joints_;
  joints.insert(joints.end(), restricted_joints_.begin(), restricted_joints_.end());
  const Eigen::Index joint_count = static_cast<Eigen::Index>(joints.size());

  // Drive torques (columns) to joint torques (rows), identity unless published
  Eigen::MatrixXd coupling = Eigen::MatrixXd::Identity(joint_count, joint_count);

  std::vector<hardware_interface::HardwareInfo> hardware;
  try {
    hardware = hardware_interface::parse_control_resources_from_urdf(get_robot_description());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse the hardware from the robot description: %s", e.what());
    return false;
  }

  // Own node, so the parameter client does not block the executor of the controller manager
  const auto client_node = std::make_shared<rclcpp::Node>(
      std::string(get_node()->get_name()) + "_coupling_client", get_node()->get_namespace(),
      rclcpp::NodeOptions().use_global_arguments(false).start_parameter_services(false));
  for (const auto& info : hardware) {
    const bool handles_joint = std::any_of(info.joints.begin(), info.joints.end(), [&joints](const auto& joint) {
      return std::find(joints.begin(), joints.end(), joint.name) != joints.end();
    });
    if (!handles_joint) {
      continue;
    }

    // The controller manager names the node of a hardware component after it in lower case
    std::string node_name = info.name;
    std::transform(node_name.begin(), node_name.end(), node_name.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    rclcpp::SyncParametersClient client(client_node, node_name);
    if (!client.wait_for_service(service_timeout)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Hardware node '%s' of '%s' is not reachable", node_name.c_str(),
                   info.name.c_str());
      return false;
    }
    std::vector<std::string> hardware_joints;
    std::vector<double> matrix;
    try {
      if (!client.has_parameter("torque_coupling.matrix")) {
        RCLCPP_INFO(get_node()->get_logger(),
                    "Hardware '%s' publishes no torque coupling, each drive turns its own joint", info.name.c_str());
        continue;
      }
      // Without an answer in time no values are returned, so at() throws
      const auto values =
          client.get_parameters({ "torque_coupling.joints", "torque_coupling.matrix" }, service_timeout);
      hardware_joints = values.at(0).as_string_array();
      matrix = values.at(1).as_double_array();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to read the torque coupling of '%s': %s", info.name.c_str(),
                   e.what());
      return false;
    }
    const std::size_t hardware_joint_count = hardware_joints.size();
    if (matrix.size() != hardware_joint_count * hardware_joint_count) {
      RCLCPP_ERROR(get_node()->get_logger(), "Torque coupling of '%s' has %zu entries for %zu joints",
                   info.name.c_str(), matrix.size(), hardware_joint_count);
      return false;
    }

    // The drives are named after their joints, so drive k is the drive of joints[k]
    for (Eigen::Index k = 0; k < joint_count; k++) {
      const auto drive = std::find(hardware_joints.begin(), hardware_joints.end(), joints[static_cast<std::size_t>(k)]);
      if (drive == hardware_joints.end()) {
        continue;
      }
      const std::size_t hardware_drive = static_cast<std::size_t>(drive - hardware_joints.begin());
      coupling(k, k) = 0.0;
      for (std::size_t j = 0; j < hardware_joint_count; j++) {
        const double factor = matrix[j * hardware_joint_count + hardware_drive];
        if (!std::isfinite(factor)) {
          RCLCPP_ERROR(get_node()->get_logger(), "Torque coupling of '%s' has a non-finite entry", info.name.c_str());
          return false;
        }
        if (factor == 0.0) {
          continue;
        }
        const auto joint = std::find(joints.begin(), joints.end(), hardware_joints[j]);
        if (joint == joints.end()) {
          RCLCPP_ERROR(get_node()->get_logger(), "Drive '%s' also turns joint '%s', which has to be controlled",
                       joints[static_cast<std::size_t>(k)].c_str(), hardware_joints[j].c_str());
          return false;
        }
        const Eigen::Index i = static_cast<Eigen::Index>(joint - joints.begin());
        coupling(i, k) = factor;
        if (i != k) {
          RCLCPP_DEBUG(get_node()->get_logger(), "Drive '%s' also turns joint '%s' (factor %g)",
                       joints[static_cast<std::size_t>(k)].c_str(), joints[static_cast<std::size_t>(i)].c_str(),
                       factor);
        }
      }
    }
  }

  drive_joints_ = (coupling.array() != 0.0).cast<double>().matrix();
  for (Eigen::Index k = 0; k < joint_count; k++) {
    if (drive_joints_.col(k).isZero()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Drive '%s' turns none of the controlled joints",
                   joints[static_cast<std::size_t>(k)].c_str());
      return false;
    }
  }
  if (!drive_joints_.isIdentity()) {
    RCLCPP_INFO_STREAM(get_node()->get_logger(), "Joints (rows) turned by the drives (columns) in claim order:\n"
                                                     << drive_joints_);
  }
  return true;
}

bool FreeDriveController::read_states()
{
  // The positions of the restricted joints are directly followed by the velocities of all joints
  const std::size_t continuous_count = continuous_joints_.size();
  auto state_it = state_interfaces_.begin() + static_cast<std::ptrdiff_t>(continuous_count);
  for (Eigen::VectorXd* values : { &sigma_, &d_weight_ }) {
    double* const end = values->data() + values->size();
    for (double* value = values->data() + (values == &sigma_ ? continuous_count : 0); value != end; ++value) {
      const std::optional<double> reading = duatic::controllers::compat::try_get_value(*state_it);
      // A non-finite reading would reach the drives as d gain, which the hardware does not sanitize
      if (!reading.has_value() || !std::isfinite(reading.value())) {
        RCLCPP_ERROR(get_node()->get_logger(), "Failed to read a finite value from '%s'.",
                     state_it->get_name().c_str());
        return false;
      }
      *value = reading.value();
      ++state_it;
    }
  }
  assert(state_it == state_interfaces_.end() && "all velocities must be read");
  return true;
}

double FreeDriveController::drive_damping(const Eigen::Index drive) const
{
  const std::size_t joint_count = num_joints();
  assert(preserved_gains_pid_.size() == 3 * joint_count && "the preserved gains are only available while active");
  // The d gains follow all p and i gains
  const double preserved_d_gain = preserved_gains_pid_[2 * joint_count + static_cast<std::size_t>(drive)];

  const double weight = (drive_joints_.col(drive).array() * d_weight_.array()).maxCoeff();
  // From the minimum up to the tuned damping, never below the minimum
  const double damping = damping_[drive];
  return std::max(damping, damping + (preserved_d_gain - damping) * weight);
}

controller_interface::return_type FreeDriveController::update([[maybe_unused]] const rclcpp::Time& time,
                                                              [[maybe_unused]] const rclcpp::Duration& period)
{
  if (!read_states()) {
    return controller_interface::return_type::ERROR;
  }
  // Velocities stay 0 from on_activate, position targets do not matter while the p gains are 0
  const Eigen::Index joint_count = sigma_.size();
  const Eigen::Index restricted_count = p_lo_.size();
  const Eigen::Index continuous_count = joint_count - restricted_count;

  // position limits
  // Positions turn into the push direction: 0 inside the margins, +1 at the lower and -1 at the upper limit
  Eigen::VectorBlock<Eigen::VectorXd> sigma = sigma_.tail(restricted_count);
  sigma.array() = ((p_lo_ - sigma).array() * position_margin_inv_.array()).max(0.0).min(1.0) -
                  ((sigma - p_hi_).array() * position_margin_inv_.array()).max(0.0).min(1.0);

  // velocity limits
  // Velocities turn into a weight rising smoothly from 0 at max_velocity_ang to 1 at the limit
  d_weight_.array() = ((d_weight_.array().abs() - v_start_.array()) * velocity_margin_inv_.array()).max(0.0).min(1.0);
  d_weight_.array() = d_weight_.array().square() * (3.0 - 2.0 * d_weight_.array());
  // t rises at once and fades with the release time, so the damping holds between pushes
  t_ = d_weight_.cwiseMax(t_ + velocity_release_alpha_ * (d_weight_ - t_));

  // damping
  // The larger weight distributes the d gain to the drives
  d_weight_ = t_.cwiseMax(sigma_.cwiseAbs());

  // Fifth block: one d gain per drive
  auto command_it = command_interfaces_.begin() + static_cast<std::ptrdiff_t>(4 * joint_count);
  for (Eigen::Index drive = 0; drive < joint_count; drive++, ++command_it) {
    if (!command_it->set_value(drive_damping(drive))) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to write '%s'.", command_it->get_name().c_str());
      return controller_interface::return_type::ERROR;
    }
  }

  // Sixth block: efforts, never written for the continuous joints while active
  command_it += static_cast<std::ptrdiff_t>(continuous_count);
  for (Eigen::Index r = 0; r < restricted_count; r++, ++command_it) {
    // Quadratic push-back
    const double tau = tau_limit_[r] * sigma[r] * std::abs(sigma[r]);
#ifndef NDEBUG
    tau_[r] = tau;
#endif
    if (!command_it->set_value(tau)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to write '%s'.", command_it->get_name().c_str());
      return controller_interface::return_type::ERROR;
    }
  }

  return controller_interface::return_type::OK;
}

}  // namespace duatic::controllers

PLUGINLIB_EXPORT_CLASS(duatic::controllers::FreeDriveController, controller_interface::ControllerInterface)
