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
#include <duatic_controllers/force_torque_broadcaster.hpp>

#include <cassert>
#include <cmath>
#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pinocchio/algorithm/check-data.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>  // pinocchio::computeGeneralizedGravity
#include <pinocchio/parsers/urdf.hpp>
#include <duatic_controllers/ros2_control_compat.hpp>

#include "pluginlib/class_list_macros.hpp"

namespace duatic::controllers
{
namespace
{
// squared lower level of the torque scaling lengths per lambda_regularization;
// bounds the damping of torque pivots to a relative (1 / 100)^2 for any lambda
constexpr double kTorquePivotPerLambda = 100.0;

/**
 * @brief Solves A x = b by LDL^T with diagonal pivoting, raising weak pivots smoothly to at least lambda.
 * @param A Symmetric matrix, only its lower triangle is read; overwritten by the factors.
 * @param lambda Minimum pivot, in the units of A.
 * @param x Right-hand side b on entry, solution on return.
 * @param transpositions Workspace, the pivoting on return.
 * @pre A is square, and x and transpositions have its size.
 */
void solve_modified_ldlt(Eigen::MatrixXd& A, const double lambda, Eigen::VectorXd& x,
                         Eigen::Transpositions<Eigen::Dynamic, Eigen::Dynamic, Eigen::Index>& transpositions)
{
  const Eigen::Index size = x.size();
  assert((A.rows() == size) && (A.cols() == size) && "A must be square and match x");
  assert((transpositions.size() == size) && "transpositions size");

  for (Eigen::Index k = 0; k < size; k++) {
    const Eigen::Index remaining = size - k - 1;

    // pivot on the largest remaining diagonal, swapping its row and column into k within the lower triangle
    Eigen::Index pivot = 0;
    A.diagonal().tail(size - k).maxCoeff(&pivot);
    pivot += k;
    transpositions.indices()[k] = pivot;
    if (pivot != k) {
      A.row(k).head(k).swap(A.row(pivot).head(k));
      A.col(k).tail(size - pivot - 1).swap(A.col(pivot).tail(size - pivot - 1));
      std::swap(A(k, k), A(pivot, pivot));
      for (Eigen::Index i = k + 1; i < pivot; i++) {
        std::swap(A(i, k), A(pivot, i));
      }
    }

    // d + lambda^2 / (d + lambda) is lambda at d = 0 and fades to d for d >> lambda
    const double d_raw = std::max(A(k, k), 0.0);
    const double d = d_raw + lambda * lambda / (d_raw + lambda);
    A(k, k) = d;

    // Schur complement of the remaining block, then the column of L
    A.bottomRightCorner(remaining, remaining)
        .selfadjointView<Eigen::Lower>()
        .rankUpdate(A.col(k).tail(remaining), -1.0 / d);
    A.col(k).tail(remaining) /= d;
  }

  // P A P^T = L D L^T
  x = transpositions * x;
  A.triangularView<Eigen::UnitLower>().solveInPlace(x);
  x.array() /= A.diagonal().array();
  A.triangularView<Eigen::UnitLower>().transpose().solveInPlace(x);
  x = transpositions.transpose() * x;
}
}  // namespace

ForceTorqueBroadcaster::ForceTorqueBroadcaster()
  : controller_interface::ControllerInterface(), params_(std::make_shared<force_torque_broadcaster::Params>())
{
}

controller_interface::InterfaceConfiguration ForceTorqueBroadcaster::command_interface_configuration() const
{
  return controller_interface::InterfaceConfiguration{ controller_interface::interface_configuration_type::NONE };
}

controller_interface::InterfaceConfiguration ForceTorqueBroadcaster::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  assert((robot_model_.names[0] == "universe") && "joint 0 is expected to be Pinocchio's universe joint");
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  // same order as in read_states()
  for (const char* interface : { hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_EFFORT }) {
    for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(robot_model_.njoints); j++) {
      config.names.emplace_back(robot_model_.names[j] + "/" + interface);
      RCLCPP_DEBUG(get_node()->get_logger(), "Require state interface %s", config.names.back().c_str());
    }
  }
  return config;
}

controller_interface::CallbackReturn ForceTorqueBroadcaster::on_init()
{
  try {
    param_listener_ = std::make_unique<force_torque_broadcaster::ParamListener>(get_node());
    param_listener_->refresh_dynamic_parameters();
    *params_ = param_listener_->get_params();
  } catch (const std::exception& e) {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Exception during controller init: " << e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
ForceTorqueBroadcaster::on_configure([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  // the sensors reference params_, which the update below replaces
  sensors_.clear();
  // an error transition skips on_cleanup(); unregister with the previous params_, before they get replaced
  unregister_introspection();

  // update parameters
  try {
    param_listener_->refresh_dynamic_parameters();
    *params_ = param_listener_->get_params();
  } catch (const std::exception& e) {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Exception during controller configuration: " << e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(get_node()->get_logger(), "Load robot model from description");
  robot_model_ = pinocchio::Model();  // the parser appends to a non-empty model
  try {
    pinocchio::urdf::buildModelFromXML(get_robot_description(), robot_model_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(), "Failed to build the robot model: " << e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  // read_states() reads one position and torque per joint directly into q_ and tau_, which requires 1-DOF joints
  for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(robot_model_.njoints); j++) {
    if ((robot_model_.joints[j].nq() != 1) || (robot_model_.joints[j].nv() != 1)) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Joint '%s' is not a 1-DOF joint with a single position and velocity. Abort configuration.",
                   robot_model_.names[j].c_str());
      return controller_interface::CallbackReturn::FAILURE;
    }
  }
  // state_interface_configuration() relies on this
  assert((robot_model_.names[0] == "universe") && "joint 0 is expected to be Pinocchio's universe joint");
  // joints get consecutive q/v indices in model order, so the joint with q/v index idx is joint idx + 1
  assert((robot_model_.nq == robot_model_.nv) && (robot_model_.nv == robot_model_.njoints - 1) &&
         "all joints are 1-DOF, so nq, nv and njoints-1 must all agree");

  const std::string& reference_frame = params_->reference_frame;
  if (!robot_model_.existFrame(reference_frame)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Reference frame '%s' not found in Pinocchio model. Abort configuration.",
                 reference_frame.c_str());
    return controller_interface::CallbackReturn::FAILURE;
  }
  reference_frame_idx_ = robot_model_.getFrameId(reference_frame);

  // create the sensors, in sensor_names order, and mark the joints on their chains: the ancestors of the sensor and
  // the reference frame, without their common part towards the root
  std::vector<bool> chain_joints(static_cast<std::size_t>(robot_model_.njoints), false);  // by joint id
  // the joints moving a frame, from its parent joint up to, but excluding, the root
  const auto ancestor_joints = [this](const pinocchio::FrameIndex frame_idx) {
    std::vector<pinocchio::JointIndex> joints;
    for (pinocchio::JointIndex j = robot_model_.frames[frame_idx].parentJoint; j != 0; j = robot_model_.parents[j]) {
      joints.push_back(j);
    }
    return joints;
  };
  const std::vector<pinocchio::JointIndex> reference_joints = ancestor_joints(reference_frame_idx_);
  sensors_.reserve(params_->sensor_names.size());
  for (const std::string& sensor_name : params_->sensor_names) {
    const auto sensor_params_it = params_->sensors.sensor_names_map.find(sensor_name);
    // the parameter library guarantees a map entry for each sensor name
    assert((sensor_params_it != params_->sensors.sensor_names_map.end()) && "sensor name missing in the sensor map");
    Sensor& sensor = sensors_.emplace_back(sensor_params_it->second);
    const std::string& sensor_frame = sensor.params.sensor_frame;
    if (!robot_model_.existFrame(sensor_frame)) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Sensor frame '%s' of sensor '%s' not found in Pinocchio model. Abort configuration.",
                   sensor_frame.c_str(), sensor_name.c_str());
      return controller_interface::CallbackReturn::FAILURE;
    }

    // the virtual sensor frame, attached to sensor_frame at the sensor_position offset
    const std::string virtual_frame_base = std::string(get_node()->get_name()) + "/" + sensor_name;
    std::string virtual_frame = virtual_frame_base;
    for (unsigned int count = 1; robot_model_.existFrame(virtual_frame); count++) {
      virtual_frame = virtual_frame_base + "_" + std::to_string(count);
    }
    const std::vector<double>& position = sensor.params.sensor_position;
    assert((position.size() == 3) && "the parameter library guarantees a fixed size");
    const pinocchio::SE3 sensor_offset(Eigen::Matrix3d::Identity(),
                                       Eigen::Vector3d(position[0], position[1], position[2]));
    const pinocchio::FrameIndex parent_frame_idx = robot_model_.getFrameId(sensor_frame);
    const pinocchio::Frame& parent_frame = robot_model_.frames[parent_frame_idx];
    sensor.sensor_frame_idx =
        robot_model_.addFrame(pinocchio::Frame(virtual_frame, parent_frame.parentJoint, parent_frame_idx,
                                               parent_frame.placement * sensor_offset, pinocchio::OP_FRAME));

    std::vector<pinocchio::JointIndex> sensor_chain = ancestor_joints(sensor.sensor_frame_idx);
    std::vector<pinocchio::JointIndex> reference_chain = reference_joints;
    while (!sensor_chain.empty() && !reference_chain.empty() && (sensor_chain.back() == reference_chain.back())) {
      sensor_chain.pop_back();
      reference_chain.pop_back();
    }
    if (sensor_chain.empty() && reference_chain.empty()) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "No joint between reference_frame '%s' and sensor_frame '%s' of sensor '%s'. Abort configuration.",
                   reference_frame.c_str(), sensor_frame.c_str(), sensor_name.c_str());
      return controller_interface::CallbackReturn::FAILURE;
    }

    RCLCPP_INFO(get_node()->get_logger(),
                "Sensor '%s' at frame '%s', chain between reference_frame '%s' and sensor_frame '%s':",
                sensor_name.c_str(), virtual_frame.c_str(), reference_frame.c_str(), sensor_frame.c_str());
    for (const std::vector<pinocchio::JointIndex>* chain : { &sensor_chain, &reference_chain }) {
      for (const pinocchio::JointIndex j : *chain) {
        chain_joints[j] = true;
        RCLCPP_INFO(get_node()->get_logger(), " - %s", robot_model_.names[j].c_str());
      }
    }
  }

  // only the joints on a sensor chain take part in the wrench estimation
  active_joints_.clear();
  RCLCPP_INFO(get_node()->get_logger(), "Active joints of the wrench estimation:");
  for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(robot_model_.njoints); j++) {
    if (chain_joints[j]) {
      active_joints_.push_back(robot_model_.joints[j].idx_v());
      RCLCPP_INFO(get_node()->get_logger(), " - %s", robot_model_.names[j].c_str());
    }
  }

  // solve in the smaller dimension: least squares over the wrenches, or minimum norm over the joints
  const Eigen::Index wrench_size = 6 * static_cast<Eigen::Index>(sensors_.size());
  const Eigen::Index joint_size = static_cast<Eigen::Index>(active_joints_.size());
  solve_method_ = (wrench_size <= joint_size) ? SolveMethod::kLeastSquares : SolveMethod::kMinimumNorm;
  RCLCPP_INFO(get_node()->get_logger(), "Wrench solver: %s for %zu wrench components and %zu active joints",
              (solve_method_ == SolveMethod::kLeastSquares) ? "least squares" : "minimum norm", 6 * sensors_.size(),
              active_joints_.size());

  // the model is complete: preallocate everything the update uses
  robot_data_ = pinocchio::Data(robot_model_);
  if (!robot_model_.check(robot_data_)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Pinocchio data check failed, 'robot_data_' is not consistent with "
                                           "'robot_model_'");
    return controller_interface::CallbackReturn::ERROR;
  }
  q_ = pinocchio::neutral(robot_model_);
  tau_ = Eigen::VectorXd::Zero(robot_model_.nv);
  reference_jacobian_ = pinocchio::Data::Matrix6x::Zero(6, robot_model_.nv);
  sensor_jacobian_ = pinocchio::Data::Matrix6x::Zero(6, robot_model_.nv);
  jacobians_ = Eigen::MatrixXd::Zero(wrench_size, joint_size);
  active_tau_ = Eigen::VectorXd::Zero(joint_size);
  torque_residuals_ = Eigen::VectorXd::Zero(joint_size);
  const Eigen::Index solver_size = std::min(wrench_size, joint_size);
  solver_matrix_ = Eigen::MatrixXd::Zero(solver_size, solver_size);
  solver_vector_ = Eigen::VectorXd::Zero(solver_size);
  solver_transpositions_.resize(solver_size);
  wrenches_ = Eigen::VectorXd::Zero(wrench_size);
  residual_norm_ = 0.0;
  min_torque_scaling_length2_ = kTorquePivotPerLambda * params_->lambda_regularization;

  // the angular norm counts the revolute chain joints, so it is the same in every configuration, e.g. the neutral q_
  update_model();
  for (std::size_t i = 0; i < sensors_.size(); i++) {
    compute_relative_jacobian(i);
    const double angular_norm2 = jacobians_.middleRows<3>(6 * static_cast<Eigen::Index>(i) + 3).squaredNorm();
    sensors_[i].inverse_angular_norm2 = 1.0 / std::max(angular_norm2, 1.0);
  }

  // topics, all or none
  if (params_->topic_pub_frequency > 0.0) {
    topics_pub_period_ = rclcpp::Duration::from_seconds(1.0 / params_->topic_pub_frequency);
    const std::string topic_prefix =
        (params_->topic_prefix.empty() ? get_node()->get_name() : params_->topic_prefix) + "/";
    for (std::size_t i = 0; i < sensors_.size(); i++) {
      Sensor& sensor = sensors_[i];
      const std::string topic_sensor_prefix = topic_prefix + params_->sensor_names[i] + "/";
      sensor.wrench_pub = get_node()->create_publisher<WrenchStamped>(
          topic_sensor_prefix + params_->sensor_wrench_suffix, rclcpp::QoS(1).durability_volatile());
      sensor.wrench_pub_realtime =
          std::make_unique<realtime_tools::RealtimePublisher<WrenchStamped>>(sensor.wrench_pub);
      sensor.position_pub = get_node()->create_publisher<PointStamped>(
          topic_sensor_prefix + params_->sensor_position_suffix, rclcpp::QoS(1).durability_volatile());
      sensor.position_pub_realtime =
          std::make_unique<realtime_tools::RealtimePublisher<PointStamped>>(sensor.position_pub);
      // set once to avoid string copies at runtime
      sensor.wrench_msg.header.frame_id = reference_frame;
      sensor.position_msg.header.frame_id = reference_frame;
      RCLCPP_INFO(get_node()->get_logger(), "Sensor '%s' publishing on '%s' and '%s'", params_->sensor_names[i].c_str(),
                  sensor.wrench_pub->get_topic_name(), sensor.position_pub->get_topic_name());
    }
    external_torques_pub_ = get_node()->create_publisher<MeasuredTorques>(
        topic_prefix + params_->external_torques_suffix, rclcpp::QoS(1).durability_volatile());
    external_torques_pub_realtime_ =
        std::make_unique<realtime_tools::RealtimePublisher<MeasuredTorques>>(external_torques_pub_);
    // set once to avoid allocations at runtime
    external_torques_msg_.joints.assign(robot_model_.names.begin() + 1, robot_model_.names.end());
    external_torques_msg_.torques.assign(static_cast<std::size_t>(robot_model_.nv), 0.0);
    RCLCPP_INFO(get_node()->get_logger(), "Publishing external torques on '%s'",
                external_torques_pub_->get_topic_name());
  } else {
    topics_pub_period_ = rclcpp::Duration(0, 0);
    RCLCPP_INFO(get_node()->get_logger(), "Topic frequency is 0, publishing no topics");
  }

  // if enabled: registered introspection last, as the registered variables must not be resized afterwards
  register_introspection();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
ForceTorqueBroadcaster::on_cleanup([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  unregister_introspection();
  sensors_.clear();  // including their publishers
  external_torques_pub_realtime_.reset();
  external_torques_pub_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
ForceTorqueBroadcaster::on_activate([[maybe_unused]] const rclcpp_lifecycle::State& previous_state)
{
  // publish the topics on the first update, never if disabled
  topics_pub_next_time_ =
      (topics_pub_period_ > rclcpp::Duration(0, 0)) ? get_node()->now() : rclcpp::Time::max(RCL_ROS_TIME);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type ForceTorqueBroadcaster::update(const rclcpp::Time& time,
                                                                 [[maybe_unused]] const rclcpp::Duration& period)
{
  read_states();
  update_model();
  compensate_dynamics();
  switch (solve_method_) {
    case SolveMethod::kLeastSquares:
      estimate_wrenches_least_squares();
      break;
    case SolveMethod::kMinimumNorm:
      estimate_wrenches_minimum_norm();
      break;
  }

  // publish the topics at the requested frequency, but not faster than the update rate
  assert((time.get_clock_type() == RCL_ROS_TIME) && "time provided by the wrong time source");
  if (time >= topics_pub_next_time_) {
    publish_wrenches(time);
    publish_external_torques(time);
    topics_pub_next_time_ = std::max(time, topics_pub_next_time_ + topics_pub_period_);
  }

  return controller_interface::return_type::OK;
}

void ForceTorqueBroadcaster::register_introspection()
{
  if (!params_->enable_introspection) {
    return;
  }
  RCLCPP_INFO(get_node()->get_logger(), "Configuring ROS2control Introspection for joint positions, torques and the "
                                        "wrench residual.");
  for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(robot_model_.njoints); j++) {
    const Eigen::Index idx = static_cast<Eigen::Index>(j) - 1;
    REGISTER_ROS2_CONTROL_INTROSPECTION("q_" + robot_model_.names[j], &q_[idx]);
    REGISTER_ROS2_CONTROL_INTROSPECTION("tau_" + robot_model_.names[j], &tau_[idx]);
  }
  REGISTER_ROS2_CONTROL_INTROSPECTION("wrench_residual_norm", &residual_norm_);
}

void ForceTorqueBroadcaster::unregister_introspection()
{
  if (!params_->enable_introspection) {
    return;
  }
  RCLCPP_DEBUG(get_node()->get_logger(), "Unconfiguring ROS2control Introspection.");
  // BUGFIX IN ROS2CONTROL ! UNREGISTER_ROS2_CONTROL_INTROSPECTION uses DEFAULT_REGISTRY_KEY unqualified
  using hardware_interface::DEFAULT_REGISTRY_KEY;
  for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(robot_model_.njoints); j++) {
    UNREGISTER_ROS2_CONTROL_INTROSPECTION("q_" + robot_model_.names[j]);
    UNREGISTER_ROS2_CONTROL_INTROSPECTION("tau_" + robot_model_.names[j]);
  }
  UNREGISTER_ROS2_CONTROL_INTROSPECTION("wrench_residual_norm");
}

void ForceTorqueBroadcaster::read_states()
{
  // same order as in state_interface_configuration()
  auto interface_iter = state_interfaces_.begin();
  for (double& position : q_) {
    position = duatic::controllers::compat::require_value(*interface_iter);
    interface_iter++;
  }
  for (double& torque : tau_) {
    torque = duatic::controllers::compat::require_value(*interface_iter);
    interface_iter++;
  }
  assert((interface_iter == state_interfaces_.end()) && "not all state interfaces were read");
}

void ForceTorqueBroadcaster::update_model()
{
  pinocchio::computeJointJacobians(robot_model_, robot_data_, q_);  // includes the forward kinematics
  pinocchio::updateFramePlacements(robot_model_, robot_data_);
  // pinocchio writes only the columns of the supporting joints, the others stay zero from on_configure()
  pinocchio::getFrameJacobian(robot_model_, robot_data_, reference_frame_idx_, pinocchio::LOCAL_WORLD_ALIGNED,
                              reference_jacobian_);
}

void ForceTorqueBroadcaster::compensate_dynamics()
{
  // sign flip from the measured actuator torques to the torques applied from outside
  // TODO(pvonwirth) compensate Coriolis (rnea with zero acceleration), then inertia with a measured acceleration
  tau_ = pinocchio::computeGeneralizedGravity(robot_model_, robot_data_, q_) - tau_;
}

void ForceTorqueBroadcaster::compute_relative_jacobian(const std::size_t sensor_index)
{
  const pinocchio::SE3& reference_pose = robot_data_.oMf[reference_frame_idx_];
  const pinocchio::FrameIndex sensor_frame_idx = sensors_[sensor_index].sensor_frame_idx;
  sensor_jacobian_.setZero();  // pinocchio writes only the columns of the supporting joints
  pinocchio::getFrameJacobian(robot_model_, robot_data_, sensor_frame_idx, pinocchio::LOCAL_WORLD_ALIGNED,
                              sensor_jacobian_);
  const Eigen::Vector3d r = robot_data_.oMf[sensor_frame_idx].translation() - reference_pose.translation();

  // active joint columns minus the reference_frame motion at the sensor point, v + omega x r, in reference_frame axes
  const Eigen::Index row = 6 * static_cast<Eigen::Index>(sensor_index);
  for (std::size_t c = 0; c < active_joints_.size(); c++) {
    const Eigen::Index col = static_cast<Eigen::Index>(c);
    const Eigen::Index v = active_joints_[c];
    const Eigen::Vector3d linear = sensor_jacobian_.col(v).head<3>() - reference_jacobian_.col(v).head<3>() +
                                   r.cross(reference_jacobian_.col(v).tail<3>());
    const Eigen::Vector3d angular = sensor_jacobian_.col(v).tail<3>() - reference_jacobian_.col(v).tail<3>();
    jacobians_.block<3, 1>(row, col).noalias() = reference_pose.rotation().transpose() * linear;
    jacobians_.block<3, 1>(row + 3, col).noalias() = reference_pose.rotation().transpose() * angular;
  }
}

void ForceTorqueBroadcaster::assemble_wrench_problem()
{
  for (std::size_t i = 0; i < sensors_.size(); i++) {
    Sensor& sensor = sensors_[i];
    compute_relative_jacobian(i);

    // torque rows scaled to force units by the RMS lever arm, levelled off at sqrt(min_torque_scaling_length2_)
    const Eigen::Index row = 6 * static_cast<Eigen::Index>(i);
    const double linear_norm2 = jacobians_.middleRows<3>(row).squaredNorm();
    sensor.torque_scaling_length = std::sqrt(linear_norm2 * sensor.inverse_angular_norm2 + min_torque_scaling_length2_);
    jacobians_.middleRows<3>(row + 3) *= sensor.torque_scaling_length;
  }

  for (std::size_t c = 0; c < active_joints_.size(); c++) {
    active_tau_[static_cast<Eigen::Index>(c)] = tau_[active_joints_[c]];
  }
}

void ForceTorqueBroadcaster::estimate_wrenches_least_squares()
{
  assemble_wrench_problem();
  // J J^T w = J tau
  solver_matrix_.triangularView<Eigen::Lower>().setZero();
  solver_matrix_.selfadjointView<Eigen::Lower>().rankUpdate(jacobians_);
  solver_vector_.noalias() = jacobians_ * active_tau_;
  solve_modified_ldlt(solver_matrix_, params_->lambda_regularization, solver_vector_, solver_transpositions_);
  wrenches_ = solver_vector_;
  evaluate_residual();
  unscale_torques();
}

void ForceTorqueBroadcaster::estimate_wrenches_minimum_norm()
{
  assemble_wrench_problem();
  // J^T J v = tau, then w = J v lies in the range of J and has no unobservable component
  solver_matrix_.triangularView<Eigen::Lower>().setZero();
  solver_matrix_.selfadjointView<Eigen::Lower>().rankUpdate(jacobians_.transpose());
  solver_vector_ = active_tau_;
  solve_modified_ldlt(solver_matrix_, params_->lambda_regularization, solver_vector_, solver_transpositions_);
  wrenches_.noalias() = jacobians_ * solver_vector_;
  evaluate_residual();
  unscale_torques();
}

void ForceTorqueBroadcaster::evaluate_residual()
{
  torque_residuals_.noalias() = jacobians_.transpose() * wrenches_;
  torque_residuals_ -= active_tau_;
  residual_norm_ = torque_residuals_.norm();
}

void ForceTorqueBroadcaster::unscale_torques()
{
  for (std::size_t i = 0; i < sensors_.size(); i++) {
    wrenches_.segment<3>(6 * static_cast<Eigen::Index>(i) + 3) *= sensors_[i].torque_scaling_length;
  }
}

void ForceTorqueBroadcaster::publish_wrenches(const rclcpp::Time& stamp)
{
  const pinocchio::SE3& reference_pose = robot_data_.oMf[reference_frame_idx_];
  for (std::size_t i = 0; i < sensors_.size(); i++) {
    const Eigen::Index row = 6 * static_cast<Eigen::Index>(i);
    Sensor& sensor = sensors_[i];
    geometry_msgs::msg::Wrench& msg_wrench = sensor.wrench_msg.wrench;
    msg_wrench.force.x = wrenches_[row];
    msg_wrench.force.y = wrenches_[row + 1];
    msg_wrench.force.z = wrenches_[row + 2];
    msg_wrench.torque.x = wrenches_[row + 3];
    msg_wrench.torque.y = wrenches_[row + 4];
    msg_wrench.torque.z = wrenches_[row + 5];
    sensor.wrench_msg.header.stamp = stamp;
    duatic::controllers::compat::publish_rt(sensor.wrench_pub_realtime, sensor.wrench_msg);

    const Eigen::Vector3d position = reference_pose.actInv(robot_data_.oMf[sensor.sensor_frame_idx].translation());
    sensor.position_msg.point.x = position.x();
    sensor.position_msg.point.y = position.y();
    sensor.position_msg.point.z = position.z();
    sensor.position_msg.header.stamp = stamp;
    duatic::controllers::compat::publish_rt(sensor.position_pub_realtime, sensor.position_msg);
  }
}

void ForceTorqueBroadcaster::publish_external_torques(const rclcpp::Time& stamp)
{
  assert((external_torques_msg_.torques.size() == static_cast<std::size_t>(tau_.size())) &&  //
         "sized in on_configure()");
  Eigen::Map<Eigen::VectorXd>(external_torques_msg_.torques.data(), tau_.size()) = tau_;
  external_torques_msg_.header.stamp = stamp;
  duatic::controllers::compat::publish_rt(external_torques_pub_realtime_, external_torques_msg_);
}
}  // namespace duatic::controllers

// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(duatic::controllers::ForceTorqueBroadcaster, controller_interface::ControllerInterface)
