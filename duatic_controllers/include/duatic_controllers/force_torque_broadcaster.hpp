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

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <duatic_controller_msgs/msg/measured_torques.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>

// ROS2
#include <realtime_tools/realtime_publisher.hpp>

#include <Eigen/Core>      // NOLINT(build/include_order)
#include <Eigen/Cholesky>  // NOLINT(build/include_order)

// Pinocchio
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

// Project
#include <duatic_controllers/force_torque_broadcaster_parameters.hpp>

namespace duatic::controllers
{
/**
 * @brief Estimates the wrenches of virtual sensors that react against a common reference frame.
 *
 * Wrenches and joint torques are those applied to the robot from outside, not the actuator reactions.
 *
 * Compensates the rigid-body dynamics, low-passed, without joint accelerations; only joints between reference and
 * sensor frames carry wrenches.
 */
class ForceTorqueBroadcaster : public controller_interface::ControllerInterface
{
public:
  /// @brief Creates the broadcaster with default parameters.
  ForceTorqueBroadcaster();

  /**
   * @copydoc controller_interface::ControllerInterfaceBase::command_interface_configuration
   * @note None.
   */
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;

  /**
   * @copydoc controller_interface::ControllerInterfaceBase::state_interface_configuration
   * @note Position, then velocity, then effort interfaces of all model joints, each in model order.
   */
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  /**
   * @copydoc controller_interface::ControllerInterfaceBase::update
   * @note Returns ERROR if a state interface has no value.
   */
  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /// @copydoc controller_interface::ControllerInterfaceBase::on_init
  controller_interface::CallbackReturn on_init() override;

  /**
   * @copydoc rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::on_configure
   * @note Fails if the robot description cannot be loaded, a frame is unknown, a sensor has no joint to the
   *       reference frame, or a joint is not 1-DOF with a single position, e.g. a continuous joint.
   */
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

  /// @copydoc rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::on_cleanup
  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

  /**
   * @copydoc rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::on_activate
   * @note Fails if a state interface has no value.
   */
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

private:
  using MeasuredTorques = duatic_controller_msgs::msg::MeasuredTorques;
  using PointStamped = geometry_msgs::msg::PointStamped;
  using WrenchStamped = geometry_msgs::msg::WrenchStamped;

  std::unique_ptr<force_torque_broadcaster::ParamListener> param_listener_;
  std::shared_ptr<force_torque_broadcaster::Params> params_;

  /// @brief Configuration and output of a virtual sensor.
  struct Sensor
  {
    /// @brief Creates a sensor without frame and publisher.
    explicit Sensor(const force_torque_broadcaster::Params::Sensors::MapSensorNames& sensor_params)
      : params(sensor_params)
    {
    }

    const force_torque_broadcaster::Params::Sensors::MapSensorNames& params;  // entry of params_'s sensor map
    pinocchio::FrameIndex sensor_frame_idx = 0;  // added frame at the sensor_position offset of sensor_frame
    double torque_scaling_length = 1.0;          // [m] current scaling of the torque rows to force units
    double inverse_angular_norm2 = 1.0;          // 1 / max(revolute chain joints, 1)

    // publishers: none if topic_pub_frequency is 0
    rclcpp::Publisher<WrenchStamped>::SharedPtr wrench_pub;
    realtime_tools::RealtimePublisher<WrenchStamped>::UniquePtr wrench_pub_realtime;
    WrenchStamped wrench_msg;  // applied from outside, torque about the sensor point, reference_frame axes
    rclcpp::Publisher<PointStamped>::SharedPtr position_pub;
    realtime_tools::RealtimePublisher<PointStamped>::UniquePtr position_pub_realtime;
    PointStamped position_msg;  // sensor point in reference_frame
  };

  /// @brief Minimum period [ms] between log messages of the same kind from read_states() and update(), i.e. at most 10 Hz.
  static constexpr std::int64_t kUpdateLogThrottlePeriodMs = 100;

  /**
   * @brief Lower level of the torque scaling lengths per min_lever_arm.
   * @note Bounds the damping of torque directions to a relative (1 / 100)^2 for sensors with a revolute chain joint.
   */
  static constexpr double kTorqueFloorPerMinLeverArm = 100.0;

  /// @brief Whether the joint torques determine the wrenches, found in on_configure().
  enum class WrenchProblem
  {
    kOverdetermined = 0,   // 6 * sensors <= active joints, including the square case
    kUnderdetermined = 1,  // 6 * sensors > active joints
  };

  /// @brief Name and minimized quantity of each WrenchProblem, indexed by its underlying value.
  static constexpr std::array<const char*, 2> kWrenchProblemDescriptions = {
    "overdetermined, minimizing the joint torque error",
    "underdetermined, minimizing the norm of the wrenches explaining the joint torques",
  };

  std::vector<Sensor> sensors_;  // in sensor_names order

  pinocchio::Model robot_model_;
  pinocchio::Data robot_data_;
  pinocchio::FrameIndex reference_frame_idx_ = 0;
  std::vector<Eigen::Index> active_joints_;  // velocity indices of the joints on any sensor chain, ascending
  WrenchProblem wrench_problem_ = WrenchProblem::kOverdetermined;
  double min_torque_scaling_length2_ = 0.0;  // [m^2] squared lower level of the torque scaling lengths

  rclcpp::Publisher<MeasuredTorques>::SharedPtr external_torques_pub_;  // none if topic_pub_frequency is 0
  realtime_tools::RealtimePublisher<MeasuredTorques>::UniquePtr external_torques_pub_realtime_;
  MeasuredTorques external_torques_msg_;

  // external torque estimation
  double external_tau_cutoff_ = 0.0;      // [rad/s] cutoff of the first-order low-pass, from external_torque_bandwidth
  Eigen::VectorXd previous_v_;            // v_ of the previous update
  Eigen::MatrixXd previous_mass_matrix_;  // upper triangle of M of the previous update
  Eigen::VectorXd previous_torque_balance_;  // C v + g - tau_ of the previous update, sign flipped to outside
  Eigen::VectorXd velocity_change_;          // v_ - previous_v_, workspace
  Eigen::VectorXd inertial_tau_;  // (M + previous M)(v_ - previous_v_), twice the inertial impulse, workspace
  Eigen::VectorXd external_tau_;  // torques applied from outside, all joints

  // topic publication timing
  rclcpp::Duration topics_pub_period_{ 0, 0 };               // zero if disabled
  rclcpp::Time topics_pub_next_time_{ 0, 0, RCL_ROS_TIME };  // the activation time first

  Eigen::VectorXd q_;    // measured joint positions
  Eigen::VectorXd v_;    // measured joint velocities
  Eigen::VectorXd tau_;  // measured joint torques

  // wrench estimation workspace, sized in on_configure()
  pinocchio::Data::Matrix6x reference_jacobian_;  // reference_frame, world axes, set by update_model()
  pinocchio::Data::Matrix6x sensor_jacobian_;     // one sensor at a time, world axes
  Eigen::MatrixXd jacobians_;   // relative Jacobians of the active joints, 6 rows per sensor, reference_frame axes
  Eigen::VectorXd active_tau_;  // external_tau_ of the active joints
  Eigen::VectorXd torque_residuals_;  // active joint torques the wrenches do not explain
  double residual_norm_ = 0.0;        // norm of torque_residuals_, an indication of the estimation quality
  Eigen::MatrixXd solver_matrix_;     // Gram matrix of the smaller dimension, lower triangle
  double solver_damping_ = 0.0;       // [m^2] min_lever_arm squared, added to every eigenvalue of solver_matrix_
  Eigen::LLT<Eigen::MatrixXd, Eigen::Lower> solver_llt_;  // reads only the lower triangle of solver_matrix_
  Eigen::VectorXd joint_space_solution_;  // v of the underdetermined problem, w = J v; empty if overdetermined
  Eigen::VectorXd wrenches_;              // per sensor: force, then torque about the sensor point, reference_frame axes

  /**
   * @brief Registers q_ and external_tau_ per joint and residual_norm_ for ros2_control introspection.
   * @note Only if enabled in params_.
   */
  void register_introspection();

  /// @brief Unregisters q_, external_tau_ and residual_norm_ from ros2_control introspection, if enabled in params_.
  void unregister_introspection();

  /**
   * @brief Reads the joint positions into q_, the joint velocities into v_ and the joint torques into tau_.
   * @return False if a state interface has no value, leaving q_, v_ and tau_ partly read.
   */
  bool read_states();

  /// @brief Runs the joint pass of the dynamics for q_ and v_, then the placements of the reference and sensor frames
  /// and reference_jacobian_.
  void update_model();

  /**
   * @brief Computes the unscaled rows of jacobians_ of a sensor, in reference_frame axes.
   * @param sensor_index Index into sensors_.
   * @pre update_model() ran for q_.
   */
  void compute_relative_jacobian(std::size_t sensor_index);

  /**
   * @brief Updates external_tau_ from the dynamics over the update period, low-passed at external_tau_cutoff_.
   * @param period Time since the previous samples; zero holds the estimate.
   * @pre update_model() ran for q_ and v_; the previous samples are those of on_activate() or the previous update.
   */
  void estimate_external_torques(const rclcpp::Duration& period);

  /**
   * @brief Assembles the relative Jacobians, torque rows scaled to force units, and the active joint torques.
   * @pre update_model() and estimate_external_torques() ran for q_.
   */
  void assemble_wrench_problem();

  /**
   * @brief Solves (solver_matrix_ + solver_damping_ * I) x = vector in place.
   * @param vector Right-hand side of the solver size, overwritten by x.
   * @pre The lower triangle of solver_matrix_ holds a Gram matrix of the solver size; it is overwritten.
   */
  void solve_damped(Eigen::Ref<Eigen::VectorXd> vector);

  /// @brief Computes torque_residuals_ and residual_norm_ of the still scaled wrenches_, if introspection is enabled.
  void evaluate_residual();

  /// @brief Scales the torques in wrenches_ back from force units.
  void unscale_torques();

  /**
   * @brief Estimates wrenches_ fitting the active joint torques, each direction weighted by its accuracy.
   * @pre 6 * sensors <= active joints, and update_model() and estimate_external_torques() ran for q_.
   * @note Directions sensed through lever arms below min_lever_arm fade out smoothly; unobservable ones are zero.
   */
  void estimate_overdetermined_wrenches();

  /**
   * @brief Estimates wrenches_ fitting the active joint torques, each direction weighted by its accuracy.
   * @pre 6 * sensors > active joints, and update_model() and estimate_external_torques() ran for q_.
   * @note Directions sensed through lever arms below min_lever_arm fade out smoothly; unobservable ones are zero.
   */
  void estimate_underdetermined_wrenches();

  /**
   * @brief Publishes the sensor wrenches_ and the sensor points in reference_frame.
   * @param stamp Header stamp of the published messages.
   */
  void publish_wrenches(const rclcpp::Time& stamp);

  /**
   * @brief Publishes external_tau_.
   * @param stamp Header stamp of the published message.
   */
  void publish_external_torques(const rclcpp::Time& stamp);
};
}  // namespace duatic::controllers
