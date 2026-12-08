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

#include <memory>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <duatic_controller_msgs/msg/measured_torques.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>

// ROS2
#include <realtime_tools/realtime_publisher.hpp>

#include <Eigen/SVD>  // NOLINT(build/include_order)

// Pinocchio
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

// Project
#include <duatic_controllers/force_torque_broadcaster_parameters.hpp>

namespace duatic::controllers
{
/**
 * @brief Estimates a wrench from external joint torques, allocating memory only on construction.
 */
class WrenchSolver
{
public:
  using Jacobian = Eigen::Matrix<double, 6, Eigen::Dynamic>;
  using Wrench = Eigen::Matrix<double, 6, 1>;

  WrenchSolver() = default;
  /// @brief Preallocates the workspace for a model with nv velocity dimensions.
  explicit WrenchSolver(Eigen::Index nv);

  /**
   * @brief Solves J^T * wrench = tau_ext for the wrench, regularised by lambda.
   * @return False, leaving wrench unchanged, if J or tau_ext holds a non-finite value.
   */
  bool solve(const Jacobian& J, const Eigen::VectorXd& tau_ext, double lambda, bool use_svd_solver, Wrench& wrench);

private:
  Eigen::MatrixXd J_reg_;
  Eigen::JacobiSVD<Eigen::MatrixXd> svd_;
};

/**
 * @brief Estimates the wrenches of virtual sensors that react against a common reference frame.
 *
 * Wrenches and joint torques are those applied to the robot from outside, not the actuator reactions.
 *
 * Gravity compensates with the full robot model; only joints between reference and sensor frames carry wrenches.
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
   * @note Position, then effort interfaces of all model joints, each in model order.
   */
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  /**
   * @copydoc controller_interface::ControllerInterfaceBase::update
   * @throws duatic::controllers::exceptions::MissingInterfaceValue if a state interface has no value.
   */
  controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /// @copydoc controller_interface::ControllerInterfaceBase::on_init
  controller_interface::CallbackReturn on_init() override;

  /**
   * @copydoc rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::on_configure
   * @note Fails if a frame is unknown, a sensor has no joint to the reference frame, or a joint is not 1-DOF with
   *       a single position, e.g. a continuous joint.
   */
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

  /// @copydoc rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::on_cleanup
  controller_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

  /**
   * @copydoc rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::on_activate
   * @throws duatic::controllers::exceptions::MissingInterfaceValue if a state interface has no value.
   */
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

private:
  using MeasuredTorques = duatic_controller_msgs::msg::MeasuredTorques;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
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

    rclcpp::Publisher<WrenchStamped>::SharedPtr wrench_pub;
    realtime_tools::RealtimePublisher<WrenchStamped>::UniquePtr wrench_pub_realtime;
    WrenchStamped wrench_msg;  // applied from outside, torque about the sensor point, reference_frame axes

    rclcpp::Publisher<PoseStamped>::SharedPtr pose_pub;  // none if topic_pub_frequency is 0
    realtime_tools::RealtimePublisher<PoseStamped>::UniquePtr pose_pub_realtime;
    PoseStamped pose_msg;  // relative to reference_frame, frame_id set in on_configure()
  };

  std::vector<Sensor> sensors_;  // in sensor_names order, set at on_configure

  pinocchio::Model robot_model_;
  pinocchio::Data robot_data_;
  pinocchio::FrameIndex reference_frame_idx_ = 0;
  pinocchio::JointIndex wrench_root_ = 0;  // deepest joint shared by all sensor chains, or the universe

  rclcpp::Publisher<MeasuredTorques>::SharedPtr external_torques_pub_;  // none if topic_pub_frequency is 0
  realtime_tools::RealtimePublisher<MeasuredTorques>::UniquePtr external_torques_pub_realtime_;
  MeasuredTorques external_torques_msg_;  // joint names set in on_configure()

  // topic publication timing
  rclcpp::Duration topics_pub_period_{ 0, 0 };  // zero if disabled
  rclcpp::Time topics_pub_next_time_{ 0, 0, RCL_ROS_TIME };

  Eigen::VectorXd q_;    // measured joint positions
  Eigen::VectorXd tau_;  // measured joint torques, after compensate_dynamics() the torques applied from outside

  /// @brief Registers q_ and tau_ per joint for ros2_control introspection.
  void register_introspection();

  /// @brief Unregisters q_ and tau_ from ros2_control introspection, if enabled in params_.
  void unregister_introspection();

  /**
   * @brief Reads the joint positions into q_ and the joint torques into tau_.
   * @throws duatic::controllers::exceptions::MissingInterfaceValue if a state interface has no value.
   */
  void read_states();

  /// @brief Updates the joint and frame placements of robot_data_ from q_.
  void update_model();

  /// @brief Turns the measured tau_ into the torques applied from outside, gravity at q_ minus measured.
  void compensate_dynamics();

  /**
   * @brief Publishes the sensor frame poses relative to reference_frame.
   * @param stamp Header stamp of the published messages.
   */
  void publish_poses(const rclcpp::Time& stamp);

  /**
   * @brief Publishes tau_ as the external torques.
   * @param stamp Header stamp of the published message.
   */
  void publish_external_torques(const rclcpp::Time& stamp);
};
}  // namespace duatic::controllers
