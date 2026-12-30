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

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <map>
#include <memory>
#include <cmath>
#include <limits>
#include <numbers>  // NOLINT(build/include_order)
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Core>  // NOLINT(build/include_order)
#include <pinocchio/algorithm/compute-all-terms.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <duatic_controller_msgs/msg/measured_torques.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <hardware_interface/introspection.hpp>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <pal_statistics/pal_statistics_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include <duatic_controllers/force_torque_broadcaster.hpp>

namespace
{
constexpr char kControllerName[] = "ftb";
constexpr char kWrenchType[] = "geometry_msgs/msg/WrenchStamped";
constexpr char kPointType[] = "geometry_msgs/msg/PointStamped";
constexpr char kTorquesType[] = "duatic_controller_msgs/msg/MeasuredTorques";
// [Hz] lets the external torques follow a state change within an update, unless a test sets its own bandwidth
constexpr double kPassThroughBandwidth = 1e9;

// A torso carrying two single joint arms
constexpr char kUrdf[] = R"(<?xml version="1.0"?>
<robot name="two_arms">
  <link name="base_link"/>
  <link name="torso">
    <inertial><mass value="1.0"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
  <link name="left_flange">
    <inertial><mass value="1.0"/><origin xyz="0 0 0.1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
  <link name="right_flange">
    <inertial><mass value="1.0"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
  <joint name="torso_joint" type="revolute">
    <parent link="base_link"/><child link="torso"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="100" velocity="10"/>
  </joint>
  <joint name="left_joint" type="revolute">
    <parent link="torso"/><child link="left_flange"/><origin xyz="0 0.2 0"/><axis xyz="0 1 0"/>
    <limit lower="-3" upper="3" effort="100" velocity="10"/>
  </joint>
  <joint name="right_joint" type="revolute">
    <parent link="torso"/><child link="right_flange"/><origin xyz="0 -0.2 0"/><axis xyz="0 1 0"/>
    <limit lower="-3" upper="3" effort="100" velocity="10"/>
  </joint>
</robot>
)";

/**
 * @brief Returns a robot with one massless arm per prefix on base_link.
 * @param prefixes Prefixes of the link and joint names of each arm.
 * @return URDF with prismatic x, y, z and revolute x, y, z joints per arm, all at the origin of its tool.
 */
std::string six_joint_arms_urdf(const std::vector<std::string>& prefixes)
{
  std::string urdf = R"(<?xml version="1.0"?><robot name="six_joint_arms"><link name="base_link"/>)";
  for (const std::string& prefix : prefixes) {
    const std::vector<std::pair<std::string, std::string>> joints = {
      { "px", R"(type="prismatic"><axis xyz="1 0 0"/>)" }, { "py", R"(type="prismatic"><axis xyz="0 1 0"/>)" },
      { "pz", R"(type="prismatic"><axis xyz="0 0 1"/>)" }, { "rx", R"(type="revolute"><axis xyz="1 0 0"/>)" },
      { "ry", R"(type="revolute"><axis xyz="0 1 0"/>)" },  { "rz", R"(type="revolute"><axis xyz="0 0 1"/>)" },
    };
    std::string parent = "base_link";
    for (std::size_t i = 0; i < joints.size(); i++) {
      const std::string child = prefix + ((i + 1 < joints.size()) ? "l" + std::to_string(i + 1) : "tool");
      urdf += R"(<link name=")" + child + R"("/><joint name=")" + prefix + joints[i].first + R"(" )" +
              joints[i].second + R"(<parent link=")" + parent + R"("/><child link=")" + child +
              R"("/><limit lower="-1" upper="1" effort="100" velocity="1"/></joint>)";
      parent = child;
    }
  }
  return urdf + "</robot>";
}

// Revolute z, x, z joints, all at the origin of the massless tool; z and z coincide at wrist_2 = 0
constexpr char kSphericalWristUrdf[] = R"(<?xml version="1.0"?>
<robot name="spherical_wrist">
  <link name="base_link"/><link name="l1"/><link name="l2"/><link name="tool"/>
  <joint name="wrist_1" type="revolute"><parent link="base_link"/><child link="l1"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="100" velocity="1"/></joint>
  <joint name="wrist_2" type="revolute"><parent link="l1"/><child link="l2"/><axis xyz="1 0 0"/>
    <limit lower="-1" upper="1" effort="100" velocity="1"/></joint>
  <joint name="wrist_3" type="revolute"><parent link="l2"/><child link="tool"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="100" velocity="1"/></joint>
</robot>
)";

const std::vector<rclcpp::Parameter> kTwoSensors = {
  { "sensor_names", std::vector<std::string>{ "left", "right" } },
  { "sensors.left.sensor_frame", "left_flange" },
  { "sensors.right.sensor_frame", "right_flange" },
};
}  // namespace

class ForceTorqueBroadcasterConfigureTest : public testing::Test
{
protected:
  /// @brief Starts the ROS context shared by the tests of this suite.
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  /// @brief Stops the ROS context shared by the tests of this suite.
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  /**
   * @brief Initializes the broadcaster with the given parameters.
   * @param parameters Node parameter overrides, by default with external_torque_bandwidth kPassThroughBandwidth.
   * @param urdf Robot description.
   */
  void init(std::vector<rclcpp::Parameter> parameters, const std::string& urdf = kUrdf)
  {
    const bool bandwidth_set =
        std::any_of(parameters.begin(), parameters.end(), [](const rclcpp::Parameter& parameter) {
          return parameter.get_name() == "external_torque_bandwidth";
        });
    if (!bandwidth_set) {
      parameters.emplace_back("external_torque_bandwidth", kPassThroughBandwidth);
    }
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = kControllerName;
    params.robot_description = urdf;
    params.update_rate = 100;
    params.controller_manager_update_rate = 100;
    params.node_options = controller_.define_custom_node_options().parameter_overrides(parameters);
    ASSERT_EQ(controller_.init(params), controller_interface::return_type::OK);
  }

  /**
   * @brief Waits until a topic has the expected number of publishers.
   * @param topic Full topic name.
   * @param expected Number of publishers to wait for, at most 1 s.
   * @return The last observed number of publishers.
   */
  std::size_t wait_for_publishers(const std::string& topic, const std::size_t expected)
  {
    std::size_t count = controller_.get_node()->count_publishers(topic);
    for (int i = 0; (i < 100) && (count != expected); i++) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      count = controller_.get_node()->count_publishers(topic);
    }
    return count;
  }

  /**
   * @brief Returns the types of a topic as seen in the ROS graph.
   * @param topic Full topic name.
   */
  std::vector<std::string> topic_types(const std::string& topic)
  {
    const std::map<std::string, std::vector<std::string>> topics = controller_.get_node()->get_topic_names_and_types();
    const auto it = topics.find(topic);
    return (it == topics.end()) ? std::vector<std::string>{} : it->second;
  }

  duatic::controllers::ForceTorqueBroadcaster controller_;
};

TEST_F(ForceTorqueBroadcasterConfigureTest, PublishesSensorAndExternalTorqueTopicsUnderTheControllerName)
{
  init(kTwoSensors);
  ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  for (const std::string topic : { "/ftb/left/wrench", "/ftb/right/wrench" }) {
    EXPECT_EQ(wait_for_publishers(topic, 1), 1u) << topic;
    EXPECT_EQ(topic_types(topic), std::vector<std::string>{ kWrenchType }) << topic;
  }
  for (const std::string topic : { "/ftb/left/position", "/ftb/right/position" }) {
    EXPECT_EQ(wait_for_publishers(topic, 1), 1u) << topic;
    EXPECT_EQ(topic_types(topic), std::vector<std::string>{ kPointType }) << topic;
  }
  EXPECT_EQ(wait_for_publishers("/ftb/external_torques", 1), 1u);
  EXPECT_EQ(topic_types("/ftb/external_torques"), std::vector<std::string>{ kTorquesType });
}

TEST_F(ForceTorqueBroadcasterConfigureTest, UsesTopicPrefixAndSuffix)
{
  std::vector<rclcpp::Parameter> parameters = kTwoSensors;
  parameters.emplace_back("topic_prefix", "virtual");
  parameters.emplace_back("sensor_wrench_suffix", "force");
  parameters.emplace_back("sensor_position_suffix", "point");
  parameters.emplace_back("external_torques_suffix", "torques");
  init(parameters);
  ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  for (const std::string topic : { "/virtual/left/force", "/virtual/right/force", "/virtual/left/point",
                                   "/virtual/right/point", "/virtual/torques" }) {
    EXPECT_EQ(wait_for_publishers(topic, 1), 1u) << topic;
  }
  EXPECT_EQ(wait_for_publishers("/ftb/left/wrench", 0), 0u);
  EXPECT_EQ(wait_for_publishers("/ftb/left/position", 0), 0u);
  EXPECT_EQ(wait_for_publishers("/ftb/external_torques", 0), 0u);
}

TEST_F(ForceTorqueBroadcasterConfigureTest, RejectsEmptyTopicSuffixes)
{
  for (const std::string suffix : { "sensor_wrench_suffix", "sensor_position_suffix", "external_torques_suffix" }) {
    std::vector<rclcpp::Parameter> parameters = kTwoSensors;
    parameters.emplace_back(suffix, "");
    duatic::controllers::ForceTorqueBroadcaster controller;
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = kControllerName;
    params.robot_description = kUrdf;
    params.node_options = controller.define_custom_node_options().parameter_overrides(parameters);
    EXPECT_EQ(controller.init(params), controller_interface::return_type::ERROR) << suffix;
  }
}

TEST_F(ForceTorqueBroadcasterConfigureTest, ZeroTopicFrequencyCreatesNoTopics)
{
  std::vector<rclcpp::Parameter> parameters = kTwoSensors;
  parameters.emplace_back("topic_pub_frequency", 0.0);
  init(parameters);
  ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  for (const std::string topic : { "/ftb/left/wrench", "/ftb/right/wrench", "/ftb/left/position", "/ftb/right/position",
                                   "/ftb/external_torques" }) {
    EXPECT_EQ(wait_for_publishers(topic, 0), 0u) << topic;
  }
}

TEST_F(ForceTorqueBroadcasterConfigureTest, CleanupRemovesTheTopics)
{
  init(kTwoSensors);
  ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(wait_for_publishers("/ftb/left/wrench", 1), 1u);

  ASSERT_EQ(controller_.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  for (const std::string topic : { "/ftb/left/wrench", "/ftb/right/wrench", "/ftb/left/position", "/ftb/right/position",
                                   "/ftb/external_torques" }) {
    EXPECT_EQ(wait_for_publishers(topic, 0), 0u) << topic;
  }
}

TEST_F(ForceTorqueBroadcasterConfigureTest, ReconfigureKeepsOnePublisherPerTopic)
{
  init(kTwoSensors);
  ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller_.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  for (const std::string topic : { "/ftb/left/wrench", "/ftb/right/wrench", "/ftb/left/position", "/ftb/right/position",
                                   "/ftb/external_torques" }) {
    EXPECT_EQ(wait_for_publishers(topic, 1), 1u) << topic;
  }
}

TEST_F(ForceTorqueBroadcasterConfigureTest, FailedConfigureCreatesNoTopics)
{
  init({
      { "sensor_names", std::vector<std::string>{ "left", "right" } },
      { "sensors.left.sensor_frame", "left_flange" },
      { "sensors.right.sensor_frame", "unknown_frame" },
  });
  EXPECT_NE(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  for (const std::string topic : { "/ftb/left/wrench", "/ftb/right/wrench", "/ftb/left/position", "/ftb/right/position",
                                   "/ftb/external_torques" }) {
    EXPECT_EQ(wait_for_publishers(topic, 0), 0u) << topic;
  }
}

namespace
{
/// @brief Returns the parameters of a reference frame and sensors named after their frames.
std::vector<rclcpp::Parameter> sensor_parameters(const std::string& reference_frame,
                                                 const std::vector<std::string>& sensor_frames)
{
  std::vector<rclcpp::Parameter> parameters = {
    { "reference_frame", reference_frame },
    { "sensor_names", sensor_frames },
  };
  for (const std::string& frame : sensor_frames) {
    parameters.emplace_back("sensors." + frame + ".sensor_frame", frame);
  }
  return parameters;
}

/// @brief Returns kUrdf with a continuous wheel on base_link, which moves no sensor chain, unlike right_joint.
std::string urdf_with_wheel()
{
  std::string urdf = kUrdf;
  urdf.replace(urdf.find("</robot>"), std::string("</robot>").size(), R"(
  <link name="wheel">
    <inertial><mass value="1.0"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
  <joint name="wheel_joint" type="continuous"><parent link="base_link"/><child link="wheel"/><axis xyz="0 0 1"/></joint>
</robot>)");
  return urdf;
}
}  // namespace

TEST_F(ForceTorqueBroadcasterConfigureTest, ClaimsPositionsVelocitiesAndEffortsOfAllModelJoints)
{
  init(sensor_parameters("torso", { "left_flange" }));
  ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  const controller_interface::InterfaceConfiguration config = controller_.state_interface_configuration();
  EXPECT_EQ(config.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  EXPECT_EQ(config.names,
            (std::vector<std::string>{ "torso_joint/position", "left_joint/position", "right_joint/position",
                                       "torso_joint/velocity", "left_joint/velocity", "right_joint/velocity",
                                       "torso_joint/effort", "left_joint/effort", "right_joint/effort" }));
}

TEST_F(ForceTorqueBroadcasterConfigureTest, LocksJointsOutsideTheSubtreesOfTheSensorChains)
{
  init(sensor_parameters("base_link", { "left_flange" }), urdf_with_wheel());
  ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  EXPECT_EQ(controller_.state_interface_configuration().names,
            (std::vector<std::string>{ "torso_joint/position", "left_joint/position", "right_joint/position",
                                       "torso_joint/velocity", "left_joint/velocity", "right_joint/velocity",
                                       "torso_joint/effort", "left_joint/effort", "right_joint/effort" }));
}

TEST_F(ForceTorqueBroadcasterConfigureTest, FailsWithoutJointBetweenReferenceAndSensor)
{
  init(sensor_parameters("left_flange", { "left_flange" }));
  EXPECT_NE(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(ForceTorqueBroadcasterConfigureTest, FailsForUnknownReferenceFrame)
{
  init(sensor_parameters("unknown_frame", { "left_flange" }));
  EXPECT_NE(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(ForceTorqueBroadcasterConfigureTest, FailsForJointsWithMoreThanOnePosition)
{
  // a continuous joint has a position of two values in the model
  init(sensor_parameters("base_link", { "wheel" }), R"(<?xml version="1.0"?>
<robot name="wheel">
  <link name="base_link"/><link name="wheel"/>
  <joint name="wheel_joint" type="continuous"><parent link="base_link"/><child link="wheel"/><axis xyz="0 0 1"/></joint>
</robot>
)");
  EXPECT_NE(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

class ForceTorqueBroadcasterPublishTest : public ForceTorqueBroadcasterConfigureTest
{
protected:
  /// @brief Returns the loaned interfaces before the storage backing them goes away, and drops any registry.
  void TearDown() override
  {
    controller_.release_interfaces();
    // the global registry must not outlive the ROS context of this suite
    CLEAR_ALL_ROS2_CONTROL_INTROSPECTION_REGISTRIES();
    introspection_node_.reset();
  }

  /**
   * @brief Initializes, configures and activates the broadcaster with all joint states at zero.
   * @param parameters Node parameter overrides applied at init.
   * @param urdf Robot description.
   */
  void activate(const std::vector<rclcpp::Parameter>& parameters, const std::string& urdf = kUrdf)
  {
    init(parameters, urdf);
    configure_and_activate();
  }

  /// @brief Configures and activates the initialized broadcaster with all joint states at zero.
  void configure_and_activate()
  {
    ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    std::vector<hardware_interface::LoanedStateInterface> state_loans;
    for (const std::string& full_name : controller_.state_interface_configuration().names) {
      const std::size_t slash = full_name.rfind('/');
      hardware_interface::InterfaceInfo info;
      info.name = full_name.substr(slash + 1);
      info.data_type = "double";
      info.initial_value = "0.0";
      state_storage_.push_back(std::make_shared<hardware_interface::StateInterface>(
          hardware_interface::InterfaceDescription(full_name.substr(0, slash), info)));
      state_loans.emplace_back(state_storage_.back(), nullptr);
    }
    controller_.assign_interfaces({}, std::move(state_loans));
    ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  /**
   * @brief Sets the value the hardware reports for a joint state interface.
   * @param joint Joint name.
   * @param interface Interface name, e.g. position or effort.
   * @param value Reported value.
   */
  void set_state(const std::string& joint, const std::string& interface, const double value)
  {
    for (const hardware_interface::StateInterface::SharedPtr& state : state_storage_) {
      if (state->get_name() == joint + "/" + interface) {
        ASSERT_TRUE(state->set_value(value));
        return;
      }
    }
    FAIL() << "State interface not claimed: " << joint << "/" << interface;
  }

  /**
   * @brief Runs updates until a message stamped by one of them, after the first, arrives on the topic.
   * @tparam Msg Message type with a header.
   * @param topic Full topic name.
   * @return The first such message, or nothing if none arrived within 5 s.
   * @note The first update lets a state change pass the trapezoidal integration of the external torques.
   */
  template <typename Msg>
  std::optional<Msg> receive(const std::string& topic)
  {
    EXPECT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
              controller_interface::return_type::OK);
    const rclcpp::Node::SharedPtr listener = std::make_shared<rclcpp::Node>("listener");
    const rclcpp::Time since = controller_.get_node()->now();
    std::optional<Msg> received;
    const typename rclcpp::Subscription<Msg>::SharedPtr subscription =
        listener->create_subscription<Msg>(topic, rclcpp::SystemDefaultsQoS(), [&received, &since](const Msg& msg) {
          if (!received && (rclcpp::Time(msg.header.stamp, RCL_ROS_TIME) >= since)) {
            received = msg;
          }
        });
    const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!received && (std::chrono::steady_clock::now() < deadline)) {
      EXPECT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(0.01)),
                controller_interface::return_type::OK);
      rclcpp::spin_some(listener);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return received;
  }

  /**
   * @brief Like activate(), with ros2_control introspection enabled and readable by introspected().
   * @param parameters Node parameter overrides applied at init.
   * @param urdf Robot description.
   */
  void activate_with_introspection(std::vector<rclcpp::Parameter> parameters, const std::string& urdf = kUrdf)
  {
    introspection_node_ = std::make_shared<rclcpp::Node>("introspection");
    INITIALIZE_ROS2_CONTROL_INTROSPECTION_REGISTRY(introspection_node_, hardware_interface::DEFAULT_INTROSPECTION_TOPIC,
                                                   hardware_interface::DEFAULT_REGISTRY_KEY);
    parameters.emplace_back("enable_introspection", true);
    activate(parameters, urdf);
    // the registry accepts enabling the variables registered at configure only after sizing for them in a message
    pal_statistics::getRegistry(hardware_interface::DEFAULT_REGISTRY_KEY)->createMsg();
    controller_.enable_introspection(true);
  }

  /**
   * @brief Returns the current value of an introspected variable of the broadcaster.
   * @param name Variable name without the controller prefix.
   * @return The value, or nothing if the variable is not registered.
   * @pre The broadcaster was activated by activate_with_introspection().
   */
  std::optional<double> introspected(const std::string& name)
  {
    const pal_statistics_msgs::msg::Statistics stats =
        pal_statistics::getRegistry(hardware_interface::DEFAULT_REGISTRY_KEY)->createMsg();
    for (const pal_statistics_msgs::msg::Statistic& stat : stats.statistics) {
      if (stat.name == std::string(kControllerName) + "." + name) {
        return stat.value;
      }
    }
    return std::nullopt;
  }

  rclcpp::Node::SharedPtr introspection_node_;  // owner of the introspection registry
  // the interfaces must outlive the loans handed to the controller
  std::vector<hardware_interface::StateInterface::SharedPtr> state_storage_;
};

namespace
{
/// @brief Expects a point message to match a position.
void expect_point(const geometry_msgs::msg::PointStamped& msg, const std::string& frame_id,
                  const Eigen::Vector3d& position)
{
  EXPECT_EQ(msg.header.frame_id, frame_id);
  EXPECT_NEAR(msg.point.x, position.x(), 1e-9);
  EXPECT_NEAR(msg.point.y, position.y(), 1e-9);
  EXPECT_NEAR(msg.point.z, position.z(), 1e-9);
}

/// @brief Expects a wrench message to match a force and a torque, each component within the tolerance.
void expect_wrench(const geometry_msgs::msg::WrenchStamped& msg, const std::string& frame_id,
                   const Eigen::Vector3d& force, const Eigen::Vector3d& torque, const double tolerance = 1e-6)
{
  EXPECT_EQ(msg.header.frame_id, frame_id);
  EXPECT_NEAR(msg.wrench.force.x, force.x(), tolerance);
  EXPECT_NEAR(msg.wrench.force.y, force.y(), tolerance);
  EXPECT_NEAR(msg.wrench.force.z, force.z(), tolerance);
  EXPECT_NEAR(msg.wrench.torque.x, torque.x(), tolerance);
  EXPECT_NEAR(msg.wrench.torque.y, torque.y(), tolerance);
  EXPECT_NEAR(msg.wrench.torque.z, torque.z(), tolerance);
}
}  // namespace

TEST_F(ForceTorqueBroadcasterPublishTest, PublishesSensorPositionInTheBase)
{
  activate({
      { "sensor_names", std::vector<std::string>{ "left" } },
      { "sensors.left.sensor_frame", "left_flange" },
      { "sensors.left.sensor_position", std::vector<double>{ 0.0, 0.0, 0.1 } },
  });
  constexpr double kQuarterTurn = 0.5 * std::numbers::pi;
  set_state("torso_joint", "position", kQuarterTurn);
  set_state("left_joint", "position", kQuarterTurn);

  const std::optional<geometry_msgs::msg::PointStamped> msg = receive<geometry_msgs::msg::PointStamped>("/ftb/left/"
                                                                                                        "position");
  ASSERT_TRUE(msg);
  // flange at Rz * (0, 0.2, 0), the offset turned by Rz * Ry onto +y
  expect_point(*msg, "base_link", Eigen::Vector3d(-0.2, 0.1, 0.0));
}

TEST_F(ForceTorqueBroadcasterPublishTest, PublishesSensorPositionInAnotherArm)
{
  activate({
      { "reference_frame", "left_flange" },
      { "sensor_names", std::vector<std::string>{ "right" } },
      { "sensors.right.sensor_frame", "right_flange" },
  });
  // neither the shared torso nor the sensor orientation changes the relative position
  set_state("torso_joint", "position", 1.0);
  set_state("right_joint", "position", 0.5 * std::numbers::pi);

  const std::optional<geometry_msgs::msg::PointStamped> msg = receive<geometry_msgs::msg::PointStamped>("/ftb/right/"
                                                                                                        "position");
  ASSERT_TRUE(msg);
  expect_point(*msg, "left_flange", Eigen::Vector3d(0.0, -0.4, 0.0));
}

TEST_F(ForceTorqueBroadcasterPublishTest, PublishesExternalTorques)
{
  activate(kTwoSensors);
  // the left flange mass then sits 0.1 m along +x of its joint, gravity pulls it about +y
  set_state("left_joint", "position", 0.5 * std::numbers::pi);
  set_state("torso_joint", "effort", 1.0);
  set_state("left_joint", "effort", 2.0);
  set_state("right_joint", "effort", 3.0);

  const std::optional<duatic_controller_msgs::msg::MeasuredTorques> msg =
      receive<duatic_controller_msgs::msg::MeasuredTorques>("/ftb/external_torques");
  ASSERT_TRUE(msg);
  EXPECT_EQ(msg->joints, (std::vector<std::string>{ "torso_joint", "left_joint", "right_joint" }));
  ASSERT_EQ(msg->torques.size(), 3u);
  // external torques are gravity minus measured
  EXPECT_NEAR(msg->torques[0], -1.0, 1e-9);
  EXPECT_NEAR(msg->torques[1], -2.0 - 1.0 * 9.81 * 0.1, 1e-9);
  EXPECT_NEAR(msg->torques[2], -3.0, 1e-9);
}

TEST_F(ForceTorqueBroadcasterPublishTest, PublishesAndIntrospectsOnlyTheUnlockedJoints)
{
  activate_with_introspection(sensor_parameters("base_link", { "left_flange" }), urdf_with_wheel());

  const std::optional<duatic_controller_msgs::msg::MeasuredTorques> msg =
      receive<duatic_controller_msgs::msg::MeasuredTorques>("/ftb/external_torques");
  ASSERT_TRUE(msg);
  EXPECT_EQ(msg->joints, (std::vector<std::string>{ "torso_joint", "left_joint", "right_joint" }));
  EXPECT_EQ(msg->torques.size(), 3u);
  for (const std::string name : { "q_", "external_tau_" }) {
    EXPECT_TRUE(introspected(name + "right_joint")) << name;
    EXPECT_FALSE(introspected(name + "wheel_joint")) << name;
  }
}

TEST_F(ForceTorqueBroadcasterPublishTest, RunsWithIntrospectionAcrossReconfiguration)
{
  std::vector<rclcpp::Parameter> parameters = kTwoSensors;
  parameters.emplace_back("enable_introspection", true);
  init(parameters);
  ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller_.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  // configuring again registers the resized q_ and external_tau_ anew
  configure_and_activate();
  set_state("left_joint", "effort", 2.0);
  const std::optional<duatic_controller_msgs::msg::MeasuredTorques> msg =
      receive<duatic_controller_msgs::msg::MeasuredTorques>("/ftb/external_torques");
  ASSERT_TRUE(msg);
  EXPECT_NEAR(msg->torques[1], -2.0, 1e-9);
}

TEST_F(ForceTorqueBroadcasterPublishTest, EstimatesOverdeterminedForceAboutTheSensorPoint)
{
  activate(
      {
          { "sensor_names", std::vector<std::string>{ "tool" } },
          { "sensors.tool.sensor_frame", "tool" },
          { "sensors.tool.sensor_position", std::vector<double>{ 0.0, 0.0, 0.1 } },
          { "min_lever_arm", 1e-5 },
      },
      six_joint_arms_urdf({ "" }));
  // a force of 1 N along x at 0.1 m above the joints loads px and, through its lever, ry
  set_state("px", "effort", -1.0);
  set_state("ry", "effort", -0.1);

  const std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/tool/"
                                                                                                          "wrench");
  ASSERT_TRUE(msg);
  expect_wrench(*msg, "base_link", Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d::Zero());
}

TEST_F(ForceTorqueBroadcasterPublishTest, EstimatesUnderdeterminedWrenchInReferenceFrameAxes)
{
  // a negligible damping, as the flange lever arm is far above min_lever_arm
  activate({
      { "sensor_names", std::vector<std::string>{ "left" } },
      { "sensors.left.sensor_frame", "left_flange" },
      { "min_lever_arm", 1e-5 },
  });
  // the torso turns the left joint axis onto -x of the base
  set_state("torso_joint", "position", 0.5 * std::numbers::pi);
  set_state("left_joint", "effort", -2.0);

  const std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/left/"
                                                                                                          "wrench");
  ASSERT_TRUE(msg);
  expect_wrench(*msg, "base_link", Eigen::Vector3d::Zero(), Eigen::Vector3d(-2.0, 0.0, 0.0));
}

TEST_F(ForceTorqueBroadcasterPublishTest, SplitsEvenlyBetweenEquivalentSensors)
{
  // a negligible damping, as the flange lever arm is far above min_lever_arm
  activate({
      { "sensor_names", std::vector<std::string>{ "a", "b" } },
      { "sensors.a.sensor_frame", "left_flange" },
      { "sensors.b.sensor_frame", "left_flange" },
      { "min_lever_arm", 1e-5 },
  });
  set_state("left_joint", "effort", -2.0);

  for (const std::string topic : { "/ftb/a/wrench", "/ftb/b/wrench" }) {
    const std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>(topic);
    ASSERT_TRUE(msg) << topic;
    expect_wrench(*msg, "base_link", Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 1.0, 0.0));
  }
}

TEST_F(ForceTorqueBroadcasterPublishTest, AttenuatesEachDirectionBySensingStrength)
{
  // every direction sensed by its own joint: forces with strength 1 by px, py, pz, torques by rx, ry, rz
  constexpr double kMinLeverArm = 1.0;
  activate(
      {
          { "sensor_names", std::vector<std::string>{ "tool" } },
          { "sensors.tool.sensor_frame", "tool" },
          { "min_lever_arm", kMinLeverArm },
      },
      six_joint_arms_urdf({ "" }));
  set_state("px", "effort", -1.0);
  set_state("ry", "effort", -1.0);

  const std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/tool/"
                                                                                                          "wrench");
  ASSERT_TRUE(msg);
  // gain s / (s + min_lever_arm^2): a force sensed as strongly as min_lever_arm loses half,
  // a torque at the floor scaling length 100 * min_lever_arm (plus the lever arm per revolute joint, 1) almost nothing
  constexpr double kDamping = kMinLeverArm * kMinLeverArm;
  constexpr double kTorqueStrength = 1.0 + (100.0 * kMinLeverArm) * (100.0 * kMinLeverArm);
  expect_wrench(*msg, "base_link", Eigen::Vector3d(1.0 / (1.0 + kDamping), 0.0, 0.0),
                Eigen::Vector3d(0.0, kTorqueStrength / (kTorqueStrength + kDamping), 0.0));
}

TEST_F(ForceTorqueBroadcasterPublishTest, MinLeverArmSetsTheAttenuation)
{
  constexpr double kMinLeverArm = 0.1;
  activate(
      {
          { "sensor_names", std::vector<std::string>{ "tool" } },
          { "sensors.tool.sensor_frame", "tool" },
          { "min_lever_arm", kMinLeverArm },
      },
      six_joint_arms_urdf({ "" }));
  set_state("px", "effort", -1.0);

  const std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/tool/"
                                                                                                          "wrench");
  ASSERT_TRUE(msg);
  // a ten times shorter min_lever_arm leaves the same force a hundred times less damped
  constexpr double kDamping = kMinLeverArm * kMinLeverArm;
  expect_wrench(*msg, "base_link", Eigen::Vector3d(1.0 / (1.0 + kDamping), 0.0, 0.0), Eigen::Vector3d::Zero());
}

TEST_F(ForceTorqueBroadcasterPublishTest, StaysBoundedAndContinuousThroughASingularity)
{
  constexpr double kMinLeverArm = 0.001;
  activate(
      {
          { "sensor_names", std::vector<std::string>{ "tool" } },
          { "sensors.tool.sensor_frame", "tool" },
          { "min_lever_arm", kMinLeverArm },
      },
      kSphericalWristUrdf);
  // noise on wrist_3 only, which no wrench explains while wrist_1 and wrist_3 coincide
  constexpr double kNoise = 0.1;
  set_state("wrist_3", "effort", -kNoise);

  // the torques are scaled by the floor length; the gain sqrt(s) / (s + min_lever_arm^2) peaks at 1 / (2 min_lever_arm)
  constexpr double kScalingLength = 100.0 * kMinLeverArm;
  constexpr double kBound = kScalingLength * kNoise / (2.0 * kMinLeverArm);
  const auto torque_at = [this](const double wrist_2) {
    set_state("wrist_2", "position", wrist_2);
    const std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/tool/"
                                                                                                            "wrench");
    EXPECT_TRUE(msg);
    return msg ? Eigen::Vector3d(msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z) :
                 Eigen::Vector3d::Zero();
  };

  // at the singularity, the best fit shares the noise between the coinciding joints
  const Eigen::Vector3d singular = torque_at(0.0);
  constexpr double kStrength = 2.0 * kScalingLength * kScalingLength;
  EXPECT_TRUE(singular.isApprox(
      Eigen::Vector3d(0.0, 0.0, kNoise * kScalingLength * kScalingLength / (kStrength + kMinLeverArm * kMinLeverArm)),
      1e-9))
      << singular.transpose();
  for (const double wrist_2 : { 1e-3, 1e-2, 3e-2, 1e-1 }) {
    EXPECT_LE(torque_at(wrist_2).norm(), kBound) << wrist_2;
  }
  EXPECT_LT((torque_at(1e-6) - singular).norm(), 1e-3);
}

TEST_F(ForceTorqueBroadcasterPublishTest, DampsTorquesAtTheFloor)
{
  constexpr double kMinLeverArm = 0.001;
  activate({
      { "reference_frame", "torso" },
      { "sensor_names", std::vector<std::string>{ "left" } },
      { "sensors.left.sensor_frame", "left_flange" },
      { "min_lever_arm", kMinLeverArm },
  });
  set_state("left_joint", "effort", -2.0);

  const std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/left/"
                                                                                                          "wrench");
  ASSERT_TRUE(msg);
  // the only active joint passes through the sensor point, so its lever arm sits at the floor 100 * min_lever_arm
  constexpr double kEigenvalue = (100.0 * kMinLeverArm) * (100.0 * kMinLeverArm);
  constexpr double kDamping = kEigenvalue / (kEigenvalue + kMinLeverArm * kMinLeverArm);
  expect_wrench(*msg, "torso", Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 2.0 * kDamping, 0.0));
}

TEST_F(ForceTorqueBroadcasterPublishTest, LoopSensorIgnoresSharedJoints)
{
  activate({
      { "reference_frame", "left_flange" },
      { "sensor_names", std::vector<std::string>{ "right" } },
      { "sensors.right.sensor_frame", "right_flange" },
  });
  // a torque about y between both flanges; the torso is shared and does not take part
  set_state("torso_joint", "position", 1.0);
  set_state("torso_joint", "effort", 5.0);
  set_state("left_joint", "effort", 1.5);
  set_state("right_joint", "effort", -1.5);

  const std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/right/"
                                                                                                          "wrench");
  ASSERT_TRUE(msg);
  // both joint axes pass through the sensor point, so the torque sits at the floor bias of at most (1 / 100)^2
  expect_wrench(*msg, "left_flange", Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 1.5, 0.0), 1.5 * 1e-4);
}

TEST_F(ForceTorqueBroadcasterPublishTest, EstimatesSeparateOverdeterminedSensors)
{
  activate(
      {
          { "sensor_names", std::vector<std::string>{ "left", "right" } },
          { "sensors.left.sensor_frame", "left_tool" },
          { "sensors.left.sensor_position", std::vector<double>{ 0.0, 0.0, 0.1 } },
          { "sensors.right.sensor_frame", "right_tool" },
          { "sensors.right.sensor_position", std::vector<double>{ 0.0, 0.0, 0.1 } },
          { "min_lever_arm", 1e-5 },
      },
      six_joint_arms_urdf({ "left_", "right_" }));
  // a force of 1 N along x on the left sensor only, through its lever also loading left_ry
  set_state("left_px", "effort", -1.0);
  set_state("left_ry", "effort", -0.1);

  const std::optional<geometry_msgs::msg::WrenchStamped> left = receive<geometry_msgs::msg::WrenchStamped>("/ftb/left/"
                                                                                                           "wrench");
  const std::optional<geometry_msgs::msg::WrenchStamped> right = receive<geometry_msgs::msg::WrenchStamped>("/ftb/"
                                                                                                            "right/"
                                                                                                            "wrench");
  ASSERT_TRUE(left);
  ASSERT_TRUE(right);
  expect_wrench(*left, "base_link", Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d::Zero());
  expect_wrench(*right, "base_link", Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
}

TEST_F(ForceTorqueBroadcasterPublishTest, MinimizesTheWrenchNormWhenUnderdetermined)
{
  activate_with_introspection({
      { "reference_frame", "left_flange" },
      { "sensor_names", std::vector<std::string>{ "right" } },
      { "sensors.right.sensor_frame", "right_flange" },
  });

  // a torque between both flanges loads their joints oppositely
  set_state("left_joint", "effort", 1.5);
  set_state("right_joint", "effort", -1.5);
  ASSERT_TRUE(receive<geometry_msgs::msg::WrenchStamped>("/ftb/right/wrench"));
  const std::optional<double> explained = introspected("wrench_residual_norm");
  ASSERT_TRUE(explained);
  // only the damping at the floor, a relative (1 / 100)^2, remains unexplained
  EXPECT_NEAR(*explained, 0.0, std::sqrt(2.0) * 1.5 * 1e-4);

  // no wrench between the flanges loads both joints alike: the best fit is no wrench
  set_state("right_joint", "effort", 1.5);
  const std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/right/"
                                                                                                          "wrench");
  ASSERT_TRUE(msg);
  expect_wrench(*msg, "left_flange", Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  const std::optional<double> unexplained = introspected("wrench_residual_norm");
  ASSERT_TRUE(unexplained);
  EXPECT_NEAR(*unexplained, std::sqrt(2.0) * 1.5, 1e-6);
}

TEST_F(ForceTorqueBroadcasterPublishTest, MinimizesTheJointTorqueErrorWhenOverdetermined)
{
  // 12 joints between both tools for the 6 wrench components of one sensor
  activate_with_introspection(
      {
          { "reference_frame", "left_tool" },
          { "sensor_names", std::vector<std::string>{ "right" } },
          { "sensors.right.sensor_frame", "right_tool" },
          { "min_lever_arm", 1e-5 },
      },
      six_joint_arms_urdf({ "left_", "right_" }));

  // a force of 1 N along x between the tools pushes both x joints apart
  set_state("left_px", "effort", -1.0);
  set_state("right_px", "effort", 1.0);
  std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/right/"
                                                                                                    "wrench");
  ASSERT_TRUE(msg);
  expect_wrench(*msg, "left_tool", Eigen::Vector3d(-1.0, 0.0, 0.0), Eigen::Vector3d::Zero());
  const std::optional<double> explained = introspected("wrench_residual_norm");
  ASSERT_TRUE(explained);
  EXPECT_NEAR(*explained, 0.0, 1e-6);

  // both x joints loaded alike: no wrench between the tools fits better
  set_state("left_px", "effort", 1.0);
  msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/right/wrench");
  ASSERT_TRUE(msg);
  expect_wrench(*msg, "left_tool", Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  const std::optional<double> unexplained = introspected("wrench_residual_norm");
  ASSERT_TRUE(unexplained);
  EXPECT_NEAR(*unexplained, std::sqrt(2.0), 1e-6);
}

TEST_F(ForceTorqueBroadcasterPublishTest, AccountsForTheReferenceRotationAtTheSensorPoint)
{
  activate(
      {
          { "reference_frame", "left_tool" },
          { "sensor_names", std::vector<std::string>{ "right" } },
          { "sensors.right.sensor_frame", "right_tool" },
          { "sensors.right.sensor_position", std::vector<double>{ 0.0, 0.0, 0.1 } },
          { "min_lever_arm", 1e-5 },
      },
      six_joint_arms_urdf({ "left_", "right_" }));
  // a force of 1 N along x at 0.1 m above both tools loads the y joints through its lever, left_ry only by the
  // reference rotation about y moving the sensor point
  set_state("right_px", "effort", -1.0);
  set_state("right_ry", "effort", -0.1);
  set_state("left_px", "effort", 1.0);
  set_state("left_ry", "effort", 0.1);

  const std::optional<geometry_msgs::msg::WrenchStamped> msg = receive<geometry_msgs::msg::WrenchStamped>("/ftb/right/"
                                                                                                          "wrench");
  ASSERT_TRUE(msg);
  expect_wrench(*msg, "left_tool", Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d::Zero());
}

TEST_F(ForceTorqueBroadcasterPublishTest, FollowsExternalTorquesAsFirstOrderLowPass)
{
  constexpr double kBandwidth = 20.0;
  std::vector<rclcpp::Parameter> parameters = kTwoSensors;
  parameters.emplace_back("external_torque_bandwidth", kBandwidth);
  activate_with_introspection(parameters);
  rclcpp::Time time(1, 0, RCL_ROS_TIME);
  const auto external_torque_after = [this, &time](const double period) {
    time += rclcpp::Duration::from_seconds(period);
    EXPECT_EQ(controller_.update(time, rclcpp::Duration::from_seconds(period)), controller_interface::return_type::OK);
    const std::optional<double> torque = introspected("external_tau_left_joint");
    EXPECT_TRUE(torque);
    return torque.value_or(0.0);
  };

  // the start at standstill, where gravity loads no joint
  EXPECT_NEAR(external_torque_after(0.0), 0.0, 1e-12);
  // a step of 1 Nm from outside enters halfway in the period it occurs, by the trapezoidal rule
  set_state("left_joint", "effort", -1.0);
  double error = 1.0 - external_torque_after(1e-3);
  EXPECT_NEAR(error, 1.0 - 0.5 * (1.0 - std::exp(-2.0 * std::numbers::pi * kBandwidth * 1e-3)), 1e-12);
  // from then on the error decays as a first-order low-pass, also for irregular periods
  for (const double period : { 1e-3, 2.5e-3, 0.5e-3, 1e-2 }) {
    const double next_error = 1.0 - external_torque_after(period);
    EXPECT_NEAR(next_error, error * std::exp(-2.0 * std::numbers::pi * kBandwidth * period), 1e-12) << period;
    error = next_error;
  }
  // a repeated time holds the estimate
  EXPECT_EQ(1.0 - external_torque_after(0.0), error);
}

TEST_F(ForceTorqueBroadcasterPublishTest, StartsFromTheStatesAtActivation)
{
  std::vector<rclcpp::Parameter> parameters = kTwoSensors;
  parameters.emplace_back("external_torque_bandwidth", 20.0);
  activate_with_introspection(parameters);
  // a load of 1 Nm from outside, already present at activation
  set_state("left_joint", "effort", -1.0);
  ASSERT_EQ(controller_.get_node()->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  // deactivation disabled introspection; enable it as activate_with_introspection() does
  pal_statistics::getRegistry(hardware_interface::DEFAULT_REGISTRY_KEY)->createMsg();
  controller_.enable_introspection(true);

  // without low-pass delay, also when the first update brings no new samples
  ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration(0, 0)),
            controller_interface::return_type::OK);
  EXPECT_EQ(introspected("external_tau_left_joint"), std::optional<double>(1.0));
  ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1e-3)),
            controller_interface::return_type::OK);
  EXPECT_EQ(introspected("external_tau_left_joint"), std::optional<double>(1.0));
}

TEST_F(ForceTorqueBroadcasterPublishTest, FailsForNonFiniteStates)
{
  activate(kTwoSensors);
  set_state("left_joint", "velocity", std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1e-2)),
            controller_interface::return_type::ERROR);
}

TEST_F(ForceTorqueBroadcasterPublishTest, CompensatesInertialAndCoriolisTorques)
{
  constexpr double kBandwidth = 20.0;
  std::vector<rclcpp::Parameter> parameters = kTwoSensors;
  parameters.emplace_back("external_torque_bandwidth", kBandwidth);
  parameters.emplace_back("topic_pub_frequency", 0.0);
  activate_with_introspection(parameters);
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(kUrdf, model);
  pinocchio::Data data(model);

  // all joints swinging for 1 s, against constant torques from outside
  const Eigen::Vector3d amplitude(1.0, 1.5, -1.2);
  const Eigen::Vector3d frequency(6.0, 8.0, 7.0);  // [rad/s]
  const Eigen::Vector3d external(0.3, -0.2, 0.1);
  double max_dynamic_torque = 0.0;
  // sets the joint states of the trajectory at time t
  const auto set_states_at = [&](const double t) {
    const Eigen::Vector3d q = amplitude.cwiseProduct((frequency * t).array().sin().matrix());
    const Eigen::Vector3d v = amplitude.cwiseProduct(frequency).cwiseProduct((frequency * t).array().cos().matrix());
    const Eigen::Vector3d a = -frequency.cwiseProduct(frequency).cwiseProduct(q);
    const Eigen::Vector3d gravity = pinocchio::computeGeneralizedGravity(model, data, q);
    const Eigen::Vector3d actuator = pinocchio::rnea(model, data, q, v, a) - external;
    max_dynamic_torque = std::max(max_dynamic_torque, (actuator + external - gravity).cwiseAbs().maxCoeff());
    for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(model.njoints); j++) {
      const Eigen::Index idx = static_cast<Eigen::Index>(j) - 1;
      set_state(model.names[j], "position", q[idx]);
      set_state(model.names[j], "velocity", v[idx]);
      set_state(model.names[j], "effort", actuator[idx]);
    }
  };
  // returns the largest error of the estimated external torques once the start has decayed for 0.5 s at kBandwidth
  const auto max_error_at = [&](const double period) {
    // activation starts the estimation at the first samples
    set_states_at(0.0);
    EXPECT_EQ(controller_.get_node()->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    EXPECT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
    // deactivation disabled introspection; enable it as activate_with_introspection() does
    pal_statistics::getRegistry(hardware_interface::DEFAULT_REGISTRY_KEY)->createMsg();
    controller_.enable_introspection(true);
    const int steps = static_cast<int>(std::lround(1.0 / period));
    double max_error = 0.0;
    for (int k = 1; k <= steps; k++) {
      set_states_at(k * period);
      EXPECT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(period)),
                controller_interface::return_type::OK);
      if (2 * k < steps) {
        continue;
      }
      for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(model.njoints); j++) {
        const std::optional<double> torque = introspected("external_tau_" + model.names[j]);
        EXPECT_TRUE(torque);
        max_error = std::max(max_error, std::abs(torque.value_or(0.0) - external[static_cast<Eigen::Index>(j) - 1]));
      }
    }
    return max_error;
  };

  const double error_1khz = max_error_at(1e-3);
  const double error_2khz = max_error_at(0.5e-3);
  // a gravity-only compensation would read the dynamic torques as external
  EXPECT_GT(max_dynamic_torque, 1.0);
  EXPECT_LT(error_1khz, 1e-4 * max_dynamic_torque);
  // only the trapezoidal integration error remains, quartered by halving the period
  EXPECT_NEAR(error_1khz / error_2khz, 4.0, 0.2) << error_1khz << " Nm at 1 kHz, " << error_2khz << " Nm at 2 kHz";
}

// the broadcaster reads the frame placements the frame Jacobians set, which pinocchio does not document
TEST(PinocchioFrameJacobian, SetsTheFramePlacement)
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(kUrdf, model);
  // an offset frame, as the broadcaster adds for each sensor
  const pinocchio::FrameIndex flange_idx = model.getFrameId("left_flange");
  const pinocchio::Frame& flange = model.frames[flange_idx];
  const pinocchio::FrameIndex offset_idx = model.addFrame(
      pinocchio::Frame("offset", flange.parentJoint, flange_idx,
                       flange.placement * pinocchio::SE3(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.0, 0.0, 0.1)),
                       pinocchio::OP_FRAME));
  pinocchio::Data data(model);
  pinocchio::Data expected(model);
  const Eigen::VectorXd q = Eigen::Vector3d(0.3, -0.7, 1.1);
  pinocchio::crba(model, data, q, pinocchio::Convention::WORLD);
  pinocchio::framesForwardKinematics(model, expected, q);

  pinocchio::Data::Matrix6x jacobian = pinocchio::Data::Matrix6x::Zero(6, model.nv);
  for (const pinocchio::FrameIndex frame_idx : { model.getFrameId("right_flange"), offset_idx }) {
    data.oMf[frame_idx].setIdentity();  // stale
    pinocchio::getFrameJacobian(model, data, frame_idx, pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
    EXPECT_TRUE(data.oMf[frame_idx].isApprox(expected.oMf[frame_idx], 1e-12)) << model.frames[frame_idx].name;
  }
}

// the broadcaster takes M, C v + g and the Jacobians from crba in WORLD convention and nonLinearEffects
TEST(PinocchioCrbaWorld, MatchesComputeAllTerms)
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(kUrdf, model);
  pinocchio::Data data(model);
  pinocchio::Data expected(model);
  const Eigen::VectorXd q = Eigen::Vector3d(0.3, -0.7, 1.1);
  const Eigen::VectorXd v = Eigen::Vector3d(0.9, -1.3, 0.4);
  pinocchio::crba(model, data, q, pinocchio::Convention::WORLD);
  pinocchio::nonLinearEffects(model, data, q, v);
  pinocchio::computeAllTerms(model, expected, q, v);

  EXPECT_TRUE(data.M.triangularView<Eigen::Upper>().toDenseMatrix().isApprox(
      expected.M.triangularView<Eigen::Upper>().toDenseMatrix(), 1e-12));
  EXPECT_TRUE(data.nle.isApprox(expected.nle, 1e-12));
  pinocchio::Data::Matrix6x jacobian = pinocchio::Data::Matrix6x::Zero(6, model.nv);
  pinocchio::Data::Matrix6x expected_jacobian = pinocchio::Data::Matrix6x::Zero(6, model.nv);
  for (const std::string frame : { "left_flange", "right_flange" }) {
    const pinocchio::FrameIndex frame_idx = model.getFrameId(frame);
    pinocchio::getFrameJacobian(model, data, frame_idx, pinocchio::LOCAL_WORLD_ALIGNED, jacobian);
    pinocchio::getFrameJacobian(model, expected, frame_idx, pinocchio::LOCAL_WORLD_ALIGNED, expected_jacobian);
    EXPECT_TRUE(jacobian.isApprox(expected_jacobian, 1e-12)) << frame;
  }
}

// the broadcaster looks up its frames by name in the reduced model and expects its joints in the original order
TEST(PinocchioReducedModel, KeepsTheFramesAndTheJointOrder)
{
  pinocchio::Model full_model;
  pinocchio::urdf::buildModelFromXML(urdf_with_wheel(), full_model);
  const pinocchio::JointIndex locked_idx = full_model.getJointId("left_joint");
  const pinocchio::Model model = pinocchio::buildReducedModel(
      full_model, { locked_idx, full_model.getJointId("wheel_joint") }, pinocchio::neutral(full_model));
  EXPECT_EQ(model.names, (std::vector<std::string>{ "universe", "torso_joint", "right_joint" }));

  // the same configuration of both models, the locked joints at their neutral position
  Eigen::VectorXd full_q = pinocchio::neutral(full_model);
  full_q[full_model.joints[full_model.getJointId("torso_joint")].idx_q()] = 0.3;
  full_q[full_model.joints[full_model.getJointId("right_joint")].idx_q()] = -0.7;
  pinocchio::Data full_data(full_model);
  pinocchio::framesForwardKinematics(full_model, full_data, full_q);
  pinocchio::Data data(model);
  pinocchio::framesForwardKinematics(model, data, Eigen::Vector2d(0.3, -0.7));
  for (pinocchio::FrameIndex f = 0; f < static_cast<pinocchio::FrameIndex>(full_model.nframes); f++) {
    const std::string& name = full_model.frames[f].name;
    ASSERT_TRUE(model.existFrame(name)) << name;
    EXPECT_TRUE(data.oMf[model.getFrameId(name)].isApprox(full_data.oMf[f], 1e-12)) << name;
  }
}
