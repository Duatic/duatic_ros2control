/*
 * Copyright 2026 Duatic AG
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <shared_mutex>
#include <string>
#include <thread>
#include <tuple>
#include <typeindex>
#include <utility>
#include <vector>

#include <controller_interface/chainable_controller_interface.hpp>
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include <duatic_controllers/brake_release_controller.hpp>
#include <duatic_controllers/cartesian_pose_controller.hpp>
#include <duatic_controllers/duadrive_pid_tuner.hpp>
#include <duatic_controllers/duadrive_status_broadcaster.hpp>
#include <duatic_controllers/force_torque_broadcaster.hpp>
#include <duatic_controllers/freedrive_controller.hpp>
#include <duatic_controllers/freeze_controller.hpp>
#include <duatic_controllers/gravity_compensation_controller.hpp>
#include <duatic_controllers/mecanum_odometry_broadcaster.hpp>
#include <duatic_controllers/ros2_control_compat.hpp>

namespace
{
const std::vector<std::string> kJoints = { "joint1", "joint2" };

// The Cartesian pose controller refuses to configure below this rate
constexpr unsigned int kUpdateRate = duatic::controllers::CartesianPoseController::min_update_rate_hz;

constexpr char kUrdf[] = R"(<?xml version="1.0"?>
<robot name="two_link">
  <link name="base_link"/>
  <link name="link1">
    <inertial><mass value="1.0"/><origin xyz="0 0 0.1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
  <link name="flange">
    <inertial><mass value="1.0"/><origin xyz="0 0 0.1"/><inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/></inertial>
  </link>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/><axis xyz="0 1 0"/>
    <limit lower="-3" upper="3" effort="100" velocity="10"/>
  </joint>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="flange"/><origin xyz="0 0 0.2"/><axis xyz="0 1 0"/>
    <limit lower="-3" upper="3" effort="100" velocity="10"/>
  </joint>
  <ros2_control name="TwoLinkSystem" type="system">
    <hardware><plugin>mock_components/GenericSystem</plugin></hardware>
    <joint name="joint1"><state_interface name="position"/></joint>
    <joint name="joint2"><state_interface name="position"/></joint>
  </ros2_control>
</robot>
)";

// The controller manager names a hardware node after its ros2_control tag in lower case
constexpr char kHardwareNodeName[] = "twolinksystem";

struct ControllerCase
{
  std::string name;
  std::function<std::unique_ptr<controller_interface::ControllerInterfaceBase>()> make;
  std::vector<rclcpp::Parameter> parameters;
};

/**
 * @brief Describe one controller under test.
 *
 * @tparam ControllerT Controller class, default constructible.
 * @param name Controller name, also used as the test name suffix.
 * @param parameters Node parameter overrides applied at init.
 * @return A case whose factory creates a fresh, uninitialized controller.
 */
template <typename ControllerT>
ControllerCase make_case(const std::string& name, std::vector<rclcpp::Parameter> parameters)
{
  return { name, [] { return std::make_unique<ControllerT>(); }, std::move(parameters) };
}

/**
 * @brief Build the interface descriptions for every name in a claimed interface configuration.
 *
 * Interfaces are doubles starting at 1.0, so controllers that reject all-zero joint readings on activation accept
 * them. `freeze_mode` and `target_brake_state` take the type and initial value the DuaDrive hardware interface
 * exports.
 *
 * @param names Full interface names, `<prefix>/<interface>`.
 * @return One description per name, in the same order.
 */
std::vector<hardware_interface::InterfaceDescription> describe(const std::vector<std::string>& names)
{
  std::vector<hardware_interface::InterfaceDescription> descriptions;
  for (const auto& full_name : names) {
    const auto slash = full_name.rfind('/');
    hardware_interface::InterfaceInfo info;
    info.name = full_name.substr(slash + 1);
    info.data_type = "double";
    info.initial_value = "1.0";
    if (info.name == "freeze_mode") {
      info.data_type = "bool";
      info.initial_value = "false";
    } else if (info.name == "target_brake_state") {
      info.data_type = "int32";
      info.initial_value = "0";
    }
    descriptions.emplace_back(full_name.substr(0, slash), info);
  }
  return descriptions;
}
}  // namespace

class ControllerActivationTest : public testing::TestWithParam<ControllerCase>
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
    // Stands in for the hardware node whose parameters the brake release controller reads on configure
    hardware_node_ = std::make_shared<rclcpp::Node>(kHardwareNodeName);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(hardware_node_);
    spin_thread_ = std::thread([] { executor_->spin(); });
  }

  static void TearDownTestSuite()
  {
    // Shutting down the context ends the spin even if the thread has not entered it yet
    rclcpp::shutdown();
    spin_thread_.join();
    executor_.reset();
    hardware_node_.reset();
  }

  static inline rclcpp::Node::SharedPtr hardware_node_;
  static inline std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  static inline std::thread spin_thread_;
};

TEST_P(ControllerActivationTest, ActivatesWithAllClaimedInterfaces)
{
  const auto& test_case = GetParam();
  auto controller = test_case.make();

  controller_interface::ControllerInterfaceParams params;
  params.controller_name = test_case.name;
  params.robot_description = kUrdf;
  params.update_rate = kUpdateRate;
  params.controller_manager_update_rate = kUpdateRate;
  params.node_options = controller->define_custom_node_options().parameter_overrides(test_case.parameters);
  ASSERT_EQ(controller->init(params), controller_interface::return_type::OK);

  ASSERT_EQ(controller->get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  // The controller manager exports the reference interfaces of chainable controllers after configuring them
  controller->export_reference_interfaces();

  // The interfaces must outlive the loans handed to the controller
  std::vector<hardware_interface::StateInterface::SharedPtr> state_storage;
  std::vector<hardware_interface::LoanedStateInterface> state_loans;
  for (const auto& description : describe(controller->state_interface_configuration().names)) {
    state_storage.push_back(std::make_shared<hardware_interface::StateInterface>(description));
    state_loans.emplace_back(state_storage.back(), nullptr);
  }
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_storage;
  std::vector<hardware_interface::LoanedCommandInterface> command_loans;
  for (const auto& description : describe(controller->command_interface_configuration().names)) {
    command_storage.push_back(std::make_shared<hardware_interface::CommandInterface>(description));
    command_loans.emplace_back(command_storage.back(), nullptr);
  }
  controller->assign_interfaces(std::move(command_loans), std::move(state_loans));

  ASSERT_EQ(controller->get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // A controller switch deactivates and reactivates with the same interfaces
  ASSERT_EQ(controller->get_node()->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(controller->get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  controller->release_interfaces();
}

namespace
{
/// Every controller of this package must have a case here, see ControllerRegistryTest.
std::vector<ControllerCase> controller_cases()
{
  return {
    make_case<duatic::controllers::BrakeReleaseController>("brake_release_controller", { { "joints", kJoints } }),
    make_case<duatic::controllers::CartesianPoseController>("cartesian_pose_controller", { { "target_frame", "flang"
                                                                                                             "e" } }),
    make_case<duatic::controllers::PIDTuner>("duadrive_pid_tuner", { { "joints", kJoints } }),
    make_case<duatic::controllers::StatusBroadcaster>("duadrive_status_broadcaster", { { "joints", kJoints } }),
    make_case<duatic::controllers::ForceTorqueBroadcaster>(
        "force_torque_broadcaster",
        { { "sensor_names", std::vector<std::string>{ "tool" } }, { "sensors.tool.sensor_frame", "flange" } }),
    make_case<duatic::controllers::FreeDriveController>("freedrive_controller",
                                                        { { "joint_groups.names", std::vector<std::string>{ "arm" } },
                                                          { "joint_groups.arm.joints", kJoints },
                                                          { "joint_groups.arm.max_velocity_ang", 7.0 } }),
    make_case<duatic::controllers::FreezeController>("freeze_controller",
                                                     { { "names", std::vector<std::string>{ "arm" } } }),
    make_case<duatic::controllers::GravityCompensationController>("gravity_compensation_controller",
                                                                  { { "joints", kJoints } }),
    make_case<duatic::controllers::MecanumOdometryBroadcaster>(
        "mecanum_odometry_broadcaster", { { "front_left_wheel_joint_name", "fl" },
                                          { "front_right_wheel_joint_name", "fr" },
                                          { "rear_right_wheel_joint_name", "rr" },
                                          { "rear_left_wheel_joint_name", "rl" },
                                          { "kinematics.wheels_radius", 0.1 },
                                          { "kinematics.sum_of_robot_center_projection_on_X_Y_axis", 0.5 } })
  };
}
}  // namespace

INSTANTIATE_TEST_SUITE_P(Controllers, ControllerActivationTest, testing::ValuesIn(controller_cases()),
                         [](const testing::TestParamInfo<ControllerCase>& info) { return info.param.name; });

class GravityCompensationRestartTest : public testing::Test
{
protected:
  static void SetUpTestSuite()
  /// Start the ROS context shared by the tests of this suite.
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  /// Stop the ROS context shared by the tests of this suite.
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  /// Bring up an active controller that publishes its status, with every claimed interface loaned to it.
  {
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "gravity_compensation_controller";
    params.robot_description = kUrdf;
    params.update_rate = kUpdateRate;
    params.controller_manager_update_rate = kUpdateRate;
    params.node_options = controller_.define_custom_node_options().parameter_overrides(
        std::vector<rclcpp::Parameter>{ { "joints", kJoints }, { "enable_state_topic", true } });
    ASSERT_EQ(controller_.init(params), controller_interface::return_type::OK);

    ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    references_ = controller_.export_reference_interfaces();

    std::vector<hardware_interface::LoanedStateInterface> state_loans;
    for (const auto& description : describe(controller_.state_interface_configuration().names)) {
      state_storage_.push_back(std::make_shared<hardware_interface::StateInterface>(description));
      state_loans.emplace_back(state_storage_.back(), nullptr);
    }
    std::vector<hardware_interface::LoanedCommandInterface> command_loans;
    for (const auto& description : describe(controller_.command_interface_configuration().names)) {
      command_storage_.push_back(std::make_shared<hardware_interface::CommandInterface>(description));
      command_loans.emplace_back(command_storage_.back(), nullptr);
    }
    controller_.assign_interfaces(std::move(command_loans), std::move(state_loans));

    ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  void TearDown() override
  /// Return the loaned interfaces before the storage backing them goes away.
  {
    controller_.release_interfaces();
  }

  controller_interface::return_type update()
  /// Run one control cycle.
  {
    return controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate));
  }

  void restart()
  /// Deactivate and reactivate, as the controller manager does to switch the chained mode.
  {
    ASSERT_EQ(controller_.get_node()->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  double commanded_effort() const
  /// Read the effort currently commanded to the first joint.
  {
    return duatic::controllers::compat::try_get_value(*command_storage_.at(0))
        .value_or(std::numeric_limits<double>::quiet_NaN());
  }

  duatic::controllers::GravityCompensationController controller_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> references_;
  std::vector<hardware_interface::StateInterface::SharedPtr> state_storage_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_storage_;
};

TEST_F(GravityCompensationRestartTest, DropsReferenceLeftBehindByPrecedingController)
{
  const double compensation = commanded_effort();

  ASSERT_TRUE(references_.at(0)->set_value(5.0));
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  ASSERT_DOUBLE_EQ(commanded_effort(), compensation + 5.0);

  restart();

  EXPECT_DOUBLE_EQ(commanded_effort(), compensation);
}

TEST_F(GravityCompensationRestartTest, PublishesOneTorquePerJointAfterRestart)
{
  using StatusMsg = duatic_controller_msgs::msg::GravityCompensationControllerStatus;

  restart();

  auto listener = std::make_shared<rclcpp::Node>("status_listener");
  std::optional<StatusMsg> status;
  const auto subscription =
      listener->create_subscription<StatusMsg>(std::string(controller_.get_node()->get_fully_qualified_name()) + "/stat"
                                                                                                                 "e",
                                               10, [&status](const StatusMsg& msg) { status = msg; });

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!status.has_value() && std::chrono::steady_clock::now() < deadline) {
    ASSERT_EQ(update(), controller_interface::return_type::OK);
    rclcpp::spin_some(listener);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  ASSERT_TRUE(status.has_value()) << "no status message received";
  EXPECT_EQ(status->commanded_torque.size(), kJoints.size());
}

class FreeDriveControllerTest : public testing::Test
{
protected:
  static void SetUpTestSuite()
  /// Start the ROS context and the hardware node the controller reads the torque coupling from.
  {
    rclcpp::init(0, nullptr);
    hardware_node_ = std::make_shared<rclcpp::Node>(kHardwareNodeName);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(hardware_node_);
    spin_thread_ = std::thread([] { executor_->spin(); });
  }

  static void TearDownTestSuite()
  /// Stop the ROS context, which ends the spin of the hardware node.
  {
    rclcpp::shutdown();
    spin_thread_.join();
    executor_.reset();
    hardware_node_.reset();
  }

  void TearDown() override
  /// Return the loaned interfaces before the storage backing them goes away, and drop a published coupling.
  {
    controller_.release_interfaces();
    for (const char* name : { "torque_coupling.joints", "torque_coupling.matrix" }) {
      if (hardware_node_->has_parameter(name)) {
        hardware_node_->undeclare_parameter(name);
      }
    }
  }

  static inline rclcpp::Node::SharedPtr hardware_node_;
  static inline std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  static inline std::thread spin_thread_;

  static std::vector<rclcpp::Parameter> group_parameters(const std::vector<std::string>& joints,
                                                         const std::vector<rclcpp::Parameter>& parameters = {})
  /// One joint group "arm" with the joints, damped above 7 rad/s, followed by the given parameters which override.
  {
    std::vector<rclcpp::Parameter> result = { { "joint_groups.names", std::vector<std::string>{ "arm" } },
                                              { "joint_groups.arm.joints", joints },
                                              { "joint_groups.arm.max_velocity_ang", 7.0 } };
    result.insert(result.end(), parameters.begin(), parameters.end());
    return result;
  }

  static controller_interface::return_type init(const std::vector<rclcpp::Parameter>& parameters)
  /// Initialize a separate controller with only the given parameters, returns the result.
  {
    duatic::controllers::FreeDriveController controller;
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "freedrive_controller";
    params.robot_description = kUrdf;
    params.update_rate = kUpdateRate;
    params.controller_manager_update_rate = kUpdateRate;
    params.node_options = controller.define_custom_node_options().parameter_overrides(parameters);
    return controller.init(params);
  }

  std::uint8_t configure(const std::vector<std::string>& joints, const std::string& joint2_type = "revolute",
                         const std::vector<rclcpp::Parameter>& parameters = {})
  /// Initialize and configure the controller, returns the resulting lifecycle state.
  {
    std::string urdf = kUrdf;
    const std::string joint2 = R"(<joint name="joint2" type=")";
    urdf.replace(urdf.find(joint2) + joint2.size(), std::string("revolute").size(), joint2_type);

    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "freedrive_controller";
    params.robot_description = urdf;
    params.update_rate = kUpdateRate;
    params.controller_manager_update_rate = kUpdateRate;
    params.node_options =
        controller_.define_custom_node_options().parameter_overrides(group_parameters(joints, parameters));
    EXPECT_EQ(controller_.init(params), controller_interface::return_type::OK);
    return controller_.get_node()->configure().id();
  }

  void assign_interfaces()
  /// Loan all claimed interfaces to the controller, each gain starts at 10 plus its index.
  {
    std::vector<hardware_interface::LoanedStateInterface> state_loans;
    for (const auto& description : describe(controller_.state_interface_configuration().names)) {
      state_storage_.push_back(std::make_shared<hardware_interface::StateInterface>(description));
      state_loans.emplace_back(state_storage_.back(), nullptr);
    }
    std::vector<hardware_interface::LoanedCommandInterface> command_loans;
    for (const auto& description : describe(controller_.command_interface_configuration().names)) {
      command_storage_.push_back(std::make_shared<hardware_interface::CommandInterface>(description));
      command_loans.emplace_back(command_storage_.back(), nullptr);
    }
    // The p, i and d gains are the third to fifth of six blocks
    const std::size_t joint_count = command_storage_.size() / 6;
    for (std::size_t i = 2 * joint_count; i < 5 * joint_count; i++) {
      ASSERT_TRUE(command_storage_.at(i)->set_value(10.0 + static_cast<double>(i)));
    }
    controller_.assign_interfaces(std::move(command_loans), std::move(state_loans));
  }

  double command(const std::size_t index) const
  /// Read the current value of a command interface.
  {
    return duatic::controllers::compat::require_value(*command_storage_.at(index));
  }

  void expect_original_gains() const
  /// Check that every gain has the value set by assign_interfaces().
  {
    const std::size_t joint_count = command_storage_.size() / 6;
    for (std::size_t i = 2 * joint_count; i < 5 * joint_count; i++) {
      EXPECT_DOUBLE_EQ(command(i), 10.0 + static_cast<double>(i)) << command_storage_.at(i)->get_name();
    }
  }

  duatic::controllers::FreeDriveController controller_;
  std::vector<hardware_interface::StateInterface::SharedPtr> state_storage_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_storage_;
};

TEST_F(FreeDriveControllerTest, ClaimsInterfacesInBlocksInParameterOrder)
{
  ASSERT_EQ(configure({ "joint2", "joint1" }), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  const std::vector<std::string> expected_commands = {
    "joint2/position",
    "joint1/position",
    "joint2/velocity",
    "joint1/velocity",
    "joint2/p_gain",
    "joint1/p_gain",
    "joint2/i_gain",
    "joint1/i_gain",
    "joint2/d_gain",
    "joint1/d_gain",
    "gravity_compensation_controller/joint2/effort",
    "gravity_compensation_controller/joint1/effort",
  };
  const std::vector<std::string> expected_states = { "joint2/position", "joint1/position", "joint2/velocity",
                                                     "joint1/velocity" };
  EXPECT_EQ(controller_.command_interface_configuration().names, expected_commands);
  EXPECT_EQ(controller_.state_interface_configuration().names, expected_states);
}

TEST_F(FreeDriveControllerTest, RejectsIncompleteJointGroups)
{
  const std::vector<std::pair<std::string, std::vector<rclcpp::Parameter>>> cases = {
    { "no groups", {} },
    { "no joints",
      { { "joint_groups.names", std::vector<std::string>{ "arm" } },
        { "joint_groups.arm.joints", std::vector<std::string>{} },
        { "joint_groups.arm.max_velocity_ang", 7.0 } } },
    { "no max velocity",
      { { "joint_groups.names", std::vector<std::string>{ "arm" } }, { "joint_groups.arm.joints", kJoints } } },
  };
  for (const auto& [name, parameters] : cases) {
    EXPECT_EQ(init(parameters), controller_interface::return_type::ERROR) << name;
  }
}

TEST_F(FreeDriveControllerTest, RejectsJointInSeveralGroups)
{
  EXPECT_EQ(configure(kJoints, "revolute",
                      { { "joint_groups.names", std::vector<std::string>{ "arm", "wrist" } },
                        { "joint_groups.wrist.joints", std::vector<std::string>{ "joint2" } },
                        { "joint_groups.wrist.max_velocity_ang", 7.0 } }),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(FreeDriveControllerTest, AppliesSettingsPerJointGroup)
{
  // joint1 in "arm" with the defaults, joint2 in "wrist" with more damping, damped above 4 rad/s
  ASSERT_EQ(configure({ "joint1" }, "revolute",
                      { { "joint_groups.names", std::vector<std::string>{ "arm", "wrist" } },
                        { "joint_groups.wrist.joints", std::vector<std::string>{ "joint2" } },
                        { "joint_groups.wrist.damping", 5.0 },
                        { "joint_groups.wrist.max_velocity_ang", 4.0 } }),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // At 5.5 rad/s joint1 is below its 7 rad/s, joint2 a quarter into its band, where smoothstep is 0.15625
  const std::vector<std::tuple<double, double, double>> expected_damping = {
    // velocity, damping of drive 1 and 2
    { 0.0, 0.01, 5.0 },
    { 5.5, 0.01, 5.0 + 0.15625 * (19.0 - 5.0) },
  };
  for (const auto& [velocity, damping_1, damping_2] : expected_damping) {
    ASSERT_TRUE(state_storage_.at(2)->set_value(velocity));
    ASSERT_TRUE(state_storage_.at(3)->set_value(velocity));
    ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
              controller_interface::return_type::OK);
    EXPECT_NEAR(command(8), damping_1, 1e-9) << "moving at " << velocity;
    EXPECT_NEAR(command(9), damping_2, 1e-9) << "moving at " << velocity;
  }
}

TEST_F(FreeDriveControllerTest, ClaimsContinuousBeforeRestrictedJoints)
{
  ASSERT_EQ(configure({ "joint1", "joint2" }, "continuous"), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  const std::vector<std::string> expected_commands = {
    "joint2/position",
    "joint1/position",
    "joint2/velocity",
    "joint1/velocity",
    "joint2/p_gain",
    "joint1/p_gain",
    "joint2/i_gain",
    "joint1/i_gain",
    "joint2/d_gain",
    "joint1/d_gain",
    "gravity_compensation_controller/joint2/effort",
    "gravity_compensation_controller/joint1/effort",
  };
  const std::vector<std::string> expected_states = { "joint2/position", "joint1/position", "joint2/velocity",
                                                     "joint1/velocity" };
  EXPECT_EQ(controller_.command_interface_configuration().names, expected_commands);
  EXPECT_EQ(controller_.state_interface_configuration().names, expected_states);

  assign_interfaces();
  ASSERT_TRUE(state_storage_.at(0)->set_value(0.3));
  ASSERT_TRUE(state_storage_.at(1)->set_value(-0.4));
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
            controller_interface::return_type::OK);
  ASSERT_EQ(controller_.get_node()->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_DOUBLE_EQ(command(0), 0.3);
  EXPECT_DOUBLE_EQ(command(1), -0.4);
}

TEST_F(FreeDriveControllerTest, RejectsUnknownJoint)
{
  EXPECT_EQ(configure({ "joint1", "unknown" }), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(FreeDriveControllerTest, RejectsJointWithSeveralDegreesOfFreedom)
{
  EXPECT_EQ(configure(kJoints, "planar"), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(FreeDriveControllerTest, RejectsNonFiniteParameters)
{
  for (const char* name :
       { "joint_groups.arm.damping", "joint_groups.arm.position_margin_ang", "joint_groups.arm.position_max_effort_rel",
         "joint_groups.arm.max_velocity_ang", "velocity_release_time" }) {
    EXPECT_EQ(init(group_parameters(kJoints, { { name, std::numeric_limits<double>::quiet_NaN() } })),
              controller_interface::return_type::ERROR)
        << name;
  }
}

TEST_F(FreeDriveControllerTest, RejectsLinearJoint)
{
  EXPECT_EQ(configure(kJoints, "prismatic"), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(FreeDriveControllerTest, RejectsPositionMarginsWithoutRoomForMotion)
{
  // Margins of 3 rad from both limits of [-3, 3] rad meet in the middle
  EXPECT_EQ(configure(kJoints, "revolute", { { "joint_groups.arm.position_margin_ang", 3.0 } }),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(FreeDriveControllerTest, RejectsMaxVelocityAtVelocityLimit)
{
  // The damping needs room to rise below the velocity limit of 10 rad/s
  EXPECT_EQ(configure(kJoints, "revolute", { { "joint_groups.arm.max_velocity_ang", 10.0 } }),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(FreeDriveControllerTest, DampsWhileActiveAndRestoresControlOnDeactivation)
{
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  // At rest inside the limits, so the drives get the minimum damping
  ASSERT_TRUE(state_storage_.at(2)->set_value(0.0));
  ASSERT_TRUE(state_storage_.at(3)->set_value(0.0));
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
            controller_interface::return_type::OK);

  // Two joints, so each block of the claim order holds two interfaces
  for (std::size_t i = 2; i < 8; i++) {
    EXPECT_DOUBLE_EQ(command(i), 0.0) << command_storage_.at(i)->get_name();
  }
  for (std::size_t i = 8; i < 10; i++) {
    EXPECT_DOUBLE_EQ(command(i), 0.01) << command_storage_.at(i)->get_name();
  }
  for (std::size_t i = 10; i < 12; i++) {
    EXPECT_DOUBLE_EQ(command(i), 0.0) << command_storage_.at(i)->get_name();
  }

  ASSERT_TRUE(state_storage_.at(0)->set_value(0.5));
  // Left-over efforts are cleared, so the gravity compensation adds nothing
  for (std::size_t i = 10; i < 12; i++) {
    ASSERT_TRUE(command_storage_.at(i)->set_value(5.0));
  }
  ASSERT_EQ(controller_.get_node()->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_DOUBLE_EQ(command(0), 0.5);
  expect_original_gains();
  for (std::size_t i = 10; i < 12; i++) {
    EXPECT_DOUBLE_EQ(command(i), 0.0) << command_storage_.at(i)->get_name();
  }
}

TEST_F(FreeDriveControllerTest, PushesRestrictedJointsAwayFromPositionLimits)
{
  // joint2 is continuous and thus claimed first, joint1 is limited to +-3 rad and 100 Nm
  ASSERT_EQ(configure(kJoints, "continuous", { { "joint_groups.arm.position_max_effort_rel", 0.3 } }),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  const double range = 6.0 * M_PI / 180.0;
  // A relative effort of 0.3 of joint1's 100 Nm
  const double limit = 30.0;
  const std::vector<std::pair<double, double>> expected_efforts = {
    { 0.0, 0.0 },
    { 3.0 - range, 0.0 },
    { 3.0 - 0.5 * range, -0.25 * limit },
    // The full effort at the limit and beyond
    { 3.0, -limit },
    { 3.5, -limit },
    { -3.0 + range, 0.0 },
    { -3.0 + 0.5 * range, 0.25 * limit },
    { -3.0, limit },
    { -3.5, limit },
  };
  // The velocities only change the damping, never the efforts
  for (const double velocity : { 0.0, 5.0, -5.0 }) {
    for (const auto& [position, effort] : expected_efforts) {
      ASSERT_TRUE(state_storage_.at(0)->set_value(position));
      ASSERT_TRUE(state_storage_.at(1)->set_value(position));
      ASSERT_TRUE(state_storage_.at(2)->set_value(velocity));
      ASSERT_TRUE(state_storage_.at(3)->set_value(velocity));
      ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
                controller_interface::return_type::OK);
      EXPECT_DOUBLE_EQ(command(10), 0.0) << "continuous joint at " << position << " moving at " << velocity;
      EXPECT_NEAR(command(11), effort, 1e-9) << "restricted joint at " << position << " moving at " << velocity;
    }
  }
}

TEST_F(FreeDriveControllerTest, ScalesPositionLimitEffortWithEffortLimit)
{
  // The full effort limit of joint1
  ASSERT_EQ(configure(kJoints, "continuous", { { "joint_groups.arm.position_max_effort_rel", 1.0 } }),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  ASSERT_TRUE(state_storage_.at(1)->set_value(3.0));
  ASSERT_TRUE(state_storage_.at(3)->set_value(0.0));
  ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
            controller_interface::return_type::OK);
  EXPECT_NEAR(command(11), -100.0, 1e-9);
}

TEST_F(FreeDriveControllerTest, AppliesParameterChangesOnReconfigure)
{
  ASSERT_EQ(configure(kJoints, "continuous", { { "joint_groups.arm.position_max_effort_rel", 0.3 } }),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  const std::vector<std::string> commands = controller_.command_interface_configuration().names;
  const std::vector<std::string> states = controller_.state_interface_configuration().names;
  ASSERT_EQ(controller_.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(controller_.get_node()->set_parameter({ "joint_groups.arm.position_max_effort_rel", 1.0 }).successful);
  ASSERT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // Joints are rebuilt, not appended, and the new effort applies
  EXPECT_EQ(controller_.command_interface_configuration().names, commands);
  EXPECT_EQ(controller_.state_interface_configuration().names, states);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(state_storage_.at(1)->set_value(3.0));
  ASSERT_TRUE(state_storage_.at(3)->set_value(0.0));
  ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
            controller_interface::return_type::OK);
  EXPECT_NEAR(command(11), -100.0, 1e-9);
}

TEST_F(FreeDriveControllerTest, DampsOnlyContinuousJoints)
{
  // A single continuous joint, so no block holds a restricted joint
  ASSERT_EQ(configure({ "joint2" }, "continuous"), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // The damping rises from 0.01 to the preserved d gain 14, the effort stays 0
  for (const auto& [velocity, damping] : std::vector<std::pair<double, double>>{ { 0.0, 0.01 }, { 15.0, 14.0 } }) {
    ASSERT_TRUE(state_storage_.at(1)->set_value(velocity));
    ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
              controller_interface::return_type::OK);
    EXPECT_NEAR(command(4), damping, 1e-9) << "moving at " << velocity;
    EXPECT_DOUBLE_EQ(command(5), 0.0) << "moving at " << velocity;
  }
}

TEST_F(FreeDriveControllerTest, RejectsNonFiniteReadings)
{
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // Neither the d gains nor the efforts may be written from a NaN reading
  ASSERT_TRUE(state_storage_.at(3)->set_value(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
            controller_interface::return_type::ERROR);
  for (std::size_t i = 8; i < 12; i++) {
    EXPECT_TRUE(std::isfinite(command(i))) << command_storage_.at(i)->get_name();
  }
}

TEST_F(FreeDriveControllerTest, SchedulesDampingWithVelocityAndPosition)
{
  // Both joints limited to 10 rad/s, so the band starts at 7 rad/s
  // The shortest release leaves 13.5 % of a weight per update, below the position weight of the last case
  ASSERT_EQ(configure(kJoints, "revolute", { { "velocity_release_time", 0.001 } }),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // The damping rises from 0.01 to the preserved d gains 18 and 19
  const double range = 6.0 * M_PI / 180.0;
  const double half_way_1 = 0.01 + 0.5 * (18.0 - 0.01);
  const double half_way_2 = 0.01 + 0.5 * (19.0 - 0.01);
  const std::vector<std::tuple<double, double, double, double>> expected_damping = {
    // position, velocity, damping of drive 1 and 2
    { 0.0, 5.0, 0.01, 0.01 },
    // Half-way through the band, where smoothstep is 0.5
    { 0.0, 8.5, half_way_1, half_way_2 },
    { 0.0, -8.5, half_way_1, half_way_2 },
    { 0.0, 15.0, 18.0, 19.0 },
    // Half-way into the upper position limit range at rest
    { 3.0 - 0.5 * range, 0.0, half_way_1, half_way_2 },
  };
  for (const auto& [position, velocity, damping_1, damping_2] : expected_damping) {
    ASSERT_TRUE(state_storage_.at(0)->set_value(position));
    ASSERT_TRUE(state_storage_.at(1)->set_value(position));
    ASSERT_TRUE(state_storage_.at(2)->set_value(velocity));
    ASSERT_TRUE(state_storage_.at(3)->set_value(velocity));
    ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
              controller_interface::return_type::OK);
    EXPECT_NEAR(command(8), damping_1, 1e-9) << "at " << position << " moving at " << velocity;
    EXPECT_NEAR(command(9), damping_2, 1e-9) << "at " << position << " moving at " << velocity;
  }
}

TEST_F(FreeDriveControllerTest, FadesVelocityLimitDampingWithReleaseTime)
{
  // A velocity limit of 10 rad/s with the default release of 0.2 s, drive 1 damps with at most its 18
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  const auto update = [this] {
    return controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate));
  };

  // Too fast: the damping rises at once
  ASSERT_TRUE(state_storage_.at(2)->set_value(15.0));
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_NEAR(command(8), 18.0, 1e-9);

  // Slow again: the damping fades by about 1 % per update at 500 Hz
  ASSERT_TRUE(state_storage_.at(2)->set_value(0.0));
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_GT(command(8), 17.6);
  EXPECT_LT(command(8), 18.0);
  // After 1 s, five release times, it is close to the minimum
  for (unsigned int i = 0; i < kUpdateRate; i++) {
    ASSERT_EQ(update(), controller_interface::return_type::OK);
  }
  EXPECT_LT(command(8), 0.2);
}

TEST_F(FreeDriveControllerTest, ResetsVelocityLimitDampingOnReactivation)
{
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(state_storage_.at(2)->set_value(15.0));
  ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
            controller_interface::return_type::OK);
  ASSERT_NEAR(command(8), 18.0, 1e-9);

  // At rest after reactivation the damping starts at the minimum, without a release
  ASSERT_EQ(controller_.get_node()->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(state_storage_.at(2)->set_value(0.0));
  ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
            controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command(8), 0.01);
}

TEST_F(FreeDriveControllerTest, KeepsMinimumDampingAboveLowerDriveGain)
{
  ASSERT_EQ(configure(kJoints, "revolute", { { "joint_groups.arm.damping", 5.0 } }),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_TRUE(command_storage_.at(8)->set_value(2.0));
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // Drive 1 with its own d gain of 2 stays at the minimum of 5, at rest and too fast
  for (const double velocity : { 0.0, 15.0 }) {
    ASSERT_TRUE(state_storage_.at(2)->set_value(velocity));
    ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
              controller_interface::return_type::OK);
    EXPECT_DOUBLE_EQ(command(8), 5.0) << "moving at " << velocity;
  }
}

TEST_F(FreeDriveControllerTest, FailsActivationWithoutDriveDamping)
{
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_TRUE(command_storage_.at(9)->set_value(0.0));

  EXPECT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  // All gains are back, including the missing one
  for (std::size_t i = 4; i < 9; i++) {
    EXPECT_DOUBLE_EQ(command(i), 10.0 + static_cast<double>(i)) << command_storage_.at(i)->get_name();
  }
  EXPECT_DOUBLE_EQ(command(9), 0.0);
}

TEST_F(FreeDriveControllerTest, FailsActivationWithInfiniteDriveDamping)
{
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_TRUE(command_storage_.at(9)->set_value(std::numeric_limits<double>::infinity()));

  EXPECT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(FreeDriveControllerTest, MapsDampingToCoupledDrives)
{
  // The drive of joint2 also turns joint1, as the elbow drive of a DynaArm turns its shoulder
  // Dynamically typed, so TearDown() can undeclare them again
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  hardware_node_->declare_parameter("torque_coupling.joints", rclcpp::ParameterValue(kJoints), descriptor);
  hardware_node_->declare_parameter("torque_coupling.matrix",
                                    rclcpp::ParameterValue(std::vector<double>{ 1.0, 1.0, 0.0, 1.0 }), descriptor);
  // A velocity limit of 10 rad/s, the cases are ordered so that no weight a drive takes is fading
  ASSERT_EQ(configure(kJoints, "revolute", { { "velocity_release_time", 0.001 } }),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // Drive 1 turns joint1 and takes its weight, drive 2 turns both joints and takes the larger weight
  // Each drive rises from 0.01 to its d gain, 18 and 19
  const double half_way_1 = 0.01 + 0.5 * (18.0 - 0.01);
  const double half_way_2 = 0.01 + 0.5 * (19.0 - 0.01);
  const std::vector<std::tuple<double, double, double, double>> expected_damping = {
    // velocity of joint1 and joint2, damping of drive 1 and 2
    { 0.0, 8.5, 0.01, half_way_2 },
    { 8.5, 0.0, half_way_1, half_way_2 },
    { 15.0, 8.5, 18.0, 19.0 },
    // Moving against each other, drive 2 stands still while drive 1 moves, and drive 1 still damps fully
    { 15.0, -15.0, 18.0, 19.0 },
  };
  for (const auto& [velocity_1, velocity_2, damping_1, damping_2] : expected_damping) {
    ASSERT_TRUE(state_storage_.at(2)->set_value(velocity_1));
    ASSERT_TRUE(state_storage_.at(3)->set_value(velocity_2));
    ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
              controller_interface::return_type::OK);
    EXPECT_NEAR(command(8), damping_1, 1e-9) << "moving at " << velocity_1 << " and " << velocity_2;
    EXPECT_NEAR(command(9), damping_2, 1e-9) << "moving at " << velocity_1 << " and " << velocity_2;
  }

  // At rest with joint1 at its upper limit, both drives take its full position weight
  ASSERT_TRUE(state_storage_.at(0)->set_value(3.0));
  ASSERT_TRUE(state_storage_.at(2)->set_value(0.0));
  ASSERT_TRUE(state_storage_.at(3)->set_value(0.0));
  ASSERT_EQ(controller_.update(controller_.get_node()->now(), rclcpp::Duration::from_seconds(1.0 / kUpdateRate)),
            controller_interface::return_type::OK);
  EXPECT_NEAR(command(8), 18.0, 1e-9);
  EXPECT_NEAR(command(9), 19.0, 1e-9);
}

TEST_F(FreeDriveControllerTest, RejectsInvalidTorqueCoupling)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  hardware_node_->declare_parameter("torque_coupling.joints", rclcpp::ParameterValue(kJoints), descriptor);
  hardware_node_->declare_parameter("torque_coupling.matrix",
                                    rclcpp::ParameterValue(std::vector<double>{ 1.0, 0.0, 0.0, 1.0 }), descriptor);
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller_.get_node()->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  // Rows are the joints, columns the drives
  const double inf = std::numeric_limits<double>::infinity();
  const std::vector<std::string> joints_3 = { "joint1", "joint2", "joint3" };
  const std::vector<std::tuple<std::string, std::vector<std::string>, std::vector<double>>> couplings = {
    { "size mismatch", kJoints, { 1.0, 0.0, 0.0 } },
    { "uncontrolled joint", joints_3, { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0 } },
    { "drive without joint", kJoints, { 0.0, 0.0, 0.0, 1.0 } },
    { "non-finite entry", kJoints, { inf, 0.0, 0.0, 1.0 } },
  };
  for (const auto& [name, joints, matrix] : couplings) {
    ASSERT_TRUE(hardware_node_->set_parameter({ "torque_coupling.joints", joints }).successful) << name;
    ASSERT_TRUE(hardware_node_->set_parameter({ "torque_coupling.matrix", matrix }).successful) << name;
    EXPECT_EQ(controller_.get_node()->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) << name;
  }
}

TEST_F(FreeDriveControllerTest, KeepsPositionTrackingOffWithoutFinitePosition)
{
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // joint1 has no finite position when the control is restored
  ASSERT_TRUE(state_storage_.at(0)->set_value(std::numeric_limits<double>::quiet_NaN()));
  ASSERT_TRUE(state_storage_.at(1)->set_value(0.5));
  ASSERT_EQ(controller_.get_node()->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // Its position target stays as it was and its p and i gains stay 0, so it cannot jump
  EXPECT_TRUE(std::isfinite(command(0)));
  EXPECT_DOUBLE_EQ(command(4), 0.0);
  EXPECT_DOUBLE_EQ(command(6), 0.0);
  EXPECT_DOUBLE_EQ(command(8), 18.0);
  // joint2 gets its position and all gains back
  EXPECT_DOUBLE_EQ(command(1), 0.5);
  for (const std::size_t i : { 5, 7, 9 }) {
    EXPECT_DOUBLE_EQ(command(i), 10.0 + static_cast<double>(i)) << command_storage_.at(i)->get_name();
  }
}

TEST_F(FreeDriveControllerTest, KeepsPositionTrackingOffIfPositionTargetIsUnwritable)
{
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // A lock held by this thread makes writing joint1's position target from the deactivating thread fail
  ASSERT_TRUE(command_storage_.at(0)->set_value(-1.0));
  ASSERT_TRUE(state_storage_.at(0)->set_value(0.3));
  {
    const std::shared_lock<std::shared_mutex> unwritable(command_storage_.at(0)->get_mutex());
    EXPECT_EQ(std::async(std::launch::async, [this] { return controller_.get_node()->deactivate().id(); }).get(),
              lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }

  // The old target stays, so joint1's p and i gains stay 0 and it cannot jump there
  EXPECT_DOUBLE_EQ(command(0), -1.0);
  EXPECT_DOUBLE_EQ(command(4), 0.0);
  EXPECT_DOUBLE_EQ(command(6), 0.0);
  EXPECT_DOUBLE_EQ(command(8), 18.0);
}

TEST_F(FreeDriveControllerTest, RestoresGainsIfActivationFails)
{
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  // A lock held by this thread makes the access from the activating thread fail
  const auto activate = [this] {
    return std::async(std::launch::async, [this] { return controller_.get_node()->activate().id(); }).get();
  };

  ASSERT_TRUE(command_storage_.at(0)->set_value(1.5));
  ASSERT_TRUE(command_storage_.at(1)->set_value(-1.5));
  ASSERT_TRUE(state_storage_.at(0)->set_value(0.3));
  ASSERT_TRUE(state_storage_.at(1)->set_value(-0.4));
  {
    const std::shared_lock<std::shared_mutex> unwritable(command_storage_.at(3)->get_mutex());
    EXPECT_EQ(activate(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }
  // No p gain was replaced yet, so both joints keep tracking their original targets
  expect_original_gains();
  EXPECT_DOUBLE_EQ(command(0), 1.5);
  EXPECT_DOUBLE_EQ(command(1), -1.5);

  ASSERT_TRUE(state_storage_.at(0)->set_value(0.5));
  {
    const std::unique_lock<std::shared_mutex> unreadable(command_storage_.at(9)->get_mutex());
    EXPECT_EQ(activate(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }
  expect_original_gains();
  EXPECT_DOUBLE_EQ(command(0), 0.5);

  {
    const std::shared_lock<std::shared_mutex> unwritable(command_storage_.at(9)->get_mutex());
    EXPECT_EQ(activate(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }
  expect_original_gains();

  {
    const std::shared_lock<std::shared_mutex> unwritable(command_storage_.at(11)->get_mutex());
    EXPECT_EQ(activate(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  }
  expect_original_gains();

  // The controller stays inactive, so it can be activated again right away
  EXPECT_EQ(activate(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
}

TEST_F(FreeDriveControllerTest, RestoresControlOnError)
{
  ASSERT_EQ(configure(kJoints), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  assign_interfaces();
  ASSERT_EQ(controller_.get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  for (std::size_t i = 10; i < 12; i++) {
    ASSERT_TRUE(command_storage_.at(i)->set_value(5.0));
  }

  ASSERT_TRUE(state_storage_.at(0)->set_value(0.7));
  EXPECT_EQ(controller_.on_error(controller_.get_node()->get_current_state()),
            controller_interface::CallbackReturn::SUCCESS);
  EXPECT_DOUBLE_EQ(command(0), 0.7);
  expect_original_gains();
  for (std::size_t i = 10; i < 12; i++) {
    EXPECT_DOUBLE_EQ(command(i), 0.0) << command_storage_.at(i)->get_name();
  }
}

TEST(ControllerRegistryTest, EveryRegisteredControllerHasAnActivationCase)
{
  std::set<std::type_index> tested;
  for (const auto& test_case : controller_cases()) {
    const auto controller = test_case.make();
    tested.emplace(typeid(*controller));
  }

  std::size_t registered = 0;
  // Plugins are declared per base class, so chainable controllers need their own loader
  auto check_registered = [&](auto& loader) {
    for (const auto& lookup_name : loader.getDeclaredClasses()) {
      if (lookup_name.rfind("duatic_controllers/", 0) != 0) {
        continue;
      }
      ++registered;
      const auto controller = loader.createUniqueInstance(lookup_name);
      EXPECT_TRUE(tested.count(typeid(*controller)) == 1) << lookup_name << " has no case in controller_cases()";
    }
  };
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader("controller_interface", "controller_"
                                                                                                   "interface::"
                                                                                                   "ControllerInterfac"
                                                                                                   "e");
  check_registered(loader);
  pluginlib::ClassLoader<controller_interface::ChainableControllerInterface> chainable_loader("controller_interface",
                                                                                              "controller_interface::"
                                                                                              "ChainableControllerInter"
                                                                                              "face");
  check_registered(chainable_loader);
  EXPECT_GT(registered, 0u) << "no duatic_controllers plugins found, is the workspace sourced?";
}
