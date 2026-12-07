/*
 * Copyright 2026 Duatic AG
 */

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <numbers>  // NOLINT(build/include_order)
#include <string>

#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/types/hardware_component_params.hpp>
#include <rclcpp/rclcpp.hpp>

#include "duatic_duadrive_interface/coupled_kinematics_hardware_interface.hpp"
#include "duatic_duadrive_interface/coupled_kinematics_invariant_mapping.hpp"
#include "duatic_duadrive_interface/duadrive_interface_mock.hpp"

namespace
{
using duatic::duadrive_interface::CoupledKinematicsHardwareInterfaceBase;
using duatic::duadrive_interface::DuaDriveInterfaceBase;
using duatic::duadrive_interface::DuaDriveInterfaceMock;
using duatic::duadrive_interface::DuaDriveInterfaceParameters;
using std::chrono::milliseconds;
using std::chrono::system_clock;

/**
 * @brief a drive without hardware whose readings the test sets, checked like a real drive
 */
class FakeDrive : public DuaDriveInterfaceBase
{
public:
  using DuaDriveInterfaceBase::DuaDriveInterfaceBase;
  using UniquePtr = std::unique_ptr<FakeDrive>;

  /**
   * @brief store the parameters and set up the interface descriptions
   */
  hardware_interface::CallbackReturn init(const DuaDriveInterfaceParameters& params) override
  {
    params_ = params;
    generate_state_interface_descriptions();
    generate_command_interface_desriptions();
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  /**
   * @brief stand in for a reading the bus delivered at the given stamp
   */
  void receive(const double position, const system_clock::time_point stamp)
  {
    state_.joint_position = position;
    last_reading_update_ = stamp;
  }
};

/**
 * @brief create a fake drive limited to 5 rad/s, which allows 0.03 rad of change for readings 1 ms apart
 */
FakeDrive::UniquePtr fake_drive(const bool continuous_joint = false)
{
  auto drive = std::make_unique<FakeDrive>(rclcpp::get_logger("test_joint_position_jump"));
  DuaDriveInterfaceParameters params{};
  params.joint_name = "joint";
  params.maximum_joint_velocity = 5.0;
  params.continuous_joint = continuous_joint;
  drive->init(params);
  return drive;
}

class TwoFakeDriveSystem
  : public CoupledKinematicsHardwareInterfaceBase<FakeDrive,
                                                  duatic::duadrive_interface::kinematics::InvariantKinematicsMapping<2>>
{
public:
  FakeDrive& drive(const std::size_t index)
  {
    return *drives_.at(index);
  }
};

class InspectableMockDrive : public DuaDriveInterfaceMock
{
public:
  using DuaDriveInterfaceMock::DuaDriveInterfaceMock;
  using UniquePtr = std::unique_ptr<InspectableMockDrive>;

  std::chrono::milliseconds communication_timeout() const
  {
    return params_.communication_timeout;
  }
};

class TwoDriveSystem
  : public CoupledKinematicsHardwareInterfaceBase<InspectableMockDrive,
                                                  duatic::duadrive_interface::kinematics::InvariantKinematicsMapping<2>>
{
public:
  InspectableMockDrive& drive(const std::size_t index)
  {
    return *drives_.at(index);
  }
};

std::string joint(const std::string& name, const std::string& drive_parameter_file,
                  const std::string& communication_timeout_ms)
{
  return R"(
    <joint name=")" +
         name + R"(">
      <param name="ethercat_address">1</param>
      <param name="ethercat_bus">none</param>
      <param name="parent_unit">test</param>
      <param name="drive_parameter_file_path">)" +
         drive_parameter_file + R"(</param>
      <param name="has_brake">false</param>
      <param name="brake_clearance">0.9</param>
      <param name="communication_timeout">)" +
         communication_timeout_ms + R"(</param>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
      <state_interface name="effort"/>
      <state_interface name="acceleration"/>
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <command_interface name="effort"/>
    </joint>)";
}

std::string urdf(const std::string& drive_parameter_file, const std::string& joint2_communication_timeout_ms)
{
  return R"(<?xml version="1.0"?>
<robot name="two_joints">
  <link name="base_link"/>
  <link name="link1"/>
  <link name="link2"/>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="10" velocity="5"/>
  </joint>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="link2"/><axis xyz="0 0 1"/>
    <limit lower="-3" upper="3" effort="10" velocity="5"/>
  </joint>
  <ros2_control name="TwoJointSystem" type="system">
    <hardware>
      <plugin>unused</plugin>
      <param name="initial_positions">[0.0, 0.0]</param>
    </hardware>)" +
         joint("joint1", drive_parameter_file, "100") +
         joint("joint2", drive_parameter_file, joint2_communication_timeout_ms) + R"(
  </ros2_control>
</robot>
)";
}

class CommunicationTimeoutTest : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    drive_parameter_file_ =
        std::filesystem::temp_directory_path() / ("test_communication_timeout_" + std::to_string(getpid()) + ".yaml");
    std::ofstream(drive_parameter_file_) << "{}\n";
  }

  void TearDown() override
  {
    std::filesystem::remove(drive_parameter_file_);
  }

  hardware_interface::HardwareComponentParams params_with_joint2_timeout(const std::string& communication_timeout_ms)
  {
    hardware_interface::HardwareComponentParams params;
    params.hardware_info =
        hardware_interface::parse_control_resources_from_urdf(urdf(drive_parameter_file_, communication_timeout_ms))[0];
    params.clock = std::make_shared<rclcpp::Clock>();
    return params;
  }

  /**
   * @brief initialise, export and configure a system whose drives use a 100 ms communication timeout
   */
  template <typename SystemT>
  void configure(SystemT& system)
  {
    ASSERT_EQ(system.init(params_with_joint2_timeout("100")), hardware_interface::CallbackReturn::SUCCESS);
    system.on_export_state_interfaces();
    system.on_export_command_interfaces();
    ASSERT_EQ(system.on_configure(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  }

  std::filesystem::path drive_parameter_file_;
};
}  // namespace

TEST_F(CommunicationTimeoutTest, DrivesUseTheTimeoutFromTheUrdf)
{
  TwoDriveSystem system;
  ASSERT_EQ(system.init(params_with_joint2_timeout("250")), hardware_interface::CallbackReturn::SUCCESS);
  system.on_export_state_interfaces();
  system.on_export_command_interfaces();
  ASSERT_EQ(system.on_configure(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);

  EXPECT_EQ(system.drive(0).communication_timeout(), std::chrono::milliseconds(100));
  EXPECT_EQ(system.drive(1).communication_timeout(), std::chrono::milliseconds(250));
}

TEST_F(CommunicationTimeoutTest, NonPositiveTimeoutFailsInit)
{
  for (const std::string timeout_ms : { "0", "-5" }) {
    TwoDriveSystem system;
    EXPECT_EQ(system.init(params_with_joint2_timeout(timeout_ms)), hardware_interface::CallbackReturn::FAILURE)
        << timeout_ms;
  }
}

TEST(JointPositionJump, FirstReadingIsNotChecked)
{
  auto drive = fake_drive();
  const auto t0 = system_clock::now();
  drive->receive(100.0, t0);
  EXPECT_FALSE(drive->check_joint_position_jump());

  drive->reset_joint_position_reference();
  drive->receive(-50.0, t0 + milliseconds(1));
  EXPECT_FALSE(drive->check_joint_position_jump());
  drive->receive(-50.01, t0 + milliseconds(2));
  EXPECT_FALSE(drive->check_joint_position_jump());
}

TEST(JointPositionJump, MoveAtTheVelocityLimitIsPlausible)
{
  auto drive = fake_drive();
  const auto t0 = system_clock::now();
  for (int ms = 0; ms <= 100; ms++) {
    drive->receive(0.005 * ms, t0 + milliseconds(ms));
    EXPECT_FALSE(drive->check_joint_position_jump()) << ms;
    // The controller can read again before the bus delivers a new reading
    EXPECT_FALSE(drive->check_joint_position_jump()) << ms;
  }
}

TEST(JointPositionJump, StepAfterAReadingGapIsPlausible)
{
  auto drive = fake_drive();
  const auto t0 = system_clock::now();
  drive->receive(0.0, t0);
  ASSERT_FALSE(drive->check_joint_position_jump());
  // 50 ms of skipped reads at 5 rad/s
  drive->receive(0.25, t0 + milliseconds(50));
  EXPECT_FALSE(drive->check_joint_position_jump());
}

TEST(JointPositionJump, SameStepWithoutAGapIsAJump)
{
  auto drive = fake_drive();
  const auto t0 = system_clock::now();
  drive->receive(0.0, t0);
  ASSERT_FALSE(drive->check_joint_position_jump());
  drive->receive(0.25, t0 + milliseconds(1));
  EXPECT_TRUE(drive->check_joint_position_jump());
}

TEST(JointPositionJump, ReadingFromAnotherDriveIsAJump)
{
  auto drive = fake_drive();
  const auto t0 = system_clock::now();
  drive->receive(0.30, t0);
  ASSERT_FALSE(drive->check_joint_position_jump());

  drive->receive(-2.94, t0 + milliseconds(1));
  const auto jump = drive->check_joint_position_jump();
  ASSERT_TRUE(jump);
  EXPECT_DOUBLE_EQ(jump->previous_position, 0.30);
  EXPECT_DOUBLE_EQ(jump->position, -2.94);
  EXPECT_DOUBLE_EQ(jump->dt, 0.001);
  EXPECT_DOUBLE_EQ(jump->limit, 0.03);

  // The jump is measured against the last plausible reading, not the implausible one
  drive->receive(-2.94, t0 + milliseconds(2));
  EXPECT_TRUE(drive->check_joint_position_jump());
  drive->receive(0.30, t0 + milliseconds(3));
  EXPECT_FALSE(drive->check_joint_position_jump());
}

TEST(JointPositionJump, FullTurnOfARevoluteJointIsAJump)
{
  auto drive = fake_drive();
  const auto t0 = system_clock::now();
  drive->receive(0.30, t0);
  ASSERT_FALSE(drive->check_joint_position_jump());
  drive->receive(0.30 + 2.0 * std::numbers::pi, t0 + milliseconds(1));
  EXPECT_TRUE(drive->check_joint_position_jump());
}

TEST(JointPositionJump, ContinuousJointMayWrapAround)
{
  auto wheel = fake_drive(true);
  const auto t0 = system_clock::now();
  wheel->receive(3.14, t0);
  ASSERT_FALSE(wheel->check_joint_position_jump());
  wheel->receive(-3.14, t0 + milliseconds(1));
  EXPECT_FALSE(wheel->check_joint_position_jump());
  wheel->receive(-3.14 + 4.0 * std::numbers::pi + 0.005, t0 + milliseconds(2));
  EXPECT_FALSE(wheel->check_joint_position_jump());
  wheel->receive(1.0, t0 + milliseconds(3));
  EXPECT_TRUE(wheel->check_joint_position_jump());
}

TEST(JointPositionJump, NanPositionIsAJump)
{
  auto drive = fake_drive();
  const auto t0 = system_clock::now();
  drive->receive(0.30, t0);
  ASSERT_FALSE(drive->check_joint_position_jump());
  drive->receive(std::numeric_limits<double>::quiet_NaN(), t0 + milliseconds(1));
  EXPECT_TRUE(drive->check_joint_position_jump());
}

TEST(JointPositionJump, ClockStepBackwardsIsNotAJump)
{
  auto drive = fake_drive();
  const auto t0 = system_clock::now();
  drive->receive(0.30, t0);
  ASSERT_FALSE(drive->check_joint_position_jump());
  drive->receive(0.305, t0 - std::chrono::seconds(1));
  EXPECT_FALSE(drive->check_joint_position_jump());
}

using JointPositionJumpSystemTest = CommunicationTimeoutTest;

TEST_F(JointPositionJumpSystemTest, JumpOfOneDriveFreezesAllDrives)
{
  TwoFakeDriveSystem system;
  ASSERT_NO_FATAL_FAILURE(configure(system));

  const auto t0 = system_clock::now();
  system.drive(0).receive(0.30, t0);
  system.drive(1).receive(1.0, t0);
  ASSERT_EQ(system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system.write(rclcpp::Time(), rclcpp::Duration(0, 0)), hardware_interface::return_type::OK);
  EXPECT_FALSE(system.drive(0).get_last_command().joint_freeze_mode);
  EXPECT_FALSE(system.drive(1).get_last_command().joint_freeze_mode);

  // Stamped now, so that only the jump and not a communication timeout can freeze the system
  const auto t1 = system_clock::now();
  system.drive(0).receive(-2.94, t1);
  system.drive(1).receive(1.0, t1);
  ASSERT_EQ(system.read(rclcpp::Time(), rclcpp::Duration(0, 0)), hardware_interface::return_type::OK);
  ASSERT_EQ(system.write(rclcpp::Time(), rclcpp::Duration(0, 0)), hardware_interface::return_type::OK);
  EXPECT_TRUE(system.drive(0).get_last_command().joint_freeze_mode);
  EXPECT_TRUE(system.drive(1).get_last_command().joint_freeze_mode);
}

TEST_F(JointPositionJumpSystemTest, FirstReadingAfterActivationIsNotChecked)
{
  TwoFakeDriveSystem system;
  ASSERT_NO_FATAL_FAILURE(configure(system));

  const auto t0 = system_clock::now();
  system.drive(0).receive(0.30, t0);
  system.drive(1).receive(1.0, t0);
  ASSERT_EQ(system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);

  // The joint moved while the system was inactive
  system.drive(0).receive(2.0, t0 + milliseconds(1));
  ASSERT_EQ(system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(system.write(rclcpp::Time(), rclcpp::Duration(0, 0)), hardware_interface::return_type::OK);
  EXPECT_FALSE(system.drive(0).get_last_command().joint_freeze_mode);
}

TEST_F(JointPositionJumpSystemTest, MockDrivesAreNotChecked)
{
  TwoDriveSystem system;
  ASSERT_NO_FATAL_FAILURE(configure(system));
  ASSERT_EQ(system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);

  // A mock drive in position control jumps straight to its command
  system.drive(0).enforce_position(2.5);
  ASSERT_EQ(system.read(rclcpp::Time(), rclcpp::Duration(0, 0)), hardware_interface::return_type::OK);
  ASSERT_EQ(system.write(rclcpp::Time(), rclcpp::Duration(0, 0)), hardware_interface::return_type::OK);
  EXPECT_FALSE(system.drive(0).get_last_command().joint_freeze_mode);
}
