/*
 * Copyright 2026 Duatic AG
 */

#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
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
using duatic::duadrive_interface::DuaDriveInterfaceMock;

class InspectableMockDrive : public DuaDriveInterfaceMock
{
public:
  using DuaDriveInterfaceMock::DuaDriveInterfaceMock;
  using UniquePtr = std::unique_ptr<InspectableMockDrive>;

  std::optional<int> ethercat_thread_cpu() const
  {
    return params_.ethercat_thread_cpu;
  }

  std::optional<int> ethercat_thread_priority() const
  {
    return params_.ethercat_thread_priority;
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

std::string joint(const std::string& name, const std::string& drive_parameter_file)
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
      <param name="communication_timeout">100</param>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
      <state_interface name="effort"/>
      <state_interface name="acceleration"/>
      <command_interface name="position"/>
      <command_interface name="velocity"/>
      <command_interface name="effort"/>
    </joint>)";
}

// hardware_parameters are further <param> tags of the hardware component
std::string urdf(const std::string& drive_parameter_file, const std::string& hardware_parameters)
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
      <param name="initial_positions">[0.0, 0.0]</param>)" +
         hardware_parameters + R"(
    </hardware>)" +
         joint("joint1", drive_parameter_file) + joint("joint2", drive_parameter_file) + R"(
  </ros2_control>
</robot>
)";
}

std::string parameter(const std::string& name, const std::string& value)
{
  return "<param name=\"" + name + "\">" + value + "</param>";
}

class EthercatThreadSettingsTest : public testing::Test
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
    drive_parameter_file_ = std::filesystem::temp_directory_path() /
                            ("test_ethercat_thread_settings_" + std::to_string(getpid()) + ".yaml");
    // The mock drives start with the PID gains of this file
    std::ofstream(drive_parameter_file_) << "modes:\n  - name: JointPositionVelocityTorquePidGains\n    gains: { p: "
                                            "600.0, i: 0.5, d: 20.0 }\n";
  }

  void TearDown() override
  {
    std::filesystem::remove(drive_parameter_file_);
  }

  hardware_interface::HardwareComponentParams params_with(const std::string& hardware_parameters)
  {
    hardware_interface::HardwareComponentParams params;
    params.hardware_info =
        hardware_interface::parse_control_resources_from_urdf(urdf(drive_parameter_file_, hardware_parameters))[0];
    params.clock = std::make_shared<rclcpp::Clock>();
    return params;
  }

  std::filesystem::path drive_parameter_file_;
};
}  // namespace

TEST_F(EthercatThreadSettingsTest, EveryDriveGetsTheSettingsOfTheHardwareComponent)
{
  TwoDriveSystem system;
  const auto settings = parameter("ethercat_thread_cpu", "3") + parameter("ethercat_thread_priority", "60");
  ASSERT_EQ(system.init(params_with(settings)), hardware_interface::CallbackReturn::SUCCESS);

  for (const std::size_t index : { 0u, 1u }) {
    EXPECT_EQ(system.drive(index).ethercat_thread_cpu(), 3) << index;
    EXPECT_EQ(system.drive(index).ethercat_thread_priority(), 60) << index;
  }
}

TEST_F(EthercatThreadSettingsTest, WithoutThemNothingIsSet)
{
  TwoDriveSystem system;
  ASSERT_EQ(system.init(params_with("")), hardware_interface::CallbackReturn::SUCCESS);

  EXPECT_EQ(system.drive(0).ethercat_thread_cpu(), std::nullopt);
  EXPECT_EQ(system.drive(0).ethercat_thread_priority(), std::nullopt);
}

TEST_F(EthercatThreadSettingsTest, MinusOneLeavesTheThreadUnpinned)
{
  TwoDriveSystem system;
  ASSERT_EQ(system.init(params_with(parameter("ethercat_thread_cpu", " -1 "))),
            hardware_interface::CallbackReturn::SUCCESS);

  EXPECT_EQ(system.drive(0).ethercat_thread_cpu(), -1);
  EXPECT_EQ(system.drive(0).ethercat_thread_priority(), std::nullopt);
}

TEST_F(EthercatThreadSettingsTest, ASettingThatIsNotAWholeNumberFailsInit)
{
  for (const std::string name : { "ethercat_thread_cpu", "ethercat_thread_priority" }) {
    for (const std::string value : { "two", "3.5", "3 cores" }) {
      TwoDriveSystem system;
      EXPECT_EQ(system.init(params_with(parameter(name, value))), hardware_interface::CallbackReturn::FAILURE)
          << name << " = " << value;
    }
  }
}

TEST_F(EthercatThreadSettingsTest, ASettingOutOfRangeFailsInit)
{
  {
    TwoDriveSystem system;
    EXPECT_EQ(system.init(params_with(parameter("ethercat_thread_cpu", "-2"))),
              hardware_interface::CallbackReturn::FAILURE);
  }
  for (const std::string priority : { "0", "100", "-1" }) {
    TwoDriveSystem system;
    EXPECT_EQ(system.init(params_with(parameter("ethercat_thread_priority", priority))),
              hardware_interface::CallbackReturn::FAILURE)
        << priority;
  }
}
