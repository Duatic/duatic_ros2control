/*
 * Copyright 2026 Duatic AG
 */

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>

#include <duatic_duadrive_sdk/exceptions.hpp>
#include <duatic_duadrive_sdk/v1/duadrive.hpp>
#include <rclcpp/rclcpp.hpp>

#include "duatic_duadrive_interface/coupled_kinematics_hardware_interface.hpp"
#include "duatic_duadrive_interface/coupled_kinematics_invariant_mapping.hpp"
#include "duatic_duadrive_interface/duadrive_interface_base.hpp"
#include "duatic_duadrive_interface/duadrive_utils.hpp"

namespace
{
using duatic::duadrive_interface::CoupledKinematicsHardwareInterfaceBase;
using duatic::duadrive_interface::DuaDriveInterfaceBase;
using duatic::duadrive_interface::DuaDriveInterfaceParameters;
using duatic::duadrive_interface::is_in_operation;
using duatic::duadrive_interface::take_out_of_operation;
using hardware_interface::CallbackReturn;
namespace sdk = duatic::duadrive_sdk::v1;

/// @brief Drive in ControlOp whose cyclic data works, but every SDO access fails.
class DriveWithoutMailbox : public sdk::DuaDriveBase
{
public:
  DriveWithoutMailbox()
  {
    mock_.sync_read();
    mock_.stage_command(sdk::JointPositionCommand(1.0));
    mock_.set_fsm_goal_state(sdk::FSMState::ControlOp);
    mock_.sync_write();
    mock_.sync_read();
  }
  void sync_read() override
  {
    mock_.sync_read();
  }
  void sync_write() override
  {
    mock_.sync_write();
  }
  void stage_command(const sdk::Command& cmd) override
  {
    mock_.stage_command(cmd);
  }
  bool has_reading() const override
  {
    return mock_.has_reading();
  }
  const sdk::Reading& get_latest_reading() const override
  {
    return mock_.get_latest_reading();
  }
  void set_fsm_goal_state(const sdk::FSMState& goal_state) override
  {
    mock_.set_fsm_goal_state(goal_state);
  }
  sdk::FSMState get_fsm_goal_state() const override
  {
    return mock_.get_fsm_goal_state();
  }
  sdk::FSMState get_current_fsm_state() const override
  {
    return mock_.get_current_fsm_state();
  }
  bool fsm_goal_state_reached() const override
  {
    return mock_.fsm_goal_state_reached();
  }
  bool wait_until_goal_state_reached(const std::chrono::milliseconds wait_time,
                                     const std::chrono::milliseconds check_interval = std::chrono::milliseconds{
                                         1 }) override
  {
    return mock_.wait_until_goal_state_reached(wait_time, check_interval);
  }
  sdk::Statusword read_status_word() override
  {
    throw duatic::duadrive_sdk::DuaDriveAccessError("no mailbox response");
  }
  duatic::message_logger::Logger& get_logger() override
  {
    return mock_.get_logger();
  }
  sdk::DuaDriveConfigurationInterfaceBase& configuration_interface() override
  {
    throw duatic::duadrive_sdk::DuaDriveAccessError("no mailbox response");
  }
  void configure_sdk_shutdown_behavior(const sdk::SDKShutdownBehavior behavior) override
  {
    mock_.configure_sdk_shutdown_behavior(behavior);
  }
  sdk::ControlMode staged_mode() const
  {
    return mock_.get_last_staged_command().get_control_mode();
  }

private:
  sdk::DuaDriveMock mock_{ sdk::FSMState::Standby };
};

/// @brief Drive component that counts its deactivations and fails them on request.
class CountingDrive : public DuaDriveInterfaceBase
{
public:
  using UniquePtr = std::unique_ptr<CountingDrive>;

  using DuaDriveInterfaceBase::DuaDriveInterfaceBase;
  CallbackReturn init(const DuaDriveInterfaceParameters& params) override
  {
    params_ = params;
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn deactivate() override
  {
    deactivations++;
    return fails ? CallbackReturn::FAILURE : CallbackReturn::SUCCESS;
  }

  int deactivations{ 0 };
  bool fails{ false };
};

class ThreeDriveSystem
  : public CoupledKinematicsHardwareInterfaceBase<CountingDrive,
                                                  duatic::duadrive_interface::kinematics::InvariantKinematicsMapping<3>>
{
public:
  ThreeDriveSystem()
  {
    for (const std::string name : { "joint1", "joint2", "joint3" }) {
      DuaDriveInterfaceParameters params;
      params.joint_name = name;
      drives_.push_back(std::make_unique<CountingDrive>(rclcpp::get_logger(name)));
      drives_.back()->init(params);
      position_limiters_.emplace_back(name, -1.0, 1.0);
      position_limiters_.back().init_last_valid_position(0.5);
    }
  }
  CountingDrive& drive(const std::size_t index)
  {
    return *drives_.at(index);
  }
  /**
   * @brief Position the limiter sends for a joint outside its limits that is told to move further out.
   * @param index Index of the joint.
   * @return Position in rad.
   */
  double held_position(const std::size_t index)
  {
    return position_limiters_.at(index).limit(3.0, 2.0);
  }
};
}  // namespace

TEST(TakeOutOfOperation, EngagesTheBrakeAndRequestsStandby)
{
  sdk::DuaDriveMock drive(sdk::FSMState::ControlOp);
  drive.sync_read();

  take_out_of_operation(drive, true);
  drive.sync_read();

  EXPECT_EQ(drive.configuration_interface().read_current_brake_state(), sdk::BrakeState::Engaged);
  EXPECT_EQ(drive.get_last_staged_command().get_control_mode(), sdk::ControlMode::Disable);
  EXPECT_EQ(drive.get_current_fsm_state(), sdk::FSMState::Standby);
}

TEST(TakeOutOfOperation, KeepsTheMotorOnIfTheBrakeCommandFails)
{
  DriveWithoutMailbox drive;
  ASSERT_EQ(drive.get_current_fsm_state(), sdk::FSMState::ControlOp);

  EXPECT_THROW(take_out_of_operation(drive, true), duatic::duadrive_sdk::DuaDriveAccessError);
  // write() of the hardware interface keeps running and sends whatever is staged
  drive.sync_write();
  drive.sync_read();

  EXPECT_EQ(drive.staged_mode(), sdk::ControlMode::JointPosition);
  EXPECT_EQ(drive.get_current_fsm_state(), sdk::FSMState::ControlOp);
}

TEST(TakeOutOfOperation, EndsOperationBeforeTheDriveReportsStandby)
{
  sdk::DuaDriveMock drive(sdk::FSMState::ControlOp);
  drive.set_fsm_goal_state(sdk::FSMState::ControlOp);
  drive.sync_read();
  ASSERT_TRUE(is_in_operation(drive));

  take_out_of_operation(drive, true);
  EXPECT_EQ(drive.get_current_fsm_state(), sdk::FSMState::ControlOp);
  EXPECT_FALSE(is_in_operation(drive));

  drive.sync_read();
  EXPECT_TRUE(drive.fsm_goal_state_reached());
  EXPECT_FALSE(is_in_operation(drive));
}

TEST(TakeOutOfOperation, NeedsNoMailboxWithoutBrake)
{
  DriveWithoutMailbox drive;

  take_out_of_operation(drive, false);
  drive.sync_read();

  EXPECT_EQ(drive.staged_mode(), sdk::ControlMode::Freeze);
  EXPECT_EQ(drive.get_current_fsm_state(), sdk::FSMState::Standby);
}

TEST(SystemDeactivation, ReachesEveryDriveAfterOneFailed)
{
  ThreeDriveSystem system;
  system.drive(1).fails = true;

  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::FAILURE);

  for (std::size_t i = 0; i < 3; i++) {
    EXPECT_EQ(system.drive(i).deactivations, 1) << "drive " << i;
  }
}

TEST(SystemDeactivation, LimitersStayUsableUntilItSucceeds)
{
  ThreeDriveSystem system;
  system.drive(0).fails = true;
  ASSERT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::FAILURE);
  // Debug builds abort here if the limiter was reset, release builds do not track it
  EXPECT_DOUBLE_EQ(system.held_position(0), 0.5);

  system.drive(0).fails = false;
  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
}
