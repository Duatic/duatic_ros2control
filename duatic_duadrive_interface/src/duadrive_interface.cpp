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
 * products derived from this software without  hardware_interface::CallbackReturn activate();t specific prior written
 * permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*stl*/
#include <filesystem>
#include <fstream>

/*drive sdk*/
#include "ecat_sdk_master/EthercatMasterSingleton.hpp"

/*project*/
#include "duatic_duadrive_interface/duadrive_interface.hpp"
#include "duatic_duadrive_interface/interface_utils.hpp"

namespace duatic::duadrive_interface
{

namespace
{
/**
 * @brief First CPU the kernel isolates from the scheduler (isolcpus).
 * @return The CPU number, or -1 when no CPU is isolated.
 */
int first_isolated_cpu()
{
  std::ifstream isolated("/sys/devices/system/cpu/isolated");
  int cpu = -1;
  if (!(isolated >> cpu)) {
    return -1;
  }
  return cpu;
}
}  // namespace

DuaDriveInterface::DuaDriveInterface(rclcpp::Logger logger) : DuaDriveInterfaceBase(logger)
{
}
DuaDriveInterface::~DuaDriveInterface()
{
  RCLCPP_INFO_STREAM(logger_, "Destructor of DuaDriveHardwareInterface Hardware Interface called");
  if (ecat_master_handle_.ecat_master) {
    RCLCPP_INFO_STREAM(logger_, "Releasing ethercat master");
    ecat_master::EthercatMasterSingleton::instance().releaseMaster(ecat_master_handle_);
    ecat_master_handle_.ecat_master.reset();
  }
}

hardware_interface::CallbackReturn DuaDriveInterface::init(const DuaDriveInterfaceParameters& params)
{
  params_ = params;
  generate_state_interface_descriptions();
  generate_command_interface_desriptions();
  // configure ethercat bus and drives
  const auto ethercat_bus = params.ethercat_bus;
  const ecat_master::EthercatMasterConfiguration ecat_master_config = {
    .name = "DuaDriveHardwareInterface",
    .networkInterface = ethercat_bus,
    .timeStep = 0.001,
    .doBusDiagnosis = false,
    .logErrorCounters = false,
    .rtPrio = params.ethercat_thread_priority.value_or(ecat_master::EthercatMasterConfiguration{}.rtPrio),
    .rtCpu = params.ethercat_thread_cpu ? *params.ethercat_thread_cpu : first_isolated_cpu()
  };  // TODO(firesurfer) set timestep according to the update rate of ros2control (or spin asynchronously)

  // Obtain an instance of the bus from the singleton - if there is no instance it will be created
  ecat_master_handle_ = ecat_master::EthercatMasterSingleton::instance().aquireMaster(
      ecat_master_config, std::bind(&DuaDriveInterface::on_bus_startup_finished, this));

  const auto joint_name = params.joint_name;
  logger_ = rclcpp::get_logger("DuaDriveHardwareInterface_" + joint_name);

  const auto address = params.device_address;
  // Obtain the parameter file for the currently processed drive
  std::string device_file_path = params.drive_parameter_file_path;
  // If there is no configuration available for the current joint in the passed parameter folder we abort
  if (!std::filesystem::exists(device_file_path)) {
    RCLCPP_FATAL_STREAM(logger_, "No configuration found for joint: " << joint_name << " in: " << device_file_path);
    return hardware_interface::CallbackReturn::FAILURE;
  }
  drive_ = rsl_drive_sdk::DriveEthercatDevice::deviceFromFile(
      device_file_path, joint_name, static_cast<uint32_t>(address), rsl_drive_sdk::PdoTypeEnum::E);

  // And attach it to the ethercat master
  if (!ecat_master_handle_.ecat_master->attachDevice(drive_)) {
    RCLCPP_FATAL_STREAM(logger_, "Could not attach the slave drive to the master for joint: " << joint_name);
    return hardware_interface::CallbackReturn::FAILURE;
  }

  RCLCPP_INFO_STREAM(logger_, "Registered drive: " << joint_name << " at bus address: " << address);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DuaDriveInterface::configure()
{
  ecat_master::EthercatMasterSingleton::instance().markAsReady(ecat_master_handle_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

void DuaDriveInterface::on_bus_startup_finished()
{
  // Log the firmware information of the drive. Might be useful for debugging issues at customer
  rsl_drive_sdk::common::BuildInfo info;
  if (!drive_->getBuildInfo(info)) {
    RCLCPP_ERROR_STREAM(logger_, "Drive: " << get_name() << "failed to read 'build info' from driver");
  }
  std::string drive_model;
  if (!drive_->getDriveModel(drive_model)) {
    RCLCPP_ERROR_STREAM(logger_, "Drive: " << get_name() << "failed to read 'drive model' from driver");
  }

  drive_info_ = { .drive_name = drive_->getName(), .drive_model = drive_model, .drive_build_tag = info.gitTag };

  rsl_drive_sdk::common::Version fw_version;
  if (!drive_->getDriveInfoFirmwareVersion(fw_version)) {
    RCLCPP_ERROR_STREAM(logger_, "Drive: " << get_name() << "failed to read 'firmware version' from driver");
  }
  RCLCPP_INFO_STREAM(logger_, "Drive info:\n   Name: " << get_name() << "\n   Drive model: " << drive_model
                                                       << "\n   Build date: " << info.buildDate << "\n   Git tag: "
                                                       << info.gitTag << "\n   Git hash: " << info.gitHash
                                                       << "\n   Firmware version: " << fw_version);

  const auto gains = drive_->getConfiguration()
                         .getMode(rsl_drive_sdk::mode::ModeEnum::JointPositionVelocityTorquePidGains)
                         ->getPidGains();
  if (!gains) {
    RCLCPP_ERROR_STREAM(logger_, "Drive: " << get_name() << " failed to obtain pid gains");
  }
  command_.p_gain = gains->getP();
  command_.i_gain = gains->getI();
  command_.d_gain = gains->getD();

  RCLCPP_INFO_STREAM(logger_, "PID Gains: " << gains.value());

  // Maximum velocity -- NOTE: this overrides any values configured in the drive config files
  if (!drive_->getGearboxRatio(configured_gear_ratio_)) {
    // Throw as this is ratio is required to calculate the maximum motor velocity
    throw std::runtime_error("Failed to obtain gear ration of drive: " + get_name());
  }

  if (!drive_->getBrakeCurrentState(current_brake_state_)) {
    throw std::runtime_error("Failed to obtain current brake state");
  }
  RCLCPP_INFO_STREAM(logger_, "Current brake state: " << current_brake_state_);
}
hardware_interface::CallbackReturn DuaDriveInterface::activate()
{
  RCLCPP_INFO_STREAM(logger_, "Activate drive: " << drive_->getName());
  // We are now in the realtime loop
  // In case we are in error state clear the error and try again
  rsl_drive_sdk::Statusword status_word;
  drive_->getStatuswordSdo(status_word);
  // Print the current drive state (e.g. warnings, errors, fatals)
  print_drive_status(drive_->getName(), status_word, logger_);
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
  if (status_word.getStateEnum() == rsl_drive_sdk::fsm::StateEnum::Fatal) {
    RCLCPP_FATAL_STREAM(logger_, "Drive: " << get_name() << " is in Fatal state - aborting startup!");
    return hardware_interface::CallbackReturn::FAILURE;
  }

  // Check if the drive is in error state
  // If so we try to clear the errors
  const bool is_in_error_state = status_word.getStateEnum() == rsl_drive_sdk::fsm::StateEnum::Error;
  if (is_in_error_state) {
    RCLCPP_WARN_STREAM(logger_, "Drive: " << get_name() << " is in Error state - trying to reset");
    drive_->setControlword(RSL_DRIVE_CW_ID_CLEAR_ERRORS_TO_STANDBY);
    drive_->updateWrite();
    drive_->updateRead();
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
  // Put into Configure
  if (!drive_->setFSMGoalState(rsl_drive_sdk::fsm::StateEnum::Configure, true, 1.5, 10)) {
    RCLCPP_FATAL_STREAM(logger_, "Drive: " << get_name() << " failed to put drive into configure");
    // return hardware_interface::CallbackReturn::ERROR;
  }

  // In case the drive was in error state we check again if we managed to clear the errors (aka state machine is now in
  // any mode != Error or Fatal)
  if (is_in_error_state) {
    drive_->getStatuswordSdo(status_word);
    if (status_word.getStateEnum() == rsl_drive_sdk::fsm::StateEnum::Error ||
        status_word.getStateEnum() == rsl_drive_sdk::fsm::StateEnum::Fatal) {
      RCLCPP_FATAL_STREAM(logger_,
                          "Drive: " << get_name() << " could not reset/clear errors at startup - aborting startup!");
      return hardware_interface::CallbackReturn::FAILURE;
    }
  }

  // We need to give the drive a bit of time otherwise we do not get valid readings
  int retries = 0;
  while (!drive_->goalStateHasBeenReached()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    retries++;
    if (retries > 100) {
      RCLCPP_WARN_STREAM(logger_, "Drive hasn't reach goal state within 100ms - trying to continue nevertheless - "
                                  "usually it reaches the goal state afterwards");
      break;
    }
  }

  const auto maximum_motor_velocity = params_.maximum_joint_velocity * configured_gear_ratio_ * hw_limits_gain;
  if (maximum_motor_velocity <= 0.0) {
    throw std::runtime_error("Implausible maximum motor velocity of " + std::to_string(maximum_motor_velocity) +
                             " for drive: " + get_name());
  }
  if (!drive_->setMaxMotorVelocity(maximum_motor_velocity)) {
    throw std::runtime_error("Failed to configure maximum motor velocity");
  }
  RCLCPP_INFO_STREAM(logger_, "Maximum joint velocity: " << params_.maximum_joint_velocity << " rad/s");

  // Maximum torque -- NOTE: this overrides any values configured in the drive config files
  const auto maximum_motor_torque = params_.maximum_joint_effort * hw_limits_gain;
  if (maximum_motor_torque <= 0.0) {
    throw std::runtime_error("Implausible maximum motor torque of " + std::to_string(maximum_motor_torque) +
                             " for drive: " + get_name());
  }
  if (!drive_->setMaxJointTorque(maximum_motor_torque)) {
    throw std::runtime_error("Failed to configure maximum joint torque");
  }
  RCLCPP_INFO_STREAM(logger_, "Maximum joint effort: " << params_.maximum_joint_effort << "Nm "
                                                       << " maximum motor torque: " << maximum_motor_torque << " Nm");

  // Perform the initial readout to set the current positions as targets
  if (read(rclcpp::Time{}, rclcpp::Duration(0, 0)) != hardware_interface::return_type::OK) {
    RCLCPP_ERROR_STREAM(logger_, "Initial readout failed for: " << get_name() << " - this is critical!");
    return hardware_interface::CallbackReturn::FAILURE;
  }

  RCLCPP_INFO_STREAM(logger_, "Initial joint position for joint:" << get_name() << " " << state_.joint_position);
  // Validate initial readout - if it is exactly 0.0 something went wrong
  if (state_.joint_position == 0.0) {
    RCLCPP_FATAL_STREAM(logger_, "Initial joint position reading was 0.0 - this is a critical error");
    return hardware_interface::CallbackReturn::FAILURE;
  }

  // We want to enforce disable mode at startup and workaround the SDK limitation of implicitly starting in freeze mode
  rsl_drive_sdk::Command disable_cmd;
  disable_cmd.setModeEnum(rsl_drive_sdk::mode::ModeEnum::Disable);
  disable_cmd.setJointPosition(state_.joint_position);
  drive_->setCommand(disable_cmd);

  // Set joint position command to current position
  command_.joint_position = state_.joint_position;

  if (!drive_->setFSMGoalState(rsl_drive_sdk::fsm::StateEnum::ControlOp, true, 1.0, 10)) {
    RCLCPP_FATAL_STREAM(logger_, "Drive: " << get_name() << " failed to put drive into control op");
    // return hardware_interface::CallbackReturn::ERROR;
  }

  last_reading_update_ = std::chrono::system_clock::now();
  return hardware_interface::CallbackReturn::SUCCESS;
}
hardware_interface::CallbackReturn DuaDriveInterface::deactivate()
{
  if (drive_) {
    // Deactivation engages the brake directly, a target still waiting is obsolete
    pending_brake_target_.reset();
    if (params_.has_brake) {
      // in case we have a brake -> disable drive and engage the brake
      rsl_drive_sdk::Command cmd;
      cmd.setModeEnum(rsl_drive_sdk::mode::ModeEnum::Disable);
      drive_->setCommand(cmd);
      drive_->setBrakeTargetState(rsl_drive_sdk::BrakeState::Engaged);
    } else {
      // in case we have no brake -> enable freeze mode (NOTE: the drives will go into standby state during shutdown and
      // will nevertheless result into a falling arm)
      rsl_drive_sdk::Command cmd;
      cmd.setModeEnum(rsl_drive_sdk::mode::ModeEnum::Freeze);
      drive_->setCommand(cmd);
    }
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DuaDriveInterface::read([[maybe_unused]] const rclcpp::Time& time,
                                                        [[maybe_unused]] const rclcpp::Duration& period)
{
  // Obtain the latest reading from the drive (note: we assume asynchronous spinning)
  rsl_drive_sdk::ReadingExtended reading;
  drive_->getReading(reading);

  const auto& state = reading.getState();

  // Print any status word changes (e.g. motor temperature warning has appeared)
  // TODO(firesurfer) this might be bad to have in the real time loop
  const auto current_status_word = state.getStatusword();
  print_drive_status_changes(get_name(), current_status_word, last_status_word_, logger_);
  last_status_word_ = current_status_word;
  last_reading_update_ = state.getStamp();

  // Now update the state vector
  state_.joint_position = state.getJointPosition();
  state_.joint_velocity = state.getJointVelocity();
  state_.joint_acceleration = state.getJointAcceleration();
  state_.joint_torque = state.getJointTorque();

  state_.current_q = state.getMeasuredCurrentQ();
  state_.current_d = state.getMeasuredCurrentD();
  state_.current_coil_A = state.getMeasuredCurrentPhaseU();
  state_.current_coil_B = state.getMeasuredCurrentPhaseV();
  state_.current_coil_C = state.getMeasuredCurrentPhaseW();

  state_.bus_voltage = state.getVoltage();
  state_.voltage_coil_A = state.getMeasuredVoltagePhaseU();
  state_.voltage_coil_B = state.getMeasuredVoltagePhaseV();
  state_.voltage_coil_C = state.getMeasuredVoltagePhaseW();

  state_.temperature_system = state.getTemperature();
  state_.temperature_coil_A = state.getCoilTemp1();
  state_.temperature_coil_B = state.getCoilTemp2();
  state_.temperature_coil_C = state.getCoilTemp3();

  // These fields are reused
  state_.power_active = state.getGearPosition();
  state_.power_reactive = state.getGearVelocity();

  state_.joint_position_commanded = reading.getCommanded().getJointPosition();
  state_.joint_velocity_commanded = reading.getCommanded().getJointVelocity();
  // This is just as a feedback for certain controllers - we cannot command acceleration to the drive
  state_.joint_acceleration_commanded = command_.joint_acceleration;
  state_.joint_torque_commanded = reading.getCommanded().getJointTorque();
  // The commanded block of the reading is overwritten by the host-side command in the SDK
  // (current is never set there -> 0); use the drive-reported desired current from the state instead
  state_.current_q_commanded = state.getDesiredCurrentQ();
  // Some control mode information
  state_.joint_freeze_mode_commanded = command_.joint_freeze_mode;
  state_.current_drive_mode = active_mode_;
  state_.current_drive_state = state.getStatusword().getStateEnum();

  // Update brake release state
  motor_travel_.update(state.getMotorPosition());
  state_.brake_released = (!params_.has_brake || motor_travel_.span() > params_.brake_clearance) ? 1.0 : 0.0;

  return hardware_interface::return_type::OK;
}
void DuaDriveInterface::reset_brake_released()
{
  motor_travel_.reset();
  state_.brake_released = params_.has_brake ? 0.0 : 1.0;
}
hardware_interface::return_type DuaDriveInterface::write([[maybe_unused]] const rclcpp::Time& time,
                                                         [[maybe_unused]] const rclcpp::Duration& period)
{
  // Only write the command if we are already in the correct state
  if (drive_->goalStateHasBeenReached()) {
    // Convert command vector into an rsl_drive_sdk::Command
    // Make sure to be in the right mode
    rsl_drive_sdk::Command cmd;

    rsl_drive_sdk::mode::PidGainsF gains;
    gains.setP(static_cast<float>(command_.p_gain));
    gains.setI(static_cast<float>(command_.i_gain));
    gains.setD(static_cast<float>(command_.d_gain));

    // Sanitize inputs - might result in weird behaviour otherwise
    sanitize_command_input(command_.joint_position);
    sanitize_command_input(command_.joint_velocity);
    sanitize_command_input(command_.joint_torque);

    cmd.setJointPosition(command_.joint_position);
    cmd.setJointVelocity(command_.joint_velocity);
    cmd.setJointTorque(command_.joint_torque);
    cmd.setPidGains(gains);

    // In case the brake is active we do not allow the freeze mode to be enabled as it might vibrate on the brake
    if (params_.has_brake && current_brake_state_ == rsl_drive_sdk::BrakeState::Engaged &&
        (active_mode_ == rsl_drive_sdk::mode::ModeEnum::Freeze || command_.joint_freeze_mode == 1.0)) {
      cmd.setModeEnum(rsl_drive_sdk::mode::ModeEnum::Disable);
    } else {
      // Enforce freeze mode if desired - otherwise set the currently active mode
      if (command_.joint_freeze_mode == 1.0) {
        cmd.setModeEnum(rsl_drive_sdk::mode::ModeEnum::Freeze);
      } else {
        cmd.setModeEnum(active_mode_);
      }
    }

    // We always fill all command fields but depending on the mode only a subset is used
    drive_->setCommand(cmd);

    // Workaround for arms with brakes -> if the brakes are active we do not allow the freeze mode
    // as it might vibrate on the brake depending on tuning
    if (params_.has_brake && command_.target_brake_state != current_target_brake_state) {
      current_target_brake_state = command_.target_brake_state;
      // Safety check that only valid values are commanded
      if (current_target_brake_state >= 0 && current_target_brake_state < 3) {
        // The SDO blocks, so the system writes the brake targets of its drives one per cycle
        pending_brake_target_ = static_cast<rsl_drive_sdk::BrakeState>(current_target_brake_state);
      }
    }

  } else {
    rsl_drive_sdk::ReadingExtended reading;
    drive_->getReading(reading);

    RCLCPP_ERROR_STREAM_THROTTLE(
        logger_, throttle_clock_, 1000,
        get_name() << " Is not in target FSM Mode: ControlOP actual mode: " << drive_->getActiveStateEnum()
                   << " Raw status word: " << drive_->getStatusword().getData()
                   << " raw status word from reading: " << reading.getState().getStatusword().getData());
  }

  // From this part of the drive API we do not get any feedback. Therefore we can only return OK here
  return hardware_interface::return_type::OK;
}
bool DuaDriveInterface::write_pending_brake_target()
{
  if (!pending_brake_target_ || !drive_->goalStateHasBeenReached()) {
    return false;
  }
  const auto target = *pending_brake_target_;
  pending_brake_target_.reset();
  if (!drive_->setBrakeTargetState(target)) {
    // The brake keeps its state, and so does the freeze guard in write()
    RCLCPP_ERROR_STREAM(logger_, "Failed to write brake target state " << target << " for: " << get_name());
    return true;
  }
  RCLCPP_INFO_STREAM(logger_, "New brake target state:" << target);
  current_brake_state_ = target;
  return true;
}

}  // namespace duatic::duadrive_interface
