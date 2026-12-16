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

// System
#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <unordered_map>
#include <filesystem>
#include <set>

// ros2_control hardware_interface
#include <rclcpp/rclcpp.hpp>
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include <urdf/model.h>  // NOLINT(build/include_order)
// ROS
#include <rclcpp/macros.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <ament_index_cpp/get_package_share_path.hpp>

// sdk
#include <duatic_duadrive_interface/interface_utils.hpp>
#include <duatic_duadrive_interface/string_utils.hpp>
#include <duatic_duadrive_interface/duadrive_interface_base.hpp>
#include <duatic_duadrive_interface/duadrive_interface_mock.hpp>
#include <duatic_duadrive_interface/ethercat_thread_settings.hpp>
#include <duatic_duadrive_interface/coupled_kinematics_translator.hpp>
#include <duatic_duadrive_interface/coupled_kinematics_types.hpp>
#include <duatic_duadrive_interface/coupled_kinematics_position_limiter.hpp>
#include <duatic_duadrive_interface/dynamic_model/dynamic_model.hpp>
#include <duatic_hardware_interface_plugin_base/data_registry.hpp>
#include <duatic_hardware_interface_plugin_base/hardware_interface_plugin_manager.hpp>

namespace duatic::duadrive_interface
{
/**
 * @tparam DriveTypeT - type of the actuator interface to be used - allows to inject Mock or Real hardware
 * implementations without runtime overhead
 * @tparam kinematics_translator - translation class for translation serial to coupled kinematics and vice versa
 * @tparam enable_advanced_command_limit - Enable the advanced position command limiting algorithm
 */
template <typename DriveTypeT, kinematics::CoupledSerialMapping kinematics_mapping,
          bool enable_advanced_command_limit = false,
          dynamic_model::DynamicModel DynamicModelT = dynamic_model::default_dynamic_model_t<DriveTypeT>>
requires(!is_dua_drive_interface_mock_v<DriveTypeT>) ||
    dynamic_model::MockDynamicModel<DynamicModelT> class CoupledKinematicsHardwareInterfaceBase
  : public hardware_interface::SystemInterface
{
public:
  using kinematics_translator = kinematics::KinematicsTranslator<kinematics_mapping>;

  static constexpr bool is_mock = is_dua_drive_interface_mock_v<DriveTypeT>;

public:
  CoupledKinematicsHardwareInterfaceBase()
    : logger_(rclcpp::get_logger("CoupledKinematicsHardwareInterfaceBase"))
    , plugins_(*this, logger_, plugin_data_, "duatic_hardware_interface_plugin_base",
               "duatic::hardware_interface_plugins::HardwareInterfacePlugin")
  {
  }

  std::vector<hardware_interface::InterfaceDescription> export_unlisted_state_interface_descriptions() override
  {
    // This is rather simple - we just append all state interface descriptions of each drive and are done
    std::vector<hardware_interface::InterfaceDescription> state_interfaces;

    for (const auto& drive : drives_) {
      RCLCPP_INFO_STREAM(logger_, "Setting up state interfaces for drive: " << drive->get_name());
      const auto drive_state_interfaces = drive->get_state_interface_descriptions();
      RCLCPP_INFO_STREAM(logger_, "size: " << drive_state_interfaces.size());
      state_interfaces.insert(state_interfaces.end(), drive_state_interfaces.begin(), drive_state_interfaces.end());
    }

    // // Append exported command interfaces from plugins
    // for (auto& description : plugins_.state_descriptions()) {
    //   state_interfaces.emplace_back(std::move(description));
    // }

    // More interesting is now the internal state data mapping
    for (std::size_t i = 0; i < drives_.size(); i++) {
      auto& drive = drives_.at(i);
      auto& state = state_serial_kinematics_.at(i);

      auto state_mapping = drive->get_default_state_mapping();
      // Now comes the magic - we replace the "position, velocity, acceleration, torque" fields (+ their commanded
      // counterparts) with our local ones that have the translated kinematics
      state_mapping[get_interface_name(drive->get_name(), hardware_interface::HW_IF_POSITION)] = &state.position;
      state_mapping[get_interface_name(drive->get_name(), hardware_interface::HW_IF_VELOCITY)] = &state.velocity;
      state_mapping[get_interface_name(drive->get_name(), hardware_interface::HW_IF_ACCELERATION)] =
          &state.acceleration;
      state_mapping[get_interface_name(drive->get_name(), hardware_interface::HW_IF_EFFORT)] = &state.torque;

      state_mapping[get_interface_name(drive->get_name(), "position_commanded")] = &state.position_commanded;
      state_mapping[get_interface_name(drive->get_name(), "velocity_commanded")] = &state.velocity_commanded;
      state_mapping[get_interface_name(drive->get_name(), "acceleration_commanded")] = &state.acceleration_commanded;
      state_mapping[get_interface_name(drive->get_name(), "effort_commanded")] = &state.torque_commanded;

      // Append to our interface global mapping (which is used later on in the configure step to create our final
      // mapping)
      state_interface_pre_mapping_.insert(state_mapping.begin(), state_mapping.end());
    }

    return state_interfaces;
  }
  std::vector<hardware_interface::InterfaceDescription> export_unlisted_command_interface_descriptions() override
  {
    std::vector<hardware_interface::InterfaceDescription> command_interfaces;

    for (const auto& drive : drives_) {
      RCLCPP_INFO_STREAM(logger_, "Setting up command interfaces for drive: " << drive->get_name());
      const auto drive_command_interfaces = drive->get_command_interface_descriptions();
      RCLCPP_INFO_STREAM(logger_, "size: " << drive_command_interfaces.size());
      command_interfaces.insert(command_interfaces.end(), drive_command_interfaces.begin(),
                                drive_command_interfaces.end());
      // Create on this level a freeze_mode interface per drive. We do not actually care about the value
      // but if it is claimed the freeze mode for the specific drive will be activated
      command_interfaces.emplace_back(create_interface_description<bool>(drive->get_name(), "freeze_mode", false));
    }
    // Append the arm wide freeze mode field
    command_interfaces.emplace_back(
        create_interface_description<bool>(this->get_hardware_info().name, "freeze_mode", false));

    // // Append exported command interfaces from plugins
    // for (auto& description : plugins_.command_descriptions()) {
    //   command_interfaces.emplace_back(std::move(description));
    // }

    for (std::size_t i = 0; i < drives_.size(); i++) {
      auto& drive = drives_[i];
      auto& cmd = commands_serial_kinematics_[i];

      auto cmd_mapping = drive->get_default_command_mapping();
      // Now comes the magic - we replace the "position, velocity, acceleration, torque" fields (+ their commanded
      // counterparts) with our local ones that have the translated kinematics
      cmd_mapping[get_interface_name(drive->get_name(), hardware_interface::HW_IF_POSITION)] = &cmd.position;
      cmd_mapping[get_interface_name(drive->get_name(), hardware_interface::HW_IF_VELOCITY)] = &cmd.velocity;
      cmd_mapping[get_interface_name(drive->get_name(), hardware_interface::HW_IF_ACCELERATION)] = &cmd.acceleration;
      cmd_mapping[get_interface_name(drive->get_name(), hardware_interface::HW_IF_EFFORT)] = &cmd.torque;

      // Append to our interface global mapping (which is used later on in the configure step to create our final
      // mapping)
      command_interface_pre_mapping_.insert(cmd_mapping.begin(), cmd_mapping.end());
    }

    return command_interfaces;
  }

  hardware_interface::CallbackReturn
  on_init(const hardware_interface::HardwareComponentInterfaceParams& system_info) override
  {
    RCLCPP_INFO_STREAM(logger_, "on_init");
    const auto system_name = system_info.hardware_info.name;
    // The logger is now a child logger with a more descriptive name
    logger_ = rclcpp::get_logger(system_name + "_hardware_interface");

    // Parse the urdf (we need it for the joint types)
    std::shared_ptr<urdf::Model> urdf_model = std::make_shared<urdf::Model>();
    if (!urdf_model->initString(system_info.hardware_info.original_xml)) {
      RCLCPP_FATAL_STREAM(logger_, "Failed to parse URDF");
      return hardware_interface::CallbackReturn::FAILURE;
    }

    // Initialize embedded dynamic model
    try {
      dynamic_model_.init(system_info, urdf_model);
    } catch (const std::exception& e) {
      RCLCPP_FATAL(logger_, "Failed to initialize dynamic model for the hardware interface: %s\nAborting startup!",
                   e.what());
      return hardware_interface::CallbackReturn::FAILURE;
    }

    // evaluate and verify correct expected number of drives in the hardware description
    if (system_info.hardware_info.joints.size() != kinematics_mapping::input_size()) {
      RCLCPP_FATAL_STREAM(logger_, "Wrong number of joints in hardware info: Expected "
                                       << kinematics_mapping::input_size() << " received "
                                       << system_info.hardware_info.joints.size());
      return hardware_interface::CallbackReturn::FAILURE;
    }

    // Optional real-time settings of the EtherCAT thread, the same for every drive of this component
    const auto ethercat_thread = parse_ethercat_thread_settings(system_info.hardware_info.hardware_parameters, logger_);
    if (!ethercat_thread) {
      return hardware_interface::CallbackReturn::FAILURE;
    }

    // Create DuaDriveInterface instances
    RCLCPP_INFO_STREAM(logger_, "Start with drives: detected " << system_info.hardware_info.joints.size()
                                                               << " joints in the hardware info");

    // Serial-kinematics limits collected per joint.
    std::vector<double> serial_maximum_joint_effort;
    std::vector<double> serial_maximum_joint_velocity;
    std::vector<DuaDriveInterfaceParameters> drive_parameters;  // Partially filled, coupled quantities are added later

    // Reason we collect the limits separately: need to be converted into coupled coordinates before being applied
    const auto joint_count = system_info.hardware_info.joints.size();
    serial_maximum_joint_effort.reserve(joint_count);
    serial_maximum_joint_velocity.reserve(joint_count);
    drive_parameters.reserve(joint_count);

    for (const auto& joint : system_info.hardware_info.joints) {
      const auto ethercat_address = std::stoi(joint.parameters.at("ethercat_address"));
      const auto ethercat_bus = joint.parameters.at("ethercat_bus");
      const auto joint_name = joint.name;
      const auto drive_parameter_file_path = joint.parameters.at("drive_parameter_file_path");
      const auto urdf_joint = urdf_model->getJoint(joint_name);
      const bool has_brake = utils::str_to_bool(joint.parameters.at("has_brake"));
      const std::chrono::milliseconds communication_timeout{ std::stoi(joint.parameters.at("communication_timeout")) };
      if (communication_timeout.count() <= 0) {
        RCLCPP_FATAL_STREAM(
            logger_, "communication_timeout must be a positive number of ms, got: " << communication_timeout.count());
        return hardware_interface::CallbackReturn::FAILURE;
      }
      const auto brake_clearance = std::stod(joint.parameters.at("brake_clearance"));
      if (!(brake_clearance > 0.0)) {
        RCLCPP_FATAL_STREAM(logger_, "brake_clearance must be a positive number of rad, got: " << brake_clearance);
        return hardware_interface::CallbackReturn::FAILURE;
      }

      if (!urdf_joint) {
        RCLCPP_FATAL_STREAM(logger_, "Failed to obtain joint from urdf: " << joint_name);
        return hardware_interface::CallbackReturn::FAILURE;
      }

      // Enforce limits on every joint
      if (urdf_joint->limits) {
        serial_maximum_joint_effort.push_back(urdf_joint->limits->effort);
        serial_maximum_joint_velocity.push_back(urdf_joint->limits->velocity);
      } else {
        RCLCPP_FATAL_STREAM(logger_, "Joint has no limits defined in urdf: " << joint_name
                                                                             << " please define all relevant limits");
        return hardware_interface::CallbackReturn::FAILURE;
      }

      RCLCPP_INFO_STREAM(logger_, "Setup drive instance for joint: " << joint_name
                                                                     << " on ethercat bus:" << ethercat_bus
                                                                     << " at address: " << ethercat_address);
      RCLCPP_INFO_STREAM(logger_, "Actuator has brake included: " << std::boolalpha << has_brake);
      RCLCPP_INFO_STREAM(logger_, "Drive parameter file: " << drive_parameter_file_path);
      // We do not startup a drive without a parameter file on purpose
      // even though this is possible we want to make sure that we use the parameteritation from the file
      if (!std::filesystem::exists(drive_parameter_file_path)) {
        RCLCPP_ERROR_STREAM(logger_, "Drive parameter file does not exist!");
        return hardware_interface::CallbackReturn::FAILURE;
      }
      // create the actual drive interface instance
      drives_.emplace_back(std::make_unique<DriveTypeT>(logger_));
      // As we need to apply the kinematic translation we need some place to store the corresponding data
      // TODO(firesurfer) we could ellide copies if we would directly use pointers on the state interface
      state_coupled_kinematics_.emplace_back(CoupledJointState{});
      state_serial_kinematics_.emplace_back(SerialJointState{});

      const auto position_limits = system_info.hardware_info.limits.at(joint_name);

      // Disable position limits for joint types where it does not make sense
      // (the limiter treats lower == upper == 0.0 as "disabled")
      auto limit_lower = position_limits.min_position;
      auto limit_upper = position_limits.max_position;

      if (urdf_joint->type != urdf::Joint::REVOLUTE && urdf_joint->type != urdf::Joint::PRISMATIC) {
        limit_lower = 0.0;
        limit_upper = 0.0;
        RCLCPP_INFO_STREAM(logger_, "Disable advanced position limiter for: " << joint_name);
      } else {
        RCLCPP_INFO_STREAM(logger_, "Position limits (serial): min: " << position_limits.min_position << "rad"
                                                                      << " max: " << position_limits.max_position
                                                                      << "rad");
      }
      RCLCPP_INFO_STREAM(logger_, "Maximum joint torque (serial): " << urdf_joint->limits->effort << "Nm");
      RCLCPP_INFO_STREAM(logger_, "Maximum joint velocity (serial): " << urdf_joint->limits->velocity << "rad/s");

      position_limiters_.emplace_back(AdvancedPositionCommandLimiter{ joint_name, limit_lower, limit_upper });

      // build the fields we use later to translate our command
      commands_coupled_kinematics_.emplace_back(SerialCommand{});
      commands_serial_kinematics_.emplace_back(CoupledCommand{});

      // The coupled quantities are unknown at this point - they are filled in below
      drive_parameters.push_back(DuaDriveInterfaceParameters{
          .ethercat_bus = ethercat_bus,
          .joint_name = joint_name,
          .drive_parameter_file_path = drive_parameter_file_path,
          .device_address = ethercat_address,
          .has_brake = has_brake,
          .brake_clearance = brake_clearance,
          .maximum_joint_effort = 0.0,
          .maximum_joint_velocity = 0.0,
          .communication_timeout = communication_timeout,
          .ethercat_thread_cpu = ethercat_thread->cpu,
          .ethercat_thread_priority = ethercat_thread->priority,
      });
    }

    // Serial -> coupled conversion of all per-joint quantities:
    // Initial positions are a mock-only coordinates parameters.
    // Limits are interval radii and use the limit mapping.
    std::vector<double> serial_initial_positions(drives_.size(), 0.0);

    // TODO(team-software): Probably better to add c-time information on whether to accept
    // position/velocity/dynamics-model or not (independent of being mock or not, e.g. to maybe also include other
    // simulations if necessary)
    // Mock drives require predefined initial positions. This is a pure compile time statement
    if constexpr (is_mock) {
      if (!system_info.hardware_info.hardware_parameters.contains("initial_positions")) {
        RCLCPP_FATAL_STREAM(logger_, "Missing initial positions for mock drives: Aborting startup!");
        return hardware_interface::CallbackReturn::FAILURE;
      }
      const auto positions = parse_initial_positions(system_info.hardware_info.hardware_parameters.at("initial_"
                                                                                                      "positions"));
      if (positions.size() != drives_.size()) {
        RCLCPP_FATAL_STREAM(logger_, "Inconsistent number of initial positions for mock drives: Expected "
                                         << drives_.size() << ", got " << positions.size() << ". Aborting startup!");
        return hardware_interface::CallbackReturn::FAILURE;
      }
      serial_initial_positions = positions;
    }

    // Now convert serial to coupled
    std::vector<SerialCommand> serial_mock_init_states(drives_.size(), SerialCommand{});
    std::vector<SerialCommand> serial_limits(drives_.size(), SerialCommand{});
    for (std::size_t i = 0; i < drives_.size(); i++) {
      serial_mock_init_states[i].position = serial_initial_positions[i];
      serial_limits[i].velocity = serial_maximum_joint_velocity[i];
      serial_limits[i].torque = serial_maximum_joint_effort[i];
      // acceleration intentionally left at 0.0 - there is no acceleration limit to convert
    }

    // Handle limits and initial state separately (needs a different transform)
    std::vector<CoupledCommand> coupled_limits(drives_.size(), CoupledCommand{});
    std::vector<CoupledCommand> coupled_mock_init_states(drives_.size(), CoupledCommand{});
    kinematics_translator::map_from_serial_to_coupled(serial_mock_init_states, coupled_mock_init_states);
    kinematics_translator::map_from_serial_to_coupled_limits(serial_limits, coupled_limits);

    // Now that the coupled quantities are known we can initialize the drives.
    for (std::size_t i = 0; i < drives_.size(); i++) {
      drive_parameters[i].maximum_joint_velocity = coupled_limits[i].velocity;
      drive_parameters[i].maximum_joint_effort = coupled_limits[i].torque;

      RCLCPP_INFO_STREAM(logger_, "Coupled limits for " << drive_parameters[i].joint_name << ":");
      RCLCPP_INFO_STREAM(logger_, " - max joint velocity: " << drive_parameters[i].maximum_joint_velocity << " rad/s");
      RCLCPP_INFO_STREAM(logger_, " - max joint effort  : " << drive_parameters[i].maximum_joint_effort << " Nm");

      drives_[i]->init(drive_parameters[i]);
      current_active_drive_modes_.insert({ drives_[i]->get_name(), duadrive_sdk::v1::ControlMode::Freeze });

      // Only for mock: enforce the starting position and attach the dynamic model
      if constexpr (is_mock) {
        drives_[i]->enforce_position(coupled_mock_init_states[i].position);
        RCLCPP_INFO_STREAM(logger_, "Initial position: " << drive_parameters[i].joint_name
                                                         << " serial: " << serial_initial_positions[i]
                                                         << " coupled: " << coupled_mock_init_states[i].position);
        drives_[i]->register_mock_dynamics(
            [i, this]() { return std::exchange(this->dynamic_model_.mocked_accelerations[i], 0.0); });
      }
    }

    declare_torque_coupling(system_info.hardware_info);

    // Plugins and their available HWI data
    plugin_drive_modes_.assign(drives_.size(), duadrive_sdk::v1::ControlMode::Freeze);
    plugin_brake_released_.assign(drives_.size(), 0);
    plugin_data_.add("serial_state", std::as_const(state_serial_kinematics_));
    plugin_data_.add("serial_command", commands_serial_kinematics_);
    plugin_data_.add("drive_modes", std::as_const(plugin_drive_modes_));
    plugin_data_.add("brake_released", std::as_const(plugin_brake_released_));
    plugin_data_.add("freeze", plugin_freeze_);
    const bool has_node = this->get_node() != nullptr;
    // if (!plugins_.on_init(has_node ? this->get_clock() : std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME))) {
    //   return hardware_interface::CallbackReturn::FAILURE;
    // }

    RCLCPP_INFO_STREAM(logger_, "Done setting up drives");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn
  on_configure([[maybe_unused]] const rclcpp_lifecycle::State& previous_state) override
  {
    for (auto& drive : drives_) {
      // Call configure for each drive and propagate errors if necessary
      // We currently treat every error that can happen in this stage as fatal
      if (drive->configure() != hardware_interface::CallbackReturn::SUCCESS) {
        RCLCPP_FATAL_STREAM(logger_, "Failed to 'configure' drive: " << drive->get_name() << ". Aborting startup!");
        return hardware_interface::CallbackReturn::FAILURE;
      }
    }

    // And obtain the handle for the freeze mode interface
    freeze_mode_interface_ = get_command_interface_handle(get_hardware_info().name + "/freeze_mode");

    // if (!plugins_.on_configure(previous_state)) {
    //   RCLCPP_FATAL(logger_, "Failed to configure a hardware plugin");
    //   return hardware_interface::CallbackReturn::FAILURE;
    // }

    state_interface_mapping_ = create_state_interface_mapping(state_interface_pre_mapping_, *this);
    command_interface_mapping_ = create_command_interface_mapping(command_interface_pre_mapping_, *this);
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  hardware_interface::CallbackReturn
  on_activate([[maybe_unused]] const rclcpp_lifecycle::State& previous_state) override
  {
    for (auto& drive : drives_) {
      // Call activate for each drive and propagate errors if necessary
      // We currently treat every error that can happen in this stage as fatal
      if (drive->activate() != hardware_interface::CallbackReturn::SUCCESS) {
        RCLCPP_FATAL_STREAM(logger_, "Failed to 'activate' drive: " << drive->get_name() << ". Aborting startup!");
        return hardware_interface::CallbackReturn::FAILURE;
      }
    }

    // Enforce an initial read now so that the internal fields are correctly filed
    if (read(rclcpp::Time(), rclcpp::Duration(0, 0)) != hardware_interface::return_type::OK) {
      RCLCPP_FATAL_STREAM(logger_, "Failed to perform initial 'read'. Aborting startup!");
      return hardware_interface::CallbackReturn::FAILURE;
    }

    for (std::size_t i = 0; i < drives_.size(); i++) {
      const auto& drive = drives_[i];
      RCLCPP_INFO_STREAM(logger_, drive->get_name() << " initial values: " << state_serial_kinematics_[i].position
                                                    << " " << state_serial_kinematics_[i].velocity);
    }

    // Now the internal fields are updated an we can update the externally exposed commands
    update_write_command_interfaces(command_interface_mapping_, *this);
    // Explicitly handle the joint position case !
    // Otherwise the external interface will command 0
    for (std::size_t i = 0; i < drives_.size(); i++) {
      const auto& drive = drives_[i];

      this->set_command(get_interface_name(drive->get_name(), hardware_interface::HW_IF_POSITION),
                        state_serial_kinematics_[i].position);
      RCLCPP_INFO_STREAM(logger_, "Set actuator " << drive->get_name()
                                                  << " position command to:" << state_serial_kinematics_[i].position);
      position_limiters_[i].init_last_valid_position(state_serial_kinematics_[i].position);
      // TODO(firesurfer) - do the same for the velocity, acceleration and torque fields ?
    }

    // // Plugins
    // update_plugin_data();
    // if (!plugins_.on_activate(previous_state)) {
    //   RCLCPP_FATAL(logger_, "Failed to activate a hardware plugin. Aborting startup!");
    //   return hardware_interface::CallbackReturn::FAILURE;
    // }

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override
  {
    // Allow the limiters to be re-seeded with the measured position on the next activation
    for (auto& limiter : position_limiters_) {
      limiter.reset();
    }
    for (auto& drive : drives_) {
      // Call deactivate for each drive and propagate errors if necessary
      if (drive->deactivate() != hardware_interface::CallbackReturn::SUCCESS) {
        RCLCPP_FATAL_STREAM(logger_, "Failed to 'deactivate' drive: " << drive->get_name() << ". Aborting startup!");
        return hardware_interface::CallbackReturn::FAILURE;
      }
    }
    // Plugins
    // if (!plugins_.on_deactivate(previous_state)) {
    //   RCLCPP_FATAL(logger_, "Failed to deactivate a hardware plugin");
    //   return hardware_interface::CallbackReturn::FAILURE;
    // }
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override
  {
    // TODO(firesurfer) - replace with std::views::zip (or own implementation) when available
    for (std::size_t i = 0; i < drives_.size(); i++) {
      auto& drive = drives_[i];
      auto& state = state_coupled_kinematics_[i];
      // Try to read from each drive - in case of an error
      if (drive->read(time, period) != hardware_interface::return_type::OK) {
        RCLCPP_ERROR_STREAM(logger_, "Failed to 'read' from drive: " << drive->get_name());
        return hardware_interface::return_type::ERROR;
      }

      // Update the coupled state (one could call this motor readings)
      const auto& latest_reading = drive->get_last_state();
      state.position = latest_reading.joint_position;
      state.velocity = latest_reading.joint_velocity;
      state.acceleration = latest_reading.joint_acceleration;
      state.torque = latest_reading.joint_torque;

      state.position_commanded = latest_reading.joint_position_commanded;
      state.velocity_commanded = latest_reading.joint_velocity_commanded;
      state.acceleration_commanded = latest_reading.joint_acceleration_commanded;
      state.torque_commanded = latest_reading.joint_torque_commanded;

      // Error handling section
      if (latest_reading.current_drive_state == duadrive_sdk::v1::FSMState::Error ||
          latest_reading.current_drive_state == duadrive_sdk::v1::FSMState::Fatal) {
        RCLCPP_ERROR_STREAM_ONCE(logger_,
                                 "Drive: " << drive->get_name() << " is in error/fatal state. Freezing the system");
        error_active_ = true;
      }
      if (drive->communication_has_timeout()) {
        RCLCPP_ERROR_STREAM_ONCE(logger_, "Drive: " << drive->get_name()
                                                    << " reports a communication timeout. Freezing the system");
        error_active_ = true;
      }
    }

    // Now comes the interesting part. We need to take the data from each drive and apply the serial linkage
    // NOTE: This assumes the joints are declared in the correct order (No clue how I could validate that)
    kinematics_translator::map_from_coupled_to_serial(state_coupled_kinematics_, state_serial_kinematics_);
    // Perform the update of the exposed state interface
    update_state_interfaces(state_interface_mapping_, *this);

    // // Plugins
    // if (plugins_.read(time, period) == hardware_interface::return_type::ERROR) {
    //   error_active_ = true;
    // }

    return hardware_interface::return_type::OK;
  }
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override
  {
    // Get commands from the ros2control exposed command interfaces
    update_command_interfaces(command_interface_mapping_, *this);

    // self collision avoidance logic
    // this logic is actually a bit advanced as it allows to move out of positions limits if the drive is current inside
    // a position limit
    if constexpr (enable_advanced_command_limit) {
      for (std::size_t i = 0; i < drives_.size(); i++) {
        if (position_limiters_[i].limit(commands_serial_kinematics_[i], state_serial_kinematics_[i])) {
          auto& clock = *this->get_clock();
          RCLCPP_WARN_STREAM_THROTTLE(logger_, clock, 1000,
                                      "Limiting command for joint: " << position_limiters_[i].get_joint_name());
        }
      }
    }

    // // Plugins, with the modes and brake targets of this cycle
    // update_plugin_data();
    // plugin_freeze_ = false;
    // if (plugins_.write(time, period) == hardware_interface::return_type::ERROR) {
    //   error_active_ = true;
    // }

    // Translated commands to coupled kinematics
    kinematics_translator::map_from_serial_to_coupled(commands_serial_kinematics_, commands_coupled_kinematics_);

    const bool enforced_freeze =
        freeze_mode_interface_->get_optional<bool>().value() || plugin_freeze_ || error_active_;
    // Stage all commands with the coupled
    for (std::size_t i = 0; i < drives_.size(); i++) {
      auto& drive = drives_[i];
      auto& cmd = commands_coupled_kinematics_[i];

      auto command = drive->get_last_command();
      command.joint_position = cmd.position;
      command.joint_velocity = cmd.velocity;
      command.joint_acceleration = cmd.acceleration;
      command.joint_torque = cmd.torque;
      // Forward the enforced freeze mode here
      command.joint_freeze_mode = enforced_freeze;

      drive->stage_command(command);
      // In case we are in a mode that does not control the position we feedback the current position as command to
      // avoid jumps in certain controller constellations
      const auto modes = modes_without_position_control();
      if (modes.find(drive->get_active_drive_mode()) != modes.end()) {
        this->set_command(get_interface_name(drive->get_name(), hardware_interface::HW_IF_POSITION),
                          state_serial_kinematics_[i].position);
      }
    }

    // Mock only: simulate with the (saturated) torques the mock drives actually apply
    if constexpr (is_mock) {
      // NOTE: overwrites both command buffers - they must not be used in their original form after this point
      // (refreshed from the command interfaces in the next cycle)
      for (std::size_t i = 0; i < drives_.size(); i++) {
        commands_coupled_kinematics_[i].torque = drives_[i]->get_saturated_joint_torque();
      }
      kinematics_translator::map_from_coupled_to_serial(commands_coupled_kinematics_, commands_serial_kinematics_);
      dynamic_model_.mock_effort_accelerations(state_serial_kinematics_,
                                               commands_serial_kinematics_);  // This also includes gravity simulation
      dynamic_model_.mocked_accelerations = kinematics_mapping::map_from_serial_to_coupled_coordinates(
          dynamic_model_.mocked_accelerations);  // convert into coupled kinematics
    }

    // Perform actual write action
    // Note this is still asynchronous to the bus communication
    for (auto& drive : drives_) {
      if (drive->write(time, period) != hardware_interface::return_type::OK) {
        RCLCPP_ERROR_STREAM(logger_, "Failed to 'write' to drive: " << drive->get_name());
        return hardware_interface::return_type::ERROR;
      }
    }
    // A brake target write blocks for one SDO round-trip, so at most one drive writes it per cycle, in turn
    for (std::size_t n = 0; n < drives_.size(); n++) {
      const std::size_t i = (next_brake_write_ + n) % drives_.size();
      if (drives_[i]->write_pending_brake_target()) {
        next_brake_write_ = (i + 1) % drives_.size();
        break;
      }
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type
  prepare_command_mode_switch([[maybe_unused]] const std::vector<std::string>& start_interfaces,
                              [[maybe_unused]] const std::vector<std::string>& stop_interfaces) override
  {
    // Prepare command mode switch by selecting the write drive mode depending on the selected interfaces

    for (const auto& interface : stop_interfaces) {
      const auto joint_name = extract_interface_name(interface);
      currently_active_interfaces_[joint_name].erase(interface);
    }
    for (const auto& interface : start_interfaces) {
      const auto joint_name = extract_interface_name(interface);
      currently_active_interfaces_[joint_name].insert(interface);
    }

    // This is now staged and will be applied in the "perform_command_mode_switch" method
    for (const auto& drive : drives_) {
      current_active_drive_modes_[drive->get_name()] =
          select_mode(currently_active_interfaces_[drive->get_name()], logger_);
      RCLCPP_INFO_STREAM(logger_, "Staging new control mode for drive: "
                                      << drive->get_name() << "  " << current_active_drive_modes_[drive->get_name()]);
    }

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type perform_command_mode_switch(const std::vector<std::string>& start_interfaces,
                                                              const std::vector<std::string>& stop_interfaces) override
  {
    // This is run in the realtime context -> We now configure each drive to use the new mode
    // Will be applied in the next "write" run
    for (auto& drive : drives_) {
      drive->configure_drive_mode(current_active_drive_modes_[drive->get_name()]);
      RCLCPP_INFO_STREAM(logger_, "Activating drive mode: " << current_active_drive_modes_[drive->get_name()]
                                                            << " for drive: " << drive->get_name());
    }

    // A claim of target_brake_state starts a brake release, which must measure motor travel from here on
    for (const auto& interface : start_interfaces) {
      for (auto& drive : drives_) {
        if (interface == drive->get_name() + "/target_brake_state") {
          drive->reset_brake_released();
        }
      }
    }
    // The controller's first update in this cycle reads brake_released, so publish the reset value now
    update_state_interfaces(state_interface_mapping_, *this);

    return hardware_interface::return_type::OK;
  }

  virtual ~CoupledKinematicsHardwareInterfaceBase()
  {
    RCLCPP_INFO_STREAM(logger_, "Destructor of DynaArm Hardware Interface called");
  }

protected:
  std::vector<typename DriveTypeT::UniquePtr> drives_;
  std::vector<CoupledJointState> state_coupled_kinematics_;
  std::vector<SerialJointState> state_serial_kinematics_;

  std::vector<CoupledCommand> commands_coupled_kinematics_;
  std::vector<SerialCommand> commands_serial_kinematics_;
  std::vector<AdvancedPositionCommandLimiter> position_limiters_;

  std::unordered_map<std::string, SupportedVariant> state_interface_pre_mapping_;
  std::unordered_map<std::string, SupportedVariant> command_interface_pre_mapping_;

  StateInterfaceMapping state_interface_mapping_;
  CommandInterfaceMapping command_interface_mapping_;

  hardware_interface::CommandInterface::SharedPtr freeze_mode_interface_;

  rclcpp::Logger logger_;

  std::unordered_map<std::string, std::set<std::string>> currently_active_interfaces_;
  std::unordered_map<std::string, duadrive_sdk::v1::ControlMode> current_active_drive_modes_;

  bool error_active_{ false };
  // Drive whose pending brake target is checked first in the next cycle
  std::size_t next_brake_write_{ 0 };

  [[no_unique_address]] DynamicModelT dynamic_model_;  // avoid memory overhead in the case of an empty model class

  // Plugins, and what they can bind to
  hardware_interface_plugins::DataRegistry plugin_data_;
  hardware_interface_plugins::HardwareInterfacePluginManager plugins_;
  std::vector<duadrive_sdk::v1::ControlMode> plugin_drive_modes_;
  /// Whether each drive has no brake or its brake is proven released (1), or not (0)
  std::vector<int> plugin_brake_released_;
  bool plugin_freeze_{ false };

  // Internal methods
  /**
   * @brief Update the plugin data with the current state of the hardware
   */
  void update_plugin_data()
  {
    for (std::size_t k = 0; k < drives_.size(); k++) {
      plugin_drive_modes_[k] = drives_[k]->get_active_drive_mode();
      plugin_brake_released_[k] = drives_[k]->get_last_state().brake_released != 0.0 ? 1 : 0;
    }
  }

  /**
   * @brief publish the mapping from drive torques to joint torques as read-only parameters of the hardware node, so
   * controllers that plan torques per drive do not need their own copy of it
   */
  void declare_torque_coupling(const hardware_interface::HardwareInfo& info)
  {
    const auto node = this->get_node();
    if (!node) {
      RCLCPP_WARN_STREAM(logger_, "No hardware node, the torque coupling is not published");
      return;
    }
    const std::size_t joint_count = info.joints.size();
    std::vector<std::string> joints;
    std::vector<double> coupling(joint_count * joint_count, 0.0);
    for (std::size_t k = 0; k < joint_count; k++) {
      joints.push_back(info.joints[k].name);
      // The mapping is linear, so the torque of one drive at a time gives one column of the matrix
      Eigen::VectorXd drive_torques = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(joint_count));
      drive_torques[static_cast<Eigen::Index>(k)] = 1.0;
      const Eigen::VectorXd joint_torques = kinematics_mapping::map_from_coupled_to_serial_torques(drive_torques);
      for (std::size_t i = 0; i < joint_count; i++) {
        coupling[i * joint_count + k] = joint_torques[static_cast<Eigen::Index>(i)];
      }
    }
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description = "Joints of this hardware in the order of the torque coupling matrix";
    node->declare_parameter("torque_coupling.joints", joints, descriptor);
    descriptor.description = "Row-major matrix mapping the torque of each drive to the torques of the joints";
    node->declare_parameter("torque_coupling.matrix", coupling, descriptor);
  }

  std::vector<double> parse_initial_positions(std::string initial_positions_str)
  {
    std::vector<double> initial_positions;

    // Remove brackets
    initial_positions_str.erase(std::remove(initial_positions_str.begin(), initial_positions_str.end(), '['),
                                initial_positions_str.end());
    initial_positions_str.erase(std::remove(initial_positions_str.begin(), initial_positions_str.end(), ']'),
                                initial_positions_str.end());

    // Split by comma and convert to doubles
    std::stringstream ss(initial_positions_str);
    std::string item;

    while (std::getline(ss, item, ',')) {
      // Trim whitespace
      item.erase(0, item.find_first_not_of(" \t"));
      item.erase(item.find_last_not_of(" \t") + 1);

      try {
        double value = std::stod(item);
        initial_positions.push_back(value);
      } catch (const std::exception& e) {
        RCLCPP_ERROR_STREAM(logger_, "Failed to parse initial position value: " << item);
        initial_positions.push_back(0.0);
      }
    }
    return initial_positions;
  }
};

// NOLINTNEXTLINE(readability/fn_size): cpplint counts the whole class template as one function
}  // namespace duatic::duadrive_interface
