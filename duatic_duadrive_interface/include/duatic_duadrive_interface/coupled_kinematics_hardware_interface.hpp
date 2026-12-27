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
#include <cstdint>
#include <optional>
#include <cassert>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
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

// collision detection (freezes the drives when two bodies of the robot get too close)
#if __has_include(<duatic_collision/collision_detector.hpp>)
#define DUATIC_COLLISION_EXISTS
#include <variant>
#include <duatic_collision/collision_detector.hpp>
#include <duatic_collision/collision_interface.hpp>
#endif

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

namespace duatic::duadrive_interface
{

inline constexpr double kInfinity = std::numeric_limits<double>::infinity();

/**
 * @tparam DriveTypeT - type of the actuator interface to be used - allows to inject Mock or Real hardware
 * implementations without runtime overhead
 * @tparam kinematics_translator - translation class for translation serial to coupled kinematics and vice versa
 * @tparam enable_advanced_command_limit - Enable the advanced position command limiting algorithm
 *
 * Self-collision detection (see CollisionDetector): the robot description (``original_xml``, URDF with capsule bodies
 * and the SRDF appended) needs ``<collision_detection>`` with ``<mode>required|optional|off</mode>`` and
 * ``<margins><safety/><release/></margins>``, else the system does not initialize. Mode "required": enabled, the
 * detector has to work; "optional": enabled if the detector can be built (else a warning); "off": disabled, can be
 * enabled at runtime. Only the joints of this system are checked (pairs moved by another system's joints are not).
 * The safety distance d_s is the ``margin`` [m] of the tag.
 *
 * Every write(), the measured positions are checked. When two bodies get closer than d_s, or the commands would bring
 * them there within the next cycle, the drives freeze (independent of ``<system>/freeze_mode``). It latches: only a
 * *new* collision freezes.
 *
 * The command interface ``<system>/collision_request`` (uint32, a duatic::collision::CollisionDetectionRequest) takes
 * requests like a service call: write() acts on a value other than kNone and writes kNone back.
 * - A value that is not a CollisionDetectionRequest freezes the system (like a drive error, until the next configure).
 * - kEnable / kDisable switch the check. Disabling ends a freeze too.
 * - kRelease (in kFrozen or kDisarmed) starts the release: only outward motion. Pairs below the release distance d_r
 *   (d_r = d_s + the release offset) trip again when they fall below the largest distance they had since (minus a
 *   tolerance), the others as usual. It re-arms when all pairs are above d_r. Position and velocity commands that
 *   would bring a pair within d_r closer in the next cycle are held (apply_collision_filter()).
 * - kEnable and kRelease without a detector freeze the system. kDisable is a warning.
 *
 * The state interface ``<system>/collision_state`` (uint32, a duatic::collision::CollisionDetectionState) is
 * unavailable, disarmed, armed, frozen or releasing (see collision_interface.hpp). Both interfaces always exist;
 * CollisionReleaseController of duatic_advanced_controllers drives them.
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
  CoupledKinematicsHardwareInterfaceBase() : logger_(rclcpp::get_logger("CoupledKinematicsHardwareInterfaceBase"))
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

#ifdef DUATIC_COLLISION_EXISTS
    // Always exported (the interfaces cannot change after the export), also if the collision detection is off
    state_interfaces.emplace_back(create_interface_description<std::uint32_t>(
        this->get_hardware_info().name, "collision_state",
        static_cast<std::uint32_t>(duatic::collision::CollisionDetectionState::kUnavailable)));
#endif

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
#ifdef DUATIC_COLLISION_EXISTS
    state_interface_pre_mapping_[get_interface_name(this->get_hardware_info().name, "collision_state")] =
        &collision_state_;
#endif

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
#ifdef DUATIC_COLLISION_EXISTS
    // Written by the controller that switches the check and ends freezes
    command_interfaces.emplace_back(create_interface_description<std::uint32_t>(
        this->get_hardware_info().name, "collision_request",
        static_cast<std::uint32_t>(duatic::collision::CollisionDetectionRequest::kNone)));
#endif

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
      current_active_drive_modes_.insert({ drives_[i]->get_name(), rsl_drive_sdk::mode::ModeEnum::Freeze });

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

#ifdef DUATIC_COLLISION_EXISTS
    // Collision detection: read required parameters
    const std::string& description = system_info.hardware_info.original_xml;
    using duatic::collision::double_param;
    using duatic::collision::greater_than;
    using duatic::collision::one_of;
    using duatic::collision::string_param;
    const auto values = duatic::collision::parse_collision_params(
        description, { string_param("hardware_interface/mode", one_of({ "required", "optional", "off" })),
                       double_param("hardware_interface/safety_margin", greater_than(0.0)),
                       double_param("hardware_interface/release_margin_offset", greater_than(0.0)) });
    if (!values.has_value()) {
      RCLCPP_FATAL(logger_, "Cannot read the collision detection settings: %s",
                   duatic::collision::to_string(values.error()));
      return hardware_interface::CallbackReturn::FAILURE;
    }
    collision_mode_ = std::get<std::string>((*values)->at("hardware_interface/mode"));
    collision_safety_margin_ = std::get<double>((*values)->at("hardware_interface/safety_margin"));
    collision_release_margin_ = collision_safety_margin_ + std::get<double>((*values)->at("hardware_interface/"
                                                                                          "release_margin_offset"));

    // This system can only measure its own joints
    std::vector<std::string> own_joints;
    for (const auto& joint : system_info.hardware_info.joints) {
      own_joints.push_back(joint.name);
    }
    auto detector = duatic::collision::create_collision_detector(description, false, own_joints);
    if (detector.has_value()) {
      collision_detector_ = std::make_unique<duatic::collision::CollisionDetector>(std::move(*detector));
      collision_q_.assign(own_joints.size(), 0.0);
      collision_qdot_.assign(own_joints.size(), 0.0);
      collision_qdot_measured_.assign(own_joints.size(), 0.0);
      collision_q_ref_.assign(own_joints.size(), 0.0);
      const std::size_t pairs = collision_detector_->pairs().size();
      collision_pair_distance_.assign(pairs, kInfinity);
      collision_next_pair_distance_.assign(pairs, kInfinity);
      collision_retrip_limit_.assign(pairs, kInfinity);
      RCLCPP_INFO(logger_, "Collision detection for %zu joints: the drives freeze below %.3f m (%s)", own_joints.size(),
                  collision_safety_margin_,
                  collision_mode_ != "off" ? "enabled" : "disabled, can be enabled at runtime");
    } else {
      const char* detail = duatic::collision::to_string(detector.error());
      if (collision_mode_ == "required") {
        RCLCPP_FATAL(logger_, "Cannot set up the collision detection (mode required): %s", detail);
        return hardware_interface::CallbackReturn::FAILURE;
      }
      if (collision_mode_ == "optional") {
        RCLCPP_WARN(logger_, "Running without collision detection (mode optional), it cannot be set up: %s", detail);
      } else {
        RCLCPP_INFO(logger_, "The collision detection is disabled and cannot be set up: %s", detail);
      }
    }
#endif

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

    // And obtain the handle for the freeze/collision request interfaces
    freeze_mode_interface_ = get_command_interface_handle(get_hardware_info().name + "/freeze_mode");
#ifdef DUATIC_COLLISION_EXISTS
    collision_request_interface_ = get_command_interface_handle(get_hardware_info().name + "/collision_request");
#endif

#ifdef DUATIC_COLLISION_EXISTS
    // Armed unless the mode is "off"; unavailable without a detector
    using CollisionState = duatic::collision::CollisionDetectionState;
    if (collision_detector_) {
      std::fill(collision_pair_distance_.begin(), collision_pair_distance_.end(), kInfinity);
      const bool enabled = collision_mode_ != "off";
      set_collision_state(enabled ? CollisionState::kArmed : CollisionState::kDisarmed, "configured");
    } else {
      set_collision_state(CollisionState::kUnavailable);
    }
#endif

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

#ifdef DUATIC_COLLISION_EXISTS
    // A new activation starts with the collision detection armed
    if (collision_active()) {
      set_collision_state(duatic::collision::CollisionDetectionState::kArmed, "activated");
    }
    collision_filter_active_ = false;
    collision_approaching_ = false;
#endif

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
#ifdef DUATIC_COLLISION_EXISTS
    // Drop a stale request of an earlier activation
    this->set_command(collision_request_interface_,
                      static_cast<std::uint32_t>(duatic::collision::CollisionDetectionRequest::kNone), true);
#endif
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
#ifdef DUATIC_COLLISION_EXISTS
      if (i < collision_q_ref_.size()) {
        collision_q_ref_[i] = state_serial_kinematics_[i].position;  // the last position command is the measured one
      }
#endif
    }

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) override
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
      if (latest_reading.current_drive_state == rsl_drive_sdk::fsm::StateEnum::Error ||
          latest_reading.current_drive_state == rsl_drive_sdk::fsm::StateEnum::Fatal) {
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

#ifdef DUATIC_COLLISION_EXISTS
    // Self-collision detection: a new collision (or an error) freezes the drives
    error_active_ |= !update_collision_detection(period.seconds());
    // A release holds commands that would bring a pair closer (before the translation)
    apply_collision_filter();
#endif

    // Translated commands to coupled kinematics
    kinematics_translator::map_from_serial_to_coupled(commands_serial_kinematics_, commands_coupled_kinematics_);

#ifdef DUATIC_COLLISION_EXISTS
    const bool enforced_freeze = freeze_mode_interface_->get_optional<bool>().value() ||
                                 get_collision_state() == duatic::collision::CollisionDetectionState::kFrozen ||
                                 error_active_;
#else
    const bool enforced_freeze = freeze_mode_interface_->get_optional<bool>().value() || error_active_;
#endif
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
  std::unordered_map<std::string, rsl_drive_sdk::mode::ModeEnum> current_active_drive_modes_;

  bool error_active_{ false };
  // Drive whose pending brake target is checked first in the next cycle
  std::size_t next_brake_write_{ 0 };

  [[no_unique_address]] DynamicModelT dynamic_model_;  // avoid memory overhead in the case of an empty model class

#ifdef DUATIC_COLLISION_EXISTS
  // Self-collision detection
  /// State interface collision_state (a CollisionDetectionState; uint32 as the interface mapping needs it)
  std::uint32_t collision_state_{ static_cast<std::uint32_t>(
      duatic::collision::CollisionDetectionState::kUnavailable) };
  std::unique_ptr<duatic::collision::CollisionDetector> collision_detector_;
  std::string collision_mode_;             ///< "required", "optional" or "off"
  double collision_safety_margin_ = 0.0;   ///< d_s [m]
  double collision_release_margin_ = 0.0;  ///< d_r [m]: a release is over only when all pairs are farther apart
  std::vector<double> collision_q_;        ///< Measured positions of the joints of this system (the q of the detector)
  /// Per pair: its smallest distance (infinity: beyond the influence)
  std::vector<double> collision_pair_distance_;
  /// The same one cycle later (infinity without a period)
  std::vector<double> collision_next_pair_distance_;
  /// Per pair, while releasing: it freezes again below this distance (infinity: as usual, below d_s)
  std::vector<double> collision_retrip_limit_;
  /// Distance below the largest one since the release by which a pair freezes again [m]
  static constexpr double kCollisionRetripTolerance = 0.001;
  /// [m] Getting closer by more than this within a cycle holds the commands
  static constexpr double kCollisionApproachTolerance = 1e-6;
  /// Commanded joint velocities [rad/s]
  std::vector<double> collision_qdot_;
  /// Measured joint velocities [rad/s]: the second prediction, for motion the commands do not cause (falling, pushed)
  std::vector<double> collision_qdot_measured_;
  /// The last applied position command (the measured position if there is none)
  std::vector<double> collision_q_ref_;
  /// A release holds approaching commands
  bool collision_filter_active_{ false };
  /// A pair within d_r gets closer next cycle
  bool collision_approaching_{ false };
  /// Command interface collision_request (a CollisionDetectionRequest): update_collision_detection() reads a request
  /// from it and consumes it
  hardware_interface::CommandInterface::SharedPtr collision_request_interface_;
#endif

  // Internal methods
#ifdef DUATIC_COLLISION_EXISTS
  duatic::collision::CollisionDetectionState get_collision_state() const
  {
    return static_cast<duatic::collision::CollisionDetectionState>(collision_state_);
  }

  /// @brief Changes the collision state, with what the new state needs, and logs the change (a freeze as an error)
  /// - kArmed: the next collision freezes the drives; no pair has a retrip limit
  /// - kReleasing: the kRelease request of update_collision_detection() has set the retrip limits
  /// @param reason Why, appended to the log (e.g. the colliding pairs of a freeze); empty: nothing
  void set_collision_state(duatic::collision::CollisionDetectionState state, const std::string& reason = "")
  {
    using CollisionState = duatic::collision::CollisionDetectionState;
    const CollisionState previous = get_collision_state();
    collision_state_ = static_cast<std::uint32_t>(state);
    const std::string because = reason.empty() ? "" : " (" + reason + ")";
    switch (state) {
      case CollisionState::kUnavailable:
        break;  // on_init() logs why

      case CollisionState::kDisarmed:
        if (previous == CollisionState::kFrozen) {
          RCLCPP_WARN(logger_, "Lifting the collision freeze, since the collision detection was switched off");
        } else if (previous == CollisionState::kReleasing) {
          RCLCPP_WARN(logger_, "The collision detection was switched off during a release: nothing keeps the robot "
                               "from moving closer any more");
        }
        RCLCPP_INFO(logger_, "Collision detection disabled%s", because.c_str());
        break;

      case CollisionState::kArmed:
        std::fill(collision_retrip_limit_.begin(), collision_retrip_limit_.end(), kInfinity);
        RCLCPP_INFO(logger_, "Collision detection armed%s", because.c_str());
        break;

      case CollisionState::kFrozen:
        RCLCPP_ERROR(logger_, "Freezing the drives%s", because.c_str());
        break;

      case CollisionState::kReleasing:
        RCLCPP_INFO(logger_, "Collision release: only outward motion, it freezes again if a pair gets closer%s",
                    because.c_str());
        break;
    }
  }

  /// Whether the detection runs (armed, frozen or releasing)
  bool collision_active() const
  {
    return get_collision_state() >= duatic::collision::CollisionDetectionState::kArmed;
  }

  /// @brief Runs the self-collision check (while enabled): freezes the drives on a new collision (get_collision_state()
  /// is kFrozen until the release) and acts on the requests of collision_request, see the class description
  /// @param dt The period [s]
  /// @return False if collision_request holds a value that is not a CollisionDetectionRequest, or a request that a
  /// system without a detector cannot follow (kEnable, kRelease): the caller has to freeze the system
  bool update_collision_detection(double dt)
  {
    namespace collision = duatic::collision;
    using CollisionRequest = collision::CollisionDetectionRequest;
    using CollisionState = collision::CollisionDetectionState;

    // Non-blocking: a busy interface is read next cycle
    auto request_command = static_cast<std::uint32_t>(CollisionRequest::kNone);
    this->get_command(collision_request_interface_, request_command, false);
    if (request_command > static_cast<std::uint32_t>(CollisionRequest::kRelease)) {
      RCLCPP_ERROR_STREAM_ONCE(logger_,
                               "Unknown value " << request_command << " of collision_request. Freezing the system");
      return false;
    }
    const auto request = static_cast<CollisionRequest>(request_command);
    // Consume it. Blocking is fine: read(), update() and write() run one after the other in the controller manager
    // thread (no async components), so nothing else holds the lock
    if (request != CollisionRequest::kNone) {
      this->set_command(collision_request_interface_, static_cast<std::uint32_t>(CollisionRequest::kNone), true);
    }

    // The measured positions, in the order of the joints of this system
    for (std::size_t k = 0; k < collision_q_.size(); k++) {
      collision_q_[k] = state_serial_kinematics_[k].position;
    }

    // A release that started in this cycle has just updated the pair distances
    bool release_started = false;
    switch (request) {
      case CollisionRequest::kNone:
        break;

      case CollisionRequest::kEnable:
        if (get_collision_state() == CollisionState::kUnavailable) {
          RCLCPP_ERROR(logger_, "Cannot enable the collision detection, as it was never configured successfully. "
                                "Freezing the system");
          return false;
        } else if (!collision_active()) {
          set_collision_state(CollisionState::kArmed, "enabled");
        } else {
          RCLCPP_INFO(logger_, "Collision detection already enabled");
        }
        break;

      case CollisionRequest::kDisable:
        if (get_collision_state() == CollisionState::kUnavailable) {
          RCLCPP_WARN(logger_, "Nothing to disable: the collision detection was never configured successfully");
        } else if (collision_active()) {
          set_collision_state(CollisionState::kDisarmed, "requested");
        } else {
          RCLCPP_INFO(logger_, "Collision detection already disabled");
        }
        break;

      case CollisionRequest::kRelease:
        // Frozen or disarmed (then the detection is switched on)
        if (get_collision_state() == CollisionState::kUnavailable) {
          RCLCPP_ERROR(logger_, "Cannot release: the collision detection was never configured successfully. "
                                "Freezing the system");
          return false;
        } else if (get_collision_state() == CollisionState::kArmed ||
                   get_collision_state() == CollisionState::kReleasing) {
          RCLCPP_INFO(logger_, "Nothing to release: the drives are not frozen, or already released");
        } else {
          // The filter starts from the measured positions
          collision_filter_active_ = true;
          for (std::size_t k = 0; k < collision_q_ref_.size(); k++) {
            collision_q_ref_[k] = state_serial_kinematics_[k].position;
          }
          update_pair_distances(collision_release_margin_, dt);
          // Pairs below d_r: their distance (minus the tolerance) is the retrip limit
          for (std::size_t p = 0; p < collision_pair_distance_.size(); p++) {
            collision_retrip_limit_[p] = std::isfinite(collision_pair_distance_[p]) ?
                                             collision_pair_distance_[p] - kCollisionRetripTolerance :
                                             kInfinity;
          }
          set_collision_state(CollisionState::kReleasing, "requested");
          release_started = true;
        }
        break;
    }

    // The check of this cycle
    switch (get_collision_state()) {
      case CollisionState::kArmed:
      {
        // A pair within d_s freezes, now or next cycle
        update_pair_distances(collision_safety_margin_, dt);
        // Freezes if any pair has a distance; returns whether it did
        const auto freeze_if_colliding = [&](const std::vector<double>& pair_distance, const char* when) {
          std::string names;
          for (std::size_t p = 0; p < pair_distance.size(); p++) {
            if (std::isfinite(pair_distance[p])) {
              const auto& pair = collision_detector_->pairs()[p];
              names += (names.empty() ? "" : ", ") + pair[0] + "-" + pair[1];
            }
          }
          if (names.empty()) {
            return false;
          }
          set_collision_state(CollisionState::kFrozen, "collision of " + names + when);
          return true;
        };
        // A collision now takes precedence over one in the next cycle
        constexpr const char* next_cycle = " within the next cycle";
        freeze_if_colliding(collision_pair_distance_, "") ||
            freeze_if_colliding(collision_next_pair_distance_, next_cycle);
        break;
      }

      case CollisionState::kReleasing:
      {
        // A pair freezes again below its limit (the largest distance since the release, minus a tolerance, follows
        // outward motion); pairs above d_r have none: they freeze below d_s. Armed again when none is below d_r
        if (!release_started) {  // else already updated above
          update_pair_distances(collision_release_margin_, dt);
        }
        bool rearm = true;
        bool retrip = false;
        for (std::size_t p = 0; p < collision_pair_distance_.size(); p++) {
          const double distance = collision_pair_distance_[p];
          if (!std::isfinite(distance)) {
            collision_retrip_limit_[p] = kInfinity;
            continue;
          }
          rearm = false;
          if (std::isinf(collision_retrip_limit_[p])) {
            retrip = retrip || distance < collision_safety_margin_;
          } else if (distance < collision_retrip_limit_[p]) {
            retrip = true;
          } else {
            collision_retrip_limit_[p] = std::max(collision_retrip_limit_[p], distance - kCollisionRetripTolerance);
          }
        }
        if (retrip) {
          set_collision_state(CollisionState::kFrozen, "a pair got closer during the release");
        } else if (rearm) {
          set_collision_state(CollisionState::kArmed, "released: all pairs are farther apart than the release "
                                                      "distance");
        }
        break;
      }

      case CollisionState::kUnavailable:
      case CollisionState::kDisarmed:
      case CollisionState::kFrozen:
        break;  // nothing to check; frozen: nothing to decide until the release
    }

    // Outside of a release nothing is filtered
    if (get_collision_state() != CollisionState::kReleasing) {
      collision_filter_active_ = false;
      collision_approaching_ = false;
    }
    return true;
  }

  /// Fills the pair distances now and one cycle later, and collision_approaching_. The next cycle is the worse of two
  /// predictions: at the commanded and at the measured velocity. dt <= 0: no prediction, fail closed
  void update_pair_distances(double influence, double dt)
  {
    // The smallest distance of each pair into ``pair_distance`` (infinity: no entry), keeping a smaller one in it
    const auto min_pair_distances = [](const duatic::collision::Detection& detection,
                                       std::vector<double>& pair_distance) {
      for (const auto& entry : detection.distances) {
        pair_distance[entry.pair_index] = std::min(pair_distance[entry.pair_index], entry.distance);
      }
    };

    using Modes = rsl_drive_sdk::mode::ModeEnum;
    collision_approaching_ = false;
    if (dt > 0.0) {
      for (std::size_t k = 0; k < collision_qdot_.size(); k++) {
        switch (drives_[k]->get_active_drive_mode()) {
          case Modes::JointPosition:
          case Modes::JointPositionVelocity:
          case Modes::JointPositionTorque:
          case Modes::JointPositionVelocityTorquePidGains:
            collision_qdot_[k] = (commands_serial_kinematics_[k].position - collision_q_ref_[k]) / dt;
            break;
          case Modes::JointVelocity:
            collision_qdot_[k] = commands_serial_kinematics_[k].velocity;
            break;
          default:  // Freeze, Current, JointTorque, MotorVelocity: not commanded
            collision_qdot_[k] = 0.0;
            break;
        }
        collision_qdot_measured_[k] = state_serial_kinematics_[k].velocity;
      }
      std::fill(collision_pair_distance_.begin(), collision_pair_distance_.end(), kInfinity);
      std::fill(collision_next_pair_distance_.begin(), collision_next_pair_distance_.end(), kInfinity);

      // Check we're not colliding now, and neither commanded nor measured velocities would cause collision
      // TODO(aroberti): Passes are relatively cheap, so doing two separate passes here should be fine for now.
      //                 But a better long-term solution should be found
      for (const double* qdot : { collision_qdot_.data(), collision_qdot_measured_.data() }) {
        const duatic::collision::PredictedDetection results =
            collision_detector_->update(collision_q_.data(), influence, qdot, dt);
        min_pair_distances(results.current, collision_pair_distance_);
        min_pair_distances(results.next, collision_next_pair_distance_);
        // The closest points of the couples (first block): only those within the influence now count
        const auto& now = results.current.distances;
        const auto& next = results.next.distances;
        for (std::size_t m = 0; m < collision_detector_->num_couples(); m++) {
          if (std::isfinite(now[m].distance) && next[m].distance < now[m].distance - kCollisionApproachTolerance) {
            collision_approaching_ = true;
            break;
          }
        }
      }
    } else {
      RCLCPP_ERROR_STREAM_ONCE(logger_, "The period is not positive (" << dt << " s): no check of the next cycle");
      std::fill(collision_pair_distance_.begin(), collision_pair_distance_.end(), kInfinity);
      min_pair_distances(collision_detector_->update(collision_q_.data(), influence), collision_pair_distance_);
      std::fill(collision_next_pair_distance_.begin(), collision_next_pair_distance_.end(), kInfinity);
      collision_approaching_ = true;
    }
  }

  /// Holds position/velocity commands in a release while collision_approaching_
  void apply_collision_filter()
  {
    using Modes = rsl_drive_sdk::mode::ModeEnum;
    const bool hold = collision_filter_active_ && collision_approaching_;
    bool commanded = false;  // some joint is commanded to move (else nothing to warn about)
    for (std::size_t k = 0; k < collision_q_ref_.size(); k++) {
      auto& command = commands_serial_kinematics_[k];
      commanded = commanded || collision_qdot_[k] != 0.0;
      switch (drives_[k]->get_active_drive_mode()) {
        case Modes::JointPosition:
        case Modes::JointPositionVelocity:
        case Modes::JointPositionTorque:
        case Modes::JointPositionVelocityTorquePidGains:
          if (hold) {
            command.position = collision_q_ref_[k];
            command.velocity = 0.0;
            command.acceleration = 0.0;
          }
          collision_q_ref_[k] = command.position;
          break;
        case Modes::JointVelocity:
          if (hold) {
            command.velocity = 0.0;
            command.acceleration = 0.0;
          }
          collision_q_ref_[k] = state_serial_kinematics_[k].position;
          break;
        default:  // Freeze, Current, JointTorque, MotorVelocity: not commanded
          collision_q_ref_[k] = state_serial_kinematics_[k].position;
          break;
      }
    }
    if (commanded && hold) {
      auto& clock = *this->get_clock();
      RCLCPP_WARN_STREAM_THROTTLE(logger_, clock, 1000,
                                  "Holding the commands: they would bring a pair closer in the collision release");
    }
  }
#endif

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

}  // namespace duatic::duadrive_interface
