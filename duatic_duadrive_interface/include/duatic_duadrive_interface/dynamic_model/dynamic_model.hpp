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

/* sys */
#include <concepts>
#include <span>
#include <type_traits>
#include <memory>

/* ros */
#include "hardware_interface/system_interface.hpp"
#include <urdf/model.h>  // NOLINT(build/include_order)

#include <Eigen/Dense>  // NOLINT(build/include_order)

#include "duatic_duadrive_interface/duadrive_interface_mock.hpp"
#include "duatic_duadrive_interface/coupled_kinematics_types.hpp"
#include "duatic_duadrive_interface/dynamic_model/pinocchio_model.hpp"
#include "duatic_duadrive_interface/dynamic_model/no_model.hpp"

namespace duatic::duadrive_interface::dynamic_model
{

/**
 * @brief Dynamic model that can be initialized from the hardware info and URDF.
 */
template <class DynamicModelT>
concept DynamicModel = requires(DynamicModelT dynamic_model,
                                const hardware_interface::HardwareComponentInterfaceParams& system_info,
                                const std::shared_ptr<urdf::Model> urdf_model)
{
  DynamicModelT();                              // default constructable
  dynamic_model.init(system_info, urdf_model);  // initialize robot model
};

/**
 * @brief Dynamic model that also computes accelerations for mock drives.
 */
template <class MockDynamicModelT>
concept MockDynamicModel = DynamicModel<MockDynamicModelT> &&
    requires(MockDynamicModelT model, const std::span<const SerialJointState> serial_joint_state_span,
             const std::span<const SerialCommand> serial_command_span)
{
  model.mock_effort_accelerations(serial_joint_state_span, serial_command_span);
  model.mocked_accelerations;
  model.mocked_drive_inverse_inertias;
};

/*
 * type trait to evaluate a default DynamicModel implementation
 */
template <typename DriveTypeT>
using default_dynamic_model_t = std::conditional_t<is_dua_drive_interface_mock_v<DriveTypeT>, PinocchioModel, NoModel>;

}  // namespace duatic::duadrive_interface::dynamic_model
