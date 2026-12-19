/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "ControllerSignals.h"
#include "GridSubModel.h"
#include <string>
#include <vector>

namespace griddyn {
inline constexpr int voltageCompensatorVoltageInLocation =
    0;  //!< Input slot for uncompensated terminal voltage.
inline constexpr int voltageCompensatorMachineSignalBase =
    1;  //!< First input slot for the machine-controller signal frame.
/// Input slot for direct-axis stator current.
inline constexpr int voltageCompensatorIdInLocation =
    voltageCompensatorMachineSignalBase + static_cast<int>(MachineControllerSignal::ID);
/// Input slot for quadrature-axis stator current.
inline constexpr int voltageCompensatorIqInLocation =
    voltageCompensatorMachineSignalBase + static_cast<int>(MachineControllerSignal::IQ);
/// Input slot for direct-axis terminal voltage.
inline constexpr int voltageCompensatorVdInLocation =
    voltageCompensatorMachineSignalBase + static_cast<int>(MachineControllerSignal::VD);
/// Input slot for quadrature-axis terminal voltage.
inline constexpr int voltageCompensatorVqInLocation =
    voltageCompensatorMachineSignalBase + static_cast<int>(MachineControllerSignal::VQ);
/// Total size of the compensator input vector.
inline constexpr count_t voltageCompensatorInputCount =
    voltageCompensatorMachineSignalBase + machineControllerSignalCount;

/** @brief Base class for algebraic voltage-sensing compensators attached to a generator.
 * @ingroup gd_dynamics
 */
class VoltageCompensator: public GridSubModel {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct a voltage compensator with the supplied object name.
    explicit VoltageCompensator(const std::string& objName = "vcomp_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    const std::vector<stringVec>& inputNames() const override;
    const std::vector<stringVec>& outputNames() const override;
};
}  // namespace griddyn
