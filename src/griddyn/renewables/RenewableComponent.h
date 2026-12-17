/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../GridSubModel.h"
#include "core/ModelDescription.h"
#include <array>
#include <span>
#include <string>
#include <string_view>

namespace griddyn {

/** Attachment roles are independent of the concrete dynamics-file model name. */
enum class RenewableRole : index_t {
    electrical = 0,
    electricalControl,
    plantControl,
    driveTrain,
    aerodynamics,
    pitchControl,
    torqueControl,
    rotorResistanceControl,
    count,
};

/// Signals that can be routed between renewable components and the host generator.
enum class RenewableSignal {
    terminalVoltage,
    terminalAngle,
    measuredAngle,
    terminalFrequency,
    regulationVoltage,
    electricalPower,
    reactivePower,
    activeCurrentCommand,
    reactiveCurrentCommand,
    /** Type-3 DFIG converter reactive-voltage command (WEQCMD/Eqcmd). */
    reactiveVoltageCommand,
    /** Initialization-only WT3G command supplied to the WT3 electrical control. */
    initialActiveCurrentCommand,
    /** Initialization-only WT3G reactive-voltage command supplied to WT3E. */
    initialReactiveVoltageCommand,
    activeReference,
    reactiveReference,
    activeReferenceIncrement,
    reactiveReferenceIncrement,
    orderedPower,
    speedReference,
    mechanicalPower,
    generatorSpeed,
    synchronousSpeed,
    turbineSpeed,
    frequencyDeviation,
    rateOfChangeOfFrequency,
    pitchAngle,
    initialPitchAngle,
    rotorResistance,
    stateOfCharge,
};

/// Per-unit base used to interpret a signal at a component port.
enum class RenewableBase { none, system, machine, turbine };

/// Connection between a routed signal and a component's input or output slot.
struct RenewablePort {
    RenewableSignal signal;  //!< Signal carried by the port.
    index_t ioIndex;  //!< Slot in the component input or output vector.
    RenewableBase base = RenewableBase::none;  //!< Per-unit base for a normalized signal.
    bool required = true;  //!< Whether the host must provide the connection during model setup.
};

/** Common connection contract for renewable submodels. */
class RenewableComponent: public GridSubModel {
  public:
    const ModelDescription& getModelDescription() const override
    {
        static const auto description =
            ModelDescription::define<RenewableComponent>("RenewableComponent",
                                                         &GridSubModel::getModelDescription(),
                                                         {});
        return description;
    }
    /// Construct a renewable component with the given GridDyn object name.
    explicit RenewableComponent(const std::string& objName = "renewableComponent_#"):
        GridSubModel(objName)
    {
    }
    /// Return the attachment role used by the host to connect this component.
    virtual RenewableRole role() const = 0;
    /// Describe input signals, their slot indices, and whether they must be connected.
    virtual std::span<const RenewablePort> inputPorts() const = 0;
    /// Describe the signals this component publishes and their slot indices and per-unit bases.
    virtual std::span<const RenewablePort> outputPorts() const = 0;
    /// Return the named measurement source, or an empty view for default routing.
    virtual std::string_view sourceName(RenewableSignal) const { return {}; }
    /** Optional network bus user ID for signals measured at another bus. */
    virtual index_t sourceBusID(RenewableSignal) const { return kNullLocation; }
};

/** The one mandatory grid-facing role: terminal generation P/Q on machine base. */
class TerminalElectricalModel: public RenewableComponent {
  public:
    const ModelDescription& getModelDescription() const override
    {
        static const auto description = ModelDescription::define<TerminalElectricalModel>(
            "TerminalElectricalModel", &RenewableComponent::getModelDescription(), {});
        return description;
    }
    /// Construct a terminal generation component with real and reactive power outputs.
    explicit TerminalElectricalModel(const std::string& objName = "renewableElectrical_#"):
        RenewableComponent(objName)
    {
        m_outputSize = 2;
    }
    /// Identify the grid-facing electrical model of the host generator.
    RenewableRole role() const final { return RenewableRole::electrical; }
};

}  // namespace griddyn
