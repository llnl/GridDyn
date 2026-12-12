/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "RawDcLine.h"

#include "../GridBus.h"
#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "utilities/MatrixDataCompact.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

namespace griddyn::links {
using units::convert;
using units::puMW;
using units::unit;

const ModelDescription& RawDcLine::getModelDescription() const
{
    static const auto description = ModelDescription::define<RawDcLine>(
        "RawDcLine",
        &Link::getModelDescription(),
        {parameter(
             {"from_vtarget"}, &RawDcLine::fromVoltageTarget, units::one, "From voltage target"),
         parameter({"to_vtarget"}, &RawDcLine::toVoltageTarget, units::one, "To voltage target"),
         parameter({"loss0"}, &RawDcLine::constantLossMW, units::MW, "Constant active power loss"),
         flag({"from_voltage_control"}, &RawDcLine::controlFromVoltage, "Control from voltage"),
         flag({"to_voltage_control"}, &RawDcLine::controlToVoltage, "Control to voltage"),
         command({"from_q"}, units::defunit, "Set from q"),
         command({"to_q"}, units::defunit, "Set to q"),
         state<RawDcLine>(
             {"q_from"},
             units::one,
             [](const auto& model, const auto& mode) { return model.fromReactiveOffset(mode); },
             "Solver variable q_from"),
         state<RawDcLine>(
             {"q_to"},
             units::one,
             [](const auto& model, const auto& mode) { return model.toReactiveOffset(mode); },
             "Solver variable q_to")});
    return description;
}

RawDcLine::RawDcLine(const std::string& objName): Link(objName) {}

CoreObject* RawDcLine::clone(CoreObject* obj) const
{
    auto* line = cloneBase<RawDcLine, Link>(this, obj);
    if (line == nullptr) {
        return obj;
    }
    line->fromVoltageTarget = fromVoltageTarget;
    line->toVoltageTarget = toVoltageTarget;
    line->fromReactivePower = fromReactivePower;
    line->toReactivePower = toReactivePower;
    line->constantLossMW = constantLossMW;
    line->reactiveLimits = reactiveLimits;
    line->activeLimits = activeLimits;
    line->controlFromVoltage = controlFromVoltage;
    line->controlToVoltage = controlToVoltage;
    return line;
}

void RawDcLine::setReactiveLimits(index_t terminal, double minimum, double maximum)
{
    if ((terminal != 1 && terminal != 2) || !(minimum <= maximum)) {
        throw InvalidParameterValue("invalid DC line terminal reactive limits");
    }
    reactiveLimits[terminal - 1] = {minimum, maximum};
}

std::pair<double, double> RawDcLine::getReactiveLimits(index_t terminal) const
{
    return reactiveLimits.at(terminal - 1);
}

void RawDcLine::setActiveLimits(double minimum, double maximum)
{
    if (minimum <= maximum) {
        activeLimits = {minimum, maximum};
    }
}

index_t RawDcLine::fromReactiveOffset(const SolverMode& sMode) const
{
    return controlFromVoltage ? offsets.getAlgOffset(sMode) : kNullLocation;
}

index_t RawDcLine::toReactiveOffset(const SolverMode& sMode) const
{
    const auto offset = offsets.getAlgOffset(sMode);
    if (!controlToVoltage || (offset == kNullLocation)) {
        return kNullLocation;
    }
    return offset + (controlFromVoltage ? 1 : 0);
}

void RawDcLine::set(std::string_view param, double val, unit unitType)
{
    if (isSetHandled(RawDcLine::getModelDescription().trySet(*this, param, val, unitType))) {
        updateTerminalFlows();
        return;
    }
    if (param == "from_q") {
        fromReactivePower = convert(val, unitType, puMW, systemBasePower);
    } else if (param == "to_q") {
        toReactivePower = convert(val, unitType, puMW, systemBasePower);
    } else {
        Link::set(param, val, unitType);
    }
    updateTerminalFlows();
}

double RawDcLine::get(std::string_view param, unit unitType) const
{
    if (const auto value = RawDcLine::getModelDescription().tryGet(*this, param, unitType)) {
        return *value;
    }
    if (param == "from_q") {
        return convert(fromReactivePower, puMW, unitType, systemBasePower);
    }
    if (param == "to_q") {
        return convert(toReactivePower, puMW, unitType, systemBasePower);
    }

    return Link::get(param, unitType);
}

void RawDcLine::pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags)
{
    Link::pFlowObjectInitializeA(time0, flags);
    offsets.local().local.algSize = localStateSizes(cPflowSolverMode).algSize;
    offsets.local().local.jacSize = localJacobianCount(cPflowSolverMode);
    updateLocalCache();
}

StateSizes RawDcLine::localStateSizes(const SolverMode& sMode) const
{
    StateSizes sizes;
    if (hasAlgebraic(sMode) && isEnabled() && isConnected()) {
        sizes.algSize =
            static_cast<count_t>(controlFromVoltage) + static_cast<count_t>(controlToVoltage);
    }
    return sizes;
}

count_t RawDcLine::localJacobianCount(const SolverMode& sMode) const
{
    return localStateSizes(sMode).algSize;
}

void RawDcLine::updateLocalCache()
{
    if (isEnabled() && isConnected() && B1 != nullptr && B2 != nullptr) {
        Link::updateLocalCache();
    }
    updateTerminalFlows();
}

void RawDcLine::updateTerminalFlows()
{
    if (!isEnabled() || !isConnected()) {
        linkFlows = {};
        return;
    }
    linkFlows.P1 = Pset;
    linkFlows.P2 =
        (-Pset * (1.0 - lossFraction)) + convert(constantLossMW, units::MW, puMW, systemBasePower);
    linkFlows.Q1 = fromReactivePower;
    linkFlows.Q2 = toReactivePower;
}

void RawDcLine::updateLocalCache(const IOdata& /*inputs*/,
                                 const StateData& stateDataValue,
                                 const SolverMode& sMode)
{
    if (!isEnabled() || !isConnected() || !stateDataValue.updateRequired(linkInfo.seqID)) {
        return;
    }
    Link::updateLocalCache(noInputs, stateDataValue, sMode);
    const auto fromOffset = fromReactiveOffset(sMode);
    const auto toOffset = toReactiveOffset(sMode);
    if (fromOffset != kNullLocation) {
        fromReactivePower = stateDataValue.state[fromOffset];
    }
    if (toOffset != kNullLocation) {
        toReactivePower = stateDataValue.state[toOffset];
    }
    updateTerminalFlows();
}

IOdata RawDcLine::getOutputs(id_type_t busId,
                             const StateData& stateDataValue,
                             const SolverMode& sMode) const
{
    if (!isEnabled() || !isConnected()) {
        return {0.0, 0.0};
    }
    if (stateDataValue.state != nullptr) {
        const_cast<RawDcLine*>(this)->updateLocalCache(noInputs, stateDataValue, sMode);
    }
    return {getRealPower(busId), getReactivePower(busId)};
}

void RawDcLine::outputPartialDerivatives(id_type_t busId,
                                         const StateData& stateDataValue,
                                         MatrixData<double>& matrixDataValue,
                                         const SolverMode& sMode)
{
    if (!isEnabled() || !isConnected()) {
        return;
    }
    updateLocalCache(noInputs, stateDataValue, sMode);
    if ((busId == B1->getID()) && controlFromVoltage) {
        matrixDataValue.assign(QOUT_LOCATION, fromReactiveOffset(sMode), 1.0);
    } else if ((busId == B2->getID()) && controlToVoltage) {
        matrixDataValue.assign(QOUT_LOCATION, toReactiveOffset(sMode), 1.0);
    }
}

count_t RawDcLine::outputDependencyCount(index_t num, const SolverMode& sMode) const
{
    if (!hasAlgebraic(sMode) || (num != QOUT_LOCATION) || !isEnabled() || !isConnected()) {
        return 0;
    }
    return static_cast<count_t>(controlFromVoltage) + static_cast<count_t>(controlToVoltage);
}

void RawDcLine::jacobianElements(const IOdata& /*inputs*/,
                                 const StateData& stateDataValue,
                                 MatrixData<double>& matrixDataValue,
                                 const IOlocs& /*inputLocs*/,
                                 const SolverMode& sMode)
{
    if (!hasAlgebraic(sMode) || !isEnabled() || !isConnected()) {
        return;
    }
    const auto addTerminal =
        [&](index_t offset, const GridBus* bus, double target, const ReactiveLimits& limits) {
            if (offset == kNullLocation) {
                return;
            }
            const auto request =
                stateDataValue.state[offset] + bus->getVoltage(stateDataValue, sMode) - target;
            if (request < limits.first || request > limits.second) {
                matrixDataValue.assign(offset, offset, 1.0);
            } else {
                matrixDataValue.assignCheckCol(offset,
                                               bus->getOutputLoc(sMode, VOLTAGE_IN_LOCATION),
                                               -1.0);
            }
        };
    addTerminal(fromReactiveOffset(sMode), B1, fromVoltageTarget, reactiveLimits[0]);
    addTerminal(toReactiveOffset(sMode), B2, toVoltageTarget, reactiveLimits[1]);
}

void RawDcLine::residual(const IOdata& inputs,
                         const StateData& stateDataValue,
                         double resid[],
                         const SolverMode& sMode)
{
    updateLocalCache(inputs, stateDataValue, sMode);
    if (!hasAlgebraic(sMode) || !isEnabled() || !isConnected()) {
        return;
    }
    const auto setTerminal =
        [&](index_t offset, const GridBus* bus, double target, const ReactiveLimits& limits) {
            if (offset == kNullLocation) {
                return;
            }
            const auto reactivePower = stateDataValue.state[offset];
            const auto voltageError = bus->getVoltage(stateDataValue, sMode) - target;
            const auto request = reactivePower + voltageError;
            // A free terminal holds voltage. A saturated terminal holds its MVAr limit.
            if (request < limits.first || request > limits.second) {
                resid[offset] = reactivePower - std::clamp(request, limits.first, limits.second);
            } else {
                resid[offset] = -voltageError;
            }
        };
    setTerminal(fromReactiveOffset(sMode), B1, fromVoltageTarget, reactiveLimits[0]);
    setTerminal(toReactiveOffset(sMode), B2, toVoltageTarget, reactiveLimits[1]);
}

void RawDcLine::setState(CoreTime time,
                         const double state[],
                         const double /*dstateDt*/[],
                         const SolverMode& sMode)
{
    const auto fromOffset = fromReactiveOffset(sMode);
    const auto toOffset = toReactiveOffset(sMode);
    if (fromOffset != kNullLocation) {
        fromReactivePower = state[fromOffset];
    }
    if (toOffset != kNullLocation) {
        toReactivePower = state[toOffset];
    }
    prevTime = time;
    updateLocalCache();
}

void RawDcLine::guessState(CoreTime /*time*/,
                           double state[],
                           double /*dstateDt*/[],
                           const SolverMode& sMode)
{
    const auto fromOffset = fromReactiveOffset(sMode);
    const auto toOffset = toReactiveOffset(sMode);
    if (fromOffset != kNullLocation) {
        state[fromOffset] = fromReactivePower;
    }
    if (toOffset != kNullLocation) {
        state[toOffset] = toReactivePower;
    }
}

}  // namespace griddyn::links
