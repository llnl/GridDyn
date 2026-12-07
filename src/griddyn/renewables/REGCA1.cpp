/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "REGCA1.h"

#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "gmlc/utilities/stringOps.h"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace griddyn {
namespace {
    constexpr std::array<RenewablePort, 3> inputPortMap{{
        {.signal = RenewableSignal::terminalVoltage, .ioIndex = 0},
        {.signal = RenewableSignal::activeCurrentCommand,
         .ioIndex = 1,
         .base = RenewableBase::machine,
         .required = false},
        {.signal = RenewableSignal::reactiveCurrentCommand,
         .ioIndex = 2,
         .base = RenewableBase::machine,
         .required = false},
    }};
    constexpr std::array<RenewablePort, 2> outputPortMap{{
        {.signal = RenewableSignal::electricalPower, .ioIndex = 0, .base = RenewableBase::machine},
        {.signal = RenewableSignal::reactivePower, .ioIndex = 1, .base = RenewableBase::machine},
    }};
    constexpr index_t activePower = 0;
    constexpr index_t reactivePower = 1;
    constexpr index_t activeCurrentState = 0;
    constexpr index_t reactiveCurrentState = 1;
    constexpr index_t firstLocalCurrent = 2;
}  // namespace

const ModelDescription& REGCA1::getModelDescription() const
{
    static const auto description = ModelDescription::define<REGCA1>(
        "REGCA1",
        &TerminalElectricalModel::getModelDescription(),
        {parameter({"tg"}, &REGCA1::Tg, units::second, "Tg"),
         parameter({"rrpwr"}, &REGCA1::Rrpwr, units::one, "Rrpwr"),
         parameter({"brkpt"}, &REGCA1::Brkpt, units::one, "Brkpt"),
         parameter({"zerox"}, &REGCA1::Zerox, units::one, "Zerox"),
         parameter({"lvpl1"}, &REGCA1::Lvpl1, units::one, "Lvpl1"),
         parameter({"volim"}, &REGCA1::Volim, units::one, "Volim"),
         parameter({"lvpnt1"}, &REGCA1::Lvpnt1, units::one, "Lvpnt1"),
         parameter({"lvpnt0"}, &REGCA1::Lvpnt0, units::one, "Lvpnt0"),
         parameter({"iolim"}, &REGCA1::Iolim, units::one, "Iolim"),
         parameter({"tfltr"}, &REGCA1::Tfltr, units::second, "Tfltr"),
         parameter({"khv"}, &REGCA1::Khv, units::one, "Khv"),
         parameter({"iqrmax"}, &REGCA1::Iqrmax, units::one, "Iqrmax"),
         parameter({"iqrmin"}, &REGCA1::Iqrmin, units::one, "Iqrmin"),
         parameter({"accel"}, &REGCA1::Accel, units::one, "Accel"),
         flag({"lvplsw"}, &REGCA1::Lvplsw, "Lvplsw"),
         localState("initialReactivePower",
                    &REGCA1::initialReactivePower,
                    "Initial reactive power"),
         localState("heldIpCommand", &REGCA1::heldIpCommand, "Held ip command"),
         localState("heldIqCommand", &REGCA1::heldIqCommand, "Held iq command"),
         state({"Pe"}, units::one, 0, "Solver variable Pe when active"),
         state({"Qe"}, units::one, 1, "Solver variable Qe when active"),
         state({"Ip"}, units::one, 2, "Solver variable Ip when active"),
         state({"Iq"}, units::one, 3, "Solver variable Iq when active"),
         state({"Vf"}, units::one, 4, "Solver variable Vf when active")});
    return description;
}

REGCA1::REGCA1(const std::string& objName): TerminalElectricalModel(objName)
{
    m_inputSize = 3;
}

CoreObject* REGCA1::clone(CoreObject* obj) const
{
    auto* out = cloneBase<REGCA1, TerminalElectricalModel>(this, obj);
    if (out != nullptr) {
        out->Tg = Tg;
        out->Rrpwr = Rrpwr;
        out->Brkpt = Brkpt;
        out->Zerox = Zerox;
        out->Lvpl1 = Lvpl1;
        out->Volim = Volim;
        out->Lvpnt1 = Lvpnt1;
        out->Lvpnt0 = Lvpnt0;
        out->Iolim = Iolim;
        out->Tfltr = Tfltr;
        out->Khv = Khv;
        out->Iqrmax = Iqrmax;
        out->Iqrmin = Iqrmin;
        out->Accel = Accel;
        out->initialReactivePower = initialReactivePower;
        out->Lvplsw = Lvplsw;
        out->heldIpCommand = heldIpCommand;
        out->heldIqCommand = heldIqCommand;
    }
    return out == nullptr ? obj : out;
}

std::span<const RenewablePort> REGCA1::inputPorts() const
{
    return inputPortMap;
}
std::span<const RenewablePort> REGCA1::outputPorts() const
{
    return outputPortMap;
}

void REGCA1::set(std::string_view param, double val, units::unit unitType)
{
    if (opFlags[DYN_INITIALIZED] && zeroLag() != (val == 0.0) &&
        gmlc::utilities::convertToLowerCase(std::string{param}) == "tg") {
        throw InvalidParameterValue(
            "REGCA1 cannot switch Tg between zero and nonzero during a run");
    }
    if (isSetHandled(REGCA1::getModelDescription().trySet(*this, param, val, unitType))) {
        return;
    }
    const auto key = gmlc::utilities::convertToLowerCase(std::string{param});
    if (key != param &&
        isSetHandled(REGCA1::getModelDescription().trySetLocal(*this, key, val, unitType))) {
        return;
    }
    TerminalElectricalModel::set(param, val, unitType);
}

double REGCA1::get(std::string_view param, units::unit unitType) const
{
    const auto key = gmlc::utilities::convertToLowerCase(std::string{param});
    if (const auto value = REGCA1::getModelDescription().tryGet(*this, key, unitType)) {
        return *value;
    }

    return TerminalElectricalModel::get(param, unitType);
}

void REGCA1::dynObjectInitializeA(CoreTime time0, std::uint32_t /*flags*/)
{
    const std::array<double, 13> params{
        Tg, Rrpwr, Brkpt, Zerox, Lvpl1, Volim, Lvpnt1, Lvpnt0, Iolim, Tfltr, Khv, Iqrmax, Iqrmin};
    if (std::any_of(params.begin(),
                    params.end(),
                    [](double stateValue) { return !std::isfinite(stateValue); }) ||
        Tg < 0.0 || Tfltr <= 0.0 || Rrpwr <= 0.0 || Brkpt <= Zerox || Lvpnt1 <= Lvpnt0 ||
        Lvpl1 < 0.0 || !std::isfinite(Accel) || Accel < 0.0 || Accel > 1.0) {
        throw InvalidParameterValue("REGCA1 gains, limits or time constants");
    }
    auto& local = offsets.local().local;
    local.algSize = zeroLag() ? 4 : 2;
    local.diffSize = zeroLag() ? 1 : 3;
    local.jacSize = 24;
    prevTime = time0;
}

double REGCA1::lowVoltageGain(double voltage) const
{
    return std::clamp((voltage - Lvpnt0) / (Lvpnt1 - Lvpnt0), 0.0, 1.0);
}

double REGCA1::lowVoltageGainSlope(double voltage) const
{
    return voltage > Lvpnt0 && voltage < Lvpnt1 ? 1.0 / (Lvpnt1 - Lvpnt0) : 0.0;
}

std::array<double, 2>
    REGCA1::powerInjection(const IOdata& inputs, double activeCurrent, double reactiveCurrent) const
{
    return {inputs[0] * activeCurrent * lowVoltageGain(inputs[0]), inputs[0] * reactiveCurrent};
}

std::array<double, 2> REGCA1::initialCurrentFramePower(const IOdata& /*inputs*/,
                                                       const IOdata& desiredOutput) const
{
    return {desiredOutput[0], desiredOutput[1]};
}

void REGCA1::powerJacobian(const IOdata& inputs,
                           const double state[],
                           MatrixData<double>& matrixData,
                           const IOlocs& inputLocs,
                           const SolverMode& /*sMode*/,
                           index_t alg,
                           index_t currentOffset) const
{
    const double voltage = inputs[0];
    const double gain = lowVoltageGain(voltage);
    matrixData.assign(alg + activePower, alg + activePower, -1.0);
    matrixData.assign(alg + reactivePower, alg + reactivePower, -1.0);
    if (currentOffset != kNullLocation) {
        matrixData.assign(alg + activePower, currentOffset + activeCurrentState, voltage * gain);
        matrixData.assign(alg + reactivePower, currentOffset + reactiveCurrentState, voltage);
    }
    matrixData.assignCheckCol(alg + activePower,
                              inputLocs[0],
                              state[activeCurrentState] *
                                  (gain + (voltage * lowVoltageGainSlope(voltage))));
    matrixData.assignCheckCol(alg + reactivePower, inputLocs[0], state[reactiveCurrentState]);
}

double REGCA1::lowVoltagePowerLimit(double voltage) const
{
    if (!Lvplsw || voltage >= Brkpt) {
        return kBigNum;
    }
    if (voltage <= Zerox) {
        return 0.0;
    }
    return Lvpl1 * (voltage - Zerox) / (Brkpt - Zerox);
}

double REGCA1::activeCommand(const IOdata& inputs) const
{
    return inputs.size() > 1 && inputs[1] != kNullVal ? inputs[1] : heldIpCommand;
}

double REGCA1::reactiveCommand(const IOdata& inputs) const
{
    return inputs.size() > 2 && inputs[2] != kNullVal ? inputs[2] : heldIqCommand;
}

double REGCA1::reactiveCurrentRequest(const IOdata& inputs) const
{
    return -reactiveCommand(inputs) - (Khv * std::max(inputs[0] - Volim, 0.0));
}

std::array<double, 2> REGCA1::currentTargets(const IOdata& inputs, double measuredVoltage) const
{
    return {std::min(activeCommand(inputs), lowVoltagePowerLimit(measuredVoltage)),
            std::max(Iolim, reactiveCurrentRequest(inputs))};
}

double REGCA1::reactiveRateLimit() const
{
    // REGCA1 applies the recovery slew limit only in the direction selected
    // by the initial reactive power. A nonpositive upper limit or nonnegative
    // lower limit disables that recovery direction in PowerWorld's REGC_A.
    if (initialReactivePower > 0.0 && Iqrmax > 0.0) {
        return Iqrmax;
    }
    if (initialReactivePower < 0.0 && Iqrmin < 0.0) {
        return Iqrmin;
    }
    return 0.0;
}

double REGCA1::limitReactiveRate(double rate) const
{
    const double limit = reactiveRateLimit();
    if (limit > 0.0) {
        return std::min(rate, limit);
    }
    return limit < 0.0 ? std::max(rate, limit) : rate;
}

bool REGCA1::reactiveRateFree(double rate) const
{
    const double limit = reactiveRateLimit();
    return limit == 0.0 || (limit > 0.0 ? rate < limit : rate > limit);
}

std::array<double, 2> REGCA1::zeroLagCurrents(CoreTime time,
                                              const std::array<double, 2>& targets) const
{
    const double elapsed = std::max(0.0, static_cast<double>(time - prevTime));
    const double reactiveLimit = reactiveRateLimit();
    const double activeBound = m_state[firstLocalCurrent + activeCurrentState] + (Rrpwr * elapsed);
    const double reactiveBound =
        m_state[firstLocalCurrent + reactiveCurrentState] + (reactiveLimit * elapsed);
    double reactive = targets[1];
    if (reactiveLimit > 0.0) {
        reactive = std::min(reactive, reactiveBound);
    } else if (reactiveLimit < 0.0) {
        reactive = std::max(reactive, reactiveBound);
    }
    return {std::min(targets[0], activeBound), reactive};
}

std::array<REGCA1::CurrentEquation, 2>
    REGCA1::zeroLagEquations(const std::array<double, 2>& targets,
                             const double currents[],
                             const StateData& stateData,
                             index_t currentOffset,
                             const SolverMode& sMode) const
{
    const std::array<double, 2> limits{Rrpwr, reactiveRateLimit()};
    std::array<CurrentEquation, 2> equations{};
    // At a discontinuity the constrained direction starts from the committed
    // current. The consistency solve can immediately jump in the free direction.
    const bool useRates = isDAE(sMode) && !isLocal(sMode) && stateData.dstate_dt != nullptr &&
        stateData.time > prevTime;
    const auto projected = useRates ? targets : zeroLagCurrents(stateData.time, targets);
    for (std::size_t index = 0; index < limits.size(); ++index) {
        const double limit = limits[index];
        const double targetGap = targets[index] - currents[index];
        equations[index] = {.residual = targetGap, .targetPartial = 1.0, .currentPartial = -1.0};
        if (limit == 0.0) {
            continue;
        }
        if (useRates) {
            // At least one slack vanishes: the current tracks the target, or
            // its derivative equals the slew limit. Tfltr scales the rate
            // residual for the nonlinear solve.
            const double direction = std::copysign(1.0, limit);
            const double rateResidualSeconds = Tfltr;
            const double currentSlack = direction * targetGap;
            const double rateSlack = direction * rateResidualSeconds *
                (limit - stateData.dstate_dt[currentOffset + static_cast<index_t>(index)]);
            const double magnitude = std::hypot(currentSlack, rateSlack);
            if (magnitude > 0.0) {
                // Fischer-Burmeister complementarity gives Newton a continuous
                // Jacobian away from the intersection of the two constraints.
                const double targetPartial = 1.0 - (currentSlack / magnitude);
                const double ratePartial = 1.0 - (rateSlack / magnitude);
                equations[index] = {.residual = direction * (currentSlack + rateSlack - magnitude),
                                    .targetPartial = targetPartial,
                                    .currentPartial = -targetPartial -
                                        (ratePartial * rateResidualSeconds * stateData.cj)};
            }
        } else if (projected[index] != targets[index]) {
            equations[index] = {.residual = projected[index] - currents[index],
                                .targetPartial = 0.0,
                                .currentPartial = -1.0};
        }
    }
    return equations;
}

void REGCA1::dynObjectInitializeB(const IOdata& inputs,
                                  const IOdata& desiredOutput,
                                  IOdata& fieldSet)
{
    if (inputs.empty() || desiredOutput.size() < 2 || !std::isfinite(inputs[0]) ||
        inputs[0] <= 0.0 || !std::isfinite(desiredOutput[0]) || !std::isfinite(desiredOutput[1])) {
        throw InvalidParameterValue("REGCA1 terminal voltage or initial P/Q");
    }
    const double voltage = inputs[0];
    const double gain = lowVoltageGain(voltage);
    const auto framePower = initialCurrentFramePower(inputs, desiredOutput);
    if (gain == 0.0 && framePower[0] != 0.0) {
        throw InvalidParameterValue("REGCA1 initial active power at zero low-voltage gain");
    }
    const double activeCurrentInitial = gain == 0.0 ? 0.0 : framePower[0] / (voltage * gain);
    const double reactiveCurrentInitial = framePower[1] / voltage;
    heldIpCommand = activeCurrentInitial;
    heldIqCommand = -reactiveCurrentInitial;
    initialReactivePower = desiredOutput[1];
    m_state[activePower] = desiredOutput[0];
    m_state[reactivePower] = desiredOutput[1];
    m_state[firstLocalCurrent + activeCurrentState] = activeCurrentInitial;
    m_state[firstLocalCurrent + reactiveCurrentState] = reactiveCurrentInitial;
    m_state[offsets.local().local.algSize + voltageFilterIndex()] = voltage;
    fieldSet = {activeCurrentInitial, -reactiveCurrentInitial};
}

void REGCA1::derivative(const IOdata& inputs,
                        const StateData& stateData,
                        double deriv[],
                        const SolverMode& sMode)
{
    if (!hasDifferential(sMode)) {
        return;
    }
    const auto loc = offsets.getLocations(stateData, deriv, sMode, this);
    const double* state = loc.diffStateLoc;
    const auto filter = voltageFilterIndex();
    if (!zeroLag()) {
        const auto targets = currentTargets(inputs, state[filter]);
        loc.destDiffLoc[activeCurrentState] =
            std::min((targets[0] - state[activeCurrentState]) / Tg, Rrpwr);
        loc.destDiffLoc[reactiveCurrentState] =
            limitReactiveRate((targets[1] - state[reactiveCurrentState]) / Tg);
    }
    loc.destDiffLoc[filter] = (inputs[0] - state[filter]) / Tfltr;
}

void REGCA1::residual(const IOdata& inputs,
                      const StateData& stateData,
                      double resid[],
                      const SolverMode& sMode)
{
    const auto loc = offsets.getLocations(stateData, resid, sMode, this);
    if (hasAlgebraic(sMode)) {
        const auto* currents = zeroLag() ? loc.algStateLoc + firstLocalCurrent : loc.diffStateLoc;
        if (zeroLag()) {
            const auto targets = currentTargets(inputs, loc.diffStateLoc[voltageFilterIndex()]);
            const auto equations = zeroLagEquations(
                targets, currents, stateData, loc.algOffset + firstLocalCurrent, sMode);
            loc.destLoc[firstLocalCurrent + activeCurrentState] = equations[0].residual;
            loc.destLoc[firstLocalCurrent + reactiveCurrentState] = equations[1].residual;
        }
        const auto power = powerInjection(inputs, currents[0], currents[1]);
        loc.destLoc[activePower] = power[0] - loc.algStateLoc[activePower];
        loc.destLoc[reactivePower] = power[1] - loc.algStateLoc[reactivePower];
    }
    if (hasDifferential(sMode)) {
        derivative(inputs, stateData, resid, sMode);
        for (index_t index = 0; index < loc.diffSize; ++index) {
            loc.destDiffLoc[index] -= loc.dstateLoc[index];
        }
    }
}

void REGCA1::algebraicUpdate(const IOdata& inputs,
                             const StateData& stateData,
                             double update[],
                             const SolverMode& sMode,
                             double /*alpha*/)
{
    if (!hasAlgebraic(sMode)) {
        return;
    }
    const auto loc = offsets.getLocations(stateData, update, sMode, this);
    std::array<double, 2> currents{};
    if (zeroLag()) {
        currents = zeroLagCurrents(stateData.time,
                                   currentTargets(inputs, loc.diffStateLoc[voltageFilterIndex()]));
        loc.destLoc[firstLocalCurrent + activeCurrentState] = currents[0];
        loc.destLoc[firstLocalCurrent + reactiveCurrentState] = currents[1];
    } else {
        currents = {loc.diffStateLoc[activeCurrentState], loc.diffStateLoc[reactiveCurrentState]};
    }
    const auto power = powerInjection(inputs, currents[0], currents[1]);
    loc.destLoc[activePower] = power[0];
    loc.destLoc[reactivePower] = power[1];
}

void REGCA1::timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*sMode*/)
{
    const double deltaTime = time - prevTime;
    if (deltaTime < 0.0) {
        throw InvalidParameterValue("REGCA1 timestep precedes current time");
    }
    derivative(inputs, emptyStateData, m_dstate_dt.data(), cLocalSolverMode);
    const auto& local = offsets.local().local;
    for (index_t index = local.algSize; index < local.algSize + local.diffSize; ++index) {
        m_state[index] += deltaTime * m_dstate_dt[index];
    }
    if (zeroLag()) {
        const double measuredVoltage = m_state[local.algSize + voltageFilterIndex()];
        const auto currents = zeroLagCurrents(time, currentTargets(inputs, measuredVoltage));
        m_state[firstLocalCurrent + activeCurrentState] = currents[0];
        m_state[firstLocalCurrent + reactiveCurrentState] = currents[1];
    }
    const auto power = powerInjection(inputs,
                                      m_state[firstLocalCurrent + activeCurrentState],
                                      m_state[firstLocalCurrent + reactiveCurrentState]);
    m_state[activePower] = power[0];
    m_state[reactivePower] = power[1];
    prevTime = time;
}

void REGCA1::jacobianElements(const IOdata& inputs,
                              const StateData& stateData,
                              MatrixData<double>& matrixData,
                              const IOlocs& inputLocs,
                              const SolverMode& sMode)
{
    const auto loc = offsets.getLocations(stateData, sMode, this);
    const double* state = loc.diffStateLoc;
    const index_t alg = loc.algOffset;
    const index_t diff = loc.diffOffset;
    const auto filter = voltageFilterIndex();
    const bool hasCurrentRows = zeroLag() ? hasAlgebraic(sMode) : hasDifferential(sMode);
    index_t currentOffset = kNullLocation;
    if (hasCurrentRows) {
        currentOffset = zeroLag() ? alg + firstLocalCurrent : diff;
    }
    const auto* currents =
        zeroLag() && hasAlgebraic(sMode) ? loc.algStateLoc + firstLocalCurrent : state;
    const double voltage = inputs[0];
    if (hasAlgebraic(sMode)) {
        powerJacobian(inputs, currents, matrixData, inputLocs, sMode, alg, currentOffset);
    }
    if (hasDifferential(sMode)) {
        matrixData.assign(diff + filter, diff + filter, (-1.0 / Tfltr) - stateData.cj);
        matrixData.assignCheckCol(diff + filter, inputLocs[0], 1.0 / Tfltr);
    }
    if (!hasCurrentRows) {
        return;
    }
    const double ipLimit = lowVoltagePowerLimit(state[filter]);
    const double ipTarget = std::min(activeCommand(inputs), ipLimit);
    const double iqRaw = reactiveCurrentRequest(inputs);
    const double iqTarget = std::max(Iolim, iqRaw);
    std::array<CurrentEquation, 2> equations{};
    if (zeroLag()) {
        equations =
            zeroLagEquations({ipTarget, iqTarget}, currents, stateData, currentOffset, sMode);
    } else {
        const bool ipFree = (ipTarget - currents[activeCurrentState]) / Tg < Rrpwr;
        const bool iqFree = reactiveRateFree((iqTarget - currents[reactiveCurrentState]) / Tg);
        const double ipPartial = ipFree ? 1.0 / Tg : 0.0;
        const double iqPartial = iqFree ? 1.0 / Tg : 0.0;
        equations[0] = {.residual = 0.0,
                        .targetPartial = ipPartial,
                        .currentPartial = -ipPartial - stateData.cj};
        equations[1] = {.residual = 0.0,
                        .targetPartial = iqPartial,
                        .currentPartial = -iqPartial - stateData.cj};
    }
    const index_t ipRow = currentOffset + activeCurrentState;
    const index_t iqRow = currentOffset + reactiveCurrentState;
    matrixData.assign(ipRow, ipRow, equations[0].currentPartial);
    matrixData.assign(iqRow, iqRow, equations[1].currentPartial);
    const double ipPartial = equations[0].targetPartial;
    if (ipPartial != 0.0) {
        if (activeCommand(inputs) <= ipLimit) {
            if (inputLocs.size() > 1 && inputs.size() > 1 && inputs[1] != kNullVal) {
                matrixData.assignCheckCol(ipRow, inputLocs[1], ipPartial);
            }
        } else if (hasDifferential(sMode) && state[filter] > Zerox && state[filter] < Brkpt) {
            matrixData.assign(ipRow, diff + filter, ipPartial * Lvpl1 / (Brkpt - Zerox));
        }
    }
    const double iqPartial = equations[1].targetPartial;
    if (iqPartial != 0.0 && iqRaw > Iolim) {
        if (inputLocs.size() > 2 && inputs.size() > 2 && inputs[2] != kNullVal) {
            matrixData.assignCheckCol(iqRow, inputLocs[2], -iqPartial);
        }
        if (voltage > Volim) {
            matrixData.assignCheckCol(iqRow, inputLocs[0], -Khv * iqPartial);
        }
    }
}

IOdata REGCA1::getOutputs(const IOdata& /*inputs*/,
                          const StateData& stateData,
                          const SolverMode& sMode) const
{
    const auto loc = offsets.getLocations(stateData, sMode, this);
    return {loc.algStateLoc[activePower], loc.algStateLoc[reactivePower]};
}

void REGCA1::outputPartialDerivatives(const IOdata& /*inputs*/,
                                      const StateData& /*stateData*/,
                                      MatrixData<double>& matrixData,
                                      const SolverMode& sMode)
{
    const auto alg = offsets.getAlgOffset(sMode);
    matrixData.assign(activePower, alg + activePower, 1.0);
    matrixData.assign(reactivePower, alg + reactivePower, 1.0);
}

}  // namespace griddyn
