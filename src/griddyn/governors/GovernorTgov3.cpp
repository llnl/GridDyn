/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "GovernorTgov3.h"

#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn::governors {
namespace {
    constexpr double limitTolerance = 1e-8;
    constexpr double flowCurveExponent = -5.28107;
}  // namespace

GovernorTgov3::GovernorTgov3(const std::string& objName): Governor(objName)
{
    K = 20.0;
    T1 = 0.15;
    T2 = 0.0;
    T3 = 0.2;
    Pmax = 1.0;
    Pmin = 0.0;
    opFlags.set(USES_POWER_LIMITS);
    opFlags.set(USES_RAMP_LIMITS);
}

const ModelDescription& GovernorTgov3::getModelDescription() const
{
    static const auto description = ModelDescription::define<GovernorTgov3>(
        "GovernorTgov3",
        &Governor::getModelDescription(),
        {parameter({"uo"},
                   &GovernorTgov3::Uo,
                   units::one / units::s,
                   "Maximum opening rate in pu/s",
                   parameterValidators::positive),
         parameter({"uc"},
                   &GovernorTgov3::Uc,
                   units::one / units::s,
                   "Maximum closing rate in pu/s",
                   [](double rate) { return rate < 0.0; }),
         parameter({"t4"},
                   &GovernorTgov3::T4,
                   units::second,
                   "Steam-bowl time",
                   parameterValidators::positive),
         parameter({"k1"},
                   &GovernorTgov3::K1,
                   units::one,
                   "Steam-bowl power fraction",
                   parameterValidators::nonnegative),
         parameter({"t5"},
                   &GovernorTgov3::T5,
                   units::second,
                   "Reheater time",
                   parameterValidators::positive),
         parameter({"k2"},
                   &GovernorTgov3::K2,
                   units::one,
                   "Reheater outlet power fraction",
                   parameterValidators::nonnegative),
         parameter({"t6"},
                   &GovernorTgov3::T6,
                   units::second,
                   "Crossover time",
                   parameterValidators::positive),
         parameter({"k3"},
                   &GovernorTgov3::K3,
                   units::one,
                   "Crossover power fraction",
                   parameterValidators::nonnegative),
         parameter({"ta"},
                   &GovernorTgov3::Ta,
                   units::second,
                   "Time from trigger to valve closed",
                   parameterValidators::nonnegative),
         parameter({"tb"},
                   &GovernorTgov3::Tb,
                   units::second,
                   "Time from trigger to reopening",
                   parameterValidators::nonnegative),
         parameter({"tc"},
                   &GovernorTgov3::Tc,
                   units::second,
                   "Time from trigger to fully open",
                   parameterValidators::nonnegative),
         parameter({"prmax"},
                   &GovernorTgov3::Prmax,
                   units::one,
                   "Maximum reheater pressure",
                   parameterValidators::positive),
         parameter({"fast_valve_time"},
                   &GovernorTgov3::fastValveTime,
                   units::second,
                   "Absolute simulation time of the fast-valving trigger; negative disables it"),
         localState("reference_offset",
                    &GovernorTgov3::referenceOffset,
                    "Offset from the generator power command to initialized valve reference"),
         state({"pmech", "pm"}, units::puMW, 0, "Mechanical power"),
         state({"valve"}, units::one, valve + 1, "Main control valve position"),
         state({"bowl"}, units::one, bowl + 1, "Steam-bowl flow"),
         state({"reheater"}, units::one, reheater + 1, "Reheater pressure"),
         state({"crossover"}, units::one, crossover + 1, "Crossover flow"),
         state<GovernorTgov3>(
             {"speed_lag"},
             units::one,
             [](const auto& model) { return model.T1 > 0.0 ? speedLag + 1 : kInvalidLocation; },
             "Speed error lag")});
    return description;
}

CoreObject* GovernorTgov3::clone(CoreObject* obj) const
{
    auto* copy = cloneBase<GovernorTgov3, Governor>(this, obj);
    if (copy == nullptr) {
        return obj;
    }
    copy->Uo = Uo;
    copy->Uc = Uc;
    copy->T4 = T4;
    copy->K1 = K1;
    copy->T5 = T5;
    copy->K2 = K2;
    copy->T6 = T6;
    copy->K3 = K3;
    copy->Ta = Ta;
    copy->Tb = Tb;
    copy->Tc = Tc;
    copy->Prmax = Prmax;
    copy->fastValveTime = fastValveTime;
    copy->referenceOffset = referenceOffset;
    return copy;
}

void GovernorTgov3::set(std::string_view param, double value, units::unit unitType)
{
    if (param == "t1" && offsets.local().local.diffSize > 0 && (value > 0.0) != (T1 > 0.0)) {
        throw InvalidParameterValue(
            "Changing the TGOV3 speed-filter bypass requires reinitialization");
    }
    if (((param == "t1" || param == "t2") && value < 0.0) || (param == "t3" && value <= 0.0) ||
        (param == "t2" && offsets.local().local.diffSize > 0 && T1 == 0.0 && value != 0.0)) {
        throw InvalidParameterValue(param);
    }
    if (!isSetHandled(getModelDescription().trySetLocal(*this, param, value, unitType))) {
        Governor::set(param, value, unitType);
    }
}

double GovernorTgov3::get(std::string_view param, units::unit unitType) const
{
    if (const auto value = getModelDescription().tryGetLocal(*this, param, unitType)) {
        return *value;
    }
    return Governor::get(param, unitType);
}

void GovernorTgov3::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    setInitialLimitPolicy(flags);
    if (K < 0.0 || T1 < 0.0 || T2 < 0.0 || (T1 == 0.0 && T2 != 0.0) || T3 <= 0.0 || Uc >= 0.0 ||
        Uo <= 0.0 || Pmax < Pmin || K1 + K2 + K3 <= 0.0 || Ta > Tb || Tb >= Tc) {
        throw InvalidParameterValue("TGOV3 time constants, rates, limits, or power fractions");
    }
    auto& local = offsets.local().local;
    local.algSize = 1;
    local.diffSize = (T1 > 0.0) ? speedLag + 1 : speedLag;
    local.diffRoots = 7;  // Three physical limits and four fast-valve phase boundaries.
    local.jacSize = 24;
    prevTime = time;
}

void GovernorTgov3::dynObjectInitializeB(const IOdata& inputs,
                                         const IOdata& desired,
                                         IOdata& fields)
{
    if (desired.empty() || !std::isfinite(desired[0]) || inputs.size() < 2U ||
        !std::isfinite(inputs[govOmegaInLocation]) || !std::isfinite(inputs[govpSetInLocation])) {
        throw InvalidParameterValue("TGOV3 initial mechanical power, speed or power command");
    }
    const double initialFlow = desired[0] / (K1 + K2 + K3);
    if (initialFlow > Prmax) {
        throw InvalidParameterValue("TGOV3 initial reheater pressure above PRMAX");
    }
    if (initialFlow < Pmin || !adjustInitialUpperLimit(initialFlow, "TGOV3 control valve")) {
        throw InvalidParameterValue("TGOV3 initial control valve outside limits");
    }

    const double speedError = 1.0 - inputs[govOmegaInLocation];
    Pset = (inputs[govpSetInLocation] == kNullVal) ? desired[0] : inputs[govpSetInLocation];
    referenceOffset = initialFlow - Pset - (K * speedError);
    fields = {Pset, Pset};
    double* state = m_state.data() + 1;
    std::fill_n(state, speedLag, initialFlow);
    if (T1 > 0.0) {
        state[speedLag] = speedError;
    }
    // The stage initial flows come from pre-event dispatch. A trigger at the start
    // can already change the intercept flow, the output and the initial derivatives.
    m_state[0] = mechanicalPower(state, flowMultiplier(prevTime));
    derivative(inputs, emptyStateData, m_dstate_dt.data(), cLocalSolverMode);
}

double GovernorTgov3::flowMultiplier(CoreTime time) const
{
    if (fastValveTime < 0.0 || time < fastValveTime) {
        return 1.0;
    }
    const double elapsed = time - fastValveTime;
    if (elapsed >= Tc) {
        return 1.0;
    }
    // The PSS/E schema uses the fixed nonlinear curve in the OPAL-RT reference.
    double position = 0.0;
    if (elapsed < Ta) {
        position = 1.0 - (elapsed / Ta);
    } else if (elapsed > Tb) {
        position = (elapsed - Tb) / (Tc - Tb);
    }
    return 1.0 - std::exp(flowCurveExponent * position) + std::exp(flowCurveExponent);
}

double GovernorTgov3::requestedValveRate(const IOdata& inputs, const double state[]) const
{
    const double error = 1.0 - inputs[govOmegaInLocation];
    const double speed =
        (T1 > 0.0) ? state[speedLag] + ((T2 / T1) * (error - state[speedLag])) : error;
    const double command =
        (inputs[govpSetInLocation] == kNullVal) ? Pset : inputs[govpSetInLocation];
    return (command + referenceOffset + (K * speed) - state[valve]) / T3;
}

bool GovernorTgov3::valveStopped(double position, double rate) const
{
    return (position >= Pmax && rate >= 0.0) || (position <= Pmin && rate <= 0.0);
}

double GovernorTgov3::mechanicalPower(const double state[], double flow) const
{
    return (K1 * state[bowl]) + (K2 * flow * state[reheater]) + (K3 * state[crossover]);
}

void GovernorTgov3::residual(const IOdata& inputs,
                             const StateData& stateData,
                             double resid[],
                             const SolverMode& sMode)
{
    const auto loc = offsets.getLocations(stateData, resid, sMode, this);
    if (hasAlgebraic(sMode)) {
        loc.destLoc[0] =
            mechanicalPower(loc.diffStateLoc, flowMultiplier(loc.time)) - loc.algStateLoc[0];
    }
    if (hasDifferential(sMode)) {
        derivative(inputs, stateData, resid, sMode);
        for (index_t stateIndex = 0; stateIndex < loc.diffSize; ++stateIndex) {
            loc.destDiffLoc[stateIndex] -= loc.dstateLoc[stateIndex];
        }
    }
}

void GovernorTgov3::derivative(const IOdata& inputs,
                               const StateData& stateData,
                               double deriv[],
                               const SolverMode& sMode)
{
    if (!hasDifferential(sMode)) {
        return;
    }
    const auto loc = offsets.getLocations(stateData, deriv, sMode, this);
    const double* state = loc.diffStateLoc;
    double* rates = loc.destDiffLoc;
    const double request = requestedValveRate(inputs, state);
    rates[valve] = valveStopped(state[valve], request) ? 0.0 : std::clamp(request, Uc, Uo);
    rates[bowl] = (state[valve] - state[bowl]) / T4;
    const double outlet = flowMultiplier(loc.time) * state[reheater];
    const double pressureRate = (state[bowl] - outlet) / T5;
    rates[reheater] = (state[reheater] >= Prmax) ? std::min(0.0, pressureRate) : pressureRate;
    if (const double step = stateData.eulerStep; step > 0.0) {
        // Restrict the Euler increment to the distance remaining to each physical stop.
        rates[valve] = std::clamp(rates[valve],
                                  (Pmin - state[valve]) / step,
                                  (Pmax - state[valve]) / step);
        rates[reheater] = std::min(rates[reheater], (Prmax - state[reheater]) / step);
    }
    rates[crossover] = (outlet - state[crossover]) / T6;
    if (T1 > 0.0) {
        rates[speedLag] = (1.0 - inputs[govOmegaInLocation] - state[speedLag]) / T1;
    }
}

void GovernorTgov3::algebraicUpdate(const IOdata& /*inputs*/,
                                    const StateData& stateData,
                                    double update[],
                                    const SolverMode& sMode,
                                    double /*alpha*/)
{
    if (hasAlgebraic(sMode)) {
        const auto loc = offsets.getLocations(stateData, update, sMode, this);
        loc.destLoc[0] = mechanicalPower(loc.diffStateLoc, flowMultiplier(loc.time));
    }
}

void GovernorTgov3::jacobianElements(const IOdata& inputs,
                                     const StateData& stateData,
                                     MatrixData<double>& matrixData,
                                     const IOlocs& inputLocs,
                                     const SolverMode& sMode)
{
    const auto loc = offsets.getLocations(stateData, sMode, this);
    const double flow = flowMultiplier(loc.time);
    const bool diff = hasDifferential(sMode);
    const index_t offset = loc.diffOffset;
    if (hasAlgebraic(sMode)) {
        matrixData.assign(loc.algOffset, loc.algOffset, -1.0);
        if (diff) {
            matrixData.assign(loc.algOffset, offset + bowl, K1);
            matrixData.assign(loc.algOffset, offset + reheater, K2 * flow);
            matrixData.assign(loc.algOffset, offset + crossover, K3);
        }
    }
    if (!diff) {
        return;
    }
    const double* state = loc.diffStateLoc;
    const double request = requestedValveRate(inputs, state);
    const index_t valveRow = offset + valve;
    matrixData.assign(valveRow, valveRow, -stateData.cj);
    if (request > Uc && request < Uo && !valveStopped(state[valve], request)) {
        matrixData.assign(valveRow, valveRow, -1.0 / T3);
        if (inputs[govpSetInLocation] != kNullVal) {
            matrixData.assignCheckCol(valveRow, inputLocs[govpSetInLocation], 1.0 / T3);
        }
        const double speedGain = (T1 > 0.0) ? T2 / T1 : 1.0;
        matrixData.assignCheckCol(valveRow, inputLocs[govOmegaInLocation], -K * speedGain / T3);
        if (T1 > 0.0) {
            matrixData.assign(valveRow, offset + speedLag, K * (1.0 - speedGain) / T3);
        }
    }
    const index_t bowlRow = offset + bowl;
    matrixData.assign(bowlRow, valveRow, 1.0 / T4);
    matrixData.assign(bowlRow, bowlRow, (-1.0 / T4) - stateData.cj);

    const index_t pressureRow = offset + reheater;
    matrixData.assign(pressureRow, pressureRow, -stateData.cj);
    if (state[reheater] < Prmax || state[bowl] < flow * state[reheater]) {
        matrixData.assign(pressureRow, bowlRow, 1.0 / T5);
        matrixData.assign(pressureRow, pressureRow, -flow / T5);
    }
    const index_t crossoverRow = offset + crossover;
    matrixData.assign(crossoverRow, pressureRow, flow / T6);
    matrixData.assign(crossoverRow, crossoverRow, (-1.0 / T6) - stateData.cj);
    if (T1 > 0.0) {
        const index_t speedRow = offset + speedLag;
        matrixData.assign(speedRow, speedRow, (-1.0 / T1) - stateData.cj);
        matrixData.assignCheckCol(speedRow, inputLocs[govOmegaInLocation], -1.0 / T1);
    }
}

bool GovernorTgov3::clampStates(double state[]) const
{
    const double position =
        std::clamp(state[valve], static_cast<double>(Pmin), static_cast<double>(Pmax));
    const double pressure = std::min(state[reheater], Prmax);
    const bool changed = (position != state[valve] || pressure != state[reheater]);
    state[valve] = position;
    state[reheater] = pressure;
    return changed;
}

void GovernorTgov3::timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*sMode*/)
{
    derivative(inputs, emptyStateData, m_dstate_dt.data(), cLocalSolverMode);
    const double step = time - prevTime;
    const auto stateCount = offsets.local().local.diffSize + 1;
    for (index_t stateIndex = 1; stateIndex < stateCount; ++stateIndex) {
        m_state[stateIndex] += step * m_dstate_dt[stateIndex];
    }
    clampStates(m_state.data() + 1);
    prevTime = time;
    algebraicUpdate(inputs, emptyStateData, m_state.data(), cLocalSolverMode, 1.0);
}

void GovernorTgov3::rootTest(const IOdata& /*inputs*/,
                             const StateData& stateData,
                             double roots[],
                             const SolverMode& sMode)
{
    if (!hasDifferential(sMode)) {
        return;
    }
    const auto loc = offsets.getLocations(stateData, sMode, this);
    const double* state = loc.diffStateLoc;
    double* localRoots = roots + offsets.getRootOffset(sMode);
    // Offset the roots outward to keep an equilibrium at a bound from retriggering.
    localRoots[0] = Pmax - state[valve] + limitTolerance;
    localRoots[1] = state[valve] - Pmin + limitTolerance;
    localRoots[2] = Prmax - state[reheater] + limitTolerance;
    const double elapsed =
        (fastValveTime >= 0.0) ? static_cast<double>(loc.time - fastValveTime) : 0.0;
    localRoots[3] = (fastValveTime >= 0.0) ? elapsed : 1.0;
    localRoots[4] = (fastValveTime >= 0.0 && Ta > 0.0) ? elapsed - Ta : 1.0;
    localRoots[5] = (fastValveTime >= 0.0 && Tb > Ta) ? elapsed - Tb : 1.0;
    localRoots[6] = (fastValveTime >= 0.0) ? elapsed - Tc : 1.0;
}

void GovernorTgov3::rootTrigger(CoreTime time,
                                const IOdata& inputs,
                                const std::vector<int>& rootMask,
                                const SolverMode& sMode)
{
    if (!hasDifferential(sMode)) {
        return;
    }
    const auto root = offsets.getRootOffset(sMode);
    for (index_t rootIndex = 0; rootIndex < 7; ++rootIndex) {
        if (rootMask[root + rootIndex] != 0) {
            clampStates(m_state.data() + 1);
            prevTime = time;
            algebraicUpdate(inputs, emptyStateData, m_state.data(), cLocalSolverMode, 1.0);
            derivative(inputs, emptyStateData, m_dstate_dt.data(), cLocalSolverMode);
            alert(this, JAC_COUNT_CHANGE);
            return;
        }
    }
}

ChangeCode GovernorTgov3::rootCheck(const IOdata& inputs,
                                    const StateData& stateData,
                                    const SolverMode& /*sMode*/,
                                    CheckLevel /*level*/)
{
    if (clampStates(m_state.data() + 1)) {
        algebraicUpdate(inputs, stateData, m_state.data(), cLocalSolverMode, 1.0);
        derivative(inputs, stateData, m_dstate_dt.data(), cLocalSolverMode);
        return ChangeCode::JACOBIAN_CHANGE;
    }
    return ChangeCode::NO_CHANGE;
}
}  // namespace griddyn::governors
