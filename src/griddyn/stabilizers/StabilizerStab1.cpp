/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "StabilizerStab1.h"

#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <string_view>

namespace griddyn::stabilizers {
StabilizerStab1::StabilizerStab1(const std::string& objName): Stabilizer(objName)
{
    m_outputSize = 1;
}

const ModelDescription& StabilizerStab1::getModelDescription() const
{
    static const auto description = ModelDescription::define<StabilizerStab1>(
        "StabilizerStab1",
        &Stabilizer::getModelDescription(),
        {parameter(
             {"kt", "k_t"}, &StabilizerStab1::kOverT, units::one / units::s, "Washout ratio K/T"),
         parameter({"t"},
                   &StabilizerStab1::T,
                   units::second,
                   "Washout time",
                   parameterValidators::positive),
         parameter({"t1_t3"}, &StabilizerStab1::ratio1, units::one, "Lead-lag ratio T1/T3"),
         parameter({"t3"},
                   &StabilizerStab1::T3,
                   units::second,
                   "First lag time",
                   parameterValidators::nonnegative),
         parameter({"t2_t4"}, &StabilizerStab1::ratio2, units::one, "Lead-lag ratio T2/T4"),
         parameter({"t4"},
                   &StabilizerStab1::T4,
                   units::second,
                   "Second lag time",
                   parameterValidators::nonnegative),
         parameter({"hlim"},
                   &StabilizerStab1::Hlim,
                   units::one,
                   "Symmetric output limit",
                   parameterValidators::nonnegative),
         state({"vs", "vss"}, units::one, 0, "Stabilizer signal"),
         state({"washout"}, units::one, 1, "Washout low-pass state"),
         state({"lead1"}, units::one, &StabilizerStab1::lead1, 1, "First lead-lag state"),
         state({"lead2"}, units::one, &StabilizerStab1::lead2, 1, "Second lead-lag state")});
    return description;
}

CoreObject* StabilizerStab1::clone(CoreObject* obj) const
{
    auto* copy = cloneBase<StabilizerStab1, Stabilizer>(this, obj);
    if (copy == nullptr) {
        return obj;
    }
    copy->kOverT = kOverT;
    copy->T = T;
    copy->ratio1 = ratio1;
    copy->T3 = T3;
    copy->ratio2 = ratio2;
    copy->T4 = T4;
    copy->Hlim = Hlim;
    return copy;
}

void StabilizerStab1::set(std::string_view param, double value, units::unit unitType)
{
    if (offsets.local().local.diffSize > 0 &&
        ((param == "t3" && (value > 0.0) != (lead1 != kNullLocation)) ||
         (param == "t4" && (value > 0.0) != (lead2 != kNullLocation)))) {
        throw InvalidParameterValue("Changing a STAB1 lead-lag bypass requires reinitialization");
    }
    if (!isSetHandled(getModelDescription().trySet(*this, param, value, unitType))) {
        Stabilizer::set(param, value, unitType);
    }
}

double StabilizerStab1::get(std::string_view param, units::unit unitType) const
{
    if (const auto value = getModelDescription().tryGet(*this, param, unitType)) {
        return *value;
    }
    return Stabilizer::get(param, unitType);
}

void StabilizerStab1::dynObjectInitializeA(CoreTime time, std::uint32_t /*flags*/)
{
    index_t next = 1;  // The washout state is always present.
    lead1 = (T3 > 0.0) ? next++ : kNullLocation;
    lead2 = (T4 > 0.0) ? next++ : kNullLocation;
    auto& local = offsets.local().local;
    local.algSize = 1;
    local.diffSize = next;
    local.jacSize = 14;
    prevTime = time;
}

void StabilizerStab1::dynObjectInitializeB(const IOdata& inputs,
                                           const IOdata& /*desired*/,
                                           IOdata& fields)
{
    if (inputs.empty() || !std::isfinite(inputs[pssOmegaInLocation])) {
        throw InvalidParameterValue("STAB1 speed input");
    }
    m_state[0] = 0.0;
    m_state[1] = inputs[pssOmegaInLocation] - 1.0;
    if (lead1 != kNullLocation) {
        m_state[1 + lead1] = 0.0;
    }
    if (lead2 != kNullLocation) {
        m_state[1 + lead2] = 0.0;
    }
    fields = {0.0};
}

std::array<StabilizerStab1::Stage, 3> StabilizerStab1::stages() const
{
    // speed - lag realizes s*T/(1+s*T); the DYR gain is already K/T.
    return {Stage{.state = 0, .time = T, .direct = kOverT, .feedback = -kOverT},
            Stage{.state = lead1, .time = T3, .direct = ratio1, .feedback = 1.0 - ratio1},
            Stage{.state = lead2, .time = T4, .direct = ratio2, .feedback = 1.0 - ratio2}};
}

double StabilizerStab1::evaluate(double speed, const double state[], double rates[]) const
{
    double signal = speed - 1.0;
    for (const auto& stage : stages()) {
        if (stage.state == kNullLocation) {
            continue;
        }
        const double lag = state[stage.state];
        if (rates != nullptr) {
            rates[stage.state] = (signal - lag) / stage.time;
        }
        signal = (stage.direct * signal) + (stage.feedback * lag);
    }
    return signal;
}

void StabilizerStab1::residual(const IOdata& inputs,
                               const StateData& stateData,
                               double resid[],
                               const SolverMode& sMode)
{
    const auto loc = offsets.getLocations(stateData, resid, sMode, this);
    const bool diff = hasDifferential(sMode);
    const double signal =
        evaluate(inputs[pssOmegaInLocation], loc.diffStateLoc, diff ? loc.destDiffLoc : nullptr);
    if (hasAlgebraic(sMode)) {
        loc.destLoc[0] = std::clamp(signal, -Hlim, Hlim) - loc.algStateLoc[0];
    }
    if (diff) {
        for (index_t stateIndex = 0; stateIndex < loc.diffSize; ++stateIndex) {
            loc.destDiffLoc[stateIndex] -= loc.dstateLoc[stateIndex];
        }
    }
}

void StabilizerStab1::derivative(const IOdata& inputs,
                                 const StateData& stateData,
                                 double deriv[],
                                 const SolverMode& sMode)
{
    if (hasDifferential(sMode)) {
        const auto loc = offsets.getLocations(stateData, deriv, sMode, this);
        (void)evaluate(inputs[pssOmegaInLocation], loc.diffStateLoc, loc.destDiffLoc);
    }
}

void StabilizerStab1::algebraicUpdate(const IOdata& inputs,
                                      const StateData& stateData,
                                      double update[],
                                      const SolverMode& sMode,
                                      double /*alpha*/)
{
    if (hasAlgebraic(sMode)) {
        const auto loc = offsets.getLocations(stateData, update, sMode, this);
        const double signal = evaluate(inputs[pssOmegaInLocation], loc.diffStateLoc, nullptr);
        loc.destLoc[0] = std::clamp(signal, -Hlim, Hlim);
    }
}

void StabilizerStab1::jacobianElements(const IOdata& inputs,
                                       const StateData& stateData,
                                       MatrixData<double>& matrixData,
                                       const IOlocs& inputLocs,
                                       const SolverMode& sMode)
{
    const auto loc = offsets.getLocations(stateData, sMode, this);
    const bool diff = hasDifferential(sMode);
    double inputGain = 1.0;
    std::array<double, 3> gains{};
    for (const auto& stage : stages()) {
        if (stage.state == kNullLocation) {
            continue;
        }
        if (diff) {
            const auto row = loc.diffOffset + stage.state;
            matrixData.assign(row, row, (-1.0 / stage.time) - stateData.cj);
            matrixData.assignCheckCol(row, inputLocs[pssOmegaInLocation], inputGain / stage.time);
            for (index_t stateIndex = 0; stateIndex < stage.state; ++stateIndex) {
                matrixData.assign(row, loc.diffOffset + stateIndex, gains[stateIndex] / stage.time);
            }
        }
        inputGain *= stage.direct;
        for (auto& gain : gains) {
            gain *= stage.direct;
        }
        gains[stage.state] = stage.feedback;
    }
    if (!hasAlgebraic(sMode)) {
        return;
    }
    matrixData.assign(loc.algOffset, loc.algOffset, -1.0);
    if (std::abs(evaluate(inputs[pssOmegaInLocation], loc.diffStateLoc, nullptr)) < Hlim) {
        matrixData.assignCheckCol(loc.algOffset, inputLocs[pssOmegaInLocation], inputGain);
        if (diff) {
            for (index_t stateIndex = 0; stateIndex < loc.diffSize; ++stateIndex) {
                matrixData.assign(loc.algOffset, loc.diffOffset + stateIndex, gains[stateIndex]);
            }
        }
    }
}

void StabilizerStab1::timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*sMode*/)
{
    derivative(inputs, emptyStateData, m_dstate_dt.data(), cLocalSolverMode);
    const double step = time - prevTime;
    const auto stateCount = offsets.local().local.diffSize + 1;
    for (index_t stateIndex = 1; stateIndex < stateCount; ++stateIndex) {
        m_state[stateIndex] += step * m_dstate_dt[stateIndex];
    }
    algebraicUpdate(inputs, emptyStateData, m_state.data(), cLocalSolverMode, 1.0);
    prevTime = time;
}
}  // namespace griddyn::stabilizers
