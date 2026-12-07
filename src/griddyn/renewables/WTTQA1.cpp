/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "WTTQA1.h"

#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "gmlc/utilities/stringOps.h"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>

namespace griddyn {
namespace {
    constexpr std::array<RenewablePort, 3> inputPortMap{{
        {.signal = RenewableSignal::electricalPower, .ioIndex = 0, .base = RenewableBase::machine},
        {.signal = RenewableSignal::generatorSpeed, .ioIndex = 1},
        {.signal = RenewableSignal::activeReferenceIncrement,
         .ioIndex = 2,
         .base = RenewableBase::machine,
         .required = false},
    }};
    constexpr std::array<RenewablePort, 2> outputPortMap{{
        {.signal = RenewableSignal::activeReference, .ioIndex = 0, .base = RenewableBase::machine},
        {.signal = RenewableSignal::speedReference, .ioIndex = 1},
    }};
    constexpr index_t pref = 0, pef = 0;
}  // namespace

const ModelDescription& WTTQA1::getModelDescription() const
{
    static const auto description = ModelDescription::define<WTTQA1>(
        "WTTQA1",
        &RenewableComponent::getModelDescription(),
        {parameter({"tflag"},
                   &WTTQA1::Tflag,
                   units::one,
                   "Tflag",
                   [](int value) { return value >= 0 && value <= 2; }),
         parameter({"kpp"}, &WTTQA1::Kpp, units::one, "Kpp"),
         parameter({"kip"}, &WTTQA1::Kip, units::one, "Kip"),
         parameter({"tp"}, &WTTQA1::Tp, units::second, "Tp"),
         parameter({"twref"}, &WTTQA1::Twref, units::second, "Twref"),
         parameter({"temax"}, &WTTQA1::Temax, units::one, "Temax"),
         parameter({"temin"}, &WTTQA1::Temin, units::one, "Temin"),
         parameter({"trate"}, &WTTQA1::TRATE, units::one, "Trate"),
         parameter({"p1"}, &WTTQA1::power, 0, units::one, "Power"),
         parameter({"p2"}, &WTTQA1::power, 1, units::one, "Power"),
         parameter({"p3"}, &WTTQA1::power, 2, units::one, "Power"),
         parameter({"p4"}, &WTTQA1::power, 3, units::one, "Power"),
         parameter({"spd1"}, &WTTQA1::speed, 0, units::one, "Speed"),
         parameter({"spd2"}, &WTTQA1::speed, 1, units::one, "Speed"),
         parameter({"spd3"}, &WTTQA1::speed, 2, units::one, "Speed"),
         parameter({"spd4"}, &WTTQA1::speed, 3, units::one, "Speed"),
         state({"Pref"}, units::one, 0, "Solver variable Pref when active"),
         state<WTTQA1>(
             {"PeFiltered"},
             units::one,
             [](const auto& model) { return model.Tp > 0 ? 1 : kInvalidLocation; },
             "Solver variable PeFiltered when active"),
         state<WTTQA1>(
             {"speedReference"},
             units::one,
             [](const auto& model) { return 1 + model.speedReferenceIndex(); },
             "Solver variable speedReference when active"),
         state<WTTQA1>(
             {"torqueIntegral"},
             units::one,
             [](const auto& model) { return 1 + model.integralIndex(); },
             "Solver variable torqueIntegral when active"),
         localState("initialPower", &WTTQA1::initialPower, "Initial power")});
    return description;
}

WTTQA1::WTTQA1(const std::string& objName): RenewableComponent(objName)
{
    m_inputSize = static_cast<count_t>(inputPortMap.size());
    m_outputSize = 2;
}

CoreObject* WTTQA1::clone(CoreObject* obj) const
{
    auto* out = cloneBase<WTTQA1, RenewableComponent>(this, obj);
    if (out != nullptr) {
        out->Tflag = Tflag;
        out->Kpp = Kpp;
        out->Kip = Kip;
        out->Tp = Tp;
        out->Twref = Twref;
        out->Temax = Temax;
        out->Temin = Temin;
        out->TRATE = TRATE;
        out->power = power;
        out->speed = speed;
        out->curvePoints = curvePoints;
        out->curvePointCount = curvePointCount;
        out->initialPower = initialPower;
    }
    return out;
}

std::span<const RenewablePort> WTTQA1::inputPorts() const
{
    return inputPortMap;
}
std::span<const RenewablePort> WTTQA1::outputPorts() const
{
    return outputPortMap;
}

void WTTQA1::set(std::string_view param, double val, units::unit unitType)
{
    if (isSetHandled(WTTQA1::getModelDescription().trySet(*this, param, val, unitType))) {
        return;
    }
    const auto key = gmlc::utilities::convertToLowerCase(std::string{param});
    if (key != param &&
        isSetHandled(WTTQA1::getModelDescription().trySetLocal(*this, key, val, unitType))) {
        return;
    }
    RenewableComponent::set(param, val, unitType);
}

double WTTQA1::get(std::string_view param, units::unit unitType) const
{
    const auto key = gmlc::utilities::convertToLowerCase(std::string{param});
    if (const auto value = WTTQA1::getModelDescription().tryGet(*this, key, unitType)) {
        return *value;
    }

    return RenewableComponent::get(param, unitType);
}

void WTTQA1::dynObjectInitializeA(CoreTime time0, std::uint32_t /*flags*/)
{
    if (Tflag < 0 || Tflag > 2 || !std::isfinite(Kpp) || !std::isfinite(Kip) ||
        !std::isfinite(Tp) || !std::isfinite(Twref) || !std::isfinite(Temax) ||
        !std::isfinite(Temin) || !std::isfinite(TRATE) || Kpp < 0 || Kip < 0 || Tp < 0 ||
        Twref <= 0 || Temax <= Temin || TRATE <= 0) {
        throw InvalidParameterValue("WTTQA1 invalid torque controller parameters");
    }
    std::array<std::size_t, 4> selectedPoints{};
    std::size_t selectedCount = 0;
    for (std::size_t index = 0; index < power.size(); ++index) {
        if (!std::isfinite(power[index]) || !std::isfinite(speed[index]) || speed[index] <= 0 ||
            (index > 0 && speed[index] < speed[index - 1])) {
            throw InvalidParameterValue(
                "WTTQA1 power-speed curve requires finite powers and nondecreasing positive speeds");
        }
        // Keep the later speed at a repeated or reversed power breakpoint.
        while (selectedCount > 0 && power[selectedPoints[selectedCount - 1]] >= power[index]) {
            --selectedCount;
        }
        selectedPoints[selectedCount++] = index;
    }
    curvePoints = selectedPoints;
    curvePointCount = selectedCount;
    auto& local = offsets.local().local;
    local.algSize = 1;
    local.diffSize = integralIndex() + 1;
    local.jacSize = 32;
    prevTime = time0;
}

double WTTQA1::curve(double electricalPower) const
{
    if (electricalPower <= power[curvePoints[0]]) {
        return speed[curvePoints[0]];
    }
    for (std::size_t index = 1; index < curvePointCount; ++index) {
        const auto lower = curvePoints[index - 1];
        const auto upper = curvePoints[index];
        if (electricalPower <= power[upper]) {
            return speed[lower] +
                ((electricalPower - power[lower]) * (speed[upper] - speed[lower]) /
                 (power[upper] - power[lower]));
        }
    }
    return speed[curvePoints[curvePointCount - 1]];
}

double WTTQA1::error(const IOdata& inputs, const double state[]) const
{
    if (Tflag == 1 && inputs.size() > 2 && inputs[2] != kNullVal) {
        // The plant command is an increment to Pref0 on the machine base.
        const double measuredPower = Tp > 0.0 ? state[pef] : inputs[0];
        return (initialPower + inputs[2] - measuredPower) / std::max(inputs[1], 0.01);
    }
    return Tflag == 1 ? (inputs[0] - initialPower) / std::max(inputs[1], 0.01) :
                        state[speedReferenceIndex()] - inputs[1];
}

double WTTQA1::upperTorqueLimit(double generatorSpeed) const
{
    if (Tflag != 2 || generatorSpeed <= 0.0) {
        return Temax;
    }
    // Provisional mode 2 uses the initial power reference as a ceiling on
    // torque times shaft speed, subject to the configured torque bounds.
    return std::clamp(initialPower / generatorSpeed, Temin, Temax);
}

double WTTQA1::reference(const IOdata& inputs, const double state[]) const
{
    const double torque = std::clamp((Kpp * error(inputs, state)) + state[integralIndex()],
                                     Temin,
                                     upperTorqueLimit(inputs[1]));
    return torque * inputs[1];
}

std::array<double, 3> WTTQA1::rates(const IOdata& inputs, const double state[]) const
{
    const double err = error(inputs, state);
    const double raw = (Kpp * err) + state[integralIndex()];
    const bool windup =
        (raw >= upperTorqueLimit(inputs[1]) && err > 0) || (raw <= Temin && err < 0);
    std::array<double, 3> result{};
    const double measuredPower = Tp > 0 ? state[pef] : inputs[0];
    if (Tp > 0) {
        result[pef] = (inputs[0] - measuredPower) / Tp;
    }
    const auto wref = speedReferenceIndex();
    result[wref] = (curve(measuredPower) - state[wref]) / Twref;
    result[integralIndex()] = windup ? 0.0 : std::clamp(Kip * err, -TRATE, TRATE);
    return result;
}

void WTTQA1::dynObjectInitializeB(const IOdata& inputs,
                                  const IOdata& /*desiredOutput*/,
                                  IOdata& fieldSet)
{
    if (inputs.size() < 2 || !std::isfinite(inputs[0]) || !std::isfinite(inputs[1]) ||
        inputs[1] <= 0) {
        throw InvalidParameterValue("WTTQA1 initial Pe and generator speed");
    }
    initialPower = inputs[0];
    if (Tp > 0) {
        m_state[1 + pef] = inputs[0];
    }
    const auto wref = speedReferenceIndex();
    m_state[1 + wref] = curve(inputs[0]);
    const double err = error(inputs, m_state.data() + 1);
    const double initialTorque = initialPower / inputs[1];
    m_state[1 + integralIndex()] = initialTorque - (Kpp * err);
    if (initialTorque < Temin || initialTorque > upperTorqueLimit(inputs[1])) {
        throw InvalidParameterValue("WTTQA1 initial torque exceeds limits");
    }
    m_state[pref] = inputs[0];
    fieldSet = {inputs[0], m_state[1 + wref]};
}

void WTTQA1::derivative(const IOdata& inputs,
                        const StateData& stateData,
                        double deriv[],
                        const SolverMode& sMode)
{
    if (!hasDifferential(sMode)) {
        return;
    }
    const auto loc = offsets.getLocations(stateData, deriv, sMode, this);
    const auto result = rates(inputs, loc.diffStateLoc);
    for (index_t index = 0; index < loc.diffSize; ++index) {
        loc.destDiffLoc[index] = result[index];
    }
}

void WTTQA1::residual(const IOdata& inputs,
                      const StateData& stateData,
                      double resid[],
                      const SolverMode& sMode)
{
    const auto loc = offsets.getLocations(stateData, resid, sMode, this);
    if (hasAlgebraic(sMode)) {
        loc.destLoc[pref] = reference(inputs, loc.diffStateLoc) - loc.algStateLoc[pref];
    }
    if (hasDifferential(sMode)) {
        derivative(inputs, stateData, resid, sMode);
        for (index_t index = 0; index < loc.diffSize; ++index) {
            loc.destDiffLoc[index] -= loc.dstateLoc[index];
        }
    }
}

void WTTQA1::algebraicUpdate(const IOdata& inputs,
                             const StateData& stateData,
                             double update[],
                             const SolverMode& sMode,
                             double /*alpha*/)
{
    if (!hasAlgebraic(sMode)) {
        return;
    }
    const auto loc = offsets.getLocations(stateData, update, sMode, this);
    loc.destLoc[pref] = reference(inputs, loc.diffStateLoc);
}

void WTTQA1::jacobianElements(const IOdata& inputs,
                              const StateData& stateData,
                              MatrixData<double>& matrixData,
                              const IOlocs& inputLocs,
                              const SolverMode& sMode)
{
    const auto loc = offsets.getLocations(stateData, sMode, this);
    constexpr double step = 1e-6;
    if (hasAlgebraic(sMode)) {
        matrixData.assign(loc.algOffset, loc.algOffset, -1.0);
    }
    if (hasDifferential(sMode)) {
        for (index_t column = 0; column < loc.diffSize; ++column) {
            std::array<double, 3> plus{};
            std::copy_n(loc.diffStateLoc, loc.diffSize, plus.begin());
            const auto baseReference = reference(inputs, plus.data());
            const auto baseRates = rates(inputs, plus.data());
            plus[column] += step;
            if (hasAlgebraic(sMode)) {
                matrixData.assign(loc.algOffset,
                                  loc.diffOffset + column,
                                  (reference(inputs, plus.data()) - baseReference) / step);
            }
            const auto upper = rates(inputs, plus.data());
            for (index_t index = 0; index < loc.diffSize; ++index) {
                matrixData.assign(loc.diffOffset + index,
                                  loc.diffOffset + column,
                                  ((upper[index] - baseRates[index]) / step) -
                                      (index == column ? stateData.cj : 0.0));
            }
        }
    }
    for (std::size_t column = 0; column < inputs.size() && column < inputLocs.size(); ++column) {
        if (inputLocs[column] == kNullLocation) {
            continue;
        }
        auto plus = inputs;
        plus[column] += step;
        if (hasAlgebraic(sMode)) {
            matrixData.assign(loc.algOffset,
                              inputLocs[column],
                              (reference(plus, loc.diffStateLoc) -
                               reference(inputs, loc.diffStateLoc)) /
                                  step);
        }
        if (hasDifferential(sMode)) {
            const auto upper = rates(plus, loc.diffStateLoc);
            const auto base = rates(inputs, loc.diffStateLoc);
            for (index_t index = 0; index < loc.diffSize; ++index) {
                matrixData.assign(loc.diffOffset + index,
                                  inputLocs[column],
                                  (upper[index] - base[index]) / step);
            }
        }
    }
}

void WTTQA1::timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*sMode*/)
{
    const double deltaTime = time - prevTime;
    if (deltaTime < 0) {
        throw InvalidParameterValue("WTTQA1 timestep precedes current time");
    }
    const auto result = rates(inputs, m_state.data() + 1);
    for (index_t index = 0; index <= integralIndex(); ++index) {
        m_state[1 + index] += deltaTime * result[index];
    }
    m_state[pref] = reference(inputs, m_state.data() + 1);
    prevTime = time;
}

double WTTQA1::getOutput(const IOdata& inputs,
                         const StateData& stateData,
                         const SolverMode& sMode,
                         index_t outputNum) const
{
    if (outputNum == 1) {
        return offsets.getLocations(stateData, sMode, this).diffStateLoc[speedReferenceIndex()];
    }
    return RenewableComponent::getOutput(inputs, stateData, sMode, outputNum);
}

index_t WTTQA1::getOutputLoc(const SolverMode& sMode, index_t outputNum) const
{
    if (outputNum == 1) {
        return offsets.getDiffOffset(sMode) + speedReferenceIndex();
    }
    return RenewableComponent::getOutputLoc(sMode, outputNum);
}

}  // namespace griddyn
