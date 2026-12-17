/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#include "GovernorWehgov.h"

#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>

namespace griddyn::governors {
GovernorWehgov::GovernorWehgov(const std::string& name): GovernorBlockDynamics(name)
{
    Pmin = 0.0;
    Pmax = 1.0;
    offsets.local().local.algRoots = 8;
}
const ModelDescription& GovernorWehgov::getModelDescription() const
{
    static const auto description = ModelDescription::define<GovernorWehgov>(
        "GovernorWehgov",
        &Governor::getModelDescription(),
        {parameter({"feedback", "m"}, &GovernorWehgov::feedback, units::one, "Feedback selector"),
         parameter({"rpermgate"}, &GovernorWehgov::rGate, units::one, "Gate droop"),
         parameter({"rpermpe"}, &GovernorWehgov::rPower, units::one, "Electrical power droop"),
         parameter({"tpe"}, &GovernorWehgov::tPower, units::second, "Power transducer time"),
         parameter({"kp"}, &GovernorWehgov::kp, units::one, "Proportional gain"),
         parameter({"ki"}, &GovernorWehgov::ki, units::one, "Integral gain"),
         parameter({"kd"}, &GovernorWehgov::kd, units::one, "Derivative gain"),
         parameter({"td"}, &GovernorWehgov::td, units::second, "Derivative filter time"),
         parameter({"tp"}, &GovernorWehgov::tp, units::second, "Pilot valve time"),
         parameter({"tdv"}, &GovernorWehgov::tValve, units::second, "Distribution valve time"),
         parameter({"tg"}, &GovernorWehgov::tGate, units::second, "Gate servo time"),
         parameter({"gtmxop"}, &GovernorWehgov::opening, units::one, "Gate opening rate"),
         parameter({"gtmxcl"}, &GovernorWehgov::closing, units::one, "Gate closing rate"),
         parameter({"gmax"}, &GovernorWehgov::gateMax, units::one, "Maximum gate position"),
         parameter({"gmin"}, &GovernorWehgov::gateMin, units::one, "Minimum gate position"),
         parameter({"dturb"}, &GovernorWehgov::damping, units::one, "Turbine damping"),
         parameter({"tw"}, &GovernorWehgov::tWater, units::second, "Water inertia time"),
         parameter({"speeddeadband"}, &GovernorWehgov::speedBand, units::puHz, "Speed deadband"),
         parameter({"dpv"}, &GovernorWehgov::pilotMargin, units::one, "Pilot limit margin"),
         parameter({"dicn"}, &GovernorWehgov::integralMargin, units::one, "Integral limit margin"),
         parameter({"gate1", "g1"}, &GovernorWehgov::gate, 0, units::one, "Gate point 1"),
         parameter({"gate2", "g2"}, &GovernorWehgov::gate, 1, units::one, "Gate point 2"),
         parameter({"gate3", "g3"}, &GovernorWehgov::gate, 2, units::one, "Gate point 3"),
         parameter({"gate4", "g4"}, &GovernorWehgov::gate, 3, units::one, "Gate point 4"),
         parameter({"gate5", "g5"}, &GovernorWehgov::gate, 4, units::one, "Gate point 5"),
         parameter({"flowg1"}, &GovernorWehgov::gateFlow, 0, units::one, "Gate flow point 1"),
         parameter({"flowg2"}, &GovernorWehgov::gateFlow, 1, units::one, "Gate flow point 2"),
         parameter({"flowg3"}, &GovernorWehgov::gateFlow, 2, units::one, "Gate flow point 3"),
         parameter({"flowg4"}, &GovernorWehgov::gateFlow, 3, units::one, "Gate flow point 4"),
         parameter({"flowg5"}, &GovernorWehgov::gateFlow, 4, units::one, "Gate flow point 5"),
         parameter({"flowp1"}, &GovernorWehgov::flow, 0, units::one, "Turbine flow point 1"),
         parameter({"flowp2"}, &GovernorWehgov::flow, 1, units::one, "Turbine flow point 2"),
         parameter({"flowp3"}, &GovernorWehgov::flow, 2, units::one, "Turbine flow point 3"),
         parameter({"flowp4"}, &GovernorWehgov::flow, 3, units::one, "Turbine flow point 4"),
         parameter({"flowp5"}, &GovernorWehgov::flow, 4, units::one, "Turbine flow point 5"),
         parameter({"flowp6"}, &GovernorWehgov::flow, 5, units::one, "Turbine flow point 6"),
         parameter({"flowp7"}, &GovernorWehgov::flow, 6, units::one, "Turbine flow point 7"),
         parameter({"flowp8"}, &GovernorWehgov::flow, 7, units::one, "Turbine flow point 8"),
         parameter({"flowp9"}, &GovernorWehgov::flow, 8, units::one, "Turbine flow point 9"),
         parameter({"flowp10"}, &GovernorWehgov::flow, 9, units::one, "Turbine flow point 10"),
         parameter({"pmech1"}, &GovernorWehgov::power, 0, units::one, "Turbine power point 1"),
         parameter({"pmech2"}, &GovernorWehgov::power, 1, units::one, "Turbine power point 2"),
         parameter({"pmech3"}, &GovernorWehgov::power, 2, units::one, "Turbine power point 3"),
         parameter({"pmech4"}, &GovernorWehgov::power, 3, units::one, "Turbine power point 4"),
         parameter({"pmech5"}, &GovernorWehgov::power, 4, units::one, "Turbine power point 5"),
         parameter({"pmech6"}, &GovernorWehgov::power, 5, units::one, "Turbine power point 6"),
         parameter({"pmech7"}, &GovernorWehgov::power, 6, units::one, "Turbine power point 7"),
         parameter({"pmech8"}, &GovernorWehgov::power, 7, units::one, "Turbine power point 8"),
         parameter({"pmech9"}, &GovernorWehgov::power, 8, units::one, "Turbine power point 9"),
         parameter({"pmech10"}, &GovernorWehgov::power, 9, units::one, "Turbine power point 10"),
         localState("reference_offset", &GovernorWehgov::referenceOffset),
         localState("hydraulic_closed", &GovernorWehgov::hydraulicClosed),
         state({"pmech", "pm"}, units::puMW, 0, "Mechanical power"),
         state({"powerfilter"}, units::one, 1, "Electrical power filter"),
         state({"integral"}, units::one, 2, "PID integral"),
         state({"derivative"}, units::one, 3, "PID derivative lag"),
         state({"pilot"}, units::one, 4, "Pilot valve"),
         state({"distribution"}, units::one, 5, "Distribution valve"),
         state({"gate"}, units::one, 6, "Gate position"),
         state({"flow"}, units::one, 7, "Water flow")});
    return description;
}
CoreObject* GovernorWehgov::clone(CoreObject* object) const
{
    auto* copy = cloneBase<GovernorWehgov, Governor>(this, object);
    if (copy != nullptr) {
        copy->feedback = feedback;
        copy->rGate = rGate;
        copy->rPower = rPower;
        copy->tPower = tPower;
        copy->kp = kp;
        copy->ki = ki;
        copy->kd = kd;
        copy->td = td;
        copy->tp = tp;
        copy->tValve = tValve;
        copy->tGate = tGate;
        copy->opening = opening;
        copy->closing = closing;
        copy->gateMax = gateMax;
        copy->gateMin = gateMin;
        copy->damping = damping;
        copy->tWater = tWater;
        copy->speedBand = speedBand;
        copy->pilotMargin = pilotMargin;
        copy->integralMargin = integralMargin;
        copy->gate = gate;
        copy->gateFlow = gateFlow;
        copy->flow = flow;
        copy->power = power;
        copy->gateCurve = gateCurve;
        copy->powerCurve = powerCurve;
        copy->referenceOffset = referenceOffset;
        copy->hydraulicClosed = hydraulicClosed;
    }
    return copy == nullptr ? object : copy;
}
void GovernorWehgov::set(std::string_view parameter, double value, units::unit unitType)
{
    if (!isSetHandled(getModelDescription().trySet(*this, parameter, value, unitType))) {
        Governor::set(parameter, value, unitType);
    }
}
void GovernorWehgov::validateParameters()
{
    const std::array values{feedback, rGate,   rPower,    tPower,      kp,
                            ki,       kd,      td,        tp,          tValve,
                            tGate,    opening, closing,   gateMax,     gateMin,
                            damping,  tWater,  speedBand, pilotMargin, integralMargin};
    if (std::ranges::any_of(values, [](double value) { return !std::isfinite(value); }) ||
        (feedback != 0.0 && feedback != 1.0) || rGate < 0 || rPower < 0 || tPower < 0 || kp < 0 ||
        ki < 0 || kd < 0 || td < 0 || tp < 0 || tValve <= 0 || tGate <= 0 || tWater <= 0 ||
        (td == 0 && kd != 0) || opening < 0 || closing > 0 || opening <= closing ||
        gateMax < gateMin || damping < 0 || speedBand < 0 || pilotMargin < 0 ||
        integralMargin < 0) {
        throw InvalidParameterValue("WEHGOV gains, times, feedback selector, or limits");
    }
    gateCurve.configure(gate, gateFlow);
    powerCurve.configure(flow, power);
}
void GovernorWehgov::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlocks(time, flags);
    validateParameters();
    Pmax = gateMax;
    Pmin = gateMin;
    hydraulicClosed = false;
}
void GovernorWehgov::dynObjectInitializeB(const IOdata& inputs,
                                          const IOdata& desired,
                                          IOdata& fields)
{
    if (inputs.size() < 3 || desired.empty() || !std::isfinite(desired[0]) ||
        !std::isfinite(inputs[0]) || !std::isfinite(inputs[2]) ||
        std::abs(inputs[0] - 1.0) > 1e-8 || std::abs(inputs[2]) > 1e20) {
        throw InvalidParameterValue("WEHGOV requires nominal initial speed and electrical power");
    }
    const double water = powerCurve.inverse(desired[0]);
    const double position = gateCurve.inverse(water);
    if (water < 0.0 || position < gateMin ||
        !adjustInitialUpperLimit(position, "WEHGOV initial gate")) {
        throw InvalidParameterValue("WEHGOV initial gate or flow is outside supported limits");
    }
    gateMax = Pmax;
    hydraulicClosed = water <= minimumFlow;
    if (hydraulicClosed && std::abs(desired[0]) > 1e-8) {
        throw InvalidParameterValue("WEHGOV closed-gate initialization requires zero power");
    }
    Pset = inputs[1] == kNullVal ? desired[0] : inputs[1];
    referenceOffset = (rGate * position) + (feedback == 0.0 ? rPower * inputs[2] : 0.0) - Pset;
    m_state[1] = inputs[2];
    m_state[2] = position;
    m_state[3] = 0.0;
    m_state[4] = position;
    m_state[5] = 0.0;
    m_state[6] = position;
    m_state[7] = hydraulicClosed ? 0.0 : water;
    finishInitialization(inputs, fields);
}
GovernorWehgov::Evaluation GovernorWehgov::evaluateBlocks(const IOdata& inputs,
                                                          const double states[]) const
{
    using detail::clamp;
    using detail::constant;
    using detail::input;
    using detail::product;
    using detail::quotient;
    using detail::state;
    if (inputs.size() < 3) {
        throw InvalidParameterValue("WEHGOV requires electrical power input");
    }
    Evaluation result;
    const auto stored = [&](index_t slot) { return state<7>(states[slot], slot); };
    const auto speed = input<7>(inputs, 0) - constant<7>(1.0);
    const auto command = inputs[1] == kNullVal ? constant<7>(Pset) : input<7>(inputs, 1);
    const auto reference = command + constant<7>(referenceOffset);
    const auto electric = tPower == 0.0 ? input<7>(inputs, 2) : stored(0);
    if (tPower > 0) {
        result.mRate[0] = (1.0 / tPower) * (input<7>(inputs, 2) - stored(0));
    }
    const auto gateState = stored(5);
    // The lower-bound derivative follows an opening trial, including restart
    // from a closed gate. The upper bound uses the saturated branch.
    auto position = gateState;
    if (gateState.value < gateMin) {
        position = constant<7>(gateMin);
    } else if (gateState.value >= gateMax) {
        position = constant<7>(gateMax);
    }
    auto error = reference - speed;
    const double derivativeGain = td > 0.0 ? kd / td : 0.0;
    if (feedback == 0.0) {
        error = error - rPower * electric - rGate * position;
    } else {
        // Solve the PID-output droop's instantaneous proportional/derivative feedback.
        const auto free = error - rGate * (stored(1) - derivativeGain * stored(2));
        double sign = 0.0;
        if (free.value > speedBand) {
            sign = 1.0;
        } else if (free.value < -speedBand) {
            sign = -1.0;
        }
        if (sign != 0.0 || speedBand == 0.0) {
            const double gain = kp + derivativeGain;
            error = (1.0 / (1.0 + (rGate * gain))) *
                (free + constant<7>(rGate * gain * sign * speedBand));
        } else {
            error = free;
        }
    }
    if (speedBand == 0.0) {
        // A zero-width deadband is an exact bypass, including its derivative at zero.
    } else if (error.value > speedBand) {
        error = error - constant<7>(speedBand);
    } else if (error.value < -speedBand) {
        error = error + constant<7>(speedBand);
    } else {
        error = constant<7>(0.0);
    }
    const auto proportional = kp * error;
    result.mRate[1] = ki * error;
    result.mLower[1] = gateMin - integralMargin;
    result.mUpper[1] = gateMax + integralMargin;
    auto controller = proportional + stored(1);
    if (td > 0.0) {
        result.mRate[2] = (1.0 / td) * (error - stored(2));
        controller = controller + derivativeGain * (error - stored(2));
    }
    auto pilot = clamp(controller, gateMin - pilotMargin, gateMax + pilotMargin);
    if (tp > 0.0) {
        result.mRate[3] = (1.0 / tp) * (controller - stored(3));
        result.mLower[3] = gateMin - pilotMargin;
        result.mUpper[3] = gateMax + pilotMargin;
        pilot = clamp(stored(3), result.mLower[3], result.mUpper[3]);
    }
    result.mRate[4] = (1.0 / tValve) * (pilot - position - stored(4));
    result.mLower[4] = closing * tGate;
    result.mUpper[4] = opening * tGate;
    result.mRate[5] = (1.0 / tGate) * clamp(stored(4), result.mLower[4], result.mUpper[4]);
    result.mLower[5] = gateMin;
    result.mUpper[5] = gateMax;
    const auto gateWater = gateCurve.apply(position);
    const auto water = stored(6);
    result.mLower[6] = 0.0;
    if (hydraulicClosed) {
        // Settled closure is the zero-flow limit of the hydraulic equation.
        // Water hammer during an abrupt closure is outside this model.
        return result;
    }
    // Keep open-branch Newton trials finite until the closure root is processed.
    const auto denominator = gateWater.value < minimumFlow ? constant<7>(minimumFlow) : gateWater;
    const auto ratio = quotient(water, denominator);
    const auto head = product(ratio, ratio);
    result.mRate[6] = (1.0 / tWater) * (constant<7>(1.0) - head);
    result.mOutput[0] = product(powerCurve.apply(water), head) - damping * product(speed, position);
    return result;
}
void GovernorWehgov::rootTest(const IOdata& inputs,
                              const StateData& data,
                              double roots[],
                              const SolverMode& mode)
{
    GovernorBlockDynamics::rootTest(inputs, data, roots, mode);
    const auto root = offsets.getRootOffset(mode);
    if (root == kNullLocation) {
        return;
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const double gateWater =
        gateCurve.evaluate(std::clamp(loc.diffStateLoc[5], gateMin, gateMax)).first;
    // Distinct opening/closing thresholds avoid rediscovering the same root.
    roots[root + 7] = gateWater - (hydraulicClosed ? 2.0 * minimumFlow : minimumFlow);
}
ChangeCode GovernorWehgov::rootCheck(const IOdata& inputs,
                                     const StateData& data,
                                     const SolverMode& mode,
                                     CheckLevel level)
{
    const auto loc = offsets.getLocations(data, mode, this);
    const double gateWater =
        gateCurve.evaluate(std::clamp(loc.diffStateLoc[5], gateMin, gateMax)).first;
    const bool wasClosed = hydraulicClosed;
    if (!hydraulicClosed && gateWater <= minimumFlow + 1e-9) {
        hydraulicClosed = true;
    } else if (hydraulicClosed && gateWater >= (2.0 * minimumFlow) - 1e-9) {
        hydraulicClosed = false;
    }
    const bool resetFlow = hydraulicClosed && loc.diffStateLoc[6] != 0.0;
    if (resetFlow) {
        m_state[7] = 0.0;
    }
    const auto baseChange = GovernorBlockDynamics::rootCheck(inputs, data, mode, level);
    if (hydraulicClosed != wasClosed || resetFlow) {
        alert(this, JAC_COUNT_CHANGE);
        return ChangeCode::JACOBIAN_CHANGE;
    }
    return baseChange;
}
void GovernorWehgov::advanceStates(const IOdata& inputs, double states[], double step) const
{
    using detail::advance;
    using detail::constant;
    using detail::GovernorEvaluation;
    const double water = std::max(states[6], 0.0);
    const double initialGate = gateCurve.evaluate(std::clamp(states[5], gateMin, gateMax)).first;
    // The six servo/PID states do not depend on the internal water-flow state.
    advance<7>(states, 6, step, explicitStepLimit(), [&](const double* trial) {
        const auto result = evaluateBlocks(inputs, trial);
        GovernorEvaluation<7> rates;
        for (index_t index = 0; index < 6; ++index) {
            rates.mRate[index] =
                ((trial[index] >= result.mUpper[index] && result.mRate[index].value > 0.0) ||
                 (trial[index] <= result.mLower[index] && result.mRate[index].value < 0.0)) ?
                constant<7>(0.0) :
                result.mRate[index];
        }
        return rates;
    });
    const double finalGate = gateCurve.evaluate(std::clamp(states[5], gateMin, gateMax)).first;
    const double gateWater = std::max(0.0, 0.5 * (initialGate + finalGate));
    if (gateWater <= minimumFlow || step == 0.0) {
        states[6] = step == 0.0 ? water : 0.0;
        return;
    }
    // Exact Riccati solution for a held gate, using its midpoint value for a
    // moving gate. This remains stable as the hydraulic time scale tends to zero.
    const double response = std::tanh(step / (tWater * gateWater));
    states[6] = gateWater * (water + (gateWater * response)) / (gateWater + (water * response));
}
double GovernorWehgov::explicitStepLimit() const
{
    return stepLimit({tPower, td, tp, tValve, tGate, tWater});
}
}  // namespace griddyn::governors
