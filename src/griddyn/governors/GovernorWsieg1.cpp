/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#include "GovernorWsieg1.h"

#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn::governors {
GovernorWsieg1::GovernorWsieg1(const std::string& name): GovernorBlockDynamics(name)
{
    K = 30.32;
    T1 = 0.5;
    T2 = 1e-8;
    T3 = 0.1;
    Pmax = 1.5;
    Pmin = 0.0;
    offsets.local().local.algRoots = 7;
}
const ModelDescription& GovernorWsieg1::getModelDescription() const
{
    static const auto description = ModelDescription::define<GovernorWsieg1>(
        "GovernorWsieg1",
        &Governor::getModelDescription(),
        {parameter({"uo"}, &GovernorWsieg1::opening, units::one, "Valve opening rate"),
         parameter({"uc"}, &GovernorWsieg1::closing, units::one, "Valve closing rate"),
         parameter({"db1"}, &GovernorWsieg1::db1, units::puHz, "Intentional deadband"),
         parameter({"err"}, &GovernorWsieg1::errorStep, units::puHz, "Deadband error step"),
         parameter({"db2"}, &GovernorWsieg1::db2, units::one, "Unintentional valve deadband"),
         parameter(
             {"iblock"}, &GovernorWsieg1::blocking, units::one, "Limit initialization selector"),
         parameter({"t4"}, &GovernorWsieg1::time, 0, units::second, "Steam stage time"),
         parameter({"t5"}, &GovernorWsieg1::time, 1, units::second, "First reheat time"),
         parameter({"t6"}, &GovernorWsieg1::time, 2, units::second, "Second reheat time"),
         parameter({"t7"}, &GovernorWsieg1::time, 3, units::second, "Crossover time"),
         parameter({"k1"}, &GovernorWsieg1::fraction, 0, units::one, "HP fraction 1"),
         parameter({"k2"}, &GovernorWsieg1::fraction, 1, units::one, "LP fraction 1"),
         parameter({"k3"}, &GovernorWsieg1::fraction, 2, units::one, "HP fraction 2"),
         parameter({"k4"}, &GovernorWsieg1::fraction, 3, units::one, "LP fraction 2"),
         parameter({"k5"}, &GovernorWsieg1::fraction, 4, units::one, "HP fraction 3"),
         parameter({"k6"}, &GovernorWsieg1::fraction, 5, units::one, "LP fraction 3"),
         parameter({"k7"}, &GovernorWsieg1::fraction, 6, units::one, "HP fraction 4"),
         parameter({"k8"}, &GovernorWsieg1::fraction, 7, units::one, "LP fraction 4"),
         parameter({"gv1"}, &GovernorWsieg1::gate, 0, units::one, "Valve point 1"),
         parameter({"gv2"}, &GovernorWsieg1::gate, 1, units::one, "Valve point 2"),
         parameter({"gv3"}, &GovernorWsieg1::gate, 2, units::one, "Valve point 3"),
         parameter({"gv4"}, &GovernorWsieg1::gate, 3, units::one, "Valve point 4"),
         parameter({"gv5"}, &GovernorWsieg1::gate, 4, units::one, "Valve point 5"),
         parameter({"pgv1"}, &GovernorWsieg1::power, 0, units::one, "Power point 1"),
         parameter({"pgv2"}, &GovernorWsieg1::power, 1, units::one, "Power point 2"),
         parameter({"pgv3"}, &GovernorWsieg1::power, 2, units::one, "Power point 3"),
         parameter({"pgv4"}, &GovernorWsieg1::power, 3, units::one, "Power point 4"),
         parameter({"pgv5"}, &GovernorWsieg1::power, 4, units::one, "Power point 5"),
         localState("reference_offset", &GovernorWsieg1::referenceOffset),
         localState("held_valve", &GovernorWsieg1::heldValve),
         localState("backlash_direction", &GovernorWsieg1::backlashDirection),
         state({"pmech", "php", "hp"}, units::puMW, 0, "HP power"),
         state({"plp", "lp"}, units::puMW, 1, "LP power"),
         state({"leadlag"}, units::one, 2, "Speed lead-lag state"),
         state({"valve"}, units::one, 3, "Valve position"),
         state({"p4"}, units::one, 4, "Steam power"),
         state({"p5"}, units::one, 5, "First reheat power"),
         state({"p6"}, units::one, 6, "Second reheat power"),
         state({"p7"}, units::one, 7, "Crossover power")});
    return description;
}
CoreObject* GovernorWsieg1::clone(CoreObject* object) const
{
    auto* copy = cloneBase<GovernorWsieg1, Governor>(this, object);
    if (copy != nullptr) {
        copy->time = time;
        copy->fraction = fraction;
        copy->gate = gate;
        copy->power = power;
        copy->valveCurve = valveCurve;
        copy->referenceOffset = referenceOffset;
        copy->heldValve = heldValve;
        copy->backlashDirection = backlashDirection;
        copy->initialTargets = initialTargets;
        copy->targetSet = targetSet;
        copy->initialInputs = initialInputs;
        copy->initialized = initialized;
    }
    return copy == nullptr ? object : copy;
}
void GovernorWsieg1::set(std::string_view parameter, double value, units::unit unitType)
{
    if (parameter == "db1" || parameter == "err") {
        value = units::convert(value, unitType, units::puHz, get("basefrequency", units::Hz));
        unitType = units::defunit;
    }
    if (!isSetHandled(getModelDescription().trySet(*this, parameter, value, unitType))) {
        Governor::set(parameter, value, unitType);
    }
}
double GovernorWsieg1::get(std::string_view parameter, units::unit unitType) const
{
    if (parameter == "db1" || parameter == "err") {
        return units::convert((parameter == "db1") ? db1 : errorStep,
                              units::puHz,
                              unitType,
                              Governor::get("basefrequency", units::Hz));
    }
    return Governor::get(parameter, unitType);
}
void GovernorWsieg1::validateParameters()
{
    const std::array values{static_cast<double>(K),
                            static_cast<double>(T1),
                            static_cast<double>(T2),
                            static_cast<double>(T3),
                            static_cast<double>(Pmax),
                            static_cast<double>(Pmin),
                            opening,
                            closing,
                            db1,
                            errorStep,
                            db2,
                            blocking};
    if (std::ranges::any_of(values, [](double value) { return !std::isfinite(value); }) || K < 0 ||
        T1 < 0 || T2 < 0 || T3 <= 0 || (T1 == 0 && T2 != 0) ||
        (Pmax < Pmin && (Pmax != 0.0 || (blocking != 2 && blocking != 3))) || opening < 0 ||
        closing > 0 || opening <= closing || db1 < 0 || errorStep < 0 || db2 < 0 || blocking < 0 ||
        blocking > 3 || blocking != std::floor(blocking)) {
        throw InvalidParameterValue("WSIEG1 gains, time constants, limits, or Iblock");
    }
    if (db1 == 0.0 && errorStep != 0.0) {
        throw InvalidParameterValue("WSIEG1 nonzero ERR requires a positive DB1");
    }
    if (std::ranges::any_of(time,
                            [](double value) { return !std::isfinite(value) || value < 0; }) ||
        std::ranges::any_of(fraction,
                            [](double value) { return !std::isfinite(value) || value < 0; }) ||
        std::accumulate(fraction.begin(), fraction.end(), 0.0) <= 0.0) {
        throw InvalidParameterValue("WSIEG1 turbine times or fractions");
    }
    valveCurve.configure(gate, power, true);
}
void GovernorWsieg1::dynObjectInitializeA(CoreTime initialTime, std::uint32_t flags)
{
    initializeBlocks(initialTime, flags);
    validateParameters();
    initialized = false;
    backlashDirection = 0;
}
void GovernorWsieg1::dynObjectInitializeB(const IOdata& inputs,
                                          const IOdata& desired,
                                          IOdata& fields)
{
    if (inputs.size() < 2 || desired.empty() || !std::isfinite(desired[0]) ||
        !std::isfinite(inputs[0]) || std::abs(inputs[0] - 1.0) > 1e-8) {
        throw InvalidParameterValue("WSIEG1 requires nominal initial speed and finite power");
    }
    initialTargets[0] = desired[0];
    targetSet[0] = true;
    double level = 0.0;
    bool set = false;
    for (index_t branch = 0; branch < 2; ++branch) {
        double sum = 0.0;
        for (index_t index = branch; index < 8; index += 2) {
            sum += fraction[index];
        }
        if (!targetSet[branch]) {
            continue;
        }
        if (sum == 0.0) {
            if (initialTargets[branch] != 0.0) {
                throw InvalidParameterValue("WSIEG1 zero branch fraction");
            }
            continue;
        }
        const double candidate = initialTargets[branch] / sum;
        if (set && std::abs(level - candidate) > 1e-7 * (1.0 + std::abs(level))) {
            throw InvalidParameterValue("WSIEG1 initial HP/LP powers are not proportional");
        }
        level = candidate;
        set = true;
    }
    if (!set) {
        throw InvalidParameterValue("WSIEG1 requires a nonzero initialized power fraction");
    }
    const double position = valveCurve.inverse(level);
    if ((blocking == 1 || blocking == 3) && Pmin == 0.0) {
        Pmin = position;
    }
    if ((blocking == 2 || blocking == 3) && Pmax == 0.0) {
        Pmax = position;
    }
    if (position < Pmin || !adjustInitialUpperLimit(position, "WSIEG1 initial valve")) {
        throw InvalidParameterValue("WSIEG1 initial valve is outside limits");
    }
    Pset = inputs[1] == kNullVal ? desired[0] : inputs[1];
    referenceOffset = position - Pset;
    heldValve = position;
    backlashDirection = 0;
    m_state[2] = 0.0;
    m_state[3] = position;
    std::fill(m_state.begin() + 4, m_state.end(), level);
    initialInputs = inputs;
    initialized = true;
    finishInitialization(inputs, fields);
}
bool GovernorWsieg1::setOutputInitializationTarget(index_t output, double target)
{
    if (output >= 2 || !std::isfinite(target)) {
        throw InvalidParameterValue("WSIEG1 output target");
    }
    initialTargets[output] = target;
    targetSet[output] = true;
    if (initialized) {
        IOdata fields;
        dynObjectInitializeB(initialInputs, {initialTargets[0]}, fields);
    }
    return true;
}
GovernorWsieg1::Evaluation GovernorWsieg1::evaluateBlocks(const IOdata& inputs,
                                                          const double states[]) const
{
    using detail::clamp;
    using detail::constant;
    using detail::input;
    using detail::state;
    Evaluation result;
    auto deviation = constant<6>(1.0) - input<6>(inputs, 0);
    if (std::abs(deviation.value) < db1) {
        deviation = constant<6>(0.0);
    } else {
        const double step = errorStep == 0.0 ? db1 : errorStep;
        deviation = deviation - constant<6>(std::copysign(step, deviation.value));
    }
    auto speed = K * deviation;
    if (T1 > 0.0) {
        const auto lag = state<6>(states[0], 0);
        result.mRates[0] = (1.0 / T1) * (deviation - lag);
        speed = K * (lag + (T2 / T1) * (deviation - lag));
    }
    const auto valve = state<6>(states[1], 1);
    const auto effectiveValve = backlash(clamp(valve, Pmin, Pmax));
    const auto reference = inputs[1] == kNullVal ? constant<6>(Pset) : input<6>(inputs, 1);
    result.mRates[1] =
        clamp((1.0 / T3) * (speed + reference + constant<6>(referenceOffset) - effectiveValve),
              closing,
              opening);
    result.mLower[1] = Pmin;
    result.mUpper[1] = Pmax;
    auto stageInput = valveCurve.apply(effectiveValve);
    for (std::size_t stage = 0; stage < time.size(); ++stage) {
        if (time[stage] > 0.0) {
            const auto slot = static_cast<index_t>(2 + stage);
            const auto lag = state<6>(states[slot], slot);
            result.mRates[slot] = (1.0 / time[stage]) * (stageInput - lag);
            stageInput = lag;
        }
        result.mOutput[0] = result.mOutput[0] + fraction[2 * stage] * stageInput;
        result.mOutput[1] = result.mOutput[1] + fraction[(2 * stage) + 1] * stageInput;
    }
    return result;
}
GovernorWsieg1::Signal GovernorWsieg1::backlash(const Signal& valve) const
{
    using detail::constant;
    if (db2 == 0.0) {
        return valve;
    }
    if (backlashDirection != 0) {
        return valve - constant<6>(backlashDirection * db2);
    }
    // Trial residual/Jacobian evaluations never alter retained history.
    if (valve.value > heldValve + db2) {
        return valve - constant<6>(db2);
    }
    if (valve.value < heldValve - db2) {
        return valve + constant<6>(db2);
    }
    return constant<6>(heldValve);
}
double GovernorWsieg1::valveVelocity(const Evaluation& result, double valve) const
{
    const double rate = result.mRates[1].value;
    return (valve >= Pmax && rate > 0.0) || (valve <= Pmin && rate < 0.0) ? 0.0 : rate;
}
void GovernorWsieg1::rootTest(const IOdata& inputs,
                              const StateData& data,
                              double roots[],
                              const SolverMode& mode)
{
    GovernorBlockDynamics::rootTest(inputs, data, roots, mode);
    const auto root = offsets.getRootOffset(mode);
    if (root == kNullLocation) {
        return;
    }
    roots[root + 6] = 1.0;
    if (db2 == 0.0) {
        return;
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const double valve =
        std::clamp(loc.diffStateLoc[1], static_cast<double>(Pmin), static_cast<double>(Pmax));
    const auto result = evaluateBlocks(inputs, loc.diffStateLoc);
    const double rate = valveVelocity(result, valve);
    constexpr double margin = 1e-8;
    if (backlashDirection != 0) {
        roots[root + 6] = (backlashDirection * rate) + margin;
    } else {
        const double displacement = valve - heldValve;
        if (std::abs(displacement) < db2 || displacement * rate > 0.0) {
            roots[root + 6] = db2 - std::abs(displacement) + margin;
        }
    }
}
ChangeCode GovernorWsieg1::rootCheck(const IOdata& inputs,
                                     const StateData& data,
                                     const SolverMode& mode,
                                     CheckLevel level)
{
    const auto baseChange = GovernorBlockDynamics::rootCheck(inputs, data, mode, level);
    if (db2 == 0.0) {
        return baseChange;
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const double valve =
        std::clamp(loc.diffStateLoc[1], static_cast<double>(Pmin), static_cast<double>(Pmax));
    const auto result = evaluateBlocks(inputs, loc.diffStateLoc);
    const double rate = valveVelocity(result, valve);
    const auto previous = backlashDirection;
    const double previousHeld = heldValve;
    heldValve = backlash(detail::constant<6>(valve)).value;
    constexpr double margin = 1e-8;
    if (backlashDirection != 0 && (backlashDirection * rate < -margin || rate == 0.0)) {
        backlashDirection = 0;
    }
    if (backlashDirection == 0) {
        if (valve >= heldValve + db2 - margin && rate > margin) {
            backlashDirection = 1;
        } else if (valve <= heldValve - db2 + margin && rate < -margin) {
            backlashDirection = -1;
        }
    }
    if (previous != backlashDirection || (previous == 0 && heldValve != previousHeld)) {
        alert(this, JAC_COUNT_CHANGE);
        return ChangeCode::JACOBIAN_CHANGE;
    }
    return baseChange;
}
double GovernorWsieg1::explicitStepLimit() const
{
    // Bypassed zero-time stages do not constrain the explicit integrator.
    return stepLimit({T1, T3, time[0], time[1], time[2], time[3]});
}
const std::vector<stringVec>& GovernorWsieg1::outputNames() const
{
    static const std::vector<stringVec> names{{"php", "hp", "pmech", "power", "output"},
                                              {"plp", "lp"}};
    return names;
}
}  // namespace griddyn::governors
