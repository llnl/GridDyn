/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "GovernorGast2A.h"

#include "../BlockDynamics.h"
#include "../Generator.h"
#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn::governors {
namespace {
    using detail::clamp;
    using detail::constant;
    using detail::input;
    constexpr index_t temperatureRoot = 0;
    constexpr index_t minimumSpeedRoot = 1;
    constexpr index_t maximumSpeedRoot = 2;
    constexpr count_t rootCount = 3;
    constexpr double limitTolerance = 1e-8;
}  // namespace

GovernorGast2A::GovernorGast2A(const std::string& name): Governor(name)
{
    K = 20.0;
}

const ModelDescription& GovernorGast2A::getModelDescription() const
{
    using P = Parameters;
    using parameterValidators::binary;
    using parameterValidators::nonnegative;
    using parameterValidators::positive;
    static const auto description = ModelDescription::define<GovernorGast2A>(
        "GovernorGast2A",
        &Governor::getModelDescription(),
        {parameter({"w"}, &GovernorGast2A::K, units::one, "Speed governor gain", positive),
         parameter(
             {"x"}, &GovernorGast2A::params, &P::X, units::s, "Speed governor lead", nonnegative),
         parameter({"y"}, &GovernorGast2A::params, &P::Y, units::s, "Speed governor lag", positive),
         parameter({"z"},
                   &GovernorGast2A::params,
                   &P::Z,
                   units::one,
                   "Mode: 0 isochronous, 1 droop",
                   binary),
         parameter({"etd"},
                   &GovernorGast2A::params,
                   &P::Etd,
                   units::s,
                   "Exhaust transport delay",
                   nonnegative),
         parameter({"tcd"}, &GovernorGast2A::params, &P::Tcd, units::s, "Turbine lag", nonnegative),
         parameter({"trate"},
                   &GovernorGast2A::params,
                   &P::Trate,
                   units::MW,
                   "Turbine rating",
                   nonnegative),
         parameter(
             {"t"}, &GovernorGast2A::params, &P::T, units::s, "Fuel-control delay", nonnegative),
         parameter(
             {"max"}, &GovernorGast2A::params, &P::maximum, units::one, "Governor upper limit"),
         parameter(
             {"min"}, &GovernorGast2A::params, &P::minimum, units::one, "Governor lower limit"),
         parameter(
             {"ecr"}, &GovernorGast2A::params, &P::Ecr, units::s, "Combustion delay", nonnegative),
         parameter(
             {"k3"}, &GovernorGast2A::params, &P::K3, units::one, "Fuel demand gain", positive),
         parameter({"a"},
                   &GovernorGast2A::params,
                   &P::A,
                   units::one,
                   "Valve positioner numerator",
                   positive),
         parameter({"b"},
                   &GovernorGast2A::params,
                   &P::B,
                   units::s,
                   "Valve positioner time coefficient",
                   positive),
         parameter({"c"},
                   &GovernorGast2A::params,
                   &P::C,
                   units::one,
                   "Valve positioner denominator constant",
                   nonnegative),
         parameter({"tf", "tauf"},
                   &GovernorGast2A::params,
                   &P::Tf,
                   units::s,
                   "Fuel system lag",
                   positive),
         parameter({"kf"},
                   &GovernorGast2A::params,
                   &P::Kf,
                   units::one,
                   "Fuel flow feedback",
                   nonnegative),
         parameter({"k5"}, &GovernorGast2A::params, &P::K5, units::one, "Radiation shield gain"),
         parameter({"k4"},
                   &GovernorGast2A::params,
                   &P::K4,
                   units::one,
                   "Direct exhaust-temperature gain"),
         parameter(
             {"t3"}, &GovernorGast2A::params, &P::T3, units::s, "Radiation shield lag", positive),
         parameter({"t4"}, &GovernorGast2A::params, &P::T4, units::s, "Thermocouple lag", positive),
         parameter({"tt", "taut"},
                   &GovernorGast2A::params,
                   &P::Tt,
                   units::s,
                   "Temperature integral time",
                   positive),
         parameter({"t5"},
                   &GovernorGast2A::params,
                   &P::T5,
                   units::s,
                   "Temperature proportional time",
                   nonnegative),
         parameter({"af1"},
                   &GovernorGast2A::params,
                   &P::Af1,
                   units::one,
                   "Exhaust temperature fuel slope"),
         parameter({"bf1"},
                   &GovernorGast2A::params,
                   &P::Bf1,
                   units::one,
                   "Exhaust temperature speed slope"),
         parameter({"af2"}, &GovernorGast2A::params, &P::Af2, units::one, "Turbine torque offset"),
         parameter({"bf2"},
                   &GovernorGast2A::params,
                   &P::Bf2,
                   units::one,
                   "Turbine torque fuel slope",
                   positive),
         parameter(
             {"cf2"}, &GovernorGast2A::params, &P::Cf2, units::one, "Turbine torque speed slope"),
         parameter(
             {"tr"}, &GovernorGast2A::params, &P::Tr, units::one, "Rated exhaust temperature"),
         parameter(
             {"k6"}, &GovernorGast2A::params, &P::K6, units::one, "Minimum fuel bias", nonnegative),
         parameter(
             {"tc"}, &GovernorGast2A::params, &P::Tc, units::one, "Temperature control threshold"),
         parameter({"mvabase"},
                   &GovernorGast2A::machineBasePower,
                   units::MVAR,
                   "Standalone machine base",
                   positive),
         localState("effective_maximum", &GovernorGast2A::effectiveMaximum),
         localState("turbine_to_machine", &GovernorGast2A::turbineToMachine),
         localState("speed_reference", &GovernorGast2A::speedReference),
         localState("command_gain", &GovernorGast2A::commandGain),
         state({"pmech", "pm"}, units::puMW, 0, "Mechanical power"),
         state({"speed_governor"}, units::one, speedGovernor + 1, "Speed governor storage"),
         state({"valve"}, units::one, valve + 1, "Valve position"),
         state({"fuel"}, units::one, fuel + 1, "Fuel flow"),
         state({"radiation_shield"}, units::one, radiationShield + 1, "Radiation shield"),
         state({"thermocouple"}, units::one, thermocouple + 1, "Measured exhaust temperature"),
         state(
             {"temperature_integral"}, units::one, temperatureIntegral + 1, "Temperature integral"),
         state({"turbine"}, units::one, turbine + 1, "Turbine inlet flow"),
         state({"fuel_delay"}, units::one, fuelControlDelay + 1, "Fuel control delay position"),
         state(
             {"fuel_delay_rate"}, units::one, fuelControlDelayRate + 1, "Fuel control delay rate"),
         state({"combustion_delay"}, units::one, combustionDelay + 1, "Combustion delay position"),
         state({"combustion_delay_rate"},
               units::one,
               combustionDelayRate + 1,
               "Combustion delay rate"),
         state({"exhaust_delay"}, units::one, exhaustDelay + 1, "Exhaust delay position"),
         state({"exhaust_delay_rate"}, units::one, exhaustDelayRate + 1, "Exhaust delay rate")});
    return description;
}

CoreObject* GovernorGast2A::clone(CoreObject* object) const
{
    auto* copy = cloneBase<GovernorGast2A, Governor>(this, object);
    if (copy != nullptr) {
        copy->params = params;
        copy->effectiveMaximum = effectiveMaximum;
        copy->turbineToMachine = turbineToMachine;
        copy->speedReference = speedReference;
        copy->commandGain = commandGain;
    }
    return copy == nullptr ? object : copy;
}

void GovernorGast2A::set(std::string_view param, double value, units::unit unit)
{
    if (!isSetHandled(getModelDescription().trySetLocal(*this, param, value, unit))) {
        Governor::set(param, value, unit);
    }
}

double GovernorGast2A::get(std::string_view param, units::unit unit) const
{
    if (const auto value = getModelDescription().tryGetLocal(*this, param, unit)) {
        return *value;
    }
    return Governor::get(param, unit);
}

void GovernorGast2A::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    setInitialLimitPolicy(flags);
    if (K <= 0.0 || params.maximum < params.minimum || ((params.C == 0.0) && (params.Kf == 0.0))) {
        throw InvalidParameterValue("GAST2A speed gain, control limits, or fuel feedback");
    }
    effectiveMaximum = params.maximum;
    auto& local = offsets.local().local;
    local.algSize = 1;
    local.diffSize = stateCount;
    local.diffRoots = rootCount;
    local.jacSize = (stateCount + 1) * (stateCount + 1 + 2);
    prevTime = time;
}

void GovernorGast2A::dynObjectInitializeB(const IOdata& inputs,
                                          const IOdata& desired,
                                          IOdata& fields)
{
    if (inputs.size() < 2U || desired.empty() || !std::isfinite(desired[0]) ||
        !std::isfinite(inputs[govOmegaInLocation]) || inputs[govOmegaInLocation] <= 0.0 ||
        !std::isfinite(inputs[govpSetInLocation])) {
        throw InvalidParameterValue("GAST2A requires finite initial power and positive speed");
    }
    const auto* generator = dynamic_cast<const Generator*>(getParent());
    const double machineRating =
        generator == nullptr ? machineBasePower : generator->get("mbase", units::MVAR);
    if (!std::isfinite(machineRating) || machineRating <= 0.0) {
        throw InvalidParameterValue("GAST2A machine MVA base");
    }
    turbineToMachine = params.Trate > 0.0 ? params.Trate / machineRating : 1.0;
    const double speed = inputs[govOmegaInLocation];
    const double slip = speed - 1.0;
    const double torque = desired[0] / (turbineToMachine * speed);
    const double fuelFlow = (torque - params.Af2 + (params.Cf2 * slip)) / params.Bf2;
    const double fuelFeedback = (params.C / params.A) + params.Kf;
    const double fuelCommand = (fuelFeedback * fuelFlow) - params.K6;
    const double demand = fuelCommand / (params.K3 * speed);
    effectiveMaximum = params.maximum;
    if (!std::isfinite(demand) || demand < params.minimum - limitTolerance) {
        throw InvalidParameterValue("GAST2A initial fuel request below MIN or nonfinite");
    }
    if (demand > effectiveMaximum) {
        if (strictInitialLimitChecking && demand > effectiveMaximum + limitTolerance) {
            throw InvalidParameterValue("GAST2A initial fuel request above MAX");
        }
        logging::warning(this,
                         "GAST2A initial fuel request {} exceeds MAX {}; using {}",
                         demand,
                         effectiveMaximum,
                         demand);
        effectiveMaximum = demand;
    }
    Pset = inputs[govpSetInLocation] == kNullVal ? desired[0] : inputs[govpSetInLocation];
    speedReference = slip + (params.Z * demand / K);
    // Convert the host's machine-base power command to a speed-reference increment.
    // At nominal speed the droop mode then has unity steady-state command gain.
    commandGain = fuelFeedback / (turbineToMachine * params.K3 * params.Bf2 * K);
    const double exhaust = params.Tr - (params.Af1 * (1.0 - fuelFlow)) - (params.Bf1 * slip);
    const double measured = (params.K4 + params.K5) * exhaust;
    const double error = params.Tc - measured;
    double* states = m_state.data() + 1;
    std::fill_n(states, stateCount, 0.0);
    states[speedGovernor] = demand;
    states[valve] = fuelFlow;
    states[fuel] = fuelFlow;
    states[radiationShield] = params.K5 * exhaust;
    states[thermocouple] = measured;
    // Start at the upper output limit when cool. If already hot, set the PI
    // output to the dispatched fuel request including the proportional term.
    states[temperatureIntegral] =
        error > 0.0 ? effectiveMaximum : demand - (params.T5 * error / params.Tt);
    states[turbine] = fuelFlow;
    states[fuelControlDelay] = fuelCommand;
    states[combustionDelay] = fuelFlow;
    states[exhaustDelay] = fuelFlow;
    fields = {Pset, Pset};
    updateLocalEquations(inputs);
    if (!std::isfinite(m_state[0]) || std::abs(m_state[0] - desired[0]) > limitTolerance) {
        throw InvalidParameterValue("GAST2A could not initialize requested mechanical power");
    }
}

GovernorGast2A::Signal GovernorGast2A::delayOutput(const Signal& input,
                                                   const double states[],
                                                   index_t slot,
                                                   double seconds,
                                                   Evaluation& result)
{
    if (seconds == 0.0) {
        return input;
    }
    // Second-order Pade delay with x at unity DC gain and rate = seconds * dx/dt.
    const auto position = detail::state<stateCount>(states[slot], slot);
    const auto rate = detail::state<stateCount>(states[slot + 1], slot + 1);
    result.mRates[slot] = (1.0 / seconds) * rate;
    result.mRates[slot + 1] = (12.0 / seconds) * (input - position - (0.5 * rate));
    return input - rate;
}

bool GovernorGast2A::boundedSpeedLag() const
{
    return params.Z != 0 && params.X == 0.0;
}

GovernorGast2A::Signal GovernorGast2A::speedDrive(const IOdata& inputs) const
{
    const auto command = inputs[govpSetInLocation] == kNullVal ?
        constant<stateCount>(Pset) :
        input<stateCount>(inputs, govpSetInLocation);
    const auto slip = input<stateCount>(inputs, govOmegaInLocation) - constant<stateCount>(1.0);
    return K *
        (constant<stateCount>(speedReference) - slip +
         (commandGain * (command - constant<stateCount>(Pset))));
}

GovernorGast2A::Diagram GovernorGast2A::evaluate(const IOdata& inputs,
                                                 const double states[],
                                                 bool trackSpeedLimit) const
{
    Diagram diagram;
    auto& result = diagram.equations;
    const auto speed = input<stateCount>(inputs, govOmegaInLocation);
    const auto slip = speed - constant<stateCount>(1.0);
    const auto speedState = detail::state<stateCount>(states[speedGovernor], speedGovernor);
    auto speedRate = (1.0 / params.Y) * (speedDrive(inputs) - (params.Z * speedState));
    const auto speedRequest = speedState + (params.X * speedRate);
    diagram.speedOutput = clamp(speedRequest, params.minimum, effectiveMaximum);
    if (boundedSpeedLag()) {
        if ((speedState.value >= effectiveMaximum && speedRate.value > 0.0) ||
            (speedState.value <= params.minimum && speedRate.value < 0.0)) {
            speedRate = constant<stateCount>(0.0);
        }
    } else if (trackSpeedLimit && params.Z != 0 &&
               (speedRequest.value <= params.minimum || speedRequest.value >= effectiveMaximum)) {
        // Only the saturated lead-lag has a pole at 1/X. In the interior its pole is at 1/Y.
        speedRate = (1.0 / params.X) * (diagram.speedOutput - speedState);
    }
    result.mRates[speedGovernor] = speedRate;

    const auto fuelState = detail::state<stateCount>(states[fuel], fuel);
    const auto combustion = delayOutput(fuelState, states, combustionDelay, params.Ecr, result);
    const auto exhaustFlow = delayOutput(combustion, states, exhaustDelay, params.Etd, result);
    const auto exhaust = constant<stateCount>(params.Tr - params.Af1) + (params.Af1 * exhaustFlow) -
        (params.Bf1 * slip);
    const auto shield = detail::state<stateCount>(states[radiationShield], radiationShield);
    const auto measured = detail::state<stateCount>(states[thermocouple], thermocouple);
    result.mRates[radiationShield] = (1.0 / params.T3) * ((params.K5 * exhaust) - shield);
    result.mRates[thermocouple] = (1.0 / params.T4) * ((params.K4 * exhaust) + shield - measured);
    diagram.temperatureError = constant<stateCount>(params.Tc) - measured;
    const auto integral =
        detail::state<stateCount>(states[temperatureIntegral], temperatureIntegral);
    result.mRates[temperatureIntegral] = (1.0 / params.Tt) * diagram.temperatureError;
    const auto temperatureRequest = integral + ((params.T5 / params.Tt) * diagram.temperatureError);
    const auto selected = temperatureRequest.value < diagram.speedOutput.value ?
        temperatureRequest :
        diagram.speedOutput;
    const auto requestedFuel = delayOutput(
        params.K3 * multiplySignals(selected, speed), states, fuelControlDelay, params.T, result);
    const auto valvePosition = detail::state<stateCount>(states[valve], valve);
    const auto valveDrive =
        requestedFuel + constant<stateCount>(params.K6) - (params.Kf * fuelState);
    result.mRates[valve] =
        (1.0 / params.B) * ((params.A * valveDrive) - (params.C * valvePosition));
    result.mRates[fuel] = (1.0 / params.Tf) * (valvePosition - fuelState);

    auto turbineFlow = combustion;
    if (params.Tcd > 0.0) {
        turbineFlow = detail::state<stateCount>(states[turbine], turbine);
        result.mRates[turbine] = (1.0 / params.Tcd) * (combustion - turbineFlow);
    }
    const auto torque =
        constant<stateCount>(params.Af2) + (params.Bf2 * turbineFlow) - (params.Cf2 * slip);
    result.mOutput = turbineToMachine * multiplySignals(speed, torque);
    return diagram;
}

void GovernorGast2A::residual(const IOdata& inputs,
                              const StateData& data,
                              double residual[],
                              const SolverMode& mode)
{
    const auto loc = offsets.getLocations(data, residual, mode, this);
    const auto result = evaluate(inputs, loc.diffStateLoc).equations;
    if (hasAlgebraic(mode)) {
        loc.destLoc[0] = result.mOutput.value - loc.algStateLoc[0];
    }
    if (hasDifferential(mode)) {
        for (index_t index = 0; index < loc.diffSize; ++index) {
            loc.destDiffLoc[index] = result.mRates[index].value - loc.dstateLoc[index];
        }
    }
}

void GovernorGast2A::derivative(const IOdata& inputs,
                                const StateData& data,
                                double derivative[],
                                const SolverMode& mode)
{
    if (hasDifferential(mode)) {
        const auto loc = offsets.getLocations(data, derivative, mode, this);
        const auto result = evaluate(inputs, loc.diffStateLoc).equations;
        for (index_t index = 0; index < loc.diffSize; ++index) {
            loc.destDiffLoc[index] = result.mRates[index].value;
        }
    }
}

void GovernorGast2A::algebraicUpdate(const IOdata& inputs,
                                     const StateData& data,
                                     double update[],
                                     const SolverMode& mode,
                                     double /*alpha*/)
{
    if (hasAlgebraic(mode)) {
        const auto loc = offsets.getLocations(data, update, mode, this);
        loc.destLoc[0] = evaluate(inputs, loc.diffStateLoc).equations.mOutput.value;
    }
}

void GovernorGast2A::jacobianElements(const IOdata& inputs,
                                      const StateData& data,
                                      MatrixData<double>& matrix,
                                      const IOlocs& inputLocs,
                                      const SolverMode& mode)
{
    const auto loc = offsets.getLocations(data, mode, this);
    block_dynamics::writeJacobian(evaluate(inputs, loc.diffStateLoc).equations,
                                  1,
                                  loc.diffSize,
                                  loc,
                                  data.cj,
                                  matrix,
                                  inputLocs,
                                  mode);
}

void GovernorGast2A::rootTest(const IOdata& /*inputs*/,
                              const StateData& data,
                              double roots[],
                              const SolverMode& mode)
{
    const auto root = offsets.getRootOffset(mode);
    if (!hasDifferential(mode) || root == kNullLocation) {
        return;
    }
    const auto loc = offsets.getLocations(data, mode, this);
    roots[root + temperatureRoot] = params.Tc - loc.diffStateLoc[thermocouple];
    const double position = loc.diffStateLoc[speedGovernor];
    roots[root + minimumSpeedRoot] =
        boundedSpeedLag() ? position - params.minimum + limitTolerance : 1.0;
    roots[root + maximumSpeedRoot] =
        boundedSpeedLag() ? effectiveMaximum - position + limitTolerance : 1.0;
}

void GovernorGast2A::resetTemperatureController(double states[], double speedRequest) const
{
    const double error = params.Tc - states[thermocouple];
    states[temperatureIntegral] = speedRequest - (params.T5 * error / params.Tt);
}

void GovernorGast2A::updateLocalEquations(const IOdata& inputs)
{
    algebraicUpdate(inputs, emptyStateData, m_state.data(), cLocalSolverMode, 1.0);
    derivative(inputs, emptyStateData, m_dstate_dt.data(), cLocalSolverMode);
}

void GovernorGast2A::rootTrigger(CoreTime time,
                                 const IOdata& inputs,
                                 const std::vector<int>& mask,
                                 const SolverMode& mode)
{
    const auto root = offsets.getRootOffset(mode);
    if (!hasDifferential(mode) || root == kNullLocation) {
        return;
    }
    const bool temperatureCrossed = mask[root + temperatureRoot] < 0;
    const bool speedLimited = boundedSpeedLag() &&
        (mask[root + minimumSpeedRoot] < 0 || mask[root + maximumSpeedRoot] < 0);
    if (!temperatureCrossed && !speedLimited) {
        return;
    }
    double* states = m_state.data() + 1;
    if (speedLimited) {
        states[speedGovernor] = std::clamp(states[speedGovernor], params.minimum, effectiveMaximum);
    }
    if (temperatureCrossed) {
        resetTemperatureController(states, evaluate(inputs, states).speedOutput.value);
    }
    prevTime = time;
    updateLocalEquations(inputs);
    alert(this, JAC_COUNT_CHANGE);
}

void GovernorGast2A::timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*mode*/)
{
    const double interval = time - prevTime;
    if (interval < 0.0) {
        throw InvalidParameterValue("GAST2A timestep must advance time");
    }
    double maxStep = 0.05;
    // For 0 < X < Y the held-input droop output moves monotonically to its limit.
    // Integrate its free Y lag, then recover the stored state of the clipped X lag exactly.
    const bool shortLead = params.Z != 0 && params.X > 0.0 && params.X < params.Y;
    for (const double seconds : {params.Y,
                                 params.T,
                                 params.Ecr,
                                 params.Etd,
                                 params.B / std::max(1.0, params.C),
                                 params.Tf,
                                 params.T3,
                                 params.T4,
                                 params.Tcd}) {
        if (seconds > 0.0) {
            maxStep = std::min(maxStep, 0.2 * seconds);
        }
    }
    const auto steps = static_cast<std::size_t>(std::max(1.0, std::ceil(interval / maxStep)));
    const double step = interval / static_cast<double>(steps);
    double* states = m_state.data() + 1;
    const double initialSpeedState = states[speedGovernor];
    auto diagram = evaluate(inputs, states);
    for (std::size_t index = 0; index < steps; ++index) {
        const double previousError = diagram.temperatureError.value;
        detail::advance<stateCount>(
            states, stateCount, step, maxStep, [this, &inputs, shortLead](const double values[]) {
                return evaluate(inputs, values, !shortLead).equations;
            });
        if (boundedSpeedLag()) {
            states[speedGovernor] =
                std::clamp(states[speedGovernor], params.minimum, effectiveMaximum);
        }
        diagram = evaluate(inputs, states);
        if (previousError >= 0.0 && diagram.temperatureError.value < 0.0) {
            resetTemperatureController(states, diagram.speedOutput.value);
        }
    }
    if (shortLead) {
        const double drive = speedDrive(inputs).value;
        const double limit = std::clamp(drive, params.minimum, effectiveMaximum);
        if (limit != drive) {
            const double initialRequest =
                initialSpeedState + ((params.X / params.Y) * (drive - initialSpeedState));
            const double hitTime = (drive - limit) * (limit - initialRequest) > 0.0 ?
                params.Y * std::log1p((limit - initialRequest) / (drive - limit)) :
                0.0;
            if (hitTime < interval) {
                const double atLimit = initialSpeedState -
                    ((drive - initialSpeedState) * std::expm1(-hitTime / params.Y));
                states[speedGovernor] =
                    limit + ((atLimit - limit) * std::exp(-(interval - hitTime) / params.X));
            }
        }
    }
    prevTime = time;
    updateLocalEquations(inputs);
}
}  // namespace griddyn::governors
