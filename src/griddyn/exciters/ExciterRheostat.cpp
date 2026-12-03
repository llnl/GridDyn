/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ExciterRheostat.h"

#include "ExciterEXDC4.h"
#include "ExciterIEEET4.h"
#include "ExciterIEEEX4.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace griddyn::exciters {
namespace {
    constexpr index_t fieldState = 0;
    constexpr index_t rheostatState = 1;
    constexpr index_t voltageState = 2;
    constexpr double contactMargin = 1e-7;
}  // namespace

ExciterRheostat::ExciterRheostat(const std::string& name): detail::ExciterBlockDynamics<3>(name)
{
    // Three state-limit roots and two roots for each contact threshold.
    offsets.local().local.algRoots = 7;
}
ExciterIEEET4::ExciterIEEET4(const std::string& name): ExciterRheostat(name) {}
ExciterIEEEX4::ExciterIEEEX4(const std::string& name): ExciterRheostat(name) {}
ExciterEXDC4::ExciterEXDC4(const std::string& name): ExciterIEEET4(name)
{
    set("spdmlt", 1.0);
}

const ModelDescription& ExciterRheostat::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterRheostat>(
        "ExciterRheostat",
        &Exciter::getModelDescription(),
        {parameter({"trh"}, &ExciterRheostat::mTrh, units::second, "Rheostat travel time"),
         parameter({"kv"}, &ExciterRheostat::mKv, units::one, "Fast raise/lower contact threshold"),
         parameter({"te"}, &ExciterRheostat::mTe, units::second, "Field time constant"),
         parameter({"ke"},
                   &ExciterRheostat::make,
                   units::one,
                   "Field resistance; zero selects initialization calculation"),
         parameter({"e1"}, &ExciterRheostat::mE1, units::one, "First saturation voltage"),
         parameter({"se1"}, &ExciterRheostat::mSe1, units::one, "First saturation factor"),
         parameter({"e2"}, &ExciterRheostat::mE2, units::one, "Second saturation voltage"),
         parameter({"se2"}, &ExciterRheostat::mSe2, units::one, "Second saturation factor"),
         flag({"spdmlt"},
              &ExciterRheostat::mSpeedMultiplier,
              "Multiply field output by rotor speed"),
         state({"uf"}, units::one, 1, "Field voltage before speed scaling"),
         state({"vrh"}, units::one, 2, "Retained rheostat output"),
         state({"vmeas"}, units::one, 3, "Voltage transducer state"),
         localState("ke_effective",
                    &ExciterRheostat::mEffectiveKe,
                    "Initialized field resistance",
                    units::one),
         localState("vrmax_effective",
                    &ExciterRheostat::mEffectiveMaximum,
                    "Initialized regulator ceiling",
                    units::one),
         localState("vrmin_effective",
                    &ExciterRheostat::mEffectiveMinimum,
                    "Initialized regulator floor",
                    units::one)});
    return description;
}
const ModelDescription& ExciterIEEET4::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterIEEET4>(
        "ExciterIEEET4",
        &ExciterRheostat::getModelDescription(),
        {parameter({"kr"}, &ExciterIEEET4::mKr, units::one, "Voltage-error rheostat deadband")});
    return description;
}
const ModelDescription& ExciterIEEEX4::getModelDescription() const
{
    static const auto description =
        ModelDescription::define<ExciterIEEEX4>("ExciterIEEEX4",
                                                &ExciterRheostat::getModelDescription(),
                                                {parameter({"tr"},
                                                           &ExciterIEEEX4::mTr,
                                                           units::second,
                                                           "Terminal-voltage transducer time")});
    return description;
}
const ModelDescription& ExciterEXDC4::getModelDescription() const
{
    static const auto description =
        ModelDescription::define<ExciterEXDC4>("ExciterEXDC4",
                                               &ExciterIEEET4::getModelDescription(),
                                               {});
    return description;
}

void ExciterRheostat::copyParametersTo(ExciterRheostat& target) const
{
    target.mKr = mKr;
    target.mTr = mTr;
    target.mTrh = mTrh;
    target.mKv = mKv;
    target.mTe = mTe;
    target.make = make;
    target.mE1 = mE1;
    target.mSe1 = mSe1;
    target.mE2 = mE2;
    target.mSe2 = mSe2;
    target.mSpeedMultiplier = mSpeedMultiplier;
    target.mSaturation = mSaturation;
}
CoreObject* ExciterIEEET4::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterIEEET4, Exciter>(this, object);
    if (result != nullptr) {
        copyParametersTo(*result);
    }
    return result == nullptr ? object : result;
}
CoreObject* ExciterIEEEX4::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterIEEEX4, Exciter>(this, object);
    if (result != nullptr) {
        copyParametersTo(*result);
    }
    return result == nullptr ? object : result;
}
CoreObject* ExciterEXDC4::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterEXDC4, Exciter>(this, object);
    if (result != nullptr) {
        copyParametersTo(*result);
    }
    return result == nullptr ? object : result;
}
void ExciterRheostat::set(std::string_view parameter, double value, units::unit unit)
{
    if (parameter == "spdmlt" && value != 0.0 && value != 1.0) {
        throw InvalidParameterValue("rheostat exciter speed multiplier must be 0 or 1");
    }
    Exciter::set(parameter, value, unit);
}
double ExciterRheostat::get(std::string_view parameter, units::unit unit) const
{
    if (parameter == "ke_effective") {
        return units::convert(mEffectiveKe, units::one, unit, systemBasePower);
    }
    if (parameter == "vrmax_effective") {
        return units::convert(mEffectiveMaximum, units::one, unit, systemBasePower);
    }
    if (parameter == "vrmin_effective") {
        return units::convert(mEffectiveMinimum, units::one, unit, systemBasePower);
    }
    return Exciter::get(parameter, unit);
}

void ExciterRheostat::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    mFastRegion = 0;
    mDeadbandRegion = 0;
    for (const double value :
         {Vref, Vrmax, Vrmin, mKr, mTr, mTrh, mKv, mTe, make, mE1, mSe1, mE2, mSe2}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("rheostat exciter nonfinite parameter");
        }
    }
    if (mKr < 0.0 || mTr < 0.0 || mTrh <= 0.0 || mKv <= 0.0 || mTe <= 0.0 ||
        (Vrmax != 0.0 && Vrmin > Vrmax) || mSe1 < 0.0 || mSe2 < 0.0) {
        throw InvalidParameterValue("rheostat exciter time constants, limits, or saturation");
    }
    mSaturation.setType(utilities::Saturation::SaturationType::NONE);
    if (mSe2 > 0.0) {
        if (mE1 < 0.0 || mE2 <= mE1 || mE2 * mSe2 <= mE1 * mSe1) {
            throw InvalidParameterValue(
                "rheostat exciter saturation points must define an increasing curve");
        }
        mSaturation.setType(utilities::Saturation::SaturationType::CUTOFF_QUADRATIC);
        mSaturation.setParam(mE1, mE1 * mSe1, mE2, mE2 * mSe2);
    }
    mEffectiveKe = make;
    resetEffectiveLimits();
}

void ExciterRheostat::resetEffectiveLimits()
{
    mEffectiveMaximum = Vrmax;
    mEffectiveMinimum = Vrmin;
    if (Vrmax == 0.0) {
        if (mE2 <= 0.0) {
            throw InvalidParameterValue("automatic rheostat ceiling requires positive E2");
        }
        mEffectiveMaximum = mSaturation(mE2) + (std::max(0.0, make) * mE2);
        mEffectiveMinimum = -mEffectiveMaximum;
    }
    if (!std::isfinite(mEffectiveMaximum) || mEffectiveMaximum <= mEffectiveMinimum) {
        throw InvalidParameterValue("rheostat exciter requires a nonempty regulator range");
    }
}

ExciterRheostat::Signal ExciterRheostat::voltageError(const IOdata& inputs,
                                                      const double states[]) const
{
    const auto measured = filteredVoltage() && mTr > 0.0 ?
        detail::stateSignal<3>(states[voltageState], voltageState) :
        detail::inputSignal<3>(inputs, exciterVoltageInLocation);
    auto reference = detail::addSignals(detail::constantSignal<3>(Vref + vBias - 1.0),
                                        detail::inputSignal<3>(inputs, exciterVsetInLocation));
    reference = detail::addSignals(reference, detail::inputSignal<3>(inputs, exciterVssInLocation));
    reference =
        detail::addSignals(reference, detail::inputSignal<3>(inputs, exciterVuelInLocation));
    reference =
        detail::subtractSignals(reference, detail::inputSignal<3>(inputs, exciterVoelInLocation));
    return detail::subtractSignals(reference, measured);
}
ExciterRheostat::Signal ExciterRheostat::fieldFeedback(const Signal& field) const
{
    const auto saturation = mSaturation.evaluate(field.value);
    return detail::applyFunction(field,
                                 (mEffectiveKe * field.value) + saturation.value,
                                 mEffectiveKe + saturation.derivative);
}
int ExciterRheostat::region(double error, double threshold)
{
    if (error >= threshold) {
        return 1;
    }
    if (error <= -threshold) {
        return -1;
    }
    return 0;
}

ExciterRheostat::Evaluation ExciterRheostat::evaluateBlocks(const IOdata& inputs,
                                                            const double states[]) const
{
    Evaluation result;
    const auto field = detail::stateSignal<3>(states[fieldState], fieldState);
    const auto rheostat =
        detail::boundedSignal(detail::stateSignal<3>(states[rheostatState], rheostatState),
                              mEffectiveMinimum,
                              mEffectiveMaximum);
    const auto error = voltageError(inputs, states);
    result.mLower[rheostatState] = detail::constantSignal<3>(mEffectiveMinimum);
    result.mUpper[rheostatState] = detail::constantSignal<3>(mEffectiveMaximum);
    if (filteredVoltage()) {
        result.mRates[rheostatState] =
            detail::scaleSignal(detail::boundedSignal(error, -mKv, mKv),
                                (mEffectiveMaximum - mEffectiveMinimum) / (mKv * mTrh));
    } else if (mKr == 0.0) {
        result.mRates[rheostatState] = detail::scaleSignal(error, 1.0 / mTrh);
    } else {
        result.mRates[rheostatState] =
            detail::constantSignal<3>(static_cast<double>(region(error.value, mKr)) / mTrh);
    }
    auto regulator = rheostat;
    const int fast = region(error.value, mKv);
    if (fast > 0) {
        regulator = detail::constantSignal<3>(mEffectiveMaximum);
    }
    if (fast < 0) {
        regulator = detail::constantSignal<3>(mEffectiveMinimum);
    }
    result.mRates[fieldState] =
        detail::scaleSignal(detail::subtractSignals(regulator, fieldFeedback(field)), 1.0 / mTe);
    if (filteredVoltage() && mTr > 0.0) {
        result.mRates[voltageState] = detail::scaleSignal(
            detail::subtractSignals(detail::inputSignal<3>(inputs, exciterVoltageInLocation),
                                    detail::stateSignal<3>(states[voltageState], voltageState)),
            1.0 / mTr);
    }
    result.mOutput = mSpeedMultiplier ?
        detail::multiplySignals(field, detail::inputSignal<3>(inputs, exciterOmegaInLocation)) :
        field;
    return result;
}

void ExciterRheostat::dynObjectInitializeB(const IOdata& inputs,
                                           const IOdata& desiredOutput,
                                           IOdata& fieldSet)
{
    validateInputs(inputs);
    if (desiredOutput.empty() || !std::isfinite(desiredOutput[0]) ||
        std::abs(desiredOutput[0]) > 1e20) {
        throw InvalidParameterValue("rheostat exciter initial field voltage");
    }
    const double speed = mSpeedMultiplier ? inputs[exciterOmegaInLocation] : 1.0;
    if (!std::isfinite(speed) || speed <= 0.0 || speed > 1e20) {
        throw InvalidParameterValue("rheostat exciter initial rotor speed");
    }
    const double field = desiredOutput[0] / speed;
    resetEffectiveLimits();
    mEffectiveKe = make;
    if (make == 0.0) {
        if (field <= 0.0) {
            throw InvalidParameterValue("automatic rheostat KE requires positive initial field");
        }
        mEffectiveKe = ((mEffectiveMaximum / 10.0) - mSaturation(field)) / field;
    }
    const double regulator = fieldFeedback(detail::constantSignal<3>(field)).value;
    if (!std::isfinite(field) || !std::isfinite(mEffectiveKe) || !std::isfinite(regulator) ||
        !std::isfinite(mEffectiveMaximum) || mEffectiveMaximum <= mEffectiveMinimum) {
        throw InvalidParameterValue("rheostat exciter automatic initialization is invalid");
    }
    if (regulator < mEffectiveMinimum - 1e-8 ||
        !adjustInitialUpperLimit(regulator,
                                 mEffectiveMaximum,
                                 "Rheostat initial regulator output")) {
        throw InvalidParameterValue("rheostat exciter initial regulator violates limits");
    }
    std::fill(m_state.begin(), m_state.end(), 0.0);
    m_state[fieldState + 1] = field;
    m_state[rheostatState + 1] = regulator;
    m_state[voltageState + 1] = inputs[exciterVoltageInLocation];
    vBias = inputs[exciterVoltageInLocation] - Vref - (inputs[exciterVsetInLocation] - 1.0) -
        inputs[exciterVssInLocation] - inputs[exciterVuelInLocation] +
        inputs[exciterVoelInLocation];
    finishInitialization(inputs, fieldSet);
}

void ExciterRheostat::contactRoots(double error,
                                   double threshold,
                                   int contactRegion,
                                   double roots[])
{
    roots[0] = contactRegion < 0 ?
        1.0 :
        (contactRegion > 0 ? error - threshold : threshold - error) + contactMargin;
    roots[1] = contactRegion > 0 ?
        1.0 :
        (contactRegion < 0 ? -error - threshold : threshold + error) + contactMargin;
}
void ExciterRheostat::rootTest(const IOdata& inputs,
                               const StateData& data,
                               double roots[],
                               const SolverMode& mode)
{
    detail::ExciterBlockDynamics<3>::rootTest(inputs, data, roots, mode);
    const auto root = offsets.getRootOffset(mode);
    if (root == kNullLocation) {
        return;
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const double error = voltageError(inputs, loc.diffStateLoc).value;
    contactRoots(error, mKv, mFastRegion, roots + root + 3);
    if (!filteredVoltage() && mKr > 0.0) {
        contactRoots(error, mKr, mDeadbandRegion, roots + root + 5);
    } else {
        roots[root + 5] = roots[root + 6] = 1.0;
    }
}
void ExciterRheostat::rootTrigger(CoreTime time,
                                  const IOdata& inputs,
                                  const std::vector<int>& mask,
                                  const SolverMode& mode)
{
    detail::ExciterBlockDynamics<3>::rootTrigger(time, inputs, mask, mode);
    const auto root = offsets.getRootOffset(mode);
    if (root == kNullLocation) {
        return;
    }
    bool changed = false;
    for (index_t index = 3; index < 7; ++index) {
        changed = changed || mask[root + index] != 0;
    }
    if (changed) {
        const double error = voltageError(inputs, m_state.data() + 1).value;
        mFastRegion = region(error, mKv);
        mDeadbandRegion = region(error, mKr);
        alert(this, JAC_COUNT_CHANGE);
    }
}
ChangeCode ExciterRheostat::rootCheck(const IOdata& inputs,
                                      const StateData& data,
                                      const SolverMode& mode,
                                      CheckLevel level)
{
    auto changed = detail::ExciterBlockDynamics<3>::rootCheck(inputs, data, mode, level);
    const auto loc = offsets.getLocations(data, mode, this);
    const double error = voltageError(inputs, loc.diffStateLoc).value;
    const int fast = region(error, mKv);
    const int deadband = !filteredVoltage() && mKr > 0.0 ? region(error, mKr) : 0;
    if (fast != mFastRegion || deadband != mDeadbandRegion) {
        mFastRegion = fast;
        mDeadbandRegion = deadband;
        alert(this, JAC_COUNT_CHANGE);
        changed = ChangeCode::JACOBIAN_CHANGE;
    }
    return changed;
}
double ExciterRheostat::explicitStepLimit() const
{
    return stepLimit({mTe, mTrh, filteredVoltage() ? mTr : 0.0});
}
bool ExciterRheostat::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}
bool ExciterRheostat::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING;
}
ExciterFeedbackData ExciterRheostat::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                        const IOdata& /*inputs*/,
                                                        const StateData& /*data*/,
                                                        const SolverMode& /*mode*/) const
{
    return providesLimiterFeedback(signal) ?
        ExciterFeedbackData{.value = 0.0, .stateDerivatives = {}, .inputDerivatives = {}} :
        ExciterFeedbackData{};
}
}  // namespace griddyn::exciters
