/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ExciterIEEET5.h"

#include "ExciterIEET5A.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace griddyn::exciters {
namespace {
    constexpr index_t fieldState = 0;
    constexpr index_t regulatorState = 1;
    constexpr double contactMargin = 1e-7;
}  // namespace

ExciterIEEET5::ExciterIEEET5(const std::string& name): detail::ExciterBlockDynamics<2>(name)
{
    offsets.local().local.algRoots = 4;
}
ExciterIEET5A::ExciterIEET5A(const std::string& name): ExciterIEEET5(name)
{
    Ka = 0.332;
}

const ModelDescription& ExciterIEEET5::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterIEEET5>(
        "ExciterIEEET5",
        &Exciter::getModelDescription(),
        {parameter({"trh"}, &ExciterIEEET5::mTrh, units::second, "Rheostat time constant"),
         parameter({"kv"}, &ExciterIEEET5::mKv, units::one, "Fast-contact voltage threshold"),
         parameter({"te"}, &ExciterIEEET5::mTe, units::second, "Field time constant"),
         parameter(
             {"ke"}, &ExciterIEEET5::make, units::one, "Field resistance; zero initializes it"),
         parameter({"e1"}, &ExciterIEEET5::mE1, units::one, "First saturation voltage"),
         parameter({"se1"}, &ExciterIEEET5::mSe1, units::one, "First saturation factor"),
         parameter({"e2"}, &ExciterIEEET5::mE2, units::one, "Second saturation voltage"),
         parameter({"se2"}, &ExciterIEEET5::mSe2, units::one, "Second saturation factor"),
         state({"uf"}, units::one, 1, "Field voltage before output limits"),
         state({"vrh"}, units::one, 2, "Retained control-element output"),
         localState("ke_effective", &ExciterIEEET5::mEffectiveKe, "Initialized KE", units::one),
         localState("vrmax_effective",
                    &ExciterIEEET5::mEffectiveMaximum,
                    "Initialized regulator ceiling",
                    units::one),
         localState("vrmin_effective",
                    &ExciterIEEET5::mEffectiveMinimum,
                    "Initialized regulator floor",
                    units::one),
         localState("contact_voltage",
                    &ExciterIEEET5::mContactVoltage,
                    "Initial sensing voltage used by IEET5A contacts",
                    units::one)});
    return description;
}
const ModelDescription& ExciterIEET5A::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterIEET5A>(
        "ExciterIEET5A",
        &ExciterIEEET5::getModelDescription(),
        {parameter({"efdmax"}, &ExciterIEET5A::mEfdmax, units::one, "Field-output ceiling"),
         parameter({"efdmin"}, &ExciterIEET5A::mEfdmin, units::one, "Field-output floor")});
    return description;
}
void ExciterIEEET5::copyParametersTo(ExciterIEEET5& target) const
{
    target.mTrh = mTrh;
    target.mKv = mKv;
    target.mTe = mTe;
    target.make = make;
    target.mE1 = mE1;
    target.mSe1 = mSe1;
    target.mE2 = mE2;
    target.mSe2 = mSe2;
    target.mEfdmin = mEfdmin;
    target.mEfdmax = mEfdmax;
    target.mSaturation = mSaturation;
}
CoreObject* ExciterIEEET5::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterIEEET5, Exciter>(this, object);
    if (result != nullptr) {
        copyParametersTo(*result);
    }
    return result == nullptr ? object : result;
}
CoreObject* ExciterIEET5A::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterIEET5A, Exciter>(this, object);
    if (result != nullptr) {
        copyParametersTo(*result);
    }
    return result == nullptr ? object : result;
}
void ExciterIEEET5::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    mFastRegion = 0;
    for (const double value :
         {Vref, Ka, Vrmax, Vrmin, mTrh, mKv, mTe, make, mE1, mSe1, mE2, mSe2, mEfdmax, mEfdmin}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("Type 5 exciter nonfinite parameter");
        }
    }
    if (mTrh < 0.0 || (!lagRegulator() && mTrh == 0.0) || mKv <= 0.0 || mTe <= 0.0 ||
        (lagRegulator() && (Ka <= 0.0 || mEfdmax < mEfdmin)) || (Vrmax != 0.0 && Vrmin > Vrmax) ||
        mSe1 < 0.0 || mSe2 < 0.0) {
        throw InvalidParameterValue("Type 5 exciter gains, time constants, or limits");
    }
    mSaturation.setType(utilities::Saturation::SaturationType::NONE);
    if (mSe2 > 0.0) {
        if (mE1 < 0.0 || mE2 <= mE1 || mE2 * mSe2 <= mE1 * mSe1) {
            throw InvalidParameterValue(
                "Type 5 exciter saturation must define an increasing curve");
        }
        mSaturation.setType(utilities::Saturation::SaturationType::CUTOFF_QUADRATIC);
        mSaturation.setParam(mE1, mE1 * mSe1, mE2, mE2 * mSe2);
    }
    mEffectiveKe = make;
    resetEffectiveLimits();
}
double ExciterIEEET5::get(std::string_view parameter, units::unit unit) const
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
void ExciterIEEET5::resetEffectiveLimits()
{
    mEffectiveMaximum = Vrmax;
    mEffectiveMinimum = Vrmin;
    // Use GridDyn's established PSS/E DC-exciter automatic initialization convention.
    if (Vrmax == 0.0) {
        if (mE2 <= 0.0) {
            throw InvalidParameterValue("Type 5 automatic ceiling requires positive E2");
        }
        mEffectiveMaximum = mSaturation(mE2) + (std::max(0.0, make) * mE2);
        mEffectiveMinimum = -mEffectiveMaximum;
    }
    if (!std::isfinite(mEffectiveMaximum) || mEffectiveMaximum <= mEffectiveMinimum) {
        throw InvalidParameterValue("Type 5 exciter regulator range is empty");
    }
}
ExciterIEEET5::Signal ExciterIEEET5::voltageError(const IOdata& inputs) const
{
    auto reference = detail::addSignals(detail::constantSignal<2>(Vref + vBias - 1.0),
                                        detail::inputSignal<2>(inputs, exciterVsetInLocation));
    reference = detail::addSignals(reference, detail::inputSignal<2>(inputs, exciterVssInLocation));
    reference =
        detail::addSignals(reference, detail::inputSignal<2>(inputs, exciterVuelInLocation));
    reference =
        detail::subtractSignals(reference, detail::inputSignal<2>(inputs, exciterVoelInLocation));
    return detail::subtractSignals(reference,
                                   detail::inputSignal<2>(inputs, exciterVoltageInLocation));
}
double ExciterIEEET5::contactError(const IOdata& inputs) const
{
    return lagRegulator() ? mContactVoltage - inputs[exciterVoltageInLocation] :
                            voltageError(inputs).value;
}
int ExciterIEEET5::contactRegion(double error) const
{
    if (error >= mKv) {
        return 1;
    }
    return error <= -mKv ? -1 : 0;
}
ExciterIEEET5::Signal ExciterIEEET5::fieldFeedback(const Signal& field) const
{
    const auto saturation = mSaturation.evaluate(field.value);
    return detail::applyFunction(field,
                                 (mEffectiveKe * field.value) + saturation.value,
                                 mEffectiveKe + saturation.derivative);
}
ExciterIEEET5::Evaluation ExciterIEEET5::evaluateBlocks(const IOdata& inputs,
                                                        const double states[]) const
{
    Evaluation result;
    const auto field = detail::stateSignal<2>(states[fieldState], fieldState);
    const auto regulator =
        detail::boundedSignal(detail::stateSignal<2>(states[regulatorState], regulatorState),
                              mEffectiveMinimum,
                              mEffectiveMaximum);
    const auto error = voltageError(inputs);
    result.mLower[regulatorState] = detail::constantSignal<2>(mEffectiveMinimum);
    result.mUpper[regulatorState] = detail::constantSignal<2>(mEffectiveMaximum);
    if (lagRegulator()) {
        // PSS/E's TRH=0 branch is KA/s, rather than a zero-time lag.
        result.mRates[regulatorState] = mTrh == 0.0 ?
            detail::scaleSignal(error, Ka) :
            detail::scaleSignal(detail::subtractSignals(detail::scaleSignal(error, Ka), regulator),
                                1.0 / mTrh);
    } else {
        result.mRates[regulatorState] = detail::scaleSignal(error, 1.0 / mTrh);
    }
    const int fast = contactRegion(contactError(inputs));
    const auto selected = fast == 0 ?
        regulator :
        detail::constantSignal<2>(fast > 0 ? mEffectiveMaximum : mEffectiveMinimum);
    result.mRates[fieldState] =
        detail::scaleSignal(detail::subtractSignals(selected, fieldFeedback(field)), 1.0 / mTe);
    // IEET5A limits the output after the field block; its internal field can wind up.
    result.mOutput = lagRegulator() ? detail::boundedSignal(field, mEfdmin, mEfdmax) : field;
    return result;
}
void ExciterIEEET5::dynObjectInitializeB(const IOdata& inputs,
                                         const IOdata& desiredOutput,
                                         IOdata& fieldSet)
{
    validateInputs(inputs);
    if (desiredOutput.empty() || !std::isfinite(desiredOutput[0]) ||
        std::abs(desiredOutput[0]) > 1e20) {
        throw InvalidParameterValue("Type 5 initial field voltage");
    }
    const double field = desiredOutput[0];
    if (lagRegulator() &&
        (field < mEfdmin - 1e-8 ||
         !adjustInitialUpperLimit(field, mEfdmax, "IEET5A initial field output"))) {
        throw InvalidParameterValue("IEET5A initial field violates limits");
    }
    resetEffectiveLimits();
    mEffectiveKe = make;
    if (make == 0.0) {
        if (field <= 0.0) {
            throw InvalidParameterValue("Type 5 automatic KE requires positive initial field");
        }
        mEffectiveKe = ((mEffectiveMaximum / 10.0) - mSaturation(field)) / field;
    }
    const double regulator = fieldFeedback(detail::constantSignal<2>(field)).value;
    if (!std::isfinite(regulator) || !std::isfinite(mEffectiveKe) ||
        regulator < mEffectiveMinimum - 1e-8 ||
        !adjustInitialUpperLimit(regulator, mEffectiveMaximum, "Type 5 initial regulator")) {
        throw InvalidParameterValue("Type 5 initial regulator violates limits");
    }
    m_state[1] = field;
    m_state[2] = regulator;
    mContactVoltage = inputs[exciterVoltageInLocation];
    const double error = lagRegulator() && mTrh > 0.0 ? regulator / Ka : 0.0;
    vBias = error + inputs[exciterVoltageInLocation] - Vref -
        (inputs[exciterVsetInLocation] - 1.0) - inputs[exciterVssInLocation] -
        inputs[exciterVuelInLocation] + inputs[exciterVoelInLocation];
    finishInitialization(inputs, fieldSet);
}
void ExciterIEEET5::rootTest(const IOdata& inputs,
                             const StateData& data,
                             double roots[],
                             const SolverMode& mode)
{
    detail::ExciterBlockDynamics<2>::rootTest(inputs, data, roots, mode);
    const auto root = offsets.getRootOffset(mode);
    if (root == kNullLocation) {
        return;
    }
    const double error = contactError(inputs);
    roots[root + 2] =
        mFastRegion < 0 ? 1.0 : (mFastRegion > 0 ? error - mKv : mKv - error) + contactMargin;
    roots[root + 3] =
        mFastRegion > 0 ? 1.0 : (mFastRegion < 0 ? -error - mKv : mKv + error) + contactMargin;
}
void ExciterIEEET5::rootTrigger(CoreTime time,
                                const IOdata& inputs,
                                const std::vector<int>& mask,
                                const SolverMode& mode)
{
    detail::ExciterBlockDynamics<2>::rootTrigger(time, inputs, mask, mode);
    const auto root = offsets.getRootOffset(mode);
    if (root != kNullLocation && (mask[root + 2] != 0 || mask[root + 3] != 0)) {
        mFastRegion = contactRegion(contactError(inputs));
        alert(this, JAC_COUNT_CHANGE);
    }
}
ChangeCode ExciterIEEET5::rootCheck(const IOdata& inputs,
                                    const StateData& data,
                                    const SolverMode& mode,
                                    CheckLevel level)
{
    auto changed = detail::ExciterBlockDynamics<2>::rootCheck(inputs, data, mode, level);
    const int fast = contactRegion(contactError(inputs));
    if (fast != mFastRegion) {
        mFastRegion = fast;
        alert(this, JAC_COUNT_CHANGE);
        changed = ChangeCode::JACOBIAN_CHANGE;
    }
    return changed;
}
double ExciterIEEET5::explicitStepLimit() const
{
    return stepLimit({mTe, mTrh});
}
bool ExciterIEEET5::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}
bool ExciterIEEET5::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING;
}
ExciterFeedbackData ExciterIEEET5::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                      const IOdata& /*inputs*/,
                                                      const StateData& /*data*/,
                                                      const SolverMode& /*mode*/) const
{
    return providesLimiterFeedback(signal) ?
        ExciterFeedbackData{.value = 0.0, .stateDerivatives = {}, .inputDerivatives = {}} :
        ExciterFeedbackData{};
}
}  // namespace griddyn::exciters
