/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ExciterST5B.h"

#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace griddyn::exciters {
namespace {
    constexpr index_t voltageState = 0;
    constexpr index_t fieldState = 7;
    constexpr double selectorMargin = 1e-7;
}  // namespace

ExciterST5B::ExciterST5B(const std::string& name): detail::ExciterBlockDynamics<8>(name)
{
    Vrmax = 10.0;
    Vrmin = -10.0;
    offsets.local().local.algRoots = 10;
}

const ModelDescription& ExciterST5B::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterST5B>(
        "ExciterST5B",
        &Exciter::getModelDescription(),
        {parameter({"tr"}, &ExciterST5B::mTr, units::second, "Sensed-voltage filter"),
         parameter({"tc1"}, &ExciterST5B::mTc1, units::second, "First voltage-path lead"),
         parameter({"tb1"}, &ExciterST5B::mTb1, units::second, "First voltage-path lag"),
         parameter({"tc2"}, &ExciterST5B::mTc2, units::second, "Second voltage-path lead"),
         parameter({"tb2"}, &ExciterST5B::mTb2, units::second, "Second voltage-path lag"),
         parameter({"kr"}, &ExciterST5B::mKr, units::one, "Regulator gain"),
         parameter({"t1"}, &ExciterST5B::mT1, units::second, "Thyristor firing-control lag"),
         parameter({"kc"}, &ExciterST5B::mKc, units::one, "Rectifier regulation factor"),
         parameter({"tuc1"}, &ExciterST5B::mTuc1, units::second, "First UEL-path lead"),
         parameter({"tub1"}, &ExciterST5B::mTub1, units::second, "First UEL-path lag"),
         parameter({"tuc2"}, &ExciterST5B::mTuc2, units::second, "Second UEL-path lead"),
         parameter({"tub2"}, &ExciterST5B::mTub2, units::second, "Second UEL-path lag"),
         parameter({"toc1"}, &ExciterST5B::mToc1, units::second, "First OEL-path lead"),
         parameter({"tob1"}, &ExciterST5B::mTob1, units::second, "First OEL-path lag"),
         parameter({"toc2"}, &ExciterST5B::mToc2, units::second, "Second OEL-path lead"),
         parameter({"tob2"}, &ExciterST5B::mTob2, units::second, "Second OEL-path lag"),
         flag({"absolute_limiter_inputs"},
              &ExciterST5B::mAbsoluteLimiterInputs,
              "Use absolute UEL/OEL error thresholds instead of GridDyn limiter actions"),
         state({"vmeas"}, units::one, 1, "Sensed-voltage filter"),
         state({"voltage_filter1"}, units::one, 2, "First voltage-path filter"),
         state({"voltage_filter2"}, units::one, 3, "Second voltage-path filter"),
         state({"uel_filter1"}, units::one, 4, "First UEL-path filter"),
         state({"uel_filter2"}, units::one, 5, "Second UEL-path filter"),
         state({"oel_filter1"}, units::one, 6, "First OEL-path filter"),
         state({"oel_filter2"}, units::one, 7, "Second OEL-path filter"),
         state({"firing_control"}, units::one, 8, "Retained firing-control state")});
    return description;
}

CoreObject* ExciterST5B::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterST5B, Exciter>(this, object);
    if (result == nullptr) {
        return object;
    }
    result->mTr = mTr;
    result->mTc1 = mTc1;
    result->mTb1 = mTb1;
    result->mTc2 = mTc2;
    result->mTb2 = mTb2;
    result->mKr = mKr;
    result->mT1 = mT1;
    result->mKc = mKc;
    result->mTuc1 = mTuc1;
    result->mTub1 = mTub1;
    result->mTuc2 = mTuc2;
    result->mTub2 = mTub2;
    result->mToc1 = mToc1;
    result->mTob1 = mTob1;
    result->mToc2 = mToc2;
    result->mTob2 = mTob2;
    result->mAbsoluteLimiterInputs = mAbsoluteLimiterInputs;
    result->mUrst5t = mUrst5t;
    return result;
}

void ExciterST5B::set(std::string_view parameter, double value, units::unit unit)
{
    if (parameter == "absolute_limiter_inputs" && value != 0.0 && value != 1.0) {
        throw InvalidParameterValue("ST5B limiter-input selector must be 0 or 1");
    }
    Exciter::set(parameter, value, unit);
}

void ExciterST5B::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    mUnderActive = mOverActive = false;
    for (const double value : {Vref,
                               Vrmax,
                               Vrmin,
                               mKr,
                               mKc,
                               mT1,
                               mTr,
                               mTc1,
                               mTb1,
                               mTc2,
                               mTb2,
                               mTuc1,
                               mTub1,
                               mTuc2,
                               mTub2,
                               mToc1,
                               mTob1,
                               mToc2,
                               mTob2}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("ST5B nonfinite parameter");
        }
    }
    if (mKr <= 0.0 || mKc < 0.0 || mT1 < 0.0 || mTr < 0.0 || Vrmin >= Vrmax) {
        throw InvalidParameterValue("ST5B gains, time constants, or regulator limits");
    }
    const std::array leads{mTc1, mTc2, mTuc1, mTuc2, mToc1, mToc2};
    const std::array lags{mTb1, mTb2, mTub1, mTub2, mTob1, mTob2};
    for (std::size_t index = 0; index < leads.size(); ++index) {
        if (leads[index] < 0.0 || lags[index] < 0.0 ||
            (lags[index] == 0.0 && leads[index] != 0.0)) {
            throw InvalidParameterValue("ST5B lead-lag time constants");
        }
    }
}

ExciterST5B::Signal ExciterST5B::terminalVoltage(const IOdata& inputs)
{
    const auto direct = detail::inputSignal<8>(inputs, exciterVdInLocation);
    const auto quadrature = detail::inputSignal<8>(inputs, exciterVqInLocation);
    return detail::sqrtSignal(detail::addSignals(detail::multiplySignals(direct, direct),
                                                 detail::multiplySignals(quadrature, quadrature)));
}
ExciterST5B::InputSignals ExciterST5B::inputSignals(const IOdata& inputs,
                                                    const double states[]) const
{
    InputSignals result;
    result.mMeasured = mTr > 0.0 ? detail::stateSignal<8>(states[voltageState], voltageState) :
                                   detail::inputSignal<8>(inputs, exciterVoltageInLocation);
    const auto reference =
        detail::addSignals(detail::constantSignal<8>(Vref + vBias - 1.0),
                           detail::inputSignal<8>(inputs, exciterVsetInLocation));
    result.mError = detail::subtractSignals(reference, result.mMeasured);
    result.mLower = detail::inputSignal<8>(inputs, exciterVuelInLocation);
    result.mUpper = detail::inputSignal<8>(inputs, exciterVoelInLocation);
    if (!mAbsoluteLimiterInputs) {
        // Inactive host actions must leave the opposite takeover gate open.
        result.mLower = result.mLower.value > 0.0 ?
            detail::addSignals(result.mError, result.mLower) :
            detail::constantSignal<8>(-1e20);
        result.mUpper = result.mUpper.value > 0.0 ?
            detail::subtractSignals(result.mError, result.mUpper) :
            detail::constantSignal<8>(1e20);
    }
    auto gated = result.mError;
    if (result.mLower.value > gated.value) {
        gated = result.mLower;
    }
    if (result.mUpper.value < gated.value) {
        gated = result.mUpper;
    }
    result.mDrive = detail::addSignals(gated, detail::inputSignal<8>(inputs, exciterVssInLocation));
    return result;
}

ExciterST5B::Signal ExciterST5B::limitedLeadLag(const Signal& input,
                                                const double states[],
                                                index_t slot,
                                                double lead,
                                                double lag,
                                                Evaluation& equations) const
{
    const double minimum = Vrmin / mKr;
    const double maximum = Vrmax / mKr;
    if (lag == 0.0) {
        return detail::boundedSignal(input, minimum, maximum);
    }
    const auto state = detail::stateSignal<8>(states[slot], slot);
    if (lead == 0.0) {
        const auto output = detail::boundedSignal(state, minimum, maximum);
        equations.mLower[slot] = detail::constantSignal<8>(minimum);
        equations.mUpper[slot] = detail::constantSignal<8>(maximum);
        equations.mRates[slot] =
            detail::scaleSignal(detail::subtractSignals(input, output), 1.0 / lag);
        return output;
    }
    const double ratio = lead / lag;
    const auto output =
        detail::boundedSignal(detail::addSignals(detail::scaleSignal(input, ratio),
                                                 detail::scaleSignal(state, 1.0 - ratio)),
                              minimum,
                              maximum);
    // Annex E feedback around the limited output supplies non-windup tracking.
    equations.mRates[slot] =
        detail::scaleSignal(detail::subtractSignals(output, state), 1.0 / lead);
    return output;
}

ExciterST5B::Evaluation ExciterST5B::evaluateBlocks(const IOdata& inputs,
                                                    const double states[]) const
{
    Evaluation result;
    auto signals = inputSignals(inputs, states);
    if (!mAbsoluteLimiterInputs) {
        // Hold the host-action gates on their root-selected branch during
        // solver probes. A neutral action is a switching surface, not a
        // request to switch filter histories inside a Newton iteration.
        auto drive = signals.mError;
        if (mUnderActive) {
            drive = detail::addSignals(signals.mError,
                                       detail::inputSignal<8>(inputs, exciterVuelInLocation));
        }
        if (mOverActive) {
            drive = detail::subtractSignals(signals.mError,
                                            detail::inputSignal<8>(inputs, exciterVoelInLocation));
        }
        signals.mDrive =
            detail::addSignals(drive, detail::inputSignal<8>(inputs, exciterVssInLocation));
    }
    if (mTr > 0.0) {
        result.mRates[voltageState] = detail::scaleSignal(
            detail::subtractSignals(detail::inputSignal<8>(inputs, exciterVoltageInLocation),
                                    signals.mMeasured),
            1.0 / mTr);
    }
    const std::array leads{mTc1, mTc2, mTuc1, mTuc2, mToc1, mToc2};
    const std::array lags{mTb1, mTb2, mTub1, mTub2, mTob1, mTob2};
    std::array<Signal, 3> branches{};
    for (std::size_t branch = 0; branch < (mUrst5t ? 1U : branches.size()); ++branch) {
        const auto firstSlot = static_cast<index_t>(1 + (2 * branch));
        const auto first = limitedLeadLag(
            signals.mDrive, states, firstSlot, leads[2 * branch], lags[2 * branch], result);
        branches[branch] = limitedLeadLag(
            first, states, firstSlot + 1, leads[(2 * branch) + 1], lags[(2 * branch) + 1], result);
    }
    std::size_t selected = 0;
    if (!mUrst5t && mOverActive) {
        selected = 2;
    } else if (!mUrst5t && mUnderActive) {
        selected = 1;
    }
    const auto regulator =
        detail::boundedSignal(detail::scaleSignal(branches[selected], mKr), Vrmin, Vrmax);
    const auto rectifierDrop =
        detail::scaleSignal(detail::inputSignal<8>(inputs, exciterXadIfdInLocation), mKc);
    const auto target = mUrst5t ? regulator : detail::subtractSignals(regulator, rectifierDrop);
    const auto voltage = terminalVoltage(inputs);
    const auto minimum = detail::scaleSignal(voltage, Vrmin);
    const auto maximum = detail::scaleSignal(voltage, Vrmax);
    auto field = detail::boundedSignal(target, minimum, maximum);
    if (mT1 > 0.0) {
        field = detail::boundedSignal(detail::stateSignal<8>(states[fieldState], fieldState),
                                      minimum,
                                      maximum);
        result.mLower[fieldState] = minimum;
        result.mUpper[fieldState] = maximum;
        result.mVariableLimit[fieldState] = true;
        result.mRates[fieldState] =
            detail::scaleSignal(detail::subtractSignals(target, field), 1.0 / mT1);
    }
    result.mOutput = mUrst5t ? detail::subtractSignals(field, rectifierDrop) : field;
    return result;
}

void ExciterST5B::dynObjectInitializeB(const IOdata& inputs,
                                       const IOdata& desiredOutput,
                                       IOdata& fieldSet)
{
    validateInputs(inputs);
    for (const auto index : {exciterXadIfdInLocation, exciterVdInLocation, exciterVqInLocation}) {
        if (!std::isfinite(inputs[index]) || std::abs(inputs[index]) > 1e20) {
            throw InvalidParameterValue(
                "ST5B requires synchronous-machine voltage and field-current signals");
        }
    }
    if (desiredOutput.empty() || !std::isfinite(desiredOutput[0]) ||
        std::abs(desiredOutput[0]) > 1e20) {
        throw InvalidParameterValue("ST5B initial field voltage");
    }
    const double field = desiredOutput[0];
    const double voltage = terminalVoltage(inputs).value;
    const double regulator = field + (mKc * inputs[exciterXadIfdInLocation]);
    const double firing = mUrst5t ? regulator : field;
    if (voltage <= 0.0 || !std::isfinite(regulator) || regulator < Vrmin - 1e-8 ||
        !adjustInitialUpperLimit(regulator, Vrmax, "ST5B initial regulator output") ||
        firing < (voltage * Vrmin) - 1e-8 || firing > (voltage * Vrmax) + 1e-8) {
        throw InvalidParameterValue("ST5B initial field or regulator output violates limits");
    }
    const double error = regulator / mKr;
    std::fill(m_state.begin(), m_state.end(), error);
    m_state[voltageState + 1] = inputs[exciterVoltageInLocation];
    m_state[fieldState + 1] = firing;
    if (mUrst5t) {
        std::fill(m_state.begin() + 4, m_state.begin() + 8, 0.0);
    }
    vBias = inputs[exciterVoltageInLocation] + error - Vref -
        (inputs[exciterVsetInLocation] - 1.0) - inputs[exciterVssInLocation];
    const auto signals = inputSignals(inputs, m_state.data() + 1);
    if (std::abs(signals.mDrive.value - error) > 1e-8) {
        throw InvalidParameterValue(
            "ST5B limiter inputs are incompatible with the initial field voltage");
    }
    finishInitialization(inputs, fieldSet);
}

void ExciterST5B::rootTest(const IOdata& inputs,
                           const StateData& data,
                           double roots[],
                           const SolverMode& mode)
{
    detail::ExciterBlockDynamics<8>::rootTest(inputs, data, roots, mode);
    const auto root = offsets.getRootOffset(mode);
    if (root == kNullLocation) {
        return;
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const auto signals = inputSignals(inputs, loc.diffStateLoc);
    const double under = signals.mLower.value - signals.mError.value;
    const double over = signals.mError.value - signals.mUpper.value;
    roots[root + 8] = (mUnderActive ? under : -under) + selectorMargin;
    roots[root + 9] = (mOverActive ? over : -over) + selectorMargin;
}
void ExciterST5B::rootTrigger(CoreTime time,
                              const IOdata& inputs,
                              const std::vector<int>& mask,
                              const SolverMode& mode)
{
    const auto root = offsets.getRootOffset(mode);
    if (root == kNullLocation) {
        return;
    }
    if (mask[root + 8] != 0 || mask[root + 9] != 0) {
        const auto signals = inputSignals(inputs, m_state.data() + 1);
        mUnderActive = signals.mLower.value > signals.mError.value;
        mOverActive = signals.mUpper.value < signals.mError.value;
        alert(this, JAC_COUNT_CHANGE);
    }
    detail::ExciterBlockDynamics<8>::rootTrigger(time, inputs, mask, mode);
}
ChangeCode ExciterST5B::rootCheck(const IOdata& inputs,
                                  const StateData& data,
                                  const SolverMode& mode,
                                  CheckLevel level)
{
    const auto loc = offsets.getLocations(data, mode, this);
    const auto signals = inputSignals(inputs, loc.diffStateLoc);
    const bool under = signals.mLower.value > signals.mError.value;
    const bool over = signals.mUpper.value < signals.mError.value;
    const bool selectionChanged = under != mUnderActive || over != mOverActive;
    mUnderActive = under;
    mOverActive = over;
    auto changed = detail::ExciterBlockDynamics<8>::rootCheck(inputs, data, mode, level);
    if (selectionChanged) {
        alert(this, JAC_COUNT_CHANGE);
        changed = ChangeCode::JACOBIAN_CHANGE;
    }
    return changed;
}
double ExciterST5B::explicitStepLimit() const
{
    return stepLimit(
        {mTr, mT1, mTc1, mTb1, mTc2, mTb2, mTuc1, mTub1, mTuc2, mTub2, mToc1, mTob1, mToc2, mTob2});
}
bool ExciterST5B::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}
bool ExciterST5B::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING;
}
ExciterFeedbackData ExciterST5B::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                    const IOdata& /*inputs*/,
                                                    const StateData& /*data*/,
                                                    const SolverMode& /*mode*/) const
{
    return providesLimiterFeedback(signal) ?
        ExciterFeedbackData{.value = 0.0, .stateDerivatives = {}, .inputDerivatives = {}} :
        ExciterFeedbackData{};
}
}  // namespace griddyn::exciters
