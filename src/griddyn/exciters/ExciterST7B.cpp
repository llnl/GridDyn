/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ExciterST7B.h"

#include "ExciterESST7B.h"
#include "ExciterST7C.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>

namespace griddyn::exciters {
namespace {
    constexpr index_t voltageState = 0;
    constexpr index_t sensingLagState = 1;
    constexpr index_t regulatorLagState = 2;
    constexpr index_t feedbackState = 3;
    constexpr index_t fieldState = 4;
}  // namespace
ExciterST7B::ExciterST7B(const std::string& name): ExciterST7B(name, Variant::ST7B) {}
ExciterST7B::ExciterST7B(const std::string& name, Variant variant):
    detail::StaticExciterDynamics<5>(name), MODEL_VARIANT(variant)
{
    Vrmax = 5.0;
    Vrmin = -4.5;
    Ta = variant == Variant::ST7B ? 0.0 : 0.02;
}
ExciterST7C::ExciterST7C(const std::string& name): ExciterST7B(name, Variant::ST7C) {}
ExciterESST7B::ExciterESST7B(const std::string& name): ExciterST7B(name, Variant::ESST7B) {}
const ModelDescription& ExciterST7B::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterST7B>(
        "ExciterST7B",
        &Exciter::getModelDescription(),
        {parameter({"tr"}, &ExciterST7B::mTr, units::second, "Sensed-voltage filter"),
         parameter({"tg"}, &ExciterST7B::mTg, units::second, "Sensing lead time"),
         parameter({"tf"}, &ExciterST7B::mTf, units::second, "Sensing lag time"),
         parameter({"vmax"}, &ExciterST7B::mVmax, units::one, "Reference-signal ceiling"),
         parameter({"vmin"}, &ExciterST7B::mVmin, units::one, "Reference-signal floor"),
         parameter({"kpa"}, &ExciterST7B::mKpa, units::one, "Proportional gain"),
         parameter({"kh"}, &ExciterST7B::mKh, units::one, "Lower-gate feedback gain"),
         parameter({"kl"}, &ExciterST7B::mKl, units::one, "Upper-gate feedback gain"),
         parameter({"tc"}, &ExciterST7B::mTc, units::second, "Regulator lead time"),
         parameter({"tb"}, &ExciterST7B::mTb, units::second, "Regulator lag time"),
         parameter({"kia"}, &ExciterST7B::mKia, units::one, "Positive field-feedback gain"),
         parameter({"tia"}, &ExciterST7B::mTia, units::second, "Field-feedback time"),
         parameter({"oel"},
                   &ExciterST7B::mOel,
                   units::one,
                   "OEL location: 0 off, 1 sum, 2 reference gate, 3 output gate"),
         parameter({"uel"},
                   &ExciterST7B::mUel,
                   units::one,
                   "UEL location: 0 off, 1 sum, 2 reference gate, 3 output gate"),
         flag({"absolute_limiter_inputs"},
              &ExciterST7B::mAbsoluteLimiterInputs,
              "Use absolute takeover levels instead of host limiter actions"),
         state({"vmeas"}, units::one, 1, "Sensed voltage"),
         state({"sensing_lag"}, units::one, 2, "Sensing lead-lag state"),
         state({"regulator_lag"}, units::one, 3, "Regulator lead-lag state"),
         state({"field_feedback"}, units::one, 4, "Positive field-feedback state"),
         state({"firing_control"}, units::one, 5, "Field output with firing lag")});
    return description;
}
const ModelDescription& ExciterST7C::getModelDescription() const
{
    static const auto description =
        ModelDescription::define<ExciterST7C>("ExciterST7C",
                                              &ExciterST7B::getModelDescription(),
                                              {});
    return description;
}
const ModelDescription& ExciterESST7B::getModelDescription() const
{
    static const auto description =
        ModelDescription::define<ExciterESST7B>("ExciterESST7B",
                                                &ExciterST7B::getModelDescription(),
                                                {});
    return description;
}
void ExciterST7B::copyParametersTo(ExciterST7B& target) const
{
    target.mTr = mTr;
    target.mTg = mTg;
    target.mTf = mTf;
    target.mVmax = mVmax;
    target.mVmin = mVmin;
    target.mKpa = mKpa;
    target.mKh = mKh;
    target.mKl = mKl;
    target.mTc = mTc;
    target.mTb = mTb;
    target.mKia = mKia;
    target.mTia = mTia;
    target.mOel = mOel;
    target.mUel = mUel;
    target.mAbsoluteLimiterInputs = mAbsoluteLimiterInputs;
}
CoreObject* ExciterST7B::clone(CoreObject* object) const
{
    auto* target = cloneBase<ExciterST7B, Exciter>(this, object);
    if (target != nullptr) {
        copyParametersTo(*target);
    }
    return target == nullptr ? object : target;
}
CoreObject* ExciterST7C::clone(CoreObject* object) const
{
    auto* target = cloneBase<ExciterST7C, Exciter>(this, object);
    if (target != nullptr) {
        copyParametersTo(*target);
    }
    return target == nullptr ? object : target;
}
CoreObject* ExciterESST7B::clone(CoreObject* object) const
{
    auto* target = cloneBase<ExciterESST7B, Exciter>(this, object);
    if (target != nullptr) {
        copyParametersTo(*target);
    }
    return target == nullptr ? object : target;
}
void ExciterST7B::set(std::string_view parameter, double value, units::unit unit)
{
    if (((parameter == "uel" || parameter == "oel") &&
         (value < 0.0 || value > 3.0 || std::floor(value) != value)) ||
        (parameter == "absolute_limiter_inputs" && value != 0.0 && value != 1.0) ||
        (parameter == "ta" && MODEL_VARIANT == Variant::ST7B && value != 0.0)) {
        throw InvalidParameterValue("ST7 selector or unsupported ST7B firing lag");
    }
    Exciter::set(parameter, value, unit);
}
void ExciterST7B::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeStaticDynamics(time, flags);
    for (const double value : {Vref,
                               Vrmax,
                               Vrmin,
                               Ta,
                               mTr,
                               mTg,
                               mTf,
                               mVmax,
                               mVmin,
                               mKpa,
                               mKh,
                               mKl,
                               mTc,
                               mTb,
                               mKia,
                               mTia}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("ST7 nonfinite parameter");
        }
    }
    if (mTr < 0.0 || mTg < 0.0 || mTf < 0.0 || (mTf == 0.0 && mTg != 0.0) || mTc < 0.0 ||
        mTb < 0.0 || (mTb == 0.0 && mTc != 0.0) || mKpa <= 0.0 || mKia <= 0.0 || mTia <= 0.0 ||
        mKh < 0.0 || mKl < 0.0 || Vrmin >= Vrmax || mVmin >= mVmax || Ta < 0.0 ||
        (MODEL_VARIANT == Variant::ST7B && Ta != 0.0)) {
        throw InvalidParameterValue("ST7 gains, time constants, or limits");
    }
}
ExciterST7B::Signal
    ExciterST7B::takeoverGates(const Signal& signal, const IOdata& inputs, int position) const
{
    // The ST7B diagram puts the high-value gate last. ST7C puts the low-value gate last.
    if (mOel == position && mUel == position && MODEL_VARIANT != Variant::ST7C) {
        return underGate(overGate(signal, inputs), inputs);
    }
    const auto under = mUel == position ? underGate(signal, inputs) : signal;
    return mOel == position ? overGate(under, inputs) : under;
}
ExciterST7B::Signal ExciterST7B::referenceFeedback(const IOdata& inputs) const
{
    auto reference = detail::addSignals(detail::constantSignal<5>(Vref + vBias - 1.0),
                                        detail::inputSignal<5>(inputs, exciterVsetInLocation));
    if (mUel == 1) {
        reference =
            detail::addSignals(reference, detail::inputSignal<5>(inputs, exciterVuelInLocation));
    }
    if (mOel == 1) {
        reference = detail::subtractSignals(reference,
                                            detail::inputSignal<5>(inputs, exciterVoelInLocation));
    }
    return detail::boundedSignal(takeoverGates(reference, inputs, 2), mVmin, mVmax);
}
ExciterST7B::Evaluation ExciterST7B::evaluateBlocks(const IOdata& inputs,
                                                    const double states[]) const
{
    Evaluation result;
    auto measured = mTr > 0.0 ? detail::stateSignal<5>(states[voltageState], voltageState) :
                                detail::inputSignal<5>(inputs, exciterVoltageInLocation);
    if (mTr > 0.0) {
        result.mRates[voltageState] = detail::scaleSignal(
            detail::subtractSignals(detail::inputSignal<5>(inputs, exciterVoltageInLocation),
                                    measured),
            1.0 / mTr);
    }
    if (mTf > 0.0) {
        const auto lag = detail::stateSignal<5>(states[sensingLagState], sensingLagState);
        result.mRates[sensingLagState] =
            detail::scaleSignal(detail::subtractSignals(measured, lag), 1.0 / mTf);
        const double ratio = mTg / mTf;
        measured = detail::addSignals(detail::scaleSignal(measured, ratio),
                                      detail::scaleSignal(lag, 1.0 - ratio));
    }
    const auto error =
        detail::subtractSignals(detail::addSignals(referenceFeedback(inputs),
                                                   detail::inputSignal<5>(inputs,
                                                                          exciterVssInLocation)),
                                measured);
    auto drive = detail::scaleSignal(error, mKpa);
    const auto feedback = detail::stateSignal<5>(states[feedbackState], feedbackState);
    const auto terminal = terminalMagnitude(inputs);
    const auto lower = detail::scaleSignal(terminal, Vrmin);
    const auto upper = detail::scaleSignal(terminal, Vrmax);
    const auto gateLower = detail::subtractSignals(lower, detail::scaleSignal(feedback, mKh));
    const auto gateUpper = detail::subtractSignals(upper, detail::scaleSignal(feedback, mKl));
    if (drive.value < gateLower.value) {
        drive = gateLower;
    }
    if (drive.value > gateUpper.value) {
        drive = gateUpper;
    }
    if (mTb > 0.0) {
        const auto lag = detail::stateSignal<5>(states[regulatorLagState], regulatorLagState);
        result.mRates[regulatorLagState] =
            detail::scaleSignal(detail::subtractSignals(drive, lag), 1.0 / mTb);
        const double ratio = mTc / mTb;
        drive = detail::addSignals(detail::scaleSignal(drive, ratio),
                                   detail::scaleSignal(lag, 1.0 - ratio));
    }
    // The IEEE diagrams show positive feedback here, yielding integral action at KIA=1.
    drive = detail::addSignals(drive, feedback);
    drive = takeoverGates(drive, inputs, 3);
    auto field = detail::boundedSignal(drive, lower, upper);
    if (Ta > 0.0) {
        field = detail::boundedSignal(detail::stateSignal<5>(states[fieldState], fieldState),
                                      lower,
                                      upper);
        result.mLower[fieldState] = lower;
        result.mUpper[fieldState] = upper;
        result.mVariableLimit[fieldState] = true;
        result.mRates[fieldState] =
            detail::scaleSignal(detail::subtractSignals(drive, field), 1.0 / Ta);
    }
    result.mRates[feedbackState] =
        detail::scaleSignal(detail::subtractSignals(detail::scaleSignal(field, mKia), feedback),
                            1.0 / mTia);
    result.mOutput = field;
    return result;
}
void ExciterST7B::dynObjectInitializeB(const IOdata& inputs,
                                       const IOdata& desiredOutput,
                                       IOdata& fieldSet)
{
    validateInputs(inputs);
    for (const auto index : {exciterVdInLocation, exciterVqInLocation}) {
        if (!std::isfinite(inputs[index]) || std::abs(inputs[index]) > 1e20) {
            throw InvalidParameterValue("ST7 requires actual machine terminal-voltage signals");
        }
    }
    if (desiredOutput.empty() || !std::isfinite(desiredOutput[0]) ||
        std::abs(desiredOutput[0]) > 1e20) {
        throw InvalidParameterValue("ST7 initial field voltage");
    }
    const double field = desiredOutput[0];
    const double terminal = terminalMagnitude(inputs).value;
    if (terminal <= 1e-12 || field < (terminal * Vrmin) - 1e-8 ||
        !adjustInitialUpperLimit(field / terminal, Vrmax, "ST7 initial field limit")) {
        throw InvalidParameterValue("ST7 initial field voltage violates limits");
    }
    double drive = (1.0 - mKia) * field;
    if (!mAbsoluteLimiterInputs) {
        if (mUel == 3) {
            drive -= std::max(0.0, inputs[exciterVuelInLocation]);
        }
        if (mOel == 3) {
            drive += std::max(0.0, inputs[exciterVoelInLocation]);
        }
    }
    const double reference =
        inputs[exciterVoltageInLocation] + (drive / mKpa) - inputs[exciterVssInLocation];
    if (!std::isfinite(reference) || reference < mVmin - 1e-8 ||
        !adjustInitialUpperLimit(reference, mVmax, "ST7 initial reference limit")) {
        throw InvalidParameterValue("ST7 initial reference violates limits");
    }
    m_state[1] = m_state[2] = inputs[exciterVoltageInLocation];
    m_state[3] = drive;
    m_state[4] = mKia * field;
    m_state[5] = field;
    vBias = reference - Vref - (inputs[exciterVsetInLocation] - 1.0);
    if (mUel == 1 || (mUel == 2 && !mAbsoluteLimiterInputs)) {
        vBias -= mUel == 1 ? inputs[exciterVuelInLocation] :
                             std::max(0.0, inputs[exciterVuelInLocation]);
    }
    if (mOel == 1 || (mOel == 2 && !mAbsoluteLimiterInputs)) {
        vBias += mOel == 1 ? inputs[exciterVoelInLocation] :
                             std::max(0.0, inputs[exciterVoelInLocation]);
    }
    rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
    const auto evaluation = evaluateBlocks(inputs, m_state.data() + 1);
    if (std::abs(evaluation.mOutput.value - field) > 1e-8) {
        throw InvalidParameterValue("ST7 initial takeover is incompatible with equilibrium");
    }
    for (const auto& rate : evaluation.mRates) {
        if (std::abs(rate.value) > 1e-8) {
            throw InvalidParameterValue(
                "ST7 initial regulator gates are incompatible with equilibrium");
        }
    }
    finishInitialization(inputs, fieldSet);
}
double ExciterST7B::explicitStepLimit() const
{
    return stepLimit({mTr, mTf, mTb, mTia, Ta});
}
double ExciterST7B::inputStepLimit(const IOdata& /*inputs*/) const
{
    const double ratio = mTb > 0.0 ? mTc / mTb : 1.0;
    const double gateGain = std::max(mKh, mKl);
    const double coupling = 1.0 + (ratio * gateGain);
    const double fieldRow = coupling + std::abs(1.0 - ratio);
    double fastest = (1.0 + (mKia * fieldRow)) / mTia;
    if (mTb > 0.0) {
        fastest = std::max(fastest, (1.0 + gateGain) / mTb);
    }
    if (Ta > 0.0) {
        fastest = std::max(fastest, (1.0 + fieldRow) / Ta);
    }
    return std::min(explicitStepLimit(), 0.05 / fastest);
}
bool ExciterST7B::supportsLimiterSignal(ExciterLimiterSignal signal) const
{
    return signal == ExciterLimiterSignal::UNDER ? mUel > 0 : mOel > 0;
}
bool ExciterST7B::usesTakeoverGate(ExciterLimiterSignal signal) const
{
    return signal == ExciterLimiterSignal::UNDER ? mUel >= 2 : mOel >= 2;
}
bool ExciterST7B::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING ||
        (MODEL_VARIANT == Variant::ST7C && signal == ExciterFeedbackSignal::UEL_FEEDBACK);
}
ExciterFeedbackData ExciterST7B::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                    const IOdata& inputs,
                                                    const StateData& data,
                                                    const SolverMode& mode) const
{
    if (!providesLimiterFeedback(signal)) {
        return {};
    }
    return exportSignal(signal == ExciterFeedbackSignal::UEL_FEEDBACK ?
                            referenceFeedback(inputs) :
                            detail::constantSignal<5>(0.0),
                        data,
                        mode);
}
}  // namespace griddyn::exciters
