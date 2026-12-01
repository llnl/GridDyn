/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ExciterEXST3.h"

#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>

namespace griddyn::exciters {
namespace {
    constexpr index_t voltageState = 0;
    constexpr index_t leadState = 1;
    constexpr index_t regulatorState = 2;
}  // namespace

ExciterEXST3::ExciterEXST3(const std::string& name): detail::ExciterBlockDynamics<3>(name)
{
    Ka = 10.0;
    Ta = 0.05;
    Vrmax = 5.0;
    Vrmin = -1.0;
}

const ModelDescription& ExciterEXST3::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterEXST3>(
        "ExciterEXST3",
        &Exciter::getModelDescription(),
        {parameter({"tr"}, &ExciterEXST3::mTr, units::second, "Terminal-voltage filter"),
         parameter({"vimax"}, &ExciterEXST3::mVimax, units::one, "Input-error upper limit"),
         parameter({"vimin"}, &ExciterEXST3::mVimin, units::one, "Input-error lower limit"),
         parameter({"kj"}, &ExciterEXST3::mKj, units::one, "Lead-lag gain"),
         parameter({"tb"}, &ExciterEXST3::mTb, units::second, "Lead-lag denominator"),
         parameter({"tc"}, &ExciterEXST3::mTc, units::second, "Lead-lag numerator"),
         parameter({"kg"}, &ExciterEXST3::mKg, units::one, "Field feedback gain"),
         parameter({"kp"}, &ExciterEXST3::mKp, units::one, "Potential-source gain"),
         parameter({"ki"}, &ExciterEXST3::mKi, units::one, "Current-source gain"),
         parameter({"efdmax"}, &ExciterEXST3::mEfdmax, units::one, "Field output upper limit"),
         parameter({"kc"}, &ExciterEXST3::mKc, units::one, "Commutating-reactance factor"),
         parameter({"xl"}, &ExciterEXST3::mXl, units::one, "Source leakage reactance"),
         parameter({"vgmax"}, &ExciterEXST3::mVgmax, units::one, "Field feedback upper limit"),
         parameter(
             {"thetap", "thetapdeg"}, &ExciterEXST3::mThetaP, units::deg, "Potential-source phase"),
         flag({"spdmlt"}, &ExciterEXST3::mSpeedMultiplier, "Multiply output by rotor speed"),
         state({"vmeas"}, units::one, 1, "Terminal-voltage filter"),
         state({"lead_lag"}, units::one, 2, "Input lag"),
         state({"regulator"}, units::one, 3, "Voltage regulator")});
    return description;
}

CoreObject* ExciterEXST3::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterEXST3, Exciter>(this, object);
    if (result == nullptr) {
        return object;
    }
    result->mTr = mTr;
    result->mVimax = mVimax;
    result->mVimin = mVimin;
    result->mKj = mKj;
    result->mTb = mTb;
    result->mTc = mTc;
    result->mKg = mKg;
    result->mKp = mKp;
    result->mKi = mKi;
    result->mEfdmax = mEfdmax;
    result->mKc = mKc;
    result->mXl = mXl;
    result->mVgmax = mVgmax;
    result->mThetaP = mThetaP;
    result->mSpeedMultiplier = mSpeedMultiplier;
    return result;
}

void ExciterEXST3::set(std::string_view parameter, double value, units::unit unit)
{
    if (parameter == "spdmlt" && value != 0.0 && value != 1.0) {
        throw InvalidParameterValue("EXST3 speed multiplier must be 0 or 1");
    }
    Exciter::set(parameter, value, unit);
}

void ExciterEXST3::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    for (const double value : {Vref,
                               mTr,
                               mVimax,
                               mVimin,
                               mKj,
                               mTb,
                               mTc,
                               Ka,
                               Ta,
                               Vrmax,
                               Vrmin,
                               mKg,
                               mKp,
                               mKi,
                               mEfdmax,
                               mKc,
                               mXl,
                               mVgmax,
                               mThetaP}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("EXST3 nonfinite parameter");
        }
    }
    if (mTr < 0.0 || mTb < 0.0 || mTc < 0.0 || Ta < 0.0 || mKj <= 0.0 || Ka <= 0.0 ||
        Vrmin > Vrmax || mVimin > mVimax || mKg < 0.0 || mKp < 0.0 || mKi < 0.0 ||
        (mKp == 0.0 && mKi == 0.0) || mEfdmax <= 0.0 || mKc < 0.0 || mXl < 0.0 || mVgmax < 0.0 ||
        (mTb == 0.0 && mTc != 0.0)) {
        throw InvalidParameterValue("EXST3 gains, time constants, or limits");
    }
}

ExciterEXST3::Signal ExciterEXST3::sourceVoltage(const IOdata& inputs) const
{
    const auto source = detail::computeRectifierData(
        inputs, mKp, mKi, mKc, mXl, mThetaP, std::numeric_limits<double>::infinity());
    auto result = detail::constantSignal<3>(source.voltage);
    constexpr std::array<index_t, 5> indices{exciterIdInLocation,
                                             exciterIqInLocation,
                                             exciterVdInLocation,
                                             exciterVqInLocation,
                                             exciterXadIfdInLocation};
    for (std::size_t index = 0; index < indices.size(); ++index) {
        result.input[indices[index]] = source.derivatives[index];
    }
    return result;
}

ExciterEXST3::Evaluation ExciterEXST3::evaluateBlocks(const IOdata& inputs,
                                                      const double states[]) const
{
    Evaluation result;
    const auto source = sourceVoltage(inputs);
    const auto measured = mTr > 0.0 ? detail::stateSignal<3>(states[voltageState], voltageState) :
                                      detail::inputSignal<3>(inputs, exciterVoltageInLocation);
    if (mTr > 0.0) {
        result.mRates[voltageState] = detail::scaleSignal(
            detail::subtractSignals(detail::inputSignal<3>(inputs, exciterVoltageInLocation),
                                    measured),
            1.0 / mTr);
    }
    auto reference = detail::addSignals(detail::constantSignal<3>(Vref + vBias - 1.0),
                                        detail::inputSignal<3>(inputs, exciterVsetInLocation));
    reference = detail::addSignals(reference, detail::inputSignal<3>(inputs, exciterVssInLocation));
    reference =
        detail::addSignals(reference, detail::inputSignal<3>(inputs, exciterVuelInLocation));
    reference =
        detail::subtractSignals(reference, detail::inputSignal<3>(inputs, exciterVoelInLocation));
    const auto error =
        detail::boundedSignal(detail::subtractSignals(reference, measured), mVimin, mVimax);
    const auto lag = detail::stateSignal<3>(states[leadState], leadState);
    const double alpha = mTb > 0.0 ? mTc / mTb : 1.0;
    const auto lead = detail::scaleSignal(detail::addSignals(detail::scaleSignal(error, alpha),
                                                             detail::scaleSignal(lag, 1.0 - alpha)),
                                          mKj);
    if (mTb > 0.0) {
        result.mRates[leadState] =
            detail::scaleSignal(detail::subtractSignals(error, lag), 1.0 / mTb);
    }
    auto regulator = detail::stateSignal<3>(states[regulatorState], regulatorState);
    if (Ta == 0.0) {
        // Eliminate the algebraic regulator/field-feedback loop analytically.
        const auto numerator = detail::multiplySignals(source, detail::scaleSignal(lead, Ka));
        const auto denominator = detail::addSignals(detail::constantSignal<3>(1.0),
                                                    detail::scaleSignal(source, Ka * mKg));
        auto field = detail::divideSignals(numerator, denominator);
        if (mKg * field.value >= mVgmax && mKg != 0.0) {
            field = detail::multiplySignals(
                source,
                detail::scaleSignal(detail::subtractSignals(lead,
                                                            detail::constantSignal<3>(mVgmax)),
                                    Ka));
        }
        regulator = source.value > 1e-12 ? detail::divideSignals(field, source) :
                                           detail::scaleSignal(lead, Ka);
    } else {
        result.mLower[regulatorState] = detail::constantSignal<3>(Vrmin);
        result.mUpper[regulatorState] = detail::constantSignal<3>(Vrmax);
    }
    regulator = detail::boundedSignal(regulator, Vrmin, Vrmax);
    const auto field = detail::boundedSignal(detail::multiplySignals(regulator, source),
                                             -std::numeric_limits<double>::infinity(),
                                             mEfdmax);
    const auto feedback = detail::boundedSignal(detail::scaleSignal(field, mKg),
                                                -std::numeric_limits<double>::infinity(),
                                                mVgmax);
    if (Ta > 0.0) {
        result.mRates[regulatorState] = detail::scaleSignal(
            detail::subtractSignals(detail::scaleSignal(detail::subtractSignals(lead, feedback),
                                                        Ka),
                                    regulator),
            1.0 / Ta);
    }
    result.mOutput = mSpeedMultiplier ?
        detail::multiplySignals(field, detail::inputSignal<3>(inputs, exciterOmegaInLocation)) :
        field;
    return result;
}

void ExciterEXST3::dynObjectInitializeB(const IOdata& inputs,
                                        const IOdata& desiredOutput,
                                        IOdata& fieldSet)
{
    validateInputs(inputs);
    for (const auto index : {exciterIdInLocation,
                             exciterIqInLocation,
                             exciterVdInLocation,
                             exciterVqInLocation,
                             exciterXadIfdInLocation}) {
        if (!std::isfinite(inputs[index]) || std::abs(inputs[index]) > 1e20) {
            throw InvalidParameterValue("EXST3 requires synchronous-machine dq and field signals");
        }
    }
    if (desiredOutput.empty() || !std::isfinite(desiredOutput[0]) ||
        std::abs(desiredOutput[0]) > 1e20) {
        throw InvalidParameterValue("EXST3 initial field voltage");
    }
    const double speed = mSpeedMultiplier ? inputs[exciterOmegaInLocation] : 1.0;
    if (!std::isfinite(speed) || speed <= 0.0 || speed > 1e20) {
        throw InvalidParameterValue("EXST3 initial rotor speed");
    }
    const double field = desiredOutput[0] / speed;
    if (!adjustInitialUpperLimit(field, mEfdmax, "EXST3 initial field output")) {
        throw InvalidParameterValue("EXST3 initial EFD exceeds EFDMAX");
    }
    const double source = sourceVoltage(inputs).value;
    if (source <= 1e-12) {
        throw InvalidParameterValue("EXST3 initial compound rectifier source is unavailable");
    }
    const double regulator = field / source;
    if (regulator < Vrmin - 1e-8 ||
        !adjustInitialUpperLimit(regulator, Vrmax, "EXST3 initial regulator output")) {
        throw InvalidParameterValue("EXST3 initial regulator output violates limits");
    }
    const double feedback = std::min(mKg * field, mVgmax);
    const double error = ((regulator / Ka) + feedback) / mKj;
    if (error < mVimin - 1e-8 || error > mVimax + 1e-8) {
        throw InvalidParameterValue("EXST3 initial voltage error violates input limits");
    }
    std::fill(m_state.begin(), m_state.end(), 0.0);
    m_state[voltageState + 1] = inputs[exciterVoltageInLocation];
    m_state[leadState + 1] = error;
    m_state[regulatorState + 1] = regulator;
    vBias = inputs[exciterVoltageInLocation] + error - Vref -
        (inputs[exciterVsetInLocation] - 1.0) - inputs[exciterVssInLocation] -
        inputs[exciterVuelInLocation] + inputs[exciterVoelInLocation];
    finishInitialization(inputs, fieldSet);
}

double ExciterEXST3::explicitStepLimit() const
{
    return stepLimit({mTr, mTb, Ta});
}
bool ExciterEXST3::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}
bool ExciterEXST3::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING;
}
ExciterFeedbackData ExciterEXST3::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                     const IOdata& /*inputs*/,
                                                     const StateData& /*data*/,
                                                     const SolverMode& /*mode*/) const
{
    // The ST3 diagram has no excitation-system stabilizing washout.
    return providesLimiterFeedback(signal) ?
        ExciterFeedbackData{.value = 0.0, .stateDerivatives = {}, .inputDerivatives = {}} :
        ExciterFeedbackData{};
}
}  // namespace griddyn::exciters
