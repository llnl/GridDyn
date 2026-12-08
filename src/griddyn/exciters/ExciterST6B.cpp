/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ExciterST6B.h"

#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>

namespace griddyn::exciters {
namespace {
    constexpr index_t voltageState = 0;
    constexpr index_t integralState = 1;
    constexpr index_t derivativeState = 2;
    constexpr index_t feedbackState = 3;
    constexpr index_t fieldState = 4;
}  // namespace
ExciterST6B::ExciterST6B(const std::string& name): detail::StaticExciterDynamics<5>(name)
{
    Vrmax = 4.81;
    Vrmin = -3.85;
}
const ModelDescription& ExciterST6B::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterST6B>(
        "ExciterST6B",
        &Exciter::getModelDescription(),
        {parameter({"tr"}, &ExciterST6B::mTr, units::second, "Sensed-voltage filter"),
         parameter({"kpa"}, &ExciterST6B::mKpa, units::one, "PID proportional gain"),
         parameter({"kia"}, &ExciterST6B::mKia, units::one, "PID integral gain"),
         parameter({"kda"}, &ExciterST6B::mKda, units::one, "PID derivative gain"),
         parameter({"tda"}, &ExciterST6B::mTda, units::second, "Derivative filter time"),
         parameter({"vamax"}, &ExciterST6B::mVamax, units::one, "PID output ceiling"),
         parameter({"vamin"}, &ExciterST6B::mVamin, units::one, "PID output floor"),
         parameter({"kff"}, &ExciterST6B::mKff, units::one, "Inner-loop feedforward gain"),
         parameter({"km"}, &ExciterST6B::mKm, units::one, "Inner-loop forward gain"),
         parameter(
             {"kcl", "kci"}, &ExciterST6B::mKcl, units::one, "Current-limit reference scaling"),
         parameter({"klr"}, &ExciterST6B::mKlr, units::one, "Current-limit gain"),
         parameter({"ilr"}, &ExciterST6B::mIlr, units::one, "Current-limit reference"),
         parameter({"kg"}, &ExciterST6B::mKg, units::one, "Inner-loop feedback gain"),
         parameter({"tg"}, &ExciterST6B::mTg, units::second, "Inner-loop feedback time"),
         parameter({"ts"}, &ExciterST6B::mTs, units::second, "Firing-control time"),
         parameter({"oel"},
                   &ExciterST6B::mOel,
                   units::one,
                   "OEL location: 0 off, 1 before UEL, 2 after UEL"),
         parameter({"vrmult"},
                   &ExciterST6B::mVrmult,
                   units::one,
                   "Output source: 0 unity, 1 terminal voltage"),
         flag({"absolute_limiter_inputs"},
              &ExciterST6B::mAbsoluteLimiterInputs,
              "Use absolute takeover levels instead of host limiter actions"),
         state({"vmeas"}, units::one, 1, "Sensed voltage"),
         state({"pid_integral"}, units::one, 2, "PID integral contribution"),
         state({"pid_derivative"}, units::one, 3, "Derivative-filter lag"),
         state({"vg"}, units::one, 4, "Inner-loop feedback"),
         state({"firing_control"}, units::one, 5, "Field output with firing lag")});
    return description;
}
CoreObject* ExciterST6B::clone(CoreObject* object) const
{
    auto* target = cloneBase<ExciterST6B, Exciter>(this, object);
    if (target == nullptr) {
        return object;
    }
    target->mTr = mTr;
    target->mKpa = mKpa;
    target->mKia = mKia;
    target->mKda = mKda;
    target->mTda = mTda;
    target->mVamax = mVamax;
    target->mVamin = mVamin;
    target->mKff = mKff;
    target->mKm = mKm;
    target->mKcl = mKcl;
    target->mKlr = mKlr;
    target->mIlr = mIlr;
    target->mKg = mKg;
    target->mTg = mTg;
    target->mTs = mTs;
    target->mOel = mOel;
    target->mVrmult = mVrmult;
    target->mAbsoluteLimiterInputs = mAbsoluteLimiterInputs;
    return target;
}
void ExciterST6B::set(std::string_view parameter, double value, units::unit unit)
{
    if ((parameter == "oel" && (value < 0.0 || value > 2.0 || std::floor(value) != value)) ||
        ((parameter == "vrmult" || parameter == "absolute_limiter_inputs") && value != 0.0 &&
         value != 1.0)) {
        throw InvalidParameterValue("ST6B selector value");
    }
    Exciter::set(parameter, value, unit);
}
void ExciterST6B::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeStaticDynamics(time, flags);
    for (const double value : {Vref,
                               Vrmax,
                               Vrmin,
                               mTr,
                               mKpa,
                               mKia,
                               mKda,
                               mTda,
                               mVamax,
                               mVamin,
                               mKff,
                               mKm,
                               mKcl,
                               mKlr,
                               mIlr,
                               mKg,
                               mTg,
                               mTs}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("ST6B nonfinite parameter");
        }
    }
    if (mTr < 0.0 || mKpa < 0.0 || mKia < 0.0 || (mKpa == 0.0 && mKia == 0.0) || mKda < 0.0 ||
        mTda < 0.0 || (mKda > 0.0 && mTda == 0.0) || mVamin >= mVamax || mKm < 0.0 || mKff < 0.0 ||
        mKm + mKff <= 0.0 || mKcl < 0.0 || mKlr < 0.0 || mIlr < 0.0 || mKg < 0.0 || mTg < 0.0 ||
        mTs < 0.0 || Vrmin >= Vrmax) {
        throw InvalidParameterValue("ST6B gains, time constants, or limits");
    }
}
ExciterST6B::Signal ExciterST6B::voltageError(const IOdata& inputs, const double states[]) const
{
    const auto measured = mTr > 0.0 ? detail::stateSignal<5>(states[voltageState], voltageState) :
                                      detail::inputSignal<5>(inputs, exciterVoltageInLocation);
    auto error =
        detail::subtractSignals(detail::addSignals(detail::constantSignal<5>(Vref + vBias - 1.0),
                                                   detail::inputSignal<5>(inputs,
                                                                          exciterVsetInLocation)),
                                measured);
    if (mOel == 1) {
        error =
            detail::subtractSignals(error, detail::inputSignal<5>(inputs, exciterVoelInLocation));
    }
    error = underGate(error, inputs);
    if (mOel == 2) {
        error =
            detail::subtractSignals(error, detail::inputSignal<5>(inputs, exciterVoelInLocation));
    }
    return detail::addSignals(error, detail::inputSignal<5>(inputs, exciterVssInLocation));
}
ExciterST6B::Evaluation ExciterST6B::evaluateBlocks(const IOdata& inputs,
                                                    const double states[]) const
{
    Evaluation result;
    const auto error = voltageError(inputs, states);
    if (mTr > 0.0) {
        result.mRates[voltageState] = detail::scaleSignal(
            detail::subtractSignals(detail::inputSignal<5>(inputs, exciterVoltageInLocation),
                                    detail::stateSignal<5>(states[voltageState], voltageState)),
            1.0 / mTr);
    }
    auto direct = detail::scaleSignal(error, mKpa);
    if (mKda > 0.0) {
        const auto derivativeLag = detail::stateSignal<5>(states[derivativeState], derivativeState);
        const auto derivative =
            detail::scaleSignal(detail::subtractSignals(error, derivativeLag), 1.0 / mTda);
        result.mRates[derivativeState] = derivative;
        direct = detail::addSignals(direct, detail::scaleSignal(derivative, mKda));
    }
    auto regulator = direct;
    if (mKia > 0.0) {
        regulator =
            detail::addSignals(direct,
                               detail::stateSignal<5>(states[integralState], integralState));
        result.mLower[integralState] =
            detail::subtractSignals(detail::constantSignal<5>(mVamin), direct);
        result.mUpper[integralState] =
            detail::subtractSignals(detail::constantSignal<5>(mVamax), direct);
        result.mVariableLimit[integralState] = true;
        result.mRates[integralState] = detail::scaleSignal(error, mKia);
    }
    regulator = detail::boundedSignal(regulator, mVamin, mVamax);
    const auto source = mVrmult == 1 ? terminalMagnitude(inputs) : detail::constantSignal<5>(1.0);
    auto inner = detail::scaleSignal(regulator, mKff + mKm);
    if (mTg > 0.0) {
        inner = detail::subtractSignals(
            inner,
            detail::scaleSignal(detail::stateSignal<5>(states[feedbackState], feedbackState), mKm));
    } else {
        inner = detail::divideSignals(inner,
                                      detail::addSignals(detail::constantSignal<5>(1.0),
                                                         detail::scaleSignal(source, mKm * mKg)));
    }
    inner = detail::boundedSignal(inner, Vrmin, Vrmax);
    auto currentLimit = detail::scaleSignal(
        detail::subtractSignals(detail::constantSignal<5>(mKcl * mIlr),
                                detail::inputSignal<5>(inputs, exciterXadIfdInLocation)),
        mKlr);
    currentLimit =
        detail::boundedSignal(currentLimit, Vrmin, std::numeric_limits<double>::infinity());
    if (currentLimit.value < inner.value) {
        inner = currentLimit;
    }
    auto field = detail::multiplySignals(inner, source);
    if (mTg > 0.0) {
        result.mRates[feedbackState] = detail::scaleSignal(
            detail::subtractSignals(detail::scaleSignal(field, mKg),
                                    detail::stateSignal<5>(states[feedbackState], feedbackState)),
            1.0 / mTg);
    }
    if (mTs > 0.0) {
        result.mRates[fieldState] = detail::scaleSignal(
            detail::subtractSignals(field, detail::stateSignal<5>(states[fieldState], fieldState)),
            1.0 / mTs);
        field = detail::stateSignal<5>(states[fieldState], fieldState);
    }
    result.mOutput = field;
    return result;
}
void ExciterST6B::dynObjectInitializeB(const IOdata& inputs,
                                       const IOdata& desiredOutput,
                                       IOdata& fieldSet)
{
    validateInputs(inputs);
    for (const auto index : {exciterXadIfdInLocation, exciterVdInLocation, exciterVqInLocation}) {
        if (!std::isfinite(inputs[index]) || std::abs(inputs[index]) > 1e20) {
            throw InvalidParameterValue("ST6B requires machine voltage and field-current signals");
        }
    }
    if (desiredOutput.empty() || !std::isfinite(desiredOutput[0]) ||
        std::abs(desiredOutput[0]) > 1e20) {
        throw InvalidParameterValue("ST6B initial field voltage");
    }
    const double field = desiredOutput[0];
    const double source = mVrmult == 1 ? terminalMagnitude(inputs).value : 1.0;
    if (source <= 1e-12) {
        throw InvalidParameterValue("ST6B initial source voltage is unavailable");
    }
    const double inner = field / source;
    const double feedback = mKg * field;
    const double regulator = (inner + (mKm * feedback)) / (mKm + mKff);
    const double currentLimit =
        std::max(Vrmin, mKlr * ((mKcl * mIlr) - inputs[exciterXadIfdInLocation]));
    if (!std::isfinite(regulator) || inner < Vrmin - 1e-8 || inner > currentLimit + 1e-8 ||
        !adjustInitialUpperLimit(inner, Vrmax, "ST6B initial inner output") ||
        regulator < mVamin - 1e-8 ||
        !adjustInitialUpperLimit(regulator, mVamax, "ST6B initial PID output")) {
        throw InvalidParameterValue("ST6B initial regulator or current limit");
    }
    const double error = mKia > 0.0 ? 0.0 : regulator / mKpa;
    m_state[1] = inputs[exciterVoltageInLocation];
    m_state[2] = mKia > 0.0 ? regulator : 0.0;
    m_state[3] = error;
    m_state[4] = feedback;
    m_state[5] = field;
    vBias = error + inputs[exciterVoltageInLocation] - Vref -
        (inputs[exciterVsetInLocation] - 1.0) - inputs[exciterVssInLocation] +
        (mOel > 0 ? inputs[exciterVoelInLocation] : 0.0);
    if (!mAbsoluteLimiterInputs) {
        vBias -= std::max(0.0, inputs[exciterVuelInLocation]);
    }
    rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
    if (std::abs(voltageError(inputs, m_state.data() + 1).value - error) > 1e-8) {
        throw InvalidParameterValue("ST6B initial UEL takeover is incompatible with equilibrium");
    }
    finishInitialization(inputs, fieldSet);
}
double ExciterST6B::explicitStepLimit() const
{
    return stepLimit({mTr, mTg, mTs, mKda > 0.0 ? mTda : 0.0});
}
double ExciterST6B::inputStepLimit(const IOdata& inputs) const
{
    const double derivative = mKda > 0.0 ? mKda / mTda : 0.0;
    double fastest = std::max(mKia * (1.0 + mKpa + derivative), 1.0);
    if (mTg > 0.0) {
        const double source = mVrmult == 1 ? terminalMagnitude(inputs).value : 1.0;
        const double feedbackGain = mKg * source;
        fastest = std::max(fastest,
                           (1.0 + (feedbackGain * mKm) +
                            (feedbackGain * (mKm + mKff) * (1.0 + mKpa + (2.0 * derivative)))) /
                               mTg);
    }
    return std::min(explicitStepLimit(), 0.1 / fastest);
}
bool ExciterST6B::supportsLimiterSignal(ExciterLimiterSignal signal) const
{
    return signal == ExciterLimiterSignal::UNDER || mOel > 0;
}
bool ExciterST6B::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING;
}
ExciterFeedbackData ExciterST6B::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                    const IOdata& /*inputs*/,
                                                    const StateData& /*data*/,
                                                    const SolverMode& /*mode*/) const
{
    return providesLimiterFeedback(signal) ?
        ExciterFeedbackData{.value = 0.0, .stateDerivatives = {}, .inputDerivatives = {}} :
        ExciterFeedbackData{};
}
}  // namespace griddyn::exciters
