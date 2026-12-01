/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ExciterIEEEX2.h"

#include "ExciterIEEX2A.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace griddyn::exciters {
namespace {
    constexpr index_t fieldState = 0;
    constexpr index_t voltageState = 1;
    constexpr index_t leadState = 2;
    constexpr index_t regulatorState = 3;
    constexpr index_t feedbackLagState = 4;
    constexpr index_t washoutState = 5;
}  // namespace

ExciterIEEEX2::ExciterIEEEX2(const std::string& name): detail::ExciterBlockDynamics<6>(name)
{
    Ka = 100.0;
    Ta = 0.05;
}

ExciterIEEX2A::ExciterIEEX2A(const std::string& name): ExciterIEEEX2(name)
{
    set("tf2", 0.0);
}

const ModelDescription& ExciterIEEEX2::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterIEEEX2>(
        "ExciterIEEEX2",
        &Exciter::getModelDescription(),
        {parameter({"tr"}, &ExciterIEEEX2::mTr, units::second, "Voltage transducer time constant"),
         parameter({"tb"}, &ExciterIEEEX2::mTb, units::second, "Lead-lag denominator"),
         parameter({"tc"}, &ExciterIEEEX2::mTc, units::second, "Lead-lag numerator"),
         parameter({"ke"}, &ExciterIEEEX2::make, units::one, "Field resistance coefficient"),
         parameter({"te"}, &ExciterIEEEX2::mTe, units::second, "Field time constant"),
         parameter({"kf"}, &ExciterIEEEX2::mKf, units::one, "Damping gain"),
         parameter({"tf1", "tf"}, &ExciterIEEEX2::mTf1, units::second, "Damping washout time"),
         parameter({"tf2"}, &ExciterIEEEX2::mTf2, units::second, "Damping input filter time"),
         parameter({"e1"}, &ExciterIEEEX2::mE1, units::one, "First field saturation voltage"),
         parameter({"se1"}, &ExciterIEEEX2::mSe1, units::one, "First saturation factor"),
         parameter({"e2"}, &ExciterIEEEX2::mE2, units::one, "Second field saturation voltage"),
         parameter({"se2"}, &ExciterIEEEX2::mSe2, units::one, "Second saturation factor"),
         state({"efd"}, units::one, 1, "Field integrator"),
         state({"vmeas"}, units::one, 2, "Filtered terminal voltage"),
         state({"lead_lag"}, units::one, 3, "Lead-lag filter"),
         state({"regulator"}, units::one, 4, "Regulator state"),
         state({"feedback_filter"}, units::one, 5, "Type 2 feedback lag"),
         state({"washout"}, units::one, 6, "Damping washout state")});
    return description;
}

const ModelDescription& ExciterIEEX2A::getModelDescription() const
{
    static const auto description =
        ModelDescription::define<ExciterIEEX2A>("ExciterIEEX2A",
                                                &ExciterIEEEX2::getModelDescription(),
                                                {});
    return description;
}

CoreObject* ExciterIEEEX2::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterIEEEX2, Exciter>(this, object);
    if (result == nullptr) {
        return object;
    }
    result->mTr = mTr;
    result->mTb = mTb;
    result->mTc = mTc;
    result->make = make;
    result->mTe = mTe;
    result->mKf = mKf;
    result->mTf1 = mTf1;
    result->mTf2 = mTf2;
    result->mE1 = mE1;
    result->mSe1 = mSe1;
    result->mE2 = mE2;
    result->mSe2 = mSe2;
    result->mSaturationA = mSaturationA;
    result->mSaturationB = mSaturationB;
    return result;
}

CoreObject* ExciterIEEX2A::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterIEEX2A, ExciterIEEEX2>(this, object);
    return result != nullptr ? result : object;
}

void ExciterIEEEX2::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    for (const double value : {Vref,
                               mTr,
                               mTb,
                               mTc,
                               Ka,
                               Ta,
                               Vrmax,
                               Vrmin,
                               make,
                               mTe,
                               mKf,
                               mTf1,
                               mTf2,
                               mE1,
                               mSe1,
                               mE2,
                               mSe2}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("IEEEX2/IEEX2A nonfinite parameter");
        }
    }
    if (mTr < 0.0 || mTb < 0.0 || mTc < 0.0 || Ta < 0.0 || Ka <= 0.0 || mTe <= 0.0 || mKf < 0.0 ||
        mTf1 < 0.0 || mTf2 < 0.0 || (mKf != 0.0 && mTf1 == 0.0) || (mTb == 0.0 && mTc != 0.0) ||
        Vrmin > Vrmax || mSe1 < 0.0 || mSe2 < 0.0 || (fieldFeedbackVariant() && mTf2 != 0.0)) {
        throw InvalidParameterValue("IEEEX2/IEEX2A gains, time constants, saturation, or limits");
    }
    mSaturationA = 0.0;
    mSaturationB = 0.0;
    if (mSe2 > 0.0) {
        if (mSe1 == 0.0) {
            throw InvalidParameterValue(
                "Type 2 exponential saturation requires two positive factors");
        }
        if (mE1 < 0.0 || mE2 <= mE1) {
            throw InvalidParameterValue("IEEEX2/IEEX2A saturation voltages must be ordered");
        }
        mSaturationB = std::log(mSe2 / mSe1) / (mE2 - mE1);
        mSaturationA = mSe1 * std::exp(-mSaturationB * mE1);
        if (!std::isfinite(mSaturationA) || !std::isfinite(mSaturationB)) {
            throw InvalidParameterValue("IEEEX2/IEEX2A saturation fit");
        }
    }
}

ExciterIEEEX2::Signal ExciterIEEEX2::saturationFeedback(const Signal& field) const
{
    const double saturation = mSaturationA * std::exp(mSaturationB * std::abs(field.value));
    const double sign = field.value < 0.0 ? -1.0 : 1.0;
    return detail::applyFunction(field,
                                 field.value * (make + saturation),
                                 make + saturation +
                                     (field.value * saturation * mSaturationB * sign));
}

ExciterIEEEX2::Signal ExciterIEEEX2::dampingFeedback(const Signal& regulator,
                                                     const Signal& fieldFeedback,
                                                     const double states[]) const
{
    if (mKf == 0.0) {
        return detail::constantSignal<6>(0.0);
    }
    Signal drive = fieldFeedback;
    if (!fieldFeedbackVariant()) {
        drive = mTf2 > 0.0 ? detail::stateSignal<6>(states[feedbackLagState], feedbackLagState) :
                             regulator;
    }
    return detail::scaleSignal(detail::subtractSignals(drive,
                                                       detail::stateSignal<6>(states[washoutState],
                                                                              washoutState)),
                               mKf / mTf1);
}

ExciterIEEEX2::Diagram ExciterIEEEX2::diagram(const IOdata& inputs, const double states[]) const
{
    Diagram result;
    auto& equations = result.mEquations;
    const auto fieldRaw = detail::stateSignal<6>(states[fieldState], fieldState);
    auto field = fieldRaw;
    if (fieldFeedbackVariant()) {
        equations.mLower[fieldState] = detail::constantSignal<6>(0.0);
        field = detail::boundedSignal(fieldRaw, 0.0, std::numeric_limits<double>::infinity());
    }
    const auto fieldFeedback = saturationFeedback(field);
    const auto measured = mTr > 0.0 ? detail::stateSignal<6>(states[voltageState], voltageState) :
                                      detail::inputSignal<6>(inputs, exciterVoltageInLocation);
    if (mTr > 0.0) {
        equations.mRates[voltageState] = detail::scaleSignal(
            detail::subtractSignals(detail::inputSignal<6>(inputs, exciterVoltageInLocation),
                                    measured),
            1.0 / mTr);
    }
    auto reference = detail::addSignals(detail::constantSignal<6>(Vref + vBias - 1.0),
                                        detail::inputSignal<6>(inputs, exciterVsetInLocation));
    reference = detail::addSignals(reference, detail::inputSignal<6>(inputs, exciterVssInLocation));
    reference =
        detail::addSignals(reference, detail::inputSignal<6>(inputs, exciterVuelInLocation));
    reference =
        detail::subtractSignals(reference, detail::inputSignal<6>(inputs, exciterVoelInLocation));
    const auto baseError = detail::subtractSignals(reference, measured);
    const double alpha = mTb > 0.0 ? mTc / mTb : 1.0;
    const auto lag = detail::stateSignal<6>(states[leadState], leadState);
    auto regulator = detail::stateSignal<6>(states[regulatorState], regulatorState);
    if (Ta == 0.0) {
        // Solve the direct regulator/washout loop when both TA and TF2 bypass.
        auto target = detail::subtractSignals(
            baseError, dampingFeedback(detail::constantSignal<6>(0.0), fieldFeedback, states));
        target = detail::addSignals(detail::scaleSignal(target, alpha),
                                    detail::scaleSignal(lag, 1.0 - alpha));
        double denominator = 1.0;
        if (!fieldFeedbackVariant() && mTf2 == 0.0 && mKf != 0.0) {
            denominator += Ka * alpha * mKf / mTf1;
        }
        regulator = detail::scaleSignal(target, Ka / denominator);
    } else {
        equations.mLower[regulatorState] = detail::constantSignal<6>(Vrmin);
        equations.mUpper[regulatorState] = detail::constantSignal<6>(Vrmax);
    }
    regulator = detail::boundedSignal(regulator, Vrmin, Vrmax);
    result.mFeedback = dampingFeedback(regulator, fieldFeedback, states);
    const auto error = detail::subtractSignals(baseError, result.mFeedback);
    const auto lead = detail::addSignals(detail::scaleSignal(error, alpha),
                                         detail::scaleSignal(lag, 1.0 - alpha));
    if (mTb > 0.0) {
        equations.mRates[leadState] =
            detail::scaleSignal(detail::subtractSignals(error, lag), 1.0 / mTb);
    }
    if (Ta > 0.0) {
        equations.mRates[regulatorState] =
            detail::scaleSignal(detail::subtractSignals(detail::scaleSignal(lead, Ka), regulator),
                                1.0 / Ta);
    }
    equations.mRates[fieldState] =
        detail::scaleSignal(detail::subtractSignals(regulator, fieldFeedback), 1.0 / mTe);
    if (!fieldFeedbackVariant() && mTf2 > 0.0) {
        equations.mRates[feedbackLagState] = detail::scaleSignal(
            detail::subtractSignals(regulator,
                                    detail::stateSignal<6>(states[feedbackLagState],
                                                           feedbackLagState)),
            1.0 / mTf2);
    }
    if (mKf != 0.0) {
        Signal drive = fieldFeedback;
        if (!fieldFeedbackVariant()) {
            drive = mTf2 > 0.0 ?
                detail::stateSignal<6>(states[feedbackLagState], feedbackLagState) :
                regulator;
        }
        equations.mRates[washoutState] =
            detail::scaleSignal(detail::subtractSignals(drive,
                                                        detail::stateSignal<6>(states[washoutState],
                                                                               washoutState)),
                                1.0 / mTf1);
    }
    equations.mOutput = field;
    return result;
}

ExciterIEEEX2::Evaluation ExciterIEEEX2::evaluateBlocks(const IOdata& inputs,
                                                        const double states[]) const
{
    return diagram(inputs, states).mEquations;
}

void ExciterIEEEX2::dynObjectInitializeB(const IOdata& inputs,
                                         const IOdata& desiredOutput,
                                         IOdata& fieldSet)
{
    validateInputs(inputs);
    if (desiredOutput.empty() || !std::isfinite(desiredOutput[0]) ||
        std::abs(desiredOutput[0]) > 1e20 || (fieldFeedbackVariant() && desiredOutput[0] < 0.0)) {
        throw InvalidParameterValue("IEEEX2/IEEX2A initial field voltage");
    }
    std::fill(m_state.begin(), m_state.end(), 0.0);
    const double field = desiredOutput[0];
    const double regulator = saturationFeedback(detail::constantSignal<6>(field)).value;
    if (!std::isfinite(regulator)) {
        throw InvalidParameterValue("IEEEX2/IEEX2A initial saturation feedback is nonfinite");
    }
    if (regulator < Vrmin - 1e-8 ||
        !adjustInitialUpperLimit(regulator, Vrmax, "Type 2 initial regulator output")) {
        throw InvalidParameterValue("IEEEX2/IEEX2A initial regulator output outside limits");
    }
    m_state[fieldState + 1] = field;
    m_state[voltageState + 1] = inputs[exciterVoltageInLocation];
    m_state[leadState + 1] = regulator / Ka;
    m_state[regulatorState + 1] = regulator;
    m_state[feedbackLagState + 1] = fieldFeedbackVariant() ? 0.0 : regulator;
    m_state[washoutState + 1] = regulator;
    vBias = inputs[exciterVoltageInLocation] + (regulator / Ka) - Vref -
        (inputs[exciterVsetInLocation] - 1.0) - inputs[exciterVssInLocation] -
        inputs[exciterVuelInLocation] + inputs[exciterVoelInLocation];
    finishInitialization(inputs, fieldSet);
}

double ExciterIEEEX2::explicitStepLimit() const
{
    return stepLimit({mTr, mTb, Ta, mTe, mTf1, fieldFeedbackVariant() ? 0.0 : mTf2});
}

bool ExciterIEEEX2::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}
bool ExciterIEEEX2::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING;
}

ExciterFeedbackData ExciterIEEEX2::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                      const IOdata& inputs,
                                                      const StateData& data,
                                                      const SolverMode& mode) const
{
    if (!providesLimiterFeedback(signal)) {
        return {};
    }
    const auto loc = offsets.getLocations(data, mode, this);
    return exportSignal(diagram(inputs, loc.diffStateLoc).mFeedback, data, mode);
}
}  // namespace griddyn::exciters
