/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#include "ExciterEXDC1.h"

#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <string>

namespace griddyn::exciters {
ExciterEXDC1::ExciterEXDC1(const std::string& name): detail::ExciterBlockDynamics<6>(name)
{
    Vrmax = 10.0;
    Vrmin = -10.0;
}
const ModelDescription& ExciterEXDC1::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterEXDC1>(
        "ExciterEXDC1",
        &Exciter::getModelDescription(),
        {parameter({"tr"}, &ExciterEXDC1::mTr, units::second, "Voltage transducer lag"),
         parameter({"ka"}, &ExciterEXDC1::mKa, units::one, "Regulator gain"),
         parameter({"ta"}, &ExciterEXDC1::mTa, units::second, "Regulator lag"),
         parameter({"tb"}, &ExciterEXDC1::mTb, units::second, "Lead-lag denominator"),
         parameter({"tc"}, &ExciterEXDC1::mTc, units::second, "Lead-lag numerator"),
         parameter({"ke"}, &ExciterEXDC1::make, units::one, "Exciter feedback slope"),
         parameter({"te"}, &ExciterEXDC1::mTe, units::second, "Field time constant"),
         parameter({"kf"}, &ExciterEXDC1::mKf, units::one, "Rate feedback gain"),
         parameter({"tf", "tf1"}, &ExciterEXDC1::mTf1, units::second, "First rate feedback lag"),
         parameter({"tf2"}, &ExciterEXDC1::mTf2, units::second, "Second rate feedback lag"),
         parameter({"e1"}, &ExciterEXDC1::mE1, units::one, "First saturation voltage"),
         parameter({"se1"}, &ExciterEXDC1::mSe1, units::one, "First saturation factor"),
         parameter({"e2"}, &ExciterEXDC1::mE2, units::one, "Second saturation voltage"),
         parameter({"se2"}, &ExciterEXDC1::mSe2, units::one, "Second saturation factor"),
         state({"vmeas"}, units::one, 1, "Sensed voltage"),
         state({"leadlag"}, units::one, 2, "Lead-lag memory"),
         state({"vr"}, units::one, 3, "Regulator output"),
         state({"internal_field"}, units::one, 4, "Field before speed scaling"),
         state({"vf"}, units::one, 5, "Rate feedback"),
         state({"vf2"}, units::one, 6, "Second feedback lag")});
    return description;
}
CoreObject* ExciterEXDC1::clone(CoreObject* object) const
{
    auto* copied = cloneBase<ExciterEXDC1, Exciter>(this, object);
    if (copied == nullptr) {
        return object;
    }
    copied->mTr = mTr;
    copied->mKa = mKa;
    copied->mTa = mTa;
    copied->mTb = mTb;
    copied->mTc = mTc;
    copied->make = make;
    copied->mTe = mTe;
    copied->mKf = mKf;
    copied->mTf1 = mTf1;
    copied->mTf2 = mTf2;
    copied->mE1 = mE1;
    copied->mSe1 = mSe1;
    copied->mE2 = mE2;
    copied->mSe2 = mSe2;
    copied->mEffectiveMaximum = mEffectiveMaximum;
    copied->mEffectiveMinimum = mEffectiveMinimum;
    copied->mSaturation = mSaturation;
    return copied;
}
void ExciterEXDC1::set(std::string_view parameterName, double value, units::unit unit)
{
    if (!isSetHandled(getModelDescription().trySet(*this, parameterName, value, unit))) {
        Exciter::set(parameterName, value, unit);
    }
}
void ExciterEXDC1::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    for (const double value : {mTr,
                               mKa,
                               mTa,
                               mTb,
                               mTc,
                               make,
                               mTe,
                               mKf,
                               mTf1,
                               mTf2,
                               mE1,
                               mSe1,
                               mE2,
                               mSe2,
                               Vrmax,
                               Vrmin}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("EXDC1 nonfinite parameter");
        }
    }
    if (mKa <= 0.0 || mTa <= 0.0 || mTe <= 0.0 || mTr < 0.0 || mTb < 0.0 || mTc < 0.0 ||
        (mTb == 0.0 && mTc != 0.0) || mTf1 < 0.0 || mTf2 < 0.0 || (mKf != 0.0 && mTf1 == 0.0) ||
        Vrmax < Vrmin || mSe1 < 0.0 || mSe2 < 0.0) {
        throw InvalidParameterValue("EXDC1 invalid gain, time constant, saturation, or limits");
    }
    mSaturation.setType(utilities::Saturation::SaturationType::NONE);
    if (mSe1 != 0.0 || mSe2 != 0.0) {
        if (mE1 <= 0.0 || mE2 <= mE1 || mE2 * mSe2 <= mE1 * mSe1) {
            throw InvalidParameterValue("EXDC1 invalid saturation points");
        }
        mSaturation.setType(utilities::Saturation::SaturationType::CUTOFF_QUADRATIC);
        mSaturation.setParam(mE1, mE1 * mSe1, mE2, mE2 * mSe2);
    }
    mEffectiveMaximum = Vrmax;
    mEffectiveMinimum = Vrmin;
}
ExciterEXDC1::Evaluation ExciterEXDC1::evaluateBlocks(const IOdata& inputs,
                                                      const double states[]) const
{
    Evaluation result;
    const auto measured = mTr > 0.0 ? detail::stateSignal<6>(states[0], 0) :
                                      detail::inputSignal<6>(inputs, exciterVoltageInLocation);
    const auto field = detail::stateSignal<6>(states[3], 3);
    const auto regulator = detail::boundedSignal(detail::stateSignal<6>(states[2], 2),
                                                 mEffectiveMinimum,
                                                 mEffectiveMaximum);
    const auto saturation =
        detail::applyFunction(field, mSaturation(field.value), mSaturation.deriv(field.value));
    const auto fieldRate = detail::scaleSignal(
        detail::subtractSignals(regulator,
                                detail::addSignals(detail::scaleSignal(field, make), saturation)),
        1.0 / mTe);
    result.mRates[3] = fieldRate;
    auto feedback = detail::constantSignal<6>(0.0);
    if (mKf != 0.0) {
        feedback = detail::stateSignal<6>(states[4], 4);
        result.mRates[4] =
            detail::scaleSignal(detail::subtractSignals(detail::scaleSignal(fieldRate, mKf),
                                                        feedback),
                                1.0 / mTf1);
        if (mTf2 > 0.0) {
            const auto filtered = detail::stateSignal<6>(states[5], 5);
            result.mRates[5] =
                detail::scaleSignal(detail::subtractSignals(feedback, filtered), 1.0 / mTf2);
            feedback = filtered;
        }
    }
    auto reference = detail::addSignals(detail::constantSignal<6>(Vref + vBias - 1.0),
                                        detail::inputSignal<6>(inputs, exciterVsetInLocation));
    for (const auto input : {exciterVssInLocation, exciterVuelInLocation, exciterVoelInLocation}) {
        reference = detail::addSignals(reference, detail::inputSignal<6>(inputs, input));
    }
    const auto error =
        detail::subtractSignals(detail::subtractSignals(reference, measured), feedback);
    auto compensated = error;
    if (mTb > 0.0) {
        const auto memory = detail::stateSignal<6>(states[1], 1);
        result.mRates[1] = detail::scaleSignal(detail::subtractSignals(error, memory), 1.0 / mTb);
        compensated = detail::addSignals(detail::scaleSignal(error, mTc / mTb),
                                         detail::scaleSignal(memory, 1.0 - (mTc / mTb)));
    }
    if (mTr > 0.0) {
        result.mRates[0] = detail::scaleSignal(
            detail::subtractSignals(detail::inputSignal<6>(inputs, exciterVoltageInLocation),
                                    measured),
            1.0 / mTr);
    }
    result.mRates[2] =
        detail::scaleSignal(detail::subtractSignals(detail::scaleSignal(compensated, mKa),
                                                    regulator),
                            1.0 / mTa);
    result.mLower[2] = detail::constantSignal<6>(mEffectiveMinimum);
    result.mUpper[2] = detail::constantSignal<6>(mEffectiveMaximum);
    result.mOutput =
        detail::multiplySignals(field, detail::inputSignal<6>(inputs, exciterOmegaInLocation));
    return result;
}
void ExciterEXDC1::dynObjectInitializeB(const IOdata& inputs,
                                        const IOdata& desired,
                                        IOdata& fieldSet)
{
    validateInputs(inputs);
    const double speed = inputs[exciterOmegaInLocation];
    if (desired.empty() || !std::isfinite(desired[0]) || !std::isfinite(speed) || speed <= 0.0) {
        throw InvalidParameterValue("EXDC1 invalid initial field or speed");
    }
    const double field = desired[0] / speed;
    const double regulator = (make * field) + mSaturation(field);
    if (!adjustInitialUpperLimit(regulator, mEffectiveMaximum, "EXDC1 initial regulator output")) {
        throw InvalidParameterValue("EXDC1 initial regulator output above limit");
    }
    double negativeMinimum = -mEffectiveMinimum;
    if (!adjustInitialUpperLimit(-regulator,
                                 negativeMinimum,
                                 "EXDC1 initial regulator lower limit")) {
        throw InvalidParameterValue("EXDC1 initial regulator output below limit");
    }
    mEffectiveMinimum = -negativeMinimum;
    std::fill(m_state.begin(), m_state.end(), 0.0);
    m_state[1] = inputs[exciterVoltageInLocation];
    m_state[2] = regulator / mKa;
    m_state[3] = regulator;
    m_state[4] = field;
    const double external = inputs[exciterVssInLocation] + inputs[exciterVuelInLocation] +
        inputs[exciterVoelInLocation];
    vBias = m_state[1] + m_state[2] - Vref - (inputs[exciterVsetInLocation] - 1.0) - external;
    finishInitialization(inputs, fieldSet);
}
double ExciterEXDC1::explicitStepLimit() const
{
    return stepLimit({mTr, mTa, mTb, mTe, mTf1, mTf2});
}
bool ExciterEXDC1::supportsLimiterSignal([[maybe_unused]] ExciterLimiterSignal signal) const
{
    return true;
}
}  // namespace griddyn::exciters
