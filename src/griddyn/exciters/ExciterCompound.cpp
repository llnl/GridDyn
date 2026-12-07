/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ExciterCompound.h"

#include "ExciterEXST2.h"
#include "ExciterEXST2A.h"
#include "ExciterIEEEX3.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>

namespace griddyn::exciters {
namespace {
    constexpr index_t fieldState = 0;
    constexpr index_t voltageState = 1;
    constexpr index_t regulatorState = 2;
    constexpr index_t feedbackState = 3;
    constexpr index_t leadState = 4;
}  // namespace

ExciterCompound::ExciterCompound(const std::string& name, Coupling coupling):
    detail::ExciterBlockDynamics<5>(name), mCoupling(coupling)
{
    Ka = 50.0;
    Ta = 0.04;
    Vrmax = 5.0;
    Vrmin = -5.0;
    if (coupling == Coupling::IEEE_X3) {
        mKp = 4.0;
        mKi = 0.1;
    }
}
ExciterIEEEX3::ExciterIEEEX3(const std::string& name): ExciterCompound(name, Coupling::IEEE_X3) {}
ExciterEXST2::ExciterEXST2(const std::string& name): ExciterCompound(name, Coupling::ST2) {}
ExciterEXST2A::ExciterEXST2A(const std::string& name): ExciterCompound(name, Coupling::ST2A) {}

const ModelDescription& ExciterCompound::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterCompound>(
        "ExciterCompound",
        &Exciter::getModelDescription(),
        {parameter({"tr"}, &ExciterCompound::mTr, units::second, "Sensing-voltage transducer"),
         parameter({"te"}, &ExciterCompound::mTe, units::second, "Field time constant"),
         parameter({"ke"}, &ExciterCompound::make, units::one, "Field resistance coefficient"),
         parameter({"kf"}, &ExciterCompound::mKf, units::one, "Stabilizing washout gain"),
         parameter({"tf"}, &ExciterCompound::mTf, units::second, "Stabilizing washout time"),
         parameter({"kp"}, &ExciterCompound::mKp, units::one, "Potential-source gain"),
         parameter({"ki"}, &ExciterCompound::mKi, units::one, "Current-source gain"),
         state({"uf"}, units::one, 1, "Field state"),
         state({"vmeas"}, units::one, 2, "Voltage transducer"),
         state({"vr"}, units::one, 3, "Regulator output"),
         state({"wf"}, units::one, 4, "Field washout lag"),
         state({"lead_lag"}, units::one, 5, "ST2 input lag")});
    return description;
}
const ModelDescription& ExciterIEEEX3::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterIEEEX3>(
        "ExciterIEEEX3",
        &ExciterCompound::getModelDescription(),
        {parameter({"vbmax"}, &ExciterIEEEX3::mVbmax, units::one, "Source ceiling")});
    return description;
}
const ModelDescription& ExciterEXST2::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterEXST2>(
        "ExciterEXST2",
        &ExciterCompound::getModelDescription(),
        {parameter({"kc"}, &ExciterEXST2::mKc, units::one, "Rectifier regulation factor"),
         parameter({"efdmax"}, &ExciterEXST2::mEfdmax, units::one, "Field ceiling"),
         parameter({"tb"}, &ExciterEXST2::mTb, units::second, "Lead-lag denominator"),
         parameter({"tc"}, &ExciterEXST2::mTc, units::second, "Lead-lag numerator")});
    return description;
}
const ModelDescription& ExciterEXST2A::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterEXST2A>(
        "ExciterEXST2A",
        &ExciterCompound::getModelDescription(),
        {parameter({"kc"}, &ExciterEXST2A::mKc, units::one, "Rectifier regulation factor"),
         parameter({"efdmax"}, &ExciterEXST2A::mEfdmax, units::one, "Field ceiling"),
         parameter({"tb"}, &ExciterEXST2A::mTb, units::second, "Lead-lag denominator"),
         parameter({"tc"}, &ExciterEXST2A::mTc, units::second, "Lead-lag numerator")});
    return description;
}
void ExciterCompound::copyParametersTo(ExciterCompound& target) const
{
    target.mTr = mTr;
    target.mTe = mTe;
    target.make = make;
    target.mKf = mKf;
    target.mTf = mTf;
    target.mKp = mKp;
    target.mKi = mKi;
    target.mKc = mKc;
    target.mEfdmax = mEfdmax;
    target.mVbmax = mVbmax;
    target.mTb = mTb;
    target.mTc = mTc;
}
CoreObject* ExciterIEEEX3::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterIEEEX3, Exciter>(this, object);
    if (result != nullptr) {
        copyParametersTo(*result);
    }
    return result == nullptr ? object : result;
}
CoreObject* ExciterEXST2::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterEXST2, Exciter>(this, object);
    if (result != nullptr) {
        copyParametersTo(*result);
    }
    return result == nullptr ? object : result;
}
CoreObject* ExciterEXST2A::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterEXST2A, Exciter>(this, object);
    if (result != nullptr) {
        copyParametersTo(*result);
    }
    return result == nullptr ? object : result;
}
void ExciterCompound::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    for (const double value : {Vref,
                               Ka,
                               Ta,
                               Vrmax,
                               Vrmin,
                               mTr,
                               mTe,
                               make,
                               mKf,
                               mTf,
                               mKp,
                               mKi,
                               mKc,
                               mEfdmax,
                               mVbmax,
                               mTb,
                               mTc}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("compound exciter nonfinite parameter");
        }
    }
    if (Ka <= 0.0 || Ta < 0.0 || Vrmin > Vrmax || mTr < 0.0 || mTe <= 0.0 || mTf <= 0.0 ||
        mKf < 0.0 || mKp < 0.0 || mKi < 0.0 || mKc < 0.0 || mEfdmax <= 0.0 || mVbmax <= 0.0 ||
        mTb < 0.0 || mTc < 0.0 || (mTb == 0.0 && mTc != 0.0)) {
        throw InvalidParameterValue("compound exciter gains, time constants, or limits");
    }
}
ExciterCompound::Signal ExciterCompound::sourceVoltage(const IOdata& inputs) const
{
    if (mCoupling != Coupling::IEEE_X3 && mKp == 0.0 && mKi == 0.0) {
        return detail::constantSignal<5>(1.0);
    }
    const auto source = detail::computeRectifierData(
        inputs, mKp, mKi, mKc, 0.0, 0.0, std::numeric_limits<double>::infinity());
    auto voltage = detail::constantSignal<5>(source.voltage);
    constexpr std::array<index_t, 5> indices{exciterIdInLocation,
                                             exciterIqInLocation,
                                             exciterVdInLocation,
                                             exciterVqInLocation,
                                             exciterXadIfdInLocation};
    for (std::size_t index = 0; index < indices.size(); ++index) {
        voltage.input[indices[index]] = source.derivatives[index];
    }
    if (mCoupling == Coupling::IEEE_X3) {
        const auto current =
            detail::scaleSignal(detail::inputSignal<5>(inputs, exciterXadIfdInLocation), 0.78);
        voltage =
            detail::sqrtSignal(detail::subtractSignals(detail::multiplySignals(voltage, voltage),
                                                       detail::multiplySignals(current, current)));
        voltage = detail::boundedSignal(voltage, 0.0, mVbmax);
    }
    return voltage;
}
ExciterCompound::Signal ExciterCompound::stabilizingFeedback(const double states[]) const
{
    const auto field = detail::boundedSignal(detail::stateSignal<5>(states[fieldState], fieldState),
                                             0.0,
                                             fieldCeiling());
    return detail::scaleSignal(detail::subtractSignals(field,
                                                       detail::stateSignal<5>(states[feedbackState],
                                                                              feedbackState)),
                               mKf / mTf);
}
double ExciterCompound::fieldCeiling() const
{
    return mCoupling == Coupling::IEEE_X3 ? std::numeric_limits<double>::infinity() : mEfdmax;
}
ExciterCompound::Evaluation ExciterCompound::evaluateBlocks(const IOdata& inputs,
                                                            const double states[]) const
{
    Evaluation result;
    const auto field = detail::boundedSignal(detail::stateSignal<5>(states[fieldState], fieldState),
                                             0.0,
                                             fieldCeiling());
    result.mLower[fieldState] = detail::constantSignal<5>(0.0);
    result.mUpper[fieldState] = detail::constantSignal<5>(fieldCeiling());
    const auto measured = mTr > 0.0 ? detail::stateSignal<5>(states[voltageState], voltageState) :
                                      detail::inputSignal<5>(inputs, exciterVoltageInLocation);
    if (mTr > 0.0) {
        result.mRates[voltageState] = detail::scaleSignal(
            detail::subtractSignals(detail::inputSignal<5>(inputs, exciterVoltageInLocation),
                                    measured),
            1.0 / mTr);
    }
    const auto washout = detail::stateSignal<5>(states[feedbackState], feedbackState);
    result.mRates[feedbackState] =
        detail::scaleSignal(detail::subtractSignals(field, washout), 1.0 / mTf);
    auto reference = detail::addSignals(detail::constantSignal<5>(Vref + vBias - 1.0),
                                        detail::inputSignal<5>(inputs, exciterVsetInLocation));
    reference = detail::addSignals(reference, detail::inputSignal<5>(inputs, exciterVssInLocation));
    reference =
        detail::addSignals(reference, detail::inputSignal<5>(inputs, exciterVuelInLocation));
    reference =
        detail::subtractSignals(reference, detail::inputSignal<5>(inputs, exciterVoelInLocation));
    const auto error = detail::subtractSignals(detail::subtractSignals(reference, measured),
                                               stabilizingFeedback(states));
    auto drive = error;
    if (mTb > 0.0) {
        const auto lag = detail::stateSignal<5>(states[leadState], leadState);
        const double ratio = mTc / mTb;
        drive = detail::addSignals(detail::scaleSignal(error, ratio),
                                   detail::scaleSignal(lag, 1.0 - ratio));
        result.mRates[leadState] =
            detail::scaleSignal(detail::subtractSignals(error, lag), 1.0 / mTb);
    }
    auto regulator = Ta > 0.0 ? detail::stateSignal<5>(states[regulatorState], regulatorState) :
                                detail::scaleSignal(drive, Ka);
    if (Ta > 0.0) {
        result.mLower[regulatorState] = detail::constantSignal<5>(Vrmin);
        result.mUpper[regulatorState] = detail::constantSignal<5>(Vrmax);
        result.mRates[regulatorState] =
            detail::scaleSignal(detail::subtractSignals(detail::scaleSignal(drive, Ka), regulator),
                                1.0 / Ta);
    }
    regulator = detail::boundedSignal(regulator, Vrmin, Vrmax);
    const auto source = sourceVoltage(inputs);
    const auto excitation = mCoupling == Coupling::ST2A ?
        detail::multiplySignals(regulator, source) :
        detail::addSignals(regulator, source);
    result.mRates[fieldState] =
        detail::scaleSignal(detail::subtractSignals(excitation, detail::scaleSignal(field, make)),
                            1.0 / mTe);
    result.mOutput = field;
    return result;
}
void ExciterCompound::dynObjectInitializeB(const IOdata& inputs,
                                           const IOdata& desiredOutput,
                                           IOdata& fieldSet)
{
    validateInputs(inputs);
    if (mCoupling == Coupling::IEEE_X3 || mKp != 0.0 || mKi != 0.0) {
        for (const auto index : {exciterIdInLocation,
                                 exciterIqInLocation,
                                 exciterVdInLocation,
                                 exciterVqInLocation,
                                 exciterXadIfdInLocation}) {
            if (!std::isfinite(inputs[index]) || std::abs(inputs[index]) > 1e20) {
                throw InvalidParameterValue(
                    "compound exciter requires machine dq and field signals");
            }
        }
    }
    if (desiredOutput.empty() || !std::isfinite(desiredOutput[0]) ||
        std::abs(desiredOutput[0]) > 1e20) {
        throw InvalidParameterValue("compound exciter initial field voltage");
    }
    const double field = desiredOutput[0];
    if (field < 0.0 ||
        (mCoupling != Coupling::IEEE_X3 &&
         !adjustInitialUpperLimit(field, mEfdmax, "ST2 initial field output"))) {
        throw InvalidParameterValue("compound exciter initial field violates limits");
    }
    const double source = sourceVoltage(inputs).value;
    if (!std::isfinite(source) || (mCoupling == Coupling::ST2A && source <= 1e-12)) {
        throw InvalidParameterValue("compound exciter initial source voltage is unavailable");
    }
    const double regulator =
        mCoupling == Coupling::ST2A ? make * field / source : (make * field) - source;
    if (!std::isfinite(regulator) || regulator < Vrmin - 1e-8 ||
        !adjustInitialUpperLimit(regulator, Vrmax, "Compound initial regulator")) {
        throw InvalidParameterValue("compound exciter initial regulator violates limits");
    }
    const double error = regulator / Ka;
    m_state[1] = field;
    m_state[2] = inputs[exciterVoltageInLocation];
    m_state[3] = regulator;
    m_state[4] = field;
    m_state[5] = error;
    vBias = error + inputs[exciterVoltageInLocation] - Vref -
        (inputs[exciterVsetInLocation] - 1.0) - inputs[exciterVssInLocation] -
        inputs[exciterVuelInLocation] + inputs[exciterVoelInLocation];
    finishInitialization(inputs, fieldSet);
}
double ExciterCompound::explicitStepLimit() const
{
    return stepLimit({mTr, mTe, Ta, mTf, mTb});
}
double ExciterCompound::inputStepLimit(const IOdata& inputs) const
{
    // Time constants alone miss the fast field/washout loop when TA is bypassed.
    // Bound absolute row sums of the unclipped field/regulator/washout subsystem.
    // The feedforward voltage transducer is covered by its own time-constant cap.
    // Clipping only removes these couplings, so the bound covers limiter release too.
    const double sourceGain =
        mCoupling == Coupling::ST2A ? std::abs(sourceVoltage(inputs).value) : 1.0;
    const double lead = mTb > 0.0 ? mTc / mTb : 1.0;
    const double feedback = mKf / mTf;
    const double regulatorCoupling = Ka * ((2.0 * lead * feedback) + std::abs(1.0 - lead));
    double fastest = 2.0 / mTf;
    if (Ta > 0.0) {
        fastest = std::max(fastest, (1.0 + regulatorCoupling) / Ta);
        fastest = std::max(fastest, (std::abs(make) + sourceGain) / mTe);
    } else {
        fastest = std::max(fastest, (std::abs(make) + (sourceGain * regulatorCoupling)) / mTe);
    }
    if (mTb > 0.0) {
        fastest = std::max(fastest, (1.0 + (2.0 * feedback)) / mTb);
    }
    return std::min(explicitStepLimit(), 0.2 / fastest);
}
bool ExciterCompound::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}
bool ExciterCompound::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING;
}
ExciterFeedbackData ExciterCompound::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                        const IOdata& /*inputs*/,
                                                        const StateData& data,
                                                        const SolverMode& mode) const
{
    if (!providesLimiterFeedback(signal)) {
        return {};
    }
    const auto loc = offsets.getLocations(data, mode, this);
    return exportSignal(stabilizingFeedback(loc.diffStateLoc), data, mode);
}
}  // namespace griddyn::exciters
