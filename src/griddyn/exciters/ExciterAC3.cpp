/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ExciterAC3.h"

#include "ExciterESAC3A.h"
#include "ExciterEXAC3.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace griddyn::exciters {
namespace {
    constexpr index_t fieldState = 0;
    constexpr index_t voltageState = 1;
    constexpr index_t leadState = 2;
    constexpr index_t regulatorState = 3;
    constexpr index_t washoutState = 4;
}  // namespace

ExciterAC3Base::ExciterAC3Base(const std::string& name): detail::ExciterBlockDynamics<5>(name)
{
    Ka = 50.0;
    Ta = 0.02;
    Vrmax = 1.0;
    Vrmin = -1.0;
}
ExciterEXAC3::ExciterEXAC3(const std::string& name): ExciterAC3Base(name) {}
ExciterESAC3A::ExciterESAC3A(const std::string& name): ExciterAC3Base(name) {}

const ModelDescription& ExciterAC3Base::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterAC3Base>(
        "ExciterAC3Base",
        &Exciter::getModelDescription(),
        {parameter({"tr"}, &ExciterAC3Base::mTr, units::second, "Voltage filter"),
         parameter({"tb"}, &ExciterAC3Base::mTb, units::second, "Lead-lag denominator"),
         parameter({"tc"}, &ExciterAC3Base::mTc, units::second, "Lead-lag numerator"),
         parameter(
             {"vamax", "vrmax"}, &ExciterAC3Base::Vrmax, units::one, "Control-element upper limit"),
         parameter(
             {"vamin", "vrmin"}, &ExciterAC3Base::Vrmin, units::one, "Control-element lower limit"),
         parameter({"te"}, &ExciterAC3Base::mTe, units::second, "Exciter field time"),
         parameter({"kr"}, &ExciterAC3Base::mKr, units::one, "Self-excitation gain"),
         parameter({"kf"}, &ExciterAC3Base::mKf, units::one, "Low-level damping slope"),
         parameter({"tf"}, &ExciterAC3Base::mTf, units::second, "Damping washout time"),
         parameter({"kn"}, &ExciterAC3Base::mKn, units::one, "High-level damping slope"),
         parameter(
             {"efdn"}, &ExciterAC3Base::mEfdn, units::one, "Damping characteristic breakpoint"),
         parameter({"kc"}, &ExciterAC3Base::mKc, units::one, "Rectifier commuting factor"),
         parameter({"kd"}, &ExciterAC3Base::mKd, units::one, "Exciter loading factor"),
         parameter({"ke"}, &ExciterAC3Base::make, units::one, "Field resistance"),
         parameter({"e1"}, &ExciterAC3Base::mE1, units::one, "First saturation voltage"),
         parameter({"se1"}, &ExciterAC3Base::mSe1, units::one, "First saturation factor"),
         parameter({"e2"}, &ExciterAC3Base::mE2, units::one, "Second saturation voltage"),
         parameter({"se2"}, &ExciterAC3Base::mSe2, units::one, "Second saturation factor"),
         flag({"spdmlt"},
              &ExciterAC3Base::mSpeedMultiplier,
              "Multiply field output by rotor speed"),
         state({"ve"}, units::one, 1, "Exciter field voltage"),
         state({"vmeas"}, units::one, 2, "Measured terminal voltage"),
         state({"lead_lag"}, units::one, 3, "Regulator input lag"),
         state({"regulator"}, units::one, 4, "Control-element state"),
         state({"washout"}, units::one, 5, "Nonlinear damping washout")});
    return description;
}

const ModelDescription& ExciterEXAC3::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterEXAC3>(
        "ExciterEXAC3",
        &ExciterAC3Base::getModelDescription(),
        {parameter({"klv"}, &ExciterEXAC3::mKlv, units::one, "Minimum-excitation error gain"),
         parameter({"vlv"}, &ExciterEXAC3::mVlv, units::one, "Minimum-excitation reference"),
         parameter({"vfemax"}, &ExciterEXAC3::mVfemax, units::one, "Field integrator ceiling")});
    return description;
}

const ModelDescription& ExciterESAC3A::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterESAC3A>(
        "ExciterESAC3A",
        &ExciterAC3Base::getModelDescription(),
        {parameter({"vfemin", "vemin"}, &ExciterESAC3A::mVfemin, units::one, "Minimum VE"),
         parameter({"vfemax"}, &ExciterESAC3A::mVfemax, units::one, "Maximum VFE")});
    return description;
}

void ExciterAC3Base::copyParametersTo(ExciterAC3Base& target) const
{
    target.mTr = mTr;
    target.mTb = mTb;
    target.mTc = mTc;
    target.mTe = mTe;
    target.mKr = mKr;
    target.mKf = mKf;
    target.mTf = mTf;
    target.mKn = mKn;
    target.mEfdn = mEfdn;
    target.mKc = mKc;
    target.mKd = mKd;
    target.make = make;
    target.mE1 = mE1;
    target.mSe1 = mSe1;
    target.mE2 = mE2;
    target.mSe2 = mSe2;
    target.mSpeedMultiplier = mSpeedMultiplier;
    target.mSaturation = mSaturation;
}

CoreObject* ExciterEXAC3::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterEXAC3, Exciter>(this, object);
    if (result == nullptr) {
        return object;
    }
    copyParametersTo(*result);
    result->mKlv = mKlv;
    result->mVlv = mVlv;
    result->mVfemax = mVfemax;
    return result;
}
CoreObject* ExciterESAC3A::clone(CoreObject* object) const
{
    auto* result = cloneBase<ExciterESAC3A, Exciter>(this, object);
    if (result == nullptr) {
        return object;
    }
    copyParametersTo(*result);
    result->mVfemin = mVfemin;
    result->mVfemax = mVfemax;
    return result;
}

void ExciterAC3Base::set(std::string_view parameter, double value, units::unit unit)
{
    if (parameter == "spdmlt" && value != 0.0 && value != 1.0) {
        throw InvalidParameterValue("AC3 speed multiplier must be 0 or 1");
    }
    Exciter::set(parameter, value, unit);
}

void ExciterAC3Base::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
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
                               mTe,
                               mKr,
                               mKf,
                               mTf,
                               mKn,
                               mEfdn,
                               mKc,
                               mKd,
                               make,
                               mE1,
                               mSe1,
                               mE2,
                               mSe2,
                               minimumFieldVoltage(),
                               maximumFieldValue()}) {
        if (!std::isfinite(value)) {
            throw InvalidParameterValue("AC3 nonfinite parameter");
        }
    }
    if (mTr < 0.0 || mTb < 0.0 || mTc < 0.0 || Ka <= 0.0 || Ta < 0.0 || mTe <= 0.0 || mKr <= 0.0 ||
        mTf < 0.0 || (mTf == 0.0 && (mKf != 0.0 || mKn != 0.0)) || mKf < 0.0 || mKn < 0.0 ||
        mEfdn < 0.0 || mKc < 0.0 || mKd < 0.0 || Vrmin > Vrmax || minimumFieldVoltage() < 0.0 ||
        maximumFieldValue() <= 0.0 ||
        (!updatedVariant() && maximumFieldValue() <= minimumFieldVoltage()) ||
        (mTb == 0.0 && mTc != 0.0) || mSe1 < 0.0 || mSe2 < 0.0 ||
        (updatedVariant() && make <= 0.0)) {
        throw InvalidParameterValue("AC3 gains, time constants, field or regulator limits");
    }
    if (mSe2 == 0.0) {
        mSaturation.setType(utilities::Saturation::SaturationType::NONE);
    } else {
        double lowerVoltage = mE1;
        double upperVoltage = mE2;
        double lowerFeedback = mE1 * mSe1;
        double upperFeedback = mE2 * mSe2;
        if (lowerVoltage > upperVoltage) {
            std::swap(lowerVoltage, upperVoltage);
            std::swap(lowerFeedback, upperFeedback);
        }
        if (lowerVoltage < 0.0 || upperVoltage <= lowerVoltage || upperFeedback <= lowerFeedback) {
            throw InvalidParameterValue("AC3 saturation points must define an increasing curve");
        }
        mSaturation.setType(utilities::Saturation::SaturationType::CUTOFF_QUADRATIC);
        mSaturation.setParam(lowerVoltage, lowerFeedback, upperVoltage, upperFeedback);
    }
}

void ExciterEXAC3::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    if (!std::isfinite(mKlv) || !std::isfinite(mVlv) || mKlv < 0.0 || mVlv < 0.0) {
        throw InvalidParameterValue("EXAC3 minimum-excitation characteristic");
    }
    ExciterAC3Base::dynObjectInitializeA(time, flags);
}

ExciterAC3Base::Signal ExciterAC3Base::fieldFeedback(const Signal& field,
                                                     const IOdata& inputs) const
{
    const auto saturation = mSaturation.evaluate(field.value);
    return detail::addSignals(detail::applyFunction(field,
                                                    (make * field.value) + saturation.value,
                                                    make + saturation.derivative),
                              detail::scaleSignal(detail::inputSignal<5>(inputs,
                                                                         exciterXadIfdInLocation),
                                                  mKd));
}

ExciterAC3Base::Signal ExciterAC3Base::fieldUpperBound(const IOdata& inputs) const
{
    if (!updatedVariant()) {
        return detail::constantSignal<5>(maximumFieldValue());
    }
    const double target = maximumFieldValue() - (mKd * inputs[exciterXadIfdInLocation]);
    const double minimum = minimumFieldVoltage();
    if (target <= (make * minimum) + mSaturation(minimum)) {
        // Preserve the integrator floor if the current-dependent ceiling falls below it.
        return detail::constantSignal<5>(minimum);
    }
    double lower = minimum;
    double upper = std::max(minimum + 1.0, target / make);
    for (int iteration = 0; iteration < 60; ++iteration) {
        const double middle = 0.5 * (lower + upper);
        if ((make * middle) + mSaturation(middle) < target) {
            lower = middle;
        } else {
            upper = middle;
        }
    }
    const double voltage = 0.5 * (lower + upper);
    auto result = detail::constantSignal<5>(voltage);
    result.input[exciterXadIfdInLocation] =
        -mKd / (make + mSaturation.evaluate(voltage).derivative);
    return result;
}

ExciterAC3Base::Signal ExciterAC3Base::nonlinearFeedback(const Signal& fieldOutput) const
{
    if (fieldOutput.value <= mEfdn) {
        return detail::scaleSignal(fieldOutput, mKf);
    }
    return detail::addSignals(
        detail::constantSignal<5>(mKf * mEfdn),
        detail::scaleSignal(detail::subtractSignals(fieldOutput, detail::constantSignal<5>(mEfdn)),
                            mKn));
}

ExciterAC3Base::Signal ExciterEXAC3::minimumRegulatorInput(const Signal& field) const
{
    return detail::scaleSignal(detail::subtractSignals(detail::constantSignal<5>(mVlv), field),
                               mKlv);
}

ExciterAC3Base::Diagram ExciterAC3Base::diagram(const IOdata& inputs, const double states[]) const
{
    Diagram result;
    auto& equations = result.mEquations;
    equations.mLower[fieldState] = detail::constantSignal<5>(minimumFieldVoltage());
    equations.mUpper[fieldState] = fieldUpperBound(inputs);
    equations.mVariableLimit[fieldState] = updatedVariant();
    const auto field = detail::boundedSignal(detail::stateSignal<5>(states[fieldState], fieldState),
                                             equations.mLower[fieldState],
                                             equations.mUpper[fieldState]);
    const auto current = detail::inputSignal<5>(inputs, exciterXadIfdInLocation);
    auto rectifier = detail::constantSignal<5>(1.0);
    if (field.value > 1e-12) {
        rectifier = detail::rectifierFactorSignal(
            detail::divideSignals(detail::scaleSignal(current, mKc), field));
    } else if (mKc * current.value > 0.0) {
        rectifier = detail::constantSignal<5>(0.0);
    }
    const auto speed = mSpeedMultiplier ? detail::inputSignal<5>(inputs, exciterOmegaInLocation) :
                                          detail::constantSignal<5>(1.0);
    equations.mOutput = detail::multiplySignals(detail::multiplySignals(field, rectifier), speed);
    result.mFieldCurrent = fieldFeedback(field, inputs);
    const auto damping = nonlinearFeedback(equations.mOutput);
    const auto washout = detail::stateSignal<5>(states[washoutState], washoutState);
    if (mTf > 0.0) {
        result.mFeedback =
            detail::scaleSignal(detail::subtractSignals(damping, washout), 1.0 / mTf);
        equations.mRates[washoutState] =
            detail::scaleSignal(detail::subtractSignals(damping, washout), 1.0 / mTf);
    } else {
        result.mFeedback = detail::constantSignal<5>(0.0);
    }
    const auto measured = mTr > 0.0 ? detail::stateSignal<5>(states[voltageState], voltageState) :
                                      detail::inputSignal<5>(inputs, exciterVoltageInLocation);
    if (mTr > 0.0) {
        equations.mRates[voltageState] = detail::scaleSignal(
            detail::subtractSignals(detail::inputSignal<5>(inputs, exciterVoltageInLocation),
                                    measured),
            1.0 / mTr);
    }
    auto reference = detail::addSignals(detail::constantSignal<5>(Vref + vBias - 1.0),
                                        detail::inputSignal<5>(inputs, exciterVsetInLocation));
    reference = detail::addSignals(reference, detail::inputSignal<5>(inputs, exciterVssInLocation));
    reference =
        detail::subtractSignals(reference, detail::inputSignal<5>(inputs, exciterVoelInLocation));
    auto error = detail::subtractSignals(reference, measured);
    if (!updatedVariant()) {
        error = detail::addSignals(error, detail::inputSignal<5>(inputs, exciterVuelInLocation));
        error = detail::subtractSignals(error, result.mFeedback);
    }
    const double alpha = mTb > 0.0 ? mTc / mTb : 1.0;
    const auto lag = detail::stateSignal<5>(states[leadState], leadState);
    auto lead = detail::addSignals(detail::scaleSignal(error, alpha),
                                   detail::scaleSignal(lag, 1.0 - alpha));
    if (mTb > 0.0) {
        equations.mRates[leadState] =
            detail::scaleSignal(detail::subtractSignals(error, lag), 1.0 / mTb);
    }
    const auto minimum = updatedVariant() ? detail::inputSignal<5>(inputs, exciterVuelInLocation) :
                                            minimumRegulatorInput(equations.mOutput);
    if (minimum.value > lead.value) {
        lead = minimum;
    }
    if (updatedVariant()) {
        lead = detail::subtractSignals(lead, result.mFeedback);
    }
    auto regulator = Ta > 0.0 ? detail::stateSignal<5>(states[regulatorState], regulatorState) :
                                detail::scaleSignal(lead, Ka);
    regulator = detail::boundedSignal(regulator, Vrmin, Vrmax);
    if (Ta > 0.0) {
        equations.mLower[regulatorState] = detail::constantSignal<5>(Vrmin);
        equations.mUpper[regulatorState] = detail::constantSignal<5>(Vrmax);
        equations.mRates[regulatorState] =
            detail::scaleSignal(detail::subtractSignals(detail::scaleSignal(lead, Ka), regulator),
                                1.0 / Ta);
    }
    // The AC3 self-excitation source is KR*EFD, including rectifier loading.
    const auto source =
        detail::multiplySignals(regulator, detail::scaleSignal(equations.mOutput, mKr));
    equations.mRates[fieldState] =
        detail::scaleSignal(detail::subtractSignals(source, result.mFieldCurrent), 1.0 / mTe);
    return result;
}

ExciterAC3Base::Evaluation ExciterAC3Base::evaluateBlocks(const IOdata& inputs,
                                                          const double states[]) const
{
    return diagram(inputs, states).mEquations;
}

double ExciterAC3Base::solveFieldVoltage(double output, double fieldCurrent, double speed) const
{
    const double desired = output / speed;
    double lower = 0.0;
    double upper = std::max(1.0, desired + std::abs(mKc * fieldCurrent) + 1.0);
    for (int iteration = 0; iteration < 60; ++iteration) {
        const double voltage = 0.5 * (lower + upper);
        const double factor = detail::computeRectifierFactor(mKc * fieldCurrent / voltage).factor;
        if (voltage * factor < desired) {
            lower = voltage;
        } else {
            upper = voltage;
        }
    }
    return 0.5 * (lower + upper);
}

void ExciterAC3Base::dynObjectInitializeB(const IOdata& inputs,
                                          const IOdata& desiredOutput,
                                          IOdata& fieldSet)
{
    validateInputs(inputs);
    if (desiredOutput.empty() || !std::isfinite(desiredOutput[0]) || desiredOutput[0] <= 0.0 ||
        desiredOutput[0] > 1e20 || !std::isfinite(inputs[exciterXadIfdInLocation]) ||
        std::abs(inputs[exciterXadIfdInLocation]) > 1e20) {
        throw InvalidParameterValue(
            "AC3 initialization requires positive EFD and finite machine current");
    }
    const double speed = mSpeedMultiplier ? inputs[exciterOmegaInLocation] : 1.0;
    if (!std::isfinite(speed) || speed <= 0.0 || speed > 1e20) {
        throw InvalidParameterValue("AC3 initial speed multiplier");
    }
    const double output = desiredOutput[0];
    const double field = solveFieldVoltage(output, inputs[exciterXadIfdInLocation], speed);
    const double upper = fieldUpperBound(inputs).value;
    if (field < minimumFieldVoltage() - 1e-8 || field > upper + 1e-8) {
        throw InvalidParameterValue("AC3 initial field voltage violates its field/current limits");
    }
    const double fieldCurrent = fieldFeedback(detail::constantSignal<5>(field), inputs).value;
    const double regulator = fieldCurrent / (mKr * output);
    if (!std::isfinite(fieldCurrent) || !std::isfinite(regulator)) {
        throw InvalidParameterValue("AC3 initial field feedback or regulator output is nonfinite");
    }
    if (updatedVariant() &&
        (fieldCurrent > maximumFieldValue() + 1e-8 ||
         fieldFeedback(detail::constantSignal<5>(minimumFieldVoltage()), inputs).value >=
             maximumFieldValue())) {
        throw InvalidParameterValue("ESAC3A initial field voltage/current limits are incompatible");
    }
    if (regulator < Vrmin - 1e-8 ||
        !adjustInitialUpperLimit(regulator, Vrmax, "AC3 initial control-element output")) {
        throw InvalidParameterValue("AC3 initial regulator output violates limits");
    }
    const double gate = updatedVariant() ?
        inputs[exciterVuelInLocation] :
        minimumRegulatorInput(detail::constantSignal<5>(output)).value;
    if (gate > (regulator / Ka) + 1e-8) {
        throw InvalidParameterValue("AC3 initial minimum-excitation gate is incompatible with EFD");
    }
    std::fill(m_state.begin(), m_state.end(), 0.0);
    m_state[fieldState + 1] = field;
    m_state[voltageState + 1] = inputs[exciterVoltageInLocation];
    m_state[leadState + 1] = regulator / Ka;
    m_state[regulatorState + 1] = regulator;
    m_state[washoutState + 1] = nonlinearFeedback(detail::constantSignal<5>(output)).value;
    vBias = inputs[exciterVoltageInLocation] + (regulator / Ka) - Vref -
        (inputs[exciterVsetInLocation] - 1.0) - inputs[exciterVssInLocation] +
        inputs[exciterVoelInLocation];
    if (!updatedVariant()) {
        vBias -= inputs[exciterVuelInLocation];
    }
    finishInitialization(inputs, fieldSet);
}

double ExciterAC3Base::explicitStepLimit() const
{
    return stepLimit({mTr, mTb, Ta, mTe, mTf});
}
bool ExciterAC3Base::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}
bool ExciterAC3Base::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING ||
        signal == ExciterFeedbackSignal::FIELD_CURRENT;
}
ExciterFeedbackData ExciterAC3Base::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                       const IOdata& inputs,
                                                       const StateData& data,
                                                       const SolverMode& mode) const
{
    if (!providesLimiterFeedback(signal)) {
        return {};
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const auto signals = diagram(inputs, loc.diffStateLoc);
    return exportSignal(signal == ExciterFeedbackSignal::STABILIZING ? signals.mFeedback :
                                                                       signals.mFieldCurrent,
                        data,
                        mode);
}
}  // namespace griddyn::exciters
