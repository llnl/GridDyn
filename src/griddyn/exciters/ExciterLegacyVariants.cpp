/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "ExciterLegacyVariants.h"

#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>

namespace griddyn::exciters {
namespace {
    using detail::addSignals;
    using detail::boundedSignal;
    using detail::constantSignal;
    using detail::ExciterBlockEvaluation;
    using detail::ExciterSignal;
    using detail::inputSignal;
    using detail::scaleSignal;
    using detail::sqrtSignal;
    using detail::stateSignal;
    using detail::subtractSignals;
    constexpr index_t dcField = 0;
    constexpr index_t dcRegulator = 1;
    constexpr index_t dcWashout = 2;
    constexpr index_t acVoltage = 0;
    constexpr index_t acLead = 1;
    constexpr index_t acRegulator = 2;
    constexpr index_t acField = 3;
    constexpr index_t acWashout = 4;
    constexpr index_t bbVoltage = 0;
    constexpr index_t bbLead = 1;
    constexpr index_t bbFeedback = 2;
    constexpr double initialTolerance = 1e-8;

    template<std::size_t Size>
    ExciterSignal<Size> voltageError(const IOdata& inputs,
                                     double reference,
                                     const ExciterSignal<Size>& measured,
                                     bool vssAtInput = true)
    {
        auto error = addSignals(constantSignal<Size>(reference - 1.0),
                                inputSignal<Size>(inputs, exciterVsetInLocation));
        error = subtractSignals(error, measured);
        error = addSignals(error, inputSignal<Size>(inputs, exciterVuelInLocation));
        error = subtractSignals(error, inputSignal<Size>(inputs, exciterVoelInLocation));
        if (vssAtInput) {
            error = addSignals(error, inputSignal<Size>(inputs, exciterVssInLocation));
        }
        return error;
    }

    template<std::size_t Size>
    ExciterSignal<Size> lag(const ExciterSignal<Size>& input,
                            const double states[],
                            index_t slot,
                            double time,
                            ExciterBlockEvaluation<Size>& equations)
    {
        if (time == 0.0) {
            return input;
        }
        const auto stored = stateSignal<Size>(states[slot], slot);
        equations.mRates[slot] = scaleSignal(subtractSignals(input, stored), 1.0 / time);
        return stored;
    }

    template<std::size_t Size>
    ExciterSignal<Size> leadLag(const ExciterSignal<Size>& input,
                                const double states[],
                                index_t slot,
                                double leadTime,
                                double lagTime,
                                ExciterBlockEvaluation<Size>& equations)
    {
        if (lagTime == 0.0 || leadTime == lagTime) {
            return input;
        }
        const auto stored = lag(input, states, slot, lagTime, equations);
        return addSignals(stored, scaleSignal(subtractSignals(input, stored), leadTime / lagTime));
    }

    template<std::size_t Size>
    ExciterSignal<Size> regulator(const ExciterSignal<Size>& target,
                                  const double states[],
                                  index_t slot,
                                  double time,
                                  double minimum,
                                  double maximum,
                                  ExciterBlockEvaluation<Size>& equations)
    {
        if (time == 0.0) {
            return boundedSignal(target, minimum, maximum);
        }
        const auto stored = lag(target, states, slot, time, equations);
        equations.mLower[slot] = constantSignal<Size>(minimum);
        equations.mUpper[slot] = constantSignal<Size>(maximum);
        return boundedSignal(stored, minimum, maximum);
    }

    template<std::size_t Size>
    ExciterSignal<Size> washout(const ExciterSignal<Size>& source,
                                const double states[],
                                index_t slot,
                                double gain,
                                double time,
                                ExciterBlockEvaluation<Size>& equations)
    {
        if (time == 0.0) {
            return constantSignal<Size>(0.0);
        }
        const auto stored = lag(source, states, slot, time, equations);
        return scaleSignal(subtractSignals(source, stored), gain / time);
    }

    void configureSaturation(utilities::Saturation& curve,
                             double firstVoltage,
                             double firstFactor,
                             double secondVoltage,
                             double secondFactor)
    {
        curve.setType(utilities::Saturation::SaturationType::NONE);
        if (firstFactor == 0.0 && secondFactor == 0.0) {
            return;
        }
        double firstPoint = firstVoltage * firstFactor;
        double secondPoint = secondVoltage * secondFactor;
        if (firstVoltage > secondVoltage) {
            std::swap(firstVoltage, secondVoltage);
            std::swap(firstPoint, secondPoint);
        }
        if (firstVoltage < 0.0 || secondVoltage <= firstVoltage || secondPoint <= firstPoint) {
            throw InvalidParameterValue(
                "exciter saturation points must define an increasing curve");
        }
        curve.setType(utilities::Saturation::SaturationType::CUTOFF_QUADRATIC);
        curve.setParam(firstVoltage, firstPoint, secondVoltage, secondPoint);
    }

    double initialField(const IOdata& desired)
    {
        if (desired.empty() || !std::isfinite(desired[0]) || std::abs(desired[0]) > 1e20) {
            throw InvalidParameterValue("exciter requires a finite initial field voltage");
        }
        return desired[0];
    }

    bool validSignal(double value)
    {
        return std::isfinite(value) && std::abs(value) < 1e20;
    }
}  // namespace

ExciterIEET1A::ExciterIEET1A(const std::string& objName): ExciterBlockDynamics(objName)
{
    Ka = 200.0;
    Ta = 0.02;
    Vrmax = 5.0;
    Vrmin = -5.0;
}

const ModelDescription& ExciterIEET1A::getModelDescription() const
{
    using P = Parameters;
    static const auto description = ModelDescription::define<ExciterIEET1A>(
        "ExciterIEET1A",
        &Exciter::getModelDescription(),
        {parameter({"ke"},
                   &ExciterIEET1A::params,
                   &P::Ke,
                   units::one,
                   "Field resistance; zero initializes it"),
         parameter({"te"},
                   &ExciterIEET1A::params,
                   &P::Te,
                   units::s,
                   "Exciter time",
                   parameterValidators::positive),
         parameter({"kf"}, &ExciterIEET1A::params, &P::Kf, units::one, "Rate feedback gain"),
         parameter({"tf"},
                   &ExciterIEET1A::params,
                   &P::Tf,
                   units::s,
                   "Rate feedback time",
                   parameterValidators::nonnegative),
         parameter(
             {"efdmin"}, &ExciterIEET1A::params, &P::Efdmin, units::one, "Minimum field output"),
         parameter({"e1"}, &ExciterIEET1A::params, &P::E1, units::one, "First saturation voltage"),
         parameter({"se1"},
                   &ExciterIEET1A::params,
                   &P::Se1,
                   units::one,
                   "First saturation factor",
                   parameterValidators::nonnegative),
         parameter({"efdmax", "e2"},
                   &ExciterIEET1A::params,
                   &P::Efdmax,
                   units::one,
                   "Maximum field output and second saturation voltage"),
         parameter({"se2"},
                   &ExciterIEET1A::params,
                   &P::Se2,
                   units::one,
                   "Second saturation factor",
                   parameterValidators::nonnegative),
         state({"efd"}, units::one, 0, "Limited field output"),
         localState("ke_effective", &ExciterIEET1A::effectiveKe),
         localState("vrmin_effective", &ExciterIEET1A::effectiveVrmin),
         localState("vrmax_effective", &ExciterIEET1A::effectiveVrmax),
         state({"ve"}, units::one, dcField + 1, "Internal field voltage"),
         state({"vr"}, units::one, dcRegulator + 1, "Voltage regulator lag"),
         state({"washout"}, units::one, dcWashout + 1, "Rate feedback lag")});
    return description;
}

CoreObject* ExciterIEET1A::clone(CoreObject* object) const
{
    auto* copy = cloneBase<ExciterIEET1A, Exciter>(this, object);
    if (copy != nullptr) {
        copy->params = params;
        copy->effectiveKe = effectiveKe;
        copy->effectiveVrmin = effectiveVrmin;
        copy->effectiveVrmax = effectiveVrmax;
        copy->saturation = saturation;
    }
    return copy == nullptr ? object : copy;
}

void ExciterIEET1A::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    if (Ka <= 0.0 || Ta < 0.0 || params.Efdmax < params.Efdmin ||
        (params.Tf == 0.0 && params.Kf != 0.0)) {
        throw InvalidParameterValue("IEET1A gains, times, or limits");
    }
    configureSaturation(saturation, params.E1, params.Se1, params.Efdmax, params.Se2);
    if ((Vrmax == 0.0 && params.Efdmax <= 0.0) || (Vrmax != 0.0 && Vrmax < Vrmin)) {
        throw InvalidParameterValue("IEET1A regulator limits");
    }
}

ExciterIEET1A::Signal ExciterIEET1A::feedback(const Signal& field) const
{
    const auto sat = saturation.evaluate(field.value);
    return applyFunction(field,
                         (effectiveKe * field.value) + sat.value,
                         effectiveKe + sat.derivative);
}

ExciterIEET1A::Evaluation ExciterIEET1A::evaluateBlocks(const IOdata& inputs,
                                                        const double states[]) const
{
    Evaluation result;
    const auto field = stateSignal<3>(states[dcField], dcField);
    const auto fieldFeedback = feedback(field);
    const auto rateFeedback =
        washout(fieldFeedback, states, dcWashout, params.Kf, params.Tf, result);
    const auto error =
        voltageError(inputs, Vref + vBias, inputSignal<3>(inputs, exciterVoltageInLocation));
    const auto voltage = regulator(scaleSignal(subtractSignals(error, rateFeedback), Ka),
                                   states,
                                   dcRegulator,
                                   Ta,
                                   effectiveVrmin,
                                   effectiveVrmax,
                                   result);
    result.mRates[dcField] = scaleSignal(subtractSignals(voltage, fieldFeedback), 1.0 / params.Te);
    result.mOutput = boundedSignal(field, params.Efdmin, params.Efdmax);
    return result;
}

void ExciterIEET1A::dynObjectInitializeB(const IOdata& inputs,
                                         const IOdata& desired,
                                         IOdata& fields)
{
    validateInputs(inputs);
    const double field = initialField(desired);
    // Same automatic DC regulator convention as IEET5A. The zero-ceiling Base.dyr record
    // gives 3.46 * (1 + 0.498) = 5.18308, also recorded explicitly on the adjacent units.
    effectiveVrmax = Vrmax == 0.0 ? params.Efdmax * (std::max(0.0, params.Ke) + params.Se2) : Vrmax;
    effectiveVrmin = Vrmax == 0.0 ? -effectiveVrmax : Vrmin;
    effectiveKe = params.Ke;
    if (effectiveKe == 0.0) {
        if (field <= 0.0) {
            throw InvalidParameterValue("IEET1A automatic KE requires positive initial field");
        }
        effectiveKe = ((0.1 * effectiveVrmax) - saturation(field)) / field;
    }
    const double voltage = feedback(constantSignal<3>(field)).value;
    if (field < params.Efdmin - initialTolerance || field > params.Efdmax + initialTolerance ||
        !std::isfinite(voltage) || voltage < effectiveVrmin - initialTolerance ||
        !adjustInitialUpperLimit(voltage, effectiveVrmax, "IEET1A initial regulator voltage")) {
        throw InvalidParameterValue("IEET1A initial field or regulator voltage outside limits");
    }
    m_state[dcField + 1] = field;
    m_state[dcRegulator + 1] = voltage;
    m_state[dcWashout + 1] = voltage;
    vBias = (voltage / Ka) -
        voltageError(inputs, Vref, inputSignal<3>(inputs, exciterVoltageInLocation)).value;
    finishInitialization(inputs, fields);
}

double ExciterIEET1A::explicitStepLimit() const
{
    return stepLimit({Ta, params.Te, params.Tf});
}

bool ExciterIEET1A::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}

bool ExciterIEET1A::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING;
}

ExciterFeedbackData ExciterIEET1A::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                      const IOdata& /*inputs*/,
                                                      const StateData& data,
                                                      const SolverMode& mode) const
{
    if (!providesLimiterFeedback(signal)) {
        return {};
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const auto field = stateSignal<3>(loc.diffStateLoc[dcField], dcField);
    const auto stored = stateSignal<3>(loc.diffStateLoc[dcWashout], dcWashout);
    return exportSignal(params.Tf == 0.0 ? constantSignal<3>(0.0) :
                                           scaleSignal(subtractSignals(feedback(field), stored),
                                                       params.Kf / params.Tf),
                        data,
                        mode);
}

ExciterEXAC1A::ExciterEXAC1A(const std::string& objName): ExciterBlockDynamics(objName)
{
    Ka = 400.0;
    Ta = 0.02;
    Vrmax = 7.3;
    Vrmin = -6.6;
}

const ModelDescription& ExciterEXAC1A::getModelDescription() const
{
    using P = Parameters;
    static const auto description = ModelDescription::define<ExciterEXAC1A>(
        "ExciterEXAC1A",
        &Exciter::getModelDescription(),
        {parameter({"tr"},
                   &ExciterEXAC1A::params,
                   &P::Tr,
                   units::s,
                   "Voltage transducer time",
                   parameterValidators::nonnegative),
         parameter({"tb"},
                   &ExciterEXAC1A::params,
                   &P::Tb,
                   units::s,
                   "Lead-lag denominator",
                   parameterValidators::nonnegative),
         parameter({"tc"},
                   &ExciterEXAC1A::params,
                   &P::Tc,
                   units::s,
                   "Lead-lag numerator",
                   parameterValidators::nonnegative),
         parameter({"te"},
                   &ExciterEXAC1A::params,
                   &P::Te,
                   units::s,
                   "Exciter time",
                   parameterValidators::positive),
         parameter({"kf"}, &ExciterEXAC1A::params, &P::Kf, units::one, "Rate feedback gain"),
         parameter({"tf"},
                   &ExciterEXAC1A::params,
                   &P::Tf,
                   units::s,
                   "Rate feedback time",
                   parameterValidators::nonnegative),
         parameter({"kc"},
                   &ExciterEXAC1A::params,
                   &P::Kc,
                   units::one,
                   "Rectifier loading",
                   parameterValidators::nonnegative),
         parameter({"kd"},
                   &ExciterEXAC1A::params,
                   &P::Kd,
                   units::one,
                   "Demagnetizing factor",
                   parameterValidators::nonnegative),
         parameter({"ke"}, &ExciterEXAC1A::params, &P::Ke, units::one, "Exciter field resistance"),
         parameter({"e1"}, &ExciterEXAC1A::params, &P::E1, units::one, "First saturation voltage"),
         parameter({"se1"},
                   &ExciterEXAC1A::params,
                   &P::Se1,
                   units::one,
                   "First saturation factor",
                   parameterValidators::nonnegative),
         parameter({"e2"}, &ExciterEXAC1A::params, &P::E2, units::one, "Second saturation voltage"),
         parameter({"se2"},
                   &ExciterEXAC1A::params,
                   &P::Se2,
                   units::one,
                   "Second saturation factor",
                   parameterValidators::nonnegative),
         localState("vrmax_effective", &ExciterEXAC1A::effectiveVrmax),
         state({"efd"}, units::one, 0, "Rectified field output"),
         state({"vc"}, units::one, acVoltage + 1, "Voltage transducer"),
         state({"leadlag"}, units::one, acLead + 1, "Regulator lead-lag"),
         state({"vr"}, units::one, acRegulator + 1, "Voltage regulator lag"),
         state({"ve"}, units::one, acField + 1, "Exciter field voltage"),
         state({"washout"}, units::one, acWashout + 1, "Rate feedback lag")});
    return description;
}

CoreObject* ExciterEXAC1A::clone(CoreObject* object) const
{
    auto* copy = cloneBase<ExciterEXAC1A, Exciter>(this, object);
    if (copy != nullptr) {
        copy->params = params;
        copy->effectiveVrmax = effectiveVrmax;
        copy->saturation = saturation;
    }
    return copy == nullptr ? object : copy;
}

void ExciterEXAC1A::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    if (Ka <= 0.0 || Ta < 0.0 || Vrmax < Vrmin || (params.Tb == 0.0 && params.Tc != 0.0) ||
        (params.Tf == 0.0 && params.Kf != 0.0)) {
        throw InvalidParameterValue("EXAC1A gains, times, or limits");
    }
    effectiveVrmax = Vrmax;
    configureSaturation(saturation, params.E1, params.Se1, params.E2, params.Se2);
}

ExciterEXAC1A::Signal ExciterEXAC1A::exciterFeedback(const Signal& field,
                                                     const IOdata& inputs) const
{
    const auto sat = saturation.evaluate(field.value);
    const auto self =
        applyFunction(field, (params.Ke * field.value) + sat.value, params.Ke + sat.derivative);
    return params.Kd == 0.0 ?
        self :
        addSignals(self, scaleSignal(inputSignal<5>(inputs, exciterXadIfdInLocation), params.Kd));
}

ExciterEXAC1A::Signal ExciterEXAC1A::fieldVoltage(const Signal& field, const IOdata& inputs) const
{
    if (params.Kc == 0.0) {
        return field;
    }
    const auto current = scaleSignal(inputSignal<5>(inputs, exciterXadIfdInLocation), params.Kc);
    if (current.value <= 0.0) {
        return field;
    }
    if (current.value > field.value) {
        return constantSignal<5>(0.0);
    }
    // EFD = VE * FEX(IN). Its partials stay finite as VE approaches zero.
    const double normalized = current.value / field.value;
    const auto rectifier = detail::computeRectifierFactor(normalized);
    return addSignals(applyFunction(field,
                                    field.value * rectifier.factor,
                                    rectifier.factor - (normalized * rectifier.derivative)),
                      applyFunction(current, 0.0, rectifier.derivative));
}

ExciterEXAC1A::Evaluation ExciterEXAC1A::evaluateBlocks(const IOdata& inputs,
                                                        const double states[]) const
{
    Evaluation result;
    const auto field = boundedSignal(stateSignal<5>(states[acField], acField), 0.0, kBigNum);
    result.mOutput = fieldVoltage(field, inputs);
    const auto rateFeedback =
        washout(result.mOutput, states, acWashout, params.Kf, params.Tf, result);
    const auto measured =
        lag(inputSignal<5>(inputs, exciterVoltageInLocation), states, acVoltage, params.Tr, result);
    const auto error = subtractSignals(voltageError(inputs, Vref + vBias, measured), rateFeedback);
    const auto compensated = leadLag(error, states, acLead, params.Tc, params.Tb, result);
    const auto voltage = regulator(
        scaleSignal(compensated, Ka), states, acRegulator, Ta, Vrmin, effectiveVrmax, result);
    result.mLower[acField] = constantSignal<5>(0.0);
    result.mRates[acField] =
        scaleSignal(subtractSignals(voltage, exciterFeedback(field, inputs)), 1.0 / params.Te);
    return result;
}

void ExciterEXAC1A::dynObjectInitializeB(const IOdata& inputs,
                                         const IOdata& desired,
                                         IOdata& fields)
{
    validateInputs(inputs);
    const double output = initialField(desired);
    if (output < 0.0 ||
        ((params.Kc != 0.0 || params.Kd != 0.0) && !validSignal(inputs[exciterXadIfdInLocation]))) {
        throw InvalidParameterValue("EXAC1A requires nonnegative EFD and finite field current");
    }
    double field = output;
    if (params.Kc != 0.0 && inputs[exciterXadIfdInLocation] > 0.0) {
        const double loading = params.Kc * inputs[exciterXadIfdInLocation];
        double lower = loading;
        double upper = loading + output;
        for (int iteration = 0; iteration < 60; ++iteration) {
            field = 0.5 * (lower + upper);
            if (fieldVoltage(constantSignal<5>(field), inputs).value < output) {
                lower = field;
            } else {
                upper = field;
            }
        }
        if (std::abs(fieldVoltage(constantSignal<5>(field), inputs).value - output) >
            initialTolerance) {
            throw InvalidParameterValue(
                "EXAC1A initial field output is incompatible with rectifier loading");
        }
    }
    const double voltage = exciterFeedback(constantSignal<5>(field), inputs).value;
    effectiveVrmax = Vrmax;
    if (!std::isfinite(voltage) || voltage < Vrmin - initialTolerance ||
        !adjustInitialUpperLimit(voltage, effectiveVrmax, "EXAC1A initial regulator voltage")) {
        throw InvalidParameterValue("EXAC1A initial regulator voltage outside limits");
    }
    m_state[acVoltage + 1] = inputs[exciterVoltageInLocation];
    m_state[acLead + 1] = voltage / Ka;
    m_state[acRegulator + 1] = voltage;
    m_state[acField + 1] = field;
    m_state[acWashout + 1] = output;
    vBias = (voltage / Ka) -
        voltageError(inputs, Vref, inputSignal<5>(inputs, exciterVoltageInLocation)).value;
    finishInitialization(inputs, fields);
}

double ExciterEXAC1A::explicitStepLimit() const
{
    return stepLimit({Ta, params.Tr, params.Tb, params.Te, params.Tf});
}

bool ExciterEXAC1A::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}

bool ExciterEXAC1A::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING ||
        signal == ExciterFeedbackSignal::FIELD_CURRENT;
}

ExciterFeedbackData ExciterEXAC1A::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                      const IOdata& inputs,
                                                      const StateData& data,
                                                      const SolverMode& mode) const
{
    if (!providesLimiterFeedback(signal)) {
        return {};
    }
    const auto loc = offsets.getLocations(data, mode, this);
    const auto field =
        boundedSignal(stateSignal<5>(loc.diffStateLoc[acField], acField), 0.0, kBigNum);
    if (signal == ExciterFeedbackSignal::FIELD_CURRENT) {
        return exportSignal(exciterFeedback(field, inputs), data, mode);
    }
    const auto stored = stateSignal<5>(loc.diffStateLoc[acWashout], acWashout);
    const auto output = fieldVoltage(field, inputs);
    return exportSignal(params.Tf == 0.0 ?
                            constantSignal<5>(0.0) :
                            scaleSignal(subtractSignals(output, stored), params.Kf / params.Tf),
                        data,
                        mode);
}

ExciterBBSEX1::ExciterBBSEX1(const std::string& objName): ExciterBlockDynamics(objName)
{
    Ka = 63.0;
    Vrmax = 6.6;
    Vrmin = -5.3;
}

const ModelDescription& ExciterBBSEX1::getModelDescription() const
{
    using P = Parameters;
    static const auto description = ModelDescription::define<ExciterBBSEX1>(
        "ExciterBBSEX1",
        &Exciter::getModelDescription(),
        {parameter({"tf"},
                   &ExciterBBSEX1::params,
                   &P::Tf,
                   units::s,
                   "Voltage transducer time",
                   parameterValidators::nonnegative),
         parameter({"k"},
                   &ExciterBBSEX1::Ka,
                   units::one,
                   "Regulator gain",
                   parameterValidators::positive),
         parameter({"t1"},
                   &ExciterBBSEX1::params,
                   &P::T1,
                   units::s,
                   "Regulator denominator",
                   parameterValidators::positive),
         parameter({"t2"},
                   &ExciterBBSEX1::params,
                   &P::T2,
                   units::s,
                   "Regulator numerator",
                   parameterValidators::positive),
         parameter({"t3"},
                   &ExciterBBSEX1::params,
                   &P::T3,
                   units::s,
                   "Input lead time",
                   parameterValidators::nonnegative),
         parameter({"t4"},
                   &ExciterBBSEX1::params,
                   &P::T4,
                   units::s,
                   "Input lag time",
                   parameterValidators::nonnegative),
         parameter({"efdmax"},
                   &ExciterBBSEX1::params,
                   &P::Efdmax,
                   units::one,
                   "Field ceiling per unit terminal voltage"),
         parameter({"efdmin"},
                   &ExciterBBSEX1::params,
                   &P::Efdmin,
                   units::one,
                   "Field floor per unit terminal voltage"),
         parameter({"switch"},
                   &ExciterBBSEX1::params,
                   &P::signalSwitch,
                   units::one,
                   "Supplemental signal connection",
                   parameterValidators::binary),
         state({"efd"}, units::one, 0, "Limited field output"),
         localState("vrmax_effective", &ExciterBBSEX1::effectiveVrmax),
         localState("efdmax_effective", &ExciterBBSEX1::effectiveEfdmax),
         state({"vc"}, units::one, bbVoltage + 1, "Voltage transducer"),
         state({"leadlag"}, units::one, bbLead + 1, "Input lead-lag"),
         state({"vr_lag"}, units::one, bbFeedback + 1, "Regulator feedback lag")});
    return description;
}

CoreObject* ExciterBBSEX1::clone(CoreObject* object) const
{
    auto* copy = cloneBase<ExciterBBSEX1, Exciter>(this, object);
    if (copy != nullptr) {
        copy->params = params;
        copy->effectiveVrmax = effectiveVrmax;
        copy->effectiveEfdmax = effectiveEfdmax;
    }
    return copy == nullptr ? object : copy;
}

void ExciterBBSEX1::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    if (Ka <= 0.0 || Vrmax < Vrmin || params.Efdmax < params.Efdmin ||
        (params.T4 == 0.0 && params.T3 != 0.0)) {
        throw InvalidParameterValue("BBSEX1 gains, times, or limits");
    }
    effectiveVrmax = Vrmax;
    effectiveEfdmax = params.Efdmax;
}

ExciterBBSEX1::Signal ExciterBBSEX1::terminalVoltage(const IOdata& inputs)
{
    const auto direct = inputSignal<3>(inputs, exciterVdInLocation);
    const auto quadrature = inputSignal<3>(inputs, exciterVqInLocation);
    return sqrtSignal(
        addSignals(multiplySignals(direct, direct), multiplySignals(quadrature, quadrature)));
}

ExciterBBSEX1::Evaluation ExciterBBSEX1::evaluateBlocks(const IOdata& inputs,
                                                        const double states[]) const
{
    Evaluation result;
    const auto measured =
        lag(inputSignal<3>(inputs, exciterVoltageInLocation), states, bbVoltage, params.Tf, result);
    const auto error = voltageError(inputs, Vref + vBias, measured, params.signalSwitch == 0);
    const auto drive = leadLag(error, states, bbLead, params.T3, params.T4, result);
    const auto stored = stateSignal<3>(states[bbFeedback], bbFeedback);
    const double ratio = params.T2 / params.T1;
    // The feedback lag sees the clipped regulator output, including while it is saturated.
    const auto voltage =
        boundedSignal(addSignals(scaleSignal(drive, Ka * ratio), scaleSignal(stored, 1.0 - ratio)),
                      Vrmin,
                      effectiveVrmax);
    result.mRates[bbFeedback] = scaleSignal(subtractSignals(voltage, stored), 1.0 / params.T2);
    const auto field = params.signalSwitch == 0 ?
        voltage :
        subtractSignals(voltage, inputSignal<3>(inputs, exciterVssInLocation));
    const auto terminal = terminalVoltage(inputs);
    result.mOutput = boundedSignal(field,
                                   scaleSignal(terminal, params.Efdmin),
                                   scaleSignal(terminal, effectiveEfdmax));
    return result;
}

void ExciterBBSEX1::dynObjectInitializeB(const IOdata& inputs,
                                         const IOdata& desired,
                                         IOdata& fields)
{
    validateInputs(inputs);
    const double field = initialField(desired);
    if (!validSignal(inputs[exciterVdInLocation]) || !validSignal(inputs[exciterVqInLocation])) {
        throw InvalidParameterValue("BBSEX1 requires terminal-voltage phasor components");
    }
    const double terminal = terminalVoltage(inputs).value;
    const double voltage = field + (params.signalSwitch == 1 ? inputs[exciterVssInLocation] : 0.0);
    effectiveEfdmax = params.Efdmax;
    effectiveVrmax = Vrmax;
    if (terminal <= 0.0 || field < (terminal * params.Efdmin) - initialTolerance ||
        voltage < Vrmin - initialTolerance ||
        !adjustInitialUpperLimit(field / terminal,
                                 effectiveEfdmax,
                                 "BBSEX1 initial field ceiling") ||
        !adjustInitialUpperLimit(voltage, effectiveVrmax, "BBSEX1 initial regulator voltage")) {
        throw InvalidParameterValue("BBSEX1 initial field or regulator voltage outside limits");
    }
    m_state[bbVoltage + 1] = inputs[exciterVoltageInLocation];
    m_state[bbLead + 1] = voltage / Ka;
    m_state[bbFeedback + 1] = voltage;
    vBias = (voltage / Ka) -
        voltageError(inputs,
                     Vref,
                     inputSignal<3>(inputs, exciterVoltageInLocation),
                     params.signalSwitch == 0)
            .value;
    finishInitialization(inputs, fields);
}

double ExciterBBSEX1::explicitStepLimit() const
{
    return stepLimit({params.Tf, params.T1, params.T2, params.T4});
}

bool ExciterBBSEX1::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}

bool ExciterBBSEX1::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING;
}

ExciterFeedbackData ExciterBBSEX1::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                      const IOdata& /*inputs*/,
                                                      const StateData& /*data*/,
                                                      const SolverMode& /*mode*/) const
{
    // The regulator's internal lag is distinct from the excitation-system stabilizing washout.
    return providesLimiterFeedback(signal) ?
        ExciterFeedbackData{.value = 0.0, .stateDerivatives = {}, .inputDerivatives = {}} :
        ExciterFeedbackData{};
}
}  // namespace griddyn::exciters
