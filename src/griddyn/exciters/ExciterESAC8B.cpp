/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#include "ExciterESAC8B.h"

#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <utility>

namespace griddyn::exciters {
ExciterESAC8B::ExciterESAC8B(const std::string& name): ExciterBlockDynamics(name)
{
    Ka = 100.0;
    Ta = 0.5;
    Vrmax = 9.0;
    Vrmin = -5.0;
}
const ModelDescription& ExciterESAC8B::getModelDescription() const
{
    static const auto description = ModelDescription::define<ExciterESAC8B>(
        "ExciterESAC8B",
        &Exciter::getModelDescription(),
        {parameter({"tr"}, &ExciterESAC8B::Tr, units::second, "Voltage transducer time"),
         parameter({"kp", "kpr"}, &ExciterESAC8B::Kp, units::one, "PID proportional gain"),
         parameter({"ki", "kir"}, &ExciterESAC8B::Ki, units::one, "PID integral gain"),
         parameter({"kd", "kdr"}, &ExciterESAC8B::Kd, units::one, "PID derivative gain"),
         parameter({"td", "tdr"}, &ExciterESAC8B::Td, units::second, "Derivative filter time"),
         parameter({"te"}, &ExciterESAC8B::Te, units::second, "Field time constant"),
         parameter({"ke"}, &ExciterESAC8B::Ke, units::one, "Field resistance; zero initializes it"),
         parameter({"e1"}, &ExciterESAC8B::E1, units::one, "First saturation voltage"),
         parameter({"se1"}, &ExciterESAC8B::Se1, units::one, "First saturation factor"),
         parameter({"e2"}, &ExciterESAC8B::E2, units::one, "Second saturation voltage"),
         parameter({"se2"}, &ExciterESAC8B::Se2, units::one, "Second saturation factor"),
         localState("ke_effective", &ExciterESAC8B::effectiveKe),
         localState("vrmax_effective", &ExciterESAC8B::effectiveVrmax),
         localState("vrmin_effective", &ExciterESAC8B::effectiveVrmin),
         state({"efd", "field"}, units::one, 0, "Field output"),
         state({"vmeas"}, units::one, 1, "Voltage transducer"),
         state({"pidint"}, units::one, 2, "Unbounded PID integral"),
         state({"pidder"}, units::one, 3, "Derivative filter"),
         state({"vr"}, units::one, 4, "Regulator lag"),
         state({"ve"}, units::one, 5, "Nonnegative field integrator")});
    return description;
}
CoreObject* ExciterESAC8B::clone(CoreObject* object) const
{
    auto* copy = cloneBase<ExciterESAC8B, Exciter>(this, object);
    if (copy != nullptr) {
        copy->Tr = Tr;
        copy->Kp = Kp;
        copy->Ki = Ki;
        copy->Kd = Kd;
        copy->Td = Td;
        copy->Te = Te;
        copy->Ke = Ke;
        copy->E1 = E1;
        copy->Se1 = Se1;
        copy->E2 = E2;
        copy->Se2 = Se2;
        copy->saturationA = saturationA;
        copy->saturationB = saturationB;
        copy->effectiveKe = effectiveKe;
        copy->effectiveVrmax = effectiveVrmax;
        copy->effectiveVrmin = effectiveVrmin;
    }
    return copy == nullptr ? object : copy;
}
void ExciterESAC8B::set(std::string_view parameter, double value, units::unit unitType)
{
    if (!isSetHandled(getModelDescription().trySet(*this, parameter, value, unitType))) {
        Exciter::set(parameter, value, unitType);
    }
}
void ExciterESAC8B::dynObjectInitializeA(CoreTime time, std::uint32_t flags)
{
    initializeBlockDynamics(time, flags);
    validateParameters();
}
void ExciterESAC8B::validateParameters()
{
    const std::array values{Tr,
                            Kp,
                            Ki,
                            Kd,
                            Td,
                            Te,
                            Ke,
                            E1,
                            Se1,
                            E2,
                            Se2,
                            static_cast<double>(Ka),
                            static_cast<double>(Ta),
                            static_cast<double>(Vrmax),
                            static_cast<double>(Vrmin)};
    if (std::ranges::any_of(values, [](double value) { return !std::isfinite(value); }) ||
        Tr < 0.0 || Td < 0.0 || Ta < 0.0 || Te <= 0.0 || Ka <= 0.0 || Kp < 0.0 || Ki < 0.0 ||
        Kd < 0.0 || Se1 < 0.0 || Se2 < 0.0 || (Td == 0.0 && Kd != 0.0) ||
        (Vrmax != 0.0 && Vrmax < Vrmin)) {
        throw InvalidParameterValue("ESAC8B gains, time constants, limits, or saturation values");
    }
    saturationA = saturationB = 0.0;
    // OPAL-RT disables its quadratic saturation if either factor is zero.
    if (Se1 > 0.0 && Se2 > 0.0) {
        if (E1 <= 0.0 || E2 <= E1) {
            throw InvalidParameterValue("ESAC8B saturation requires 0 < E1 < E2");
        }
        const double ratio = std::sqrt(Se1 * E1 / (Se2 * E2));
        if (std::abs(1.0 - ratio) < 1e-12) {
            throw InvalidParameterValue("ESAC8B saturation points are singular");
        }
        saturationA = (E1 - (ratio * E2)) / (1.0 - ratio);
        saturationB = E2 * Se2 / ((E2 - saturationA) * (E2 - saturationA));
    }
}
std::pair<double, double> ExciterESAC8B::saturation(double field) const
{
    if (saturationB == 0.0 || field <= std::abs(saturationA)) {
        return {0.0, 0.0};
    }
    const double distance = field - saturationA;
    return {saturationB * distance * distance / field,
            saturationB * (1.0 - ((saturationA * saturationA) / (field * field)))};
}
ExciterESAC8B::Evaluation ExciterESAC8B::evaluateBlocks(const IOdata& inputs,
                                                        const double states[]) const
{
    using detail::addSignals;
    using detail::applyFunction;
    using detail::boundedSignal;
    using detail::constantSignal;
    using detail::inputSignal;
    using detail::scaleSignal;
    using detail::stateSignal;
    using detail::subtractSignals;
    Evaluation result;
    const auto stored = [&](index_t slot) { return stateSignal<5>(states[slot], slot); };
    const auto measured = Tr == 0.0 ? inputSignal<5>(inputs, exciterVoltageInLocation) : stored(0);
    if (Tr > 0.0) {
        result.mRates[0] =
            scaleSignal(subtractSignals(inputSignal<5>(inputs, exciterVoltageInLocation), measured),
                        1.0 / Tr);
    }
    auto error = subtractSignals(addSignals(constantSignal<5>(Vref + vBias - 1.0),
                                            inputSignal<5>(inputs, exciterVsetInLocation)),
                                 measured);
    error = addSignals(error, inputSignal<5>(inputs, exciterVssInLocation));
    error = addSignals(error, inputSignal<5>(inputs, exciterVuelInLocation));
    error = subtractSignals(error, inputSignal<5>(inputs, exciterVoelInLocation));
    result.mRates[1] = scaleSignal(error, Ki);
    auto pid = addSignals(scaleSignal(error, Kp), stored(1));
    if (Td > 0.0) {
        result.mRates[2] = scaleSignal(subtractSignals(error, stored(2)), 1.0 / Td);
        pid = addSignals(pid, scaleSignal(subtractSignals(error, stored(2)), Kd / Td));
    }
    const auto target = scaleSignal(pid, Ka);
    const auto regulator = Ta == 0.0 ? boundedSignal(target, effectiveVrmin, effectiveVrmax) :
                                       boundedSignal(stored(3), effectiveVrmin, effectiveVrmax);
    if (Ta > 0.0) {
        result.mRates[3] = scaleSignal(subtractSignals(target, stored(3)), 1.0 / Ta);
        result.mLower[3] = constantSignal<5>(effectiveVrmin);
        result.mUpper[3] = constantSignal<5>(effectiveVrmax);
    }
    const auto field = stored(4);
    const auto [sat, slope] = saturation(field.value);
    const auto feedback = applyFunction(field,
                                        (effectiveKe + sat) * field.value,
                                        effectiveKe + sat + (field.value * slope));
    result.mRates[4] = scaleSignal(subtractSignals(regulator, feedback), 1.0 / Te);
    result.mLower[4] = constantSignal<5>(0.0);
    result.mOutput = boundedSignal(field, 0.0, std::numeric_limits<double>::infinity());
    return result;
}
void ExciterESAC8B::dynObjectInitializeB(const IOdata& inputs,
                                         const IOdata& desired,
                                         IOdata& fields)
{
    validateInputs(inputs);
    if (desired.empty() || !std::isfinite(desired[0]) || desired[0] < 0.0) {
        throw InvalidParameterValue("ESAC8B requires a finite nonnegative initial field");
    }
    const double field = desired[0];
    const double sat = saturation(field).first;
    effectiveVrmax = Vrmax == 0.0 ? E2 * (std::max(Ke, 0.0) + Se2) : static_cast<double>(Vrmax);
    effectiveVrmin = Vrmax == 0.0 ? -effectiveVrmax : static_cast<double>(Vrmin);
    effectiveKe = Ke;
    if (Ke == 0.0) {
        if (field == 0.0) {
            throw InvalidParameterValue("ESAC8B automatic KE requires positive initial field");
        }
        effectiveKe = (effectiveVrmax / (10.0 * field)) - sat;
    }
    const double regulator = (effectiveKe + sat) * field;
    if (regulator < effectiveVrmin ||
        !adjustInitialUpperLimit(regulator, effectiveVrmax, "ESAC8B initial regulator")) {
        throw InvalidParameterValue("ESAC8B initial regulator is outside its limits");
    }
    m_state[1] = inputs[exciterVoltageInLocation];
    m_state[2] = regulator / Ka;
    m_state[3] = 0.0;
    m_state[4] = regulator;
    m_state[5] = field;
    vBias = inputs[exciterVoltageInLocation] - Vref - (inputs[exciterVsetInLocation] - 1.0) -
        inputs[exciterVssInLocation] - inputs[exciterVuelInLocation] +
        inputs[exciterVoelInLocation];
    finishInitialization(inputs, fields);
}
double ExciterESAC8B::explicitStepLimit() const
{
    return stepLimit({Tr, Td, Ta, Te});
}
bool ExciterESAC8B::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return true;
}
bool ExciterESAC8B::providesLimiterFeedback(ExciterFeedbackSignal signal) const
{
    return signal == ExciterFeedbackSignal::STABILIZING;
}
ExciterFeedbackData ExciterESAC8B::getLimiterFeedback(ExciterFeedbackSignal signal,
                                                      const IOdata& /*inputs*/,
                                                      const StateData& /*stateData*/,
                                                      const SolverMode& /*mode*/) const
{
    if (!providesLimiterFeedback(signal)) {
        return {};
    }
    ExciterFeedbackData result;
    result.value = 0.0;
    return result;
}
}  // namespace griddyn::exciters
