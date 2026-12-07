/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "REECA1.h"

#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "gmlc/utilities/stringOps.h"
#include "griddyn/GridComponentHelperClasses.h"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace griddyn {
namespace {
    constexpr std::array<RenewablePort, 4> inputPortMap{{
        {.signal = RenewableSignal::terminalVoltage, .ioIndex = 0},
        {.signal = RenewableSignal::activeReferenceIncrement,
         .ioIndex = 1,
         .base = RenewableBase::machine,
         .required = false},
        {.signal = RenewableSignal::reactiveReferenceIncrement,
         .ioIndex = 2,
         .base = RenewableBase::machine,
         .required = false},
        {.signal = RenewableSignal::activeReference,
         .ioIndex = 3,
         .base = RenewableBase::machine,
         .required = false},
    }};
    constexpr std::array<RenewablePort, 5> inputPortMapWithSpeed{{
        inputPortMap[0],
        inputPortMap[1],
        inputPortMap[2],
        inputPortMap[3],
        {.signal = RenewableSignal::generatorSpeed, .ioIndex = 4},
    }};
    constexpr std::array<RenewablePort, 5> inputPortMapWithReactivePower{{
        inputPortMap[0],
        inputPortMap[1],
        inputPortMap[2],
        inputPortMap[3],
        {.signal = RenewableSignal::reactivePower, .ioIndex = 4, .base = RenewableBase::machine},
    }};
    constexpr std::array<RenewablePort, 6> inputPortMapWithReactivePowerAndSpeed{{
        inputPortMap[0],
        inputPortMap[1],
        inputPortMap[2],
        inputPortMap[3],
        {.signal = RenewableSignal::reactivePower, .ioIndex = 4, .base = RenewableBase::machine},
        {.signal = RenewableSignal::generatorSpeed, .ioIndex = 5},
    }};
    constexpr std::array<RenewablePort, 5> inputPortMapWithElectricalPower{{
        inputPortMap[0],
        inputPortMap[1],
        inputPortMap[2],
        inputPortMap[3],
        {.signal = RenewableSignal::electricalPower, .ioIndex = 4, .base = RenewableBase::machine},
    }};
    constexpr std::array<RenewablePort, 6> inputPortMapWithSpeedAndElectricalPower{{
        inputPortMapWithSpeed[0],
        inputPortMapWithSpeed[1],
        inputPortMapWithSpeed[2],
        inputPortMapWithSpeed[3],
        inputPortMapWithSpeed[4],
        {.signal = RenewableSignal::electricalPower, .ioIndex = 5, .base = RenewableBase::machine},
    }};
    constexpr std::array<RenewablePort, 6> inputPortMapWithReactivePowerAndElectricalPower{{
        inputPortMapWithReactivePower[0],
        inputPortMapWithReactivePower[1],
        inputPortMapWithReactivePower[2],
        inputPortMapWithReactivePower[3],
        inputPortMapWithReactivePower[4],
        {.signal = RenewableSignal::electricalPower, .ioIndex = 5, .base = RenewableBase::machine},
    }};
    constexpr std::array<RenewablePort, 7> inputPortMapWithReactivePowerSpeedAndElectricalPower{{
        inputPortMapWithReactivePowerAndSpeed[0],
        inputPortMapWithReactivePowerAndSpeed[1],
        inputPortMapWithReactivePowerAndSpeed[2],
        inputPortMapWithReactivePowerAndSpeed[3],
        inputPortMapWithReactivePowerAndSpeed[4],
        inputPortMapWithReactivePowerAndSpeed[5],
        {.signal = RenewableSignal::electricalPower, .ioIndex = 6, .base = RenewableBase::machine},
    }};
    constexpr std::array<RenewablePort, 3> outputPortMap{{
        {.signal = RenewableSignal::activeCurrentCommand,
         .ioIndex = 0,
         .base = RenewableBase::machine},
        {.signal = RenewableSignal::reactiveCurrentCommand,
         .ioIndex = 1,
         .base = RenewableBase::machine},
        {.signal = RenewableSignal::orderedPower, .ioIndex = 2, .base = RenewableBase::machine},
    }};
    constexpr std::array<RenewablePort, 4> outputPortMapWithSoc{{
        outputPortMap[0],
        outputPortMap[1],
        outputPortMap[2],
        {.signal = RenewableSignal::stateOfCharge, .ioIndex = 3},
    }};
    constexpr index_t ipCommand = 0, iqCommand = 1;
    constexpr index_t voltageFilter = 0;
    constexpr index_t voltageBypass = 2;
    double optionalIncrement(const IOdata& inputs, std::size_t index)
    {
        return inputs.size() > index && inputs[index] != kNullVal ? inputs[index] : 0.0;
    }
    std::size_t curvePointCount(const std::array<double, 4>& voltage,
                                const std::array<double, 4>& current)
    {
        auto count = voltage.size();
        // Unused slots form a suffix. A leading (0, 0) can be a real breakpoint.
        while (count > 0 && voltage[count - 1] == 0.0 && current[count - 1] == 0.0) {
            --count;
        }
        return count;
    }

    void validateCurve(const std::array<double, 4>& voltage,
                       const std::array<double, 4>& current,
                       std::string_view name)
    {
        const auto count = curvePointCount(voltage, current);
        if (count == 1) {
            throw InvalidParameterValue(std::string{name} + " needs at least two breakpoints");
        }
        // WECC voltage-dependent limits can fall, for example at a high-voltage threshold.
        for (std::size_t index = 0; index < count; ++index) {
            if (!std::isfinite(voltage[index]) || !std::isfinite(current[index]) ||
                current[index] < 0.0 || (index > 0 && voltage[index] <= voltage[index - 1])) {
                throw InvalidParameterValue(
                    std::string{name} +
                    " needs increasing finite voltages and finite nonnegative current limits");
            }
        }
    }

    double curveLimit(double voltage,
                      const std::array<double, 4>& points,
                      const std::array<double, 4>& currents,
                      double maximum)
    {
        const auto count = curvePointCount(points, currents);
        if (count == 0) {
            return maximum;
        }
        if (voltage <= points.front()) {
            return std::min(maximum, currents.front());
        }
        for (std::size_t index = 1; index < count; ++index) {
            if (voltage <= points[index]) {
                const double fraction =
                    (voltage - points[index - 1]) / (points[index] - points[index - 1]);
                return std::min(maximum, std::lerp(currents[index - 1], currents[index], fraction));
            }
        }
        return std::min(maximum, currents[count - 1]);
    }
}  // namespace

const ModelDescription& REECA1::getModelDescription() const
{
    using Model = REECA1;
    static const auto description = ModelDescription::define<Model>("REECA1",
                                                                    &RenewableComponent::
                                                                        getModelDescription(),
                                                                    {parameter({"vdip"},
                                                                               &Model::Vdip,
                                                                               units::one,
                                                                               "Vdip"),
                                                                     parameter({"vup"},
                                                                               &Model::Vup,
                                                                               units::one,
                                                                               "Vup"),
                                                                     parameter({"trv"},
                                                                               &Model::Trv,
                                                                               units::second,
                                                                               "Trv"),
                                                                     parameter({"dbd1"},
                                                                               &Model::dbd1,
                                                                               units::one,
                                                                               "Dbd1"),
                                                                     parameter({"dbd2"},
                                                                               &Model::dbd2,
                                                                               units::one,
                                                                               "Dbd2"),
                                                                     parameter({"kqv"},
                                                                               &Model::Kqv,
                                                                               units::one,
                                                                               "Kqv"),
                                                                     parameter({"iqh1"},
                                                                               &Model::Iqh1,
                                                                               units::one,
                                                                               "Iqh1"),
                                                                     parameter({"iql1"},
                                                                               &Model::Iql1,
                                                                               units::one,
                                                                               "Iql1"),
                                                                     parameter({"vref0"},
                                                                               &Model::Vref0,
                                                                               units::one,
                                                                               "Vref0"),
                                                                     parameter({"pfaref"},
                                                                               &Model::pfaref,
                                                                               units::one,
                                                                               "Pfaref"),
                                                                     parameter({"iqfrz"},
                                                                               &Model::Iqfrz,
                                                                               units::one,
                                                                               "Iqfrz"),
                                                                     parameter({"thld"},
                                                                               &Model::Thld,
                                                                               units::second,
                                                                               "Thld"),
                                                                     parameter({"tp"},
                                                                               &Model::Tp,
                                                                               units::second,
                                                                               "Tp"),
                                                                     parameter({"qmax"},
                                                                               &Model::QMax,
                                                                               units::one,
                                                                               "Qmax"),
                                                                     parameter({"qmin"},
                                                                               &Model::QMin,
                                                                               units::one,
                                                                               "Qmin"),
                                                                     parameter({"vmax"},
                                                                               &Model::VMAX,
                                                                               units::one,
                                                                               "Vmax"),
                                                                     parameter({"vmin"},
                                                                               &Model::VMIN,
                                                                               units::one,
                                                                               "Vmin"),
                                                                     parameter(
                                                                         {"kqp"},
                                                                         &Model::Kqp,
                                                                         units::one,
                                                                         "Kqp"),
                                                                     parameter(
                                                                         {"kqi"},
                                                                         &Model::Kqi,
                                                                         units::one,
                                                                         "Kqi"),
                                                                     parameter(
                                                                         {"kvp"},
                                                                         &Model::Kvp,
                                                                         units::one,
                                                                         "Kvp"),
                                                                     parameter(
                                                                         {"kvi"},
                                                                         &Model::Kvi,
                                                                         units::one,
                                                                         "Kvi"),
                                                                     parameter({"vref1"},
                                                                               &Model::Vref1,
                                                                               units::one,
                                                                               "Vref1"),
                                                                     parameter({"tiq"},
                                                                               &Model::Tiq,
                                                                               units::second,
                                                                               "Tiq"),
                                                                     parameter({"dpmax"},
                                                                               &Model::dPmax,
                                                                               units::one,
                                                                               "D pmax"),
                                                                     parameter({"dpmin"},
                                                                               &Model::dPmin,
                                                                               units::one,
                                                                               "D pmin"),
                                                                     parameter({"pmax"},
                                                                               &Model::PMAX,
                                                                               units::one,
                                                                               "Pmax"),
                                                                     parameter({"pmin"},
                                                                               &Model::PMIN,
                                                                               units::one,
                                                                               "Pmin"),
                                                                     parameter({"imax"},
                                                                               &Model::Imax,
                                                                               units::one,
                                                                               "Imax"),
                                                                     parameter({"tpord"},
                                                                               &Model::Tpord,
                                                                               units::second,
                                                                               "Tpord"),
                                                                     parameter({"tpfilt"},
                                                                               &Model::Tpfilt,
                                                                               units::second,
                                                                               "Tpfilt"),
                                                                     parameter({"vq1"},
                                                                               &Model::Vq,
                                                                               0,
                                                                               units::one,
                                                                               "Vq"),
                                                                     parameter({"vq2"},
                                                                               &Model::Vq,
                                                                               1,
                                                                               units::one,
                                                                               "Vq"),
                                                                     parameter({"vq3"},
                                                                               &Model::Vq,
                                                                               2,
                                                                               units::one,
                                                                               "Vq"),
                                                                     parameter({"vq4"},
                                                                               &Model::Vq,
                                                                               3,
                                                                               units::one,
                                                                               "Vq"),
                                                                     parameter({"iq1"},
                                                                               &Model::Iq,
                                                                               0,
                                                                               units::one,
                                                                               "Iq"),
                                                                     parameter({"iq2"},
                                                                               &Model::Iq,
                                                                               1,
                                                                               units::one,
                                                                               "Iq"),
                                                                     parameter({"iq3"},
                                                                               &Model::Iq,
                                                                               2,
                                                                               units::one,
                                                                               "Iq"),
                                                                     parameter({"iq4"},
                                                                               &Model::Iq,
                                                                               3,
                                                                               units::one,
                                                                               "Iq"),
                                                                     parameter({"vp1"},
                                                                               &Model::Vp,
                                                                               0,
                                                                               units::one,
                                                                               "Vp"),
                                                                     parameter({"vp2"},
                                                                               &Model::Vp,
                                                                               1,
                                                                               units::one,
                                                                               "Vp"),
                                                                     parameter({"vp3"},
                                                                               &Model::Vp,
                                                                               2,
                                                                               units::one,
                                                                               "Vp"),
                                                                     parameter({"vp4"},
                                                                               &Model::Vp,
                                                                               3,
                                                                               units::one,
                                                                               "Vp"),
                                                                     parameter({"ip1"},
                                                                               &Model::Ip,
                                                                               0,
                                                                               units::one,
                                                                               "Ip"),
                                                                     parameter({"ip2"},
                                                                               &Model::Ip,
                                                                               1,
                                                                               units::one,
                                                                               "Ip"),
                                                                     parameter({"ip3"},
                                                                               &Model::Ip,
                                                                               2,
                                                                               units::one,
                                                                               "Ip"),
                                                                     parameter({"ip4"},
                                                                               &Model::Ip,
                                                                               3,
                                                                               units::one,
                                                                               "Ip"),
                                                                     parameter({"pfflag"},
                                                                               &Model::PFFLAG,
                                                                               units::one,
                                                                               "Pfflag",
                                                                               parameterValidators::
                                                                                   binary),
                                                                     parameter(
                                                                         {"vflag"}, &Model::VFLAG, units::one, "Vflag", parameterValidators::binary),
                                                                     parameter(
                                                                         {"qflag"}, &Model::QFLAG, units::one, "Qflag", parameterValidators::binary),
                                                                     parameter(
                                                                         {"pflag"}, &Model::PFLAG, units::one, "Pflag", parameterValidators::binary),
                                                                     parameter({"pqflag"},
                                                                               &Model::PQFLAG,
                                                                               units::one,
                                                                               "Pqflag",
                                                                               parameterValidators::
                                                                                   binary),
                                                                     localState("initialP",
                                                                                &Model::initialP,
                                                                                "Initial p"),
                                                                     localState("initialQ",
                                                                                &Model::initialQ,
                                                                                "Initial q"),
                                                                     localState(
                                                                         "initialPLimitsAdjusted",
                                                                         &Model::
                                                                             initialPLimitsAdjusted,
                                                                         "Initial P limits adjusted"),
                                                                     localState(
                                                                         "initialQLimitsAdjusted",
                                                                         &Model::
                                                                             initialQLimitsAdjusted,
                                                                         "Initial Q limits adjusted"),
                                                                     localState("initialVref",
                                                                                &Model::initialVref,
                                                                                "Initial vref"),
                                                                     localState(
                                                                         "initialPowerFactorAngle", &Model::initialPowerFactorAngle, "Initial power factor angle"),
                                                                     localState("voltageDipActive",
                                                                                &Model::
                                                                                    voltageDipActive,
                                                                                "Voltage dip active"),
                                                                     localState(
                                                                         "activeLimitHeld",
                                                                         &Model::activeLimitHeld,
                                                                         "Active limit held"),
                                                                     localState(
                                                                         "activeLimitRelease",
                                                                         &Model::activeLimitRelease,
                                                                         "Active limit release"),
                                                                     localState(
                                                                         "heldActiveLimit",
                                                                         &Model::heldActiveLimit,
                                                                         "Held active limit"),
                                                                     localState(
                                                                         "heldReactiveOrder", &Model::heldReactiveOrder, "Held reactive order"),
                                                                     localState(
                                                                         "reactiveInjectionHeld", &Model::reactiveInjectionHeld, "Reactive injection held"),
                                                                     localState("reactiveInjectionRelease",
                                                                                &Model::
                                                                                    reactiveInjectionRelease,
                                                                                "Reactive injection release"),
                                                                     command({"thld2"},
                                                                             units::defunit,
                                                                             "Set thld2"),
                                                                     state(
                                                                         {"Ipcmd"},
                                                                         units::one,
                                                                         0,
                                                                         "Solver variable Ipcmd when active"),
                                                                     state(
                                                                         {"Iqcmd"},
                                                                         units::one,
                                                                         1,
                                                                         "Solver variable Iqcmd when active"),
                                                                     state<Model>(
                                                                         {"Vf"},
                                                                         units::one,
                                                                         [](const auto& model) {
                                                                             return model
                                                                                        .bypassVoltageFilter() ?
                                                                                 voltageBypass :
                                                                                 model
                                                                                     .algebraicStateCount();
                                                                         },
                                                                         "Measured voltage"),
                                                                     state<Model>(
                                                                         {"Pf"},
                                                                         units::one,
                                                                         [](const auto& model) {
                                                                             return model
                                                                                        .algebraicStateCount() +
                                                                                 model
                                                                                     .powerFilterIndex();
                                                                         },
                                                                         "Filtered power reference"),
                                                                     state<Model>(
                                                                         {"Pord"},
                                                                         units::one,
                                                                         [](const auto& model) {
                                                                             return model
                                                                                        .algebraicStateCount() +
                                                                                 model
                                                                                     .powerOrderIndex();
                                                                         },
                                                                         "Power order state"),
                                                                     state<Model>(
                                                                         {"Vpi"},
                                                                         units::one,
                                                                         [](const auto& model) {
                                                                             return model.QFLAG !=
                                                                                     0 ?
                                                                                 model.algebraicStateCount() +
                                                                                     model
                                                                                         .reactiveFilterIndex() :
                                                                                 kInvalidLocation;
                                                                         },
                                                                         "Solver variable Vpi when active"),
                                                                     state<Model>(
                                                                         {"Qpi"},
                                                                         units::one,
                                                                         [](const auto& model) {
                                                                             return model
                                                                                        .cascadedVoltageControl() ?
                                                                                 model.algebraicStateCount() +
                                                                                     model
                                                                                         .reactivePowerIntegratorIndex() :
                                                                                 kInvalidLocation;
                                                                         },
                                                                         "Solver variable Qpi when active"),
                                                                     state<Model>(
                                                                         {"Qf"},
                                                                         units::one,
                                                                         [](const auto& model) {
                                                                             if (model.QFLAG != 0) {
                                                                                 return kInvalidLocation;
                                                                             }
                                                                             return model
                                                                                        .bypassReactiveFilter() ?
                                                                                 model
                                                                                     .reactiveBypassIndex() :
                                                                                 model.algebraicStateCount() +
                                                                                     model
                                                                                         .reactiveFilterIndex();
                                                                         },
                                                                         "Reactive current order"),
                                                                     state<Model>(
                                                                         {"SOC"},
                                                                         units::one,
                                                                         [](const auto& model) {
                                                                             return model
                                                                                        .hasStorageSoc() ?
                                                                                 model.algebraicStateCount() +
                                                                                     model
                                                                                         .storageSocStateIndex() :
                                                                                 kInvalidLocation;
                                                                         },
                                                                         "Solver variable SOC when active"),
                                                                     state<Model>(
                                                                         {"PgenFilter"},
                                                                         units::one,
                                                                         [](const auto& model) {
                                                                             return model.PFFLAG ==
                                                                                         1 &&
                                                                                     model
                                                                                         .supportsPowerFactorControl() ?
                                                                                 model.algebraicStateCount() +
                                                                                     model
                                                                                         .powerFactorFilterStateIndex() :
                                                                                 kInvalidLocation;
                                                                         },
                                                                         "Solver variable PgenFilter when active")});
    return description;
}

REECA1::REECA1(const std::string& objName): RenewableComponent(objName)
{
    // Base flags start disabled; derived models update their input size after
    // construction once virtual storage capabilities are available.
    m_inputSize = 4;
    m_outputSize = 3;
}

void REECA1::updateInputSize()
{
    m_inputSize =
        4 + (PFLAG == 1 ? 1 : 0) + (cascadedVoltageControl() ? 1 : 0) + (hasStorageSoc() ? 1 : 0);
}

void REECA1::usePlantVoltageReference()
{
    if (checkFlag(DYN_INITIALIZED) || QFLAG == 0) {
        throw InvalidParameterValue(
            "REECA1 plant voltage reference requires an uninitialized voltage loop");
    }
    const bool hadCascadedLoop = cascadedVoltageControl();
    plantVoltageReference = true;
    updateInputSize();
    if (hadCascadedLoop) {
        offsets.unload(true);
        alert(this, STATE_COUNT_DECREASE);
    }
}

CoreObject* REECA1::clone(CoreObject* obj) const
{
    auto* out = cloneBase<REECA1, RenewableComponent>(this, obj);
    if (out == nullptr) {
        return obj;
    }
    out->Vdip = Vdip;
    out->Vup = Vup;
    out->Trv = Trv;
    out->dbd1 = dbd1;
    out->dbd2 = dbd2;
    out->Kqv = Kqv;
    out->Iqh1 = Iqh1;
    out->Iql1 = Iql1;
    out->Vref0 = Vref0;
    out->Tp = Tp;
    out->Tiq = Tiq;
    out->Tpord = Tpord;
    out->Tpfilt = Tpfilt;
    out->dPmax = dPmax;
    out->dPmin = dPmin;
    out->PMAX = PMAX;
    out->PMIN = PMIN;
    out->Imax = Imax;
    out->pfaref = pfaref;
    out->QMax = QMax;
    out->QMin = QMin;
    out->VMAX = VMAX;
    out->VMIN = VMIN;
    out->Vref1 = Vref1;
    out->Kqp = Kqp;
    out->Kqi = Kqi;
    out->Kvp = Kvp;
    out->Kvi = Kvi;
    out->Iqfrz = Iqfrz;
    out->Thld = Thld;
    out->Thld2 = Thld2;
    out->PFFLAG = PFFLAG;
    out->VFLAG = VFLAG;
    out->QFLAG = QFLAG;
    out->PFLAG = PFLAG;
    out->PQFLAG = PQFLAG;
    out->Vq = Vq;
    out->Iq = Iq;
    out->Vp = Vp;
    out->Ip = Ip;
    out->initialP = initialP;
    out->initialQ = initialQ;
    out->initialVref = initialVref;
    out->initialPowerFactorAngle = initialPowerFactorAngle;
    out->strictInitialLimitChecking = strictInitialLimitChecking;
    out->plantVoltageReference = plantVoltageReference;
    out->updateInputSize();
    out->initialPLimitsAdjusted = initialPLimitsAdjusted;
    out->initialQLimitsAdjusted = initialQLimitsAdjusted;
    out->voltageDipActive = voltageDipActive;
    out->activeLimitHeld = activeLimitHeld;
    out->reactiveInjectionHeld = reactiveInjectionHeld;
    out->activeLimitRelease = activeLimitRelease;
    out->reactiveInjectionRelease = reactiveInjectionRelease;
    out->heldActiveLimit = heldActiveLimit;
    out->heldReactiveOrder = heldReactiveOrder;
    return out;
}

std::span<const RenewablePort> REECA1::inputPorts() const
{
    if (hasStorageSoc()) {
        if (cascadedVoltageControl()) {
            return PFLAG == 1 ?
                std::span<const RenewablePort>{
                    inputPortMapWithReactivePowerSpeedAndElectricalPower} :
                std::span<const RenewablePort>{inputPortMapWithReactivePowerAndElectricalPower};
        }
        return PFLAG == 1 ?
            std::span<const RenewablePort>{inputPortMapWithSpeedAndElectricalPower} :
            std::span<const RenewablePort>{inputPortMapWithElectricalPower};
    }
    if (cascadedVoltageControl()) {
        return PFLAG == 1 ? std::span<const RenewablePort>{inputPortMapWithReactivePowerAndSpeed} :
                            std::span<const RenewablePort>{inputPortMapWithReactivePower};
    }
    return PFLAG == 1 ? std::span<const RenewablePort>{inputPortMapWithSpeed} :
                        std::span<const RenewablePort>{inputPortMap};
}
std::span<const RenewablePort> REECA1::outputPorts() const
{
    return hasStorageSoc() ? std::span<const RenewablePort>{outputPortMapWithSoc} :
                             std::span<const RenewablePort>{outputPortMap};
}

void REECA1::set(std::string_view param, double val, units::unit unitType)
{
    const auto previousRoots = rootCount();
    const auto key = gmlc::utilities::convertToLowerCase(std::string{param});
    const auto& description = REECA1::getModelDescription();
    if (isSetHandled(description.trySet(*this, param, val, unitType)) ||
        (key != param && isSetHandled(description.trySetLocal(*this, key, val, unitType)))) {
        if (key == "vflag" || key == "qflag" || key == "pflag") {
            updateInputSize();
        }
    } else if (key == "thld2") {
        Thld2 = val;
        if (Thld2 <= 0.0) {
            activeLimitHeld = false;
        }
    } else {
        RenewableComponent::set(param, val, unitType);
    }
    if (key == "thld" && Thld == 0.0) {
        reactiveInjectionHeld = false;
    }
    const auto nextRoots = rootCount();
    if (previousRoots != nextRoots) {
        offsets.local().local.algRoots = nextRoots;
        alert(this, nextRoots > previousRoots ? ROOT_COUNT_INCREASE : ROOT_COUNT_DECREASE);
    }
}

double REECA1::get(std::string_view param, units::unit unitType) const
{
    const auto key = gmlc::utilities::convertToLowerCase(std::string{param});
    if (const auto value = REECA1::getModelDescription().tryGet(*this, key, unitType)) {
        return *value;
    }

    if (key == "thld2") {
        return Thld2;
    }

    return RenewableComponent::get(param, unitType);
}

void REECA1::dynObjectInitializeA(CoreTime time0, std::uint32_t flags)
{
    const std::array<double, 27> inputs{Vdip, Vup,  Trv,   dbd1,   dbd2,  Kqv,   Iqh1, Iql1, Vref0,
                                        Tp,   Tiq,  Tpord, Tpfilt, dPmax, dPmin, PMAX, PMIN, Imax,
                                        QMax, QMin, VMAX,  VMIN,   Kqp,   Kqi,   Kvp,  Kvi,  Vref1};
    if (std::any_of(inputs.begin(),
                    inputs.end(),
                    [](double stateValue) { return !std::isfinite(stateValue); }) ||
        Trv < 0 || Tiq < 0 || Tpord < 0 || Tpfilt <= 0 || Vdip >= Vup || dbd1 > 0 || dbd2 < 0 ||
        Iqh1 < Iql1 || dPmax < 0 || dPmin > 0 || PMAX < PMIN || QMax < QMin || Imax < 0 ||
        !std::isfinite(Iqfrz) || !std::isfinite(Thld) || !std::isfinite(Thld2) ||
        (PQFLAG != 0 && PQFLAG != 1) || (VFLAG != 0 && VFLAG != 1) ||
        (PFFLAG != 0 && !supportsPowerFactorControl()) || (QFLAG != 0 && QFLAG != 1) ||
        (PFFLAG == 1 && pfaref != kNullVal &&
         (!std::isfinite(pfaref) || std::abs(pfaref) >= 1.5707963267948966))) {
        throw InvalidParameterValue("REECA1 unsupported flags or invalid parameters");
    }
    if (PFLAG == 1 && Tpord == 0.0) {
        throw InvalidParameterValue("REECA1 PFLAG=1 with Tpord=0 is not implemented");
    }
    if (Thld2 < 0.0) {
        throw InvalidParameterValue("REECA1 Thld2 must be nonnegative");
    }
    validateCurve(Vq, Iq, "REECA1 VDL1");
    validateCurve(Vp, Ip, "REECA1 VDL2");
    strictInitialLimitChecking =
        CHECK_CONTROLFLAG(flags, static_cast<std::uint32_t>(STRICT_EXCITER_LIMITS));
    initialPLimitsAdjusted = false;
    initialQLimitsAdjusted = false;
    auto& local = offsets.local().local;
    local.algSize = algebraicStateCount();
    local.diffSize = baseDifferentialStateCount() + (hasStorageSoc() ? 1 : 0) +
        ((PFFLAG == 1 && supportsPowerFactorControl()) ? 1 : 0);
    local.jacSize = (cascadedVoltageControl() ? 54 : 42) + (hasStorageSoc() ? 4 : 0) +
        ((local.algSize - 2) * (local.diffSize + m_inputSize + 1)) +
        ((PFFLAG == 1 && supportsPowerFactorControl()) ? 6 : 0);
    local.algRoots = rootCount();
    local.diffRoots = 0;
    voltageDipActive = false;
    activeLimitHeld = false;
    reactiveInjectionHeld = false;
    activeLimitRelease = time0;
    reactiveInjectionRelease = time0;
    heldActiveLimit = 0.0;
    heldReactiveOrder = 0.0;
    prevTime = time0;
}

count_t REECA1::rootCount() const
{
    const bool activeHold = Thld2 > 0.0;
    const bool reactiveHold = Thld != 0.0;
    const bool dipEvent = activeHold || reactiveHold || bypassReactiveFilter();
    return static_cast<count_t>(dipEvent) + static_cast<count_t>(activeHold) +
        static_cast<count_t>(reactiveHold);
}

double REECA1::measuredVoltage(const IOdata& inputs, const double state[]) const
{
    return bypassVoltageFilter() ? inputs[0] : state[voltageFilter];
}

double REECA1::voltageReference(const IOdata& inputs, const double state[]) const
{
    if (!cascadedVoltageControl()) {
        // In REEC_B direct-voltage mode QEXT is a voltage reference.  GridDyn's
        // renewable signal is an increment, so the local Vref0 remains the
        // operating-point reference and a connected plant signal adjusts it.
        return initialVref + optionalIncrement(inputs, 2);
    }
    const double qReference = reactivePowerReference(inputs, state);
    const auto [qmin, qmax] = reactiveReferenceLimits();
    const double qError = std::clamp(qReference, qmin, qmax) - reactivePowerFeedback(inputs);
    return std::clamp((Kqp * qError) + state[reactivePowerIntegratorIndex()], VMIN, VMAX);
}

double REECA1::reactivePowerReference(const IOdata& inputs, const double state[]) const
{
    if (PFFLAG == 1 && supportsPowerFactorControl()) {
        return state[powerFactorFilterStateIndex()] * std::tan(initialPowerFactorAngle);
    }
    return initialQ + optionalIncrement(inputs, 2);
}

double REECA1::reactivePowerFeedback(const IOdata& inputs) const
{
    if (!cascadedVoltageControl() || inputs.size() <= 4 || !std::isfinite(inputs[4])) {
        return initialQ;
    }
    return inputs[4];
}

double REECA1::reactiveOrder(const IOdata& inputs, const double state[], double measured) const
{
    const auto [qmin, qmax] = reactiveReferenceLimits();
    const double qref = std::clamp(reactivePowerReference(inputs, state), qmin, qmax);
    return qref / std::max(measured, 0.01);
}

double REECA1::reactiveCurrent(const IOdata& inputs, const double state[], double measured) const
{
    if (bypassReactiveFilter()) {
        return voltageDipActive ? heldReactiveOrder : reactiveOrder(inputs, state, measured);
    }
    const double filtered = state[reactiveFilterIndex()];
    return QFLAG == 0 ? filtered : filtered + (Kvp * (voltageReference(inputs, state) - measured));
}

double REECA1::dipInjection(double voltage, double measured) const
{
    if (!useVoltageInjection(voltage)) {
        if (!reactiveInjectionHeld) {
            return 0.0;
        }
        if (Thld > 0.0) {
            return Iqfrz;
        }
    }
    const double err = initialVref - measured;
    const double deadband = err - std::clamp(err, dbd1, dbd2);
    return std::clamp(Kqv * deadband, Iql1, Iqh1);
}

double REECA1::activeLimit(double measured, double reactive) const
{
    const double ipCap = curveLimit(measured, Vp, Ip, Imax);
    if (PQFLAG != 0) {
        return ipCap;
    }
    const double iqCap = curveLimit(measured, Vq, Iq, Imax);
    const double limitedReactive = std::clamp(reactive, -iqCap, iqCap);
    return std::min(ipCap,
                    std::sqrt(std::max(0.0, (Imax * Imax) - (limitedReactive * limitedReactive))));
}

double REECA1::selectedPowerOrder(const double state[]) const
{
    if (Tpord != 0.0) {
        return state[powerOrderIndex()];
    }
    // With no power-order lag, WECC bypasses its dip freeze and retains the limits.
    const auto [pmin, pmax] = activeReferenceLimits();
    return std::clamp(state[powerFilterIndex()], pmin, pmax);
}

std::pair<double, double> REECA1::activeReferenceLimits() const
{
    if (initialPLimitsAdjusted) {
        return {std::min(PMIN, initialP), std::max(PMAX, initialP)};
    }
    return {PMIN, PMAX};
}

std::pair<double, double> REECA1::reactiveReferenceLimits() const
{
    if (initialQLimitsAdjusted) {
        return {std::min(QMin, initialQ), std::max(QMax, initialQ)};
    }
    return {QMin, QMax};
}

std::array<double, 4> REECA1::commands(const IOdata& inputs, const double state[]) const
{
    const double voltage = inputs[0];
    const double measured = measuredVoltage(inputs, state);
    const double rawIp = selectedPowerOrder(state) / std::max(voltage, 0.01);
    const double baseIq = reactiveCurrent(inputs, state, measured);
    const double rawIq = baseIq + dipInjection(voltage, measured);
    const double iqCap = curveLimit(measured, Vq, Iq, Imax);
    const double ipCap = activeLimitHeld ? heldActiveLimit : activeLimit(measured, rawIq);
    const auto [ipMin, ipMax] = activeCurrentBounds(inputs, state, ipCap);
    const double active = std::clamp(rawIp, ipMin, ipMax);
    const double reactiveCap = (PQFLAG == 0) ?
        iqCap :
        std::min(iqCap, std::sqrt(std::max(0.0, (Imax * Imax) - (active * active))));
    const double reactive = std::clamp(rawIq, -reactiveCap, reactiveCap);
    std::array<double, 4> result{active, -reactive};
    if (bypassVoltageFilter()) {
        result[voltageBypass] = measured;
    }
    if (bypassReactiveFilter()) {
        result[reactiveBypassIndex()] = baseIq;
    }
    return result;
}

double REECA1::generatorSpeed(const IOdata& inputs) const
{
    if (PFLAG == 0) {
        return 1.0;
    }
    const auto index = speedInputIndex();
    if (std::cmp_less_equal(inputs.size(), index) || !std::isfinite(inputs[index]) ||
        inputs[index] <= 0.0) {
        throw InvalidParameterValue("REECA1 PFLAG=1 requires positive generator speed");
    }
    return inputs[index];
}

std::array<double, 7> REECA1::rates(const IOdata& inputs, const double state[]) const
{
    std::array<double, 7> result{};
    const double voltage = inputs[0];
    const double external = inputs.size() > 3 ? inputs[3] : kNullVal;
    const double speed = generatorSpeed(inputs);
    const double pref =
        (((external == kNullVal ? initialP : external) + optionalIncrement(inputs, 1)) / speed) +
        activeReferenceAdjustment(inputs);
    const double pRate = std::clamp((pref - state[powerFilterIndex()]) / Tpfilt, dPmin, dPmax);
    if (!bypassVoltageFilter()) {
        result[voltageFilter] = (voltage - state[voltageFilter]) / Trv;
    }
    result[powerFilterIndex()] = pRate;
    if (dipMode(voltage)) {
        if (hasStorageSoc()) {
            result[storageSocStateIndex()] = storageSocRate(inputs);
        }
        if (PFFLAG == 1 && supportsPowerFactorControl()) {
            result[powerFactorFilterStateIndex()] =
                (inputs[electricalPowerInputIndex()] - state[powerFactorFilterStateIndex()]) /
                Tpfilt;
        }
        return result;
    }
    const auto [pmin, pmax] = activeReferenceLimits();
    result[powerOrderIndex()] = Tpord == 0.0 ?
        0.0 :
        (std::clamp(speed * state[powerFilterIndex()], pmin, pmax) - state[powerOrderIndex()]) /
            Tpord;
    if (QFLAG != 0) {
        const double vPiRate =
            Kvi * (voltageReference(inputs, state) - measuredVoltage(inputs, state));
        result[reactiveFilterIndex()] = vPiRate;
        if (cascadedVoltageControl()) {
            const auto [qmin, qmax] = reactiveReferenceLimits();
            const double qref = std::clamp(reactivePowerReference(inputs, state), qmin, qmax);
            result[reactivePowerIntegratorIndex()] = Kqi * (qref - reactivePowerFeedback(inputs));
        }
    } else if (!bypassReactiveFilter()) {
        result[reactiveFilterIndex()] =
            (reactiveOrder(inputs, state, voltage) - state[reactiveFilterIndex()]) / Tiq;
    }
    if (hasStorageSoc()) {
        result[storageSocStateIndex()] = storageSocRate(inputs);
    }
    if (PFFLAG == 1 && supportsPowerFactorControl()) {
        result[powerFactorFilterStateIndex()] =
            (inputs[electricalPowerInputIndex()] - state[powerFactorFilterStateIndex()]) / Tpfilt;
    }
    return result;
}

void REECA1::dynObjectInitializeB(const IOdata& inputs,
                                  const IOdata& desiredOutput,
                                  IOdata& fieldSet)
{
    if (inputs.empty() || inputs[0] <= 0 || desiredOutput.size() < 2 || !std::isfinite(inputs[0]) ||
        !std::isfinite(desiredOutput[0]) || !std::isfinite(desiredOutput[1])) {
        throw InvalidParameterValue("REECA1 initial voltage and P/Q");
    }
    initialP = desiredOutput[0];
    initialQ = desiredOutput[1];
    initialVref = Vref0 == 0.0 ? inputs[0] : Vref0;
    if (PFFLAG == 1 && supportsPowerFactorControl()) {
        if (pfaref == kNullVal) {
            initialPowerFactorAngle = (initialP == 0.0) ? 0.0 : std::atan(initialQ / initialP);
        } else {
            initialPowerFactorAngle = pfaref;
        }
        if (!std::isfinite(initialPowerFactorAngle) ||
            std::abs(initialPowerFactorAngle) >= 1.5707963267948966) {
            throw InvalidParameterValue(
                "REECC1 initial power-factor angle must be within +/- pi/2");
        }
    }
    auto* host = getParent() != nullptr ? getParent() : this;
    const auto applyInitialLimit =
        [this, host](double value, double lower, double upper, const char* quantity) {
            if (value >= lower && value <= upper) {
                return false;
            }
            if (strictInitialLimitChecking) {
                throw InvalidParameterValue(
                    "REECA1 initial " + std::string{quantity} + " outside reference limits for " +
                    host->getName() + ": " + std::to_string(value) + " pu (" +
                    std::to_string(lower) + " to " + std::to_string(upper) + ")");
            }
            logging::warning(host,
                             "REECA1 initial {} {} pu is outside reference range [{}, {}]. "
                             "Extending the range to the operating point for this run.",
                             quantity,
                             value,
                             lower,
                             upper);
            return true;
        };
    initialPLimitsAdjusted = applyInitialLimit(initialP, PMIN, PMAX, "P");
    initialQLimitsAdjusted =
        (QFLAG == 0 || cascadedVoltageControl()) && applyInitialLimit(initialQ, QMin, QMax, "Q");
    const bool startsInDip = voltageDip(inputs[0]);
    voltageDipActive = trackDip() && startsInDip;
    auto* state = m_state.data() + algebraicStateCount();
    if (!bypassVoltageFilter()) {
        state[voltageFilter] = inputs[0];
    }
    state[powerFilterIndex()] = initialP / generatorSpeed(inputs);
    state[powerOrderIndex()] = initialP;
    if (hasStorageSoc()) {
        state[storageSocStateIndex()] = initialStorageSoc();
    }
    if (PFFLAG == 1 && supportsPowerFactorControl()) {
        state[powerFactorFilterStateIndex()] = initialP;
    }
    const double injection = dipInjection(inputs[0], inputs[0]);
    if (cascadedVoltageControl()) {
        // At the operating point the measured reactive power equals the
        // requested power in the usual case.  Preserve the general Q-PI
        // error as well, since an attached plant controller can provide a
        // nonzero reactive-power reference increment at initialization.
        const auto [qmin, qmax] = reactiveReferenceLimits();
        const double qError = std::clamp(reactivePowerReference(inputs, state), qmin, qmax) -
            reactivePowerFeedback(inputs);
        const double voltageControlReference = std::clamp(inputs[0], VMIN, VMAX);
        state[reactivePowerIntegratorIndex()] = voltageControlReference - (Kqp * qError);
        state[reactiveFilterIndex()] =
            (initialQ / inputs[0]) - injection - (Kvp * (voltageControlReference - inputs[0]));
    } else if (QFLAG != 0) {
        state[reactiveFilterIndex()] =
            (initialQ / inputs[0]) - injection - (Kvp * (initialVref - inputs[0]));
    } else if (bypassReactiveFilter()) {
        heldReactiveOrder = startsInDip ? (initialQ / inputs[0]) - injection :
                                          reactiveOrder(inputs, state, inputs[0]);
    } else {
        state[reactiveFilterIndex()] = (initialQ / inputs[0]) - (startsInDip ? injection : 0.0);
    }
    heldActiveLimit = activeLimit(inputs[0], reactiveCurrent(inputs, state, inputs[0]) + injection);
    updateCommands(inputs);
    if (std::abs(m_state[ipCommand] - (initialP / inputs[0])) > 1e-8 ||
        std::abs(m_state[iqCommand] + (initialQ / inputs[0])) > 1e-8) {
        throw InvalidParameterValue("REECA1 initial P/Q exceeds current limits for " +
                                    host->getName() + " at V=" + std::to_string(inputs[0]) +
                                    " pu, required Ip=" + std::to_string(initialP / inputs[0]) +
                                    ", Iq=" + std::to_string(-initialQ / inputs[0]) +
                                    ", limited Ip=" + std::to_string(m_state[ipCommand]) +
                                    ", Iq=" + std::to_string(m_state[iqCommand]));
    }
    fieldSet = {m_state[ipCommand], m_state[iqCommand]};
}

void REECA1::derivative(const IOdata& inputs,
                        const StateData& stateData,
                        double deriv[],
                        const SolverMode& sMode)
{
    if (!hasDifferential(sMode)) {
        return;
    }
    const auto loc = offsets.getLocations(stateData, deriv, sMode, this);
    const auto result = rates(inputs, loc.diffStateLoc);
    for (index_t index = 0; index < loc.diffSize; ++index) {
        loc.destDiffLoc[index] = result[index];
    }
}

void REECA1::residual(const IOdata& inputs,
                      const StateData& stateData,
                      double resid[],
                      const SolverMode& sMode)
{
    const auto loc = offsets.getLocations(stateData, resid, sMode, this);
    if (hasAlgebraic(sMode)) {
        const auto current = commands(inputs, loc.diffStateLoc);
        for (index_t row = 0; row < loc.algSize; ++row) {
            loc.destLoc[row] = current[row] - loc.algStateLoc[row];
        }
    }
    if (hasDifferential(sMode)) {
        derivative(inputs, stateData, resid, sMode);
        for (index_t index = 0; index < loc.diffSize; ++index) {
            loc.destDiffLoc[index] -= loc.dstateLoc[index];
        }
    }
}

void REECA1::algebraicUpdate(const IOdata& inputs,
                             const StateData& stateData,
                             double update[],
                             const SolverMode& sMode,
                             double /*alpha*/)
{
    if (!hasAlgebraic(sMode)) {
        return;
    }
    const auto loc = offsets.getLocations(stateData, update, sMode, this);
    const auto current = commands(inputs, loc.diffStateLoc);
    std::copy_n(current.begin(), loc.algSize, loc.destLoc);
}

void REECA1::jacobianElements(const IOdata& inputs,
                              const StateData& stateData,
                              MatrixData<double>& matrixData,
                              const IOlocs& inputLocs,
                              const SolverMode& sMode)
{
    const auto loc = offsets.getLocations(stateData, sMode, this);
    const index_t alg = loc.algOffset;
    const index_t diff = loc.diffOffset;
    const double* state = loc.diffStateLoc;
    if (hasAlgebraic(sMode)) {
        for (index_t row = 0; row < loc.algSize; ++row) {
            matrixData.assign(alg + row, alg + row, -1.0);
        }
        constexpr double step = 1e-6;
        if (!isAlgebraicOnly(sMode)) {
            for (index_t column = 0; column < loc.diffSize; ++column) {
                std::array<double, 7> plus{};
                std::copy_n(state, loc.diffSize, plus.begin());
                auto minus = plus;
                plus[column] += step;
                minus[column] -= step;
                const auto upper = commands(inputs, plus.data());
                const auto lower = commands(inputs, minus.data());
                for (index_t index = 0; index < loc.algSize; ++index) {
                    matrixData.assign(alg + index,
                                      diff + column,
                                      (upper[index] - lower[index]) / (2 * step));
                }
            }
        }
        const auto inputCount = std::min(inputs.size(), inputLocs.size());
        for (std::size_t input = 0; input < inputCount; ++input) {
            if (inputLocs[input] == kNullLocation || inputs[input] == kNullVal) {
                continue;
            }
            auto upperInputs = inputs;
            auto lowerInputs = inputs;
            upperInputs[input] += step;
            lowerInputs[input] -= step;
            const auto upper = commands(upperInputs, state);
            const auto lower = commands(lowerInputs, state);
            for (index_t output = 0; output < loc.algSize; ++output) {
                matrixData.assign(alg + output,
                                  inputLocs[input],
                                  (upper[output] - lower[output]) / (2 * step));
            }
        }
    }
    if (!hasDifferential(sMode)) {
        return;
    }
    if (!bypassVoltageFilter()) {
        matrixData.assign(diff + voltageFilter, diff + voltageFilter, (-1.0 / Trv) - stateData.cj);
        matrixData.assignCheckCol(diff + voltageFilter, inputLocs[0], 1.0 / Trv);
    }
    const double external = inputs.size() > 3 ? inputs[3] : kNullVal;
    const double speed = generatorSpeed(inputs);
    const double rawPref =
        (external == kNullVal ? initialP : external) + optionalIncrement(inputs, 1);
    const double pref = (rawPref / speed) + activeReferenceAdjustment(inputs);
    const double pRaw = (pref - state[powerFilterIndex()]) / Tpfilt;
    const bool pFree = pRaw > dPmin && pRaw < dPmax;
    matrixData.assign(diff + powerFilterIndex(),
                      diff + powerFilterIndex(),
                      (pFree ? -1.0 / Tpfilt : 0.0) - stateData.cj);
    if (pFree && inputLocs.size() > 1 && inputs.size() > 1 && inputs[1] != kNullVal) {
        matrixData.assignCheckCol(diff + powerFilterIndex(), inputLocs[1], 1.0 / (speed * Tpfilt));
    }
    if (pFree && inputLocs.size() > 3 && external != kNullVal) {
        matrixData.assignCheckCol(diff + powerFilterIndex(), inputLocs[3], 1.0 / (speed * Tpfilt));
    }
    if (PFLAG == 1 && pFree && std::cmp_greater(inputLocs.size(), speedInputIndex())) {
        matrixData.assignCheckCol(diff + powerFilterIndex(),
                                  inputLocs[speedInputIndex()],
                                  -rawPref / (speed * speed * Tpfilt));
    }
    if (pFree) {
        activeReferenceJacobian(inputLocs, matrixData, diff + powerFilterIndex(), 1.0 / Tpfilt);
    }
    if (dipMode(inputs[0])) {
        matrixData.assign(diff + powerOrderIndex(), diff + powerOrderIndex(), -stateData.cj);
        if (!bypassReactiveFilter()) {
            matrixData.assign(diff + reactiveFilterIndex(),
                              diff + reactiveFilterIndex(),
                              -stateData.cj);
        }
        if (cascadedVoltageControl()) {
            matrixData.assign(diff + reactivePowerIntegratorIndex(),
                              diff + reactivePowerIntegratorIndex(),
                              -stateData.cj);
        }
    } else {
        matrixData.assign(diff + powerOrderIndex(),
                          diff + powerOrderIndex(),
                          (Tpord == 0.0 ? 0.0 : -1.0 / Tpord) - stateData.cj);
        const double selectedPower = speed * state[powerFilterIndex()];
        const auto [pmin, pmax] = activeReferenceLimits();
        if (Tpord != 0.0 && selectedPower > pmin && selectedPower < pmax) {
            matrixData.assign(diff + powerOrderIndex(), diff + powerFilterIndex(), speed / Tpord);
            if (PFLAG == 1 && std::cmp_greater(inputLocs.size(), speedInputIndex())) {
                matrixData.assignCheckCol(diff + powerOrderIndex(),
                                          inputLocs[speedInputIndex()],
                                          state[powerFilterIndex()] / Tpord);
            }
        }
        const auto [qmin, qmax] = reactiveReferenceLimits();
        if (QFLAG == 0 && !bypassReactiveFilter()) {
            matrixData.assign(diff + reactiveFilterIndex(),
                              diff + reactiveFilterIndex(),
                              (-1.0 / Tiq) - stateData.cj);
            const double qRaw = reactivePowerReference(inputs, state);
            const double qref = std::clamp(qRaw, qmin, qmax);
            const double voltage = std::max(inputs[0], 0.01);
            if (inputs[0] > 0.01) {
                matrixData.assignCheckCol(diff + reactiveFilterIndex(),
                                          inputLocs[0],
                                          -qref / (voltage * voltage * Tiq));
            }
            if (qRaw > qmin && qRaw < qmax && inputLocs.size() > 2 && inputs.size() > 2 &&
                inputs[2] != kNullVal) {
                matrixData.assignCheckCol(diff + reactiveFilterIndex(),
                                          inputLocs[2],
                                          1.0 / (voltage * Tiq));
            }
            if (PFFLAG == 1 && supportsPowerFactorControl() && qRaw > qmin && qRaw < qmax) {
                matrixData.assign(diff + reactiveFilterIndex(),
                                  diff + powerFactorFilterStateIndex(),
                                  std::tan(initialPowerFactorAngle) / (voltage * Tiq));
            }
        } else if (QFLAG != 0) {
            const double qRaw = reactivePowerReference(inputs, state);
            const bool qFree = qRaw > qmin && qRaw < qmax;
            matrixData.assign(diff + reactiveFilterIndex(),
                              diff + reactiveFilterIndex(),
                              -stateData.cj);
            if (bypassVoltageFilter()) {
                matrixData.assignCheckCol(diff + reactiveFilterIndex(), inputLocs[0], -Kvi);
            } else {
                matrixData.assign(diff + reactiveFilterIndex(), diff + voltageFilter, -Kvi);
            }
            if (cascadedVoltageControl()) {
                const double qError = std::clamp(qRaw, qmin, qmax) - reactivePowerFeedback(inputs);
                const double qPiRaw = (Kqp * qError) + state[reactivePowerIntegratorIndex()];
                const bool qPiFree = qPiRaw > VMIN && qPiRaw < VMAX;
                matrixData.assign(diff + reactivePowerIntegratorIndex(),
                                  diff + reactivePowerIntegratorIndex(),
                                  -stateData.cj);
                if (qFree && inputLocs.size() > 2 && inputs.size() > 2 && inputs[2] != kNullVal) {
                    matrixData.assignCheckCol(diff + reactivePowerIntegratorIndex(),
                                              inputLocs[2],
                                              Kqi);
                }
                if (qFree && inputLocs.size() > 4 && inputs.size() > 4 && inputs[4] != kNullVal) {
                    matrixData.assignCheckCol(diff + reactivePowerIntegratorIndex(),
                                              inputLocs[4],
                                              -Kqi);
                }
                if (PFFLAG == 1 && supportsPowerFactorControl() && qFree) {
                    matrixData.assign(diff + reactivePowerIntegratorIndex(),
                                      diff + powerFactorFilterStateIndex(),
                                      Kqi * std::tan(initialPowerFactorAngle));
                }
                if (qPiFree) {
                    matrixData.assign(diff + reactiveFilterIndex(),
                                      diff + reactivePowerIntegratorIndex(),
                                      Kvi);
                    if (qFree && inputLocs.size() > 2 && inputs.size() > 2 &&
                        inputs[2] != kNullVal) {
                        matrixData.assignCheckCol(diff + reactiveFilterIndex(),
                                                  inputLocs[2],
                                                  Kvi * Kqp);
                    }
                    if (qFree && inputLocs.size() > 4 && inputs.size() > 4 &&
                        inputs[4] != kNullVal) {
                        matrixData.assignCheckCol(diff + reactiveFilterIndex(),
                                                  inputLocs[4],
                                                  -Kvi * Kqp);
                    }
                    if (PFFLAG == 1 && supportsPowerFactorControl() && qFree) {
                        matrixData.assign(diff + reactiveFilterIndex(),
                                          diff + powerFactorFilterStateIndex(),
                                          Kvi * Kqp * std::tan(initialPowerFactorAngle));
                    }
                }
            } else if (inputLocs.size() > 2 && inputs.size() > 2 && inputs[2] != kNullVal) {
                matrixData.assignCheckCol(diff + reactiveFilterIndex(), inputLocs[2], Kvi);
            }
        }
    }
    if (hasStorageSoc()) {
        const auto socIndex = storageSocStateIndex();
        const auto powerIndex = electricalPowerInputIndex();
        matrixData.assign(diff + socIndex, diff + socIndex, -stateData.cj);
        if (std::cmp_greater(inputLocs.size(), powerIndex)) {
            matrixData.assignCheckCol(diff + socIndex,
                                      inputLocs[powerIndex],
                                      -1.0 / storageSocTimeConstant());
        }
    }
    if (PFFLAG == 1 && supportsPowerFactorControl()) {
        const auto filterIndex = powerFactorFilterStateIndex();
        const auto powerIndex = electricalPowerInputIndex();
        matrixData.assign(diff + filterIndex, diff + filterIndex, (-1.0 / Tpfilt) - stateData.cj);
        if (std::cmp_greater(inputLocs.size(), powerIndex)) {
            matrixData.assignCheckCol(diff + filterIndex, inputLocs[powerIndex], 1.0 / Tpfilt);
        }
    }
}

void REECA1::timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*sMode*/)
{
    const double deltaTime = time - prevTime;
    if (deltaTime < 0) {
        throw InvalidParameterValue("REECA1 timestep precedes current time");
    }
    if (trackDip() && voltageDip(inputs[0]) != voltageDipActive) {
        transition(time, inputs, !voltageDipActive);
    }
    if (releaseHolds(time)) {
        alert(this, JAC_COUNT_CHANGE);
    }
    auto* state = m_state.data() + algebraicStateCount();
    const auto rate = rates(inputs, state);
    for (index_t index = 0; index < offsets.local().local.diffSize; ++index) {
        state[index] += deltaTime * rate[index];
    }
    updateCommands(inputs);
    prevTime = time;
}

IOdata REECA1::getOutputs(const IOdata& /*inputs*/,
                          const StateData& stateData,
                          const SolverMode& sMode) const
{
    const auto loc = offsets.getLocations(stateData, sMode, this);
    IOdata outputs{loc.algStateLoc[ipCommand],
                   loc.algStateLoc[iqCommand],
                   selectedPowerOrder(loc.diffStateLoc)};
    if (hasStorageSoc()) {
        outputs.push_back(loc.diffStateLoc[storageSocStateIndex()]);
    }
    return outputs;
}

double REECA1::getOutput(const IOdata& inputs,
                         const StateData& stateData,
                         const SolverMode& sMode,
                         index_t outputNum) const
{
    if (outputNum == 2) {
        const auto* state = offsets.getLocations(stateData, sMode, this).diffStateLoc;
        return selectedPowerOrder(state);
    }
    if (outputNum == 3 && hasStorageSoc()) {
        return offsets.getLocations(stateData, sMode, this).diffStateLoc[storageSocStateIndex()];
    }
    return RenewableComponent::getOutput(inputs, stateData, sMode, outputNum);
}

index_t REECA1::getOutputLoc(const SolverMode& sMode, index_t outputNum) const
{
    if (outputNum == 2) {
        return offsets.getDiffOffset(sMode) +
            (Tpord == 0.0 ? powerFilterIndex() : powerOrderIndex());
    }
    if (outputNum == 3 && hasStorageSoc()) {
        return offsets.getDiffOffset(sMode) + storageSocStateIndex();
    }
    return RenewableComponent::getOutputLoc(sMode, outputNum);
}

void REECA1::outputPartialDerivatives(const IOdata& /*inputs*/,
                                      const StateData& /*stateDataValue*/,
                                      MatrixData<double>& matrixData,
                                      const SolverMode& sMode)
{
    const auto alg = offsets.getAlgOffset(sMode);
    matrixData.assign(ipCommand, alg + ipCommand, 1.0);
    matrixData.assign(iqCommand, alg + iqCommand, 1.0);
    matrixData.assign(2,
                      offsets.getDiffOffset(sMode) +
                          (Tpord == 0.0 ? powerFilterIndex() : powerOrderIndex()),
                      1.0);
    if (hasStorageSoc()) {
        matrixData.assign(3, offsets.getDiffOffset(sMode) + storageSocStateIndex(), 1.0);
    }
}

void REECA1::updateCommands(const IOdata& inputs)
{
    const auto current = commands(inputs, m_state.data() + algebraicStateCount());
    std::copy_n(current.begin(), algebraicStateCount(), m_state.begin());
}

void REECA1::transition(CoreTime time, const IOdata& inputs, bool entering)
{
    const auto* state = m_state.data() + algebraicStateCount();
    if (entering) {
        if (bypassReactiveFilter()) {
            // Preserve the last solved order when the network voltage jumps at a fault.
            heldReactiveOrder = m_state[reactiveBypassIndex()];
        }
        activeLimitHeld = false;
        reactiveInjectionHeld = false;
    } else {
        if (Thld2 > 0.0) {
            // Capture the final dip limit before switching off dip injection. The
            // solved voltage is also available when a fault clears discontinuously.
            const double measured =
                bypassVoltageFilter() ? m_state[voltageBypass] : state[voltageFilter];
            const double reactive =
                reactiveCurrent(inputs, state, measured) + dipInjection(inputs[0], measured);
            heldActiveLimit = activeLimit(measured, reactive);
            activeLimitHeld = true;
            activeLimitRelease = time + Thld2;
        }
        if (Thld != 0.0) {
            reactiveInjectionHeld = true;
            reactiveInjectionRelease = time + std::abs(Thld);
        }
    }
    voltageDipActive = entering;
    alert(this, JAC_COUNT_CHANGE);
}

bool REECA1::releaseHolds(CoreTime time)
{
    const bool releaseActive = activeLimitHeld && time >= activeLimitRelease - 1e-9;
    const bool releaseReactive = reactiveInjectionHeld && time >= reactiveInjectionRelease - 1e-9;
    if (releaseActive) {
        activeLimitHeld = false;
    }
    if (releaseReactive) {
        reactiveInjectionHeld = false;
    }
    return releaseActive || releaseReactive;
}

void REECA1::rootTest(const IOdata& inputs,
                      const StateData& stateData,
                      double roots[],
                      const SolverMode& sMode)
{
    if (!trackDip()) {
        return;
    }
    // Keep the voltage-dip root away from zero for small initialization noise
    // in terminal voltage, then use the same margin for recovery hysteresis.
    constexpr double hysteresis = 2e-6;
    auto root = offsets.getRootOffset(sMode);
    const double voltage = inputs[0];
    const double distance = std::min(voltage - Vdip, Vup - voltage);
    roots[root++] = distance + (voltageDipActive ? -hysteresis : hysteresis);
    if (Thld2 > 0.0) {
        roots[root++] =
            activeLimitHeld ? static_cast<double>(activeLimitRelease - stateData.time) : 1.0;
    }
    if (Thld != 0.0) {
        roots[root] = reactiveInjectionHeld ?
            static_cast<double>(reactiveInjectionRelease - stateData.time) :
            1.0;
    }
}

void REECA1::rootTrigger(CoreTime time,
                         const IOdata& inputs,
                         const std::vector<int>& rootMask,
                         const SolverMode& sMode)
{
    if (!trackDip()) {
        return;
    }
    const auto root = offsets.getRootOffset(sMode);
    const bool entering = rootMask[root] < 0;
    if (rootMask[root] != 0 && entering != voltageDipActive) {
        transition(time, inputs, entering);
    }
    if (releaseHolds(time)) {
        alert(this, JAC_COUNT_CHANGE);
    }
    updateCommands(inputs);
}

ChangeCode REECA1::rootCheck(const IOdata& inputs,
                             const StateData& stateDataValue,
                             const SolverMode& /*sMode*/,
                             CheckLevel /*level*/)
{
    if (!trackDip()) {
        return ChangeCode::NO_CHANGE;
    }
    const auto time = stateDataValue.empty() ? prevTime : stateDataValue.time;
    const bool dip = voltageDip(inputs[0]);
    const bool dipChanged = dip != voltageDipActive;
    if (dipChanged) {
        // Network events can cross a threshold without a continuous root crossing.
        transition(time, inputs, dip);
    }
    const bool released = releaseHolds(time);
    if (released) {
        alert(this, JAC_COUNT_CHANGE);
    }
    if (dipChanged || released) {
        updateCommands(inputs);
        return ChangeCode::JACOBIAN_CHANGE;
    }
    return ChangeCode::NO_CHANGE;
}

}  // namespace griddyn
