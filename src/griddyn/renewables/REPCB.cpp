/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "REPCB.h"

#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "griddyn/GridBus.h"
#include "griddyn/Link.h"
#include "utilities/MatrixDataCustomWriteOnly.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace griddyn {
namespace {
    double applyDeadband(double value, double lower, double upper)
    {
        return value - std::clamp(value, lower, upper);
    }

    double piRate(double error, double gain, double rawOutput, double lower, double upper)
    {
        const double rate = gain * error;
        if ((rawOutput <= lower && rate < 0.0) || (rawOutput >= upper && rate > 0.0)) {
            return 0.0;
        }
        return rate;
    }
}  // namespace

REPCB::REPCB(const std::string& name): BusMeasurementSensor(name) {}

const ModelDescription& REPCB::getModelDescription() const
{
    static const auto description =
        ModelDescription::define<REPCB>("REPCB",
                                        &BusMeasurementSensor::getModelDescription(),
                                        {parameter({"deltavref"},
                                                   &REPCB::voltageReferenceChange,
                                                   units::one,
                                                   "Voltage reference increment"),
                                         parameter({"deltaqref"},
                                                   &REPCB::reactiveReferenceChange,
                                                   units::one,
                                                   "Reactive reference increment"),
                                         parameter({"deltapref"},
                                                   &REPCB::activeReferenceChange,
                                                   units::one,
                                                   "Active reference increment"),
                                         localState("initialMeasuredVoltage",
                                                    &REPCB::initialMeasuredVoltage,
                                                    "Initial reactive-loop measurement"),
                                         localState("initialMeasuredPower",
                                                    &REPCB::initialMeasuredPower,
                                                    "Initial branch active power"),
                                         localState("initialFrequency",
                                                    &REPCB::initialFrequency,
                                                    "Initial regulated-bus frequency")});
    return description;
}

CoreObject* REPCB::clone(CoreObject* obj) const
{
    auto* copy = cloneBase<REPCB, BusMeasurementSensor>(this, obj);
    if (copy != nullptr) {
        copy->parameters = parameters;
        copy->deviceParameters = deviceParameters;
        copy->branchBus = branchBus;
        copy->branchCircuit = branchCircuit;
        copy->initialMeasuredVoltage = initialMeasuredVoltage;
        copy->initialMeasuredPower = initialMeasuredPower;
        copy->initialFrequency = initialFrequency;
        copy->voltageReferenceChange = voltageReferenceChange;
        copy->reactiveReferenceChange = reactiveReferenceChange;
        copy->activeReferenceChange = activeReferenceChange;
        copy->monitoredLink = nullptr;
    }
    return copy;
}

void REPCB::set(std::string_view field, double value, units::unit unitType)
{
    if (!isSetHandled(getModelDescription().trySetLocal(*this, field, value, unitType))) {
        BusMeasurementSensor::set(field, value, unitType);
    }
}

double REPCB::get(std::string_view field, units::unit unitType) const
{
    if (const auto value = getModelDescription().tryGetLocal(*this, field, unitType)) {
        return *value;
    }
    return BusMeasurementSensor::get(field, unitType);
}

void REPCB::configure(GridBus& regulatedBus,
                      index_t otherBranchBus,
                      index_t circuit,
                      const Parameters& values,
                      std::vector<Device> devices)
{
    if (checkFlag(DYN_INITIALIZED)) {
        throw InvalidParameterValue("REPC_B configuration requires a dynamic reset");
    }
    setSource(&regulatedBus);
    if (values.frequencyControl) {
        regulatedBus.setFlag("compute_frequency", true);
    }
    branchBus = otherBranchBus;
    branchCircuit = circuit;
    parameters = values;
    deviceParameters = std::move(devices);
}

void REPCB::dynObjectInitializeA(CoreTime time0, std::uint32_t flags)
{
    BusMeasurementSensor::dynObjectInitializeA(time0, flags);
    const auto& p = parameters;
    const std::array values{p.tfltr, p.kp,   p.ki,   p.tft,   p.tfv,   p.vfrz,   p.rc,
                            p.xc,    p.kc,   p.emax, p.emin,  p.dbd,   p.qmax,   p.qmin,
                            p.kpg,   p.kig,  p.tp,   p.fdbd1, p.fdbd2, p.femax,  p.femin,
                            p.pmax,  p.pmin, p.tlag, p.ddn,   p.dup,   p.mvaBase};
    if (!std::all_of(values.begin(),
                     values.end(),
                     [](double value) { return std::isfinite(value); }) ||
        p.tfltr < 0 || p.tft < 0 || p.tfv < 0 || (p.tfv == 0 && p.tft != 0) || p.tp < 0 ||
        p.tlag < 0 || p.dbd < 0 || p.fdbd1 > 0 || p.fdbd2 < 0 || p.mvaBase < 0 || p.emin > 0 ||
        p.emax < 0 || p.femin > 0 || p.femax < 0 || p.qmin > p.qmax || p.pmin > p.pmax ||
        deviceParameters.empty()) {
        throw InvalidParameterValue("REPC_B parameters for " + getName());
    }
    monitoredLink = nullptr;
    for (index_t index = 0; auto* link = bus()->getLink(index); ++index) {
        const auto terminal = link->getTerminalBus(1) == bus() ? 1U : 2U;
        const auto* otherBus = link->getTerminalBus(3U - terminal);
        if (otherBus != nullptr && otherBus->getUserID() == branchBus &&
            link->get("circuit") == static_cast<double>(branchCircuit)) {
            if (monitoredLink != nullptr) {
                throw InvalidParameterValue("REPC_B ambiguous monitored branch for " + getName());
            }
            monitoredLink = link;
            monitoredTerminal = terminal;
        }
    }
    if (monitoredLink == nullptr) {
        throw InvalidParameterValue("REPC_B monitored branch was not found for " + getName());
    }
    measurementScale = p.mvaBase > 0.0 ? systemBasePower / p.mvaBase : 1.0;
    differentialCount = 0;
    const auto stateIndex = [this](bool allocate) {
        return allocate ? differentialCount++ : kNullLocation;
    };
    filterLocations = {stateIndex(p.tfltr > 0.0),
                       stateIndex(true),
                       stateIndex(p.tfv > 0.0),
                       stateIndex(p.frequencyControl && p.tp > 0.0),
                       stateIndex(p.frequencyControl),
                       stateIndex(p.frequencyControl && p.tlag > 0.0)};
    deviceFilterLocations.clear();
    for (const auto& device : deviceParameters) {
        if (!std::isfinite(device.tw) || device.tw < 0 || !std::isfinite(device.kw) ||
            !std::isfinite(device.kz)) {
            throw InvalidParameterValue("REPC_B device weights or lag for " + getName());
        }
        deviceFilterLocations.push_back(stateIndex(p.frequencyControl && device.tw > 0.0));
        deviceFilterLocations.push_back(stateIndex(device.tw > 0.0));
    }
    m_outputSize = 2 * deviceCount();
    defineStates(m_outputSize, differentialCount);
    offsets.local().local.jacSize = (m_outputSize + differentialCount) * (differentialCount + 7);
}

REPCB::Measurements REPCB::measurements(const StateData& stateData, const SolverMode& mode) const
{
    monitoredLink->updateLocalCache({}, stateData, mode);
    const bool connected = monitoredLink->isConnected();
    return {bus()->getVoltage(stateData, mode),
            connected ? measurementScale * monitoredLink->getRealPower(monitoredTerminal) : 0.0,
            connected ? measurementScale * monitoredLink->getReactivePower(monitoredTerminal) : 0.0,
            parameters.frequencyControl ? bus()->getFreq(stateData, mode) : 1.0};
}

double REPCB::reactiveInput(const Measurements& values) const
{
    const auto& p = parameters;
    if (!p.voltageControl) {
        return values[reactivePower];
    }
    if (!p.lineDropCompensation) {
        return values[voltage] + p.kc * values[reactivePower];
    }
    // In the regulated terminal frame I = conj(P + jQ) / |V|.
    const double denominator = std::max(values[voltage], 0.01);
    const double realDrop =
        (p.rc * values[activePower] + p.xc * values[reactivePower]) / denominator;
    const double imagDrop =
        (p.xc * values[activePower] - p.rc * values[reactivePower]) / denominator;
    return std::hypot(values[voltage] - realDrop, imagDrop);
}

void REPCB::dynObjectInitializeB(const IOdata& inputs,
                                 const IOdata& desiredOutput,
                                 IOdata& fieldSet)
{
    const auto nominal = measurements(emptyStateData, cLocalSolverMode);
    initialMeasuredVoltage = reactiveInput(nominal);
    initialMeasuredPower = nominal[activePower];
    initialFrequency = nominal[frequency];
    std::fill(m_state.begin(), m_state.end(), 0.0);
    if (filterLocations[reactiveMeasurement] != kNullLocation) {
        m_state[m_outputSize + filterLocations[reactiveMeasurement]] = initialMeasuredVoltage;
    }
    if (filterLocations[activeMeasurement] != kNullLocation) {
        m_state[m_outputSize + filterLocations[activeMeasurement]] = initialMeasuredPower;
    }
    BusMeasurementSensor::dynObjectInitializeB(inputs, desiredOutput, fieldSet);
}

index_t REPCB::outputState(index_t outNum) const
{
    return outNum < m_outputSize ? outNum : kNullLocation;
}

void REPCB::evaluate(const Measurements& values,
                     const double state[],
                     std::span<double> commands,
                     std::span<double> rates) const
{
    const auto& p = parameters;
    const auto lag = [state, rates](double input, double timeConstant, index_t location) {
        if (location == kNullLocation) {
            return input;
        }
        rates[location] = (input - state[location]) / timeConstant;
        return state[location];
    };
    const double reactiveMeasurementValue =
        lag(reactiveInput(values), p.tfltr, filterLocations[reactiveMeasurement]);
    const double referenceChange =
        p.voltageControl ? voltageReferenceChange : reactiveReferenceChange;
    const double reactiveError = std::clamp(applyDeadband(initialMeasuredVoltage + referenceChange -
                                                              reactiveMeasurementValue,
                                                          -p.dbd,
                                                          p.dbd),
                                            p.emin,
                                            p.emax);
    const auto qIntegral = filterLocations[reactivePI];
    const double qLower = std::min(p.qmin, 0.0);
    const double qUpper = std::max(p.qmax, 0.0);
    const double qRaw = p.kp * reactiveError + state[qIntegral];
    const double qLimited = std::clamp(qRaw, qLower, qUpper);
    rates[qIntegral] =
        values[voltage] < p.vfrz ? 0.0 : piRate(reactiveError, p.ki, qRaw, qLower, qUpper);
    const double qLagged = lag(qLimited, p.tfv, filterLocations[reactiveLag]);
    const double qCommand = p.tfv > 0 ? qLagged + (p.tft / p.tfv) * (qLimited - qLagged) : qLagged;

    double pCommand = 0.0;
    if (p.frequencyControl) {
        const double frequencyError =
            applyDeadband(initialFrequency - values[frequency], p.fdbd1, p.fdbd2);
        const double droop = (frequencyError >= 0.0 ? p.dup : p.ddn) * frequencyError;
        const double measuredPower =
            lag(values[activePower], p.tp, filterLocations[activeMeasurement]);
        const double activeError =
            std::clamp(initialMeasuredPower + activeReferenceChange - measuredPower + droop,
                       p.femin,
                       p.femax);
        const auto pIntegral = filterLocations[activePI];
        const double pLower = std::min(p.pmin, 0.0);
        const double pUpper = std::max(p.pmax, 0.0);
        const double pRaw = p.kpg * activeError + state[pIntegral];
        rates[pIntegral] = piRate(activeError, p.kig, pRaw, pLower, pUpper);
        pCommand = lag(std::clamp(pRaw, pLower, pUpper), p.tlag, filterLocations[activeLag]);
    }

    for (index_t index = 0; index < deviceCount(); ++index) {
        const auto& device = deviceParameters[index];
        commands[2 * index] =
            lag(device.kz * pCommand, device.tw, deviceFilterLocations[2 * index]);
        commands[2 * index + 1] =
            lag(device.kw * qCommand, device.tw, deviceFilterLocations[2 * index + 1]);
    }
}

void REPCB::residual(const IOdata&,
                     const StateData& stateData,
                     double resid[],
                     const SolverMode& mode)
{
    const auto loc = offsets.getLocations(stateData, resid, mode, this);
    IOdata commands(m_outputSize);
    IOdata rates(differentialCount);
    evaluate(measurements(stateData, mode), loc.diffStateLoc, commands, rates);
    if (hasAlgebraic(mode)) {
        for (index_t row = 0; row < m_outputSize; ++row) {
            loc.destLoc[row] = commands[row] - loc.algStateLoc[row];
        }
    }
    if (hasDifferential(mode)) {
        for (index_t row = 0; row < differentialCount; ++row) {
            loc.destDiffLoc[row] = rates[row] - loc.dstateLoc[row];
        }
    }
}

void REPCB::derivative(const IOdata&,
                       const StateData& stateData,
                       double deriv[],
                       const SolverMode& mode)
{
    if (hasDifferential(mode)) {
        const auto loc = offsets.getLocations(stateData, deriv, mode, this);
        IOdata commands(m_outputSize);
        evaluate(measurements(stateData, mode),
                 loc.diffStateLoc,
                 commands,
                 {loc.destDiffLoc, static_cast<std::size_t>(differentialCount)});
    }
}

void REPCB::algebraicUpdate(const IOdata&,
                            const StateData& stateData,
                            double update[],
                            const SolverMode& mode,
                            double)
{
    if (hasAlgebraic(mode)) {
        const auto loc = offsets.getLocations(stateData, update, mode, this);
        IOdata rates(differentialCount);
        evaluate(measurements(stateData, mode),
                 loc.diffStateLoc,
                 {loc.destLoc, static_cast<std::size_t>(m_outputSize)},
                 rates);
    }
}

void REPCB::jacobianElements(const IOdata&,
                             const StateData& stateData,
                             MatrixData<double>& matrix,
                             const IOlocs&,
                             const SolverMode& mode)
{
    const auto loc = offsets.getLocations(stateData, mode, this);
    const auto values = measurements(stateData, mode);
    IOdata state(loc.diffStateLoc, loc.diffStateLoc + differentialCount);
    IOdata baseCommands(m_outputSize), commands(m_outputSize);
    IOdata baseRates(differentialCount), rates(differentialCount);
    evaluate(values, state.data(), baseCommands, baseRates);
    constexpr double step = 1e-7;
    const auto addColumn = [&](index_t column, double scale) {
        if (column == kNullLocation || scale == 0.0) {
            return;
        }
        if (hasAlgebraic(mode)) {
            for (index_t row = 0; row < m_outputSize; ++row) {
                if (commands[row] != baseCommands[row]) {
                    matrix.assign(loc.algOffset + row,
                                  column,
                                  scale * (commands[row] - baseCommands[row]) / step);
                }
            }
        }
        if (hasDifferential(mode)) {
            for (index_t row = 0; row < differentialCount; ++row) {
                if (rates[row] != baseRates[row]) {
                    matrix.assign(loc.diffOffset + row,
                                  column,
                                  scale * (rates[row] - baseRates[row]) / step);
                }
            }
        }
    };
    if (hasAlgebraic(mode)) {
        for (index_t row = 0; row < m_outputSize; ++row) {
            matrix.assign(loc.algOffset + row, loc.algOffset + row, -1.0);
        }
    }
    if (hasDifferential(mode)) {
        for (index_t column = 0; column < differentialCount; ++column) {
            state[column] += step;
            evaluate(values, state.data(), commands, rates);
            state[column] = loc.diffStateLoc[column];
            addColumn(loc.diffOffset + column, 1.0);
            matrix.assign(loc.diffOffset + column, loc.diffOffset + column, -stateData.cj);
        }
    }
    for (const auto field : {voltage, frequency}) {
        if (field == frequency && !parameters.frequencyControl) {
            continue;
        }
        auto perturbed = values;
        perturbed[field] += step;
        evaluate(perturbed, state.data(), commands, rates);
        addColumn(bus()->getOutputLoc(mode,
                                      field == voltage ? VOLTAGE_IN_LOCATION :
                                                         FREQUENCY_IN_LOCATION),
                  1.0);
    }
    if (monitoredLink->isConnected()) {
        const IOlocs inputLocations{bus()->getOutputLoc(mode, VOLTAGE_IN_LOCATION),
                                    bus()->getOutputLoc(mode, ANGLE_IN_LOCATION)};
        for (const auto field : {activePower, reactivePower}) {
            auto perturbed = values;
            perturbed[field] += step;
            evaluate(perturbed, state.data(), commands, rates);
            MatrixDataCustomWriteOnly<double> map;
            map.setFunction([&](index_t row, index_t column, double value) {
                if (row == (field == activePower ? POUT_LOCATION : QOUT_LOCATION)) {
                    addColumn(column, measurementScale * value);
                }
            });
            monitoredLink->ioPartialDerivatives(
                monitoredTerminal, stateData, map, inputLocations, mode);
            monitoredLink->outputPartialDerivatives(monitoredTerminal, stateData, map, mode);
        }
    }
}

void REPCB::timestep(CoreTime time, const IOdata&, const SolverMode& mode)
{
    auto* state = m_state.data() + m_outputSize;
    IOdata rates(differentialCount);
    const auto values = measurements(emptyStateData, mode);
    const std::span<double> commands{m_state.data(), static_cast<std::size_t>(m_outputSize)};
    evaluate(values, state, commands, rates);
    const double elapsed = time - prevTime;
    for (index_t index = 0; index < differentialCount; ++index) {
        state[index] += elapsed * rates[index];
    }
    evaluate(values, state, commands, rates);
    prevTime = time;
}

}  // namespace griddyn
