/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "Svd.h"

#include "../GridArea.h"
#include "../GridBus.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "core/ObjectFactoryTemplates.hpp"
#include "gmlc/utilities/stringConversion.h"
#include "griddyn/primary/AcBus.h"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace griddyn::loads {
static TypeFactory<Svd>
    gSvdld("load",
           std::to_array<std::string_view>({"Svd", "switched shunt", "switchedshunt", "ssd"}));

using gmlc::utilities::convertToLowerCase;
using gmlc::utilities::numeric_conversion;
using units::convert;
using units::puMW;
using units::puV;
using units::unit;

const ModelDescription& Svd::getModelDescription() const
{
    static const auto description = ModelDescription::define<Svd>(
        "Svd",
        &RampLoad::getModelDescription(),
        {parameter({"participation"}, &Svd::participation, units::one, "A participation factor"),
         parameter({"vref"}, &Svd::andesVref, units::one, "Andes vref"),
         parameter({"dv"}, &Svd::andesDv, units::one, "Andes dv"),
         parameter({"dt"}, &Svd::andesDt, units::second, "Andes dt"),
         parameter({"adjm", "adjustmentmethod"},
                   &Svd::adjustmentMethod,
                   units::one,
                   "RAW ADJM metadata; exact PSS/E switching method is not modeled"),
         command({"blocks", "block"}, units::defunit, "Configure blocks", ModelFieldType::STRING),
         command({"mode"}, units::defunit, "Configure mode", ModelFieldType::STRING),
         command({"control"}, units::defunit, "Configure control", ModelFieldType::STRING),
         command({"qlow"}, units::defunit, "Set qlow"),
         command({"qhigh"}, units::defunit, "Set qhigh"),
         command({"qmin"}, units::defunit, "Set qmin"),
         command({"qmax"}, units::defunit, "Set qmax"),
         command({"vmax"}, units::defunit, "Set vmax"),
         command({"vmin"}, units::defunit, "Set vmin"),
         command({"yq"}, units::defunit, "Set yq"),
         command({"step"}, units::defunit, "Set step"),
         command({"min_iter"}, units::defunit, "Set min iter"),
         command({"err_tol"}, units::defunit, "Set err tol"),
         command({"count"}, units::defunit, "Set count"),
         state<Svd>(
             {"susceptance"},
             units::one,
             [](const auto& model, const auto& mode) {
                 return model.hasContinuousPowerFlowState(mode) ? model.getOffsets(mode).algOffset :
                                                                  kInvalidLocation;
             },
             "Solver variable susceptance")});
    return description;
}

Svd::Svd(const std::string& objName): RampLoad(objName) {}
Svd::Svd(double realPower, double reactivePower, const std::string& objName):
    RampLoad(realPower, reactivePower, objName)
{
    opFlags.set(ADJUSTABLE_Q);
}

Svd::~Svd() = default;
CoreObject* Svd::clone(CoreObject* obj) const
{
    auto* load = cloneBase<Svd, RampLoad>(this, obj);
    if (load == nullptr) {
        return obj;
    }

    load->Qmin = Qmin;
    load->Qmax = Qmax;
    load->Vmin = Vmin;
    load->Vmax = Vmax;

    load->Qlow = Qlow;
    load->Qhigh = Qhigh;
    load->continuousStages = continuousStages;
    load->acceptedSusceptance = acceptedSusceptance;
    load->holdContinuousSusceptance = holdContinuousSusceptance;
    load->currentStep = currentStep;
    load->stepCount = stepCount;
    load->Cblocks = Cblocks;
    load->currentBlockSteps = currentBlockSteps;
    load->hasLastDiscreteAdjustment = hasLastDiscreteAdjustment;
    load->lastAdjustmentFromSteps = lastAdjustmentFromSteps;
    load->lastAdjustmentToSteps = lastAdjustmentToSteps;
    load->lastAdjustmentVoltage = lastAdjustmentVoltage;
    load->lastAdjustmentIteration = lastAdjustmentIteration;
    load->hasOvershootHold = hasOvershootHold;
    load->overshootHeldSteps = overshootHeldSteps;
    load->overshootBlockedSteps = overshootBlockedSteps;
    load->overshootHeldOnHighSide = overshootHeldOnHighSide;
    load->overshootHoldVoltage = overshootHoldVoltage;
    load->adjustmentMethod = adjustmentMethod;
    load->participation = participation;
    load->andesBankMode = andesBankMode;
    load->andesGs = andesGs;
    load->andesBs = andesBs;
    load->andesNs = andesNs;
    load->andesVref = andesVref;
    load->andesDv = andesDv;
    load->andesDt = andesDt;
    load->andesBaseG = andesBaseG;
    load->andesBaseB = andesBaseB;
    load->andesStep = andesStep;
    load->andesLastSwitchTime = andesLastSwitchTime;
    load->minIter = minIter;
    load->errTol = errTol;
    return load;
}

void Svd::setControlBus(GridBus* cBus)
{
    if (cBus != nullptr) {
        controlBus = cBus;
    }
}

void Svd::setLoad(double level, units::unit unitType)
{
    const double dlevel = convert(level, unitType, puMW, systemBasePower);
    const int setLevel = checkSetting(dlevel);
    if (setLevel >= 0) {
        setYq(dlevel);
        currentBlockSteps = blockStepsForLevel(dlevel);
        currentStep = 0;
        for (const auto steps : currentBlockSteps) {
            currentStep += steps;
        }
        hasLastDiscreteAdjustment = false;
        hasOvershootHold = false;
    }
}

void Svd::setLoad(double plevel, double qlevel, units::unit unitType)
{
    setup(convert(plevel, unitType, puMW, systemBasePower));
    const double dlevel = convert(qlevel, unitType, puMW, systemBasePower);
    const int setLevel = checkSetting(dlevel);
    if (setLevel >= 0) {
        setYq(dlevel);
        currentBlockSteps = blockStepsForLevel(dlevel);
        currentStep = 0;
        for (const auto steps : currentBlockSteps) {
            currentStep += steps;
        }
        hasLastDiscreteAdjustment = false;
        hasOvershootHold = false;
    }
}

int Svd::checkSetting(double level)
{
    if (level == 0.0) {
        return 0;
    }
    if (opFlags[CONTINUOUS_FLAG]) {
        const auto qMin = (std::min)(Qlow, Qhigh);
        const auto qMax = (std::max)(Qlow, Qhigh);
        return ((level >= qMin) && (level <= qMax)) ? 1 : -1;
    }

    if (Cblocks.empty()) {
        return -1;
    }

    while (true) {
        int setting = 0;
        double totalQ = Qlow;
        if (!opFlags[REVERSE_CONTROL_FLAG]) {
            auto block = Cblocks.begin();
            while (std::abs(totalQ) < std::abs(level)) {
                for (int kk = 0; kk < (*block).first; ++kk) {
                    totalQ += (*block).second;
                    ++setting;
                    if (std::abs(totalQ - level) < 0.00001) {
                        return setting;
                    }
                }
                ++block;
                if (block == Cblocks.end()) {
                    break;
                }
            }
        } else {
            auto block = Cblocks.rbegin();
            while (std::abs(totalQ) < std::abs(level)) {
                for (int kk = 0; kk < (*block).first; ++kk) {
                    totalQ += (*block).second;
                    ++setting;
                    if (std::abs(totalQ - level) < 0.00001) {
                        return setting;
                    }
                }
                ++block;
                if (block == Cblocks.rend()) {
                    break;
                }
            }
        }
        if (std::abs(totalQ) > std::abs(level)) {
            if (opFlags[REVERSE_TOGGLED_FLAG]) {
                opFlags.flip(REVERSE_CONTROL_FLAG);
                opFlags.reset(REVERSE_TOGGLED_FLAG);
                logging::warning(this, "unable to match requested level");
            } else {
                opFlags.flip(REVERSE_CONTROL_FLAG);
                opFlags.set(REVERSE_TOGGLED_FLAG);
                continue;
            }
        }
        return setting;
    }
}

void Svd::updateSetting(int step)
{
    currentBlockSteps.assign(Cblocks.size(), 0);
    int remaining = std::clamp(step, 0, stepCount);
    if (opFlags[REVERSE_CONTROL_FLAG]) {
        for (size_t kk = Cblocks.size(); kk > 0 && remaining > 0; --kk) {
            const auto selected = (std::min)(remaining, Cblocks[kk - 1].first);
            currentBlockSteps[kk - 1] = selected;
            remaining -= selected;
        }
    } else {
        for (size_t kk = 0; kk < Cblocks.size() && remaining > 0; ++kk) {
            const auto selected = (std::min)(remaining, Cblocks[kk].first);
            currentBlockSteps[kk] = selected;
            remaining -= selected;
        }
    }
    currentStep = std::clamp(step, 0, stepCount);
    setYq(levelForBlockSteps(currentBlockSteps));
    hasLastDiscreteAdjustment = false;
    hasOvershootHold = false;
}

void Svd::pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags)
{
    acceptedSusceptance = getYq();
    holdContinuousSusceptance = CHECK_CONTROLFLAG(flags, DISABLE_SHUNT_ADJUSTMENTS);
    if (opFlags[CONTINUOUS_FLAG]) {
        if (!opFlags[LOCKED_FLAG]) {
            opFlags.set(HAS_PFLOW_STATES);
        }
    } else {
        if (!opFlags[LOCKED_FLAG]) {
            opFlags.set(HAS_POWERFLOW_ADJUSTMENTS);
        }
    }
    ZipLoad::pFlowObjectInitializeA(time0, flags);
}

StateSizes Svd::localStateSizes(const SolverMode& sMode) const
{
    StateSizes sizes;
    if (hasContinuousPowerFlowState(sMode)) {
        sizes.algSize = 1;
    }
    return sizes;
}

count_t Svd::localJacobianCount(const SolverMode& sMode) const
{
    if (hasContinuousPowerFlowState(sMode)) {
        // Two entries keep the control row's pattern fixed at a limit. The
        // third couples susceptance into the terminal's reactive balance.
        return 3;
    }
    return 0;
}

void Svd::dynObjectInitializeA(CoreTime time0, std::uint32_t flags)
{
    if (andesBankMode) {
        andesLastSwitchTime = negTime;
    }
    ZipLoad::dynObjectInitializeA(time0, flags);
}

void Svd::dynObjectInitializeB(const IOdata& /*inputs*/,
                               const IOdata& /*desiredOutput*/,
                               IOdata& /*fieldSet*/)
{
}

void Svd::setState(CoreTime time,
                   const double state[],
                   const double dstateDt[],
                   const SolverMode& sMode)
{
    if (hasContinuousPowerFlowState(sMode) && state != nullptr) {
        const auto offset = getOffsets(sMode).algOffset;
        if (offset != kNullLocation) {
            acceptedSusceptance = state[offset];
            setYq(acceptedSusceptance);
        }
    }
    ZipLoad::setState(time, state, dstateDt, sMode);
}

void Svd::guessState(CoreTime /*time*/,
                     double state[],
                     double /*dstate_dt*/[],
                     const SolverMode& sMode)
{
    if (hasContinuousPowerFlowState(sMode)) {
        const auto offset = getOffsets(sMode).algOffset;
        if (offset != kNullLocation) {
            state[offset] = getYq();
        }
    }
}

void Svd::updateLocalCache(const IOdata& inputs,
                           const StateData& stateData,
                           const SolverMode& sMode)
{
    if (hasContinuousPowerFlowState(sMode) && stateData.state != nullptr) {
        const auto offset = getOffsets(sMode).algOffset;
        if (offset != kNullLocation) {
            setYq(stateData.state[offset]);
        }
    }
    ZipLoad::updateLocalCache(inputs, stateData, sMode);
}

void Svd::outputPartialDerivatives(const IOdata& inputs,
                                   const StateData& stateData,
                                   MatrixData<double>& matrixData,
                                   const SolverMode& sMode)
{
    if (hasContinuousPowerFlowState(sMode)) {
        const auto offset = getOffsets(sMode).algOffset;
        if (offset != kNullLocation) {
            const auto voltage =
                inputs.empty() ? bus->getVoltage(stateData, sMode) : inputs[VOLTAGE_IN_LOCATION];
            matrixData.assign(QOUT_LOCATION, offset, voltage * voltage);
        }
    }
    ZipLoad::outputPartialDerivatives(inputs, stateData, matrixData, sMode);
}

void Svd::jacobianElements(const IOdata& /*inputs*/,
                           const StateData& stateData,
                           MatrixData<double>& matrixData,
                           const IOlocs& /*inputLocs*/,
                           const SolverMode& sMode)
{
    if (hasContinuousPowerFlowState(sMode)) {
        const auto offset = getOffsets(sMode).algOffset;
        if (offset == kNullLocation) {
            return;
        }
        if (!canRegulateVoltage(sMode)) {
            matrixData.assign(offset, offset, 1.0);
        } else {
            const auto* voltageBus = (controlBus != nullptr) ? controlBus : bus;
            const auto command = continuousCommand(stateData.state[offset],
                                                   voltageBus->getVoltage(stateData, sMode));
            // Keep the sparse pattern when the shunt switches equations.
            matrixData.assign(offset, offset, command.atLimit ? 1.0 : 0.0);
            matrixData.assignCheckCol(offset,
                                      voltageBus->getOutputLoc(sMode, VOLTAGE_IN_LOCATION),
                                      command.atLimit ? 0.0 : -1.0);
        }
    }
}

double Svd::voltageControlTarget() const
{
    return (Vmax >= Vmin) ? (Vmin + Vmax) / 2.0 : 1.0;
}

double Svd::boundedSusceptance(double command) const
{
    if (Cblocks.empty() && Qlow == 0.0 && Qhigh == kBigNum) {
        return command;
    }
    const auto [minimum, maximum] = std::minmax(Qlow, Qhigh);
    return std::clamp(command, minimum, maximum);
}

Svd::SusceptanceCommand Svd::continuousCommand(double susceptance, double voltage) const
{
    if (continuousStages.empty()) {
        const auto command = susceptance + (voltage - voltageControlTarget());
        const auto bounded = boundedSusceptance(command);
        return {.value = bounded, .atLimit = bounded != command};
    }

    // As voltage rises through the ordered setpoints, each bank moves from
    // its minimum susceptance to its maximum. Between adjacent setpoints
    // the total is fixed at the sum of the individual banks' limits.
    double lower = Qlow;
    for (const auto& stage : continuousStages) {
        const auto command = susceptance + (voltage - stage.voltageTarget);
        if (command < lower) {
            return {.value = lower, .atLimit = true};
        }
        if (command <= stage.upper) {
            return {.value = command, .atLimit = false};
        }
        lower = stage.upper;
    }
    return {.value = lower, .atLimit = true};
}

bool Svd::hasContinuousPowerFlowState(const SolverMode& sMode) const
{
    return isEnabled() && !isDynamic(sMode) && opFlags[CONTINUOUS_FLAG] && !opFlags[LOCKED_FLAG];
}

bool Svd::canRegulateVoltage(const SolverMode& sMode) const
{
    const auto* terminal = dynamic_cast<const AcBus*>(bus);
    const auto* target =
        (controlBus != nullptr) ? dynamic_cast<const AcBus*>(controlBus) : terminal;
    // A PV or slack equation fixes voltage. A shunt on such a terminal also
    // needs its own Q-balance equation before it can regulate a remote bus.
    // An active remote generator can also impose a voltage equation on a PQ bus.
    return terminal != nullptr && terminal->useVoltage(sMode) && target != nullptr &&
        target->useVoltage(sMode) &&
        (!opFlags[CONTINUOUS_FLAG] ||
         (!holdContinuousSusceptance && target->indirectVoltageControlReference() == nullptr));
}

bool Svd::powerFlowAdjustmentAllowed(const IOdata& inputs) const
{
    // The power-flow driver supplies iteration/error context.  Keep direct
    // callers compatible with the historical behavior when that context is
    // absent.
    return (inputs.size() <= PFLOW_ERROR_LOCATION) ||
        (static_cast<int>(inputs[PFLOW_ITERATION_LOCATION]) >= minIter) ||
        (inputs[PFLOW_ERROR_LOCATION] <= errTol);
}

std::optional<Svd::VoltageStep>
    Svd::proposeVoltageStep(const IOdata& inputs, const SolverMode& mode, double sensitivity)
{
    if (!isEnabled() || !isConnected() || controlBus != nullptr || andesBankMode ||
        opFlags[LOCKED_FLAG] || opFlags[CONTINUOUS_FLAG] || opFlags[REACTIVE_CONTROL_FLAG] ||
        hasOvershootHold || hasLastDiscreteAdjustment || Cblocks.empty() ||
        !canRegulateVoltage(mode) || !powerFlowAdjustmentAllowed(inputs)) {
        return std::nullopt;
    }
    const auto voltage = bus->getVoltage();
    auto next = voltageControlSteps(voltage);
    if (next == currentBlockSteps) {
        return std::nullopt;
    }
    VoltageStep step{.bank = this,
                     .previous = currentBlockSteps,
                     .next = next,
                     .singleStep = {},
                     .voltage = voltage,
                     .susceptance = getYq()};
    if (sensitivity >= 0.0 || !std::isfinite(sensitivity)) {
        return step;
    }
    // Use the response measured in the last accepted batch to estimate how
    // far this bank can move before reaching its band. Re-solve the AC system
    // before accepting the result, since the other banks also affect voltage.
    const bool wasLow = voltage < Vmin;
    const auto predictVoltage = [&](const std::vector<int>& steps) {
        return voltage + (1.25 * sensitivity * (levelForBlockSteps(steps) - step.susceptance));
    };
    constexpr int maxSteps = 3;
    for (int moves = 1; moves < maxSteps; ++moves) {
        const auto predicted = predictVoltage(step.next);
        if (wasLow ? predicted >= Vmin : predicted <= Vmax) {
            break;
        }
        auto candidate = voltageControlSteps(predicted, step.next);
        const auto newPrediction = predictVoltage(candidate);
        if (candidate == step.next || (wasLow ? newPrediction > Vmax : newPrediction < Vmin)) {
            break;
        }
        step.next = std::move(candidate);
    }
    if (step.next != next) {
        step.singleStep = std::move(next);
    }
    return step;
}

void Svd::VoltageStep::apply() const
{
    bank->updateBlockSetting(next);
}

void Svd::VoltageStep::restore() const
{
    bank->updateBlockSetting(previous);
    bank->setYq(susceptance);
}

bool Svd::VoltageStep::improvesVoltage() const
{
    constexpr double voltageTolerance = 1.0e-7;
    const double solvedVoltage = bank->bus->getVoltage();
    if (voltage < bank->Vmin) {
        return solvedVoltage > voltage + voltageTolerance && solvedVoltage <= bank->Vmax;
    }
    return solvedVoltage < voltage - voltageTolerance && solvedVoltage >= bank->Vmin;
}

double Svd::VoltageStep::voltageDeviation(double value) const
{
    return (std::max)({bank->Vmin - value, value - bank->Vmax, 0.0});
}

double Svd::VoltageStep::susceptanceChange() const
{
    return bank->levelForBlockSteps(next) - susceptance;
}

void Svd::VoltageStep::holdPreviousSetting() const
{
    bank->hasOvershootHold = true;
    bank->overshootHeldSteps = previous;
    bank->overshootBlockedSteps = next;
    bank->overshootHeldOnHighSide = voltage > bank->Vmax;
    bank->overshootHoldVoltage = voltage;
}

bool Svd::VoltageStep::crossesBand(double value) const
{
    return (voltage > bank->Vmax && value < bank->Vmin) ||
        (voltage < bank->Vmin && value > bank->Vmax);
}

void Svd::VoltageStep::holdAfterCrossing() const
{
    const double solvedVoltage = bank->bus->getVoltage();
    if (crossesBand(solvedVoltage)) {
        bank->hasOvershootHold = true;
        bank->overshootHeldSteps = next;
        bank->overshootBlockedSteps = previous;
        bank->overshootHeldOnHighSide = solvedVoltage > bank->Vmax;
        bank->overshootHoldVoltage = solvedVoltage;
    }
}

bool Svd::VoltageStep::reduceToSingleStep()
{
    if (singleStep.empty()) {
        return false;
    }
    next.swap(singleStep);
    singleStep.clear();
    apply();
    return true;
}

double Svd::VoltageStep::measuredSensitivity() const
{
    const double change = bank->getYq() - susceptance;
    return change != 0.0 ? (bank->bus->getVoltage() - voltage) / change : 0.0;
}

ChangeCode Svd::powerFlowAdjust(const IOdata& inputs, std::uint32_t flags, CheckLevel /*level*/)
{
    if (CHECK_CONTROLFLAG(flags, DISABLE_SHUNT_ADJUSTMENTS) || opFlags[LOCKED_FLAG] ||
        opFlags[CONTINUOUS_FLAG] || !isConnected() || !powerFlowAdjustmentAllowed(inputs)) {
        return ChangeCode::NO_CHANGE;
    }

    double voltage = bus->getVoltage();
    if (inputs.size() > VOLTAGE_IN_LOCATION) {
        voltage = inputs[VOLTAGE_IN_LOCATION];
    }
    if (controlBus != nullptr) {
        voltage = controlBus->getVoltage();
    }

    if (andesBankMode) {
        if (opFlags[LOCKED_FLAG]) {
            return ChangeCode::NO_CHANGE;
        }
        int direction = 0;
        if (voltage < andesVref - andesDv) {
            direction = 1;
        } else if (voltage > andesVref + andesDv) {
            direction = -1;
        }
        return (direction != 0 && adjustAndesStep(direction)) ? ChangeCode::JACOBIAN_CHANGE :
                                                                ChangeCode::NO_CHANGE;
    }

    if (Cblocks.empty()) {
        return ChangeCode::NO_CHANGE;
    }

    const int powerFlowIteration = (inputs.size() > PFLOW_ITERATION_LOCATION) ?
        static_cast<int>(inputs[PFLOW_ITERATION_LOCATION]) :
        -1;
    const auto claimShuntAdjustment = [this]() {
        auto* area = (bus != nullptr) ? dynamic_cast<GridArea*>(bus->getParent()) : nullptr;
        return (area == nullptr) || area->claimSwitchedShuntAdjustment(this);
    };

    // Reactive-power-controlled MODSW variants need a coordinated bus-flow
    // measurement and are intentionally not guessed here.  The AESO corpus
    // contains no such active records.
    if (opFlags[REACTIVE_CONTROL_FLAG]) {
        return ChangeCode::NO_CHANGE;
    }

    const bool voltageInBand = (voltage >= Vmin) && (voltage <= Vmax);
    if (voltageInBand) {
        hasLastDiscreteAdjustment = false;
        hasOvershootHold = false;
    }
    if (hasLastDiscreteAdjustment && lastAdjustmentIteration >= 0 && powerFlowIteration >= 0 &&
        powerFlowIteration > lastAdjustmentIteration + 1) {
        // Another bank acted before this controller got a fresh comparison;
        // its old before/after voltages no longer isolate this bank's effect.
        hasLastDiscreteAdjustment = false;
    }
    const auto nextBlockSteps = voltageControlSteps(voltage);
    if (hasOvershootHold) {
        const bool onHeldSide = overshootHeldOnHighSide ? (voltage > Vmax) : (voltage < Vmin);
        const double holdVoltageTolerance = (std::max)(1.0e-3, 0.25 * (Vmax - Vmin));
        const bool networkMoved = std::abs(voltage - overshootHoldVoltage) > holdVoltageTolerance;
        if ((currentBlockSteps != overshootHeldSteps) || !onHeldSide || networkMoved) {
            hasOvershootHold = false;
        }
    }
    if (nextBlockSteps == currentBlockSteps) {
        return ChangeCode::NO_CHANGE;
    }

    if (hasOvershootHold) {
        if (nextBlockSteps == overshootBlockedSteps) {
            logging::summary(this,
                             "holding the closer switched-shunt setting after a deadband crossing: "
                             "V={} pu, band=[{},{}] pu",
                             voltage,
                             Vmin,
                             Vmax);
            return ChangeCode::NO_CHANGE;
        }
        hasOvershootHold = false;
    }

    const bool crossedFromHighToLow = (lastAdjustmentVoltage > Vmax) && (voltage < Vmin);
    const bool crossedFromLowToHigh = (lastAdjustmentVoltage < Vmin) && (voltage > Vmax);
    if (hasLastDiscreteAdjustment && (currentBlockSteps == lastAdjustmentToSteps) &&
        (nextBlockSteps == lastAdjustmentFromSteps) &&
        (crossedFromHighToLow || crossedFromLowToHigh)) {
        const auto bandDeviation = [this](double value) {
            if (value < Vmin) {
                return Vmin - value;
            }
            if (value > Vmax) {
                return value - Vmax;
            }
            return 0.0;
        };
        const bool previousSettingWasCloser =
            bandDeviation(lastAdjustmentVoltage) < bandDeviation(voltage);
        hasOvershootHold = true;
        if (previousSettingWasCloser) {
            if (!claimShuntAdjustment()) {
                hasOvershootHold = false;
                return ChangeCode::NO_CHANGE;
            }
            hasLastDiscreteAdjustment = false;
            overshootHeldSteps = lastAdjustmentFromSteps;
            overshootBlockedSteps = lastAdjustmentToSteps;
            overshootHeldOnHighSide = lastAdjustmentVoltage > Vmax;
            overshootHoldVoltage = lastAdjustmentVoltage;
            logging::summary(this,
                             "reverting switched-shunt step because it worsened voltage-band "
                             "deviation: previous V={} pu, current V={} pu",
                             lastAdjustmentVoltage,
                             voltage);
            updateBlockSetting(overshootHeldSteps);
            return ChangeCode::PARAMETER_CHANGE;
        }
        hasLastDiscreteAdjustment = false;
        overshootHeldSteps = lastAdjustmentToSteps;
        overshootBlockedSteps = lastAdjustmentFromSteps;
        overshootHeldOnHighSide = voltage > Vmax;
        overshootHoldVoltage = voltage;
        logging::summary(this,
                         "keeping switched-shunt step because it improved voltage-band deviation: "
                         "previous V={} pu, current V={} pu",
                         lastAdjustmentVoltage,
                         voltage);
        return ChangeCode::NO_CHANGE;
    }

    // A set of switched shunts must not all act on the same solved voltage
    // profile: their combined discrete changes can move the network far beyond
    // every individual deadband. Re-solve after one bank change, then let the
    // next bank decide from the updated profile.
    if (!claimShuntAdjustment()) {
        return ChangeCode::NO_CHANGE;
    }

    const double previousLevel = getYq();
    const double nextLevel = levelForBlockSteps(nextBlockSteps);
    logging::summary(this,
                     "switched-shunt step at bus {}: V={} pu, Q={} -> {} MVAr",
                     (getParent() != nullptr) ? getParent()->getUserID() : 0,
                     voltage,
                     previousLevel * systemBasePower,
                     nextLevel * systemBasePower);
    lastAdjustmentFromSteps = currentBlockSteps;
    lastAdjustmentToSteps = nextBlockSteps;
    lastAdjustmentVoltage = voltage;
    lastAdjustmentIteration = powerFlowIteration;
    hasLastDiscreteAdjustment = true;
    hasOvershootHold = false;
    updateBlockSetting(nextBlockSteps);
    return ChangeCode::PARAMETER_CHANGE;
}

void Svd::reset(ResetLevels level)
{
    hasLastDiscreteAdjustment = false;
    if (level != ResetLevels::MINIMAL) {
        hasOvershootHold = false;
    }
    if (andesBankMode) {
        andesStep = andesInitialStep();
        andesLastSwitchTime = negTime;
        updateAndesAdmittance();
    }
}
// for identifying which variables are algebraic vs differential
void Svd::getVariableType(double /*sdata*/[], const SolverMode& /*sMode*/) {}
void Svd::set(std::string_view param, std::string_view val)
{
    if ((param == "blocks") || (param == "block")) {
        auto bin = gmlc::utilities::stringOps::splitline(val);
        for (size_t kk = 0; kk < bin.size() - 1; ++kk) {
            auto cnt = numeric_conversion<int>(bin[kk], 0);
            const double bsize = numeric_conversion(bin[kk + 1], 0.0);
            if (cnt > 0) {
                addBlock(cnt, bsize);
            }
        }
    } else if (param == "mode") {
        const auto lowerValue = convertToLowerCase(val);
        if ((lowerValue == "manual") || (lowerValue == "locked")) {
            opFlags.set(LOCKED_FLAG);
        }
        if ((lowerValue == "cont") || (lowerValue == "continuous")) {
            opFlags.set(CONTINUOUS_FLAG, true);
            opFlags.reset(LOCKED_FLAG);
        } else if ((lowerValue == "stepped") || (lowerValue == "discrete")) {
            opFlags.reset(CONTINUOUS_FLAG);
            opFlags.reset(LOCKED_FLAG);
        }
    } else if (param == "control") {
        const auto lowerValue = convertToLowerCase(val);
        if (lowerValue == "reactive") {
            opFlags.set(REACTIVE_CONTROL_FLAG, true);
        }
    } else if ((param == "adjm") || (param == "adjustmentmethod")) {
        adjustmentMethod = numeric_conversion<int>(std::string{val}, 0);
    } else {
        ZipLoad::set(param, val);
    }
}
void Svd::set(std::string_view param, double val, units::unit unitType)
{
    if (isSetHandled(Svd::getModelDescription().trySet(*this, param, val, unitType))) {
        return;
    }
    if (param == "qlow") {
        const auto newQlow = convert(val, unitType, puMW, systemBasePower, localBaseVoltage);
        if (!Cblocks.empty()) {
            Qhigh = newQlow;
            for (const auto& block : Cblocks) {
                Qhigh += block.first * block.second;
            }
        }
        Qlow = newQlow;
    } else if (param == "qhigh") {
        Qhigh = convert(val, unitType, puMW, systemBasePower, localBaseVoltage);
    } else if (param == "qmin") {
        Qmin = convert(val, unitType, puMW, systemBasePower, localBaseVoltage);
    } else if (param == "qmax") {
        Qmax = convert(val, unitType, puMW, systemBasePower, localBaseVoltage);
    } else if (param == "vmax") {
        Vmax = convert(val, unitType, puV, get("basevoltage", units::V));
        hasOvershootHold = false;
    } else if (param == "vmin") {
        Vmin = convert(val, unitType, puV, get("basevoltage", units::V));
        hasOvershootHold = false;
    } else if (param == "yq") {
        const double convertedValue =
            convert(val, unitType, puMW, systemBasePower, localBaseVoltage);
        setLoad(convertedValue);
    } else if (param == "step") {
        updateSetting(static_cast<int>(val));
    } else if (param == "min_iter") {
        minIter = (std::max)(0, static_cast<int>(val));
    } else if (param == "err_tol") {
        errTol = (std::max)(0.0, val);
    } else if (param == "block") {
        if (Cblocks.size() == 1) {
            if (Cblocks[0].second == 0) {
                Cblocks[0].second = convert(val, unitType, puMW, systemBasePower, localBaseVoltage);
                Qhigh = Qlow + (Cblocks[0].first * Cblocks[0].second);
                stepCount = Cblocks[0].first;
            } else {
                addBlock(1, val, unitType);
            }
        } else {
            addBlock(1, val, unitType);
        }
    } else if (param == "count") {
        if (Cblocks.size() < 2) {
            if (Cblocks.empty()) {
                addBlock(static_cast<int>(val), 0.0);
            } else {
                Cblocks[0].first = static_cast<int>(val);
                Qhigh = Qlow + (Cblocks[0].first * Cblocks[0].second);
                stepCount = Cblocks[0].first;
            }
        }
    } else if (param.starts_with("block") || param.starts_with("count")) {
    } else {
        ZipLoad::set(param, val, unitType);
    }
}

double Svd::get(std::string_view param, unit unitType) const
{
    if (const auto value = Svd::getModelDescription().tryGet(*this, param, unitType)) {
        return *value;
    }

    if (param == "step") {
        return static_cast<double>(currentStep);
    }

    if (param == "min_iter") {
        return static_cast<double>(minIter);
    }
    if (param == "err_tol") {
        return errTol;
    }
    if (param == "andesstep") {
        return static_cast<double>(andesStep);
    }
    if (param == "effectiveg") {
        return andesEffectiveValue(andesGs, andesBaseG, andesStep);
    }
    if (param == "effectiveb") {
        return andesEffectiveValue(andesBs, andesBaseB, andesStep);
    }
    return ZipLoad::get(param, unitType);
}

void Svd::addBlock(int steps, double qstep, units::unit unitType)
{
    if (steps <= 0) {
        return;
    }
    if (Cblocks.empty()) {
        Qhigh = Qlow;
    }
    const double convertedStep = units::convert(qstep, unitType, units::puMW, systemBasePower);
    Cblocks.emplace_back(steps, convertedStep);
    currentBlockSteps.push_back(0);
    Qhigh += steps * convertedStep;
    stepCount += steps;
}

double Svd::levelForStep(int step) const
{
    if (step <= 0 || Cblocks.empty()) {
        return Qlow;
    }
    int remaining = (std::min)(step, stepCount);
    double qlevel = Qlow;
    if (opFlags[REVERSE_CONTROL_FLAG]) {
        for (auto block = Cblocks.rbegin(); block != Cblocks.rend() && remaining > 0; ++block) {
            const int selected = (std::min)(remaining, block->first);
            qlevel += selected * block->second;
            remaining -= selected;
        }
    } else {
        for (const auto& block : Cblocks) {
            if (remaining <= 0) {
                break;
            }
            const int selected = (std::min)(remaining, block.first);
            qlevel += selected * block.second;
            remaining -= selected;
        }
    }
    return qlevel;
}

double Svd::levelForBlockSteps(const std::vector<int>& blockSteps) const
{
    double qlevel = Qlow;
    const auto blockCount = (std::min)(Cblocks.size(), blockSteps.size());
    for (size_t kk = 0; kk < blockCount; ++kk) {
        const int selected = std::clamp(blockSteps[kk], 0, Cblocks[kk].first);
        qlevel += (selected * Cblocks[kk].second);
    }
    return qlevel;
}

std::vector<int> Svd::blockStepsForLevel(double level) const
{
    std::vector<int> blockSteps(Cblocks.size(), 0);
    double remaining = level - Qlow;

    // BINIT is a total susceptance, not an ordinal prefix. Recover the
    // per-block step counts in RAW input order. For ordinary same-sign shunt
    // banks this reproduces the saved combination exactly, including cases
    // where a later block is partially active while an earlier one is not full.
    for (size_t kk = 0; kk < Cblocks.size(); ++kk) {
        const auto [blockCount, stepSize] = Cblocks[kk];
        if ((std::abs(remaining) < 1.0e-10) || (remaining * stepSize <= 0.0) ||
            (std::abs(stepSize) < 1.0e-14)) {
            continue;
        }
        const double rawSteps = std::abs(remaining / stepSize);
        const int selected =
            std::clamp(static_cast<int>(std::floor(rawSteps + 1.0e-9)), 0, blockCount);
        blockSteps[kk] = selected;
        remaining -= selected * stepSize;
    }

    // If an input level cannot be represented by the ordered greedy mapping,
    // fall back to the closest legacy prefix. This keeps unusual mixed-bank
    // definitions bounded while preserving the exact common RAW state above.
    if (std::abs(remaining) > 1.0e-8) {
        const int nearest = nearestStep(level);
        std::fill(blockSteps.begin(), blockSteps.end(), 0);
        int stepsRemaining = nearest;
        if (opFlags[REVERSE_CONTROL_FLAG]) {
            for (size_t kk = Cblocks.size(); kk > 0 && stepsRemaining > 0; --kk) {
                const int selected = (std::min)(stepsRemaining, Cblocks[kk - 1].first);
                blockSteps[kk - 1] = selected;
                stepsRemaining -= selected;
            }
        } else {
            for (size_t kk = 0; kk < Cblocks.size() && stepsRemaining > 0; ++kk) {
                const int selected = (std::min)(stepsRemaining, Cblocks[kk].first);
                blockSteps[kk] = selected;
                stepsRemaining -= selected;
            }
        }
    }
    return blockSteps;
}

int Svd::nearestStep(double level) const
{
    if (stepCount <= 0) {
        return 0;
    }
    int bestStep = 0;
    double bestError = std::abs(level - levelForStep(0));
    for (int step = 1; step <= stepCount; ++step) {
        const double error = std::abs(level - levelForStep(step));
        if (error < bestError) {
            bestError = error;
            bestStep = step;
        }
    }
    return bestStep;
}

void Svd::setInitialReactivePower(double level, units::unit unitType)
{
    const double convertedLevel = units::convert(level, unitType, units::puMW, systemBasePower);
    currentBlockSteps = blockStepsForLevel(convertedLevel);
    currentStep = 0;
    for (const auto steps : currentBlockSteps) {
        currentStep += steps;
    }
    hasLastDiscreteAdjustment = false;
    hasOvershootHold = false;
}

void Svd::configureContinuousBanks(std::vector<ContinuousBank> banks, units::unit unitType)
{
    std::ranges::sort(banks, {}, &ContinuousBank::voltageTarget);
    Qlow = 0.0;
    for (const auto& bank : banks) {
        Qlow += convert(bank.minimum, unitType, puMW, systemBasePower);
    }
    Qhigh = Qlow;
    continuousStages.clear();
    continuousStages.reserve(banks.size());
    for (const auto& bank : banks) {
        Qhigh += convert(bank.maximum - bank.minimum, unitType, puMW, systemBasePower);
        continuousStages.push_back({.upper = Qhigh, .voltageTarget = bank.voltageTarget});
    }
}

std::vector<int> Svd::voltageControlSteps(double voltage) const
{
    const auto activeSteps = (currentBlockSteps.size() == Cblocks.size()) ?
        currentBlockSteps :
        blockStepsForLevel(getYq());
    return voltageControlSteps(voltage, activeSteps);
}

std::vector<int> Svd::voltageControlSteps(double voltage, const std::vector<int>& activeSteps) const
{
    const double currentLevel = levelForBlockSteps(activeSteps);
    const bool needMoreInjection = voltage < Vmin;
    const bool needLessInjection = voltage > Vmax;
    if (!needMoreInjection && !needLessInjection) {
        return activeSteps;
    }

    const auto isBetter = [needMoreInjection](double candidate, double current) {
        // GridDyn stores a shunt's reactive injection as negative load Q.
        // Lower Q therefore means more voltage support.
        return needMoreInjection ? (candidate < current) : (candidate > current);
    };

    // GridDyn stores reactive injection as negative load Q. A negative block
    // therefore represents a capacitor, and a positive block represents a
    // reactor. PSS/E does not allow reactor and capacitor steps to be on at
    // the same time: switch the currently active type off before switching
    // the other type on.
    const double desiredStepSign = needMoreInjection ? -1.0 : 1.0;
    const auto hasOppositeTypeActive = [&]() {
        for (size_t kk = 0; kk < Cblocks.size(); ++kk) {
            if ((activeSteps[kk] > 0) && (Cblocks[kk].second * desiredStepSign < 0.0)) {
                return true;
            }
        }
        return false;
    };

    if (hasOppositeTypeActive()) {
        // Reverse input order when de-energizing, as required by ADJM=0.
        for (size_t kk = Cblocks.size(); kk > 0; --kk) {
            const auto block = kk - 1;
            if ((activeSteps[block] > 0) && (Cblocks[block].second * desiredStepSign < 0.0)) {
                auto candidateSteps = activeSteps;
                --candidateSteps[block];
                if (isBetter(levelForBlockSteps(candidateSteps), currentLevel)) {
                    return candidateSteps;
                }
            }
        }
        return activeSteps;
    }

    // ADJM=0 energizes blocks in input order and de-energizes in reverse
    // order. ADJM=1's next-total-admittance search remains a separate
    // compatibility gap.
    for (size_t kk = 0; kk < Cblocks.size(); ++kk) {
        if ((Cblocks[kk].second * desiredStepSign > 0.0) && (activeSteps[kk] < Cblocks[kk].first)) {
            auto candidateSteps = activeSteps;
            ++candidateSteps[kk];
            if (isBetter(levelForBlockSteps(candidateSteps), currentLevel)) {
                return candidateSteps;
            }
        }
    }
    return activeSteps;
}

void Svd::updateBlockSetting(std::vector<int> blockSteps)
{
    blockSteps.resize(Cblocks.size(), 0);
    currentStep = 0;
    for (size_t kk = 0; kk < blockSteps.size(); ++kk) {
        blockSteps[kk] = std::clamp(blockSteps[kk], 0, Cblocks[kk].first);
        currentStep += blockSteps[kk];
    }
    currentBlockSteps = std::move(blockSteps);
    setYq(levelForBlockSteps(currentBlockSteps));
}

void Svd::configureAndesShunt(const std::vector<double>& conductanceSteps,
                              const std::vector<double>& susceptanceSteps,
                              const std::vector<int>& stepCounts,
                              double vref,
                              double voltageDelta,
                              double timeDelay,
                              double initialG,
                              double initialB)
{
    andesBankMode = true;
    andesGs = conductanceSteps;
    andesBs = susceptanceSteps;
    andesNs = stepCounts;
    andesVref = (vref > 0.0) ? vref : 1.0;
    andesDv = (voltageDelta >= 0.0) ? voltageDelta : 0.0;
    andesDt = (timeDelay >= 0.0) ? timeDelay : 0.0;
    andesBaseG = initialG;
    andesBaseB = initialB;
    andesStep = andesInitialStep();
    andesLastSwitchTime = negTime;
    updateAndesAdmittance();
}

int Svd::andesMaxStep() const
{
    int maxStep = 0;
    for (const auto count : andesNs) {
        maxStep += (std::max)(count, 0);
    }
    return maxStep;
}

double Svd::andesEffectiveValue(const std::vector<double>& blocks, double baseValue, int step) const
{
    if (blocks.empty() || andesNs.empty()) {
        return baseValue;
    }

    int remaining = (std::max)(step, 0);
    double value = 0.0;
    const auto blockCount = (std::min)(blocks.size(), andesNs.size());
    for (size_t kk = 0; kk < blockCount && remaining > 0; ++kk) {
        const int count = (std::max)(andesNs[kk], 0);
        const int selected = (std::min)(remaining, count);
        value += selected * blocks[kk];
        remaining -= selected;
    }
    return value;
}

int Svd::andesInitialStep() const
{
    if (andesMaxStep() == 0 || andesBs.empty()) {
        return 0;
    }

    for (int step = 0; step <= andesMaxStep(); ++step) {
        if (andesEffectiveValue(andesBs, andesBaseB, step) >= andesBaseB - 1.0e-12) {
            return step;
        }
    }
    return andesMaxStep();
}

void Svd::updateAndesAdmittance()
{
    const double effectiveG = andesEffectiveValue(andesGs, andesBaseG, andesStep);
    const double effectiveB = andesEffectiveValue(andesBs, andesBaseB, andesStep);
    ZipLoad::set("yp", effectiveG, puMW);
    ZipLoad::set("yq", -effectiveB, puMW);
}

bool Svd::adjustAndesStep(int direction)
{
    const int newStep = std::clamp(andesStep + direction, 0, andesMaxStep());
    if (newStep == andesStep) {
        return false;
    }
    andesStep = newStep;
    updateAndesAdmittance();
    return true;
}

void Svd::residual(const IOdata& /*inputs*/,
                   const StateData& stateData,
                   double resid[],
                   const SolverMode& sMode)
{
    if (hasContinuousPowerFlowState(sMode)) {
        const auto offset = getOffsets(sMode).algOffset;
        if (offset == kNullLocation) {
            return;
        }
        const auto susceptance = stateData.state[offset];
        if (!canRegulateVoltage(sMode)) {
            resid[offset] = susceptance - acceptedSusceptance;
            return;
        }
        const auto* voltageBus = (controlBus != nullptr) ? controlBus : bus;
        // Increasing shunt susceptance in the load convention lowers voltage.
        // Limit the requested change so a saturated shunt contributes a fixed
        // susceptance and releases as the voltage error changes direction.
        const auto command =
            continuousCommand(susceptance, voltageBus->getVoltage(stateData, sMode));
        resid[offset] = susceptance - command.value;
    }
}

void Svd::derivative(const IOdata& /*inputs*/,
                     const StateData& /*sD*/,
                     double /*deriv*/[],
                     const SolverMode& /*sMode*/)
{
}

void Svd::timestep(CoreTime time, const IOdata& /*inputs*/, const SolverMode& /*sMode*/)
{
    if (!andesBankMode || opFlags[LOCKED_FLAG] || !isConnected() || time <= 0.0) {
        return;
    }
    if ((andesLastSwitchTime != negTime) && (time - andesLastSwitchTime < andesDt)) {
        return;
    }

    const double voltage = (controlBus != nullptr) ? controlBus->getVoltage() : bus->getVoltage();
    int direction = 0;
    if (voltage < andesVref - andesDv) {
        direction = 1;
    } else if (voltage > andesVref + andesDv) {
        direction = -1;
    }
    if (direction != 0 && adjustAndesStep(direction)) {
        andesLastSwitchTime = time;
        alert(this, UPDATE_REQUIRED);
    }
}
void Svd::rootTest(const IOdata& /*inputs*/,
                   const StateData& /*sD*/,
                   double /*roots*/[],
                   const SolverMode& /*sMode*/)
{
}

void Svd::rootTrigger(CoreTime /*time*/,
                      const IOdata& /*inputs*/,
                      const std::vector<int>& /*rootMask*/,
                      const SolverMode& /*sMode*/)
{
}

ChangeCode Svd::rootCheck(const IOdata& /*inputs*/,
                          const StateData& /*sD*/,
                          const SolverMode& /*sMode*/,
                          CheckLevel /*level*/)
{
    return ChangeCode::NO_CHANGE;
}
}  // namespace griddyn::loads
