/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../Generator.h"
#include "../GridBus.h"
#include "../GridDynSimulation.h"
#include "../events/Event.h"
#include "../events/EventQueue.h"
#include "../links/AdjustableTransformer.h"
#include "../loads/Svd.h"
#include "../primary/AcBus.h"
#include "../simulation/Diagnostics.h"
#include "../solvers/KinsolInterface.h"
#include "../solvers/SolverInterface.h"
#include "Continuation.h"
#include "GridDynSimulationFileOps.h"
#include "PowerFlowErrorRecovery.h"
#include "PowerFlowLinearSolver.h"
#include "gmlc/utilities/vectorOps.hpp"
#include "utilities/MatrixDataSparse.hpp"
// system headers
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace griddyn {
namespace {
    using ShuntStep = loads::Svd::VoltageStep;
    using TapStep = links::AdjustableTransformer::VoltageStep;

    std::vector<ShuntStep>
        collectShuntSteps(const std::vector<GridBus*>& buses,
                          const IOdata& inputs,
                          const SolverMode& mode,
                          const std::unordered_set<loads::Svd*>& rejectedBanks,
                          const std::unordered_map<loads::Svd*, double>& sensitivities)
    {
        std::vector<ShuntStep> steps;
        for (const auto* bus : buses) {
            if (bus == nullptr || !bus->isEnabled() || !bus->isConnected()) {
                continue;
            }
            for (index_t index = 0;; ++index) {
                auto* load = bus->getLoad(index);
                if (load == nullptr) {
                    break;
                }
                auto* bank = dynamic_cast<loads::Svd*>(load);
                if (bank == nullptr || rejectedBanks.contains(bank)) {
                    continue;
                }
                const auto prior = sensitivities.find(bank);
                const auto sensitivity = prior != sensitivities.end() ? prior->second : 0.0;
                if (auto step = bank->proposeVoltageStep(inputs, mode, sensitivity)) {
                    steps.push_back(std::move(*step));
                    // Shunts regulating the same bus must see each other's result.
                    break;
                }
            }
        }
        return steps;
    }

    std::vector<TapStep>
        collectTapSteps(const std::vector<Link*>& allLinks,
                        const SolverMode& mode,
                        const std::unordered_set<links::AdjustableTransformer*>& rejected)
    {
        std::vector<TapStep> steps;
        for (auto* link : allLinks) {
            auto* tap = dynamic_cast<links::AdjustableTransformer*>(link);
            if (tap != nullptr && !rejected.contains(tap)) {
                if (auto step = tap->proposeVoltageStep()) {
                    const auto* bus = dynamic_cast<const AcBus*>(step->controlledBus);
                    if (bus != nullptr && bus->useVoltage(mode)) {
                        steps.push_back(*step);
                    }
                }
            }
        }
        return steps;
    }

    struct VoltageControlMoves {
        std::vector<ShuntStep> mShunts;
        std::vector<TapStep> mTaps;
        std::vector<double> mStateChange;
        bool mUsedJacobian = false;
    };

    VoltageControlMoves selectVoltageControlMoves(GridDynSimulation& simulation,
                                                  const SolverInterface& solver,
                                                  const SolverMode& mode,
                                                  std::vector<ShuntStep>& shunts,
                                                  const std::vector<TapStep>& taps,
                                                  bool force)
    {
        const auto count = shunts.size() + taps.size();
        constexpr size_t maxCandidates = 64;
        const auto dimension = solver.size();
        if (count == 0 || count > maxCandidates) {
            return {};
        }
#ifndef GRIDDYN_ENABLE_KLU
        if (dimension > 2000) {
            return {};
        }
#endif
        std::vector<index_t> monitor;
        std::vector<double> voltages;
        for (const auto& step : shunts) {
            const auto* bus = static_cast<const GridBus*>(step.bank->getParent());
            monitor.push_back(bus->getOutputLoc(mode, VOLTAGE_IN_LOCATION));
            voltages.push_back(step.voltage);
        }
        for (const auto& step : taps) {
            monitor.push_back(step.controlledBus->getOutputLoc(mode, VOLTAGE_IN_LOCATION));
            voltages.push_back(step.voltage);
        }
        if (std::ranges::any_of(monitor, [dimension](auto index) { return index >= dimension; })) {
            return {};
        }

        MatrixDataSparse<> jacobian;
        if (simulation.jacobianFunction(
                simulation.getSimulationTime(), solver.stateData(), nullptr, jacobian, 0.0, mode) !=
            FUNCTION_EXECUTION_SUCCESS) {
            return {};
        }
        PowerFlowLinearSolver linear(dimension, false);
        if (!linear.factor(jacobian)) {
            return {};
        }

        // Each candidate contributes only to the active terminal balance rows.
        // Solve J dX = -dF using the same factorization for every candidate.
        std::vector<std::vector<double>> effects(count, std::vector<double>(count));
        std::vector<std::vector<double>> responses(count, std::vector<double>(dimension));
        for (size_t candidate = 0; candidate < count; ++candidate) {
            auto& rhs = responses[candidate];
            if (candidate < shunts.size()) {
                const auto& step = shunts[candidate];
                rhs[monitor[candidate]] = -step.susceptanceChange() * step.voltage * step.voltage;
            } else {
                const auto& step = taps[candidate - shunts.size()];
                const auto change = step.terminalMismatchChange();
                for (index_t terminal = 1; terminal <= 2; ++terminal) {
                    const auto* bus =
                        dynamic_cast<const AcBus*>(step.transformer->getBus(terminal));
                    if (bus == nullptr) {
                        continue;
                    }
                    const auto angle = bus->getOutputLoc(mode, ANGLE_IN_LOCATION);
                    const auto voltage = bus->getOutputLoc(mode, VOLTAGE_IN_LOCATION);
                    const auto terminalOffset = static_cast<std::size_t>(terminal - 1) * 2U;
                    if (bus->useAngle(mode) && angle < dimension) {
                        rhs[angle] -= change[terminalOffset];
                    }
                    if (bus->useVoltage(mode) && voltage < dimension) {
                        rhs[voltage] -= change[terminalOffset + 1U];
                    }
                }
            }
            if (!linear.solve(rhs)) {
                return {};
            }
            for (size_t bus = 0; bus < count; ++bus) {
                effects[candidate][bus] = rhs[monitor[bus]];
            }
        }

        const auto deviation = [&](size_t device, double voltage) {
            return device < shunts.size() ? shunts[device].voltageDeviation(voltage) :
                                            taps[device - shunts.size()].voltageDeviation(voltage);
        };
        const auto predictsPoorCrossing = [&](size_t candidate) {
            const auto response = effects[candidate][candidate];
            const auto predicted = voltages[candidate] + response;
            return shunts[candidate].crossesBand(predicted) &&
                deviation(candidate, predicted) > deviation(candidate, voltages[candidate]) +
                    (std::max)(0.002, 0.15 * std::abs(response));
        };
        // Keep the inexpensive controller path when only a few switches are
        // likely to have trouble. Many predicted bad moves justify coordination.
        size_t poorCrossings = 0;
        for (size_t device = 0; device < shunts.size(); ++device) {
            poorCrossings += predictsPoorCrossing(device) ? 1 : 0;
        }
        if (!force && poorCrossings < 4) {
            return {};
        }

        std::vector<bool> selected(count, false);
        VoltageControlMoves moves;
        moves.mUsedJacobian = true;
        moves.mStateChange.resize(dimension);
        for (;;) {
            size_t best = count;
            double bestGain = 1e-7;
            for (size_t candidate = 0; candidate < count; ++candidate) {
                if (selected[candidate] ||
                    deviation(candidate, voltages[candidate] + effects[candidate][candidate]) >=
                        deviation(candidate, voltages[candidate]) - 1e-7) {
                    continue;
                }
                double gain = 0.0;
                for (size_t bus = 0; bus < count; ++bus) {
                    gain += deviation(bus, voltages[bus]) -
                        deviation(bus, voltages[bus] + effects[candidate][bus]);
                }
                if (gain > bestGain) {
                    best = candidate;
                    bestGain = gain;
                }
            }
            if (best == count) {
                break;
            }
            selected[best] = true;
            for (index_t slot = 0; slot < dimension; ++slot) {
                moves.mStateChange[slot] += responses[best][slot];
            }
            for (size_t bus = 0; bus < count; ++bus) {
                voltages[bus] += effects[best][bus];
            }
        }
        for (size_t candidate = 0; candidate < shunts.size(); ++candidate) {
            auto& step = shunts[candidate];
            if (selected[candidate]) {
                step.predictedInteraction =
                    voltages[candidate] - step.voltage - effects[candidate][candidate];
                moves.mShunts.push_back(std::move(step));
                continue;
            }
            // Only hold a predicted overshoot when it is clearly worse than
            // the present setting. Marginal comparisons still use the AC solve.
            if (predictsPoorCrossing(candidate)) {
                step.holdPreviousSetting();
            }
        }
        for (size_t candidate = 0; candidate < taps.size(); ++candidate) {
            if (selected[shunts.size() + candidate]) {
                moves.mTaps.push_back(taps[candidate]);
            }
        }
        return moves;
    }

    bool redispatchIsland(const std::vector<GridBus*>& buses, const AcBus& swing, double adjustment)
    {
        struct Reserve {
            Generator* mGenerator;
            double mCapacity;
        };
        std::vector<Reserve> reserves;
        double available = 0.0;
        for (const auto* bus : buses) {
            if (bus == nullptr || bus == &swing || bus->Network != swing.Network ||
                !bus->isEnabled() || !bus->isConnected()) {
                continue;
            }
            for (index_t index = 0;; ++index) {
                auto* gen = bus->getGen(index);
                if (gen == nullptr) {
                    break;
                }
                if (!gen->isEnabled() || !gen->isConnected() || !gen->checkFlag(ADJUSTABLE_P) ||
                    !gen->checkFlag(LOCAL_POWER_CONTROL)) {
                    continue;
                }
                const auto reserve = (adjustment > 0.0) ? gen->getAdjustableCapacityUp() :
                                                          gen->getAdjustableCapacityDown();
                const auto capacity = (std::min)(reserve, std::abs(adjustment));
                if (capacity > 0.0) {
                    reserves.push_back({.mGenerator = gen, .mCapacity = capacity});
                    available += capacity;
                }
            }
        }
        if (available < std::abs(adjustment)) {
            return false;
        }
        for (const auto& reserve : reserves) {
            reserve.mGenerator->generationAdjust(adjustment * (reserve.mCapacity / available));
        }
        return true;
    }

    bool redispatchForSwingLimits(const std::vector<GridBus*>& buses,
                                  const std::vector<GridBus*>& swings,
                                  double allowancePercent,
                                  std::unordered_set<id_type_t>& redispatchedSwings)
    {
        bool adjusted = false;
        for (auto* bus : swings) {
            auto* swing = dynamic_cast<AcBus*>(bus);
            if (swing == nullptr || swing->Network <= 0) {
                continue;
            }
            const auto swingId = swing->getID();
            // Once redistribution starts, target the actual MW bound even
            // when the remaining error would fit in the configured allowance.
            const auto allowance = redispatchedSwings.contains(swingId) ? 0.0 : allowancePercent;
            const double correction = swing->swingPowerRedispatch(allowance);
            // Moving generation on a multi-swing island does not determine how
            // much each reference supplies. Leave those limits to the existing check.
            if (correction != 0.0 &&
                std::ranges::count(swings, swing->Network, &GridBus::Network) == 1 &&
                redispatchIsland(buses, *swing, correction)) {
                redispatchedSwings.insert(swingId);
                logging::summary(
                    swing,
                    "Redistributed {:.3f} MW to enforce swing bus {} after shunt control",
                    correction * swing->get("basepower", units::MW),
                    swing->getUserID());
                adjusted = true;
            }
        }
        return adjusted;
    }

    IOdata makePowerFlowAdjustmentInputs(const std::vector<GridBus*>& allBusses,
                                         count_t iterationCount)
    {
        double powerFlowError = 0.0;
        for (const auto* bus : allBusses) {
            if (bus != nullptr && bus->isEnabled()) {
                powerFlowError = (std::max)(powerFlowError, bus->lastError());
            }
        }
        return {0.0, 0.0, 0.0, static_cast<double>(iterationCount), powerFlowError};
    }
}  // namespace

// --------------- power flow program ---------------

// The control loop coordinates voltage controls, redispatch, and solver retries through shared
// state.
//
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
int GridDynSimulation::powerflow()
{
    const SolverMode& solverModeRef = *defPowerFlowMode;
    const int out = FUNCTION_EXECUTION_SUCCESS;
    count_t voltageIterationCount = 0;
    count_t powerIterationCount = 0;
    double prevPower = 0;
    int retval = makeReady(GridState::INITIALIZED, solverModeRef);
    if (retval != FUNCTION_EXECUTION_SUCCESS) {
        logging::error(this, "Unable to get simulation ready for power flow");
        return retval;
    }
    // load the vectors
    // operate in a loop then check then repeat
    bool hasPowerAdjustments = controlFlags[POWER_ADJUST_ENABLED];

    std::vector<double> slkBusBase(slkBusses.size());
    std::vector<GridBus*> allBusses;
    getBusVector(allBusses);
    std::vector<Link*> allLinks;
    getLinkVector(allLinks);

    auto pFlowData = getSolverInterface(solverModeRef);
    // Create the error recovery object to use if necessary
    powerFlowErrorRecovery pfer(this, pFlowData);

    if (pFlowData->size() > 0) {
        // handle the condition when all buses are swing buses hence nothing to solve
        powerIterationCount = 0;
        count_t rebalanceCount{0};
        bool coordinatedShunts = false;
        std::unordered_set<id_type_t> redispatchedSwings;
        do  // outer power distribution loop
        {
            if (controlFlags[POWER_ADJUST_ENABLED] && hasPowerAdjustments) {
                prevPower = 0;
                for (size_t kk = 0; kk < slkBusses.size(); ++kk) {
                    slkBusBase[kk] = slkBusses[kk]->getGenerationRealNominal();
                    prevPower += slkBusBase[kk];
                }
            }
            voltageIterationCount = 0;
            ChangeCode adjustmentChanges = ChangeCode::NO_CHANGE;
            bool voltageIterationLimitExceeded = false;
            std::vector<ShuntStep> shuntTrial;
            std::vector<TapStep> tapTrial;
            std::vector<double> beforeShuntTrial;
            std::vector<double> trialStateChange;
            std::vector<double> newtonGuess;
            auto* kinsol = dynamic_cast<solvers::KinsolInterface*>(pFlowData.get());
            std::unordered_set<loads::Svd*> rejectedBanks;
            std::unordered_set<links::AdjustableTransformer*> rejectedTaps;
            std::unordered_map<loads::Svd*, double> sensitivities;
            bool jacobianCoordination = false;
            bool jacobianTrial = false;
            bool screenedInitialMoves = false;
            unsigned shuntTrialRetries = 0;
            unsigned rejectedTrials = 0;
            constexpr unsigned maxShuntTrialRetries = 4;
            const auto hasTrial = [&]() { return !shuntTrial.empty() || !tapTrial.empty(); };
            const auto rollbackShuntTrial = [&]() {
                for (const auto& step : shuntTrial) {
                    step.restore();
                }
                shuntTrial.clear();
                for (const auto& step : tapTrial) {
                    step.restore();
                }
                tapTrial.clear();
                std::copy(beforeShuntTrial.begin(), beforeShuntTrial.end(), pFlowData->stateData());
                setState(currentTime, pFlowData->stateData(), nullptr, solverModeRef);
                updateLocalCache();
            };
            do {
                guessState(currentTime, pFlowData->stateData(), nullptr, solverModeRef);
                if (!trialStateChange.empty()) {
                    auto* guess = pFlowData->stateData();
                    for (size_t slot = 0; slot < trialStateChange.size(); ++slot) {
                        guess[slot] += trialStateChange[slot];
                    }
                    trialStateChange.clear();
                }
                if ((controlFlags[SAVE_POWER_FLOW_INPUT_DATA] &&
                     !controlFlags[POWER_FLOW_INPUT_SAVED])) {
                    savePowerFlow(this, powerFlowInputFile);
                    controlFlags[POWER_FLOW_INPUT_SAVED] = true;
                }
                // solve
                CoreTime returnTime = currentTime;
                if (jacobianCoordination && kinsol != nullptr) {
                    newtonGuess.assign(pFlowData->stateData(),
                                       pFlowData->stateData() + pFlowData->size());
                }
                retval = pFlowData->solve(currentTime, returnTime);
                if (retval < 0 && jacobianCoordination && kinsol != nullptr) {
                    std::ranges::copy(newtonGuess, pFlowData->stateData());
                    retval = kinsol->solveWithLineSearch(currentTime, returnTime);
                }

                if ((retval >= 0) &&
                    !std::all_of(pFlowData->stateData(),
                                 pFlowData->stateData() + pFlowData->size(),
                                 [](double stateValue) { return std::isfinite(stateValue); })) {
                    if (!hasTrial()) {
                        logging::error(this, "solver returned a non-finite power-flow state");
                        return FUNCTION_EXECUTION_FAILURE;
                    }
                    retval = FUNCTION_EXECUTION_FAILURE;
                }

                if (retval < 0) {
                    if (hasTrial()) {
                        for (const auto& step : shuntTrial) {
                            rejectedBanks.insert(step.bank);
                        }
                        for (const auto& step : tapTrial) {
                            rejectedTaps.insert(step.transformer);
                        }
                        rollbackShuntTrial();
                        ++rejectedTrials;
                        continue;
                    }
                    logging::warning(this, "solver error return code:{}", retval);

                    if (controlFlags[NO_POWERFLOW_ERROR_RECOVERY]) {
                        logging::error(this,
                                       "unable to solve power flow ||{}",
                                       pFlowData->getLastErrorString());

                        return retval;
                    }
                    auto prc = pfer.attemptFix(retval);
                    if (prc == powerFlowErrorRecovery::RecoveryReturnCodes::OUT_OF_OPTIONS) {
                        if (tripSlippedLines() > 0) {
                            const int networkStatus = checkNetwork(NetworkCheckType::FULL);
                            if (networkStatus != FUNCTION_EXECUTION_SUCCESS) {
                                return networkStatus;
                            }
                            reInitpFlow(solverModeRef, ChangeCode::JACOBIAN_CHANGE);
                            if (hasPowerAdjustments) {
                                slkBusBase.resize(slkBusses.size());
                                for (size_t kk = 0; kk < slkBusses.size(); ++kk) {
                                    slkBusBase[kk] = slkBusses[kk]->getGenerationRealNominal();
                                }
                            }
                            continue;
                        }
                        if (!controlFlags[DISABLE_AUTOMATIC_LOAD_LOSS]) {
                            ++rebalanceCount;
                            if (rebalanceCount < 3) {
                                const int rebalanceStatus = rebalanceLoadGen();
                                if (rebalanceStatus == 0) {
                                    continue;
                                }
                            }
                            if (doAutomaticLoadLoss()) {
                                continue;
                            }
                        }

                        logging::error(this,
                                       "unable to solve power flow ||{}",
                                       pFlowData->getLastErrorString());
                        return retval;
                    }

                    continue;
                }
                pfer.reset();
                currentTime = returnTime;
                // pass the solution to the bus objects
                setState(currentTime, pFlowData->stateData(), nullptr, solverModeRef);
                // tell the components to calculate some parameters and power flows
                updateLocalCache();

                if (hasTrial()) {
                    bool retry = false;
                    for (auto& step : shuntTrial) {
                        const auto* bus = static_cast<const GridBus*>(step.bank->getParent());
                        const double trialVoltage = bus->getVoltage();
                        const bool improved = jacobianTrial ? step.voltageDeviation(trialVoltage) <
                                step.voltageDeviation(step.voltage) - 1e-7 :
                                                              step.improvesVoltage();
                        if (improved) {
                            continue;
                        }
                        retry = true;
                        if (!step.reduceToSingleStep()) {
                            step.restore();
                            // A bad crossing confirmed by AC can be remembered
                            // when other moves' predicted influence is small.
                            const double margin =
                                (std::max)(0.001, 2.0 * std::abs(step.predictedInteraction));
                            if (jacobianTrial && step.crossesBand(trialVoltage) &&
                                step.voltageDeviation(trialVoltage) >
                                    step.voltageDeviation(step.voltage) + margin) {
                                step.holdPreviousSetting();
                            }
                            rejectedBanks.insert(step.bank);
                        }
                    }
                    std::erase_if(tapTrial, [&](const auto& step) {
                        if (step.voltageDeviation(step.controlledBus->getVoltage()) <
                            step.voltageDeviation(step.voltage) - 1e-7) {
                            return false;
                        }
                        step.restore();
                        rejectedTaps.insert(step.transformer);
                        retry = true;
                        return true;
                    });
                    if (retry) {
                        ++rejectedTrials;
                        std::erase_if(shuntTrial, [&](const auto& step) {
                            return rejectedBanks.contains(step.bank);
                        });
                        if (++shuntTrialRetries >= maxShuntTrialRetries) {
                            for (const auto& step : shuntTrial) {
                                rejectedBanks.insert(step.bank);
                            }
                            for (const auto& step : tapTrial) {
                                rejectedTaps.insert(step.transformer);
                            }
                            rollbackShuntTrial();
                        } else if (!hasTrial()) {
                            rollbackShuntTrial();
                        }
                        // A reduced batch is another trial of this control
                        // pass. The accepted profile advances the outer loop.
                        continue;
                    }
                }

                ++voltageIterationCount;
                if (voltageIterationCount > max_Vadjust_iterations) {
                    logging::error(this,
                                   "Voltage-control loop did not converge within {} iterations",
                                   max_Vadjust_iterations);
                    voltageIterationLimitExceeded = true;
                    break;
                }

                if (hasTrial()) {
                    if (jacobianTrial) {
                        logging::summary(
                            this,
                            "AC Jacobian coordinated {} shunt and {} tap moves in pass {}",
                            shuntTrial.size(),
                            tapTrial.size(),
                            voltageIterationCount);
                    } else {
                        logging::summary(
                            this,
                            "Coordinated {} switched-shunt banks in voltage-control pass {}",
                            shuntTrial.size(),
                            voltageIterationCount);
                    }
                    for (const auto& step : shuntTrial) {
                        sensitivities[step.bank] = step.measuredSensitivity();
                        if (jacobianTrial) {
                            step.holdAfterCrossing();
                        }
                    }
                    coordinatedShunts = coordinatedShunts || jacobianTrial || shuntTrial.size() > 1;
                    shuntTrial.clear();
                    tapTrial.clear();
                }

                const IOdata powerFlowAdjustmentInputs =
                    makePowerFlowAdjustmentInputs(allBusses, voltageIterationCount);

                if (!controlFlags[NO_POWERFLOW_ADJUSTMENTS]) {
                    // check the solution if voltage limits are not ignored
                    auto adjustmentFlags = lower_flags(controlFlags);
                    if ((pState == GridState::INITIALIZED) && controlFlags[FIRST_RUN_LIMITS_ONLY]) {
                        SET_CONTROLFLAG(adjustmentFlags, DISABLE_SHUNT_ADJUSTMENTS);
                        SET_CONTROLFLAG(adjustmentFlags, DISABLE_TAP_CHANGER_ADJUSTMENTS);
                    }
                    if (canCoordinateSwitchedShunts() &&
                        voltageIterationCount < max_Vadjust_iterations) {
                        const bool shuntsAllowed =
                            !CHECK_CONTROLFLAG(adjustmentFlags, DISABLE_SHUNT_ADJUSTMENTS);
                        const bool tapsAllowed =
                            !CHECK_CONTROLFLAG(adjustmentFlags, DISABLE_TAP_CHANGER_ADJUSTMENTS) &&
                            !CHECK_CONTROLFLAG(adjustmentFlags,
                                               DISABLE_TRANSFORMER_RATIO_CONTROL) &&
                            !CHECK_CONTROLFLAG(adjustmentFlags, DISABLE_LINK_ADJUSTMENTS);
                        auto taps = tapsAllowed ?
                            collectTapSteps(allLinks, solverModeRef, rejectedTaps) :
                            std::vector<TapStep>{};
                        constexpr size_t rejectedBankThreshold = 6;
                        if (shuntsAllowed && !jacobianCoordination &&
                            rejectedBanks.size() >= rejectedBankThreshold) {
                            jacobianCoordination = true;
                            rejectedBanks.clear();
                        }
                        auto steps = shuntsAllowed ? collectShuntSteps(allBusses,
                                                                       powerFlowAdjustmentInputs,
                                                                       solverModeRef,
                                                                       rejectedBanks,
                                                                       sensitivities) :
                                                     std::vector<ShuntStep>{};
                        jacobianCoordination = jacobianCoordination ||
                            (!steps.empty() && !taps.empty()) || taps.size() >= 4;
                        const bool screenInitialMoves = !screenedInitialMoves && steps.size() >= 8;
                        if (((jacobianCoordination || screenInitialMoves) &&
                             !(steps.empty() && taps.empty())) ||
                            steps.size() >= (coordinatedShunts ? 2U : 4U)) {
                            auto otherControlFlags = adjustmentFlags;
                            SET_CONTROLFLAG(otherControlFlags, DISABLE_SHUNT_ADJUSTMENTS);
                            if (jacobianCoordination && !taps.empty()) {
                                SET_CONTROLFLAG(otherControlFlags, DISABLE_TAP_CHANGER_ADJUSTMENTS);
                            }
                            adjustmentChanges = powerFlowAdjust(powerFlowAdjustmentInputs,
                                                                otherControlFlags,
                                                                CheckLevel::REVERSABLE_ONLY);
                            if (adjustmentChanges == ChangeCode::NO_CHANGE) {
                                jacobianTrial = false;
                                if (jacobianCoordination || screenInitialMoves) {
                                    screenedInitialMoves = true;
                                    auto moves = selectVoltageControlMoves(*this,
                                                                           *pFlowData,
                                                                           solverModeRef,
                                                                           steps,
                                                                           taps,
                                                                           jacobianCoordination);
                                    jacobianTrial = moves.mUsedJacobian;
                                    jacobianCoordination = jacobianCoordination || jacobianTrial;
                                    shuntTrial = std::move(moves.mShunts);
                                    tapTrial = std::move(moves.mTaps);
                                    constexpr double maxPredictorChange = 0.5;
                                    if (hasTrial() &&
                                        std::ranges::all_of(moves.mStateChange, [](double change) {
                                            return std::abs(change) <= maxPredictorChange;
                                        })) {
                                        trialStateChange = std::move(moves.mStateChange);
                                    }
                                }
                                if (!jacobianCoordination &&
                                    steps.size() >= (coordinatedShunts ? 2U : 4U)) {
                                    shuntTrial = std::move(steps);
                                }
                                if (hasTrial()) {
                                    beforeShuntTrial.assign(pFlowData->stateData(),
                                                            pFlowData->stateData() +
                                                                pFlowData->size());
                                    shuntTrialRetries = 0;
                                    for (const auto& step : shuntTrial) {
                                        step.apply();
                                    }
                                    for (const auto& step : tapTrial) {
                                        step.apply();
                                    }
                                    adjustmentChanges = ChangeCode::PARAMETER_CHANGE;
                                    continue;
                                }
                            } else {
                                if (adjustmentChanges > ChangeCode::NON_STATE_CHANGE) {
                                    reInitpFlow(solverModeRef, adjustmentChanges);
                                }
                                continue;
                            }
                        }
                    }
                    adjustmentChanges = powerFlowAdjust(powerFlowAdjustmentInputs,
                                                        adjustmentFlags,
                                                        CheckLevel::REVERSABLE_ONLY);

                    if (adjustmentChanges > ChangeCode::NON_STATE_CHANGE) {
                        reInitpFlow(solverModeRef, adjustmentChanges);
                    }
                    if (adjustmentChanges == ChangeCode::NO_CHANGE) {
                        // if there were no adjustable changes check if there was any non-reversable
                        // changes
                        adjustmentChanges = powerFlowAdjust(powerFlowAdjustmentInputs,
                                                            adjustmentFlags,
                                                            CheckLevel::FULL_CHECK);
                        if (adjustmentChanges > ChangeCode::NO_CHANGE) {
                            const int networkStatus = checkNetwork(NetworkCheckType::SIMPLIFIED);
                            if (networkStatus != FUNCTION_EXECUTION_SUCCESS) {
                                return networkStatus;
                            }
                            if (adjustmentChanges > ChangeCode::NON_STATE_CHANGE) {
                                reInitpFlow(solverModeRef, adjustmentChanges);
                            }
                        }
                    }
                } else {
                    adjustmentChanges = ChangeCode::NO_CHANGE;
                }
            } while ((retval < 0) || (adjustmentChanges != ChangeCode::NO_CHANGE));

            if (voltageIterationLimitExceeded) {
                return FUNCTION_EXECUTION_FAILURE;
            }
            if (coordinatedShunts) {
                logging::summary(
                    this,
                    "Voltage controls settled in {} passes with {} discarded shunt trials",
                    voltageIterationCount,
                    rejectedTrials);
            }

            if (controlFlags[POWER_ADJUST_ENABLED]) {
                hasPowerAdjustments = loadBalance(prevPower, slkBusBase);
                if (hasPowerAdjustments) {
                    if (!controlFlags[NO_RESET]) {
                        reset(ResetLevels::MINIMAL);
                    }
                    if (opFlags[STATE_CHANGE_FLAG]) {
                        reInitpFlow(solverModeRef);
                    }
                }
                powerIterationCount++;
                if (powerIterationCount > max_Padjust_iterations) {
                    logging::warning(this,
                                     "WARNING::Power Adjust Loop iteration count limit exceeded");
                    break;
                }
            } else if (coordinatedShunts && !controlFlags[IGNORE_BUS_LIMITS] &&
                       powerIterationCount < max_Padjust_iterations) {
                hasPowerAdjustments = redispatchForSwingLimits(allBusses,
                                                               slkBusses,
                                                               swingPowerAllowancePercent,
                                                               redispatchedSwings);
                ++powerIterationCount;
            } else {
                hasPowerAdjustments = false;
            }
        } while (hasPowerAdjustments);
        // solver stats
        // SGS Kinsol Log file info here sometime Woodard
        if ((consolePrintLevel >= PrintLevel::TRACE) || (logPrintLevel >= PrintLevel::TRACE)) {
            pFlowData->logSolverStats(PrintLevel::TRACE);
        }
    } else {
        setState(currentTime, nullptr, nullptr, solverModeRef);
        updateLocalCache();
    }

    // Validate the final swing dispatch after voltage controls and any requested
    // generation redistribution have settled.
    if (!controlFlags[IGNORE_BUS_LIMITS] && !controlFlags[NO_POWERFLOW_ADJUSTMENTS]) {
        bool swingDispatchAllowed = true;
        for (auto* bus : allBusses) {
            if (auto* acBus = dynamic_cast<AcBus*>(bus);
                acBus != nullptr && !acBus->checkSwingPowerLimit(swingPowerAllowancePercent)) {
                swingDispatchAllowed = false;
            }
        }
        if (!swingDispatchAllowed) {
            return FUNCTION_EXECUTION_FAILURE;
        }
    }

    if (pState == GridState::INITIALIZED) {
        if ((controlFlags[SAVE_POWER_FLOW_DATA]) && (!opFlags[POWERFLOW_SAVED])) {
            savePowerFlow(this, powerFlowFile);
            opFlags[POWERFLOW_SAVED] = true;
        }
    }
    // store the results to the buses
    pState = GridState::POWERFLOW_COMPLETE;

    return out;
}

void GridDynSimulation::reInitpFlow(const SolverMode& sMode, ChangeCode change)
{
    if (opFlags[SLACK_BUS_CHANGE_FLAG]) {
        checkNetwork(NetworkCheckType::FULL);
    } else if (opFlags[CONNECTIVITY_CHANGE_FLAG]) {
        checkNetwork(NetworkCheckType::SIMPLIFIED);
    }
    if (opFlags[RESET_VOLTAGE_FLAG]) {
        reset(ResetLevels::FULL);
        opFlags.reset(RESET_VOLTAGE_FLAG);
    }

    try {
        auto pFlowData = getSolverInterface(sMode);
        const bool stateCountChanged =
            opFlags[STATE_CHANGE_FLAG] || (change == ChangeCode::STATE_SIZE_CHANGE);
        bool offsetsReassigned = false;
        bool solverResized = false;
        if (!stateCountChanged && !offsets.getOffsets(sMode).offsetsLoaded) {
            // An object can invalidate offsets without changing the power flow
            // vector length.  Restore every object's offsets before the solver
            // evaluates another residual or Jacobian.
            updateOffsets(sMode);
            offsetsReassigned = true;
            const auto ssize = stateSize(sMode);
            if (ssize != pFlowData->size()) {
                pFlowData->allocate(ssize);
                pFlowData->initialize(currentTime);
                pState = GridState::INITIALIZED;
                solverResized = true;
            }
        }
        if (stateCountChanged) {
            updateOffsets(sMode);
            auto ssize = stateSize(sMode);
            pFlowData->allocate(ssize);
            pFlowData->initialize(currentTime);
            pState = GridState::INITIALIZED;
        } else if ((opFlags[OBJECT_CHANGE_FLAG]) || (change == ChangeCode::OBJECT_CHANGE)) {
            if (pState >
                GridState::POWERFLOW_COMPLETE) {  // we have to reset for the dynamic computation
                auto ssize = stateSize(sMode);
                if (ssize != pFlowData->size()) {
                    updateOffsets(sMode);
                    pFlowData->allocate(ssize);
                    pFlowData->initialize(currentTime);
                    pState = GridState::INITIALIZED;
                }
            }
            pFlowData->setMaxNonZeros(jacSize(sMode));
            if (!controlFlags[DENSE_SOLVER]) {
                pFlowData->sparseReInit(SolverInterface::SparseReinitMode::RESIZE);
            }
        } else {
            if (pState >
                GridState::DYNAMIC_INITIALIZED) {  // we have to reset for the dynamic computation
                auto ssize = stateSize(sMode);
                if (ssize != pFlowData->size()) {
                    updateOffsets(sMode);
                    pFlowData->allocate(ssize);
                    pFlowData->initialize(currentTime);
                    pState = GridState::INITIALIZED;
                }
            }
            if ((!controlFlags[DENSE_SOLVER]) &&
                ((offsetsReassigned && !solverResized) || opFlags[JACOBIAN_COUNT_CHANGE_FLAG] ||
                 (change == ChangeCode::JACOBIAN_CHANGE))) {
                pFlowData->setMaxNonZeros(jacSize(sMode));
                pFlowData->sparseReInit(SolverInterface::SparseReinitMode::RESIZE);
            }
        }
        opFlags &= RESET_CHANGE_FLAG_MASK;
    }
    catch (const std::bad_alloc&) {
        logging::error(this, "unable to allocate memory");
        pState = GridState::GD_ERROR;
        setErrorCode(-101);
        throw;
    }
    catch (const SolverException& se) {
        logging::error(this, "Initialization error");
        pState = GridState::GD_ERROR;
        setErrorCode(se.code());
        throw;
    }
}

// we initialize all the objects in the simulation and the default SolverInterface
// all other solver data objects would be initialized by a reInitPFlow(xxx) call;
int GridDynSimulation::pFlowInitialize(CoreTime time0)
{
    return initializePowerFlow(time0, {});
}

int GridDynSimulation::initializePowerFlow(CoreTime time0,
                                           const std::function<void()>& configureVoltageControls)
{
    if (time0 == negTime) {
        time0 = powerFlowStartTime;
        if (time0 == negTime) {
            time0 = startTime - 0.001;
        }
    }
    logging::normal(this, "Initializing Power flow to time {}", static_cast<double>(time0));
    // run any events up to time0
    EvQ->executeEvents(time0 - 0.001);

    auto pFlowData = getSolverInterface(*defPowerFlowMode);
    const SolverMode& solverModeRef = pFlowData->getSolverMode();
    defPowerFlowMode = &solverModeRef;
    // dynInitializeB
    // this->savePowerFlowXML("testflow.xml");
    // check the network to ensure we have a solvable power flow

    busCount = getInt("totalbuscount");
    linkCount = getInt("totallinkcount");
    setResidualThreadCount(1);
    currentTime = time0;
    pFlowInitializeA(time0, lower_flags(controlFlags));
    // A controller can live on a bus initialized later than the bus it
    // regulates (notably a generator behind an explicit step-up impedance).
    // Refresh aggregate limits after every phase-A registration is complete.
    std::vector<GridBus*> buses;
    getBusVector(buses);
    for (auto* bus : buses) {
        auto* acBus = dynamic_cast<AcBus*>(bus);
        if (acBus != nullptr) {
            acBus->updateControlLimits();
        }
    }
    if (configureVoltageControls) {
        configureVoltageControls();
    }
    auto ssize = stateSize(solverModeRef);
    pFlowData->allocate(ssize);

    // initialization is divided into two parts to account for complex initialization routines that
    // need to communicate so the A phase is start up and the B phase is to set up the results if
    // needed
    int retval = checkNetwork(NetworkCheckType::FULL);
    if (retval != FUNCTION_EXECUTION_SUCCESS) {
        return retval;
    }
    if (!buses.empty() && std::ranges::none_of(buses, [](const auto* bus) {
            return bus->isEnabled() && bus->isConnected();
        })) {
        logging::error(this, "Power flow has no in-service buses after network checks");
        return NO_SLACK_BUS_FOUND;
    }
    updateOffsets(solverModeRef);
    // Occasionally there is a need to execute some function in between the two phases of setup this
    // section of code calls those customized functions
    for (auto& setupOperation : additionalPowerflowSetupFunctions) {
        if (setupOperation) {
            retval = setupOperation();
            if (retval != 0) {
                return retval;
            }
        }
    }
    additionalPowerflowSetupFunctions.clear();
    pFlowObjectInitializeB();

    if (ssize > 0) {
        // Allocation leaves solver state uninitialized. Seed it after phase B
        // before the solver backend or numerical diagnostics inspect it.
        guessState(time0, pFlowData->stateData(), nullptr, solverModeRef);
        pFlowData->initialize(time0);
    }
    currentTime = time0;
    pState = GridState::INITIALIZED;
    return FUNCTION_EXECUTION_SUCCESS;
}

bool GridDynSimulation::generatorAdjust(double adjustment)
{
    double availPower{0.0};
    std::vector<double> avail;
    std::vector<GridBus*> gbusses;
    getBusVector(gbusses);
    avail.reserve(gbusses.size());

    // TODO(phlpt): This makes a really big assumption about the location (in the simulation) of the
    // buses really need to put some thought into working this through the areas
    if (adjustment > 0.0) {
        for (auto& bus : gbusses) {
            if ((bus->isEnabled()) && (bus->getAdjustableCapacityUp() > 0.0)) {
                double maxGen = bus->getMaxGenReal();
                const double participation = bus->get("participation");
                if (maxGen > kBigNum / 2) {
                    maxGen = -(1.0 + participation) * (bus->getGenerationReal());
                }
                avail.push_back(maxGen);
            } else {
                avail.push_back(0.0);
            }
        }
    } else {
        for (auto& bus : gbusses) {
            if ((bus->isEnabled()) && (bus->getAdjustableCapacityDown() > 0.0)) {
                double maxGen = bus->getMaxGenReal();
                const double participation = bus->get("participation");
                if (maxGen > kBigNum / 2) {
                    maxGen = -(1.0 + participation) * (bus->getGenerationReal());
                }
                avail.push_back(maxGen);
            } else {
                avail.push_back(0.0);
            }
        }
    }

    availPower = gmlc::utilities::sum(avail);
    for (size_t kk = 0; kk < gbusses.size(); ++kk) {
        if (avail[kk] > 0.0) {
            gbusses[kk]->generationAdjust(avail[kk] / availPower * adjustment);
        }
    }
    return true;
}

// TODO(PT) this really should be done by areas instead of globally
bool GridDynSimulation::loadBalance(double prevPower, const std::vector<double>& prevSlkGen)
{
    double adjustment = prevPower;
    for (const auto* bus : slkBusses) {
        adjustment += bus->getLinkReal() + bus->getLoadReal();
    }
    if (std::abs(adjustment) < powerAdjustThreshold) {
        // Keep the solved swing dispatch when no further redistribution is needed.
        return false;
    }
    for (size_t ii = 0; ii < slkBusses.size(); ++ii) {
        slkBusses[ii]->set("p", -prevSlkGen[ii]);
    }
    return generatorAdjust(adjustment);
}

void GridDynSimulation::continuationPowerFlow(std::string_view contName)
{
    std::shared_ptr<ContinuationSequence> continuation;
    for (auto& clN : continList) {
        if (contName == clN->name) {
            continuation = clN;
        }
    }

    if (!continuation) {
        return;
    }
}

void GridDynSimulation::pFlowSensitivityAnalysis() {}

int GridDynSimulation::eventDrivenPowerflow(CoreTime tEnd, CoreTime tStep)
{
    if (tEnd == negTime) {
        tEnd = stopTime;
    }

    if (tStep == negTime) {
        tStep = stepTime;
    }
    if (!opFlags[DYN_INITIALIZED]) {
        const int initialization =
            dynInitialize(pState == GridState::STARTUP ? startTime : currentTime);
        if (initialization != FUNCTION_EXECUTION_SUCCESS) {
            return initialization;
        }
    }
    auto ret = EvQ->executeEvents(currentTime);
    if (ret != ChangeCode::NO_CHANGE) {
        const int powerflowResult = powerflow();
        if (powerflowResult != FUNCTION_EXECUTION_SUCCESS) {
            return powerflowResult;
        }
    } else if (tEnd == currentTime) {
        if (controlFlags[FORCE_EXTRA_POWERFLOW]) {
            const int powerflowResult = powerflow();
            if (powerflowResult != FUNCTION_EXECUTION_SUCCESS) {
                return powerflowResult;
            }
        }
    }
    // setup the periodic empty event in the queue
    EvQ->nullEventTime(getSimulationTime() + tStep, tStep);
    auto nextEvent = EvQ->getNextTime();

    while (nextEvent <= tEnd) {
        bool powerflowExecuted = false;
        currentTime = nextEvent;
        // advance the time
        GridArea::timestep(currentTime, noInputs, *defPowerFlowMode);
        // execute any events
        ret = EvQ->executeEventsAonly(currentTime);
        // run the power flow
        if ((ret >= ChangeCode::PARAMETER_CHANGE) || (controlFlags[FORCE_POWER_FLOW]) ||
            (EvQ->getNullEventTime() >= getSimulationTime() + tStep)) {
            const int powerflowResult = powerflow();
            powerflowExecuted = true;
            if (powerflowResult != FUNCTION_EXECUTION_SUCCESS) {
                return powerflowResult;
            }
        }

        // execute delayed events (typically recorders
        ret = EvQ->executeEventsBonly();
        // if something changed rerun the power flow to get a good solution
        // NOTE this would be an atypical situation to have to rerun this
        if (ret >= ChangeCode::PARAMETER_CHANGE) {
            const int powerflowResult = powerflow();
            if (powerflowResult != FUNCTION_EXECUTION_SUCCESS) {
                return powerflowResult;
            }
        }
        nextEvent = EvQ->getNextTime();
        if (powerflowExecuted) {
            if (nextEvent < getSimulationTime() +
                    tStep)  // only run the empty event if there is nothing in between
            {
                EvQ->nullEventTime(nextEvent + tStep);
            }
        }
    }
    if (getSimulationTime() != tEnd) {
        GridArea::timestep(tEnd, noInputs, *defPowerFlowMode);
        currentTime = tEnd;
        const int powerflowResult = powerflow();
        if (powerflowResult != FUNCTION_EXECUTION_SUCCESS) {
            return powerflowResult;
        }
    }
    return FUNCTION_EXECUTION_SUCCESS;
}

int GridDynSimulation::algUpdateFunction(CoreTime time,
                                         const double state[],
                                         double update[],
                                         const SolverMode& sMode,
                                         double alpha) noexcept
{
    ++evalCount;
    StateData stateDataValue(time, state);
    stateDataValue.seqID = (sMode.approx[FORCE_RECALC] ? 0 : evalCount);

#ifdef CHECK_STATE
    auto dynDataa = getSolverInterface(sMode);
    for (size_t kk = 0; kk < dynDataa->getSize(); ++kk) {
        if (!std::isfinite(state[kk])) {
            logging::error(this, "state[{}] is not finite", kk);
            return FUNCTION_EXECUTION_FAILURE;
        }
    }
#endif

    if ((!(isDAE(sMode))) && (isDynamic(sMode))) {
        stateDataValue.fullState = solverInterfaces[defDAEMode->offsetIndex]->stateData();
    }
    // call the area based function to handle the looping
    preEx(noInputs, stateDataValue, sMode);
    algebraicUpdate(noInputs, stateDataValue, update, sMode, alpha);
    delayedAlgebraicUpdate(noInputs, stateDataValue, update, sMode, alpha);
    return FUNCTION_EXECUTION_SUCCESS;
}
}  // namespace griddyn
