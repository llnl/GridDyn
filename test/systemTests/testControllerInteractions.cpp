/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../dynamicTestHelper.h"
#include "core/CoreExceptions.h"
#include "fileInput/fileInput.h"
#include "griddyn/ExcitationLimiter.h"
#include "griddyn/GenModel.h"
#include "griddyn/GridBus.h"
#include "griddyn/GridComponentHelperClasses.h"
#include "griddyn/GridDynSimulation.h"
#include "griddyn/GridSubModel.h"
#include "griddyn/events/Event.h"
#include "griddyn/exciters/ExciterESAC2A.h"
#include "griddyn/exciters/ExciterESST1A.h"
#include "griddyn/exciters/ExciterESST2A.h"
#include "griddyn/exciters/ExciterESST4B.h"
#include "griddyn/exciters/ExciterEXAC1.h"
#include "griddyn/exciters/ExciterEXST1.h"
#include "griddyn/generators/DynamicGenerator.h"
#include "griddyn/generators/Shaft5.h"
#include "griddyn/genmodels/GenModelCSVGN1.h"
#include "griddyn/genmodels/GenModelGENSAL.h"
#include "griddyn/governors/GovernorHygov.h"
#include "griddyn/governors/GovernorIeeeG3.h"
#include "griddyn/governors/GovernorTgov1.h"
#include "griddyn/governors/GovernorWpidHy.h"
#include "griddyn/limiters/ExcitationLimiterMNLEX2.h"
#include "griddyn/limiters/ExcitationLimiterOEL4C.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/loads/CompositeLoad.h"
#include "griddyn/loads/MotorDLoad.h"
#include "griddyn/loads/WECCMotor3.h"
#include "griddyn/loads/ZipLoad.h"
#include "griddyn/primary/AcBus.h"
#include "griddyn/primary/InfiniteBus.h"
#include "griddyn/stabilizers/StabilizerPss2b.h"
#include "griddyn/stabilizers/StabilizerStab2a.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <gmock/gmock.h>
#include <gtest/gtest-spi.h>
#include <gtest/gtest.h>
#include <initializer_list>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

using griddyn::test::dynamicTestPath;
using griddyn::test::loadDynamicTestCase;

namespace {
enum class ObservedSignal : std::uint8_t { OUTPUT, MACHINE_FREQUENCY };
enum class StepInput : std::uint8_t { GENERATOR_POWER, EXCITER_REFERENCE };

struct ControllerTarget {
    index_t busId;
    std::string_view role;
    ObservedSignal signal = ObservedSignal::OUTPUT;
};

double observedSignal(const griddyn::GridSubModel* model, ObservedSignal signal)
{
    return signal == ObservedSignal::MACHINE_FREQUENCY ?
        static_cast<const griddyn::GenModel*>(model)->getFreq(griddyn::emptyStateData,
                                                              griddyn::cLocalSolverMode) :
        model->getOutput();
}

void runControllerStepCase(const std::vector<std::string_view>& dyrFiles,
                           std::initializer_list<ControllerTarget> requiredControllers,
                           double setpoint = 0.8,
                           std::string_view machineDyrFile = "ieee14_genrou.dyr",
                           index_t targetBusId = 1,
                           double minimumControllerChange = 1.0e-6,
                           StepInput input = StepInput::GENERATOR_POWER)
{
    auto simulation = loadDynamicTestCase(machineDyrFile, dyrFiles);
    auto baseline = loadDynamicTestCase(machineDyrFile, dyrFiles);
    simulation->consolePrintLevel = griddyn::PrintLevel::NO_PRINT;
    baseline->consolePrintLevel = griddyn::PrintLevel::NO_PRINT;
    auto* targetBus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", targetBusId));
    ASSERT_NE(targetBus, nullptr);
    auto* targetGenerator = dynamic_cast<griddyn::DynamicGenerator*>(targetBus->getGen(0));
    ASSERT_NE(targetGenerator, nullptr);
    ASSERT_GT(requiredControllers.size(), 0U);
    ASSERT_EQ(simulation->dynInitialize(), 0);
    ASSERT_EQ(baseline->dynInitialize(), 0);
    griddyn::CoreObject* commandTarget = input == StepInput::GENERATOR_POWER ?
        static_cast<griddyn::CoreObject*>(targetGenerator) :
        targetGenerator->find("exciter");
    ASSERT_NE(commandTarget, nullptr);
    const std::string_view parameter = input == StepInput::GENERATOR_POWER ? "pset" : "vref";
    const double command =
        input == StepInput::GENERATOR_POWER ? setpoint : commandTarget->get(parameter) + setpoint;
    auto event = std::make_shared<griddyn::Event>(0.5);
    ASSERT_TRUE(event->setTarget(commandTarget, parameter));
    event->setValue(command);
    simulation->add(event);
    ASSERT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    ASSERT_EQ(simulation->run(0.49), 0);
    ASSERT_EQ(baseline->run(0.49), 0);
    ASSERT_TRUE(event->isArmed());
    const double expectedSetpoint = input == StepInput::GENERATOR_POWER ?
        std::clamp(command, targetGenerator->getPmin(), targetGenerator->getPmax()) :
        command;

    struct ControllerObservation {
        ControllerTarget target;
        griddyn::GridSubModel* controller;
        griddyn::GridSubModel* baselineController;
        std::vector<double> initialState;
        double maximumOutputChange = 0.0;
    };
    std::vector<ControllerObservation> observations;
    for (const auto& target : requiredControllers) {
        SCOPED_TRACE(testing::Message()
                     << "Required " << target.role << " on bus " << target.busId);
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", target.busId));
        ASSERT_NE(bus, nullptr);
        ASSERT_NE(bus->getGen(0), nullptr);
        auto* controller = dynamic_cast<griddyn::GridSubModel*>(bus->getGen(0)->find(target.role));
        ASSERT_NE(controller, nullptr);
        if (target.signal == ObservedSignal::MACHINE_FREQUENCY) {
            ASSERT_NE(dynamic_cast<griddyn::GenModel*>(controller), nullptr);
        }
        const double output = observedSignal(controller, target.signal);
        ASSERT_TRUE(std::isfinite(output));
        auto* baselineBus =
            dynamic_cast<griddyn::GridBus*>(baseline->findByUserID("bus", target.busId));
        ASSERT_NE(baselineBus, nullptr);
        ASSERT_NE(baselineBus->getGen(0), nullptr);
        auto* baselineController =
            dynamic_cast<griddyn::GridSubModel*>(baselineBus->getGen(0)->find(target.role));
        ASSERT_NE(baselineController, nullptr);
        if (target.signal == ObservedSignal::MACHINE_FREQUENCY) {
            ASSERT_NE(dynamic_cast<griddyn::GenModel*>(baselineController), nullptr);
        }
        ASSERT_NEAR(output, observedSignal(baselineController, target.signal), 1e-8);
        observations.push_back({.target = target,
                                .controller = controller,
                                .baselineController = baselineController,
                                .initialState = controller->getStates()});
    }
    const auto initialState = simulation->getState();
    ASSERT_FALSE(initialState.empty());
    for (const double state : initialState) {
        ASSERT_TRUE(std::isfinite(state));
    }
    // Compare each intended output with the same unforced network. Initial drift
    // and another controller's response cannot satisfy the step-response check.
    for (const double time : {0.5, 0.75, 1.2, 2.0}) {
        SCOPED_TRACE(testing::Message() << "t=" << time);
        ASSERT_EQ(simulation->run(time), 0);
        ASSERT_EQ(baseline->run(time), 0);
        ASSERT_NEAR(static_cast<double>(simulation->getSimulationTime()), time, 1e-8);
        EXPECT_FALSE(event->isArmed());
        const auto state = simulation->getState();
        ASSERT_EQ(state.size(), initialState.size());
        for (const double value : state) {
            ASSERT_TRUE(std::isfinite(value));
        }
        for (auto& observation : observations) {
            SCOPED_TRACE(testing::Message()
                         << observation.target.role << " on bus " << observation.target.busId);
            const auto& controllerState = observation.controller->getStates();
            ASSERT_EQ(controllerState.size(), observation.initialState.size());
            for (const double value : controllerState) {
                ASSERT_TRUE(std::isfinite(value));
            }
            const double output = observedSignal(observation.controller, observation.target.signal);
            const double baselineOutput =
                observedSignal(observation.baselineController, observation.target.signal);
            ASSERT_TRUE(std::isfinite(output));
            ASSERT_TRUE(std::isfinite(baselineOutput));
            observation.maximumOutputChange =
                (std::max)(observation.maximumOutputChange, std::abs(output - baselineOutput));
        }
    }
    EXPECT_NEAR(commandTarget->get(parameter), expectedSetpoint, 1e-10);
    for (const auto& observation : observations) {
        EXPECT_GT(observation.maximumOutputChange, minimumControllerChange)
            << "Required " << observation.target.role << " on bus " << observation.target.busId
            << " did not respond to the generator setpoint step";
    }
}

void runGeneratorSetpointStepCase(const std::vector<std::string_view>& dyrFiles,
                                  std::initializer_list<ControllerTarget> requiredControllers,
                                  double setpoint = 0.8,
                                  std::string_view machineDyrFile = "ieee14_genrou.dyr",
                                  index_t targetBusId = 1)
{
    runControllerStepCase(dyrFiles, requiredControllers, setpoint, machineDyrFile, targetBusId);
}

}  // namespace

TEST(MachineInteractionTests, Csvgn1BypassedLagsRunWithDaeAndPartitionedSolvers)
{
    for (double time4 : {0.0, 0.09}) {
        for (double time5 : {0.0, 0.03}) {
            for (bool partitioned : {false, true}) {
                SCOPED_TRACE(::testing::Message() << "T4=" << time4 << " T5=" << time5
                                                  << " partitioned=" << partitioned);
                auto simulation = std::make_unique<griddyn::GridDynSimulation>();
                griddyn::loadFile(simulation.get(), dynamicTestPath("ieee14.raw"));
                griddyn::loadFile(simulation.get(), dynamicTestPath("ieee14_gentpj.dyr"));
                auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 14));
                ASSERT_NE(bus, nullptr);
                auto* svc = new griddyn::DynamicGenerator("csvgn1_bypass");
                svc->set("q", 20.0, units::MVAR);
                bus->add(svc);
                auto* model = new griddyn::genmodels::GenModelCSVGN1;
                model->set("k", 23.5);
                model->set("t1", 0.02);
                model->set("t2", 0.0);
                model->set("t3", 0.07);
                model->set("t4", time4);
                model->set("t5", time5);
                model->set("cbase", 80.0);
                svc->add(model);
                if (partitioned) {
                    simulation->set("dynamicsolvermethod", "partitioned");
                    simulation->set("timestep", 0.001);
                }
                ASSERT_EQ(simulation->dynInitialize(), 0);
                EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
                EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
                simulation->run(0.1);
                EXPECT_EQ(simulation->getSimulationTime(), 0.1);
                EXPECT_NEAR(model->getOutput(griddyn::QOUT_LOCATION), -0.2, 1e-6);
            }
        }
    }
}

TEST(CompositeLoadInteractionTests, SecondCmpldwVoltageSagRestartsMotorDRecoveryDelay)
{
    using namespace griddyn;
    auto simulation = std::make_unique<GridDynSimulation>();
    auto* source = new infiniteBus(1.0, 0.0, "sag_source");
    auto* systemBus = new AcBus("system_bus");
    systemBus->setUserID(4);
    auto* load = new ZipLoad("load_4_1");
    load->setLoad(0.4, 0.08);
    systemBus->add(load);
    simulation->add(source);
    simulation->add(systemBus);
    auto* line = new AcLine(0.0, 0.01, "source_to_load");
    line->updateBus(source, 1);
    line->updateBus(systemBus, 2);
    simulation->add(line);
    // This DYR profile creates the low-side bus and a Motor D plus static composite.
    loadFile(simulation.get(), dynamicTestPath("ieee14_cmpldw_no_feeder.dyr"));
    auto* bus = dynamic_cast<GridBus*>(simulation->find("cmpldw_4_1_low_side"));
    ASSERT_NE(bus, nullptr);
    auto* composite = dynamic_cast<loads::CompositeLoad*>(bus->find("cmpldw_4_1"));
    ASSERT_NE(composite, nullptr);
    auto* motor = dynamic_cast<loads::MotorDLoad*>(composite->component(0));
    ASSERT_NE(motor, nullptr);

    constexpr double stallVoltage = 0.90;
    constexpr double restartVoltage = 0.94;
    motor->set("vstall", stallVoltage);
    motor->set("vrst", restartVoltage);
    motor->set("tstall", 0.02);
    motor->set("tv", 0.01);
    motor->set("trst", 0.12);
    motor->set("frst", 1.0);
    motor->set("rstall", 0.6);
    motor->set("xstall", 0.6);

    for (const auto& [time, voltage] : {std::pair{0.05, 0.85},
                                        std::pair{0.14, 1.0},
                                        std::pair{0.21, 0.85},
                                        std::pair{0.27, 1.0}}) {
        auto event = std::make_shared<Event>(time);
        ASSERT_TRUE(event->setTarget(source, "voltage"));
        event->setValue(voltage);
        simulation->add(event);
    }
    ASSERT_EQ(simulation->powerflow(), 0);
    ASSERT_EQ(simulation->dynInitialize(), 0);
    ASSERT_EQ(motor->solverStateNames(), (stringVec{"voltage_measurement"}));
    const auto measuredVoltage = [motor] { return motor->getState(0); };
    ASSERT_EQ(simulation->run(0.04), 0);
    ASSERT_GT(bus->getVoltage(), restartVoltage);
    ASSERT_FALSE(motor->isStalled());

    ASSERT_EQ(simulation->run(0.13), 0);
    ASSERT_LT(bus->getVoltage(), stallVoltage);
    ASSERT_TRUE(motor->isRestartablePartStalled());
    ASSERT_EQ(simulation->run(0.20), 0);
    ASSERT_GT(measuredVoltage(), restartVoltage);
    EXPECT_TRUE(motor->isRestartablePartStalled());
    ASSERT_EQ(simulation->run(0.25), 0);
    ASSERT_LT(measuredVoltage(), stallVoltage);
    EXPECT_TRUE(motor->isRestartablePartStalled());

    // Past the first recovery deadline, but less than a full delay from the second clearance.
    ASSERT_EQ(simulation->run(0.35), 0);
    ASSERT_GT(measuredVoltage(), restartVoltage);
    EXPECT_TRUE(motor->isRestartablePartStalled());
    const double stalledReactivePower = motor->getReactivePower();
    ASSERT_EQ(simulation->run(0.52), 0);
    ASSERT_EQ(simulation->getSimulationTime(), 0.52);
    ASSERT_GT(measuredVoltage(), restartVoltage);
    EXPECT_FALSE(motor->isRestartablePartStalled());
    EXPECT_LT(motor->getReactivePower(), stalledReactivePower);
    EXPECT_GT(composite->getRealPower(), 0.0);
}

TEST(CompositeLoadInteractionTests, SingleCageTppoAndEqualReactanceFormsAgree)
{
    auto zeroTppo = loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_cmpldw_single_cage.dyr"});
    auto equalReactance =
        loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_cmpldw_single_cage_equal_reactance.dyr"});
    auto getMotor = [](griddyn::GridDynSimulation* simulation) {
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 4));
        auto* composite =
            bus ? dynamic_cast<griddyn::loads::CompositeLoad*>(bus->getLoad(0)) : nullptr;
        return composite ? dynamic_cast<griddyn::loads::WECCMotor3*>(composite->component(0)) :
                           nullptr;
    };
    auto* zeroMotor = getMotor(zeroTppo.get());
    auto* equalMotor = getMotor(equalReactance.get());
    ASSERT_NE(zeroMotor, nullptr);
    ASSERT_NE(equalMotor, nullptr);
    ASSERT_EQ(zeroTppo->powerflow(), 0);
    ASSERT_EQ(equalReactance->powerflow(), 0);
    EXPECT_GT(zeroMotor->getRealPower(), 0.0);
    EXPECT_GT(zeroMotor->getReactivePower(), 0.0);
    EXPECT_NEAR(zeroMotor->getRealPower(), equalMotor->getRealPower(), 1e-8);
    EXPECT_NEAR(zeroMotor->getReactivePower(), equalMotor->getReactivePower(), 1e-8);
    EXPECT_NEAR(zeroMotor->rotorSpeed(), equalMotor->rotorSpeed(), 1e-8);
    ASSERT_EQ(zeroTppo->dynInitialize(), 0);
    ASSERT_EQ(equalReactance->dynInitialize(), 0);
    ASSERT_EQ(zeroTppo->run(0.05), 0);
    ASSERT_EQ(equalReactance->run(0.05), 0);
    EXPECT_NEAR(zeroMotor->getRealPower(), equalMotor->getRealPower(), 1e-6);
    EXPECT_NEAR(zeroMotor->getReactivePower(), equalMotor->getReactivePower(), 1e-6);
}

TEST(ControllerInteractionTests, Mnlex2ActivatesAndRemainsBoundedAfterReactiveLimitStep)
{
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(simulation.get(), dynamicTestPath("ieee14.raw"));
    griddyn::loadFile(simulation.get(), dynamicTestPath("ieee14_genrou.dyr"));
    griddyn::loadFile(simulation.get(), dynamicTestPath("ieee14_scrx.dyr"));
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
    ASSERT_NE(generator, nullptr);
    auto* uel = new griddyn::limiters::ExcitationLimiterMNLEX2("step_uel");
    uel->set("q0", 0.0);
    uel->set("radius", 5.0);
    uel->set("km", 1.0);
    uel->set("tm", 0.05);
    uel->set("melmax", 0.05);
    generator->add(uel);
    auto event = std::make_shared<griddyn::Event>(0.1);
    ASSERT_TRUE(event->setTarget(uel, "q0"));
    event->setValue(20.0);
    simulation->add(event);

    ASSERT_EQ(simulation->dynInitialize(), 0);
    EXPECT_NEAR(uel->getOutput(), 0.0, 1e-12);
    EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    EXPECT_EQ(runDerivativeCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    ASSERT_EQ(simulation->run(0.05), 0);
    EXPECT_NEAR(uel->getOutput(), 0.0, 1e-12);

    ASSERT_EQ(simulation->run(0.5), 0);
    EXPECT_NEAR(uel->getOutput(), uel->get("melmax"), 1e-10);
    EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);

    ASSERT_EQ(simulation->run(2.0), 0);
    EXPECT_NEAR(uel->getOutput(), uel->get("melmax"), 1e-10);
    EXPECT_TRUE(std::isfinite(uel->getOutput()));
    const auto finalState = simulation->getState(griddyn::cDaeSolverMode);
    ASSERT_FALSE(finalState.empty());
    for (double stateValue : finalState) {
        EXPECT_TRUE(std::isfinite(stateValue));
    }
}

TEST(ControllerInteractionTests, Oel4cActivatesAfterReactiveLimitDelay)
{
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(simulation.get(), dynamicTestPath("ieee14.raw"));
    griddyn::loadFile(simulation.get(), dynamicTestPath("ieee14_genrou.dyr"));
    griddyn::loadFile(simulation.get(), dynamicTestPath("ieee14_scrx.dyr"));
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
    ASSERT_NE(generator, nullptr);
    auto* oel = new griddyn::limiters::ExcitationLimiterOEL4C("delayed_oel");
    oel->set("qref", 1e6);
    oel->set("tdelay", 0.2);
    oel->set("kp", 0.05);
    oel->set("ki", 0.05);
    oel->set("vmin", -0.05);
    generator->add(oel);
    auto event = std::make_shared<griddyn::Event>(0.1);
    ASSERT_TRUE(event->setTarget(oel, "qref"));
    event->setValue(-1e6);
    simulation->add(event);

    ASSERT_EQ(simulation->dynInitialize(), 0);
    EXPECT_DOUBLE_EQ(oel->get("qref"), 1e6);
    EXPECT_DOUBLE_EQ(oel->getOutput(), 0.0);
    ASSERT_EQ(simulation->run(0.15), 0);
    EXPECT_DOUBLE_EQ(oel->get("qref"), -1e6);
    EXPECT_DOUBLE_EQ(oel->getOutput(), 0.0);
    ASSERT_EQ(simulation->run(0.25), 0);
    EXPECT_DOUBLE_EQ(oel->getOutput(), 0.0);
    ASSERT_EQ(simulation->run(0.5), 0);
    EXPECT_NEAR(oel->getOutput(), 0.05, 1e-10);
    EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    ASSERT_EQ(simulation->run(2.0), 0);
    EXPECT_NEAR(oel->getOutput(), 0.05, 1e-10);
    EXPECT_TRUE(std::isfinite(oel->getOutput()));
    const auto finalState = simulation->getState(griddyn::cDaeSolverMode);
    ASSERT_FALSE(finalState.empty());
    for (double stateValue : finalState) {
        EXPECT_TRUE(std::isfinite(stateValue));
    }
}

TEST(ControllerInteractionTests, GovernorVariantsRespondToGeneratorStep)
{
    for (const auto file : {"ieee14_tg2.dyr",
                            "ieee14_tgov1db.dyr",
                            "ieee14_tgov1n.dyr",
                            "ieee14_tgov1ndb.dyr",
                            "ieee14_hygov4.dyr"}) {
        SCOPED_TRACE(file);
        runGeneratorSetpointStepCase({file}, {{.busId = 1, .role = "governor"}});
    }
}

TEST(ControllerInteractionTests, HygovDbRemainsAtEquilibriumInsideSpeedDeadband)
{
    auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_hygovdb.dyr"});
    ASSERT_EQ(simulation->dynInitialize(), 0);
    const auto initial = simulation->getState();
    ASSERT_EQ(simulation->run(2.0), 0);
    const auto final = simulation->getState();
    ASSERT_EQ(final.size(), initial.size());
    for (std::size_t stateIndex = 0; stateIndex < final.size(); ++stateIndex) {
        EXPECT_TRUE(std::isfinite(final[stateIndex]));
        EXPECT_NEAR(final[stateIndex], initial[stateIndex], 1e-5);
    }
}

TEST(NewControlInteractionTests, CoupledModelsHavePartitionedEquationsAndJacobians)
{
    for (const auto file : {"ieee14_pss2b_esac2a.dyr", "ieee14_pss2b_esac2a.dyd"}) {
        SCOPED_TRACE(file);
        auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {file});
        simulation->set("dynamicsolvermethod", "partitioned");
        simulation->set("defdyndiff", "basicode");
        simulation->set("timestep", 0.001);
        ASSERT_EQ(simulation->dynInitialize(), 0);
        ASSERT_EQ(simulation->run(0.001), 0);
        const auto algMode = simulation->getSolverMode("dynalg");
        const auto diffMode = simulation->getSolverMode("dyndiff");
        for (const auto& mode : {algMode, diffMode}) {
            EXPECT_EQ(runResidualCheck(simulation, mode, false), 0);
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
        }
        EXPECT_EQ(runAlgebraicCheck(simulation, algMode, false), 0);
        EXPECT_EQ(runDerivativeCheck(simulation, diffMode, false), 0);
        ASSERT_EQ(simulation->run(0.05), 0);
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
        ASSERT_NE(bus, nullptr);
        auto* generator = bus->getGen(0);
        ASSERT_NE(generator, nullptr);
        generator->find("exciter")->set("vref", 1.01);
        ASSERT_EQ(simulation->run(0.1), 0);
        EXPECT_EQ(runJacobianCheck(simulation, algMode, false), 0);
        EXPECT_EQ(runJacobianCheck(simulation, diffMode, false), 0);
        for (const auto& mode : {algMode, diffMode}) {
            const auto states = simulation->getState(mode);
            EXPECT_TRUE(std::all_of(states.begin(), states.end(), [](double stateValue) {
                return std::isfinite(stateValue);
            }));
        }
    }
}

TEST(NewControlInteractionTests, CoupledExciterEntersAndReleasesLimitsWithBothSolvers)
{
    for (const bool partitioned : {false, true}) {
        SCOPED_TRACE(partitioned);
        auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_pss2b_esac2a.dyr"});
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
        ASSERT_NE(bus, nullptr);
        auto* exciter =
            dynamic_cast<griddyn::exciters::ExciterESAC2A*>(bus->getGen(0)->find("exciter"));
        ASSERT_NE(exciter, nullptr);
        for (const auto name : {"tr", "tb", "tc", "kc", "kd", "kf", "kh", "se1"}) {
            exciter->set(name, 0.0);
        }
        exciter->set("ta", 0.05);
        exciter->set("te", 0.1);
        exciter->set("kb", 1.0);
        if (partitioned) {
            simulation->set("dynamicsolvermethod", "partitioned");
            simulation->set("timestep", 0.001);
        }
        ASSERT_EQ(simulation->dynInitialize(), 0);
        const auto initial = exciter->getStates();
        const double regulatorLimit = initial[1] + 1.0;
        const double fieldLimit = initial[2] + 0.05;
        exciter->set("vamax", regulatorLimit);
        exciter->set("vfemax", fieldLimit);
        exciter->set("vref", 1.5);
        ASSERT_EQ(simulation->run(0.4), 0);
        EXPECT_NEAR(exciter->getStates()[1], regulatorLimit, 1e-4);
        EXPECT_NEAR(exciter->getStates()[2], fieldLimit, 1e-4);
        exciter->set("vref", 1.0);
        ASSERT_EQ(simulation->run(0.8), 0);
        EXPECT_LT(exciter->getStates()[1], regulatorLimit - 0.01);
        EXPECT_LT(exciter->getStates()[2], fieldLimit - 0.01);
        const auto modes = partitioned ?
            std::vector<griddyn::SolverMode>{simulation->getSolverMode("dynalg"),
                                             simulation->getSolverMode("dyndiff")} :
            std::vector<griddyn::SolverMode>{griddyn::cDaeSolverMode};
        for (const auto& mode : modes) {
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
        }
    }
}

TEST(NewControlInteractionTests, CoupledModelsRespondToSetpointSteps)
{
    for (const auto file : {"ieee14_pss2b_esac2a.dyr", "ieee14_pss2b_esac2a.dyd"}) {
        SCOPED_TRACE(file);
        runGeneratorSetpointStepCase({file},
                                     {{.busId = 2, .role = "exciter"}, {.busId = 2, .role = "pss"}},
                                     0.8,
                                     "ieee14_genrou.dyr",
                                     2);
    }
}

TEST(Stab2aInteractionTests, UsesTerminalPowerOnMachineBaseWithStatorLosses)
{
    auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_stab2a.dyr"});
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
    ASSERT_NE(bus, nullptr);
    auto* generator = bus->getGen(0);
    auto* machine = dynamic_cast<griddyn::GenModel*>(generator->find("genmodel"));
    auto* stabilizer =
        dynamic_cast<griddyn::stabilizers::StabilizerStab2a*>(generator->find("pss"));
    ASSERT_NE(machine, nullptr);
    ASSERT_NE(stabilizer, nullptr);
    machine->set("r", 0.02);
    generator->set("mbase", 150.0);
    ASSERT_EQ(simulation->dynInitialize(), 0);
    const auto state = simulation->getState(griddyn::cDaeSolverMode);
    const griddyn::StateData data(0.0, state.data(), nullptr, 9012);
    const auto signals =
        machine->getMachineControllerSignals({bus->getVoltage(), bus->getAngle(), 0.0, 0.0},
                                             data,
                                             griddyn::cDaeSolverMode);
    const auto power =
        signals[static_cast<index_t>(griddyn::MachineControllerSignal::ELECTRICAL_POWER)];
    const auto torque =
        signals[static_cast<index_t>(griddyn::MachineControllerSignal::ELECTRICAL_TORQUE)];
    EXPECT_GT(std::abs(torque - power), 1e-5);
    EXPECT_NEAR(stabilizer->getStates()[1], power, 1e-10);
    EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
}

TEST(Stab2aInteractionTests, AllBypassCombinationsRunWithDaeAndPartitionedSolvers)
{
    for (const bool partitioned : {false, true}) {
        for (unsigned int bypasses = 0; bypasses < 8; ++bypasses) {
            SCOPED_TRACE(testing::Message() << partitioned << " bypasses=" << bypasses);
            auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_stab2a.dyr"});
            auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
            ASSERT_NE(bus, nullptr);
            auto* generator = bus->getGen(0);
            auto* stabilizer =
                dynamic_cast<griddyn::stabilizers::StabilizerStab2a*>(generator->find("pss"));
            ASSERT_NE(stabilizer, nullptr);
            const std::array<std::string_view, 3> names{"t2", "t3", "t5"};
            for (unsigned int parameterIndex = 0; parameterIndex < names.size(); ++parameterIndex) {
                if ((bypasses & (1U << parameterIndex)) != 0) {
                    stabilizer->set(names[parameterIndex], 0.0);
                }
            }
            if (partitioned) {
                simulation->set("dynamicsolvermethod", "partitioned");
                simulation->set("defdyndiff", "basicode");
                simulation->set("timestep", 0.001);
            }
            ASSERT_EQ(simulation->dynInitialize(), 0);
            ASSERT_EQ(simulation->run(0.001), 0);
            const std::vector<griddyn::SolverMode> modes = partitioned ?
                std::vector<griddyn::SolverMode>{simulation->getSolverMode("dynalg"),
                                                 simulation->getSolverMode("dyndiff")} :
                std::vector<griddyn::SolverMode>{griddyn::cDaeSolverMode};
            for (const auto& mode : modes) {
                EXPECT_EQ(runResidualCheck(simulation, mode, false), 0);
                EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
            }
            if (partitioned) {
                EXPECT_EQ(runAlgebraicCheck(simulation, modes[0], false), 0);
                EXPECT_EQ(runDerivativeCheck(simulation, modes[1], false), 0);
            }
            auto* exciter = dynamic_cast<griddyn::Exciter*>(generator->find("exciter"));
            ASSERT_NE(exciter, nullptr);
            const double initialField = exciter->getOutput();
            exciter->set("vref", 1.01);
            ASSERT_EQ(simulation->run(0.2), 0);
            EXPECT_GT(std::abs(exciter->getOutput() - initialField), 1e-5);
            if ((bypasses & 1U) == 0) {
                EXPECT_GT(std::abs(stabilizer->getOutput()), 1e-9);
            } else {
                EXPECT_NEAR(stabilizer->getOutput(), 0.0, 1e-10);
            }
            for (const auto& mode : modes) {
                EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
                for (const double value : simulation->getState(mode)) {
                    EXPECT_TRUE(std::isfinite(value));
                }
            }
        }
    }
}

TEST(NewControlInteractionTests, PssUsesTerminalPowerWithStatorLosses)
{
    auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_pss2b_esac2a.dyr"});
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
    ASSERT_NE(bus, nullptr);
    auto* generator = bus->getGen(0);
    auto* machine = dynamic_cast<griddyn::GenModel*>(generator->find("genmodel"));
    auto* pss = dynamic_cast<griddyn::Stabilizer*>(generator->find("pss"));
    ASSERT_NE(machine, nullptr);
    ASSERT_NE(pss, nullptr);
    machine->set("r", 0.02);
    ASSERT_EQ(simulation->dynInitialize(), 0);
    const auto state = simulation->getState(griddyn::cDaeSolverMode);
    const griddyn::StateData data(0.0, state.data(), nullptr, 9011);
    const auto signals =
        machine->getMachineControllerSignals({bus->getVoltage(), bus->getAngle(), 0.0, 0.0},
                                             data,
                                             griddyn::cDaeSolverMode);
    const auto power =
        signals[static_cast<index_t>(griddyn::MachineControllerSignal::ELECTRICAL_POWER)];
    const auto torque =
        signals[static_cast<index_t>(griddyn::MachineControllerSignal::ELECTRICAL_TORQUE)];
    EXPECT_GT(std::abs(torque - power), 1e-5);
    const auto names = pss->solverStateNames();
    const auto washout = std::find(names.begin(), names.end(), "w2a");
    ASSERT_NE(washout, names.end());
    EXPECT_NEAR(pss->getStates()[std::distance(names.begin(), washout)], power, 1e-10);
    EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
}

TEST(NewControlInteractionTests, OpenipslBypassParametersHaveDaeAndPartitionedEquations)
{
    for (const bool partitioned : {false, true}) {
        auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_pss2b_esac2a.dyr"});
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
        ASSERT_NE(bus, nullptr);
        auto* pss = bus->getGen(0)->find("pss");
        auto* exciter = bus->getGen(0)->find("exciter");
        for (const auto name : {"m", "n", "t6", "t8", "t9", "tw4", "t10", "t11"}) {
            pss->set(name, 0.0);
        }
        for (const auto name : {"tr", "tb", "tc"}) {
            exciter->set(name, 0.0);
        }
        if (partitioned) {
            simulation->set("dynamicsolvermethod", "partitioned");
            simulation->set("defdyndiff", "basicode");
            simulation->set("timestep", 0.001);
        }
        ASSERT_EQ(simulation->dynInitialize(), 0);
        ASSERT_EQ(simulation->run(0.001), 0);
        const auto modes = partitioned ?
            std::vector<griddyn::SolverMode>{simulation->getSolverMode("dynalg"),
                                             simulation->getSolverMode("dyndiff")} :
            std::vector<griddyn::SolverMode>{griddyn::cDaeSolverMode};
        for (const auto& mode : modes) {
            EXPECT_EQ(runResidualCheck(simulation, mode, false), 0);
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
        }
        ASSERT_EQ(simulation->run(0.05), 0);
    }
}

TEST(Esst2aInteractionTests, CompoundSourceAndBypassesHavePartitionedEquationsWithPss2b)
{
    for (const auto file : {"ieee14_esst2a.dyr", "ieee14_esst2a.dyd"}) {
        for (const bool bypass : {false, true}) {
            SCOPED_TRACE(std::string(file) + (bypass ? " bypass" : " compound"));
            auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {file});
            auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
            ASSERT_NE(bus, nullptr);
            auto* generator = bus->getGen(0);
            auto* exciter = generator->find("exciter");
            auto* pss = new griddyn::stabilizers::StabilizerPss2b();
            // OpenIPSL PSS2B SMIB bypass parameters avoid very fast default lags.
            for (const auto name : {"m", "n", "t6", "tw4", "t10", "t11"}) {
                pss->set(name, 0.0);
            }
            generator->add(pss);
            auto* oel = new griddyn::ExcitationLimiter("esst2a_oel");
            oel->set("threshold", 0.0);
            oel->set("gain", 0.002);
            generator->add(oel);
            if (bypass) {
                for (const auto name : {"tr", "ta", "kp", "ki"}) {
                    exciter->set(name, 0.0);
                }
            }
            simulation->set("dynamicsolvermethod", "partitioned");
            simulation->set("defdyndiff", "basicode");
            simulation->set("timestep", 0.001);
            ASSERT_EQ(simulation->dynInitialize(), 0);
            EXPECT_GT(oel->getOutput(), 0.0);
            ASSERT_EQ(simulation->run(0.001), 0);
            const auto algMode = simulation->getSolverMode("dynalg");
            const auto diffMode = simulation->getSolverMode("dyndiff");
            for (const auto& mode : {algMode, diffMode}) {
                EXPECT_EQ(runResidualCheck(simulation, mode, false), 0);
                EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
            }
            EXPECT_EQ(runAlgebraicCheck(simulation, algMode, false), 0);
            EXPECT_EQ(runDerivativeCheck(simulation, diffMode, false), 0);
            ASSERT_EQ(simulation->run(0.05), 0);
            exciter->set("vref", 1.01);
            ASSERT_EQ(simulation->run(0.1), 0);
            for (const auto& mode : {algMode, diffMode}) {
                EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
                const auto state = simulation->getState(mode);
                EXPECT_TRUE(std::all_of(state.begin(), state.end(), [](double stateValue) {
                    return std::isfinite(stateValue);
                }));
            }
        }
    }
}

TEST(Esst2aInteractionTests, RegulatorAndFieldLimitsEnterAndReleaseWithBothSolvers)
{
    for (const bool partitioned : {false, true}) {
        SCOPED_TRACE(partitioned);
        auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_esst2a.dyr"});
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
        ASSERT_NE(bus, nullptr);
        auto* exciter =
            dynamic_cast<griddyn::exciters::ExciterESST2A*>(bus->getGen(0)->find("exciter"));
        ASSERT_NE(exciter, nullptr);
        for (const auto name : {"kp", "ki", "kf"}) {
            exciter->set(name, 0.0);
        }
        exciter->set("ke", 1.0);
        exciter->set("ta", 0.05);
        exciter->set("te", 0.1);
        if (partitioned) {
            simulation->set("dynamicsolvermethod", "partitioned");
            simulation->set("timestep", 0.001);
        }
        ASSERT_EQ(simulation->dynInitialize(), 0);
        const auto initial = exciter->getStates();
        const double regulatorLimit = initial[2] + 1.0;
        const double fieldLimit = initial[4] + 0.05;
        exciter->set("vrmax", regulatorLimit);
        exciter->set("efdmax", fieldLimit);
        exciter->set("vref", 1.5);
        ASSERT_EQ(simulation->run(0.4), 0);
        EXPECT_NEAR(exciter->getStates()[2], regulatorLimit, 1e-4);
        EXPECT_NEAR(exciter->getStates()[4], fieldLimit, 1e-4);
        exciter->set("vref", 1.0);
        ASSERT_EQ(simulation->run(0.8), 0);
        EXPECT_LT(exciter->getStates()[2], regulatorLimit - 0.01);
        EXPECT_LT(exciter->getStates()[4], fieldLimit - 0.01);
        const auto modes = partitioned ?
            std::vector<griddyn::SolverMode>{simulation->getSolverMode("dynalg"),
                                             simulation->getSolverMode("dyndiff")} :
            std::vector<griddyn::SolverMode>{griddyn::cDaeSolverMode};
        for (const auto& mode : modes) {
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
        }
    }
}

TEST(ControllerInteractionTests, Tgov1RespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase({"ieee14_tgov1.dyr"}, {{.busId = 1, .role = "governor"}});
}

TEST(ControllerInteractionTests, IeeeG1RespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase({"ieee14_ieeeg1.dyr"}, {{.busId = 2, .role = "governor"}});
}

TEST(ControllerInteractionTests, ConventionalGovernorsRespondToGeneratorSetpointStep)
{
    struct GovernorStepCase {
        std::string_view record;
        index_t busId;
    };
    constexpr std::array<GovernorStepCase, 3> cases{{
        {.record = "ieee14_gast.dyr", .busId = 1},
        {.record = "ieee14_ggov1.dyr", .busId = 2},
        {.record = "ieee14_ieesgo.dyr", .busId = 1},
    }};

    for (const auto& testCase : cases) {
        SCOPED_TRACE(testCase.record);
        runGeneratorSetpointStepCase({testCase.record},
                                     {{.busId = testCase.busId, .role = "governor"}},
                                     0.8,
                                     "ieee14_genrou.dyr",
                                     testCase.busId);
    }
}

TEST(ControllerInteractionTests, Esst3aRespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase({"ieee14_esst3a.dyr"}, {{.busId = 1, .role = "exciter"}});
}

TEST(ControllerInteractionTests, Exst1RespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase({"ieee14_exst1.dyr"}, {{.busId = 2, .role = "exciter"}});
}

TEST(ControllerInteractionTests, ExacExcitersRespondToGeneratorSetpointStep)
{
    for (const auto record :
         {"ieee14_exac1.dyr", "ieee14_exac2.dyr", "ieee14_exac4.dyr", "ieee14_esac1a_genrou.dyr"}) {
        runGeneratorSetpointStepCase({record}, {{.busId = 2, .role = "exciter"}});
    }
}

TEST(ControllerInteractionTests, ScrxRespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase({"ieee14_scrx.dyr"}, {{.busId = 1, .role = "exciter"}});
}

TEST(ControllerInteractionTests, Esac6aRespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase({"ieee14_esac6a.dyr"}, {{.busId = 2, .role = "exciter"}});
}

TEST(ControllerInteractionTests, Esac5aRespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase({"ieee14_esac5a.dyr"}, {{.busId = 1, .role = "exciter"}});
}

TEST(ControllerInteractionTests, RecentExcitersRespondToGeneratorSetpointStep)
{
    for (const auto record :
         {"ieee14_esst2a.dyr", "ieee14_ieeet3.dyr", "ieee14_ac7b.dyr", "ieee14_ac8b.dyr"}) {
        SCOPED_TRACE(record);
        runGeneratorSetpointStepCase({record}, {{.busId = 1, .role = "exciter"}});
    }
}

TEST(ControllerInteractionTests, GensaeEsst1aRespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase(
        {"ieee14_gensae_esst1a.dyr"},
        {{.busId = 1, .role = "genmodel", .signal = ObservedSignal::MACHINE_FREQUENCY}},
        0.8,
        "");
}

TEST(ControllerInteractionTests, GenroeIeeex1RespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase(
        {"ieee14_genroe_ieeex1.dyr"},
        {{.busId = 1, .role = "genmodel", .signal = ObservedSignal::MACHINE_FREQUENCY}},
        0.8,
        "",
        1);
}

TEST(ControllerInteractionTests, GovernorAndRecentExciterPlantsRespondToGeneratorSetpointStep)
{
    for (const auto& records :
         {std::vector<std::string_view>{"ieee14_tgov1.dyr", "ieee14_esst2a.dyr"},
          std::vector<std::string_view>{"ieee14_gast.dyr", "ieee14_ieeet3.dyr"},
          std::vector<std::string_view>{"ieee14_ieesgo.dyr", "ieee14_ac7b.dyr"},
          std::vector<std::string_view>{"ieee14_tgov1.dyr", "ieee14_ac8b.dyr"}}) {
        SCOPED_TRACE(testing::Message() << records[0] << " + " << records[1]);
        runGeneratorSetpointStepCase(records,
                                     {{.busId = 1, .role = "governor"},
                                      {.busId = 1, .role = "exciter"}});
    }
}

TEST(ControllerInteractionTests, GensalHygovEsst4bPlantInitializesAndRuns)
{
    auto simulation =
        loadDynamicTestCase("ieee14_gensal.dyr", {"ieee14_hygov.dyr", "ieee14_esst4b.dyr"});

    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* generator = bus->getGen(0);
    ASSERT_NE(generator, nullptr);
    ASSERT_NE(dynamic_cast<griddyn::genmodels::GenModelGENSAL*>(generator->find("genmodel")),
              nullptr);
    ASSERT_NE(dynamic_cast<griddyn::governors::GovernorHygov*>(generator->find("governor")),
              nullptr);
    ASSERT_NE(dynamic_cast<griddyn::exciters::ExciterESST4B*>(generator->find("exciter")), nullptr);

    ASSERT_EQ(simulation->dynInitialize(), 0);
    const auto initialState = simulation->getState();
    EXPECT_FALSE(initialState.empty());
    EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    ASSERT_EQ(simulation->run(2.0), 0);
    EXPECT_EQ(simulation->getSimulationTime(), 2.0);
    const auto finalState = simulation->getState();
    ASSERT_EQ(finalState.size(), initialState.size());
    for (const auto state : finalState) {
        EXPECT_TRUE(std::isfinite(state));
    }
    EXPECT_FALSE(finalState.empty());
}

TEST(ControllerInteractionTests, St2cutRespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase({"ieee14_esst3a.dyr", "ieee14_exst1.dyr", "ieee14_st2cut.dyr"},
                                 {{.busId = 1, .role = "pss"},
                                  {.busId = 2, .role = "pss"},
                                  {.busId = 1, .role = "exciter"},
                                  {.busId = 2, .role = "exciter"}});
}

TEST(ControllerInteractionTests, IeeestRespondsToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase({"ieee14_esst3a.dyr", "ieee14_exst1.dyr", "ieee14_ieeest.dyr"},
                                 {{.busId = 3, .role = "pss"},
                                  {.busId = 1, .role = "exciter"},
                                  {.busId = 2, .role = "exciter"}});
}

TEST(ControllerInteractionTests, CombinedControllersRespondToGeneratorSetpointStep)
{
    runGeneratorSetpointStepCase(
        {"ieee14_tgov1.dyr", "ieee14_ieeeg1.dyr", "ieee14_esst3a.dyr", "ieee14_exst1.dyr"},
        {{.busId = 1, .role = "governor"},
         {.busId = 2, .role = "governor"},
         {.busId = 1, .role = "exciter"},
         {.busId = 2, .role = "exciter"}});
}

TEST(ControllerInteractionTests, CombinedControllersRemainStableWithElevatedGeneratorSetpoint)
{
    runGeneratorSetpointStepCase(
        {"ieee14_tgov1.dyr", "ieee14_ieeeg1.dyr", "ieee14_esst3a.dyr", "ieee14_exst1.dyr"},
        {{.busId = 1, .role = "governor"},
         {.busId = 2, .role = "governor"},
         {.busId = 1, .role = "exciter"},
         {.busId = 2, .role = "exciter"}},
        0.9);
}

TEST(ControllerInteractionTests, ExciterControllersRemainStableWithElevatedGeneratorSetpoint)
{
    runGeneratorSetpointStepCase({"ieee14_esst3a.dyr", "ieee14_exst1.dyr"},
                                 {{.busId = 1, .role = "exciter"}, {.busId = 2, .role = "exciter"}},
                                 0.9);
}

TEST(Shaft5IntegrationTests, DaeAndPartitionedAgreeAfterGovernorSetpointStep)
{
    std::vector<std::vector<double>> daeSamples;
    for (const bool partitioned : {false, true}) {
        SCOPED_TRACE(partitioned);
        auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {});
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
        ASSERT_NE(bus, nullptr);
        auto* generator = bus->getGen(0);
        generator->add(new griddyn::governors::GovernorTgov1());
        griddyn::loadFile(generator, dynamicTestPath("ieee14_shaft5.xml"));
        auto* shaft = dynamic_cast<griddyn::Shaft5*>(generator->find("shaft"));
        ASSERT_NE(shaft, nullptr);

        if (partitioned) {
            simulation->set("dynamicsolvermethod", "partitioned");
            simulation->set("timestep", 0.001);
        }
        simulation->set("tolerance", 1e-9);
        ASSERT_EQ(simulation->dynInitialize(), 0);
        auto step = std::make_shared<griddyn::Event>(0.1);
        ASSERT_TRUE(step->setTarget(generator, "pset"));
        step->setValue(generator->get("pset") + 0.05);
        simulation->add(step);

        const auto modes = partitioned ?
            std::vector{simulation->getSolverMode("dynalg"), simulation->getSolverMode("dyndiff")} :
            std::vector{griddyn::cDaeSolverMode};
        for (const auto& mode : modes) {
            EXPECT_EQ(runJacobianCheck(simulation, mode, 5e-5, false), 0);
        }
        std::size_t sampleIndex = 0;
        double maximumSlip = 0.0;
        for (const double time : {0.11, 0.13, 0.17, 0.25, 0.5}) {
            SCOPED_TRACE(time);
            ASSERT_EQ(simulation->run(time), 0);
            auto states = shaft->getStates();
            const auto rotorSpeed =
                generator->getFreq(griddyn::emptyStateData, griddyn::cLocalSolverMode);
            maximumSlip = std::max(maximumSlip, std::abs(states[1] - rotorSpeed));
            states.push_back(
                generator->getAngle(griddyn::emptyStateData, griddyn::cLocalSolverMode));
            states.push_back(rotorSpeed);
            if (partitioned) {
                for (std::size_t index = 0; index < states.size(); ++index) {
                    EXPECT_NEAR(states[index],
                                daeSamples[sampleIndex][index],
                                index % 2 == 0 ? 2e-4 : 1e-5)
                        << index;
                }
            } else {
                daeSamples.push_back(states);
            }
            ++sampleIndex;
        }
        EXPECT_GT(maximumSlip, 1e-5);
    }
}

TEST(ControllerInteractionTests, MissingTargetControllerCannotBeMaskedByAnotherMachine)
{
    // Bus 1 has a real TGOV1; bus 2 has no governor. The former all-controller
    // maximum could pass without checking the required connection on bus 2.
    EXPECT_FATAL_FAILURE(runGeneratorSetpointStepCase({"ieee14_tgov1.dyr"},
                                                      {{.busId = 2, .role = "governor"}}),
                         "Required governor on bus 2");
}

TEST(Esst2aInteractionTests, ImportedVariantsRespondToGeneratorSetpointStep)
{
    for (const auto file : {"ieee14_esst2a.dyr", "ieee14_esst2a.dyd"}) {
        SCOPED_TRACE(file);
        runGeneratorSetpointStepCase({file}, {{.busId = 1, .role = "exciter"}});
    }
}

TEST(ControllerInteractionTests, HydroGovernorsCoupleToMachineAndSurviveCommandStep)
{
    auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_hydro.dyr"});
    auto* bus2 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
    auto* bus3 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 3));
    ASSERT_NE(bus2, nullptr);
    ASSERT_NE(bus3, nullptr);
    auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus2->getGen(0));
    ASSERT_NE(generator, nullptr);
    auto* ieeeG3 = dynamic_cast<griddyn::governors::GovernorIeeeG3*>(generator->find("governor"));
    auto* pid =
        dynamic_cast<griddyn::governors::GovernorWpidHy*>(bus3->getGen(0)->find("governor"));
    ASSERT_NE(ieeeG3, nullptr);
    ASSERT_NE(pid, nullptr);
    auto event = std::make_shared<griddyn::Event>(0.1);
    ASSERT_TRUE(event->setTarget(generator, "pset"));
    event->setValue(0.45);
    simulation->add(event);
    ASSERT_EQ(simulation->dynInitialize(), 0);
    EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    for (const auto& mode :
         {griddyn::cDaeSolverMode, griddyn::cDynDiffSolverMode, griddyn::cDynAlgSolverMode}) {
        EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
    }
    const auto initial = ieeeG3->getStates();
    ASSERT_GE(initial.size(), 2U);
    const double initialPower = ieeeG3->getOutput();
    ASSERT_EQ(simulation->run(1.0), 0);
    ASSERT_EQ(ieeeG3->getStates().size(), initial.size());
    EXPECT_GT(std::abs(ieeeG3->getStates()[1] - initial[1]), 1e-6);
    EXPECT_GT(std::abs(ieeeG3->getOutput() - initialPower), 1e-6);
    EXPECT_FALSE(event->isArmed());
    EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    for (double value : simulation->getState(griddyn::cDaeSolverMode)) {
        EXPECT_TRUE(std::isfinite(value));
    }
}

TEST(ControllerInteractionTests, Mnlex2DyrActsThroughCorpusExciterRoutes)
{
    for (const auto* name : {"exst1", "exac1", "esst1a"}) {
        SCOPED_TRACE(name);
        auto simulation = loadDynamicTestCase("ieee14_genrou.dyr", {"ieee14_mnlex2.dyr"});
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
        ASSERT_NE(bus, nullptr);
        auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
        ASSERT_NE(generator, nullptr);
        griddyn::Exciter* exciter = nullptr;
        if (std::string_view{name} == "exst1") {
            exciter = new griddyn::exciters::ExciterEXST1();
        } else if (std::string_view{name} == "exac1") {
            exciter = new griddyn::exciters::ExciterEXAC1();
        } else {
            exciter = new griddyn::exciters::ExciterESST1A();
        }
        generator->add(exciter);
        auto* uel =
            dynamic_cast<griddyn::limiters::ExcitationLimiterMNLEX2*>(generator->find("uel"));
        ASSERT_NE(uel, nullptr);
        auto event = std::make_shared<griddyn::Event>(0.1);
        ASSERT_TRUE(event->setTarget(uel, "q0"));
        event->setValue(20.0);
        simulation->add(event);
        ASSERT_EQ(simulation->dynInitialize(), 0);
        EXPECT_NEAR(uel->getOutput(), 0.0, 1e-12);
        EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        for (const auto& mode :
             {griddyn::cDaeSolverMode, griddyn::cDynDiffSolverMode, griddyn::cDynAlgSolverMode}) {
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
        }
        const double initialField = exciter->getOutput();
        ASSERT_EQ(simulation->run(0.5), 0);
        EXPECT_NEAR(uel->getOutput(), uel->get("melmax"), 1e-8);
        EXPECT_GT(exciter->getOutput(), initialField);
        EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    }
}

TEST(ControllerInteractionTests, GensaeEsst1aRespondsToVoltageReferenceStep)
{
    runControllerStepCase({"ieee14_gensae_esst1a.dyr"},
                          {{.busId = 1, .role = "exciter"}},
                          0.005,
                          "",
                          1,
                          1e-6,
                          StepInput::EXCITER_REFERENCE);
}

TEST(ControllerInteractionTests, GenroeIeeex1RespondsToVoltageReferenceStep)
{
    runControllerStepCase({"ieee14_genroe_ieeex1.dyr"},
                          {{.busId = 1, .role = "exciter"}},
                          0.005,
                          "",
                          1,
                          1e-6,
                          StepInput::EXCITER_REFERENCE);
}
