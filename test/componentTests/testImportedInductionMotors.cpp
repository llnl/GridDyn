/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ObjectFactory.hpp"
#include "griddyn/loads/ImportedInductionMotor.h"
#include "griddyn/primary/AcBus.h"
#include "utilities/MatrixDataSparse.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <vector>
using namespace griddyn;  // NOLINT
namespace {
void initializeMotor(loads::ImportedInductionMotor& motor)
{
    motor.pFlowInitializeA(0.0, 0);
    motor.dynInitializeA(0.0, 0);
    IOdata fields;
    motor.dynInitializeB({1.0, 0.0, 1.0}, {}, fields);
    motor.loadStateSizes(cDaeSolverMode);
    motor.setOffset(0, cDaeSolverMode);
    motor.setOffset(0, cLocalSolverMode);
    motor.setRootOffset(0, cDaeSolverMode);
    motor.setRootOffset(0, cLocalSolverMode);
}
void motorJacobian(loads::ImportedInductionMotor& motor)
{
    auto state = motor.getStates();
    for (std::size_t index = 0; index < state.size() - 2; ++index) {
        state[index] += .001;
    }
    const IOdata inputs{.97, .13, 1.0};
    IOlocs locations{static_cast<index_t>(state.size()),
                     static_cast<index_t>(state.size() + 1),
                     static_cast<index_t>(state.size() + 2)};
    std::vector<double> rates(state.size());
    StateData data(0.0, state.data(), rates.data());
    data.cj = 1.3;
    MatrixDataSparse<double> matrix;
    motor.jacobianElements(inputs, data, matrix, locations, cDaeSolverMode);
    matrix.compact();
    const double step = 1e-6;
    for (std::size_t column = 0; column < state.size() + inputs.size(); ++column) {
        auto plus = state;
        auto minus = state;
        auto plusRates = rates;
        auto minusRates = rates;
        auto plusInputs = inputs;
        auto minusInputs = inputs;
        if (column < state.size()) {
            plus[column] += step;
            minus[column] -= step;
            if (column >= 2) {
                plusRates[column] += data.cj * step;
                minusRates[column] -= data.cj * step;
            }
        } else {
            plusInputs[column - state.size()] += step;
            minusInputs[column - state.size()] -= step;
        }
        std::vector<double> positive(state.size());
        std::vector<double> negative(state.size());
        motor.residual(plusInputs,
                       StateData(0.0, plus.data(), plusRates.data()),
                       positive.data(),
                       cDaeSolverMode);
        motor.residual(minusInputs,
                       StateData(0.0, minus.data(), minusRates.data()),
                       negative.data(),
                       cDaeSolverMode);
        for (std::size_t row = 0; row < state.size(); ++row) {
            EXPECT_NEAR(matrix.at(static_cast<index_t>(row), static_cast<index_t>(column)),
                        (positive[row] - negative[row]) / (2 * step),
                        2e-4)
                << row << ',' << column;
        }
    }
}
}  // namespace
TEST(ImportedInductionMotorTests,
     TransientAndSubtransientEquilibriaPreserveDemandAndHaveAnalyticJacobians)
{
    for (bool subtransient : {false, true}) {
        auto bus = std::make_unique<AcBus>("motor_bus");
        bus->set("v", 1.0);
        loads::ImportedInductionMotor* motor = subtransient ?
            static_cast<loads::ImportedInductionMotor*>(new loads::MotorLoadCIMTR2()) :
            static_cast<loads::ImportedInductionMotor*>(new loads::MotorLoadMOTOR1());
        bus->add(motor);
        motor->set("base", 100.0, units::MW);
        motor->set("p", 50.0, units::MW);
        motor->set("se1", .05);
        motor->set("se2", .3);
        motor->set("rs", .005);
        initializeMotor(*motor);
        EXPECT_NEAR(motor->getRealPower(), .5, 1e-9);
        EXPECT_GT(motor->getReactivePower(), 0.0);
        EXPECT_EQ(motor->getStates().size(), subtransient ? 9U : 7U);
        std::vector<double> rates(motor->getStates().size());
        motor->derivative({1.0, 0.0, 1.0}, emptyStateData, rates.data(), cLocalSolverMode);
        for (double rate : rates) {
            EXPECT_NEAR(rate, 0.0, 1e-8);
        }
        motorJacobian(*motor);
        std::unique_ptr<CoreObject> cloned(motor->clone());
        EXPECT_DOUBLE_EQ(cloned->get("tp"), motor->get("tp"));
    }
}
TEST(ImportedInductionMotorTests, VoltageAndFrequencyProtectionUseIndependentResettableTimers)
{
    auto bus = std::make_unique<AcBus>("motor_bus");
    bus->set("v", 1.0);
    auto* motor = new loads::MotorLoadMOTOR1();
    bus->add(motor);
    motor->set("base", 100.0, units::MW);
    motor->set("p", 50.0, units::MW);
    motor->set("vt", .8);
    motor->set("tv", .05);
    motor->set("ft", .5);
    motor->set("tf", .05);
    initializeMotor(*motor);
    motor->timestep(.03, {.7, 0.0, 1.0}, cLocalSolverMode);
    EXPECT_FALSE(motor->getFlag("tripped"));
    motor->timestep(.04, {1.0, 0.0, 1.0}, cLocalSolverMode);
    motor->timestep(.07, {.7, 0.0, 1.0}, cLocalSolverMode);
    EXPECT_FALSE(motor->getFlag("tripped"));
    motor->timestep(.10, {.7, 0.0, 1.0}, cLocalSolverMode);
    EXPECT_TRUE(motor->getFlag("tripped"));
    EXPECT_DOUBLE_EQ(motor->getRealPower(), 0.0);
    EXPECT_DOUBLE_EQ(motor->getReactivePower(), 0.0);
    initializeMotor(*motor);
    motor->timestep(.03, {1.0, 0.0, 1.02}, cLocalSolverMode);
    EXPECT_FALSE(motor->getFlag("tripped"));
    motor->timestep(.06, {1.0, 0.0, 1.02}, cLocalSolverMode);
    EXPECT_TRUE(motor->getFlag("tripped"));
}
TEST(ImportedInductionMotorTests, Cim5blUsesTypeBCircuitAndMachineBase)
{
    auto bus = std::make_unique<AcBus>("motor_bus");
    bus->set("v", 1.0);
    auto* motor = new loads::MotorLoadCIM5BL();
    bus->add(motor);
    for (const auto& [name, value] : std::vector<std::pair<std::string, double>>{{"it", 2},
                                                                                 {"ra", .019},
                                                                                 {"xa", .0744},
                                                                                 {"xm", 4.96},
                                                                                 {"r1", .041},
                                                                                 {"x1", .0702},
                                                                                 {"r2", .011},
                                                                                 {"x2", .0403},
                                                                                 {"e1", 1},
                                                                                 {"se1", .06},
                                                                                 {"e2", 1.2},
                                                                                 {"se2", .6},
                                                                                 {"pmult", 1.2},
                                                                                 {"h", .48},
                                                                                 {"vi", 0},
                                                                                 {"ti", 0},
                                                                                 {"tb", 0},
                                                                                 {"d", 1},
                                                                                 {"tnom", 0}}) {
        motor->set(name, value);
    }
    motor->set("base", 4.85, units::MW);
    motor->set("p", 3.8, units::MW);
    initializeMotor(*motor);
    EXPECT_NEAR(motor->getRealPower(), .038, 1e-10);
    EXPECT_EQ(motor->getStates().size(), 9U);
    EXPECT_NEAR(motor->get("xp"),
                .0744 + ((4.96 * (.0702 + .0403)) / (.0702 + .0403 + 4.96)),
                1e-12);
    motorJacobian(*motor);
}
TEST(ImportedInductionMotorTests, RejectsInvalidCircuitAndSupportsExactTransientReduction)
{
    loads::MotorLoadCIMTR2 motor;
    motor.set("base", 100.0, units::MW);
    motor.set("p", .5);
    motor.set("tp", 0.0);
    EXPECT_THROW(motor.validateParameters(), InvalidParameterValue);
    motor.set("tp", .3);
    motor.set("tpp", 0.0);
    EXPECT_NO_THROW(motor.validateParameters());
    EXPECT_EQ(motor.localStateSizes(cDaeSolverMode).diffSize, 5U);
}
TEST(ImportedInductionMotorTests, NativeFactoriesAndStateDescriptionsFollowTheActiveLayout)
{
    std::unique_ptr<CoreObject> legacy(
        CoreObjectFactory::instance()->createObject("load", "motor1"));
    ASSERT_NE(legacy, nullptr);
    EXPECT_EQ(dynamic_cast<loads::ImportedInductionMotor*>(legacy.get()), nullptr);
    for (const std::string type : {"motor1_pslf", "cimtr2", "cim5bl"}) {
        auto bus = std::make_unique<AcBus>("motor_bus");
        bus->set("v", 1.0);
        auto* motor = dynamic_cast<loads::ImportedInductionMotor*>(
            CoreObjectFactory::instance()->createObject("load", type));
        ASSERT_NE(motor, nullptr);
        bus->add(motor);
        motor->set("base", 100.0, units::MW);
        motor->set("p", 50.0, units::MW);
        initializeMotor(*motor);
        motor->loadStateSizes(cPflowSolverMode);
        motor->setOffset(0, cPflowSolverMode);
        stringVec dynamicNames;
        stringVec powerflowNames;
        motor->getStateName(dynamicNames, cDaeSolverMode);
        motor->getStateName(powerflowNames, cPflowSolverMode);
        const auto named = [](const auto& name) { return !name.empty(); };
        EXPECT_EQ(std::count_if(dynamicNames.begin(), dynamicNames.end(), named),
                  motor->stateSize(cDaeSolverMode));
        EXPECT_EQ(std::count_if(powerflowNames.begin(), powerflowNames.end(), named),
                  motor->stateSize(cPflowSolverMode));
        EXPECT_TRUE(
            dynamicNames[motor->stateSize(cDaeSolverMode) - 1].ends_with("frequency_timer"));
        for (const auto& name : powerflowNames) {
            EXPECT_EQ(name.find("timer"), std::string::npos);
        }
    }
}
TEST(ImportedInductionMotorTests, SubtransientRotorAndStatorEquationsMatchReferenceValues)
{
    auto bus = std::make_unique<AcBus>("motor_bus");
    bus->set("v", 1.0);
    auto* motor = new loads::MotorLoadCIMTR2();
    bus->add(motor);
    motor->set("base", 100.0, units::MW);
    motor->set("p", 50.0, units::MW);
    motor->set("xp", .3);
    motor->set("xpp", .15);
    motor->set("xl", .1);
    motor->set("tp", .5);
    motor->set("tpp", .03);
    motor->set("rs", .005);
    initializeMotor(*motor);
    // OpenIPSL CIM5 rotor-cage equations, evaluated independently with
    // a=.25, b=.75, Epp=(.0775,.8625), Ur=-.01, and Ui=.13.
    const std::vector<double> state{.4, .2, .02, .1, .9, .07, .85, 0, 0};
    std::vector<double> rates(9);
    std::vector<double> residual(9);
    std::vector<double> zeros(9);
    StateData data(0.0, state.data(), zeros.data());
    motor->derivative({1.0, 0.0, 1.0}, data, rates.data(), cDaeSolverMode);
    EXPECT_NEAR(rates[3], 5.870840131753953, 1e-11);
    EXPECT_NEAR(rates[4], -2.938982236861551, 1e-11);
    EXPECT_NEAR(rates[5], 6.075515679989845, 1e-11);
    EXPECT_NEAR(rates[6], 3.805545767530248, 1e-11);
    motor->residual({1.0, 0.0, 1.0}, data, residual.data(), cDaeSolverMode);
    EXPECT_NEAR(residual[0], .0765, 1e-12);
    EXPECT_NEAR(residual[1], -.0495, 1e-12);
}
TEST(ImportedInductionMotorTests, DaeRootEventsResetTimersAndPreserveTheStateLayout)
{
    auto bus = std::make_unique<AcBus>("motor_bus");
    bus->set("v", 1.0);
    auto* motor = new loads::MotorLoadMOTOR1();
    bus->add(motor);
    motor->set("base", 100.0, units::MW);
    motor->set("p", 50.0, units::MW);
    motor->set("vt", .8);
    motor->set("tv", .05);
    initializeMotor(*motor);
    const auto size = motor->stateSize(cDaeSolverMode);
    std::vector<int> mask(5);
    mask[0] = -1;
    motor->rootTrigger(0.0, {.8, 0.0, 1.0}, mask, cDaeSolverMode);
    motor->loadStateSizes(cDaeSolverMode);
    motor->setOffset(0, cDaeSolverMode);
    auto state = motor->getStates();
    state[5] = .03;
    std::vector<double> zeros(state.size());
    motor->setState(.03, state.data(), zeros.data(), cDaeSolverMode);
    mask[0] = 1;
    motor->rootTrigger(.03, {.8, 0.0, 1.0}, mask, cDaeSolverMode);
    motor->loadStateSizes(cDaeSolverMode);
    motor->setOffset(0, cDaeSolverMode);
    motor->guessState(.03, state.data(), zeros.data(), cDaeSolverMode);
    EXPECT_DOUBLE_EQ(state[5], 0.0);
    mask[0] = -1;
    motor->rootTrigger(.04, {.8, 0.0, 1.0}, mask, cDaeSolverMode);
    motor->loadStateSizes(cDaeSolverMode);
    motor->setOffset(0, cDaeSolverMode);
    state[5] = .05;
    motor->setState(.09, state.data(), zeros.data(), cDaeSolverMode);
    mask[0] = 0;
    mask[1] = 1;
    motor->rootTrigger(.09, {.7, 0.0, 1.0}, mask, cDaeSolverMode);
    EXPECT_TRUE(motor->getFlag("tripped"));
    EXPECT_EQ(motor->stateSize(cDaeSolverMode), size);
}
TEST(ImportedInductionMotorTests, Cim5blCommitsBreakerAfterPickupAndCanStartFromStandstill)
{
    auto bus = std::make_unique<AcBus>("motor_bus");
    bus->set("v", 1.0);
    auto* motor = new loads::MotorLoadCIM5BL();
    bus->add(motor);
    motor->set("base", 100.0, units::MW);
    motor->set("p", 50.0, units::MW);
    motor->set("vi", .8);
    motor->set("ti", 3.0);
    motor->set("tb", 2.0);
    initializeMotor(*motor);
    motor->timestep(.06, {.7, 0.0, 1.0}, cLocalSolverMode);
    EXPECT_FALSE(motor->getFlag("tripped"));
    motor->timestep(.09, {1.0, 0.0, 1.0}, cLocalSolverMode);
    EXPECT_TRUE(motor->getFlag("tripped"));
    motor->set("vi", 0.0);
    motor->set("tnom", .5);
    motor->setFlag("starting", true);
    initializeMotor(*motor);
    EXPECT_DOUBLE_EQ(motor->getStates()[2], 1.0);
    EXPECT_DOUBLE_EQ(motor->getStates()[3], 0.0);
    motor->timestep(.01, {1.0, 0.0, 1.0}, cLocalSolverMode);
    for (double state : motor->getStates()) {
        EXPECT_TRUE(std::isfinite(state));
    }
}
