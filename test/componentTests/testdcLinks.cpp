/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "fileInput/fileInput.h"
#include "gmlc/utilities/TimeSeries.hpp"
#include "griddyn/links/DcLink.h"
#include "griddyn/primary/AcBus.h"
#include "griddyn/primary/DcBus.h"
#include "griddyn/simulation/Diagnostics.h"
#include "utilities/MatrixDataSparse.hpp"
#include <array>
#include <cstdio>
#include <gtest/gtest.h>
#include <string>

#define HVDC_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/dcLink_tests/"

class HvdcTests: public GridDynSimulationTestFixture, public ::testing::Test {};

using namespace griddyn;

TEST(DcLinkTests, DynamicTopologiesHaveConsistentResidualJacobians)
{
    struct TopologyCase {
        const char* name;
        count_t algebraicStates;
        count_t differentialStates;
    };
    const auto& mode = cDaeSolverMode;
    for (const auto& test :
         {TopologyCase{.name = "rl", .algebraicStates = 0, .differentialStates = 1},
          TopologyCase{.name = "c", .algebraicStates = 1, .differentialStates = 1},
          TopologyCase{.name = "rcp", .algebraicStates = 1, .differentialStates = 1},
          TopologyCase{.name = "rlcp", .algebraicStates = 1, .differentialStates = 2},
          TopologyCase{.name = "rcs", .algebraicStates = 1, .differentialStates = 1},
          TopologyCase{.name = "rlcs", .algebraicStates = 1, .differentialStates = 2}}) {
        SCOPED_TRACE(test.name);
        DcBus sending;
        DcBus receiving;
        links::DcLink line(0.1, 0.2);
        line.updateBus(&sending, 1);
        line.updateBus(&receiving, 2);
        line.set("topology", test.name);
        line.set("c", 0.4);
        sending.dynInitializeA(0.0, 0);
        receiving.dynInitializeA(0.0, 0);
        line.dynInitializeA(0.0, 0);
        ASSERT_EQ(sending.stateSize(mode), 1);
        ASSERT_EQ(receiving.stateSize(mode), 1);
        ASSERT_EQ(line.algSize(mode), test.algebraicStates);
        ASSERT_EQ(line.diffSize(mode), test.differentialStates);
        sending.setOffset(0, mode);
        receiving.setOffset(1, mode);
        line.setOffset(2, mode);

        std::array<double, 5> state{1.05, 0.97, 0.34, -0.22, 0.08};
        std::array<double, 5> derivative{0.0, 0.0, 0.13, 0.04, -0.06};
        StateData stateData(0.1, state.data(), derivative.data());
        stateData.cj = 2.0;
        MatrixDataSparse<double> jacobian;
        line.jacobianElements(noInputs, stateData, jacobian, {}, mode);
        jacobian.compact();

        constexpr double step = 1e-6;
        const index_t totalStates = 2 + line.stateSize(mode);
        for (index_t column = 0; column < totalStates; ++column) {
            std::array<double, 5> residualUp{};
            std::array<double, 5> residualDown{};
            state[column] += step;
            derivative[column] += stateData.cj * step;
            line.residual(noInputs, stateData, residualUp.data(), mode);
            state[column] -= 2.0 * step;
            derivative[column] -= 2.0 * stateData.cj * step;
            line.residual(noInputs, stateData, residualDown.data(), mode);
            state[column] += step;
            derivative[column] += stateData.cj * step;
            for (index_t row = 2; row < totalStates; ++row) {
                EXPECT_NEAR(jacobian.at(row, column),
                            (residualUp[row] - residualDown[row]) / (2.0 * step),
                            1e-8)
                    << "row " << row << ", column " << column;
            }
        }

        line.setState(0.1, state.data(), derivative.data(), mode);
        std::array<double, 5> guessedState{};
        std::array<double, 5> guessedDerivative{};
        line.guessState(0.1, guessedState.data(), guessedDerivative.data(), mode);
        for (index_t index = 2; index < totalStates; ++index) {
            EXPECT_DOUBLE_EQ(guessedState[index], state[index]);
        }
        for (index_t index = 2 + line.algSize(mode); index < totalStates; ++index) {
            EXPECT_DOUBLE_EQ(guessedDerivative[index], derivative[index]);
        }
    }
}

TEST(DcLinkTests, PowerFlowDistinguishesSeriesCapacitorsFromConductingBranches)
{
    DcBus sending;
    DcBus receiving;
    AcBus incompatibleBus;
    links::DcLink line(0.1, 0.2);
    EXPECT_THROW(line.updateBus(&incompatibleBus, 1), UnrecognizedObjectException);
    line.updateBus(&sending, 1);
    line.updateBus(&receiving, 2);
    EXPECT_THROW(line.set("topology", "unknown"), InvalidParameterValue);

    sending.setVoltageAngle(1.05, 0.0);
    receiving.setVoltageAngle(0.95, 0.0);
    for (const auto* topology : {"rl", "rcp", "rlcp"}) {
        SCOPED_TRACE(topology);
        line.set("topology", topology);
        line.set("current_balance", "false");
        line.updateLocalCache(noInputs, emptyStateData, cPflowSolverMode);
        EXPECT_NEAR(line.getRealPower(1), 1.05, 1e-10);
        EXPECT_NEAR(line.getRealPower(2), -0.95, 1e-10);
        line.set("current_balance", "current");
        line.updateLocalCache(noInputs, emptyStateData, cPflowSolverMode);
        EXPECT_NEAR(line.getRealPower(1), 1.0, 1e-10);
        EXPECT_NEAR(line.getRealPower(2), -1.0, 1e-10);
    }
    for (const auto* topology : {"c", "rcs", "rlcs"}) {
        SCOPED_TRACE(topology);
        line.set("topology", topology);
        line.updateLocalCache(noInputs, emptyStateData, cPflowSolverMode);
        EXPECT_DOUBLE_EQ(line.getRealPower(1), 0.0);
        EXPECT_DOUBLE_EQ(line.getRealPower(2), 0.0);
    }
}

#ifdef GRIDDYN_ENABLE_EXPERIMENTAL_TEST_CASES
TEST_F(HvdcTests, HvdcTest1)
{
    std::string fileName = std::string(HVDC_TEST_DIRECTORY "test_hvdc1.xml");
    gds = readSimXMLFile(fileName);
    requireState(GridDynSimulation::GridState::STARTUP);

    gds->pFlowInitialize();
    requireState(GridDynSimulation::GridState::INITIALIZED);

    int mmatch = jacobianCheck(gds, cPflowSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cPflowSolverMode);
    }
    ASSERT_EQ(mmatch, 0);

    gds->powerflow();

    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    gds->dynInitialize();
    requireState(GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
    mmatch = residualCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);

    mmatch = jacobianCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);
}
#endif

#ifdef GRIDDYN_ENABLE_EXPERIMENTAL_TEST_CASES
TEST_F(HvdcTests, HvdcTest2)
{
    std::string fileName = std::string(HVDC_TEST_DIRECTORY "test_hvdc2.xml");
    gds = readSimXMLFile(fileName);
    requireState(GridDynSimulation::GridState::STARTUP);

    gds->dynInitialize();
    requireState(GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
    int mmatch = residualCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);

    mmatch = jacobianCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);

    gds->run(20);
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);

    gds->run(40);
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);
}

TEST_F(HvdcTests, HvdcTest3)
{
    std::string fileName = std::string(HVDC_TEST_DIRECTORY "test_hvdc3_sc.xml");
    gds = readSimXMLFile(fileName);
    requireState(GridDynSimulation::GridState::STARTUP);

    gds->dynInitialize();
    requireState(GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
    int mmatch = residualCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);

    mmatch = jacobianCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);
    gds->run(20);
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);

    gds->run(40);
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);
}
#endif
