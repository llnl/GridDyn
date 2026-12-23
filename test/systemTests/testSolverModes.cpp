/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "griddyn/simulation/GridDynSimulationFileOps.h"
#include "griddyn/solvers/SolverInterface.h"
#include <algorithm>
#include <cstdio>
#include <gtest/gtest.h>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

using namespace griddyn;

class SolverModeTests: public GridDynSimulationTestFixture, public ::testing::Test {};

TEST_F(SolverModeTests, IdaReportsStepLimitAndCanContinueFromTheReturnedState)
{
    std::vector<std::string> messages;
    auto simulation = readSimXMLFile(GRIDDYN_TEST_DIRECTORY "/dyn_tests2/test_2m4bDyn.xml");
    ASSERT_NE(simulation, nullptr);
    simulation->setLogger(
        [&messages](int, const std::string& message) { messages.push_back(message); });
    simulation->consolePrintLevel = PrintLevel::TRACE;
    simulation->set("dynamicsolvermethod", "dae");
    simulation->setFlag("ida_ic_diagnostics", true);
    simulation->setFlag("ida_integration_diagnostics", true);
    auto solver = simulation->getSolverInterface(cDaeSolverMode);
    ASSERT_NE(solver, nullptr);
    solver->setFlag("dense", true);
    ASSERT_EQ(simulation->dynInitialize(), FUNCTION_EXECUTION_SUCCESS);

    CoreTime reached;
    ASSERT_EQ(simulation->step(0.01, reached), FUNCTION_EXECUTION_SUCCESS);
    const auto checkpoint = simulation->checkpointCapture(cDaeSolverMode);
    ASSERT_TRUE(solver->supportsCheckpointRestore());
    solver->set("maxiterations", 1.0);
    EXPECT_EQ(solver->solve(0.75, reached), SOLVER_STEP_LIMIT_REACHED);
    EXPECT_GT(reached, 0.01);
    EXPECT_LT(reached, 0.75);
    EXPECT_EQ(solver->getSolverTime(), reached);
    EXPECT_GT(solver->get("resevals"), 0.0);
    EXPECT_GT(solver->get("jac calls"), 0.0);

    solver->set("maxiterations", 500.0);
    ASSERT_EQ(solver->solve(0.75, reached), FUNCTION_EXECUTION_SUCCESS);
    EXPECT_NEAR(reached, 0.75, 1e-10);
    std::vector<double> continued(solver->stateData(), solver->stateData() + solver->size());
    solver->logErrorWeights(PrintLevel::TRACE);

    simulation->checkpointRestore(checkpoint, CheckpointRestoreLevel::MINIMAL, cDaeSolverMode);
    EXPECT_NEAR(solver->getSolverTime(), 0.01, 1e-10);
    ASSERT_EQ(simulation->step(0.75, reached), FUNCTION_EXECUTION_SUCCESS);
    ASSERT_NEAR(reached, 0.75, 1e-10);
    for (count_t index = 0; index < solver->size(); ++index) {
        EXPECT_NEAR(solver->stateData()[index], continued[index], 1e-5) << index;
    }

    for (std::string_view expected : {"IDA integration failure diagnostics",
                                      "IDA integration state drift",
                                      "Number of residual evaluations",
                                      "Estimated Local Errors"}) {
        EXPECT_TRUE(std::ranges::any_of(messages, [expected](const std::string& message) {
            return message.contains(expected);
        })) << expected;
    }
}
