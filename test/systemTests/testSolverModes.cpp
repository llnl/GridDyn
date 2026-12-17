/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "griddyn/simulation/Diagnostics.h"
#include "griddyn/simulation/GridDynSimulationFileOps.h"
#include "griddyn/solvers/BasicOdeSolver.h"
#include "griddyn/solvers/BasicSolver.h"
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

TEST_F(SolverModeTests, UnallocatedSolversReportTheSameInitializationFailure)
{
    solvers::BasicSolver algebraic;
    solvers::BasicOdeSolver differential;
    for (SolverInterface* solver : {static_cast<SolverInterface*>(&algebraic),
                                    static_cast<SolverInterface*>(&differential)}) {
        try {
            solver->initialize(0.0);
            ADD_FAILURE() << "Initializing an unallocated solver must fail";
        }
        catch (const InvalidSolverOperation& error) {
            EXPECT_EQ(error.code(), SOLVER_INITIAL_SETUP_ERROR);
            EXPECT_STREQ(error.what(),
                         "cannot initialize solver before allocating state (error code -38)");
        }
    }
}

TEST_F(SolverModeTests, PackedFlagDescriptionsExposeCanonicalNamesAndAliases)
{
    const auto fields = SolverInterface::flagDescriptions();
    const auto dense = std::ranges::find(fields, "dense", &SolverInterface::FlagDescription::name);
    ASSERT_NE(dense, fields.end());
    EXPECT_EQ(dense->inverseName, "sparse");
    EXPECT_FALSE(dense->description.empty());
    EXPECT_EQ(std::ranges::find(fields, "sparse", &SolverInterface::FlagDescription::name),
              fields.end());

    SolverInterface solver;
    solver.set("flags", "sparse,solver_log");
    EXPECT_TRUE(solver.getFlag("sparse"));
    EXPECT_FALSE(solver.getFlag("dense"));
    EXPECT_TRUE(solver.getFlag("directlogging"));
    solver.setFlag("sparse", false);
    EXPECT_TRUE(solver.getFlag("dense"));
    solver.setFlag("directlogging", false);
    EXPECT_FALSE(solver.getFlag("solver_log"));
    EXPECT_FALSE(solver.getFlag(""));
}

TEST_F(SolverModeTests, SolverDescriptionsDriveInheritedAccessAndCustomFallback)
{
    solvers::BasicOdeSolver euler;
    SolverInterface& solver = euler;
    const auto& description = solver.getSolverDescription();
    ASSERT_EQ(description.numeric.size(), 1U);
    EXPECT_EQ(description.numeric.front().name, "deltat");
    EXPECT_EQ(description.numeric.front().unitType, units::second);
    ASSERT_NE(description.parent, nullptr);
    EXPECT_FALSE(description.parent->flags.empty());

    solver.set("step", 0.02);
    EXPECT_DOUBLE_EQ(solver.get("deltat"), 0.02);
    EXPECT_DOUBLE_EQ(solver.get("steptime"), 0.02);
    solver.set("tolerance", 1e-6);
    EXPECT_DOUBLE_EQ(solver.get("tolerance"), 1e-6);
    solver.set("logfile", "solver.log");
    EXPECT_EQ(solver.getString("logfile"), "solver.log");
    EXPECT_THROW(solver.set("file", "other.log"), UnrecognizedParameter);
    for (const auto* key : {"", "# comment"}) {
        EXPECT_NO_THROW(solver.set(key, "ignored"));
        EXPECT_NO_THROW(solver.set(key, std::numeric_limits<double>::quiet_NaN()));
        EXPECT_NO_THROW(solver.setFlag(key, true));
    }

    solvers::BasicSolver basic;
    basic.set("alpha", 0.9);
    EXPECT_DOUBLE_EQ(basic.get("alpha"), 0.9);
    EXPECT_DOUBLE_EQ(basic.get("iterations"), 0.0);
    basic.set("algorithm", "gauss-seidel");
    EXPECT_TRUE(basic.getSolverMode().approx[FORCE_RECALC]);

    auto ida = makeSolver("ida");
    ASSERT_NE(ida, nullptr);
    EXPECT_DOUBLE_EQ(ida->get("perftotal"), 0.0);
    EXPECT_NO_THROW(ida->set("maxiterations", 42.0));
    EXPECT_DOUBLE_EQ(ida->get("maxiterations"), 42.0);
}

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
            return message.find(expected) != std::string::npos;
        })) << expected;
    }
}
