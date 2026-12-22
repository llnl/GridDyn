/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "griddyn/solvers/BasicOdeSolver.h"
#include "griddyn/solvers/SolverInterface.h"
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <string_view>
#include <utility>
#include <vector>

namespace griddyn {
namespace {
    using solvers::BasicOdeSolver;

    class SolverSettingsProbe: public SolverInterface {
      public:
        [[nodiscard]] const std::vector<index_t>& getMaskElements() const { return maskElements; }
        [[nodiscard]] int getBackendPrintLevel() const { return solverPrintLevel; }
    };

    TEST(SolverInterfaceTests, NamedApproximationsAndModeFlags)
    {
        SolverInterface solver;
        const std::pair<std::string_view, ApproxKeyMask> approximations[] = {
            {"normal", ApproxKeyMask::NONE},
            {"simple", ApproxKeyMask::SIMPLIFIED},
            {"small_angle", ApproxKeyMask::SM_ANGLE},
            {"small_angle_decoupled", ApproxKeyMask::SM_ANGLE_DECOUPLED},
            {"simplified_decoupled", ApproxKeyMask::SIMPLIFIED_DECOUPLED},
            {"small_angle_simplified", ApproxKeyMask::SIMPLIFIED_SM_ANGLE},
            {"decoupled", ApproxKeyMask::DECOUPLED},
            {"linear", ApproxKeyMask::LINEAR},
            {"fdpf", ApproxKeyMask::FAST_DECOUPLED}};
        solver.setFlag("dc", true);
        for (const auto& [name, expected] : approximations) {
            SCOPED_TRACE(name);
            solver.set("approx", name);
            EXPECT_EQ(getLinkApprox(solver.getSolverMode()), static_cast<int>(expected));
            EXPECT_TRUE(isDC(solver.getSolverMode()));
        }
        solver.set("approx", "LINEAR");
        solver.setApproximation("r");
        EXPECT_EQ(getLinkApprox(solver.getSolverMode()),
                  static_cast<int>(ApproxKeyMask::SIMPLIFIED));
        solver.setApproximation("angle");
        solver.setApproximation("coupling");
        EXPECT_EQ(getLinkApprox(solver.getSolverMode()),
                  static_cast<int>(ApproxKeyMask::FAST_DECOUPLED));
        EXPECT_THROW(solver.setApproximation("unsupported"), InvalidParameterValue);

        solver.setFlag("ac", true);
        EXPECT_FALSE(isDC(solver.getSolverMode()));
        solver.setFlag("powerflow", true);
        EXPECT_FALSE(solver.getSolverMode().dynamic);
        EXPECT_TRUE(solver.getSolverMode().algebraic);
        solver.setFlag("differential", true);
        EXPECT_TRUE(solver.getSolverMode().dynamic);
        EXPECT_TRUE(solver.getSolverMode().differential);
        solver.setFlag("algebraic", false);
        EXPECT_FALSE(solver.getSolverMode().algebraic);
        solver.setFlag("dae", true);
        EXPECT_TRUE(solver.getSolverMode().algebraic);
        EXPECT_TRUE(solver.getSolverMode().differential);
        solver.setFlag("local", true);
        EXPECT_TRUE(solver.getSolverMode().local);
        solver.setFlag("extended", true);
        EXPECT_TRUE(solver.getSolverMode().extended_state);
        solver.setFlag("primary", true);
        EXPECT_FALSE(solver.getSolverMode().extended_state);
        EXPECT_THROW(solver.setFlag("unknown", false), UnrecognizedParameter);
    }

    TEST(SolverInterfaceTests, MaskParsingAndPrintLevels)
    {
        SolverSettingsProbe solver;
        solver.set("mask", " 1,  2; bad; 3x, \t4, , 5 ");
        EXPECT_EQ(solver.getMaskElements(), (std::vector<index_t>{1, 2, 4, 5}));
        solver.set("maskelement", 6.0);
        solver.addMaskElements({7, 8});
        EXPECT_EQ(solver.getMaskElements(), (std::vector<index_t>{1, 2, 4, 5, 6, 7, 8}));
        solver.setMaskElements({9});
        EXPECT_EQ(solver.getMaskElements(), (std::vector<index_t>{9}));
        solver.set("mask", "");
        EXPECT_TRUE(solver.getMaskElements().empty());

        solver.set("printlevel", "DEBUG");
        EXPECT_DOUBLE_EQ(solver.get("printlevel"), 2.0);
        solver.set("printlevel", "error");
        EXPECT_DOUBLE_EQ(solver.get("printlevel"), 1.0);
        solver.set("printlevel", "trap");
        EXPECT_DOUBLE_EQ(solver.get("printlevel"), 0.0);
        EXPECT_THROW(solver.set("printlevel", "invalid"), InvalidParameterValue);
        for (int level = 0; level <= 2; ++level) {
            solver.set("printlevel", static_cast<double>(level));
            EXPECT_DOUBLE_EQ(solver.get("printlevel"), level);
        }
        EXPECT_THROW(solver.set("printlevel", 3.0), InvalidParameterValue);

        const std::vector<std::string_view> levels{"none", "log", "debug", "trace"};
        for (std::size_t level = 0; level < levels.size(); ++level) {
            solver.set("solverprintlevel", levels[level]);
            EXPECT_EQ(solver.getBackendPrintLevel(), static_cast<int>(level));
            solver.set("solverprintlevel", static_cast<double>(level));
            EXPECT_EQ(solver.getBackendPrintLevel(), static_cast<int>(level));
        }
        EXPECT_THROW(solver.set("solverprintlevel", "invalid"), InvalidParameterValue);
        EXPECT_THROW(solver.set("solverprintlevel", 4.0), InvalidParameterValue);
        EXPECT_THROW(solver.restoreFromCheckpoint(0.0), InvalidSolverOperation);
    }

    TEST(BasicOdeSolverTests, DefaultStepSizeIsPositive)
    {
        BasicOdeSolver solver;
        EXPECT_GT(solver.get("deltat"), 0.0);
        EXPECT_DOUBLE_EQ(solver.get("deltat"), 0.005);
    }

    TEST(BasicOdeSolverTests, StepSizeAliasesAreConsistent)
    {
        BasicOdeSolver solver;
        for (const auto* name : {"delta", "deltat", "step", "steptime"}) {
            solver.set(name, 0.01);
            EXPECT_DOUBLE_EQ(solver.get("deltat"), 0.01) << name;
        }
    }

    TEST(BasicOdeSolverTests, RejectsNonPositiveOrNonFiniteStepSize)
    {
        BasicOdeSolver solver;
        EXPECT_THROW(solver.set("deltat", 0.0), InvalidParameterValue);
        EXPECT_THROW(solver.set("deltat", -0.1), InvalidParameterValue);
        EXPECT_THROW(solver.set("deltat", std::numeric_limits<double>::quiet_NaN()),
                     InvalidParameterValue);
        EXPECT_THROW(solver.set("deltat", std::numeric_limits<double>::infinity()),
                     InvalidParameterValue);
        // a rejected value must not change the stored step size
        EXPECT_DOUBLE_EQ(solver.get("deltat"), 0.005);
    }

    TEST(BasicOdeSolverTests, CloneCopiesStepSize)
    {
        BasicOdeSolver solver;
        solver.set("deltat", 0.02);
        auto copy = solver.clone();
        EXPECT_DOUBLE_EQ(copy->get("deltat"), 0.02);
    }

    TEST(BasicOdeSolverTests, SolveToCurrentTimeIsNoOp)
    {
        BasicOdeSolver solver;
        solver.allocate(2);
        solver.initialize(1.5);
        CoreTime reached = 0.0;
        EXPECT_EQ(solver.solve(1.5, reached), FUNCTION_EXECUTION_SUCCESS);
        EXPECT_DOUBLE_EQ(reached, 1.5);
        EXPECT_DOUBLE_EQ(solver.get("solvercount"), 1.0);
    }

    TEST(BasicOdeSolverTests, SolveBackwardsInTimeFails)
    {
        BasicOdeSolver solver;
        solver.allocate(2);
        solver.initialize(1.0);
        CoreTime reached = 0.0;
        EXPECT_EQ(solver.solve(0.5, reached), FUNCTION_EXECUTION_FAILURE);
        // time must not move
        EXPECT_DOUBLE_EQ(reached, 1.0);
    }

    TEST(BasicOdeSolverTests, TypeDataIsSizedToStateCount)
    {
        BasicOdeSolver solver;
        solver.allocate(3);
        ASSERT_NE(solver.typeData(), nullptr);
        for (int kk = 0; kk < 3; ++kk) {
            EXPECT_DOUBLE_EQ(solver.typeData()[kk], 1.0);
        }
    }
}  // namespace
}  // namespace griddyn
