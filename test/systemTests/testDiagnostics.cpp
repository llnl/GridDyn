/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "griddyn/GridBus.h"
#include "griddyn/simulation/Diagnostics.h"
#include "griddyn/solvers/SolverInterface.h"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <gtest/gtest-spi.h>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

using namespace griddyn;

namespace {
// Exercise the real simulation diagnostics while injecting faults only after
// a small network has initialized successfully.
class DiagnosticSimulation final: public GridDynSimulation {
  public:
    enum class Fault : std::uint8_t {
        NONE,
        RESIDUAL,
        DIFFERENTIAL_RESIDUAL,
        DERIVATIVE,
        UPDATE,
        JACOBIAN,
        STATE_PROBE,
        RATE_PROBE
    };
    Fault fault = Fault::NONE;
    double badValue = std::numeric_limits<double>::quiet_NaN();
    index_t algebraicIndex = 0;
    index_t differentialIndex = 0;

    void residual(const IOdata& inputs,
                  const StateData& data,
                  double values[],
                  const SolverMode& mode) override
    {
        GridDynSimulation::residual(inputs, data, values, mode);
        if (fault == Fault::NONE) {
            return;
        }
        const auto solver = getSolverInterface(mode);
        const double stateChange = data.state[algebraicIndex] - solver->stateData()[algebraicIndex];
        const double rateChange =
            data.dstate_dt[differentialIndex] - solver->derivData()[differentialIndex];
        // Restrict probe failures to the smaller finite-difference step. A valid
        // baseline and larger probe must not hide this undefined evaluation.
        if (fault == Fault::RESIDUAL || fault == Fault::DIFFERENTIAL_RESIDUAL ||
            (fault == Fault::STATE_PROBE && std::abs(stateChange) > 0.0 &&
             std::abs(stateChange) < 1e-9) ||
            (fault == Fault::RATE_PROBE && std::abs(rateChange) > 0.0 &&
             std::abs(rateChange) < 1e-9)) {
            values[fault == Fault::DIFFERENTIAL_RESIDUAL ? differentialIndex : algebraicIndex] =
                badValue;
        }
    }

    void derivative(const IOdata& inputs,
                    const StateData& data,
                    double values[],
                    const SolverMode& mode) override
    {
        GridDynSimulation::derivative(inputs, data, values, mode);
        if (fault == Fault::DERIVATIVE) {
            values[differentialIndex] = badValue;
        }
    }

    void algebraicUpdate(const IOdata& inputs,
                         const StateData& data,
                         double values[],
                         const SolverMode& mode,
                         double alpha) override
    {
        GridDynSimulation::algebraicUpdate(inputs, data, values, mode, alpha);
        if (fault == Fault::UPDATE) {
            values[algebraicIndex] = badValue;
        }
    }

    void jacobianElements(const IOdata& inputs,
                          const StateData& data,
                          MatrixData<double>& matrix,
                          const IOlocs& locations,
                          const SolverMode& mode) override
    {
        GridDynSimulation::jacobianElements(inputs, data, matrix, locations, mode);
        if (fault == Fault::JACOBIAN) {
            matrix.assign(algebraicIndex, algebraicIndex, badValue);
        }
    }
};

class DiagnosticsTests: public GridDynSimulationTestFixture, public ::testing::Test {
  protected:
    DiagnosticSimulation* simulation = nullptr;

    void SetUp() override
    {
        auto owned = std::make_unique<DiagnosticSimulation>();
        simulation = owned.get();
        gds = std::move(owned);
        loadFile(gds.get(), GRIDDYN_TEST_DIRECTORY "/dyn_tests2/test_2m4bDyn.xml");
        gds->consolePrintLevel = PrintLevel::NO_PRINT;
        ASSERT_EQ(gds->dynInitialize(), 0);
        ASSERT_EQ(gds->run(0.01), 0);
        const auto solver = gds->getSolverInterface(cDaeSolverMode);
        std::vector<double> types(solver->size());
        gds->getVariableType(types.data(), cDaeSolverMode);
        const auto algebraic =
            std::find_if(types.begin(), types.end(), [](double type) { return type < 0.1; });
        const auto differential =
            std::find_if(types.begin(), types.end(), [](double type) { return type > 0.1; });
        ASSERT_NE(algebraic, types.end());
        ASSERT_NE(differential, types.end());
        simulation->algebraicIndex = static_cast<index_t>(algebraic - types.begin());
        simulation->differentialIndex = static_cast<index_t>(differential - types.begin());
    }
};

class NonfiniteDiagnosticsTests:
    public DiagnosticsTests,
    public ::testing::WithParamInterface<double> {};
}  // namespace

TEST_F(DiagnosticsTests, ConsistentNetworkPassesEveryDiagnostic)
{
    EXPECT_EQ(runResidualCheck(gds, cDaeSolverMode), 0);
    EXPECT_EQ(runDerivativeCheck(gds, cDaeSolverMode), 0);
    EXPECT_EQ(runAlgebraicCheck(gds, cDaeSolverMode), 0);
    EXPECT_EQ(runJacobianCheck(gds, cDaeSolverMode), 0);
    const auto [maximum, location] =
        checkResid(gds.get(), gds->getSimulationTime(), cDaeSolverMode);
    EXPECT_TRUE(std::isfinite(maximum));
    EXPECT_LE(maximum, resid_check_tol);
    EXPECT_GE(location, 0);
}

TEST_P(NonfiniteDiagnosticsTests, ResidualAndRecoveryCheckRejectNonfiniteEquations)
{
    simulation->fault = DiagnosticSimulation::Fault::RESIDUAL;
    simulation->badValue = GetParam();
    EXPECT_GT(runResidualCheck(gds, cDaeSolverMode, false), 0);
    EXPECT_GT(runJacobianCheck(gds, cDaeSolverMode, false), 0);
    const auto [maximum, location] =
        checkResid(gds.get(), gds->getSimulationTime(), cDaeSolverMode);
    EXPECT_TRUE(std::isinf(maximum));
    EXPECT_EQ(location, simulation->algebraicIndex);
}

TEST_P(NonfiniteDiagnosticsTests, DerivativeCheckRejectsNonfiniteModelRates)
{
    simulation->fault = DiagnosticSimulation::Fault::DERIVATIVE;
    simulation->badValue = GetParam();
    EXPECT_GT(runDerivativeCheck(gds, cDaeSolverMode, false), 0);
}

TEST_P(NonfiniteDiagnosticsTests, RecoveryCheckMustNotMaskNonfiniteDifferentialResiduals)
{
    simulation->fault = DiagnosticSimulation::Fault::DIFFERENTIAL_RESIDUAL;
    simulation->badValue = GetParam();
    const auto [maximum, location] =
        checkResid(gds.get(), gds->getSimulationTime(), cDaeSolverMode);
    EXPECT_TRUE(std::isinf(maximum));
    EXPECT_EQ(location, simulation->differentialIndex);
}

TEST_P(NonfiniteDiagnosticsTests, AlgebraicCheckRejectsNonfiniteUpdates)
{
    simulation->fault = DiagnosticSimulation::Fault::UPDATE;
    simulation->badValue = GetParam();
    EXPECT_GT(runAlgebraicCheck(gds, cDaeSolverMode, false), 0);
}

TEST_P(NonfiniteDiagnosticsTests, JacobianCheckRejectsNonfiniteAnalyticEntries)
{
    simulation->fault = DiagnosticSimulation::Fault::JACOBIAN;
    simulation->badValue = GetParam();
    EXPECT_GT(runJacobianCheck(gds, cDaeSolverMode, false), 0);
}

TEST_P(NonfiniteDiagnosticsTests, SmallerStateAndRateProbesMustRemainFinite)
{
    simulation->badValue = GetParam();
    simulation->fault = DiagnosticSimulation::Fault::STATE_PROBE;
    EXPECT_GT(runJacobianCheck(gds, cDaeSolverMode, false), 0);
    simulation->fault = DiagnosticSimulation::Fault::RATE_PROBE;
    EXPECT_GT(runJacobianCheck(gds, cDaeSolverMode, false), 0);
}

TEST_P(NonfiniteDiagnosticsTests, BadSolverStatesAndRatesCannotBeHiddenByStateGuessing)
{
    const auto solver = gds->getSolverInterface(cDaeSolverMode);
    for (double* values : {solver->stateData(), solver->derivData()}) {
        const index_t index = simulation->differentialIndex;
        const double saved = values[index];
        values[index] = GetParam();
        EXPECT_GT(runResidualCheck(gds, cDaeSolverMode, false), 0);
        EXPECT_GT(runDerivativeCheck(gds, cDaeSolverMode, false), 0);
        EXPECT_GT(runAlgebraicCheck(gds, cDaeSolverMode, false), 0);
        EXPECT_GT(runJacobianCheck(gds, cDaeSolverMode, false), 0);
        EXPECT_TRUE(std::isinf(checkResid(gds.get(), solver).first));
        values[index] = saved;
    }
}

TEST_P(NonfiniteDiagnosticsTests, NonfiniteTolerancesCannotSuppressMismatches)
{
    EXPECT_LT(residualCheck(gds.get(), cDaeSolverMode, GetParam()), 0);
    EXPECT_LT(jacobianCheck(gds.get(), cDaeSolverMode, GetParam()), 0);
    EXPECT_LT(derivativeCheck(gds.get(), gds->getSimulationTime(), cDaeSolverMode, GetParam()), 0);
    EXPECT_LT(algebraicCheck(gds.get(), gds->getSimulationTime(), cDaeSolverMode, GetParam()), 0);
}

INSTANTIATE_TEST_SUITE_P(InvalidValues,
                         NonfiniteDiagnosticsTests,
                         ::testing::Values(std::numeric_limits<double>::quiet_NaN(),
                                           std::numeric_limits<double>::infinity(),
                                           -std::numeric_limits<double>::infinity()));

TEST(DiagnosticHelperTests, PowerflowInitializationSeedsStateBeforeDiagnostics)
{
    auto gds = readSimXMLFile(GRIDDYN_TEST_DIRECTORY "/gen_tests/test_gen_remote.xml");
    ASSERT_NE(gds, nullptr);
    const auto solver = gds->getSolverInterface(cPflowSolverMode);
    ASSERT_NE(solver, nullptr);
    // Make reused allocator memory deterministic before phase-B initialization.
    gds->addInitOperation([solver] {
        std::fill_n(solver->stateData(), solver->size(), std::numeric_limits<double>::quiet_NaN());
        return 0;
    });

    ASSERT_EQ(gds->pFlowInitialize(), 0);
    ASSERT_GT(solver->size(), 0U);
    ASSERT_TRUE(std::all_of(solver->stateData(),
                            solver->stateData() + solver->size(),
                            [](double value) { return std::isfinite(value); }));
    const auto* bus = dynamic_cast<GridBus*>(gds->find("bus4"));
    ASSERT_NE(bus, nullptr);
    const auto angleIndex = bus->getOutputLoc(cPflowSolverMode, ANGLE_IN_LOCATION);
    ASSERT_LT(angleIndex, solver->size());
    EXPECT_DOUBLE_EQ(solver->stateData()[angleIndex], -0.038);
    EXPECT_EQ(runJacobianCheck(gds, cPflowSolverMode), 0);
}

TEST(DiagnosticHelperTests, UninitializedChecksReportFailureInsteadOfPassing)
{
    auto gds = std::make_unique<GridDynSimulation>();
    EXPECT_NONFATAL_FAILURE(runResidualCheck(gds, cDaeSolverMode), "diagnostic could not run");
    EXPECT_NONFATAL_FAILURE(runDerivativeCheck(gds, cDaeSolverMode), "diagnostic could not run");
    EXPECT_NONFATAL_FAILURE(runAlgebraicCheck(gds, cDaeSolverMode), "diagnostic could not run");
    EXPECT_NONFATAL_FAILURE(runJacobianCheck(gds, cDaeSolverMode), "diagnostic could not run");
    EXPECT_EQ(runResidualCheck(gds, cDaeSolverMode, false), -1);
    EXPECT_EQ(runDerivativeCheck(gds, cDaeSolverMode, false), -1);
    EXPECT_EQ(runAlgebraicCheck(gds, cDaeSolverMode, false), -1);
    EXPECT_EQ(runJacobianCheck(gds, cDaeSolverMode, false), -1);
}
