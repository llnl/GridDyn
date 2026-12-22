/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "griddyn/Load.h"
#include "griddyn/simulation/Diagnostics.h"
#include "gtestHelper.h"
#include <cmath>
#include <gtest/gtest.h>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

#ifdef _MSC_VER
#    include <crtdbg.h>
#endif

using namespace griddyn;

namespace {
class GridDynGlobalEnvironment final: public ::testing::Environment {
  public:
    void TearDown() override
    {
#ifdef _CRTDBG_MAP_ALLOC
        _CrtDumpMemoryLeaks();
#endif
    }
};

::testing::Environment* const registeredEnvironment =
    ::testing::AddGlobalTestEnvironment(new GridDynGlobalEnvironment{});
}  // namespace

GridDynSimulationTestFixture::GridDynSimulationTestFixture()
{
    readerConfig::setPrintMode(0);
#ifdef _MSC_VER
    _CrtSetReportMode(_CRT_ASSERT, _CRTDBG_MODE_FILE);
    _CrtSetReportFile(_CRT_ASSERT, _CRTDBG_FILE_STDERR);
#endif
}

GridDynSimulationTestFixture::~GridDynSimulationTestFixture() = default;

void GridDynSimulationTestFixture::checkState(griddyn::GridDynSimulation::GridState state)
{
    EXPECT_EQ(gridStateString(gds->currentProcessState()), gridStateString(state));
}

void GridDynSimulationTestFixture::requireState(griddyn::GridDynSimulation::GridState state)
{
    ASSERT_EQ(gridStateString(gds->currentProcessState()), gridStateString(state));
}

void GridDynSimulationTestFixture::checkState2(griddyn::GridDynSimulation::GridState state)
{
    EXPECT_EQ(gridStateString(gds2->currentProcessState()), gridStateString(state));
}

void GridDynSimulationTestFixture::requireState2(griddyn::GridDynSimulation::GridState state)
{
    ASSERT_EQ(gridStateString(gds2->currentProcessState()), gridStateString(state));
}

void checkStates(griddyn::GridDynSimulation::GridState state1,
                 griddyn::GridDynSimulation::GridState state2)
{
    EXPECT_EQ(gridStateString(state1), gridStateString(state2));
}

void requireStates(griddyn::GridDynSimulation::GridState state1,
                   griddyn::GridDynSimulation::GridState state2)
{
    ASSERT_EQ(gridStateString(state1), gridStateString(state2));
}

static const char startupString[] = "startup";
static const char initializedString[] = "initialized";
static const char pflowString[] = "powerflow_complete";
static const char dinitString[] = "dynamic init";
static const char dcompString[] = "dynamic complete";
static const char dpartString[] = "dynamic partial";
static const char errorString[] = "error";
static const char haltedString[] = "halted";
static const char ukString[] = "unknown";
static const std::string startupStringRef(startupString);
static const std::string initializedStringRef(initializedString);
static const std::string pflowStringRef(pflowString);
static const std::string dinitStringRef(dinitString);
static const std::string dcompStringRef(dcompString);
static const std::string dpartStringRef(dpartString);
static const std::string errorStringRef(errorString);
static const std::string haltedStringRef(haltedString);
static const std::string ukStringRef(ukString);
const std::string& gridStateString(griddyn::GridDynSimulation::GridState state)
{
    switch (state) {
        case GridDynSimulation::GridState::STARTUP:
            return startupStringRef;
        case GridDynSimulation::GridState::INITIALIZED:
            return initializedStringRef;
        case GridDynSimulation::GridState::POWERFLOW_COMPLETE:
            return pflowStringRef;
        case GridDynSimulation::GridState::DYNAMIC_INITIALIZED:
            return dinitStringRef;
        case GridDynSimulation::GridState::DYNAMIC_PARTIAL:
            return dpartStringRef;
        case GridDynSimulation::GridState::DYNAMIC_COMPLETE:
            return dcompStringRef;
        case GridDynSimulation::GridState::GD_ERROR:
            return errorStringRef;
        case GridDynSimulation::GridState::HALTED:
            return haltedStringRef;
        default:
            return ukStringRef;
    }
}
std::ostream& operator<<(std::ostream& os, griddyn::GridDynSimulation::GridState state)
{
    os << gridStateString(state);
    return os;
}

void GridDynSimulationTestFixture::simpleRunTestXML(const std::string& fileName)
{
    runTestXML(fileName, GridDynSimulation::GridState::DYNAMIC_COMPLETE);
}

void GridDynSimulationTestFixture::runTestXML(const std::string& fileName,
                                              GridDynSimulation::GridState finalState)
{
    gds = readSimXMLFile(fileName);
    ASSERT_NE(gds, nullptr);
    gds->consolePrintLevel = PrintLevel::NO_PRINT;
    ASSERT_EQ(gds->run(), 0);
    requireState(finalState);
}

void GridDynSimulationTestFixture::simpleStageCheck(const std::string& fileName,
                                                    GridDynSimulation::GridState finalState)
{
    readerConfig::setPrintMode(0);
    int retval = 0;
    gds = readSimXMLFile(fileName);
    ASSERT_NE(gds, nullptr);
    ASSERT_EQ(readerConfig::warnCount, 0);
    requireState(GridDynSimulation::GridState::STARTUP);
    switch (finalState) {
        case GridDynSimulation::GridState::STARTUP:
            return;
        case GridDynSimulation::GridState::INITIALIZED:
            retval = gds->pFlowInitialize();
            EXPECT_EQ(retval, 0);
            return;
        case GridDynSimulation::GridState::POWERFLOW_COMPLETE:
            retval = gds->powerflow();
            EXPECT_EQ(retval, 0);
            return;
        case GridDynSimulation::GridState::DYNAMIC_INITIALIZED:
            retval = gds->dynInitialize();
            EXPECT_EQ(retval, 0);
            return;
        case GridDynSimulation::GridState::DYNAMIC_COMPLETE:
            EXPECT_EQ(gds->run(), 0);
            return;
        default:
            gds->run();
            checkState(finalState);
            return;
    }
}

void GridDynSimulationTestFixture::detailedStageCheck(const std::string& fileName,
                                                      GridDynSimulation::GridState finalState)
{
    readerConfig::setPrintMode(0);
    gds = readSimXMLFile(fileName);
    ASSERT_NE(gds, nullptr);
    ASSERT_EQ(readerConfig::warnCount, 0);
    requireState(GridDynSimulation::GridState::STARTUP);
    int retval = gds->pFlowInitialize();
    ASSERT_EQ(retval, 0);
    requireState(GridDynSimulation::GridState::INITIALIZED);
    runJacobianCheck(gds, cPflowSolverMode);

    if (finalState == GridDynSimulation::GridState::INITIALIZED) {
        return;
    }
    ASSERT_EQ(gds->powerflow(), 0);

    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    if (finalState == GridDynSimulation::GridState::POWERFLOW_COMPLETE) {
        return;
    }
    ASSERT_EQ(gds->dynInitialize(), 0);
    runResidualCheck(gds, cDaeSolverMode);

    runJacobianCheck(gds, cDaeSolverMode);

    requireState(GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
    if (finalState == GridDynSimulation::GridState::DYNAMIC_INITIALIZED) {
        return;
    }
    retval = gds->run();
    ASSERT_EQ(retval, 0);
    if (gds->hasDynamics()) {
        requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);
    } else {
        requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    }
}

void GridDynSimulationTestFixture::dynamicInitializationCheck(const std::string& fileName)
{
    readerConfig::setPrintMode(0);
    gds = readSimXMLFile(fileName);
    ASSERT_NE(gds, nullptr);

    int retval = gds->dynInitialize();

    ASSERT_EQ(retval, 0);

    int mmatch = runJacobianCheck(gds, cDaeSolverMode);

    ASSERT_EQ(mmatch, 0);
    mmatch = runResidualCheck(gds, cDaeSolverMode);

    ASSERT_EQ(mmatch, 0);
}

GridLoadTestFixture::GridLoadTestFixture()
{
    readerConfig::setPrintMode(0);
}

GridLoadTestFixture::~GridLoadTestFixture()
{
    if (ld1) {
        delete ld1;
    }

    if (ld2) {
        delete ld2;
    }
}

GlobalConfig::GlobalConfig() = default;
GlobalConfig::~GlobalConfig() = default;

namespace {
int reportDiagnosticResult(GridDynSimulation* simulation,
                           const SolverMode& mode,
                           std::string_view diagnostic,
                           int result,
                           bool checkRequired)
{
    if (result > 0) {
        printStateNames(simulation, mode);
    }
    if (checkRequired && result != 0) {
        if (result < 0) {
            ADD_FAILURE() << diagnostic << " diagnostic could not run (code " << result << ')';
        } else {
            ADD_FAILURE() << diagnostic << " mismatch count: " << result;
        }
    }
    return result;
}
}  // namespace

int runJacobianCheck(std::unique_ptr<GridDynSimulation>& gds,
                     const SolverMode& sMode,
                     bool checkRequired)
{
    return reportDiagnosticResult(
        gds.get(), sMode, "Jacobian", jacobianCheck(gds.get(), sMode), checkRequired);
}

int runJacobianCheck(std::unique_ptr<GridDynSimulation>& gds,
                     const SolverMode& sMode,
                     double tol,
                     bool checkRequired)
{
    return reportDiagnosticResult(
        gds.get(), sMode, "Jacobian", jacobianCheck(gds.get(), sMode, tol), checkRequired);
}

int runResidualCheck(std::unique_ptr<GridDynSimulation>& gds,
                     const SolverMode& sMode,
                     bool checkRequired)
{
    return runResidualCheck(gds, sMode, resid_check_tol, checkRequired);
}

int runResidualCheck(std::unique_ptr<GridDynSimulation>& gds,
                     const SolverMode& sMode,
                     double tolerance,
                     bool checkRequired)
{
    return reportDiagnosticResult(
        gds.get(), sMode, "Residual", residualCheck(gds.get(), sMode, tolerance), checkRequired);
}

int runDerivativeCheck(std::unique_ptr<GridDynSimulation>& gds,
                       const SolverMode& sMode,
                       bool checkRequired)
{
    return reportDiagnosticResult(gds.get(),
                                  sMode,
                                  "Derivative",
                                  derivativeCheck(gds.get(), gds->getSimulationTime(), sMode),
                                  checkRequired);
}

int runAlgebraicCheck(std::unique_ptr<GridDynSimulation>& gds,
                      const SolverMode& sMode,
                      bool checkRequired)
{
    return reportDiagnosticResult(gds.get(),
                                  sMode,
                                  "Algebraic",
                                  algebraicCheck(gds.get(), gds->getSimulationTime(), sMode),
                                  checkRequired);
}

void printBusResultDeviations(const std::vector<double>& V1,
                              const std::vector<double>& V2,
                              const std::vector<double>& A1,
                              const std::vector<double>& A2)
{
    for (size_t kk = 0; kk < V1.size(); ++kk) {
        if ((std::abs(V1[kk] - V2[kk]) > 0.0001) || (std::abs(A1[kk] - A2[kk]) > 0.0001)) {
            std::cout << "Bus " << kk + 1 << "::" << V1[kk] << "vs." << V2[kk]
                      << "::" << A1[kk] * 180.0 / kPI << "vs." << A2[kk] * 180.0 / kPI
                      << "::" << V1[kk] - V2[kk] << ',' << (A1[kk] - A2[kk]) * 180.0 / kPI << "\n";
        }
    }
}
