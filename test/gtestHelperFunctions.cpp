/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "griddyn/Load.h"
#include "griddyn/simulation/Diagnostics.h"
#include "gtestHelper.h"
#include <cmath>
#include <exception>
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

::testing::Environment* registerGridDynEnvironment() noexcept
{
    try {
        return ::testing::AddGlobalTestEnvironment(new GridDynGlobalEnvironment{});
    }
    catch (...) {
        // GoogleTest registration must finish before main; an allocation failure
        // cannot escape static initialization.
        std::terminate();
    }
}

::testing::Environment* const registeredEnvironment = registerGridDynEnvironment();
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

void GridDynSimulationTestFixture::checkState(griddyn::GridDynSimulation::GridState state) const
{
    EXPECT_EQ(gridStateString(gds->currentProcessState()), gridStateString(state));
}

void GridDynSimulationTestFixture::requireState(griddyn::GridDynSimulation::GridState state) const
{
    ASSERT_EQ(gridStateString(gds->currentProcessState()), gridStateString(state));
}

void GridDynSimulationTestFixture::checkState2(griddyn::GridDynSimulation::GridState state) const
{
    EXPECT_EQ(gridStateString(gds2->currentProcessState()), gridStateString(state));
}

void GridDynSimulationTestFixture::requireState2(griddyn::GridDynSimulation::GridState state) const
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

std::string_view gridStateString(griddyn::GridDynSimulation::GridState state) noexcept
{
    switch (state) {
        case GridDynSimulation::GridState::STARTUP:
            return "startup";
        case GridDynSimulation::GridState::INITIALIZED:
            return "initialized";
        case GridDynSimulation::GridState::POWERFLOW_COMPLETE:
            return "powerflow_complete";
        case GridDynSimulation::GridState::DYNAMIC_INITIALIZED:
            return "dynamic init";
        case GridDynSimulation::GridState::DYNAMIC_PARTIAL:
            return "dynamic partial";
        case GridDynSimulation::GridState::DYNAMIC_COMPLETE:
            return "dynamic complete";
        case GridDynSimulation::GridState::GD_ERROR:
            return "error";
        case GridDynSimulation::GridState::HALTED:
            return "halted";
        default:
            return "unknown";
    }
}
std::ostream& operator<<(std::ostream& output, griddyn::GridDynSimulation::GridState state)
{
    output << gridStateString(state);
    return output;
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
    delete ld1;
    delete ld2;
}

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

void printBusResultDeviations(const std::vector<double>& firstVoltages,
                              const std::vector<double>& secondVoltages,
                              const std::vector<double>& firstAngles,
                              const std::vector<double>& secondAngles)
{
    for (size_t kk = 0; kk < firstVoltages.size(); ++kk) {
        if ((std::abs(firstVoltages[kk] - secondVoltages[kk]) > 0.0001) ||
            (std::abs(firstAngles[kk] - secondAngles[kk]) > 0.0001)) {
            std::cout << "Bus " << kk + 1 << "::" << firstVoltages[kk] << "vs."
                      << secondVoltages[kk] << "::" << firstAngles[kk] * 180.0 / kPI << "vs."
                      << secondAngles[kk] * 180.0 / kPI
                      << "::" << firstVoltages[kk] - secondVoltages[kk] << ','
                      << (firstAngles[kk] - secondAngles[kk]) * 180.0 / kPI << "\n";
        }
    }
}
