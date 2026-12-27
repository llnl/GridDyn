/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "fileInput/fileInput.h"
#include "griddyn/GridDynSimulation.h"
#include <iosfwd>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

// #define WINDOWS_MEMORY_DEBUG

#ifdef WINDOWS_MEMORY_DEBUG
#    ifdef WIN32
#        define _CRTDBG_MAP_ALLOC
#        include <crtdbg.h>
#        include <stdlib.h>

#    endif
#endif

#ifndef GRIDDYN_TEST_DIRECTORY
#    define GRIDDYN_TEST_DIRECTORY "./test_files/"
#endif

#define IEEE_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/IEEE_test_cases/"
#define MATLAB_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/matlab_test_files/"
#define OTHER_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/other_test_cases/"

static const char ieee_test_directory[] = GRIDDYN_TEST_DIRECTORY "/IEEE_test_cases/";
static const char matlab_test_directory[] = GRIDDYN_TEST_DIRECTORY "/matlab_test_files/";
static const char other_test_directory[] = GRIDDYN_TEST_DIRECTORY "/other_test_cases/";

namespace griddyn {
class GridLoad;
class SolverMode;
}  // namespace griddyn

struct GridDynSimulationTestFixture {
    GridDynSimulationTestFixture();
    GridDynSimulationTestFixture(const GridDynSimulationTestFixture&) = delete;
    ~GridDynSimulationTestFixture();
    GridDynSimulationTestFixture& operator=(const GridDynSimulationTestFixture&) = delete;

    std::unique_ptr<griddyn::GridDynSimulation> gds;
    std::unique_ptr<griddyn::GridDynSimulation> gds2;

    void simpleRunTestXML(const std::string& fileName);
    void runTestXML(const std::string& fileName, griddyn::GridDynSimulation::GridState finalState);
    void detailedStageCheck(const std::string& fileName,
                            griddyn::GridDynSimulation::GridState finalState);
    void simpleStageCheck(const std::string& fileName,
                          griddyn::GridDynSimulation::GridState finalState);
    void dynamicInitializationCheck(const std::string& fileName);

    void checkState(griddyn::GridDynSimulation::GridState state) const;
    void requireState(griddyn::GridDynSimulation::GridState state) const;
    void checkState2(griddyn::GridDynSimulation::GridState state) const;
    void requireState2(griddyn::GridDynSimulation::GridState state) const;
};

struct GridLoadTestFixture {
    GridLoadTestFixture();
    GridLoadTestFixture(const GridLoadTestFixture&) = delete;
    ~GridLoadTestFixture();
    GridLoadTestFixture& operator=(const GridLoadTestFixture&) = delete;

    griddyn::GridLoad* ld1 = nullptr;
    griddyn::GridLoad* ld2 = nullptr;
};

struct GlobalConfig {
    GlobalConfig() = default;
    ~GlobalConfig() = default;
};

std::ostream& operator<<(std::ostream& output, griddyn::GridDynSimulation::GridState state);

std::string_view gridStateString(griddyn::GridDynSimulation::GridState state) noexcept;

void checkStates(griddyn::GridDynSimulation::GridState state1,
                 griddyn::GridDynSimulation::GridState state2);

void requireStates(griddyn::GridDynSimulation::GridState state1,
                   griddyn::GridDynSimulation::GridState state2);

int runJacobianCheck(std::unique_ptr<griddyn::GridDynSimulation>& gds,
                     const griddyn::SolverMode& sMode,
                     bool checkRequired = true);

int runJacobianCheck(std::unique_ptr<griddyn::GridDynSimulation>& gds,
                     const griddyn::SolverMode& sMode,
                     double tol,
                     bool checkRequired = true);

int runResidualCheck(std::unique_ptr<griddyn::GridDynSimulation>& gds,
                     const griddyn::SolverMode& sMode,
                     bool checkRequired = true);

int runResidualCheck(std::unique_ptr<griddyn::GridDynSimulation>& gds,
                     const griddyn::SolverMode& sMode,
                     double tolerance,
                     bool checkRequired = true);

int runDerivativeCheck(std::unique_ptr<griddyn::GridDynSimulation>& gds,
                       const griddyn::SolverMode& sMode,
                       bool checkRequired = true);

int runAlgebraicCheck(std::unique_ptr<griddyn::GridDynSimulation>& gds,
                      const griddyn::SolverMode& sMode,
                      bool checkRequired = true);

void printBusResultDeviations(const std::vector<double>& firstVoltages,
                              const std::vector<double>& secondVoltages,
                              const std::vector<double>& firstAngles,
                              const std::vector<double>& secondAngles);
