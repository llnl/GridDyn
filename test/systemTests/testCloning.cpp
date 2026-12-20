/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "gmlc/utilities/vectorOps.hpp"
#include "griddyn/GridBus.h"
#include "griddyn/primary/AcBus.h"
#include "griddyn/primary/DcBus.h"
#include "griddyn/simulation/Diagnostics.h"
#include "griddyn/solvers/SolverInterface.h"
#include "utilities/Hdf5DataFile.h"
#include "utilities/MatrixDataSparse.hpp"
#include <cstdio>
#include <filesystem>
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <vector>
// test case for CoreObject object

static const char clone_test_directory[] = GRIDDYN_TEST_DIRECTORY "/clone_tests/";

using namespace griddyn;
using gmlc::utilities::countDiffs;

class CloneTests: public GridDynSimulationTestFixture, public ::testing::Test {};

TEST(SimulationDiagnosticTests, ObjectEquivalenceReportsHierarchyDifferences)
{
    GridArea original("area");
    GridArea equivalent("area");
    GridArea missing("area");
    GridArea wrongType("area");
    original.add(new AcBus("bus"));
    equivalent.add(new AcBus("bus"));
    missing.add(new AcBus("other"));
    wrongType.add(new DcBus("bus"));
    GridArea empty("area");
    GridArea differentName("otherArea");

    testing::internal::CaptureStdout();
    EXPECT_TRUE(checkObjectEquivalence(&original, &equivalent));
    EXPECT_TRUE(checkObjectEquivalence(&original, &original));
    EXPECT_FALSE(checkObjectEquivalence(nullptr, &original));
    EXPECT_FALSE(checkObjectEquivalence(&original, original.getBus(0)));
    EXPECT_FALSE(checkObjectEquivalence(&original, &differentName));
    EXPECT_FALSE(checkObjectEquivalence(&original, &empty));
    EXPECT_FALSE(checkObjectEquivalence(&original, &missing));
    EXPECT_FALSE(checkObjectEquivalence(&original, &wrongType));
    EXPECT_TRUE(checkObjectEquivalence(original.getBus(0), equivalent.getBus(0)));
    const auto output = testing::internal::GetCapturedStdout();
    EXPECT_NE(output.find("at least one object is null"), std::string::npos);
    EXPECT_NE(output.find("different number of subobjects"), std::string::npos);
    EXPECT_NE(output.find("does not have a subobject named bus"), std::string::npos);
    EXPECT_NE(output.find("not matching type"), std::string::npos);
}

TEST(SimulationDiagnosticTests, PowerFlowStateAndJacobianReports)
{
    auto simulation = readSimXMLFile(GRIDDYN_TEST_DIRECTORY "/pFlow_tests/two_bus_example.xml");
    const auto& mode = cPflowSolverMode;
    EXPECT_EQ(residualCheck(simulation.get(), mode), -1);
    EXPECT_EQ(algebraicCheck(simulation.get(), 0.0, mode), -1);
    EXPECT_EQ(derivativeCheck(simulation.get(), 0.0, mode), -1);
    ASSERT_EQ(simulation->pFlowInitialize(), 0);

    testing::internal::CaptureStdout();
    EXPECT_GT(residualCheck(simulation.get(), mode, -1.0, true), 0);
    EXPECT_GT(algebraicCheck(simulation.get(), 0.0, mode, -1.0, true), 0);
    const auto initialReport = testing::internal::GetCapturedStdout();
    EXPECT_NE(initialReport.find("non zero resid"), std::string::npos);
    EXPECT_NE(initialReport.find("mismatching updates"), std::string::npos);
    ASSERT_EQ(simulation->powerflow(), 0);
    EXPECT_EQ(residualCheck(simulation.get(), mode), 0);
    EXPECT_NEAR(checkResid(simulation.get(), 0.0, mode).first, 0.0, 1e-5);

    const auto solver = simulation->getSolverInterface(mode);
    MatrixDataSparse<double> jacobian;
    jacobian.setRowLimit(solver->size());
    jacobian.setColLimit(solver->size());
    ASSERT_EQ(simulation->jacobianFunction(0.0, solver->stateData(), nullptr, jacobian, 1.0, mode),
              0);
    jacobian.compact();
    ASSERT_GT(jacobian.size(), 0);
    testing::internal::CaptureStdout();
    printStateSizes(simulation.get(), mode);
    jacobianAnalysis(jacobian, simulation.get(), mode, 2);
    const auto report = testing::internal::GetCapturedStdout();
    EXPECT_NE(report.find("bus1::"), std::string::npos);
    EXPECT_NE(report.find("bus2::"), std::string::npos);
    EXPECT_NE(report.find("ssize="), std::string::npos);
    EXPECT_NE(report.find("NNZ"), std::string::npos);
}

TEST(SimulationDiagnosticTests, SmallConvergenceSweepsRecordSamplesAndRestoreState)
{
    const auto file = std::filesystem::temp_directory_path() / "griddyn_diagnostic_sweep.h5";
    for (int sweepMode : {0, 1, 2, 3}) {
        SCOPED_TRACE(sweepMode);
        auto simulation =
            readSimXMLFile(GRIDDYN_TEST_DIRECTORY "/pFlow_tests/two_bus_dynamic_example.xml");
        ASSERT_EQ(simulation->dynInitialize(), 0);
        const auto& mode = cDaeSolverMode;
        auto solver = simulation->getSolverInterface(mode);
        const std::vector<double> original(solver->stateData(),
                                           solver->stateData() + solver->size());
        const auto printLevel = solver->get("printlevel");
        dynamicSolverConvergenceTest(simulation.get(), mode, file.string(), 2, sweepMode);
        EXPECT_EQ(std::vector<double>(solver->stateData(), solver->stateData() + solver->size()),
                  original);
        EXPECT_DOUBLE_EQ(solver->get("printlevel"), printLevel);
        {
            utilities::Hdf5DataFile output(file.string(),
                                           utilities::Hdf5DataFile::OpenMode::READ_ONLY);
            const auto records = output.readRecords();
            ASSERT_GE(records.size(), 2);
            EXPECT_EQ(records[0].code, 10U);
            EXPECT_EQ(records[1].code, 11U);
            EXPECT_EQ(output.readValues(records[0]).size(), 2U);
            EXPECT_EQ(output.readValues(records[1]).size(), original.size());
            if (sweepMode != 3) {
                EXPECT_GT(records.size(), 2);
                EXPECT_EQ(records[2].code, 0U);
                EXPECT_EQ(output.readValues(records[2]).size(), original.size());
            }
        }
        std::filesystem::remove(file);
    }
}

TEST_F(CloneTests, RawRemoteVoltageGroupCloneUsesItsOwnRegulatedBus)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(gds,
                             std::string(GRIDDYN_TEST_DIRECTORY) +
                                 "/input_tests/raw_remote_voltage_group.raw"));
    gds2 = std::unique_ptr<GridDynSimulation>(static_cast<GridDynSimulation*>(gds->clone()));
    gds = nullptr;

    auto* regulatedBus = dynamic_cast<AcBus*>(gds2->findByUserID("bus", 2));
    ASSERT_NE(regulatedBus, nullptr);
    ASSERT_EQ(gds2->pFlowInitialize(), 0);
    ASSERT_EQ(regulatedBus->voltageControlCount(), 3);
    ASSERT_EQ(gds2->powerflow(), 0);
    EXPECT_NEAR(static_cast<GridBus*>(regulatedBus)->getVoltage(), 1.04, 2e-4);
}

TEST_F(CloneTests, CloningTest1)
{
    const std::string fileName = GRIDDYN_TEST_DIRECTORY "/pFlow_tests/two_bus_example.xml";
    gds = readSimXMLFile(fileName);
    gds->consolePrintLevel = PrintLevel::NO_PRINT;

    gds2 = std::unique_ptr<GridDynSimulation>(static_cast<GridDynSimulation*>(gds->clone()));
    gds->powerflow();
    ASSERT_EQ(gds->currentProcessState(), GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    gds2->powerflow();
    ASSERT_EQ(gds2->currentProcessState(), GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    std::vector<double> originalVoltages;
    std::vector<double> clonedVoltages;
    gds->getVoltage(originalVoltages);
    gds2->getVoltage(clonedVoltages);
    auto diffc = countDiffs(originalVoltages, clonedVoltages, 0.0000001);
    EXPECT_EQ(diffc, 0U);
}

TEST_F(CloneTests, CloningTest2)
{
    const std::string fileName = GRIDDYN_TEST_DIRECTORY "/dyn_tests1/test_griddyn39.xml";
    gds = readSimXMLFile(fileName);
    gds->consolePrintLevel = PrintLevel::NO_PRINT;

    gds2 = std::unique_ptr<GridDynSimulation>(static_cast<GridDynSimulation*>(gds->clone()));
    gds->powerflow();
    ASSERT_EQ(gds->currentProcessState(), GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    gds2->powerflow();
    ASSERT_EQ(gds2->currentProcessState(), GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    std::vector<double> originalVoltages;
    std::vector<double> clonedVoltages;
    gds->getVoltage(originalVoltages);
    gds2->getVoltage(clonedVoltages);
    auto diffc = countDiffs(originalVoltages, clonedVoltages, 0.0000001);
    EXPECT_EQ(diffc, 0U);
}

/* clone test 3 has an approximation in the solver that should get cloned over to powerflow 2*/
TEST_F(CloneTests, CloningTestSolverApprox)
{
    std::string fileName = std::string(clone_test_directory) + "clone_test3.xml";
    gds = readSimXMLFile(fileName);
    gds->consolePrintLevel = PrintLevel::NO_PRINT;

    gds2 = std::unique_ptr<GridDynSimulation>(static_cast<GridDynSimulation*>(gds->clone()));
    gds->powerflow();
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    checkState2(GridDynSimulation::GridState::STARTUP);
    gds2->powerflow();
    requireState2(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    std::vector<double> originalVoltages;
    std::vector<double> clonedVoltages;
    gds->getVoltage(originalVoltages);
    gds2->getVoltage(clonedVoltages);
    auto diffc = countDiffs(originalVoltages, clonedVoltages, 0.0000001);
    EXPECT_EQ(diffc, 0U);

    auto obj = gds2->find("bus3::load3");

    auto obj2 = gds->find("bus3::load3");
    EXPECT_NE(obj->getID(), obj2->getID());
    obj->set("q+", 0.4);

    gds->powerflow();
    gds2->powerflow();

    gds2->getVoltage(clonedVoltages);
    diffc = countDiffs(originalVoltages, clonedVoltages, 0.0000001);
    EXPECT_GT(diffc, 0U);

    gds->getVoltage(originalVoltages);
    diffc = countDiffs(originalVoltages, clonedVoltages, 0.0000001);
    EXPECT_GT(diffc, 0U);

    obj->set("q+", -0.3);
    // ensure there is no connection with the previous simulation object
    auto ret = gds2->powerflow();
    EXPECT_EQ(ret, FUNCTION_EXECUTION_SUCCESS);
}

TEST_F(CloneTests, CloningTestEvents)
{
    std::string fileName = std::string(clone_test_directory) + "test_griddyn39_events.xml";
    gds = readSimXMLFile(fileName);

    gds2 = std::unique_ptr<GridDynSimulation>(static_cast<GridDynSimulation*>(gds->clone()));

    EXPECT_EQ(gds->getInt("eventcount"), gds2->getInt("eventcount"));
    EXPECT_EQ(gds->getInt("relaycount"), gds2->getInt("relaycount"));

    gds->pFlowInitialize();
    gds2->pFlowInitialize();

    std::vector<double> originalVoltages;
    std::vector<double> clonedVoltages;
    auto cnt1 = gds->getVoltage(originalVoltages);
    auto cnt2 = gds2->getVoltage(clonedVoltages);
    EXPECT_EQ(cnt1, cnt2);

    auto diffc = countDiffs(originalVoltages, clonedVoltages, 0.0000001);
    EXPECT_EQ(diffc, 0U);

    auto res = checkObjectEquivalence(gds.get(), gds2.get(), true);
    ASSERT_TRUE(res);

    /** get the event objects and make sure they are independent*/
    std::vector<CoreObject*> obj1;
    std::vector<CoreObject*> obj2;
    gds->getEventObjects(obj1);
    gds2->getEventObjects(obj2);
    ASSERT_EQ(obj1.size(), obj2.size());
    for (size_t ii = 0; ii < obj1.size(); ++ii) {
        EXPECT_NE(obj1[ii]->getID(), obj2[ii]->getID());
    }
    // check the event timing
    EXPECT_EQ(gds->getEventTime(), gds2->getEventTime());
    // run the simulations
    gds2->run();
    gds->run();
    checkStates(gds->currentProcessState(), gds2->currentProcessState());

    cnt1 = gds->getVoltage(originalVoltages);
    cnt2 = gds2->getVoltage(clonedVoltages);
    EXPECT_EQ(cnt1, cnt2);

    diffc = countDiffs(originalVoltages, clonedVoltages, 0.0000001);
    EXPECT_EQ(diffc, 0U);
}
