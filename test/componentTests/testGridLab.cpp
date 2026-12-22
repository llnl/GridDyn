/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "coupling/GhostSwingBusManager.h"
#include "griddyn/loads/ApproximatingLoad.h"
#include "griddyn/loads/GridLabDLoad.h"
#include "griddyn/loads/ZipLoad.h"
#include "griddyn/primary/AcBus.h"
#include <cstdio>
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <string_view>

#define GRIDLAB_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/gridlabD_tests/"

using namespace griddyn;

class GridLabTests: public GridDynSimulationTestFixture, public ::testing::Test {};

TEST(GridLabCouplingTests, DummyFeedersMatchConstantLinearAndZipFits)
{
    auto manager = GhostSwingBusManager::instance();
    GhostSwingBusManager::setDebug(false);
    constexpr double voltage = 0.9;
    constexpr double multiplier = 1.5;
    for (const auto* detail : {"single", "linear", "zip", "lineartriple"}) {
        SCOPED_TRACE(detail);
        const bool quadratic = std::string_view(detail) == "zip";
        const bool constant = std::string_view(detail) == "single";
        AcBus bus;
        bus.set("basevoltage", 13.8, units::kV);
        bus.setVoltageAngle(voltage, 0.0);
        auto* load = new loads::GridLabDLoad;
        bus.add(load);
        load->set("file0", "dummy1.glm");
        load->set("file1", "dummy2.glm");
        load->set("workdir0", ".");
        load->set("workdir1", ".");
        load->set("workdir", ".");
        load->set("detail", detail);
        load->set("mode", "trigger");
        load->set("pflow", "full");
        load->set("multiplier", multiplier);
        load->set("spread", 0.02);
        EXPECT_EQ(load->mpiCount(), 2);
        for (double power : {0.2, 0.3}) {
            auto* dummy = new ZipLoad(power, power / 2.0);
            dummy->set("ip", 0.1);
            dummy->set("iq", 0.05);
            if (quadratic) {
                dummy->set("yp", 0.15);
                dummy->set("yq", 0.1);
            }
            load->add(dummy);
        }
        const std::unique_ptr<CoreObject> clone(load->clone());
        auto* cloned = dynamic_cast<loads::GridLabDLoad*>(clone.get());
        ASSERT_NE(cloned, nullptr);
        EXPECT_EQ(cloned->mpiCount(), 2);
        EXPECT_DOUBLE_EQ(cloned->get("multiplier"), multiplier);

        load->pFlowInitializeA(0.0, 0);
        load->pFlowInitializeB();
        const auto realPower = [&](double testVoltage) {
            return multiplier *
                (0.5 + (0.2 * testVoltage) + (quadratic ? 0.3 * testVoltage * testVoltage : 0.0));
        };
        const auto reactivePower = [&](double testVoltage) {
            return multiplier *
                (0.25 + (0.1 * testVoltage) + (quadratic ? 0.2 * testVoltage * testVoltage : 0.0));
        };
        EXPECT_NEAR(load->getRealPower(voltage), realPower(voltage), 1e-9);
        EXPECT_NEAR(load->getReactivePower(voltage), reactivePower(voltage), 1e-9);
        EXPECT_NEAR(load->get("ip"), constant ? 0.0 : multiplier * 0.2, 1e-9);
        EXPECT_NEAR(load->get("yp"), quadratic ? multiplier * 0.3 : 0.0, 1e-9);
        EXPECT_NEAR(load->get("iq"), constant ? 0.0 : multiplier * 0.1, 1e-9);
        EXPECT_NEAR(load->get("yq"), quadratic ? multiplier * 0.2 : 0.0, 1e-9);

        constexpr double updatedVoltage = 0.96;
        bus.setVoltageAngle(updatedVoltage, 0.0);
        const IOdata inputs{updatedVoltage, 0.0, 1.0};
        StateData data(2.0);
        load->preEx(inputs, data, cPflowSolverMode);
        load->updateLocalCache(inputs, data, cPflowSolverMode);
        EXPECT_NEAR(load->getRealPower(updatedVoltage), realPower(updatedVoltage), 1e-9);
        EXPECT_NEAR(load->getReactivePower(updatedVoltage), reactivePower(updatedVoltage), 1e-9);

        load->dynInitializeA(2.0, 0);
        load->setRootOffset(0, cDaeSolverMode);
        double root = 0.0;
        load->rootTest(inputs, data, &root, cDaeSolverMode);
        EXPECT_GT(root, 0.0);
        bus.setVoltageAngle(1.03, 0.0);
        EXPECT_EQ(load->rootCheck({1.03, 0.0, 1.0}, data, cDaeSolverMode, CheckLevel::FULL_CHECK),
                  ChangeCode::PARAMETER_CHANGE);
        EXPECT_NEAR(load->getRealPower(1.03), realPower(1.03), 1e-9);
        EXPECT_NEAR(load->getReactivePower(1.03), reactivePower(1.03), 1e-9);
        EXPECT_EQ(load->rootCheck({1.03, 0.0, 1.0}, data, cDaeSolverMode, CheckLevel::FULL_CHECK),
                  ChangeCode::NO_CHANGE);
    }
    manager->endSimulation();
}

TEST_F(GridLabTests, GridlabTest1)
{
    int argc = 0;
    GhostSwingBusManager::initialize(&argc, nullptr);
    GhostSwingBusManager::setDebug(false);
    std::string fileName = std::string(GRIDLAB_TEST_DIRECTORY "Simple_3Bus_mod.xml");
    gds = readSimXMLFile(fileName);
    requireState(GridDynSimulation::GridState::STARTUP);

    int glb = gds->countMpiObjects();
    EXPECT_EQ(glb, 1);

    gds->pFlowInitialize();
    requireState(GridDynSimulation::GridState::INITIALIZED);

    gds->powerflow();
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    auto* load = static_cast<ZipLoad*>(gds->find("bus2::gload1"));

    ASSERT_NE(load, nullptr);
    double val = load->get("p");
    EXPECT_NEAR(val, 0.9, (std::abs(0.9) * 1e-4) + 1e-12);
    val = load->get("yp");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("yq");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("ip");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("iq");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("q");
    EXPECT_NEAR(val, 0.27, (std::abs(0.27) * 1e-4) + 1e-12);

    GhostSwingBusManager::instance()->endSimulation();
}

TEST_F(GridLabTests, GridlabTest2)
{
    int argc = 0;
    GhostSwingBusManager::initialize(&argc, nullptr);
    GhostSwingBusManager::setDebug(false);
    std::string fileName = std::string(GRIDLAB_TEST_DIRECTORY "Simple_3Bus_mod3x.xml");
    gds = readSimXMLFile(fileName);
    requireState(GridDynSimulation::GridState::STARTUP);

    int glb = gds->countMpiObjects();
    EXPECT_EQ(glb, 3);

    gds->pFlowInitialize();
    requireState(GridDynSimulation::GridState::INITIALIZED);

    gds->powerflow();
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    auto* load = static_cast<ZipLoad*>(gds->find("bus2::gload2"));

    // P = 0.27 Q = -0.1 Ir = 0.34 Iq = -0.13
    ASSERT_NE(load, nullptr);
    double val = load->get("p");
    EXPECT_NEAR(val, 0.3, (std::abs(0.3) * 1e-4) + 1e-12);
    val = load->get("yp");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("yq");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("ip");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("iq");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("q");
    EXPECT_NEAR(val, 0.09, (std::abs(0.09) * 1e-4) + 1e-12);

    gds->run(30.0);
    GhostSwingBusManager::instance()->endSimulation();
}

TEST_F(GridLabTests, GridlabTest3)
{
    int argc = 0;
    GhostSwingBusManager::initialize(&argc, nullptr);
    GhostSwingBusManager::setDebug(false);
    std::string fileName = std::string(GRIDLAB_TEST_DIRECTORY "Simple_3Bus_mod3x_current.xml");
    gds = readSimXMLFile(fileName);
    requireState(GridDynSimulation::GridState::STARTUP);

    int glb = gds->countMpiObjects();
    EXPECT_EQ(glb, 3);

    gds->pFlowInitialize();
    requireState(GridDynSimulation::GridState::INITIALIZED);

    gds->powerflow();
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    auto* load = static_cast<ZipLoad*>(gds->find("bus2::gload2"));

    // P = 0.27 Q = -0.1 Ir = 0.34 Iq = -0.13
    ASSERT_NE(load, nullptr);
    double val = load->get("p");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("yp");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("yq");
    EXPECT_NEAR(val, 0.0, 1e-6);
    val = load->get("ip");
    EXPECT_NEAR(val, 0.3, (std::abs(0.3) * 1e-4) + 1e-12);
    val = load->get("iq");
    EXPECT_NEAR(val, 0.09, (std::abs(0.09) * 1e-4) + 1e-12);
    val = load->get("q");
    EXPECT_NEAR(val, 0.0, 1e-6);

    gds->run(30.0);
    GhostSwingBusManager::instance()->endSimulation();
}

TEST_F(GridLabTests, TestGridlabArray)
{
    // test the define functionality
    int argc = 0;
    std::string fileName = std::string(GRIDLAB_TEST_DIRECTORY "Simple_3Bus_mod3x_mix_scale.xml");
    GhostSwingBusManager::initialize(&argc, nullptr);
    GhostSwingBusManager::setDebug(false);
    ReaderInfo readerInfo;
    readerInfo.keepdefines = true;
    gds = readSimXMLFile(fileName, &readerInfo);
    requireState(GridDynSimulation::GridState::STARTUP);

    int glb = gds->countMpiObjects();
    int cnt = 60;
    std::string defineValue = readerInfo.checkDefines("garraySize");
    if (defineValue != "garraySize") {
        cnt = 3 * std::stoi(defineValue);
    }
    defineValue = readerInfo.checkDefines("outerSize");
    if (defineValue != "outerSize") {
        cnt = cnt * std::stoi(defineValue);
    }
    EXPECT_EQ(glb, cnt);
    gds->powerflow();
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    gds->run();
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);
}
