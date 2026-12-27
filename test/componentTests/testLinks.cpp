/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "fileInput/fileInput.h"
#include "gmlc/utilities/vectorOps.hpp"
#include "griddyn/GridBus.h"
#include "griddyn/events/Event.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/links/Subsystem.h"
#include "griddyn/links/ThreeWindingTransformer.h"
#include "griddyn/primary/AcBus.h"
#include "griddyn/simulation/Contingency.h"
#include "griddyn/simulation/Diagnostics.h"
#include <cmath>
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// #include <crtdbg.h>
//  test case for link objects

#define LINK_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/link_tests/"

using namespace griddyn;

class LinkTests: public GridDynSimulationTestFixture, public ::testing::Test {};

namespace {
// Supply terminal connections and the power cache supplied by a derived subsystem model.
class TwoTerminalSubsystem: public Subsystem {
  public:
    TwoTerminalSubsystem(GridBus* first, GridBus* second): Subsystem("test_subsystem")
    {
        auto* line = new AcLine(0.01, 0.1, "internal_line");
        add(line);
        terminalLink[0] = line;
        terminalLink[1] = line;
        updateBus(first, 1);
        updateBus(second, 2);
        Pout = {0.3, -0.29};
        Qout = {0.4, -0.38};
    }
};
}  // namespace

TEST(SubsystemTests, ConvertsTerminalPowerCacheToElectricalMeasurements)
{
    AcBus sending("sending");
    AcBus receiving("receiving");
    sending.set("v", 1.0);
    receiving.set("v", 0.9);
    sending.set("angle", 0.2);
    receiving.set("angle", 0.1);
    TwoTerminalSubsystem system(&sending, &receiving);
    const double voltage = sending.getVoltage();
    EXPECT_NEAR(system.getAngle(), 0.1, 1e-12);
    EXPECT_NEAR(system.getAngle(nullptr, cLocalSolverMode), 0.1, 1e-12);
    EXPECT_NEAR(system.getCurrent(), 0.5 / voltage, 1e-12);
    EXPECT_NEAR(system.getRealCurrent(), 0.3 / voltage, 1e-12);
    EXPECT_NEAR(system.getImagCurrent(), 0.4 / voltage, 1e-12);
    EXPECT_NEAR(system.getRealImpedance(), voltage * voltage * 0.3 / 0.25, 1e-12);
    EXPECT_NEAR(system.getImagImpedance(), -voltage * voltage * 0.4 / 0.25, 1e-12);
    EXPECT_NEAR(system.getTotalImpedance(), voltage * voltage / 0.5, 1e-12);
    EXPECT_NEAR(system.getCurrent(receiving.getID()), std::hypot(0.29, 0.38) / 0.9, 1e-12);
    EXPECT_EQ(system.getRealPower(receiving.getID()), -0.29);
    EXPECT_EQ(system.getReactivePower(receiving.getID()), -0.38);
    EXPECT_EQ(system.getOutputs(2, emptyStateData, cLocalSolverMode), (IOdata{-0.29, -0.38}));
    constexpr id_type_t absentTerminal = 9999999;
    EXPECT_DOUBLE_EQ(system.getCurrent(absentTerminal), 0.0);
    EXPECT_DOUBLE_EQ(system.getRealCurrent(absentTerminal), 0.0);
    EXPECT_DOUBLE_EQ(system.getImagCurrent(absentTerminal), 0.0);
    EXPECT_EQ(system.getRealImpedance(absentTerminal), kBigNum);
    EXPECT_EQ(system.getImagImpedance(absentTerminal), kBigNum);
    EXPECT_EQ(system.getTotalImpedance(absentTerminal), kBigNum);
    EXPECT_FALSE(system.switchTest(3));
    EXPECT_EQ(system.fixRealPower(0.1, 3, 1), 0);
    EXPECT_EQ(system.fixPower(0.1, 0.1, 3, 1), 0);
    EXPECT_EQ(system.getLink(0)->getBus(1), &sending);
    EXPECT_EQ(system.getLink(0)->getBus(2), &receiving);
    const auto lineSwitch = system.getLink(0)->switchTest(1);
    EXPECT_EQ(system.switchTest(1), lineSwitch);
    system.switchMode(1, !lineSwitch);
    EXPECT_EQ(system.switchTest(1), system.getLink(0)->switchTest(1));
    EXPECT_EQ(system.switchTest(), system.getLink(0)->switchTest());
}

TEST(LinkRatingTests, ReportsOverloadsAtEitherTerminalAndSelectsTransferLimit)
{
    GridBus sending;
    GridBus receiving;
    sending.setVoltageAngle(1.0, 0.1);
    receiving.setVoltageAngle(0.8, -0.2);
    Link line;
    line.updateBus(&sending, 1);
    line.updateBus(&receiving, 2);
    line.set("pset", 0.8);
    line.set("lossfraction", 0.05);
    line.set("ratinga", 0.85);
    line.set("ratingb", 0.9);
    line.set("erating", 0.92);
    line.updateLocalCache();
    EXPECT_NEAR(line.getCurrent(1), 0.8, 1e-12);
    EXPECT_NEAR(line.getCurrent(2), 0.95, 1e-12);
    EXPECT_DOUBLE_EQ(line.getMaxTransfer(), 0.92);
    EXPECT_NEAR(line.remainingCapacity(), 0.12, 1e-12);

    std::vector<Violation> violations;
    line.pFlowCheck(violations);
    ASSERT_EQ(violations.size(), 3U);
    EXPECT_EQ(violations[0].violationCode, MVA_EXCEED_RATING_A);
    EXPECT_EQ(violations[1].violationCode, MVA_EXCEED_RATING_B);
    EXPECT_EQ(violations[2].violationCode, MVA_EXCEED_ERATING);
    EXPECT_NEAR(violations[0].level, 0.95, 1e-12);
    EXPECT_DOUBLE_EQ(violations[0].limit, 0.85);
    EXPECT_NEAR(violations[0].percentViolation, (0.95 - 0.85) / 0.85 * 100.0, 1e-12);
    line.set("erating", 0.0);
    EXPECT_DOUBLE_EQ(line.getMaxTransfer(), 0.9);
    line.set("ratingb", 0.0);
    EXPECT_DOUBLE_EQ(line.getMaxTransfer(), 0.85);
    line.set("ratinga", 0.0);
    EXPECT_DOUBLE_EQ(line.getMaxTransfer(), kBigNum);
    EXPECT_DOUBLE_EQ(line.getBusAngle(1), 0.1);
    EXPECT_DOUBLE_EQ(line.getBusAngle(2), -0.2);
    EXPECT_DOUBLE_EQ(line.getBusAngle(emptyStateData, cLocalSolverMode, 2), -0.2);
    EXPECT_DOUBLE_EQ(line.getBusAngle(999999), kNullVal);
    line.disconnect();
    EXPECT_DOUBLE_EQ(line.getMaxTransfer(), 0.0);
}

TEST_F(LinkTests, TextStatusDistinguishesEnablementFromConnectivity)
{
    GridComponent component;
    for (const auto* status : {"off", "out", "disabled", "false"}) {
        component.enable();
        component.set("status", status);
        EXPECT_FALSE(component.isEnabled()) << status;
    }
    for (const auto* status : {"on", "in", "enabled", " TRUE "}) {
        component.disable();
        component.set("status", status);
        EXPECT_TRUE(component.isEnabled()) << status;
    }
    component.set("status", "disconnected");
    EXPECT_FALSE(component.isConnected());
    EXPECT_TRUE(component.isEnabled());
    EXPECT_THROW(component.set("status", "invalid"), InvalidParameterValue);
    component.set("status", "connected");
    EXPECT_TRUE(component.isConnected());

    GridBus busOne;
    GridBus busTwo;
    AcLine line(0.005, 0.2);
    line.updateBus(&busOne, 1);
    line.updateBus(&busTwo, 2);
    line.set("status", "open");
    EXPECT_FALSE(line.isConnected());
    line.set("status", "closed");
    EXPECT_TRUE(line.isConnected());
    line.set("status", "false");
    EXPECT_FALSE(line.isEnabled());
    line.set("status", "true");
    EXPECT_TRUE(line.isEnabled());
    EXPECT_THROW(line.set("status", "unknown"), InvalidParameterValue);
}

TEST_F(LinkTests, NetworkCheckAggregatesUnservedIslandReports)
{
    gds = std::make_unique<GridDynSimulation>();
    gds->consolePrintLevel = PrintLevel::SUMMARY;

    auto* slackBus = new AcBus("slack");
    slackBus->set("type", "slk");
    gds->add(slackBus);

    std::vector<AcBus*> unservedBuses;
    for (int index = 0; index < 4; ++index) {
        auto* bus = new AcBus("unserved_" + std::to_string(index));
        bus->set("load p", 0.1);
        gds->add(bus);
        unservedBuses.push_back(bus);
    }

    std::vector<std::string> logMessages;
    gds->setLogger(
        [&logMessages](int, const std::string& message) { logMessages.push_back(message); });
    const int networkCheckStatus = gds->checkNetwork(GridDynSimulation::NetworkCheckType::FULL);

    EXPECT_EQ(networkCheckStatus, 0);
    const auto summary =
        "Automatically disconnected 4 buses across 4 networks without a SLK or PV bus";
    EXPECT_EQ(std::count_if(logMessages.begin(),
                            logMessages.end(),
                            [](const auto& message) {
                                return message.find("no SLK or PV bus found") != std::string::npos;
                            }),
              0);
    EXPECT_EQ(std::count_if(logMessages.begin(),
                            logMessages.end(),
                            [summary](const auto& message) {
                                return message.find(summary) != std::string::npos;
                            }),
              1);
    for (const auto* bus : unservedBuses) {
        EXPECT_FALSE(bus->isConnected());
    }
}

TEST_F(LinkTests, LinkTest1Simple)
{
    // test a bunch of different link parameters to make sure all the solve properly
    std::string fileName = std::string(LINK_TEST_DIRECTORY "link_test1.xml");

    gds = readSimXMLFile(fileName);
    EXPECT_EQ(readerConfig::warnCount, 0);
    gds->powerflow();
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    std::vector<double> voltages;
    gds->getVoltage(voltages);

    EXPECT_TRUE(
        std::all_of(voltages.begin(), voltages.end(), [](double value) { return (value > 0.95); }));
}

TEST_F(LinkTests, ThreeWindingTransformerSolves)
{
    gds = std::make_unique<GridDynSimulation>();
    auto* source = new AcBus("source");
    auto* loadA = new AcBus("load_a");
    auto* loadB = new AcBus("load_b");
    source->set("type", "slk");
    source->set("p", 0.8);
    loadA->set("load p", 0.4);
    loadA->set("load q", 0.1);
    loadB->set("load p", 0.3);
    loadB->set("load q", 0.08);
    gds->add(source);
    gds->add(loadA);
    gds->add(loadB);

    auto* transformer = new links::ThreeWindingTransformer("three_winding");
    transformer->updateBus(source, 1);
    transformer->updateBus(loadA, 2);
    transformer->updateBus(loadB, 3);
    transformer->setWindingImpedance(1, 0.005, 0.08);
    transformer->setWindingImpedance(2, 0.005, 0.08);
    transformer->setWindingImpedance(3, 0.005, 0.08);
    gds->add(transformer);

    gds->powerflow();
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    EXPECT_TRUE(loadA->isConnected());
    EXPECT_TRUE(loadB->isConnected());
}

TEST_F(LinkTests, ThreeWindingConfigurationAndFaultsApplyToIndividualLegs)
{
    gds = std::make_unique<GridDynSimulation>();
    auto* source = new AcBus("sending");
    auto* first = new AcBus("receiving_a");
    auto* second = new AcBus("receiving_b");
    source->set("type", "slk");
    source->set("p", 0.6);
    first->set("load p", 0.25);
    second->set("load p", 0.2);
    gds->add(source);
    gds->add(first);
    gds->add(second);
    auto* transformer = new links::ThreeWindingTransformer("three_leg");
    gds->add(transformer);
    transformer->set("primary", "sending");
    transformer->set("secondary", "receiving_a");
    transformer->set("tertiary", "receiving_b");
    EXPECT_THROW(transformer->set("secondary", "missing"), InvalidParameterValue);
    transformer->set("r", 0.005);
    transformer->set("x", 0.08);
    transformer->set("x2", 0.1);
    transformer->setWindingTap(1, 1.02, 0.01);
    transformer->setWindingRatings(2, 0.5, 0.6, 0.7, units::puMW);
    transformer->set("b", 0.001);
    transformer->set("g", 0.002);
    transformer->setStarVoltageAngle(0.98, 0.02);
    EXPECT_DOUBLE_EQ(transformer->get("r1"), 0.005);
    EXPECT_DOUBLE_EQ(transformer->get("x2"), 0.1);
    EXPECT_DOUBLE_EQ(transformer->get("x3"), 0.08);
    EXPECT_DOUBLE_EQ(transformer->get("tap1"), 1.02);
    EXPECT_DOUBLE_EQ(transformer->get("tapangle1", units::rad), 0.01);
    EXPECT_DOUBLE_EQ(transformer->get("ratinga2", units::puMW), 0.5);
    EXPECT_DOUBLE_EQ(transformer->get("ratingb2", units::puMW), 0.6);
    EXPECT_DOUBLE_EQ(transformer->get("ratingc2", units::puMW), 0.7);
    EXPECT_THROW(transformer->setWindingStatus(4, true), InvalidParameterValue);
    EXPECT_THROW(transformer->set("z", 1.0), UnrecognizedParameter);
    auto* primary = transformer->getLink(0);
    auto* secondary = transformer->getLink(1);
    ASSERT_NE(primary, nullptr);
    ASSERT_NE(secondary, nullptr);
    EXPECT_EQ(primary->getBus(1), source);
    EXPECT_EQ(secondary->getBus(1), first);
    EXPECT_EQ(transformer->getLink(2)->getBus(1), second);
    EXPECT_EQ(transformer->getSubObject("area", 0), transformer->getArea(0));
    EXPECT_NEAR(transformer->getBus(0)->getVoltage(), 0.98, 1e-12);
    transformer->setWindingStatus(2, false);
    EXPECT_FALSE(secondary->isEnabled());
    transformer->setWindingStatus(2, true);
    EXPECT_TRUE(secondary->isEnabled());
    ASSERT_EQ(gds->powerflow(), FUNCTION_EXECUTION_SUCCESS);
    const double primaryQ = primary->getReactivePower(1);
    const double secondaryQ = secondary->getReactivePower(1);

    transformer->set("fault", 0.2);
    transformer->updateLocalCache();
    EXPECT_GT(primary->getReactivePower(1), primaryQ + 1.0);
    EXPECT_NEAR(secondary->getReactivePower(1), secondaryQ, 1e-8);
    transformer->set("fault", 0.5);
    transformer->updateLocalCache();
    EXPECT_NEAR(primary->getReactivePower(1), primaryQ, 1e-8);
    EXPECT_GT(secondary->getReactivePower(1), secondaryQ + 1.0);
    transformer->set("fault", 2.0);
    transformer->updateLocalCache();
    EXPECT_NEAR(secondary->getReactivePower(1), secondaryQ, 1e-8);
}

TEST_F(LinkTests, LinkTestSwitches)
{
    auto* busOne = new GridBus();
    auto* busTwo = new GridBus();
    auto line = std::make_unique<AcLine>(0.005, 0.2);
    line->updateBus(busOne, 1);
    line->updateBus(busTwo, 2);
    busTwo->set("angle", -0.2);
    line->updateLocalCache();
    auto realPowerOne = line->getRealPower(1);
    auto reactivePowerOne = line->getReactivePower(1);
    auto realPowerTwo = line->getRealPower(2);
    auto reactivePowerTwo = line->getReactivePower(2);
    EXPECT_GT(realPowerOne, realPowerTwo);
    EXPECT_GT(std::abs(realPowerOne), std::abs(realPowerTwo));
    EXPECT_NE(reactivePowerOne, reactivePowerTwo);
    line->set("fault", 0.5);
    line->updateLocalCache();
    realPowerOne = line->getRealPower(1);
    reactivePowerOne = line->getReactivePower(1);
    realPowerTwo = line->getRealPower(2);
    reactivePowerTwo = line->getReactivePower(2);
    EXPECT_GT(realPowerOne, 0);
    EXPECT_GT(realPowerTwo, 0);
    EXPECT_GT(reactivePowerOne, 9.99);
    EXPECT_GT(reactivePowerTwo, 9.99);
    line->set("switch1", 1);
    line->updateLocalCache();
    realPowerOne = line->getRealPower(1);
    reactivePowerOne = line->getReactivePower(1);
    realPowerTwo = line->getRealPower(2);
    reactivePowerTwo = line->getReactivePower(2);
    EXPECT_EQ(realPowerOne, 0);
    EXPECT_GT(realPowerTwo, 0);
    EXPECT_EQ(reactivePowerOne, 0);
    EXPECT_GT(reactivePowerTwo, 9.99);
    line->set("switch2", 1);
    line->updateLocalCache();
    realPowerOne = line->getRealPower(1);
    reactivePowerOne = line->getReactivePower(1);
    realPowerTwo = line->getRealPower(2);
    reactivePowerTwo = line->getReactivePower(2);
    EXPECT_EQ(realPowerOne, 0);
    EXPECT_EQ(realPowerTwo, 0);
    EXPECT_EQ(reactivePowerOne, 0);
    EXPECT_EQ(reactivePowerTwo, 0);
    line->set("fault", -1);
    line->updateLocalCache();
    realPowerOne = line->getRealPower(1);
    reactivePowerOne = line->getReactivePower(1);
    realPowerTwo = line->getRealPower(2);
    reactivePowerTwo = line->getReactivePower(2);
    EXPECT_EQ(realPowerOne, 0);
    EXPECT_EQ(realPowerTwo, 0);
    EXPECT_EQ(reactivePowerOne, 0);
    EXPECT_EQ(reactivePowerTwo, 0);

    delete busOne;
    delete busTwo;
}

TEST_F(LinkTests, LinkTest1Dynamic)
{
    // test a bunch of different link parameters to make sure all the solve properly
    std::string fileName = std::string(LINK_TEST_DIRECTORY "link_test1.xml");

    gds = readSimXMLFile(fileName);
    gds->consolePrintLevel = PrintLevel::WARNING;
    auto eventOne = std::make_shared<Event>();

    // this tests events as much as links here
    auto obj = gds->find("load5");
    eventOne->setTarget(obj, "p");
    eventOne->setValue(1.35);

    auto eventTwo = eventOne->clone();  // fullcopy clone
    eventTwo->setValue(1.25);

    eventOne->setTime(1.0);
    eventTwo->setTime(3.4);

    gds->add(eventOne);
    gds->add(std::shared_ptr<Event>(std::move(eventTwo)));
    gds->run(0.5);
    int mmatch = runJacobianCheck(gds, cDaeSolverMode);

    ASSERT_EQ(mmatch, 0);
    gds->run(20.0);
    mmatch = runJacobianCheck(gds, cDaeSolverMode);

    ASSERT_EQ(mmatch, 0);
    std::vector<double> voltages;
    gds->getVoltage(voltages);
    EXPECT_TRUE(
        std::all_of(voltages.begin(), voltages.end(), [](double value) { return (value > 0.95); }));

    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);
}

// test line fault in powerflow and power flow after line fault in recovery.
TEST_F(LinkTests, LinkTestFaultPowerflow)
{
    // test a bunch of different link parameters to make sure all the solve properly
    std::string fileName = std::string(LINK_TEST_DIRECTORY "link_test1.xml");

    gds = readSimXMLFile(fileName);
    gds->consolePrintLevel = PrintLevel::WARNING;
    gds->powerflow();

    std::vector<double> originalVoltages;
    gds->getVoltage(originalVoltages);

    // this tests events as much as links here
    auto obj = gds->find("bus8_to_bus9");

    obj->set("fault", 0.5);
    gds->powerflow();
    int mmatch = runJacobianCheck(gds, cPflowSolverMode);
    EXPECT_EQ(mmatch, 0);
    std::vector<double> faultVoltages;
    gds->getVoltage(faultVoltages);

    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    obj->set("fault", -1.0);
    gds->powerflow();

    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    std::vector<double> recoveredVoltages;
    gds->getVoltage(recoveredVoltages);
    EXPECT_TRUE(std::all_of(originalVoltages.begin(), originalVoltages.end(), [](double value) {
        return (value > 0.95);
    }));
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    auto mismatchCount = gmlc::utilities::countDiffs(recoveredVoltages, originalVoltages, 0.0001);

    EXPECT_EQ(mismatchCount, 0U);
}

// test line fault in powerflow and power flow after line fault in recovery.
TEST_F(LinkTests, LinkTestFaultPowerflow2)
{
    // test a bunch of different link parameters to make sure all the solve properly
    std::string fileName = std::string(LINK_TEST_DIRECTORY "link_test1.xml");

    gds = readSimXMLFile(fileName);
    gds->consolePrintLevel = PrintLevel::WARNING;
    gds->powerflow();

    std::vector<double> originalVoltages;
    gds->getVoltage(originalVoltages);

    // this tests events as much as links here
    auto obj = gds->find("bus2_to_bus3");

    obj->set("fault", 0.5);
    gds->powerflow();

    std::vector<double> faultVoltages;
    gds->getVoltage(faultVoltages);
    EXPECT_TRUE(std::all_of(faultVoltages.begin(), faultVoltages.end(), [](double value) {
        return (value > -1e-8);
    }));

    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    obj->set("fault", -1.0);
    ASSERT_EQ(gds->powerflow(), 0);

    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    std::vector<double> recoveredVoltages;
    gds->getVoltage(recoveredVoltages);
    ASSERT_EQ(recoveredVoltages.size(), originalVoltages.size());
    EXPECT_TRUE(std::all_of(recoveredVoltages.begin(), recoveredVoltages.end(), [](double value) {
        return std::isfinite(value);
    }));
    EXPECT_TRUE(std::all_of(originalVoltages.begin(), originalVoltages.end(), [](double value) {
        return (value > 0.95);
    }));
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    auto mismatchCount = gmlc::utilities::countDiffs(recoveredVoltages, originalVoltages, 0.0001);
    EXPECT_EQ(mismatchCount, 0U);
}

TEST_F(LinkTests, LinkTestFixPower)
{
    // test a bunch of different link parameters to make sure all the solve properly
    auto* line = new AcLine();
    line->set("r", 0.008);
    line->set("x", 0.14);
    double voltageOne = 1.0;
    double angleOne = 0;
    double voltageTwo = 1.02;
    double angleTwo = -0.12;
    auto* busOne = new GridBus(voltageOne, angleOne);

    auto* busTwo = new GridBus(voltageTwo, angleTwo);
    line->updateBus(busOne, 1);
    line->updateBus(busTwo, 2);

    line->updateLocalCache();
    double realPowerOne = line->getRealPower(1);
    double reactivePowerOne = line->getReactivePower(1);
    double realPowerTwo = line->getRealPower(2);
    double reactivePowerTwo = line->getReactivePower(2);

    busTwo->setVoltageAngle(voltageTwo, -0.18);
    line->fixPower(realPowerOne, reactivePowerOne, 1, 1);
    EXPECT_NEAR(std::abs(angleTwo - busTwo->getAngle()), 0.0, 1e-4);

    busTwo->setVoltageAngle(1.05, angleTwo);
    line->fixPower(realPowerOne, reactivePowerOne, 1, 1);
    EXPECT_NEAR(std::abs(voltageTwo - busTwo->getVoltage()), 0.0, 1e-4);

    busTwo->setVoltageAngle(voltageTwo, -0.18);
    line->fixPower(realPowerTwo, reactivePowerTwo, 2, 1);
    EXPECT_NEAR(std::abs(angleTwo - busTwo->getAngle()), 0.0, 1e-4);

    busTwo->setVoltageAngle(1.05, angleTwo);
    line->fixPower(realPowerTwo, reactivePowerTwo, 2, 1);
    EXPECT_NEAR(std::abs(voltageTwo - busTwo->getVoltage()), 0.0, 1e-4);

    busOne->setVoltageAngle(1.05, angleOne);
    line->fixPower(realPowerOne, reactivePowerOne, 1, 2);
    EXPECT_NEAR(std::abs(voltageOne - busOne->getVoltage()), 0.0, 1e-4);

    busOne->setVoltageAngle(voltageOne, 0.02);
    line->fixPower(realPowerOne, reactivePowerOne, 1, 2);
    EXPECT_NEAR(std::abs(angleOne - busOne->getAngle()), 0.0, 1e-4);

    busOne->setVoltageAngle(1.05, angleOne);
    line->fixPower(realPowerTwo, reactivePowerTwo, 2, 2);
    EXPECT_NEAR(std::abs(voltageOne - busOne->getVoltage()), 0.0, 1e-4);

    busOne->setVoltageAngle(voltageOne, 0.02);
    line->fixPower(realPowerTwo, reactivePowerTwo, 2, 2);
    EXPECT_NEAR(std::abs(angleOne - busOne->getAngle()), 0.0, 1e-4);

    busOne->setVoltageAngle(1.05, -0.07);
    line->fixPower(realPowerOne, reactivePowerOne, 1, 2);
    EXPECT_NEAR(std::abs(voltageOne - busOne->getVoltage()), 0.0, 1e-4);
    EXPECT_NEAR(std::abs(angleOne - busOne->getAngle()), 0.0, 1e-4);

    delete line;
    delete busOne;
    delete busTwo;
}
