/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ModelDescription.h"
#include "fileInput/fileInput.h"
#include "griddyn/GridBus.h"
#include "griddyn/blocks/DelayBlock.h"
#include "griddyn/comms/CommManager.h"
#include "griddyn/comms/CommMessage.h"
#include "griddyn/comms/CommunicationsCore.h"
#include "griddyn/comms/Communicator.h"
#include "griddyn/comms/ControlMessage.h"
#include "griddyn/comms/SchedulerMessage.h"
#include "griddyn/controllers/Scheduler.h"
#include "griddyn/events/Event.h"
#include "griddyn/events/EventQueue.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/links/AdjustableTransformer.h"
#include "griddyn/loads/ZipLoad.h"
#include "griddyn/measurement/Condition.h"
#include "griddyn/primary/AcBus.h"
#include "griddyn/relays/Breaker.h"
#include "griddyn/relays/BusRelay.h"
#include "griddyn/relays/ControlRelay.h"
#include "griddyn/relays/DGProtectionRelay.h"
#include "griddyn/relays/Fuse.h"
#include "griddyn/relays/LoadRelay.h"
#include "griddyn/relays/Pmu.h"
#include "griddyn/relays/Sensor.h"
#include "griddyn/relays/TimeOverCurrentRelay.h"
#include "griddyn/relays/ZonalRelay.h"
#include "griddyn/sources/CommSource.h"
#include "utilities/MatrixDataSparse.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

// #include <crtdbg.h>
//  test case for link objects

#define RELAY_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/relay_tests/"

using namespace griddyn;

class RelayTests: public GridDynSimulationTestFixture, public ::testing::Test {};

namespace {
using ControlPayload = comms::ControlMessagePayload;

class CommunicationTestSimulation: public GridDynSimulation {
  public:
    void executeEventsAt(CoreTime time) { EvQ->executeEvents(time); }
};

std::shared_ptr<CommMessage> controlRequest(ControlPayload::ControlMessageType type,
                                            std::string_view field,
                                            double value = 0.0,
                                            CoreTime time = timeZero,
                                            std::uint64_t action = 0)
{
    auto message = std::make_shared<CommMessage>(type);
    auto* payload = message->getPayload<ControlPayload>();
    payload->m_field = field;
    payload->m_value = value;
    payload->m_time = time;
    payload->m_actionID = action;
    return message;
}
}  // namespace

TEST(ControlRelayTests, ScheduledActionsCanBeCancelledAndDelayed)
{
    ZipLoad load;
    load.set("p", 0.5);
    CommunicationTestSimulation simulation;
    auto* relay = new relays::ControlRelay("scheduledControl");
    simulation.add(relay);
    relay->setSource(&load);
    relay->setSink(&load);
    relay->set("commtype", "basic");
    relay->set("commname", "scheduledControl");
    relay->setFlag("comm_enabled", true);
    relay->set("measurement", "p");
    relay->set("delay", 0.1);
    relay->pFlowInitializeA(0.0, 0);
    relay->dynInitializeA(0.0, 0);
    EXPECT_DOUBLE_EQ(relay->getMeasurement(0), 0.5);
    const auto measurementName = load.getName() + ":p";
    EXPECT_NE(relay->findMeasurement(measurementName), kNullLocation);
    EXPECT_DOUBLE_EQ(relay->getMeasurement(measurementName), 0.5);
    EXPECT_EQ(relay->getMeasurement(100), kNullVal);
    EXPECT_EQ(relay->findMeasurement("missing"), kNullLocation);

    auto client = makeCommunicator("", "scheduledControlClient", 0);
    client->initialize();
    std::uint64_t source = 0;
    const auto expectReply = [&](ControlPayload::ControlMessageType type, std::uint64_t action) {
        const auto reply = client->getMessage(source);
        EXPECT_NE(reply, nullptr);
        if (reply) {
            EXPECT_EQ(reply->getMessageType(), type);
            EXPECT_EQ(reply->getPayload<ControlPayload>()->m_actionID, action);
        }
    };

    client->transmit("scheduledControl", controlRequest(ControlPayload::SET, "P", 0.6, 0.0, 9));
    EXPECT_FALSE(client->messagesAvailable());
    EXPECT_DOUBLE_EQ(load.get("p"), 0.5);
    simulation.executeEventsAt(0.1);
    expectReply(ControlPayload::SET_SUCCESS, 9);
    EXPECT_DOUBLE_EQ(load.get("p"), 0.6);

    client->transmit("scheduledControl", controlRequest(ControlPayload::SET, "P", 0.8, 1.0, 10));
    expectReply(ControlPayload::SET_SCHEDULED, 10);
    client->transmit("scheduledControl", controlRequest(ControlPayload::CANCEL, "", 0.0, 0.0, 10));
    expectReply(ControlPayload::CANCEL_SUCCESS, 10);
    client->transmit("scheduledControl", controlRequest(ControlPayload::CANCEL, "", 0.0, 0.0, 10));
    expectReply(ControlPayload::CANCEL_FAIL, 10);
    client->transmit("scheduledControl", controlRequest(ControlPayload::CANCEL, "", 0.0, 0.0, 99));
    expectReply(ControlPayload::CANCEL_FAIL, 99);
    client->transmit("scheduledControl", controlRequest(ControlPayload::SET, "p", 0.9, 2.0, 11));
    expectReply(ControlPayload::SET_SCHEDULED, 11);
    simulation.executeEventsAt(1.0);
    EXPECT_FALSE(client->messagesAvailable());
    EXPECT_DOUBLE_EQ(load.get("p"), 0.6);
    simulation.executeEventsAt(2.0);
    expectReply(ControlPayload::SET_SUCCESS, 11);
    EXPECT_DOUBLE_EQ(load.get("p"), 0.9);

    relay->set("delay", 0.0);
    client->transmit("scheduledControl",
                     controlRequest(ControlPayload::SET, "missing", 1.0, 0.0, 12));
    expectReply(ControlPayload::SET_FAIL, 12);
    relay->setFlag("noreply", true);
    client->transmit("scheduledControl", controlRequest(ControlPayload::SET, "p", 0.7));
    EXPECT_FALSE(client->messagesAvailable());
    EXPECT_DOUBLE_EQ(load.get("p"), 0.7);

    client->transmit("scheduledControl",
                     controlRequest(ControlPayload::GET, measurementName, 0.0, 3.0, 13));
    expectReply(ControlPayload::GET_SCHEDULED, 13);
    simulation.executeEventsAt(3.0);
    const auto measured = client->getMessage(source);
    ASSERT_NE(measured, nullptr);
    EXPECT_EQ(measured->getMessageType(), ControlPayload::GET_RESULT);
    EXPECT_DOUBLE_EQ(measured->getPayload<ControlPayload>()->m_value, 0.7);
}

TEST(ControlRelayTests, LinkCommandsUseTheConfiguredTerminal)
{
    AcBus sending;
    AcBus receiving;
    AcLine line(0.01, 0.1, "controlLine");
    sending.setVoltageAngle(1.0, 0.05);
    receiving.setVoltageAngle(0.98, 0.0);
    line.updateBus(&sending, 1);
    line.updateBus(&receiving, 2);
    line.updateLocalCache();
    CommunicationTestSimulation simulation;
    auto* relay = new relays::ControlRelay("terminalControl");
    simulation.add(relay);
    relay->setSource(&line);
    relay->setSink(&line);
    relay->set("terminal", 2.0);
    relay->set("commtype", "basic");
    relay->pFlowInitializeA(0.0, 0);
    relay->dynInitializeA(0.0, 0);
    auto client = makeCommunicator("", "terminalControlClient", 0);
    client->initialize();
    std::uint64_t sender = 0;
    client->transmit("terminalControl", controlRequest(ControlPayload::GET, "real"));
    auto reply = client->getMessage(sender);
    ASSERT_NE(reply, nullptr);
    EXPECT_EQ(reply->getMessageType(), ControlPayload::GET_RESULT);
    EXPECT_NEAR(reply->getPayload<ControlPayload>()->m_value, line.getRealPower(2), 1e-12);
    client->transmit("terminalControl",
                     controlRequest(ControlPayload::SET, "breaker", 1.0, 0.0, 51));
    reply = client->getMessage(sender);
    ASSERT_NE(reply, nullptr);
    EXPECT_EQ(reply->getMessageType(), ControlPayload::SET_SUCCESS);
    EXPECT_FALSE(line.switchTest(1));
    EXPECT_TRUE(line.switchTest(2));
    const std::unique_ptr<CoreObject> clonedObject(relay->clone());
    EXPECT_NE(dynamic_cast<relays::ControlRelay*>(clonedObject.get()), nullptr);
}

TEST(RelayUnitTests, DelayedMultiConditionTriggerUsesItsConfiguredAction)
{
    AcBus bus;
    ZipLoad load;
    Relay relay;
    relay.add(&bus);
    EXPECT_EQ(relay.getObject(), &bus);
    EXPECT_EQ(relay.find("source"), &bus);
    relay.setSink(&load);
    EXPECT_EQ(relay.find("sink"), &load);
    relay.setFlag("continuous", true);
    relay.set("condition", "voltage>1.01");
    relay.set("condition", "angle>0.01");
    int executions = 0;
    auto event = std::make_shared<Event>();
    event->setTarget(&load, "p");
    event->setValue(0.25);
    relay.add(event);
    relay.add(std::make_shared<FunctionEventAdapter>([&]() {
        ++executions;
        return ChangeCode::PARAMETER_CHANGE;
    }));
    relay.setActionMultiTrigger(1, {0, 1}, 0.1);
    relay.dynInitializeA(0.0, 0);
    EXPECT_NE(relay.getCondition(0), nullptr);
    EXPECT_NE(relay.getAction(1), nullptr);
    EXPECT_EQ(relay.getAction(100), nullptr);
    EXPECT_EQ(relay.getCondition(100), nullptr);
    EXPECT_FALSE(relay.checkCondition(100));
    EXPECT_DOUBLE_EQ(relay.getConditionValue(100), kNullVal);
    EXPECT_EQ(relay.getConditionStatus(100), Relay::ConditionStatus::DISABLED);
    EXPECT_EQ(relay.triggerAction(100), ChangeCode::NOT_TRIGGERED);

    bus.setVoltageAngle(1.04, 0.0);
    relay.updateA(0.1);
    EXPECT_EQ(executions, 0);
    bus.setVoltageAngle(1.04, 0.02);
    relay.updateA(0.2);
    EXPECT_EQ(executions, 0);
    relay.updateA(0.25);
    EXPECT_EQ(executions, 0);
    relay.updateA(0.3);
    EXPECT_EQ(executions, 1);
    EXPECT_EQ(relay.triggerAction(0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(load.get("p"), 0.25);

    auto replacementCondition = std::shared_ptr<Condition>(makeCondition("voltage>1.1", &bus));
    relay.updateCondition(replacementCondition, 0);
    EXPECT_EQ(relay.getConditionStatus(0), Relay::ConditionStatus::ACTIVE);
    EXPECT_FALSE(relay.checkCondition(0));
    EXPECT_THROW(relay.updateCondition(replacementCondition, 100), InvalidParameterValue);
    relay.setConditionLevel(0, 1.02);
    EXPECT_TRUE(relay.checkCondition(0));
    EXPECT_THROW(relay.updateAction(event, 100), InvalidParameterValue);
    event->setValue(0.5);
    relay.updateAction(event, 0);
    EXPECT_EQ(relay.triggerAction(0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(load.get("p"), 0.5);
    relay.removeAction(1);
}

TEST_F(RelayTests, SensorCommunicationReturnsSingleAndMultipleMeasurements)
{
    gds = readSimXMLFile(std::string(RELAY_TEST_DIRECTORY) + "test_relay_comms.xml");
    ASSERT_EQ(gds->dynInitialize(), 0);
    auto* sensor = dynamic_cast<Sensor*>(gds->find("sensor1"));
    ASSERT_NE(sensor, nullptr);
    auto client = makeCommunicator("", "sensorMeasurementsClient", 0);
    client->initialize();
    std::uint64_t source = 0;
    client->transmit("sensor1", controlRequest(ControlPayload::GET, "Voltage"));
    auto reply = client->getMessage(source);
    ASSERT_NE(reply, nullptr);
    EXPECT_EQ(reply->getMessageType(), ControlPayload::GET_RESULT);
    EXPECT_DOUBLE_EQ(reply->getPayload<ControlPayload>()->m_value, sensor->get("voltage"));

    auto request = controlRequest(ControlPayload::GET_MULTIPLE, "");
    request->getPayload<ControlPayload>()->multiFields = {"Voltage", "Angle", "current1"};
    client->transmit("sensor1", request);
    reply = client->getMessage(source);
    ASSERT_NE(reply, nullptr);
    EXPECT_EQ(reply->getMessageType(), ControlPayload::GET_RESULT_MULTIPLE);
    EXPECT_EQ(reply->getPayload<ControlPayload>()->multiValues,
              (std::vector<double>{sensor->get("voltage"),
                                   sensor->get("angle"),
                                   sensor->get("current1")}));
    request = controlRequest(ControlPayload::SET, "ts", 0.2, 0.0, 41);
    request->getPayload<ControlPayload>()->m_units = "s";
    client->transmit("sensor1", request);
    reply = client->getMessage(source);
    ASSERT_NE(reply, nullptr);
    EXPECT_EQ(reply->getMessageType(), ControlPayload::SET_SUCCESS);
    EXPECT_EQ(reply->getPayload<ControlPayload>()->m_actionID, 41);
    EXPECT_NEAR(sensor->get("period"), 0.2, 1e-9);
    client->transmit("sensor1", controlRequest(ControlPayload::SET, "unknown", 2.0, 0.0, 42));
    reply = client->getMessage(source);
    ASSERT_NE(reply, nullptr);
    EXPECT_EQ(reply->getMessageType(), ControlPayload::SET_FAIL);
    EXPECT_EQ(reply->getPayload<ControlPayload>()->m_actionID, 42);
    EXPECT_NE(sensor->getGrabberSet(0), nullptr);
    EXPECT_THROW(sensor->getGrabberSet(100), std::out_of_range);
    std::vector<CoreObject*> objects;
    sensor->getObjects(objects);
    EXPECT_FALSE(objects.empty());
}

TEST(RelaySensorTests, SampledFilterAndProcessedOutputsTrackTheirInputs)
{
    AcBus bus;
    bus.setVoltageAngle(1.0, 0.0);
    Sensor sensor;
    sensor.setSource(&bus);
    sensor.setFlag("sampled", true);
    sensor.set("ts", 0.1);
    sensor.set("input", "voltage");
    sensor.add(new blocks::DelayBlock(0.1, "voltageFilter"));
    sensor.set("process", "0");
    sensor.set("output", "input0,block0,blockderiv0,input0*2");
    sensor.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    sensor.dynInitializeB(noInputs, noInputs, fieldSet);
    ASSERT_EQ(fieldSet.size(), 4U);
    EXPECT_NEAR(fieldSet[0], 1.0, 1e-12);
    EXPECT_NEAR(fieldSet[1], 1.0, 1e-12);
    EXPECT_NEAR(fieldSet[2], 0.0, 1e-12);
    EXPECT_NEAR(fieldSet[3], 2.0, 1e-12);
    EXPECT_EQ(sensor.getOutputLoc(cDaeSolverMode, 0), kNullLocation);
    EXPECT_EQ(sensor.getOutputLoc(cDaeSolverMode, 2), kNullLocation);
    EXPECT_EQ(sensor.getOutputLoc(cDaeSolverMode, 3), kNullLocation);
    EXPECT_EQ(sensor.getOutputLoc(cDaeSolverMode, 100), kNullLocation);
    bus.setVoltageAngle(0.8, 0.0);
    sensor.timestep(0.1, noInputs, cLocalSolverMode);
    EXPECT_NEAR(sensor.getOutput(0), 0.8, 1e-12);
    EXPECT_LT(sensor.getOutput(1), 1.0);
    EXPECT_GT(sensor.getOutput(1), 0.8);
    EXPECT_NEAR(sensor.getOutput(3), 1.6, 1e-12);
    EXPECT_DOUBLE_EQ(sensor.getBlockDerivOutput(emptyStateData, cLocalSolverMode, 100), kNullVal);
    EXPECT_DOUBLE_EQ(sensor.getOutput(100), kNullVal);
}

TEST(RelaySensorTests, DirectStateOutputsAndClonedMeasurementsCanBeRetargeted)
{
    AcBus originalBus;
    AcBus replacementBus;
    originalBus.setVoltageAngle(1.0, 0.0);
    replacementBus.setVoltageAngle(0.9, 0.0);
    Sensor sensor;
    sensor.setSource(&originalBus);
    sensor.set("input", "voltage");
    sensor.set("output", "input0,input0*2");
    const auto& mode = cDaeSolverMode;
    originalBus.dynInitializeA(0.0, 0);
    originalBus.stateSize(mode);
    originalBus.setOffset(0, mode);
    sensor.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    sensor.dynInitializeB(noInputs, noInputs, fieldSet);
    ASSERT_EQ(fieldSet.size(), 2U);
    EXPECT_DOUBLE_EQ(sensor.getOutput(0), 1.0);
    EXPECT_DOUBLE_EQ(sensor.getOutput(1), 2.0);
    std::vector<double> state(originalBus.stateSize(mode), 0.0);
    const auto voltageLoc = originalBus.getOutputLoc(mode, VOLTAGE_IN_LOCATION);
    ASSERT_LT(voltageLoc, state.size());
    state[voltageLoc] = 0.95;
    const StateData stateData(0.0, state.data());
    EXPECT_DOUBLE_EQ(sensor.getOutput(noInputs, stateData, mode, 0), 0.95);
    EXPECT_DOUBLE_EQ(sensor.getInput(stateData, mode), 0.95);
    MatrixDataSparse<double> jacobian;
    sensor.outputPartialDerivatives(noInputs, stateData, jacobian, mode);
    jacobian.compact();
    EXPECT_DOUBLE_EQ(jacobian.at(0, voltageLoc), 1.0);

    const std::unique_ptr<CoreObject> clonedObject(sensor.clone());
    auto* cloned = dynamic_cast<Sensor*>(clonedObject.get());
    ASSERT_NE(cloned, nullptr);
    cloned->updateObject(&replacementBus);
    EXPECT_DOUBLE_EQ(cloned->getOutput(0), 0.9);
    EXPECT_DOUBLE_EQ(cloned->getOutput(1), 1.8);
    EXPECT_DOUBLE_EQ(sensor.getOutput(0), 1.0);
    std::vector<CoreObject*> objects;
    cloned->getObjects(objects);
    EXPECT_NE(std::ranges::find(objects, &replacementBus), objects.end());
}

TEST(CommSourceTests, ImmediateScheduledAndRampedMessages)
{
    CommunicationTestSimulation simulation;
    sources::CommSource source("messageSource");
    source.setParent(&simulation);
    source.set("commname", "messageSource");
    source.set("commtype", "basic");
    source.set("level", 0.0);
    source.pFlowInitializeA(0.0, 0);
    auto client = makeCommunicator("", "messageSourceClient", 0);
    client->initialize();
    std::uint64_t sender = 0;
    const auto getLevel = [&]() {
        client->transmit("messageSource", controlRequest(ControlPayload::GET, "level"));
        auto reply = client->getMessage(sender);
        EXPECT_NE(reply, nullptr);
        return reply ? reply->getPayload<ControlPayload>()->m_value : kNullVal;
    };

    client->transmit("messageSource", controlRequest(ControlPayload::SET, "level", 1.0, 0.0, 21));
    auto reply = client->getMessage(sender);
    ASSERT_NE(reply, nullptr);
    EXPECT_EQ(reply->getMessageType(), ControlPayload::SET_SUCCESS);
    EXPECT_EQ(reply->getPayload<ControlPayload>()->m_actionID, 21);
    EXPECT_DOUBLE_EQ(getLevel(), 1.0);
    EXPECT_DOUBLE_EQ(source.getOutput(), 1.0);

    client->transmit("messageSource",
                     controlRequest(ControlPayload::SET_SCHEDULED, "level", 2.0, 1.0));
    EXPECT_FALSE(client->messagesAvailable());
    EXPECT_DOUBLE_EQ(getLevel(), 1.0);
    simulation.executeEventsAt(1.0);
    EXPECT_DOUBLE_EQ(getLevel(), 2.0);
    EXPECT_DOUBLE_EQ(source.getOutput(), 2.0);

    source.setFlag("no_reply_message", true);
    client->transmit("messageSource", controlRequest(ControlPayload::SET_SCHEDULED, "level", 0.0));
    EXPECT_FALSE(client->messagesAvailable());
    EXPECT_DOUBLE_EQ(getLevel(), 0.0);
    source.receiveMessage(0, nullptr);
    client->transmit("messageSource", controlRequest(ControlPayload::GET_MULTIPLE, ""));
    EXPECT_FALSE(client->messagesAvailable());

    source.set("maxramp", 2.0);
    source.setFlag("ramp", true);
    source.setLevel(2.0);
    source.timestep(0.25, noInputs, cLocalSolverMode);
    EXPECT_DOUBLE_EQ(getLevel(), 0.5);
    source.timestep(1.0, noInputs, cLocalSolverMode);
    EXPECT_DOUBLE_EQ(getLevel(), 2.0);
    source.updateA(1.001);
    source.setLevel(0.0);
    source.timestep(1.25, noInputs, cLocalSolverMode);
    EXPECT_DOUBLE_EQ(getLevel(), 1.5);
    source.timestep(2.0, noInputs, cLocalSolverMode);
    source.updateA(2.001);
    EXPECT_DOUBLE_EQ(getLevel(), 0.0);
    const std::unique_ptr<CoreObject> clonedObject(source.clone());
    EXPECT_NE(dynamic_cast<sources::CommSource*>(clonedObject.get()), nullptr);
}

TEST(ProtectionRelayTests, BreakerClearsSustainedOverloadAndReclosesAfterTheDelay)
{
    AcBus sending;
    AcBus receiving;
    AcLine line(0.01, 0.1);
    line.updateBus(&sending, 1);
    line.updateBus(&receiving, 2);
    relays::Breaker breaker;
    breaker.setSource(&line);
    breaker.setSink(&line);
    breaker.set("terminal", 2.0);
    breaker.set("limit", 0.5, units::puA);
    breaker.set("minclearingtime", 0.125);
    breaker.set("reclosetime", 0.5);
    breaker.set("reclosetime2", 1.0);
    breaker.set("maxrecloseattempts", 2.0);
    breaker.dynInitializeA(0.0, 0);

    receiving.setVoltageAngle(1.0, -0.1);
    line.updateLocalCache();
    ASSERT_TRUE(breaker.checkCondition(0));
    breaker.updateA(1.0);
    EXPECT_EQ(breaker.getConditionStatus(0), Relay::ConditionStatus::DISABLED);
    EXPECT_DOUBLE_EQ(breaker.getNextUpdateTime(), 1.125);
    EXPECT_FALSE(line.switchTest());

    receiving.setVoltageAngle(1.0, 0.0);
    line.updateLocalCache();
    breaker.updateA(1.125);
    EXPECT_FALSE(line.switchTest());
    EXPECT_EQ(breaker.getConditionStatus(0), Relay::ConditionStatus::ACTIVE);

    receiving.setVoltageAngle(1.0, -0.1);
    line.updateLocalCache();
    breaker.updateA(2.0);
    breaker.updateA(2.125);
    EXPECT_FALSE(line.switchTest(1));
    EXPECT_TRUE(line.switchTest(2));
    EXPECT_DOUBLE_EQ(breaker.getNextUpdateTime(), 2.625);

    receiving.setVoltageAngle(1.0, 0.0);
    breaker.updateA(2.5);
    EXPECT_TRUE(line.switchTest(2));
    breaker.updateA(2.625);
    EXPECT_FALSE(line.switchTest());
    EXPECT_EQ(breaker.getConditionStatus(0), Relay::ConditionStatus::ACTIVE);
}

TEST(ProtectionRelayTests, FuseTripsOnlyTheConfiguredTerminalOnSustainedOvercurrent)
{
    AcBus sending;
    AcBus receiving;
    AcLine line(0.01, 0.1);
    line.updateBus(&sending, 1);
    line.updateBus(&receiving, 2);
    relays::Fuse fuse;
    fuse.setSource(&line);
    fuse.setSink(&line);
    fuse.set("terminal", 1.0);
    fuse.set("limit", 0.5, units::puA);
    fuse.set("i2t", 0.02);
    fuse.set("minblowtime", 0.125);
    EXPECT_THROW(fuse.set("minblowtime", 0.0), InvalidParameterValue);
    fuse.dynInitializeA(0.0, 0);
    EXPECT_EQ(fuse.localStateSizes(cDaeSolverMode).diffSize, 1);
    EXPECT_EQ(fuse.localStateSizes(cPflowSolverMode).diffSize, 0);
    EXPECT_GT(fuse.localJacobianCount(cDaeSolverMode), 0);

    fuse.updateA(0.5);
    EXPECT_FALSE(line.switchTest());
    receiving.setVoltageAngle(1.0, -0.1);
    line.updateLocalCache();
    ASSERT_TRUE(fuse.checkCondition(0));
    fuse.updateA(1.0);
    EXPECT_FALSE(line.switchTest());
    EXPECT_DOUBLE_EQ(fuse.getNextUpdateTime(), 1.125);
    fuse.updateA(1.125);
    EXPECT_TRUE(line.switchTest(1));
    EXPECT_FALSE(line.switchTest(2));
    EXPECT_EQ(fuse.getConditionStatus(1), Relay::ConditionStatus::DISABLED);
    EXPECT_EQ(fuse.getConditionStatus(2), Relay::ConditionStatus::DISABLED);
    fuse.updateA(2.0);
    EXPECT_TRUE(line.switchTest(1));
}

TEST(ProtectionRelayTests, ThermalTripStatesAndJacobiansMatchCurrentChanges)
{
    AcBus sending;
    AcBus receiving;
    AcLine line(0.01, 0.1);
    line.updateBus(&sending, 1);
    line.updateBus(&receiving, 2);
    sending.setVoltageAngle(1.02, 0.12);
    receiving.setVoltageAngle(0.98, 0.0);
    const auto& mode = cDaeSolverMode;
    sending.dynInitializeA(0.0, 0);
    receiving.dynInitializeA(0.0, 0);
    line.dynInitializeA(0.0, 0);
    line.updateLocalCache();
    const auto busStates = sending.stateSize(mode) + receiving.stateSize(mode);
    const auto stateCount = busStates + 1;
    sending.setOffset(0, mode);
    receiving.setOffset(sending.stateSize(mode), mode);
    const auto receivingAngle = receiving.getOutputLoc(mode, ANGLE_IN_LOCATION);
    const auto sendingAngle = sending.getOutputLoc(mode, ANGLE_IN_LOCATION);
    ASSERT_LT(receivingAngle, busStates);
    ASSERT_LT(sendingAngle, busStates);

    relays::Breaker breaker;
    breaker.set("reclosertap", 1.0);
    breaker.set("minclearingtime", 0.1);
    relays::Fuse fuse;
    fuse.set("i2t", 10.0);
    fuse.set("minblowtime", 0.01);

    for (auto* relay : std::array<Relay*, 2>{&breaker, &fuse}) {
        SCOPED_TRACE(relay->getName());
        line.updateLocalCache();
        relay->setSource(&line);
        relay->setSink(&line);
        relay->set("limit", 0.5, units::puA);
        relay->dynInitializeA(0.0, 0);
        ASSERT_TRUE(relay->checkCondition(0));
        if (relay == &fuse) {
            EXPECT_EQ(relay->triggerAction(1), ChangeCode::JACOBIAN_CHANGE);
        } else {
            relay->updateA(0.1);
        }
        EXPECT_EQ(relay->getConditionStatus(1), Relay::ConditionStatus::ACTIVE);
        ASSERT_EQ(relay->stateSize(mode), 1U);
        EXPECT_GT(relay->localJacobianCount(mode), 0U);
        relay->setOffset(busStates, mode);
        std::vector<double> state(stateCount, 0.0);
        std::vector<double> derivative(stateCount, 0.0);
        state[sending.getOutputLoc(mode, VOLTAGE_IN_LOCATION)] = sending.getVoltage();
        state[receiving.getOutputLoc(mode, VOLTAGE_IN_LOCATION)] = receiving.getVoltage();
        state[sendingAngle] = sending.getAngle();
        state[receivingAngle] = receiving.getAngle();
        relay->guessState(0.0, state.data(), derivative.data(), mode);
        EXPECT_GT(derivative[busStates], 0.0);
        EXPECT_NEAR(state[busStates], (relay == &fuse) ? derivative[busStates] * 0.01 : 0.0, 1e-12);
        StateData stateData(0.1, state.data(), derivative.data());
        stateData.cj = 2.0;
        std::vector<double> residual(stateCount, 0.0);
        relay->residual(noInputs, stateData, residual.data(), mode);
        EXPECT_NEAR(residual[busStates], 0.0, 1e-9);

        for (double angle : {0.0, 0.11}) {
            SCOPED_TRACE(angle);
            state[receivingAngle] = angle;
            MatrixDataSparse<double> jacobian;
            relay->jacobianElements(noInputs, stateData, jacobian, {}, mode);
            jacobian.compact();
            constexpr double step = 1e-6;
            for (index_t column = 0; column < stateCount; ++column) {
                state[column] += step;
                derivative[column] += stateData.cj * step;
                relay->residual(noInputs, stateData, residual.data(), mode);
                const double residualUp = residual[busStates];
                state[column] -= 2.0 * step;
                derivative[column] -= 2.0 * stateData.cj * step;
                relay->residual(noInputs, stateData, residual.data(), mode);
                const double residualDown = residual[busStates];
                state[column] += step;
                derivative[column] += stateData.cj * step;
                EXPECT_NEAR(jacobian.at(busStates, column),
                            (residualUp - residualDown) / (2.0 * step),
                            1e-5)
                    << "column " << column;
            }
        }
        state[busStates] = 0.25;
        relay->setState(0.1, state.data(), derivative.data(), mode);
        relay->guessState(0.1, state.data(), derivative.data(), mode);
        EXPECT_DOUBLE_EQ(state[busStates], 0.25);
    }
}

TEST(ControlMessagePayloadTests, RoundTripsSetAndGetRequests)
{
    using griddyn::comms::ControlMessagePayload;

    ControlMessagePayload setRequest;
    setRequest.m_actionID = 19;
    setRequest.m_field = "p";
    setRequest.m_units = "MW";
    setRequest.m_value = 2.5;
    setRequest.m_time = 3.0;
    const auto setText = setRequest.to_string(ControlMessagePayload::SET, 0);

    ControlMessagePayload decodedSet;
    decodedSet.from_string(ControlMessagePayload::SET, 0, setText, 0);
    EXPECT_EQ(decodedSet.m_actionID, 19);
    EXPECT_EQ(decodedSet.m_field, "p");
    EXPECT_EQ(decodedSet.m_units, "MW");
    EXPECT_DOUBLE_EQ(decodedSet.m_value, 2.5);
    EXPECT_DOUBLE_EQ(decodedSet.m_time, 3.0);

    griddyn::CommMessage outgoing(ControlMessagePayload::SET);
    auto* outgoingPayload = outgoing.getPayload<ControlMessagePayload>();
    ASSERT_NE(outgoingPayload, nullptr);
    *outgoingPayload = setRequest;
    griddyn::CommMessage incoming;
    incoming.from_string(outgoing.to_string());
    const auto* wireSet = incoming.getPayload<ControlMessagePayload>();
    ASSERT_NE(wireSet, nullptr);
    EXPECT_EQ(wireSet->m_actionID, 19);
    EXPECT_EQ(wireSet->m_field, "p");
    EXPECT_EQ(wireSet->m_units, "MW");
    EXPECT_DOUBLE_EQ(wireSet->m_value, 2.5);
    EXPECT_DOUBLE_EQ(wireSet->m_time, 3.0);

    ControlMessagePayload getRequest;
    getRequest.m_field = "voltage";
    getRequest.m_units = "kV";
    const auto getText = getRequest.to_string(ControlMessagePayload::GET, 0);
    ControlMessagePayload decodedGet;
    decodedGet.from_string(ControlMessagePayload::GET, 0, getText, 0);
    EXPECT_EQ(decodedGet.m_field, "voltage");
    EXPECT_EQ(decodedGet.m_units, "kV");

    ControlMessagePayload noIdSet;
    noIdSet.m_field = "q";
    noIdSet.m_value = 1.0;
    const auto noIdText = noIdSet.to_string(ControlMessagePayload::SET, 0);
    ControlMessagePayload decodedNoIdSet;
    decodedNoIdSet.from_string(ControlMessagePayload::SET, 0, noIdText, 0);
    EXPECT_EQ(decodedNoIdSet.m_field, "q");
    EXPECT_EQ(decodedNoIdSet.m_actionID, 0);
}

TEST(ControlMessagePayloadTests, RoundTripsPeriodicAndMultipleGets)
{
    using griddyn::comms::ControlMessagePayload;

    ControlMessagePayload periodic;
    periodic.m_field = "frequency";
    periodic.m_units = "Hz";
    periodic.m_time = 1.5;
    const auto periodicText = periodic.to_string(ControlMessagePayload::GET_PERIODIC, 0);
    ControlMessagePayload decodedPeriodic;
    decodedPeriodic.from_string(ControlMessagePayload::GET_PERIODIC, 0, periodicText, 0);
    EXPECT_EQ(decodedPeriodic.m_field, "frequency");
    EXPECT_EQ(decodedPeriodic.m_units, "Hz");
    EXPECT_DOUBLE_EQ(decodedPeriodic.m_time, 1.5);

    ControlMessagePayload multiple;
    multiple.multiFields = {"p", "q"};
    const auto multipleText = multiple.to_string(ControlMessagePayload::GET_MULTIPLE, 0);
    ControlMessagePayload decodedMultiple;
    decodedMultiple.from_string(ControlMessagePayload::GET_MULTIPLE, 0, multipleText, 0);
    EXPECT_EQ(decodedMultiple.multiFields, (std::vector<std::string>{"p", "q"}));

    multiple.multiValues = {1.25, 2.5};
    const auto resultText = multiple.to_string(ControlMessagePayload::GET_RESULT_MULTIPLE, 0);
    ControlMessagePayload decodedResult;
    decodedResult.from_string(ControlMessagePayload::GET_RESULT_MULTIPLE, 0, resultText, 0);
    EXPECT_EQ(decodedResult.multiFields, (std::vector<std::string>{"p", "q"}));
    ASSERT_EQ(decodedResult.multiValues.size(), 2U);
    EXPECT_DOUBLE_EQ(decodedResult.multiValues[0], 1.25);
    EXPECT_DOUBLE_EQ(decodedResult.multiValues[1], 2.5);
}

TEST(ControlMessagePayloadTests, FormatsResultsAndActionResponses)
{
    using griddyn::comms::ControlMessagePayload;

    ControlMessagePayload result;
    result.m_field = "p";
    result.m_units = "MW";
    result.m_value = 4.0;
    result.m_time = 2.0;
    const auto resultText = result.to_string(ControlMessagePayload::GET_RESULT, 0);
    ControlMessagePayload decodedResult;
    decodedResult.from_string(ControlMessagePayload::GET_RESULT, 0, resultText, 0);
    EXPECT_EQ(decodedResult.m_field, "p");
    EXPECT_EQ(decodedResult.m_units, "MW");
    EXPECT_DOUBLE_EQ(decodedResult.m_value, 4.0);
    EXPECT_DOUBLE_EQ(decodedResult.m_time, 2.0);

    result.m_actionID = 23;
    const auto responseText = result.to_string(ControlMessagePayload::CANCEL_SUCCESS, 0);
    EXPECT_EQ(responseText, "23");
    ControlMessagePayload decodedResponse;
    decodedResponse.from_string(ControlMessagePayload::CANCEL_SUCCESS, 0, responseText, 0);
    EXPECT_EQ(decodedResponse.m_actionID, 23);

    result.m_actionID = 0;
    EXPECT_TRUE(result.to_string(ControlMessagePayload::CANCEL_SUCCESS, 0).empty());
    EXPECT_TRUE(result.to_string(ControlMessagePayload::SET_MULTIPLE, 0).empty());
    EXPECT_TRUE(result.to_string(ControlMessagePayload::CANCEL, 0).empty());

    ControlMessagePayload emptyLists;
    EXPECT_TRUE(emptyLists.to_string(ControlMessagePayload::GET_MULTIPLE, 0).empty());
    EXPECT_TRUE(emptyLists.to_string(ControlMessagePayload::GET_RESULT_MULTIPLE, 0).empty());
    emptyLists.multiFields = {"p"};
    EXPECT_THROW(emptyLists.to_string(ControlMessagePayload::GET_RESULT_MULTIPLE, 0),
                 std::invalid_argument);
}

TEST(ControlMessagePayloadTests, RejectsEmptyAndMalformedActionIds)
{
    using griddyn::comms::ControlMessagePayload;
    ControlMessagePayload payload;

    EXPECT_THROW(payload.from_string(ControlMessagePayload::SET, 0, "", 0), std::invalid_argument);
    EXPECT_THROW(payload.from_string(ControlMessagePayload::SET, 0, "(bad)p=1", 0),
                 std::invalid_argument);
    EXPECT_THROW(payload.from_string(ControlMessagePayload::SET, 0, "(19p=1", 0),
                 std::invalid_argument);
    EXPECT_NO_THROW(payload.from_string(ControlMessagePayload::CANCEL_SUCCESS, 0, "", 0));
    EXPECT_EQ(payload.m_actionID, 0);
}

TEST(SchedulerMessagePayloadTests, RoundTripsTargetsThroughSchedulerMessages)
{
    using griddyn::comms::SchedulerMessagePayload;

    const std::vector<double> times{1.25, 2.5};
    const std::vector<double> targets{10.0, 20.0};
    const std::array messageTypes{
        SchedulerMessagePayload::ADD_TARGETS,
        SchedulerMessagePayload::UPDATE_REGULATION_RESERVE,
        SchedulerMessagePayload::UPDATE_REGULATION_TARGET,
    };

    for (const auto messageType : messageTypes) {
        griddyn::CommMessage outgoing(messageType);
        auto* outgoingPayload = outgoing.getPayload<SchedulerMessagePayload>();
        ASSERT_NE(outgoingPayload, nullptr);
        outgoingPayload->loadMessage(times, targets);

        griddyn::CommMessage incoming;
        incoming.from_string(outgoing.to_string());

        EXPECT_EQ(incoming.getMessageType(), messageType);
        const auto* incomingPayload = incoming.getPayload<SchedulerMessagePayload>();
        ASSERT_NE(incomingPayload, nullptr);
        EXPECT_EQ(incomingPayload->m_time, times);
        EXPECT_EQ(incomingPayload->m_target, targets);
    }
}

TEST(SchedulerMessagePayloadTests, HandlesScalarAndMalformedPayloads)
{
    using griddyn::comms::SchedulerMessagePayload;

    SchedulerMessagePayload startup({3.5}, {});
    const auto startupText = startup.to_string(SchedulerMessagePayload::STARTUP, 0);
    SchedulerMessagePayload decodedStartup;
    decodedStartup.from_string(SchedulerMessagePayload::STARTUP, 0, startupText, 0);
    ASSERT_EQ(decodedStartup.m_time.size(), 1U);
    EXPECT_DOUBLE_EQ(decodedStartup.m_time[0], 3.5);
    EXPECT_TRUE(decodedStartup.m_target.empty());

    SchedulerMessagePayload empty;
    EXPECT_THROW(empty.from_string(SchedulerMessagePayload::STARTUP, 0, "", 0),
                 std::invalid_argument);
    EXPECT_THROW(empty.from_string(SchedulerMessagePayload::ADD_TARGETS, 0, "10@1 20", 0),
                 std::invalid_argument);
    EXPECT_THROW(empty.from_string(SchedulerMessagePayload::ADD_TARGETS, 0, "bad@1", 0),
                 std::invalid_argument);
    EXPECT_THROW(empty.from_string(SchedulerMessagePayload::ADD_TARGETS, 0, "1", 2),
                 std::invalid_argument);
    EXPECT_THROW(empty.to_string(SchedulerMessagePayload::STARTUP, 0), std::invalid_argument);

    SchedulerMessagePayload mismatched({1.0}, {});
    EXPECT_THROW(mismatched.to_string(SchedulerMessagePayload::ADD_TARGETS, 0),
                 std::invalid_argument);
}

TEST(SchedulerMessagePayloadTests, AppliesDecodedTargetsToScheduler)
{
    using griddyn::comms::SchedulerMessagePayload;
    class SchedulerProbe: public griddyn::Scheduler {
      public:
        using Scheduler::receiveMessage;
    } scheduler;

    auto sendTargets = [&scheduler](std::uint32_t messageType,
                                    const std::vector<double>& times,
                                    const std::vector<double>& targets) {
        auto outgoing = std::make_shared<griddyn::CommMessage>(messageType);
        auto* outgoingPayload = outgoing->getPayload<SchedulerMessagePayload>();
        if (outgoingPayload == nullptr) {
            throw std::invalid_argument("scheduler payload factory is unavailable");
        }
        outgoingPayload->loadMessage(times, targets);

        auto incoming = std::make_shared<griddyn::CommMessage>();
        incoming->from_string(outgoing->to_string());
        scheduler.receiveMessage(1, incoming);
    };

    sendTargets(SchedulerMessagePayload::ADD_TARGETS, {1.0, 2.0}, {10.0, 20.0});
    EXPECT_DOUBLE_EQ(scheduler.getTarget(), 10.0);

    sendTargets(SchedulerMessagePayload::UPDATE_TARGETS, {3.0}, {30.0});
    EXPECT_DOUBLE_EQ(scheduler.getTarget(), 30.0);
}

TEST(RelayUnitTests, CurrentThresholdsUseAmpsAndThermalEnergyUsesSquaredAmps)
{
    struct BreakerProbe: relays::Breaker {
        using Breaker::mLimit;
    } breaker;
    struct FuseProbe: relays::Fuse {
        using Fuse::limit;
        using Fuse::mp_I2T;
    } fuse;
    relays::TimeOverCurrentRelay relay;
    for (auto* component : std::array<Relay*, 3>{&breaker, &fuse, &relay}) {
        component->set("basepower", 100.0, units::MW);
        component->set("basevoltage", 20000.0, units::V);
    }
    relay.set("voltagebase", 20000.0, units::V);

    breaker.set("limit", 5000.0, units::A);
    fuse.set("limit", 5000.0, units::A);
    fuse.set("i2t", 25e6, units::A * units::A * units::s);
    relay.set("pickup", 5000.0, units::A);
    relay.set("instantaneous", 10000.0, units::A);
    relay.set("resetmargin", 500.0, units::A);
    EXPECT_NEAR(breaker.mLimit, 1.0, 1e-12);
    EXPECT_NEAR(fuse.limit, 1.0, 1e-12);
    EXPECT_NEAR(fuse.mp_I2T, 1.0, 1e-12);
    EXPECT_NEAR(relay.get("pickup"), 1.0, 1e-12);
    EXPECT_NEAR(relay.get("instantaneous"), 2.0, 1e-12);
    EXPECT_NEAR(relay.get("resetmargin"), 0.1, 1e-12);
}

TEST(RelayUnitTests, FrequencyCutoutsUseTheConfiguredHertzBase)
{
    struct BusRelayProbe: relays::BusRelay {
        using BusRelay::mCutoutFrequency;
        using BusRelay::mFrequencyDelay;
    } busRelay;
    struct LoadRelayProbe: relays::LoadRelay {
        using LoadRelay::mCutoutFrequency;
        using LoadRelay::mFrequencyDelay;
    } loadRelay;
    for (auto* relay : std::array<Relay*, 2>{&busRelay, &loadRelay}) {
        relay->set("basefrequency", 50.0, units::Hz);
        relay->set("cutoutfrequency", 47.5, units::Hz);
        relay->set("frequencydelay", 250.0, units::ms);
    }
    EXPECT_NEAR(busRelay.mCutoutFrequency, 0.95, 1e-12);
    EXPECT_NEAR(loadRelay.mCutoutFrequency, 0.95, 1e-12);
    EXPECT_NEAR(static_cast<double>(busRelay.mFrequencyDelay), 0.25, 1e-6);
    EXPECT_NEAR(static_cast<double>(loadRelay.mFrequencyDelay), 0.25, 1e-6);
}

TEST(ZonalRelayTests, IndexedSettersUseTheEntireSuffix)
{
    class InspectableRelay: public relays::ZonalRelay {
      public:
        using ZonalRelay::mZoneCount;
        using ZonalRelay::mZoneDelays;
        using ZonalRelay::mZoneLevels;
    };
    InspectableRelay relay;
    relay.set("zones", 2.0);
    relay.set("level", 0.7);
    relay.set("delay", 0.25);
    relay.set("level10", 7.5);
    relay.set("delay10", 2.0);
    EXPECT_THROW(relay.set("level10oops", 9.0), InvalidParameterValue);
    EXPECT_THROW(relay.set("delay-1", 9.0), InvalidParameterValue);
    EXPECT_THROW(relay.set("level999999999999999999999999", 9.0), InvalidParameterValue);

    ASSERT_EQ(relay.mZoneCount, 11);
    ASSERT_EQ(relay.mZoneLevels.size(), 11U);
    ASSERT_EQ(relay.mZoneDelays.size(), 11U);
    EXPECT_DOUBLE_EQ(relay.mZoneLevels.at(0), 0.7);
    EXPECT_DOUBLE_EQ(relay.mZoneLevels.at(10), 7.5);
    EXPECT_EQ(relay.mZoneDelays.at(0), CoreTime(0.25));
    EXPECT_EQ(relay.mZoneDelays.at(10), CoreTime(2.0));
}

TEST(ZonalRelayTests, ZoneListsAndProtectionMessagesOperateTheSelectedTerminal)
{
    AcBus sending("zone-source");
    AcBus receiving("zone-destination");
    AcLine line(0.01, 0.1, "zone-line_a");
    line.updateBus(&sending, 1);
    line.updateBus(&receiving, 2);
    GridDynSimulation simulation("zone-protection");
    auto* relay = new relays::ZonalRelay;
    simulation.add(relay);
    relay->setSource(&line);
    relay->setSink(&line);
    relay->set("terminal", 2.0);
    relay->set("autoname", 1.0);
    relay->set("levels", "0.8,1.5,2.0");
    relay->set("delay", "0,0.25,0.5");
    EXPECT_THROW(relay->set("levels", "0.8,-1.0"), InvalidParameterValue);
    EXPECT_THROW(relay->set("delay", "0.1,0.2"), InvalidParameterValue);
    EXPECT_THROW(relay->set("delay", "0,-0.1,0.2"), InvalidParameterValue);
    relay->set("commdest", "zone-protection-client");
    relay->set("commtype", "basic");
    relay->setFlag("comm_enabled", true);
    auto client = makeCommunicator("basic", "zone-protection-client", 0);
    client->initialize();
    relay->pFlowInitializeA(0.0, 0);
    relay->dynInitializeA(0.0, 0);
    const std::string relayName = "zone-destination_zone-source_a";
    EXPECT_EQ(relay->getName(), relayName);
    ASSERT_NE(relay->getCondition(0), nullptr);
    ASSERT_NE(relay->getCondition(1), nullptr);
    ASSERT_NE(relay->getCondition(2), nullptr);
    EXPECT_EQ(relay->getCondition(3), nullptr);
    relay->setRootOffset(0, cDaeSolverMode);

    std::uint64_t source = 0;
    const auto expectMessage = [&](std::uint32_t type) {
        const auto message = client->getMessage(source);
        ASSERT_NE(message, nullptr);
        EXPECT_EQ(message->getMessageType(), type);
    };
    relay->rootTrigger(1.0, noInputs, {0, 1, 0}, cDaeSolverMode);
    expectMessage(CommMessage::REMOTE_FAULT_EVENT);
    EXPECT_FALSE(line.switchTest(2));
    EXPECT_EQ(relay->getNextUpdateTime(), 1.25);
    relay->rootTrigger(1.1, noInputs, {1, 0, 0}, cDaeSolverMode);
    expectMessage(CommMessage::LOCAL_FAULT_EVENT);
    expectMessage(CommMessage::BREAKER_TRIP_EVENT);
    EXPECT_FALSE(line.switchTest(1));
    EXPECT_TRUE(line.switchTest(2));
    EXPECT_EQ(relay->getConditionStatus(1), Relay::ConditionStatus::DISABLED);
    EXPECT_EQ(relay->getConditionStatus(2), Relay::ConditionStatus::DISABLED);

    client->transmit(relayName, std::make_shared<CommMessage>(CommMessage::BREAKER_CLOSE_COMMAND));
    EXPECT_FALSE(line.switchTest(2));
    client->transmit(relayName, std::make_shared<CommMessage>(CommMessage::BREAKER_TRIP_COMMAND));
    expectMessage(CommMessage::BREAKER_TRIP_EVENT);
    EXPECT_TRUE(line.switchTest(2));
    client->transmit(relayName, std::make_shared<CommMessage>(CommMessage::BREAKER_OOS_COMMAND));
    EXPECT_EQ(relay->getConditionStatus(0), Relay::ConditionStatus::DISABLED);
    EXPECT_EQ(relay->getConditionStatus(1), Relay::ConditionStatus::DISABLED);
    EXPECT_EQ(relay->getConditionStatus(2), Relay::ConditionStatus::DISABLED);
    const std::unique_ptr<CoreObject> copy(relay->clone());
    EXPECT_NE(dynamic_cast<relays::ZonalRelay*>(copy.get()), nullptr);
}

TEST(TimeOverCurrentRelayTests, IECAndIEEECharacteristics)
{
    relays::TimeOverCurrentRelay relay("toc");
    relay.set("pickup", 1.0);
    relay.set("timedial", 1.0);

    EXPECT_NEAR(relay.operatingTime(2.0), 0.14 / (std::pow(2.0, 0.02) - 1.0), 1e-9);

    relay.set("curve", "iec_very_inverse");
    EXPECT_NEAR(relay.operatingTime(2.0), 13.5, 1e-12);

    relay.set("curve", "ieee_very_inverse");
    EXPECT_NEAR(relay.operatingTime(2.0), (19.61 / 3.0) + 0.491, 1e-9);

    relay.set("curve", "definite_time");
    relay.set("delay", 0.25);
    EXPECT_NEAR(relay.operatingTime(2.0), 0.25, 1e-12);
    EXPECT_EQ(relay.operatingTime(1.0), maxTime);
    EXPECT_EQ(relay.getString("curve"), "definite_time");
}

TEST(TimeOverCurrentRelayTests, InvalidCharacteristicIsRejected)
{
    relays::TimeOverCurrentRelay relay;
    EXPECT_THROW(relay.set("curve", "not_a_curve"), InvalidParameterValue);
}

TEST(TimeOverCurrentRelayTests, PiecewiseTimeCurrentCurveInterpolatesAndClones)
{
    relays::TimeOverCurrentRelay relay("table");
    relay.set("voltagebase", 20.0, units::kV);
    EXPECT_NEAR(relay.get("voltagebase", units::kV), 20.0, 1e-12);
    std::array<relays::TimeOverCurrentRelay::TimeCurrentPoint, 3> points{{
        {.current = 10.0, .time = 9999.0},
        {.current = 12.0, .time = 120.0},
        {.current = 20.0, .time = 10.0},
    }};
    for (auto& point : points) {
        point.current *= 1000.0;
    }
    relay.setTimeCurrentCurve(points, units::A);

    EXPECT_EQ(relay.getString("curve"), "time_current_table");
    EXPECT_EQ(relay.timeCurrentCurveSize(), 3U);
    EXPECT_EQ(relay.operatingTime(relay.get("pickup", units::puA)), maxTime);
    const auto midpoint = relay.get("pickup", units::puA) * (14.0 / 10.0);
    EXPECT_NEAR(relay.operatingTime(midpoint), 92.5, 1e-12);

    auto* clone = dynamic_cast<relays::TimeOverCurrentRelay*>(relay.clone());
    ASSERT_NE(clone, nullptr);
    EXPECT_EQ(clone->timeCurrentCurveSize(), 3U);
    EXPECT_NEAR(clone->operatingTime(midpoint), 92.5, 1e-12);
    delete clone;
}

TEST(CommMessageSerializationTests, StringAndVectorStreamsRoundTripEquivalentBytes)
{
    CommMessage message;
    message.setMessageType(CommMessage::PING_MESSAGE_TYPE);
    message.setPayload(std::vector<char>{'A', '\0', 'B'});

    const std::string dataString = message.toDataString();
    const std::vector<char> dataVector = message.toVector();
    std::string dataStringOutput;
    std::vector<char> dataVectorOutput;
    message.toDataString(dataStringOutput);
    message.toVector(dataVectorOutput);

    EXPECT_EQ(dataString, dataStringOutput);
    EXPECT_EQ(dataVector, dataVectorOutput);
    EXPECT_EQ(std::vector<char>(dataString.begin(), dataString.end()), dataVector);
    std::vector<char> dataArray(dataVector.size());
    EXPECT_EQ(message.toByteArray(dataArray.data(), dataArray.size()),
              static_cast<int>(dataVector.size()));
    EXPECT_EQ(dataArray, dataVector);

    CommMessage fromString;
    fromString.fromDataString(dataString);
    EXPECT_EQ(fromString.toVector(), dataVector);

    CommMessage fromVector;
    fromVector.fromVector(dataVector);
    EXPECT_EQ(fromVector.toDataString(), dataString);
}

TEST(CommMessageSerializationTests, TextAndBinaryControlMessagesPreserveTypeCodeAndPayload)
{
    CommMessage command(ControlPayload::SET, 42);
    auto* payload = command.getPayload<ControlPayload>();
    ASSERT_NE(payload, nullptr);
    payload->m_field = "p";
    payload->m_value = 0.75;
    const auto text = command.to_string();
    CommMessage parsed;
    parsed.from_string(text);
    EXPECT_EQ(parsed.getMessageType(), ControlPayload::SET);
    EXPECT_EQ(parsed.code, 42U);
    ASSERT_NE(parsed.getPayload<ControlPayload>(), nullptr);
    EXPECT_EQ(parsed.getPayload<ControlPayload>()->m_field, "p");
    EXPECT_DOUBLE_EQ(parsed.getPayload<ControlPayload>()->m_value, 0.75);
    CommMessage binary;
    binary.fromVector(command.toVector());
    EXPECT_EQ(binary.to_string(), text);

    CommMessage ping;
    ping.from_string("ping");
    EXPECT_EQ(ping.getMessageType(), CommMessage::PING_MESSAGE_TYPE);
    EXPECT_EQ(ping.to_string(), "ping");
    ping.from_string("type_12345[17]");
    EXPECT_EQ(ping.getMessageType(), 12345U);
    EXPECT_EQ(ping.code, 17U);
    EXPECT_EQ(ping.to_string(), "type_12345[17]");
    ping.from_string("type_12bad");
    EXPECT_EQ(ping.getMessageType(), CommMessage::UNKNOWN_MESSAGE_TYPE);
    ping.from_string("ping:unused");
    EXPECT_EQ(ping.getMessageType(), CommMessage::PING_MESSAGE_TYPE);
    EXPECT_EQ(ping.getPayload<ControlPayload>(), nullptr);

    char smallBuffer = 'x';
    EXPECT_EQ(command.toByteArray(nullptr, 0), -1);
    EXPECT_EQ(command.toByteArray(&smallBuffer, 1), -1);
    EXPECT_EQ(smallBuffer, 'x');
    binary.fromByteArray(&smallBuffer, 1);
    EXPECT_EQ(binary.getMessageType(), CommMessage::UNKNOWN_MESSAGE_TYPE);
}

TEST(CommMessageSerializationTests, PayloadFactoryResolvesNamesAndNumericRanges)
{
    auto& factory = CorePayloadFactory::instance();
    const auto names = factory.getPayloadTypeNames();
    EXPECT_NE(std::find(names.begin(), names.end(), "control"), names.end());
    EXPECT_TRUE(factory.isValidMessage("control"));
    EXPECT_FALSE(factory.isValidMessage("unknown_payload"));
    EXPECT_EQ(factory.getFactory("control"), factory.getFactory(ControlPayload::SET));
    EXPECT_NE(factory.getFactory("control"), nullptr);
    EXPECT_EQ(factory.getFactory("unknown_payload"), nullptr);
    EXPECT_EQ(factory.getFactory(CommMessage::UNKNOWN_MESSAGE_TYPE), nullptr);
    EXPECT_NE(std::dynamic_pointer_cast<ControlPayload>(factory.createPayload("control")), nullptr);
    EXPECT_NE(std::dynamic_pointer_cast<ControlPayload>(
                  factory.createPayload("unknown_payload", ControlPayload::GET)),
              nullptr);
    EXPECT_NE(factory.createPayload("control", ControlPayload::GET), nullptr);
    EXPECT_EQ(factory.createPayload("unknown_payload"), nullptr);
    EXPECT_EQ(getAlarmCode("temperature2"), TEMPERATURE_ALARM2);
    EXPECT_EQ(getAlarmCode("unknown_alarm"), 0xFFFFFFFFU);
}

TEST(CommunicatorTests, BufferedManagerConfigurationAndAddressedPing)
{
    comms::CommManager configuration;
    ASSERT_TRUE(configuration.set("commname", "coverage_sender"));
    ASSERT_TRUE(configuration.set("commtype", "basic"));
    ASSERT_TRUE(configuration.set("commid", 90001.0));
    ASSERT_TRUE(configuration.set("destination", "coverage_receiver"));
    ASSERT_TRUE(configuration.setFlag("comm::autopingenabled", false));
    EXPECT_FALSE(configuration.setFlag("other", true));
    EXPECT_FALSE(configuration.set("other", 1.0));
    EXPECT_FALSE(configuration.set("other", "value"));
    EXPECT_THROW(configuration.set("destination", "#12x"), std::invalid_argument);
    ASSERT_TRUE(configuration.set("destination", "#90002"));
    comms::CommManager copy(configuration);
    EXPECT_EQ(copy.getName(), "coverage_sender");
    EXPECT_EQ(copy.destName(), "coverage_receiver");
    EXPECT_EQ(copy.destId(), 90002U);
    auto sender = copy.build();
    ASSERT_NE(sender, nullptr);
    EXPECT_FALSE(sender->autoPingEnabled);
    EXPECT_EQ(sender->getCommID(), 90001U);
    ASSERT_TRUE(copy.setFlag("comm::autopingenabled", true));
    EXPECT_TRUE(sender->autoPingEnabled);
    comms::CommManager builtCopy(copy);
    ASSERT_NE(builtCopy.getCommLink(), nullptr);
    EXPECT_NE(builtCopy.getCommLink(), sender);

    Communicator receiver("coverage_receiver", 90002);
    sender->initialize();
    receiver.initialize();
    auto core = CommunicationsCore::instance();
    EXPECT_EQ(core->lookup(90002), "coverage_receiver");
    Communicator duplicate("coverage_other", 90002);
    EXPECT_THROW(duplicate.initialize(), std::invalid_argument);
    EXPECT_EQ(core->lookup("coverage_other"), 0U);
    EXPECT_THROW(receiver.initialize(), std::invalid_argument);

    sender->ping(receiver.getCommID());
    sender->ping(receiver.getName());
    EXPECT_EQ(sender->getLastPingTime(), timeZero);
    EXPECT_FALSE(sender->messagesAvailable());
    std::uint64_t source = 0;
    for (int ping = 0; ping < 2; ++ping) {
        auto message = receiver.getMessage(source);
        ASSERT_NE(message, nullptr);
        EXPECT_EQ(message->getMessageType(), CommMessage::PING_MESSAGE_TYPE);
        EXPECT_EQ(source, sender->getCommID());
    }
    EXPECT_FALSE(receiver.messagesAvailable());
    auto message = std::make_shared<CommMessage>(CommMessage::LOCAL_FAULT_EVENT);
    copy.send(message);
    EXPECT_EQ(receiver.getMessage(source), message);
}

TEST(CommunicatorTests, NameAndIdUseDistinctSetterTypes)
{
    Communicator communicator("initial", 12);
    HelperObject& helper = communicator;
    helper.set("name", "renamed");
    EXPECT_EQ(helper.getName(), "renamed");
    EXPECT_EQ(communicator.getCommID(), 12U);
    helper.set("id", 34.0);
    EXPECT_EQ(communicator.getCommID(), 34U);
    EXPECT_THROW(helper.set("id", "other"), UnrecognizedParameter);
    EXPECT_THROW(helper.set("name", 56.0), UnrecognizedParameter);
    EXPECT_THROW(helper.set("id", -1.0), InvalidParameterValue);
    EXPECT_THROW(helper.set("id", 0x1p64), InvalidParameterValue);
    EXPECT_THROW(helper.set("id", std::numeric_limits<double>::quiet_NaN()), InvalidParameterValue);
    EXPECT_EQ(helper.getName(), "renamed");
    EXPECT_EQ(communicator.getCommID(), 34U);
}

TEST(CommunicatorTests, NumericFlagUsesFiniteNonzeroValues)
{
    Communicator communicator;
    for (const double value : {0.05, -1.0}) {
        communicator.set("autopingenabled", 0.0);
        EXPECT_FALSE(communicator.autoPingEnabled);
        communicator.set("autopingenabled", value);
        EXPECT_TRUE(communicator.autoPingEnabled);
    }
    EXPECT_THROW(communicator.set("autopingenabled", std::numeric_limits<double>::infinity()),
                 InvalidParameterValue);
    EXPECT_TRUE(communicator.autoPingEnabled);
}

TEST(CommunicatorTests, BasicNamedTransportRoutesAndCleansUp)
{
    auto sender = makeCommunicator("", "relay_unit_sender", 0);
    auto receiver = makeCommunicator("", "relay_unit_receiver", 0);
    ASSERT_NE(sender, nullptr);
    ASSERT_NE(receiver, nullptr);

    sender->initialize();
    receiver->initialize();

    auto message = std::make_shared<CommMessage>(CommMessage::LOCAL_FAULT_EVENT);
    sender->transmit("relay_unit_receiver", message);
    ASSERT_TRUE(receiver->messagesAvailable());

    std::uint64_t source = 0;
    auto received = receiver->getMessage(source);
    ASSERT_NE(received, nullptr);
    EXPECT_EQ(received->getMessageType(), CommMessage::LOCAL_FAULT_EVENT);
    EXPECT_EQ(source, sender->getCommID());

    sender.reset();
    receiver.reset();
    EXPECT_EQ(CommunicationsCore::instance()->lookup("relay_unit_sender"), 0U);
    EXPECT_EQ(CommunicationsCore::instance()->lookup("relay_unit_receiver"), 0U);
}

TEST(RelaySensorTests, InvalidOutputConfigurationFailsWithoutIndexingPastVectors)
{
    Sensor sensor("invalidSensor");
    sensor.set("outputname0", std::string_view{"unbound"});
    sensor.dynInitializeA(0.0, 0);
    IOdata fields;
    EXPECT_THROW(sensor.dynInitializeB({}, {}, fields), InvalidParameterValue);
}

TEST_F(RelayTests, RelayTest1)
{
    std::string fileName = std::string(RELAY_TEST_DIRECTORY "relay_test1.xml");

    gds = readSimXMLFile(fileName);

    gds->dynInitialize(timeZero);

    auto* zonalRelay = dynamic_cast<relays::ZonalRelay*>(gds->getRelay(0));
    EXPECT_NE(zonalRelay, nullptr);
}

TEST_F(RelayTests, RelayTest2)
{
    // Verify the reader creates both sides of a zonal relay and its configured conditions.
    std::string fileName = std::string(RELAY_TEST_DIRECTORY "relay_test2.xml");

    gds = readSimXMLFile(fileName);

    ASSERT_EQ(gds->dynInitialize(timeZero), 0);

    auto* firstRelay = dynamic_cast<relays::ZonalRelay*>(gds->getRelay(0));
    ASSERT_NE(firstRelay, nullptr);
    ASSERT_NE(firstRelay->getCondition(0), nullptr);
    ASSERT_NE(firstRelay->getCondition(1), nullptr);
    EXPECT_EQ(firstRelay->getConditionStatus(0), Relay::ConditionStatus::ACTIVE);
    EXPECT_EQ(firstRelay->getConditionStatus(1), Relay::ConditionStatus::ACTIVE);
    auto* secondRelay = dynamic_cast<relays::ZonalRelay*>(gds->getRelay(1));
    ASSERT_NE(secondRelay, nullptr);
    ASSERT_NE(secondRelay->getCondition(0), nullptr);
    ASSERT_NE(secondRelay->getCondition(1), nullptr);

    auto obj = dynamic_cast<Link*>(gds->find("bus2_to_bus3"));
    ASSERT_NE(obj, nullptr);
    EXPECT_TRUE(obj->isConnected());
    std::vector<double> voltageValues;
    gds->getVoltage(voltageValues);
    EXPECT_EQ(voltageValues.size(), 3U);
    requireState(GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
}

TEST_F(RelayTests, RelayTestMulti)
{
    // Verify that library relay definitions expand across multiple links.
    std::string fileName = std::string(RELAY_TEST_DIRECTORY "relay_test_multi.xml");

    gds = readSimXMLFile(fileName);

    ASSERT_EQ(gds->dynInitialize(timeZero), 0);
    int cnt = gds->getInt("relaycount");

    EXPECT_EQ(cnt, 12);

    auto obj = dynamic_cast<Link*>(gds->find("bus2_to_bus3"));
    ASSERT_NE(obj, nullptr);
    EXPECT_TRUE(obj->isConnected());
    EXPECT_FALSE(obj->switchTest(1));
    EXPECT_FALSE(obj->switchTest(2));
    std::vector<double> voltageValues;
    gds->getVoltage(voltageValues);

    EXPECT_EQ(voltageValues.size(), 4U);
    for (int index = 0; index < cnt; ++index) {
        auto* relay = dynamic_cast<relays::ZonalRelay*>(gds->getRelay(index));
        ASSERT_NE(relay, nullptr);
        ASSERT_NE(relay->getCondition(0), nullptr);
        ASSERT_NE(relay->getCondition(1), nullptr);
    }
    requireState(GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
}

TEST_F(RelayTests, RelayTestBasicCommunicationFixture)
{
    const std::string fileName = std::string(RELAY_TEST_DIRECTORY "relay_test3.xml");

    gds = readSimXMLFile(fileName);
    ASSERT_EQ(gds->dynInitialize(timeZero), 0);

    auto* terminalOne = dynamic_cast<relays::ZonalRelay*>(gds->getRelay(0));
    auto* terminalTwo = dynamic_cast<relays::ZonalRelay*>(gds->getRelay(1));
    ASSERT_NE(terminalOne, nullptr);
    ASSERT_NE(terminalTwo, nullptr);
    EXPECT_NE(CommunicationsCore::instance()->lookup("bus2bus3"), 0U);
    EXPECT_NE(CommunicationsCore::instance()->lookup("bus3bus2"), 0U);
    EXPECT_NE(terminalOne->getCondition(0), nullptr);
    EXPECT_NE(terminalTwo->getCondition(0), nullptr);
}

TEST_F(RelayTests, TimeOverCurrentRelayFixture)
{
    const std::string fileName =
        std::string(RELAY_TEST_DIRECTORY "test_time_overcurrent_relay.xml");

    gds = readSimXMLFile(fileName);
    ASSERT_EQ(gds->dynInitialize(timeZero), 0);

    auto* relay = dynamic_cast<relays::TimeOverCurrentRelay*>(gds->getRelay(0));
    ASSERT_NE(relay, nullptr);
    EXPECT_EQ(relay->getString("curve"), "definite_time");
    EXPECT_NEAR(relay->get("pickup"), 1.0, 1e-12);
    EXPECT_NEAR(relay->get("delay"), 0.02, 1e-12);

    auto* line = dynamic_cast<Link*>(gds->find("bus2_to_bus3"));
    ASSERT_NE(line, nullptr);
    EXPECT_FALSE(line->switchTest(1));
    EXPECT_LT(line->getCurrent(1), relay->get("pickup"));

    gds->run();

    EXPECT_TRUE(line->switchTest(1));
    EXPECT_EQ(relay->get("tripped"), 1.0);
}

TEST_F(RelayTests, TimeOverCurrentRelaySecondaryInstantaneousFixture)
{
    const std::string fileName =
        std::string(RELAY_TEST_DIRECTORY "test_time_overcurrent_secondary.xml");

    gds = readSimXMLFile(fileName);
    ASSERT_EQ(gds->dynInitialize(timeZero), 0);

    auto* relay = dynamic_cast<relays::TimeOverCurrentRelay*>(gds->getRelay(0));
    ASSERT_NE(relay, nullptr);
    auto* load = gds->find("bus2::load2");
    ASSERT_NE(load, nullptr);
    EXPECT_TRUE(load->isEnabled());
    EXPECT_FALSE(relay->get("tripped") > 0.5);
    ASSERT_NE(relay->getCondition(1), nullptr);
    EXPECT_FALSE(relay->checkCondition(0));
    EXPECT_FALSE(relay->checkCondition(1));

    // The secondary-object path measures apparent current as S/V rather than
    // asking a load for a link-terminal current.  Change the load directly so
    // both the pickup and high-set conditions can be checked without creating
    // a discontinuity in the dynamic solver just for this reader test.
    load->set("p", 1.5);
    EXPECT_TRUE(relay->checkCondition(0));
    EXPECT_TRUE(relay->checkCondition(1));
    EXPECT_EQ(relay->triggerAction(0), ChangeCode::PARAMETER_CHANGE);

    EXPECT_FALSE(load->isEnabled());
    EXPECT_TRUE(relay->get("tripped") > 0.5);
}

TEST_F(RelayTests, DyrLoadsConstrainedTIOCR1TransformerRelay)
{
    const std::string fileName = std::string(RELAY_TEST_DIRECTORY "test_tiocr1_dyr.xml");
    gds = readSimXMLFile(fileName);
    gds->set("basepower", 125.0, units::MW);

    auto* highSide = gds->getBus(0);
    auto* lowSide = gds->getBus(1);
    auto* transformer = dynamic_cast<links::AdjustableTransformer*>(gds->find("high_to_low"));
    ASSERT_NE(highSide, nullptr);
    ASSERT_NE(lowSide, nullptr);
    ASSERT_NE(transformer, nullptr);

    const auto dyrFile = std::filesystem::temp_directory_path() /
        ("griddyn_tiocr1_" + std::to_string(gds->getID()) + ".dyr");
    {
        std::ofstream output(dyrFile);
        ASSERT_TRUE(output.good());
        output << highSide->getUserID() << " 'TIOCR1' " << lowSide->getUserID() << " 1 1 1 "
               << lowSide->getUserID() << " BL " << highSide->getUserID() << " "
               << lowSide->getUserID() << " 1 " << highSide->getUserID() << " "
               << lowSide->getUserID() << " 1 " << highSide->getUserID() << " "
               << lowSide->getUserID()
               << " 1 10.05 9999 10.60 120 11.88 60 14.08 30 20.66 10 20.66 10"
               << " 0.05 1 /\n";
    }
    try {
        loadDyr(gds.get(), dyrFile.string(), BasicReaderInfo{});
    }
    catch (...) {
        std::filesystem::remove(dyrFile);
        throw;
    }
    std::filesystem::remove(dyrFile);

    ASSERT_EQ(gds->getInt("relaycount"), 1);
    auto* relay = dynamic_cast<relays::TimeOverCurrentRelay*>(gds->getRelay(0));
    ASSERT_NE(relay, nullptr);
    EXPECT_EQ(relay->getString("curve"), "time_current_table");
    EXPECT_EQ(relay->get("terminal"), 2.0);
    EXPECT_EQ(relay->timeCurrentCurveSize(), 6U);
    EXPECT_NEAR(relay->get("pickup", units::A), 10050.0, 1e-9);
    EXPECT_NEAR(relay->get("pickup", units::puA), 10050.0 * 20000.0 / 125e6, 1e-12);
    const auto secondPoint = 10600.0 * 20000.0 / 125e6;
    EXPECT_NEAR(relay->operatingTime(secondPoint), 120.0, 1e-9);
}

TEST_F(RelayTests, DyrRejectsUnsupportedTIOCR1Variant)
{
    const std::string fileName = std::string(RELAY_TEST_DIRECTORY "test_tiocr1_dyr.xml");
    gds = readSimXMLFile(fileName);

    auto* highSide = gds->getBus(0);
    auto* lowSide = gds->getBus(1);
    ASSERT_NE(highSide, nullptr);
    ASSERT_NE(lowSide, nullptr);

    const auto dyrFile = std::filesystem::temp_directory_path() /
        ("griddyn_tiocr1_unsupported_" + std::to_string(gds->getID()) + ".dyr");
    {
        std::ofstream output(dyrFile);
        ASSERT_TRUE(output.good());
        output << highSide->getUserID() << " 'TIOCR1' " << lowSide->getUserID() << " 1 1 1 "
               << lowSide->getUserID() << " BL " << highSide->getUserID() << " "
               << lowSide->getUserID() << " 1 " << highSide->getUserID() << " "
               << lowSide->getUserID() << " 1 " << highSide->getUserID() << " "
               << lowSide->getUserID()
               << " 1 10.05 9999 10.60 120 11.88 60 14.08 30 20.66 10 20.66 10"
               << " 0.04 1 /\n";
    }

    EXPECT_THROW(loadDyr(gds.get(), dyrFile.string(), BasicReaderInfo{}), InvalidParameterValue);
    std::filesystem::remove(dyrFile);
}

TEST_F(RelayTests, TestBusRelay)
{
    std::string fileName = std::string(RELAY_TEST_DIRECTORY "test_bus_relay.xml");
    simpleRunTestXML(fileName);
}

TEST_F(RelayTests, TestDifferentialRelay)
{
    std::string fileName = std::string(RELAY_TEST_DIRECTORY "test_differential_relay.xml");
    gds = readSimXMLFile(fileName);
    gds->consolePrintLevel = PrintLevel::SUMMARY;
    gds->run();
    auto* obj = gds->find("bus1_to_bus3");
    ASSERT_NE(obj, nullptr);
    EXPECT_FALSE(static_cast<GridComponent*>(obj)->isConnected());
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);
}

TEST_F(RelayTests, TestControlRelay)
{
    std::string fileName = std::string(RELAY_TEST_DIRECTORY "test_control_relay.xml");
    gds = readSimXMLFile(fileName);
    // gds->consolePrintLevel = PrintLevel::NO_PRINT;
    auto* obj = gds->find("bus4::load4");
    auto* controlRelay = dynamic_cast<relays::ControlRelay*>(gds->getRelay(0));
    ASSERT_NE(obj, nullptr);
    ASSERT_NE(controlRelay, nullptr);
    gds->dynInitialize();

    auto comm = makeCommunicator("", "control", 0);
    comm->initialize();

    auto controlMessage = std::make_shared<CommMessage>(comms::ControlMessagePayload::SET);
    auto* data = controlMessage->getPayload<comms::ControlMessagePayload>();
    ASSERT_NE(data, nullptr);
    data->m_field = "P";
    data->m_value = 1.3;

    comm->transmit("cld4", controlMessage);

    EXPECT_TRUE(comm->messagesAvailable());
    std::uint64_t src;
    auto rep = comm->getMessage(src);
    ASSERT_TRUE(rep);
    EXPECT_EQ(rep->getMessageType(), comms::ControlMessagePayload::SET_SUCCESS);
    auto ldr = obj->get("p");
    EXPECT_NEAR(ldr, 1.3, (std::abs(1.3) * 1e-6) + 1e-12);
    // send a get request
    controlMessage->setMessageType(comms::ControlMessagePayload::GET);
    auto* getData = controlMessage->getPayload<comms::ControlMessagePayload>();
    ASSERT_NE(getData, nullptr);
    getData->m_field = "q";

    comm->transmit("cld4", controlMessage);
    rep = comm->getMessage(src);
    ASSERT_TRUE(rep);
    EXPECT_EQ(rep->getMessageType(), comms::ControlMessagePayload::GET_RESULT);
    EXPECT_NEAR(rep->getPayload<comms::ControlMessagePayload>()->m_value,
                0.126,
                (std::abs(0.126) * 1e-5) + 1e-12);
}

TEST_F(RelayTests, TestRelayComms)
{
    std::string fileName = std::string(RELAY_TEST_DIRECTORY "test_relay_comms.xml");
    gds = readSimXMLFile(fileName);
    // gds->consolePrintLevel = PrintLevel::NO_PRINT;
    gds->dynInitialize();
    auto* obj = gds->find("sensor1");
    ASSERT_NE(obj, nullptr);
    double val = obj->get("current1");
    EXPECT_NE(val, kNullVal);
    val = obj->get("current2");
    EXPECT_NE(val, kNullVal);
    val = obj->get("voltage");
    EXPECT_NE(val, kNullVal);
    val = obj->get("angle");
    EXPECT_NE(val, kNullVal);
}

TEST_F(RelayTests, PmuTest1)
{
    std::string fileName = std::string(RELAY_TEST_DIRECTORY "pmu_test1.xml");

    gds = readSimXMLFile(fileName);

    gds->dynInitialize(timeZero);

    auto* pmu = dynamic_cast<relays::Pmu*>(gds->getRelay(0));
    ASSERT_NE(pmu, nullptr);

    auto* bus3 = gds->getBus(2);
    ASSERT_NE(bus3, nullptr);
    EXPECT_TRUE(isSameObject(bus3, pmu->find("target")));
    EXPECT_NEAR(bus3->getVoltage(),
                pmu->getOutput(0),
                (std::abs(pmu->getOutput(0)) * 1e-6) + 1e-12);

    EXPECT_NEAR(pmu->get("voltage"),
                pmu->getOutput(0),
                (std::abs(pmu->getOutput(0)) * 1e-6) + 1e-12);

    double val = pmu->get("voltage");
    double ang = pmu->get("angle");
    double freq = pmu->get("freq");
    gds->run(20);
    double val2 = pmu->get("voltage");
    double ang2 = pmu->get("angle");
    double freq2 = pmu->get("freq");
    double rocof2 = pmu->get("rocof");
    gds->run(40);
    double val3 = pmu->get("voltage");
    double ang3 = pmu->get("angle");
    double freq3 = pmu->get("freq");
    double rocof3 = pmu->get("rocof");

    EXPECT_NE(val, val2);
    EXPECT_NE(val2, val3);
    EXPECT_GT(freq2, freq);
    EXPECT_GT(freq3, freq2);
    EXPECT_NE(ang, ang3);
    EXPECT_NE(ang, ang2);

    EXPECT_GT(rocof2, 0.0);
    EXPECT_GT(rocof3, 0.0);
}

TEST(RelayDescriptionTests, ArrayBindingsAndLocalFlags)
{
    DGPRCT1 relay;
    EXPECT_TRUE(relay.getModelDescription().describesExactType(relay));
    relay.set("FL1", 57.0, units::Hz);
    relay.set("tfl1", 100.0, units::ms);
    relay.set("VEn", 0.01);
    relay.set("sampled", 1.0);
    relay.set("ts", 25.0, units::ms);
    EXPECT_DOUBLE_EQ(relay.get("fl1", units::Hz), 57.0);
    EXPECT_NEAR(relay.get("tfl1"), 0.1, 1e-8);
    EXPECT_TRUE(relay.getFlag("ven"));
    EXPECT_DOUBLE_EQ(relay.get("ven"), 1.0);
    EXPECT_TRUE(relay.getFlag("sampled"));
    EXPECT_FALSE(relay.getFlag("continuous"));
    EXPECT_NEAR(relay.get("period"), 0.025, 1e-8);

    const auto snapshot = ModelFieldSnapshot::capture(relay, FieldSnapshotLevel::PARAMETERS);
    relay.set("fl1", 55.0);
    relay.setFlag("ven", false);
    snapshot.restore(relay);
    EXPECT_DOUBLE_EQ(relay.get("fl1"), 57.0);
    EXPECT_TRUE(relay.getFlag("ven"));
}

TEST(RelayDescriptionTests, SensorIndexedDispatchPreservesRoutingAndParentCommands)
{
    class RoutingSensor: public Sensor {
      public:
        [[nodiscard]] int outputRoute(std::size_t index) const { return outputs.at(index); }
        [[nodiscard]] int inputRoute(std::size_t index) const { return blockInputs.at(index); }
    };
    RoutingSensor sensor;
    sensor.set("output", 0.0);
    sensor.set("output_0", 3.0);
    sensor.set("blockinput0", 2.0);
    sensor.set("process#2", 5.0);
    EXPECT_EQ(sensor.outputRoute(0), 3);
    EXPECT_EQ(sensor.inputRoute(0), 2);
    EXPECT_EQ(sensor.inputRoute(2), 5);
    sensor.set("output1", "input0");
    EXPECT_EQ(sensor.outputRoute(1), 0);
    sensor.set("terminal", 2.0);
    EXPECT_DOUBLE_EQ(sensor.get("terminal"), 2.0);
    sensor.set("direct", 1.0);
    EXPECT_TRUE(sensor.getFlag("direct_io"));
    sensor.set("sampled", 1.0);
    EXPECT_TRUE(sensor.getFlag("sampled"));
    sensor.set("ts", 25.0, units::ms);
    EXPECT_NEAR(sensor.get("period"), 0.025, 1e-8);
    EXPECT_THROW(sensor.set("output-1", 1.0), UnrecognizedParameter);
    EXPECT_NO_THROW(sensor.set("# comment", kNullVal));
    EXPECT_EQ(sensor.outputRoute(0), 3);
}
