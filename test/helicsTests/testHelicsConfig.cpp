/*
 * Copyright (c) 2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "griddyn/GridDynSimulation.h"
#include "griddyn/comms/CommMessage.h"
#include "griddyn/comms/CommunicationsCore.h"
#include "griddyn/comms/Communicator.h"
#include "griddyn/comms/ControlMessage.h"
#include "helics/helicsRunner.h"
#include "helics/helicsSupport.h"
#include <cmath>
#include <complex>
#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <vector>

namespace {
constexpr char fixtures[] = GRIDDYN_HELICS_TEST_DIRECTORY;
}  // namespace

TEST(HelicsConfig, ExchangesValuesAndMessagesWithAPeer)
{
    using griddyn::helicsLib::HelicsRunner;
    helics::FederateInfo info(helics::CoreType::INPROC);
    info.coreName = "griddyn_info_test";
    info.coreInitString = "--federates=2 --autobroker --timeout=5s";
    info.setProperty(HELICS_PROPERTY_TIME_PERIOD, 1.0);
    helics::CombinationFederate peer("peer", info);
    auto& command = peer.registerGlobalPublication<double>("load_command", "kW");
    auto& complexCommand = peer.registerGlobalPublication<std::complex<double>>("complex_command");
    auto& vectorCommand = peer.registerGlobalPublication<std::vector<double>>("vector_command");
    auto& power = peer.registerSubscription("griddyn/load_power", "MW");
    auto& complexPower = peer.registerSubscription("griddyn/complex_power");
    auto& voltageV = peer.registerSubscription("griddyn/voltage_v");
    auto& voltageKV = peer.registerSubscription("griddyn/voltage_kv");
    auto& endpoint = peer.registerGlobalEndpoint("peer_endpoint");
    endpoint.setDefaultDestination("griddyn/load_messages");

    HelicsRunner runner;
    ASSERT_EQ(runner.InitializeFromString(std::string{"\""} + fixtures + "info_model.json\""), 0);
    peer.enterExecutingModeAsync();
    runner.simInitialize();
    peer.enterExecutingModeComplete();
    EXPECT_NEAR(power.getValue<double>(), 50.0, 1e-8);
    EXPECT_EQ(complexPower.getValue<std::complex<double>>(), (std::complex{0.5, 0.2}));
    EXPECT_NEAR(voltageV.getValue<double>(), 12470.0, 1e-8);
    EXPECT_NEAR(voltageKV.getValue<double>(), 12.47, 1e-8);

    command.publish(80000.0);
    endpoint.send("0.35");
    peer.requestTimeAsync(1.0);
    EXPECT_EQ(runner.Step(11.0), 11.0);
    EXPECT_EQ(peer.requestTimeComplete(), 1.0);

    const auto* load = runner.getSim()->find("swing::demand");
    ASSERT_NE(load, nullptr);
    EXPECT_NEAR(load->get("p"), 0.8, 1e-8);
    EXPECT_NEAR(load->get("q"), 0.35, 1e-8);

    vectorCommand.publish(std::vector{0.1, 0.24});
    peer.requestTimeAsync(2.0);
    EXPECT_EQ(runner.Step(12.0), 12.0);
    EXPECT_EQ(peer.requestTimeComplete(), 2.0);
    EXPECT_NEAR(power.getValue<double>(), 80.0, 1e-8);
    EXPECT_NEAR(load->get("q"), 0.24, 1e-8);
    bool receivedUpdatedQ = false;
    while (auto message = endpoint.getMessage()) {
        receivedUpdatedQ |= std::abs(std::stod(std::string{message->to_string()}) - 0.35) < 1e-8;
    }
    EXPECT_TRUE(receivedUpdatedQ);

    complexCommand.publish(std::complex{0.65, 0.25});
    peer.requestTimeAsync(3.0);
    EXPECT_EQ(runner.Step(12.5), 12.5);
    EXPECT_EQ(peer.requestTimeComplete(), 3.0);
    EXPECT_NEAR(load->get("p"), 0.8, 1e-8);
    EXPECT_EQ(runner.Step(13.0), 13.0);
    EXPECT_NEAR(load->get("p"), 0.65, 1e-8);
    EXPECT_NEAR(load->get("q"), 0.25, 1e-8);

    runner.Finalize();
    peer.finalize();
}

TEST(HelicsConfig, RequiresConfiguration)
{
    griddyn::helicsLib::HelicsRunner runner;
    EXPECT_THAT([&runner]() { runner.simInitialize(); },
                testing::ThrowsMessage<griddyn::ExecutionFailure>(
                    testing::HasSubstr("requires --helics-config or a model HELICS section")));
}

TEST(HelicsConfig, RejectsDirectHelicsObjects)
{
    griddyn::helicsLib::HelicsRunner runner;
    EXPECT_THAT(
        [&runner]() {
            runner.InitializeFromString(std::string{"\""} + fixtures + "legacy_object.xml\"");
        },
        testing::ThrowsMessage<griddyn::FileOperationError>(
            testing::HasSubstr("move the HELICS load declaration")));
}

TEST(HelicsConfig, InvalidMappingIdentifiesInterfaceAndObject)
{
    griddyn::helicsLib::HelicsRunner runner;
    ASSERT_EQ(runner.InitializeFromString(std::string{"\""} + fixtures + "info_model.xml\""), 0);
    runner.setHelicsConfig(std::string{fixtures} + "invalid_info.json");

    EXPECT_THAT([&runner]() { runner.simInitialize(); },
                testing::ThrowsMessage<griddyn::ExecutionFailure>(
                    testing::AllOf(testing::HasSubstr("bad_binding"),
                                   testing::HasSubstr("missing_load"))));
}

TEST(HelicsConfig, RoutesCommunicatorMessagesAndRelayReplies)
{
    using griddyn::CommMessage;
    using griddyn::CommunicationsCore;
    using griddyn::Communicator;
    using griddyn::comms::ControlMessagePayload;

    helics::FederateInfo info(helics::CoreType::INPROC);
    info.coreName = "griddyn_comm_test";
    info.coreInitString = "--federates=2 --autobroker --timeout=5s";
    info.setProperty(HELICS_PROPERTY_TIME_PERIOD, 1.0);
    helics::CombinationFederate peer("peer", info);
    auto& defaultPeer = peer.registerGlobalEndpoint("default_peer");
    auto& requestPeer = peer.registerGlobalEndpoint("request_peer");

    Communicator application("application", 82);
    Communicator local("local_comm", 83);
    application.initialize();
    local.initialize();
    local.setCommID(84);

    griddyn::helicsLib::HelicsRunner runner;
    ASSERT_EQ(runner.InitializeFromString(std::string{"\""} + fixtures +
                                          "communicator_model.json\""),
              0);
    peer.enterExecutingModeAsync();
    runner.simInitialize();
    peer.enterExecutingModeComplete();

    auto notification = std::make_shared<CommMessage>(CommMessage::ALARM_TRIGGER_EVENT, 17);
    application.transmit(local.getCommID(), notification);
    std::uint64_t sender = 0;
    EXPECT_EQ(local.getMessage(sender), notification);
    EXPECT_EQ(sender, application.getCommID());
    application.transmit(std::uint64_t{0}, notification);
    application.transmit("request_peer", notification);

    CommMessage request(ControlMessagePayload::SET);
    auto* payload = request.getPayload<ControlMessagePayload>();
    ASSERT_NE(payload, nullptr);
    payload->m_field = "p";
    payload->m_actionID = 19;
    payload->m_value = 0.73;
    requestPeer.sendTo(request.toDataString(), "griddyn_comm/control");
    requestPeer.sendTo(notification->toDataString(), "griddyn_comm/application");
    requestPeer.sendTo("invalid archive", "griddyn_comm/application");

    peer.requestTimeAsync(1.0);
    EXPECT_EQ(runner.Step(1.0), 1.0);
    EXPECT_EQ(peer.requestTimeComplete(), 1.0);
    const auto* load = runner.getSim()->find("swing::demand");
    ASSERT_NE(load, nullptr);
    EXPECT_DOUBLE_EQ(load->get("p"), 0.73);
    const auto inbound = application.getMessage(sender);
    ASSERT_NE(inbound, nullptr);
    EXPECT_EQ(inbound->getMessageType(), CommMessage::ALARM_TRIGGER_EVENT);
    EXPECT_EQ(inbound->code, 17U);
    EXPECT_NE(sender, 0U);
    EXPECT_FALSE(application.messagesAvailable());
    application.transmit(sender, std::make_shared<CommMessage>(CommMessage::ALARM_CLEARED_EVENT));

    peer.requestTimeAsync(2.0);
    EXPECT_EQ(runner.Step(2.0), 2.0);
    EXPECT_EQ(peer.requestTimeComplete(), 2.0);
    peer.requestTimeAsync(3.0);
    EXPECT_EQ(runner.Step(3.0), 3.0);
    EXPECT_EQ(peer.requestTimeComplete(), 3.0);

    auto outgoing = defaultPeer.getMessage();
    ASSERT_NE(outgoing, nullptr);
    CommMessage outgoingNotification;
    outgoingNotification.fromDataString(outgoing->to_string());
    EXPECT_EQ(outgoingNotification.getMessageType(), CommMessage::ALARM_TRIGGER_EVENT);
    EXPECT_EQ(outgoingNotification.code, 17U);
    EXPECT_FALSE(defaultPeer.hasMessage());

    bool sawNamedSend = false;
    bool sawNumericReply = false;
    bool sawControlResult = false;
    while (const auto incoming = requestPeer.getMessage()) {
        CommMessage response;
        response.fromDataString(incoming->to_string());
        switch (response.getMessageType()) {
            case CommMessage::ALARM_TRIGGER_EVENT:
                sawNamedSend = true;
                break;
            case CommMessage::ALARM_CLEARED_EVENT:
                sawNumericReply = true;
                break;
            case ControlMessagePayload::SET_SUCCESS: {
                sawControlResult = true;
                const auto* result = response.getPayload<ControlMessagePayload>();
                ASSERT_NE(result, nullptr);
                EXPECT_EQ(result->m_actionID, 19U);
                break;
            }
            default:
                ADD_FAILURE() << "unexpected CommMessage type " << response.getMessageType();
        }
    }
    EXPECT_TRUE(sawNamedSend);
    EXPECT_TRUE(sawNumericReply);
    EXPECT_TRUE(sawControlResult);

    runner.Finalize();
    EXPECT_NE(CommunicationsCore::instance()->send(application.getCommID(),
                                                   "request_peer",
                                                   notification),
              SEND_SUCCESS);
    peer.finalize();
}
