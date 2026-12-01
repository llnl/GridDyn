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
#include <future>
#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <helics/core/Core.hpp>
#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>
#include <vector>

namespace {
constexpr char fixtures[] = GRIDDYN_HELICS_TEST_DIRECTORY;

helics::FederateInfo controlPeerInfo()
{
    helics::FederateInfo info(helics::CoreType::INPROC);
    info.coreName = "griddyn_control_test";
    info.coreInitString = "--federates=2 --autobroker --timeout=5s";
    info.setProperty(HELICS_PROPERTY_TIME_PERIOD, 1.0);
    return info;
}

constexpr char controlConfig[] = R"({
    "name": "grid_control",
    "coreType": "inproc",
    "coreName": "griddyn_control_test",
    "coreInitString": "--federates=2 --autobroker --timeout=5s",
    "period": 1,
    "publications": [{
        "key": "load_power", "type": "double", "unit": "MW",
        "info": {"object": "swing::demand", "property": "p"}
    }]
})";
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

TEST(HelicsConfig, BindsInterfacesSelectedDuringConnectorNegotiation)
{
    helics::FederateInfo info(helics::CoreType::INPROC);
    info.coreName = "griddyn_connector_test";
    info.coreInitString = "--federates=2 --autobroker --timeout=5s";
    info.setProperty(HELICS_PROPERTY_TIME_PERIOD, 1.0);
    helics::CombinationFederate peer("peer", info);
    auto& setpoint = peer.registerGlobalPublication<double>("peer_setpoint", "kW");
    auto& power = peer.registerGlobalInput<double>("peer_power", "MW");
    auto& status = peer.registerGlobalEndpoint("peer_status");

    griddyn::helicsLib::HelicsRunner runner;
    ASSERT_EQ(runner.InitializeFromString(std::string{"\""} + fixtures + "info_model.xml\""), 0);
    runner.setHelicsConfig(std::string{fixtures} + "connector_interfaces.json");
    auto startup = std::async(std::launch::async, [&runner]() { runner.simInitialize(); });

    // Play the Connector's startup role using the federate API so the test needs no app library.
    peer.enterInitializingModeIterative();
    const auto offered = peer.query("griddyn_connector", "potential_interfaces");
    EXPECT_THAT(offered, testing::HasSubstr("unused_setpoint"));
    const auto beforeInitialization = peer.query("griddyn_connector", "griddyn/time");
    EXPECT_EQ(nlohmann::json::parse(beforeInitialization).at("error").at("code"), 503);
    peer.sendCommand("griddyn_connector",
                     R"({"command":"register_interfaces",
                         "inputs":["load_setpoint"],
                         "endpoints":["load_status"],
                         "templated_publications":[{"name":"${device}/${measurement}",
                                                    "interfaces":[["swing/load_power","",""]]}]})",
                     HELICS_SEQUENCING_MODE_ORDERED);
    peer.enterInitializingModeIterative();
    peer.enterInitializingModeIterative();
    const auto core = peer.getCorePointer();
    core->dataLink("peer_setpoint", "load_setpoint");
    core->dataLink("swing/load_power", "peer_power");
    core->linkEndpoints("load_status", "peer_status");
    peer.enterExecutingMode();
    startup.get();

    EXPECT_NEAR(power.getValue<double>(), 50.0, 1e-8);
    setpoint.publish(75000.0);
    peer.requestTimeAsync(1.0);
    EXPECT_EQ(runner.Step(11.0), 11.0);
    EXPECT_EQ(peer.requestTimeComplete(), 1.0);

    const auto* load = runner.getSim()->find("swing::demand");
    ASSERT_NE(load, nullptr);
    EXPECT_NEAR(load->get("p"), 0.75, 1e-8);
    bool sawInitialStatus = false;
    while (auto message = status.getMessage()) {
        sawInitialStatus |= std::abs(std::stod(std::string{message->to_string()}) - 0.5) < 1e-8;
    }
    EXPECT_TRUE(sawInitialStatus);

    peer.requestTimeAsync(2.0);
    EXPECT_EQ(runner.Step(12.0), 12.0);
    EXPECT_EQ(peer.requestTimeComplete(), 2.0);
    EXPECT_NEAR(power.getValue<double>(), 75.0, 1e-8);
    bool sawUpdatedStatus = false;
    while (auto message = status.getMessage()) {
        sawUpdatedStatus |= std::abs(std::stod(std::string{message->to_string()}) - 0.75) < 1e-8;
    }
    EXPECT_TRUE(sawUpdatedStatus);

    runner.Finalize();
    peer.finalize();
}

TEST(HelicsConfig, QueriesGridDynAndExecutesHelicsCommandsAtGrants)
{
    using Json = nlohmann::json;
    helics::CombinationFederate peer("peer", controlPeerInfo());
    peer.registerSubscription("grid_control/load_power", "MW");
    griddyn::helicsLib::HelicsRunner runner;
    ASSERT_EQ(runner.InitializeFromString(std::string{"\""} + fixtures + "info_model.xml\""), 0);
    runner.getSim()->setHelicsConfiguration(controlConfig);
    peer.enterExecutingModeAsync();
    runner.simInitialize();
    peer.enterExecutingModeComplete();

    const auto query = [&peer](std::string_view request) {
        return Json::parse(peer.query("grid_control", request, HELICS_SEQUENCING_MODE_ORDERED));
    };
    EXPECT_THAT(peer.query("grid_control", "publications"),
                testing::HasSubstr("grid_control/load_power"));
    EXPECT_EQ(query("griddyn/queries").size(), 3U);
    EXPECT_NEAR(query("griddyn/get swing::demand:p(MW)").at("value").get<double>(), 50.0, 1e-8);
    EXPECT_EQ(query("griddyn/get swing::missing:p").at("error").at("code"), 404);
    EXPECT_EQ(query("griddyn/set swing::demand:p 0.95").at("error").at("code"), 400);

    peer.sendCommand("grid_control",
                     R"(set swing::demand:p(MW) 75; set swing::demand:description "Remote label")",
                     HELICS_SEQUENCING_MODE_ORDERED);
    // The ordered query confirms delivery before the runner drains the action queue.
    EXPECT_NEAR(query("griddyn/get swing::demand:p(MW)").at("value").get<double>(), 50.0, 1e-8);
    peer.requestTimeAsync(1.0);
    EXPECT_EQ(runner.Step(11.0), 11.0);
    EXPECT_EQ(peer.requestTimeComplete(), 1.0);

    const auto power = query("griddyn/get swing::demand:p(MW)");
    EXPECT_NEAR(power.at("value").get<double>(), 75.0, 1e-8);
    EXPECT_EQ(power.at("time"), 11.0);
    EXPECT_EQ(query("griddyn/get swing::demand:description").at("value"), "Remote label");

    peer.sendCommand("grid_control",
                     "griddyn run 13; set swing::demand:p(MW) 90",
                     HELICS_SEQUENCING_MODE_ORDERED);
    EXPECT_EQ(query("griddyn/time").at("time"), 11.0);
    peer.requestTimeAsync(2.0);
    EXPECT_EQ(runner.Step(12.0), 12.0);
    EXPECT_EQ(peer.requestTimeComplete(), 2.0);
    EXPECT_NEAR(query("griddyn/get swing::demand:p(MW)").at("value").get<double>(), 75.0, 1e-8);

    peer.requestTimeAsync(3.0);
    EXPECT_EQ(runner.Step(13.0), 13.0);
    EXPECT_EQ(peer.requestTimeComplete(), 3.0);
    EXPECT_NEAR(query("griddyn/get swing::demand:p(MW)").at("value").get<double>(), 90.0, 1e-8);
    runner.Finalize();
    peer.finalize();
}

TEST(HelicsConfig, CanDisableCustomQueriesAndCommands)
{
    using Json = nlohmann::json;
    helics::CombinationFederate peer("peer", controlPeerInfo());
    auto& power = peer.registerSubscription("grid_control/load_power", "MW");
    griddyn::helicsLib::HelicsRunner runner;
    ASSERT_EQ(runner.InitializeFromString(std::string{"--no-helics-control \""} + fixtures +
                                          "info_model.xml\""),
              0);
    runner.getSim()->setHelicsConfiguration(controlConfig);
    peer.enterExecutingModeAsync();
    runner.simInitialize();
    peer.enterExecutingModeComplete();

    peer.sendCommand("grid_control", "set swing::demand:p(MW) 75", HELICS_SEQUENCING_MODE_ORDERED);
    const auto response = peer.query("grid_control",
                                     "griddyn/get swing::demand:p(MW)",
                                     HELICS_SEQUENCING_MODE_ORDERED);
    EXPECT_EQ(Json::parse(response).at("error").at("code"), 400);
    peer.requestTimeAsync(1.0);
    EXPECT_EQ(runner.Step(11.0), 11.0);
    EXPECT_EQ(peer.requestTimeComplete(), 1.0);
    const auto* load = runner.getSim()->find("swing::demand");
    ASSERT_NE(load, nullptr);
    EXPECT_NEAR(load->get("p", units::MW), 50.0, 1e-8);
    EXPECT_NEAR(power.getValue<double>(), 50.0, 1e-8);
    runner.Finalize();
    peer.finalize();
}

TEST(HelicsConfig, CommandFailuresIdentifySenderAndStopTheActionQueue)
{
    helics::CombinationFederate peer("peer", controlPeerInfo());
    griddyn::helicsLib::HelicsRunner runner;
    ASSERT_EQ(runner.InitializeFromString(std::string{"\""} + fixtures + "info_model.xml\""), 0);
    runner.getSim()->setHelicsConfiguration(controlConfig);
    peer.enterExecutingModeAsync();
    runner.simInitialize();
    peer.enterExecutingModeComplete();

    peer.sendCommand("grid_control",
                     "set swing::demand:p(MW) 75; unsupported_verb; set swing::demand:p(MW) 90",
                     HELICS_SEQUENCING_MODE_ORDERED);
    EXPECT_THAT(peer.query("grid_control", "griddyn/time", HELICS_SEQUENCING_MODE_ORDERED),
                testing::HasSubstr("\"time\""));
    EXPECT_THAT([&runner]() { runner.Step(11.0); },
                testing::ThrowsMessage<griddyn::ActionError>(
                    testing::AllOf(testing::HasSubstr("HELICS federate 'peer'"),
                                   testing::HasSubstr("unsupported_verb"))));

    const auto* load = runner.getSim()->find("swing::demand");
    ASSERT_NE(load, nullptr);
    EXPECT_NEAR(load->get("p", units::MW), 75.0, 1e-8);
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
