/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "griddyn/GridBus.h"
#include "griddyn/events/Event.h"
#include "griddyn/exciters/ExciterEXDC1.h"
#include "griddyn/exciters/ExciterURST5T.h"
#include "griddyn/generators/DynamicGenerator.h"
#include "griddyn/genmodels/GenModelGENTPF.h"
#include "griddyn/loads/ImportedInductionMotor.h"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
using namespace griddyn;  // NOLINT
namespace {
struct RecordFile {
    std::filesystem::path path;
    RecordFile(const std::string& extension, const std::string& contents)
    {
        path = std::filesystem::temp_directory_path() /
            ("griddyn_additional_" +
             std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "." +
             extension);
        std::ofstream(path) << contents;
    }
    ~RecordFile()
    {
        std::error_code error;
        std::filesystem::remove(path, error);
    }
};
std::unique_ptr<GridDynSimulation> network()
{
    auto simulation = std::make_unique<GridDynSimulation>();
    loadFile(simulation,
             (std::filesystem::path(GRIDDYN_TEST_DIRECTORY) /
              "comparison_tests/additional_models.raw")
                 .string());
    return simulation;
}
struct Schema {
    std::string model;
    std::string id;
    std::string payload;
    std::string parameters;
};
std::vector<Schema> modelSchemas()
{
    return {
        {.model = "URST5T",
         .id = "1",
         .payload = ".02 1.37 10.96 .1 .1 700 11 0 .004 0",
         .parameters = "tr tc1 tb1 tc2 tb2 kr vrmax vrmin t1 kc"},
        {.model = "EXDC1",
         .id = "1",
         .payload = "0 40 .1 0 0 0 0 0 .5 .05 1 .2 2.2 .1 3.5 .4",
         .parameters = "tr ka ta tb tc vrmax vrmin ke te kf tf1 tf2 e1 se1 e2 se2"},
        {.model = "GENTPF",
         .id = "1",
         .payload = "6 .025 1 .04 3 0 2 1.9 .22 .4 .2 .2 .15 .1 .4 .0036 .01 .02 .5",
         .parameters =
             "tdop tdopp tqop tqopp h d xd xq xdp xqp xdpp xqpp xl s10 s12 rs rcomp xcomp accel"},
        {.model = "MOTOR1",
         .id = "m ",
         .payload = "2.5 .2 .005 .65 1.5 2 .05 .3 .7 10 0 999",
         .parameters = "ls lp ra tpo h d se1 se2 vt tv ft tf"},
        {.model = "CIMTR2",
         .id = "m ",
         .payload = ".32308 .025 1 4.4 .22 .17 .09 0 0 0 0 1.75",
         .parameters = "tp tpp h x0 xp xpp xl e1 se1 e2 se2 d"},
        {.model = "CIM5BL",
         .id = "M1",
         .payload = "2 .019 .0744 4.96 .041 .0702 .011 .0403 1 .06 1.2 .6 4.85 1.2 .48 0 0 0 1 0",
         .parameters = "it ra xa xm r1 x1 r2 x2 e1 se1 e2 se2 base pmult h vi ti tb d tnom"}};
}
void verifyParameters(const CoreObject& model, const Schema& schema)
{
    std::istringstream names(schema.parameters);
    std::istringstream values(schema.payload);
    std::string parameter;
    double value = 0.0;
    while (names >> parameter && values >> value) {
        EXPECT_DOUBLE_EQ(model.get(parameter), value) << schema.model << ':' << parameter;
    }
}
}  // namespace
TEST(AdditionalDynamicReaderTests, BothFormatsPreserveModelsAndStaticEquipmentAssociation)
{
    for (const auto& schema : modelSchemas()) {
        for (const std::string format : {"dyr", "dyd"}) {
            SCOPED_TRACE(schema.model + "." + format);
            auto simulation = network();
            auto* bus = dynamic_cast<GridBus*>(simulation->findByUserID("bus", 1));
            ASSERT_NE(bus, nullptr);
            auto* ordinary = bus->getLoad(0);
            ASSERT_NE(ordinary, nullptr);
            const double ordinaryPower = ordinary->get("p", units::MW);
            const std::string contents = format == "dyr" ?
                "1 '" + schema.model + "' '" + schema.id + "' " + schema.payload + " /\n" :
                schema.model + R"( 1 "MODEL TEST" 100 ")" + schema.id + R"(" : #1 )" +
                    schema.payload + "\n";
            RecordFile record(format, contents);
            ASSERT_NO_THROW(loadFile(simulation, record.path.string()));
            EXPECT_EQ(bus->getLoad(0), ordinary);
            EXPECT_DOUBLE_EQ(ordinary->get("p", units::MW), ordinaryPower);
            if (schema.model == "URST5T" || schema.model == "EXDC1" || schema.model == "GENTPF") {
                auto* generator = dynamic_cast<DynamicGenerator*>(bus->getGen(0));
                ASSERT_NE(generator, nullptr);
                if (schema.model == "URST5T") {
                    auto* model =
                        dynamic_cast<exciters::ExciterURST5T*>(generator->find("exciter"));
                    ASSERT_NE(model, nullptr);
                    verifyParameters(*model, schema);
                    EXPECT_DOUBLE_EQ(model->get("kr"), 700);
                }
                if (schema.model == "EXDC1") {
                    auto* model = dynamic_cast<exciters::ExciterEXDC1*>(generator->find("exciter"));
                    ASSERT_NE(model, nullptr);
                    verifyParameters(*model, schema);
                    EXPECT_DOUBLE_EQ(model->get("tf2"), .2);
                }
                if (schema.model == "GENTPF") {
                    auto* model =
                        dynamic_cast<genmodels::GenModelGENTPF*>(generator->find("genmodel"));
                    ASSERT_NE(model, nullptr);
                    verifyParameters(*model, schema);
                    EXPECT_NE(generator->find("voltagecompensator"), nullptr);
                    EXPECT_DOUBLE_EQ(model->get("rs"), .0036);
                    EXPECT_DOUBLE_EQ(model->get("accel"), .5);
                }
            } else {
                auto* motor = dynamic_cast<loads::ImportedInductionMotor*>(
                    bus->getLoad(schema.model == "CIM5BL" ? 1 : 2));
                ASSERT_NE(motor, nullptr);
                verifyParameters(*motor, schema);
                if (schema.model == "MOTOR1") {
                    EXPECT_NE(dynamic_cast<loads::MotorLoadMOTOR1*>(motor), nullptr);
                    EXPECT_DOUBLE_EQ(motor->get("h"), 1.5);
                    EXPECT_DOUBLE_EQ(motor->get("pmot", units::MW), 50.0);
                }
                if (schema.model == "CIMTR2") {
                    EXPECT_NE(dynamic_cast<loads::MotorLoadCIMTR2*>(motor), nullptr);
                    EXPECT_DOUBLE_EQ(motor->get("tp"), .32308);
                    EXPECT_DOUBLE_EQ(motor->get("rs"), .007);
                }
                if (schema.model == "CIM5BL") {
                    EXPECT_NE(dynamic_cast<loads::MotorLoadCIM5BL*>(motor), nullptr);
                    EXPECT_DOUBLE_EQ(motor->get("pmult"), 1.2);
                    EXPECT_DOUBLE_EQ(motor->get("pmot", units::MW), 3.8);
                }
                EXPECT_EQ(bus->getGen(schema.model == "CIM5BL" ? 2 : 1), nullptr);
            }
        }
    }
}
TEST(AdditionalDynamicReaderTests, IntegratedExciterAndMachineCasesInitializeAndAdvance)
{
    const auto directory = std::filesystem::path(GRIDDYN_TEST_DIRECTORY) / "comparison_tests";
    for (const auto& schema : modelSchemas()) {
        if (schema.model != "URST5T" && schema.model != "EXDC1" && schema.model != "GENTPF") {
            continue;
        }
        for (const std::string format : {"dyr", "dyd"}) {
            SCOPED_TRACE(schema.model + '.' + format);
            auto simulation = std::make_unique<GridDynSimulation>();
            loadFile(simulation, (directory / "ieee14.raw").string());
            loadFile(simulation, (directory / "ieee14_genrou.dyr").string());
            const std::string payload = schema.model == "EXDC1" ?
                "0 40 .1 0 0 10 -10 1 .5 .05 1 .2 2.2 .1 3.5 .4" :
                schema.payload;
            const std::string contents = format == "dyr" ?
                "1 '" + schema.model + "' '1' " + payload + " /\n" :
                schema.model + " 1 ! ! \"1\" : #1 " + payload + "\n";
            RecordFile record(format, contents);
            ASSERT_NO_THROW(loadFile(simulation, record.path.string()));
            ASSERT_EQ(simulation->dynInitialize(), 0);
            EXPECT_EQ(runResidualCheck(simulation, cDaeSolverMode, false), 0);
            EXPECT_EQ(runJacobianCheck(simulation, cDaeSolverMode, false), 0);
            ASSERT_EQ(simulation->run(.1), 0);
            EXPECT_EQ(simulation->currentProcessState(),
                      GridDynSimulation::GridState::DYNAMIC_COMPLETE);
        }
    }
}
TEST(AdditionalDynamicReaderTests, InvalidHeadersLayoutsAndParametersLeaveEquipmentIntact)
{
    for (
        const std::string contents :
        {"1 'URST5T' '1' 0 1 1 1 1 1 10 -10 .1 /\n",
         "1 'URST5T' '1' 0 1 1 1 1 1 10 -10 .1 1suffix /\n",
         "1junk 'CIM5BL' 'M1' 2 .019 .0744 4.96 .041 .0702 .011 .0403 1 .06 1.2 .6 4.85 1.2 .48 0 0 0 1 0 /\n",
         "1 'EXDC1' '1' 0 40 .1 0 0 10 -10 1 .5 .05 1 -1 2.2 .1 3.5 .4 /\n",
         "1 'MOTOR1' '1' 2.5 .2 .005 .65 1.5 2 .05 .3 .7 10 0 999 /\n",
         "1 'CIM5BL' 'missing' 2 .019 .0744 4.96 .041 .0702 .011 .0403 1 .06 1.2 .6 4.85 1.2 .48 0 0 0 1 0 /\n"}) {
        auto simulation = network();
        auto* bus = dynamic_cast<GridBus*>(simulation->findByUserID("bus", 1));
        auto* generator = bus->getGen(0);
        auto* load = bus->getLoad(1);
        RecordFile record("dyr", contents);
        EXPECT_THROW(loadFile(simulation, record.path.string()), InvalidParameterValue);
        EXPECT_EQ(bus->getGen(0), generator);
        EXPECT_EQ(bus->getLoad(1), load);
    }
}
TEST(AdditionalDynamicReaderTests, IntegratedMotorCasesInitializeAndAdvance)
{
    for (const auto& schema : modelSchemas()) {
        if (schema.model != "MOTOR1" && schema.model != "CIMTR2" && schema.model != "CIM5BL") {
            continue;
        }
        SCOPED_TRACE(schema.model);
        auto simulation = network();
        RecordFile record("dyr",
                          "1 '" + schema.model + "' '" + schema.id + "' " + schema.payload +
                              " /\n");
        ASSERT_NO_THROW(loadFile(simulation, record.path.string()));
        if (schema.model == "CIM5BL") {
            // This test isolates the load motor; the other reader checks retain
            // and verify the separate negative-output generator carrier.
            auto* bus = dynamic_cast<GridBus*>(simulation->findByUserID("bus", 1));
            bus->remove(bus->getGen(1));
        }
        EXPECT_NO_THROW(simulation->powerflow());
        EXPECT_EQ(simulation->currentProcessState(),
                  GridDynSimulation::GridState::POWERFLOW_COMPLETE);
        EXPECT_NO_THROW(simulation->dynInitialize());
        EXPECT_NO_THROW(simulation->run(.05));
        EXPECT_EQ(simulation->currentProcessState(),
                  GridDynSimulation::GridState::DYNAMIC_COMPLETE);
    }
}
TEST(AdditionalDynamicReaderTests, PslfFourMotorNetworkPreservesOrdinaryLoadsAndRuns)
{
    auto simulation = std::make_unique<GridDynSimulation>();
    const auto directory = std::filesystem::path(GRIDDYN_TEST_DIRECTORY) / "comparison_tests";
    loadFile(simulation, (directory / "motor1_network.epc").string());
    std::vector<GridLoad*> ordinary;
    for (int busId : {5, 6, 7, 8}) {
        auto* bus = dynamic_cast<GridBus*>(simulation->findByUserID("bus", busId));
        ASSERT_NE(bus, nullptr);
        ordinary.push_back(bus->getLoad(0));
    }
    ASSERT_NO_THROW(loadFile(simulation, (directory / "motor1_network.dyd").string()));
    for (int busId : {5, 6, 7, 8}) {
        auto* bus = dynamic_cast<GridBus*>(simulation->findByUserID("bus", busId));
        EXPECT_EQ(bus->getLoad(0), ordinary[busId - 5]);
        auto* motor = dynamic_cast<loads::MotorLoadMOTOR1*>(bus->getLoad(1));
        ASSERT_NE(motor, nullptr);
        EXPECT_GT(motor->get("pmot", units::MW), 0.0);
        for (index_t index = 0; bus->getGen(index) != nullptr; ++index) {
            EXPECT_LT(bus->getGen(index)->getRealPower(), 0.0);
        }
    }
    ASSERT_EQ(simulation->dynInitialize(), 0);
    EXPECT_EQ(runResidualCheck(simulation, cDaeSolverMode, false), 0);
    EXPECT_EQ(runJacobianCheck(simulation, cDaeSolverMode, false), 0);
    ASSERT_EQ(simulation->run(.1), 0);
    EXPECT_EQ(simulation->currentProcessState(), GridDynSimulation::GridState::DYNAMIC_COMPLETE);
}
TEST(AdditionalDynamicReaderTests, MotorVoltageEventsResetPickupAndLatchTripInDaeSimulation)
{
    auto simulation = network();
    RecordFile record("dyr", "1 'MOTOR1' 'm' 2.5 .2 .005 .65 1.5 2 .05 .3 .8 .05 0 999 /\n");
    loadFile(simulation, record.path.string());
    auto* bus = dynamic_cast<GridBus*>(simulation->findByUserID("bus", 1));
    auto* motor = dynamic_cast<loads::MotorLoadMOTOR1*>(bus->getLoad(2));
    ASSERT_NE(motor, nullptr);
    bus->set("dyntype", "inf");
    for (const auto& [time, voltage] :
         std::vector<std::pair<double, double>>{{.01, .7}, {.04, 1.0}, {.06, .7}, {.13, 1.0}}) {
        auto event = std::make_shared<Event>(time);
        ASSERT_TRUE(event->setTarget(bus, "v"));
        event->setValue(voltage);
        simulation->add(event);
    }
    ASSERT_EQ(simulation->dynInitialize(), 0);
    ASSERT_EQ(simulation->run(.05), 0);
    EXPECT_FALSE(motor->getFlag("tripped"));
    EXPECT_NEAR(motor->getStates()[5], 0.0, 1e-9);
    ASSERT_EQ(simulation->run(.12), 0);
    EXPECT_TRUE(motor->getFlag("tripped"));
    EXPECT_DOUBLE_EQ(motor->getRealPower(), 0.0);
    ASSERT_EQ(simulation->run(.15), 0);
    EXPECT_DOUBLE_EQ(motor->getReactivePower(), 0.0);
}
