/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "griddyn/GenModel.h"
#include "griddyn/Generator.h"
#include "griddyn/GridArea.h"
#include "griddyn/GridBus.h"
#include "griddyn/Link.h"
#include "griddyn/Load.h"
#include "griddyn/events/Event.h"
#include "griddyn/exciters/ExciterDC1A.h"
#include "griddyn/exciters/ExciterDC2A.h"
#include "griddyn/exciters/ExciterESAC1A.h"
#include "griddyn/exciters/ExciterESAC6A.h"
#include "griddyn/exciters/ExciterEXST1.h"
#include "griddyn/generators/DynamicGenerator.h"
#include "griddyn/generators/RenewableGenerator.h"
#include "griddyn/governors/GovernorGPWSCC.h"
#include "griddyn/governors/GovernorGgov1.h"
#include "griddyn/governors/GovernorIeeeG2.h"
#include "griddyn/governors/GovernorIeeeG3.h"
#include "griddyn/governors/GovernorTgov3.h"
#include "griddyn/governors/GovernorWpidHy.h"
#include "griddyn/limiters/ExcitationLimiterMNLEX2.h"
#include "griddyn/limiters/ExcitationLimiterOEL3C.h"
#include "griddyn/limiters/ExcitationLimiterOEL4C.h"
#include "griddyn/limiters/ExcitationLimiterUEL1.h"
#include "griddyn/limiters/ExcitationLimiterUEL2C.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/links/AdjustableTransformer.h"
#include "griddyn/links/DcLink.h"
#include "griddyn/loads/MotorLoad.h"
#include "griddyn/loads/ZipLoad.h"
#include "griddyn/primary/AcBus.h"
#include "griddyn/primary/DcBus.h"
#include "griddyn/relays/Pmu.h"
#include "griddyn/renewables/WTPTA1.h"
#include "griddyn/solvers/SolverInterface.h"
#include "griddyn/stabilizers/StabilizerIee2st.h"
#include "griddyn/stabilizers/StabilizerPss2a.h"
#include "griddyn/stabilizers/StabilizerStab1.h"
#include "griddyn/stabilizers/StabilizerStab3.h"
#include "griddyn/voltagecompensators/VoltageCompensatorIeeeVC.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <memory>
#include <ranges>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

struct ExampleReaderCase {
    std::string_view fileName;
    int busCount;
    int linkCount;
    int genCount;
    int loadCount;
};

std::filesystem::path makeExamplePath(std::string_view fileName)
{
    return std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / ".." / ".." / "examples" /
        std::string{fileName};
}

std::filesystem::path makeMatlabTestPath(std::string_view fileName)
{
    return std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "matlab_test_files" /
        std::string{fileName};
}

void expectInternalLinksBelongToArea(griddyn::GridArea* area)
{
    const auto linkCount = area->getInt("linkcount");
    for (int linkIndex = 0; linkIndex < linkCount; ++linkIndex) {
        auto* link = area->getLink(linkIndex);
        ASSERT_NE(link, nullptr);
        ASSERT_NE(link->getBus(1), nullptr);
        ASSERT_NE(link->getBus(2), nullptr);
        EXPECT_EQ(link->getBus(1)->getParent(), area);
        EXPECT_EQ(link->getBus(2)->getParent(), area);
    }
}

}  // namespace

TEST(ExampleReaderTests, ReportsMissingFilesAcrossFormats)
{
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    const auto unavailable = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "nonexistent-case";
    ASSERT_FALSE(std::filesystem::exists(unavailable));
    for (const auto* format : {"aux",
                               "cdf",
                               "csv",
                               "dyd",
                               "dyr",
                               "epc",
                               "gdz",
                               "json",
                               "m",
                               "psp",
                               "py",
                               "raw",
                               "sav",
                               "xml",
                               "yaml"}) {
        SCOPED_TRACE(format);
        try {
            griddyn::loadFile(simulation, unavailable.string(), nullptr, format);
            ADD_FAILURE() << "Loading a missing file must fail";
        }
        catch (const griddyn::FileOperationError& error) {
            EXPECT_EQ(error.what(), "file does not exist: " + unavailable.string());
        }
    }
    griddyn::ReaderInfo readerInfo;
    EXPECT_THROW(griddyn::loadCsv(simulation.get(), unavailable.string(), readerInfo),
                 griddyn::FileOperationError);
}

TEST(ExampleReaderTests, MapsHydroAndMnlex2InPsseDyrOrder)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dyrPath = std::filesystem::temp_directory_path() / "griddyn_hydro_mnlex2.dyr";
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    } cleanup{dyrPath};
    {
        std::ofstream output(dyrPath);
        ASSERT_TRUE(output.is_open());
        output
            << "1 'GENROU' 1 6.5 .06 .2 .05 4 0 1.8 1.75 .6 .8 .23 .15 .09 .38 0 0 0 /\n"
               "2 'GENROU' 1 6.5 .06 .2 .05 4 0 1.8 1.75 .6 .8 .23 .15 .09 .38 0 0 0 /\n"
               "1 'IEEEG3' 1 .2 .04 .11 -.12 1.3 .01 .05 .35 5 1.2 .5 1.4 1.6 1.1 /\n"
               "2 'WPIDHY' 1 .7 -.05 2 .4 .1 .03 .12 .15 -.16 1.02 .02 2.3 1.2 .01 .2 .08 .3 .25 .75 .8 1.1 /\n"
               "1 'MNLEX2' 1 .1 .7 .3 .5 .09 2.5 3 /\n";
    }
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(simulation, epcPath.string());
    ASSERT_NO_THROW(griddyn::loadFile(simulation, dyrPath.string()));
    auto* bus1 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    auto* bus2 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
    ASSERT_NE(bus1, nullptr);
    ASSERT_NE(bus2, nullptr);
    auto* ieeeG3 =
        dynamic_cast<griddyn::governors::GovernorIeeeG3*>(bus1->getGen(0)->find("governor"));
    auto* pid =
        dynamic_cast<griddyn::governors::GovernorWpidHy*>(bus2->getGen(0)->find("governor"));
    ASSERT_NE(ieeeG3, nullptr);
    ASSERT_NE(pid, nullptr);
    const std::pair<std::string_view, double> expectedG3[]{{"tg", .2},
                                                           {"tp", .04},
                                                           {"uo", .11},
                                                           {"uc", -.12},
                                                           {"pmax", 1.3},
                                                           {"pmin", .01},
                                                           {"rperm", .05},
                                                           {"rtemp", .35},
                                                           {"tr", 5},
                                                           {"tw", 1.2},
                                                           {"a11", .5},
                                                           {"a13", 1.4},
                                                           {"a21", 1.6},
                                                           {"a23", 1.1}};
    const std::pair<std::string_view, double> expectedPid[]{
        {"treg", .7},    {"reg", -.05}, {"kp", 2},       {"ki", .4},       {"kd", .1},
        {"ta", .03},     {"tb", .12},   {"velmax", .15}, {"velmin", -.16}, {"gatmax", 1.02},
        {"gatmin", .02}, {"tw", 2.3},   {"pmax", 1.2},   {"pmin", .01},    {"d", .2},
        {"g0", .08},     {"g1", .3},    {"p1", .25},     {"g2", .75},      {"p2", .8},
        {"p3", 1.1}};
    for (const auto& [name, value] : expectedG3) {
        EXPECT_DOUBLE_EQ(ieeeG3->get(name), value) << name;
    }
    for (const auto& [name, value] : expectedPid) {
        EXPECT_DOUBLE_EQ(pid->get(name), value) << name;
    }
    griddyn::limiters::ExcitationLimiterMNLEX2* uel = nullptr;
    for (auto* sub : bus1->getGen(0)->getSubObjects()) {
        if (auto* limiter = dynamic_cast<griddyn::limiters::ExcitationLimiterMNLEX2*>(sub)) {
            uel = limiter;
        }
    }
    ASSERT_NE(uel, nullptr);
    const std::pair<std::string_view, double> expectedUel[]{{"kf2", .1},
                                                            {"tf2", .7},
                                                            {"km", .3},
                                                            {"tm", .5},
                                                            {"melmax", .09},
                                                            {"q0", 2.5},
                                                            {"radius", 3}};
    for (const auto& [name, value] : expectedUel) {
        EXPECT_DOUBLE_EQ(uel->get(name), value) << name;
    }
}

TEST(ExampleReaderTests, RejectsMalformedHydroAndMnlex2Records)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dyrPath = std::filesystem::temp_directory_path() / "griddyn_invalid_hydro.dyr";
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    } cleanup{dyrPath};
    for (const auto* record :
         {"1 'IEEEG3' 1 .2 .04 .1 -.1 1 0 .05 .35 5 1 .5 1 1.5 /",
          "1 'IEEEG3' 1 .2 .04 .1 -.1 1 0 .05 .35 5 1 .5 1 1.5 1 99 /",
          "1 'IEEEG3' 1 .2 .04 .1 -.1 1 0 .05 .35 5 1 .5 bad 1.5 1 /",
          "1 'WPIDHY' 1 1 .05 2 .5 0 .025 .1 .1 -.132 1 0 2.3 1 0 2 .08 .3 .25 .75 .75 /",
          "1 'WPIDHY' 1 nan .05 2 .5 0 .025 .1 .1 -.132 1 0 2.3 1 0 2 .08 .3 .25 .75 .75 1 /",
          "1 'MNLEX2' 1 .1 1 .3 .5 .1 2.5 /",
          "1 'MNLEX2' 1 .1 1 .3 .5 .1 2.5 inf /",
          "999999 'MNLEX2' 1 .1 1 .3 .5 .1 2.5 3 /"}) {
        SCOPED_TRACE(record);
        auto simulation = std::make_unique<griddyn::GridDynSimulation>();
        griddyn::loadFile(simulation, epcPath.string());
        {
            std::ofstream output(dyrPath);
            output << "1 'GENROU' 1 6.5 .06 .2 .05 4 0 1.8 1.75 .6 .8 .23 .15 .09 .38 0 0 0 /\n"
                   << record << '\n';
        }
        EXPECT_THROW(griddyn::loadFile(simulation, dyrPath.string()),
                     griddyn::InvalidParameterValue);
    }
}

TEST(ExampleReaderTests, LoadTopLevelExamples)
{
    static constexpr std::array<ExampleReaderCase, 7> exampleCases{{
        {.fileName = "two_bus_example.xml",
         .busCount = 2,
         .linkCount = 1,
         .genCount = 1,
         .loadCount = 2},
        {.fileName = "IEEE_14bus.cdf",
         .busCount = 14,
         .linkCount = 20,
         .genCount = 5,
         .loadCount = 11},
        {.fileName = "IEEE39.raw",
         .busCount = 39,
         .linkCount = 46,
         .genCount = 10,
         .loadCount = 33},
        {.fileName = "powerflow.raw",
         .busCount = 179,
         .linkCount = 263,
         .genCount = 29,
         .loadCount = 144},
        {.fileName = "powerflowWECC.raw",
         .busCount = 179,
         .linkCount = 263,
         .genCount = 29,
         .loadCount = 144},
        {.fileName = "test_griddyn39.xml",
         .busCount = 39,
         .linkCount = 46,
         .genCount = 10,
         .loadCount = 20},
        {.fileName = "test_faulting.xml",
         .busCount = 3,
         .linkCount = 3,
         .genCount = 1,
         .loadCount = 1},
    }};

    for (const auto& exampleCase : exampleCases) {
        SCOPED_TRACE(exampleCase.fileName);
        auto gds = std::make_unique<griddyn::GridDynSimulation>();
        const auto filePath = makeExamplePath(exampleCase.fileName);

        ASSERT_TRUE(std::filesystem::exists(filePath));
        griddyn::loadFile(gds, filePath.string());

        ASSERT_EQ(gds->currentProcessState(), griddyn::GridDynSimulation::GridState::STARTUP);
        EXPECT_EQ(gds->getInt("totalbuscount"), exampleCase.busCount);
        EXPECT_EQ(gds->getInt("totallinkcount"), exampleCase.linkCount);
        EXPECT_EQ(gds->getInt("gencount"), exampleCase.genCount);
        EXPECT_EQ(gds->getInt("loadcount"), exampleCase.loadCount);
    }
}

TEST(ExampleReaderTests, LoadAndSolveMatDynModel)
{
    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    const auto networkPath = makeMatlabTestPath("case9.m");
    const auto dynamicPath = makeMatlabTestPath("case9dyn.m");
    const auto eventPath = makeMatlabTestPath("fault.m");

    ASSERT_TRUE(std::filesystem::exists(networkPath));
    ASSERT_TRUE(std::filesystem::exists(dynamicPath));
    ASSERT_TRUE(std::filesystem::exists(eventPath));
    griddyn::loadFile(gds, networkPath.string());
    griddyn::loadFile(gds, dynamicPath.string());
    griddyn::loadFile(gds, eventPath.string());

    EXPECT_DOUBLE_EQ(gds->get("basefrequency", units::Hz), 50.0);
    EXPECT_EQ(gds->getInt("totalbuscount"), 9);
    EXPECT_EQ(gds->getInt("totallinkcount"), 9);
    EXPECT_EQ(gds->getInt("gencount"), 3);
    auto* firstGenerator = gds->findByUserID("gen", 1);
    ASSERT_NE(firstGenerator, nullptr);
    ASSERT_NE(firstGenerator->find("genmodel"), nullptr);
    auto* thirdGenerator = gds->findByUserID("gen", 3);
    ASSERT_NE(thirdGenerator, nullptr);
    auto* exciter = thirdGenerator->find("exciter");
    ASSERT_NE(exciter, nullptr);
    ASSERT_EQ(gds->pFlowInitialize(), 0);
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_EQ(gds->currentProcessState(),
              griddyn::GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    ASSERT_EQ(gds->dynInitialize(), 0);
    EXPECT_EQ(gds->currentProcessState(),
              griddyn::GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
    ASSERT_TRUE(gds->hasDynamics());
    EXPECT_EQ(gds->run(0.1), 0);
}

TEST(ExampleReaderTests, LoadRawAreaDefinitions)
{
    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    const auto filePath = makeExamplePath("powerflow.raw");

    ASSERT_TRUE(std::filesystem::exists(filePath));
    griddyn::loadFile(gds, filePath.string());

    ASSERT_EQ(gds->getInt("totalareacount"), 3);
    auto* area = gds->getGridArea(0);
    ASSERT_NE(area, nullptr);
    EXPECT_EQ(area->getUserID(), 1);
    EXPECT_EQ(area->getInterchangeSlackBus(), nullptr);
    ASSERT_TRUE(area->getScheduledNetInterchangeMW().has_value());
    EXPECT_DOUBLE_EQ(area->getScheduledNetInterchangeMW().value_or(griddyn::kNullVal), 0.0);
    ASSERT_TRUE(area->getInterchangeToleranceMW().has_value());
    EXPECT_DOUBLE_EQ(area->getInterchangeToleranceMW().value_or(griddyn::kNullVal), 5.0);
    EXPECT_DOUBLE_EQ(area->get("interchangetolerance", units::MW), 5.0);
    EXPECT_DOUBLE_EQ(area->get("interchangetolerance", units::puMW), 0.05);
    EXPECT_EQ(area->getInt("buscount"), 72);
    expectInternalLinksBelongToArea(area);
    int internalLinkCount = area->getInt("linkcount");
    area = gds->getGridArea(1);
    ASSERT_NE(area, nullptr);
    EXPECT_EQ(area->getUserID(), 2);
    EXPECT_EQ(area->getInt("buscount"), 76);
    expectInternalLinksBelongToArea(area);
    internalLinkCount += area->getInt("linkcount");
    area = gds->getGridArea(2);
    ASSERT_NE(area, nullptr);
    EXPECT_EQ(area->getUserID(), 3);
    EXPECT_EQ(area->getInt("buscount"), 31);
    expectInternalLinksBelongToArea(area);
    internalLinkCount += area->getInt("linkcount");
    EXPECT_GT(internalLinkCount, 0);
    EXPECT_GT(gds->getInt("linkcount"), 0);
    EXPECT_EQ(internalLinkCount + gds->getInt("linkcount"), gds->getInt("totallinkcount"));
    EXPECT_EQ(gds->getInt("buscount"), 0);
}

TEST(ExampleReaderTests, AreaInterchangePropertiesDistinguishUnsetFromZero)
{
    griddyn::GridArea area("test_area");
    EXPECT_FALSE(area.getScheduledNetInterchangeMW().has_value());
    EXPECT_FALSE(area.getInterchangeToleranceMW().has_value());
    EXPECT_EQ(area.get("schedulednetinterchange", units::MW), griddyn::kNullVal);

    area.set("schedulednetinterchange", 0.0, units::MW);
    area.set("interchangetolerance", 2.5, units::MW);
    ASSERT_TRUE(area.getScheduledNetInterchangeMW().has_value());
    EXPECT_DOUBLE_EQ(area.getScheduledNetInterchangeMW().value_or(griddyn::kNullVal), 0.0);
    EXPECT_DOUBLE_EQ(area.get("schedulednetinterchange", units::MW), 0.0);
    EXPECT_DOUBLE_EQ(area.get("interchangetolerance", units::MW), 2.5);
}

TEST(ExampleReaderTests, AreaInterchangeSlackBusAcceptsBusNumberAndName)
{
    auto area = std::make_unique<griddyn::GridArea>("test_area");
    area->set("interchangeslackbus", 101.0);
    EXPECT_EQ(area->getInterchangeSlackBus(), nullptr);

    auto* numberedBus = new griddyn::GridBus("numbered_slack");
    numberedBus->setUserID(101);
    area->add(numberedBus);
    EXPECT_EQ(area->getInterchangeSlackBus(), numberedBus);
    EXPECT_EQ(area->get("interchangeslackbus"), 101.0);

    area->set("interchangeslackbus", "Named Slack");
    auto* namedBus = new griddyn::GridBus("Named Slack");
    namedBus->setUserID(202);
    area->add(namedBus);
    EXPECT_EQ(area->getInterchangeSlackBus(), namedBus);
    EXPECT_EQ(area->getString("interchangeslackbus"), "Named Slack");

    area->set("interchangeslackbus", 0.0);
    EXPECT_EQ(area->getInterchangeSlackBus(), nullptr);
    EXPECT_EQ(area->get("interchangeslackbus"), griddyn::kNullVal);
}

TEST(ExampleReaderTests, LoadEpcAreaDefinitions)
{
    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    const auto filePath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";

    ASSERT_TRUE(std::filesystem::exists(filePath));
    griddyn::loadFile(gds, filePath.string());

    ASSERT_EQ(gds->getInt("totalareacount"), 1);
    auto* area = gds->getGridArea(0);
    ASSERT_NE(area, nullptr);
    EXPECT_EQ(area->getInt("buscount"), 14);
    expectInternalLinksBelongToArea(area);
    const auto internalLinkCount = area->getInt("linkcount");
    EXPECT_EQ(internalLinkCount + gds->getInt("linkcount"), gds->getInt("totallinkcount"));
    EXPECT_EQ(gds->getInt("buscount"), 0);
}

TEST(ExampleReaderTests, EpcDcBusAndLineRecordsLoad)
{
    const auto filePath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "input_tests" / "epc_dc_network.epc";
    ASSERT_TRUE(std::filesystem::exists(filePath));

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(simulation, filePath.string()));

    auto* bus1 = dynamic_cast<griddyn::DcBus*>(simulation->find("DC_A"));
    auto* bus2 = dynamic_cast<griddyn::DcBus*>(simulation->find("DC_B"));
    ASSERT_NE(bus1, nullptr);
    ASSERT_NE(bus2, nullptr);
    EXPECT_DOUBLE_EQ(bus1->get("basevoltage"), 320.0);
    EXPECT_DOUBLE_EQ(bus2->get("basevoltage"), 320.0);

    ASSERT_EQ(simulation->getInt("totallinkcount"), 2);
    const auto* activeLink = dynamic_cast<const griddyn::links::DcLink*>(simulation->getLink(0));
    const auto* outOfServiceLink =
        dynamic_cast<const griddyn::links::DcLink*>(simulation->getLink(1));
    ASSERT_NE(activeLink, nullptr);
    ASSERT_NE(outOfServiceLink, nullptr);
    for (const auto* link : {activeLink, outOfServiceLink}) {
        EXPECT_EQ(link->getBus(1), bus1);
        EXPECT_EQ(link->getBus(2), bus2);
    }
    EXPECT_TRUE(activeLink->isEnabled());
    EXPECT_DOUBLE_EQ(activeLink->get("r"), 0.25);
    EXPECT_DOUBLE_EQ(activeLink->get("x"), 0.01);
    EXPECT_DOUBLE_EQ(activeLink->get("length", units::km), 60.0);
    EXPECT_FALSE(outOfServiceLink->isEnabled());
    EXPECT_DOUBLE_EQ(outOfServiceLink->get("r"), 0.5);
    EXPECT_DOUBLE_EQ(outOfServiceLink->get("x"), 0.02);
    EXPECT_DOUBLE_EQ(outOfServiceLink->get("length", units::km), 45.0);
}

TEST(ExampleReaderTests, EpcThreeWindingTransformerUsesExplicitStarBus)
{
    const auto filePath = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "input_tests" /
        "epc_three_winding_transformer.epc";
    ASSERT_TRUE(std::filesystem::exists(filePath));

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(simulation, filePath.string()));

    ASSERT_EQ(simulation->getInt("totalbuscount"), 4);
    ASSERT_EQ(simulation->getInt("totallinkcount"), 3);
    auto* starBus = simulation->findByUserID("bus", 3);
    ASSERT_NE(starBus, nullptr);
    const std::array<int, 3> externalBusNumbers{1, 2, 4};
    const std::array<double, 3> expectedReactances{0.2, 0.1, 0.4};
    for (int legIndex = 0; legIndex < 3; ++legIndex) {
        const auto* leg = dynamic_cast<const griddyn::AcLine*>(simulation->getLink(legIndex));
        ASSERT_NE(leg, nullptr);
        EXPECT_EQ(leg->getBus(1), simulation->findByUserID("bus", externalBusNumbers[legIndex]));
        EXPECT_EQ(leg->getBus(2), starBus);
        EXPECT_NEAR(leg->get("x"), expectedReactances[legIndex], 1e-12);
    }
}

TEST(ExampleReaderTests, EpcLargeCaseImportsDcRecords)
{
    const auto filePath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE300Bus.epc";
    ASSERT_TRUE(std::filesystem::exists(filePath));

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(simulation, filePath.string()));

    EXPECT_EQ(simulation->getInt("totalbuscount"), 302);
    const auto* fromBus = dynamic_cast<const griddyn::DcBus*>(simulation->find("Bus1"));
    const auto* toBus = dynamic_cast<const griddyn::DcBus*>(simulation->find("Bus2"));
    ASSERT_NE(fromBus, nullptr);
    ASSERT_NE(toBus, nullptr);
    EXPECT_DOUBLE_EQ(fromBus->get("basevoltage"), 85.997);
    EXPECT_DOUBLE_EQ(toBus->get("basevoltage"), 85.997);

    std::vector<griddyn::Link*> links;
    simulation->getLinkVector(links);
    const auto link = std::ranges::find_if(links, [fromBus, toBus](const auto* candidate) {
        return candidate->getBus(1) == fromBus && candidate->getBus(2) == toBus;
    });
    ASSERT_NE(link, links.end());
    ASSERT_NE(dynamic_cast<const griddyn::links::DcLink*>(*link), nullptr);
    EXPECT_DOUBLE_EQ((*link)->get("r"), 6.2);
}

TEST(ExampleReaderTests, PsatImportsOptionalArrayTypes)
{
    const auto filePath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "input_tests" / "psat_reader_variants.m";
    ASSERT_TRUE(std::filesystem::exists(filePath));

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(simulation, filePath.string()));

    EXPECT_EQ(simulation->getInt("totalbuscount"), 2);
    ASSERT_EQ(simulation->getInt("totallinkcount"), 4);
    const auto* slack = dynamic_cast<const griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    const auto* bus = dynamic_cast<const griddyn::GridBus*>(simulation->findByUserID("bus", 2));
    ASSERT_NE(slack, nullptr);
    ASSERT_NE(bus, nullptr);

    // Gen.con, Shunt.con and Not.con each have a distinct effect on bus 2.
    ASSERT_EQ(bus->getInt("gencount"), 1);
    // Generator terminal power is negative for an injection into the network.
    EXPECT_DOUBLE_EQ(bus->getGen(0)->get("p", units::MW), -25.0);
    EXPECT_DOUBLE_EQ(bus->getGen(0)->get("q", units::MVAR), -5.0);
    EXPECT_DOUBLE_EQ(bus->get("vtarget"), 1.04);
    ASSERT_EQ(bus->getInt("loadcount"), 2);
    EXPECT_DOUBLE_EQ(bus->getLoad(0)->get("yp"), 0.001);
    EXPECT_DOUBLE_EQ(bus->getLoad(0)->get("yq"), 0.002);
    EXPECT_NE(dynamic_cast<const griddyn::loads::MotorLoad*>(bus->getLoad(1)), nullptr);

    // Lines.con scales per-kilometre impedance. Ltc.con and Phs.con set different controls.
    const auto* line = dynamic_cast<const griddyn::AcLine*>(simulation->getLink(1));
    const auto* tap =
        dynamic_cast<const griddyn::links::AdjustableTransformer*>(simulation->getLink(2));
    const auto* phase =
        dynamic_cast<const griddyn::links::AdjustableTransformer*>(simulation->getLink(3));
    ASSERT_NE(line, nullptr);
    ASSERT_NE(tap, nullptr);
    ASSERT_NE(phase, nullptr);
    for (const auto* link : std::array<const griddyn::Link*, 3>{line, tap, phase}) {
        EXPECT_EQ(link->getBus(1), slack);
        EXPECT_EQ(link->getBus(2), bus);
    }
    EXPECT_DOUBLE_EQ(line->get("r"), 0.20);
    EXPECT_DOUBLE_EQ(line->get("x"), 0.80);
    EXPECT_DOUBLE_EQ(line->get("tap"), 1.05);
    EXPECT_DOUBLE_EQ(tap->get("mintap"), 0.8);
    EXPECT_DOUBLE_EQ(tap->get("maxtap"), 1.2);
    EXPECT_DOUBLE_EQ(phase->get("ptarget"), 0.16);
    EXPECT_DOUBLE_EQ(phase->get("maxtapangle"), 0.5);
    EXPECT_FALSE(phase->isEnabled());

    const auto* pmu = dynamic_cast<const griddyn::relays::Pmu*>(simulation->getRelay(0));
    ASSERT_NE(pmu, nullptr);
    EXPECT_EQ(pmu->getObject(), bus);
    EXPECT_DOUBLE_EQ(pmu->get("samplerate"), 60.0);
    EXPECT_DOUBLE_EQ(pmu->get("tv"), 0.03);
    EXPECT_DOUBLE_EQ(pmu->get("ttheta"), 0.05);
}

TEST(ExampleReaderTests, EpcPowerflowOnlyFlagCreatesStaticGenerators)
{
    const auto filePath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "input_tests" / "WSCC 9 bus.epc";
    ASSERT_TRUE(std::filesystem::exists(filePath));

    griddyn::ReaderInfo readerInfo;
    griddyn::addFlags(readerInfo, "powerflow_only");
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(simulation, filePath.string(), &readerInfo));

    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    ASSERT_GT(bus->getInt("gencount"), 0);
    const auto* generator = bus->getGen(0);
    ASSERT_NE(generator, nullptr);
    EXPECT_EQ(dynamic_cast<const griddyn::DynamicGenerator*>(generator), nullptr);

    auto defaultSimulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(defaultSimulation, filePath.string()));
    const auto* defaultBus =
        dynamic_cast<const griddyn::GridBus*>(defaultSimulation->findByUserID("bus", 1));
    ASSERT_NE(defaultBus, nullptr);
    const auto* dynamicGenerator =
        dynamic_cast<const griddyn::DynamicGenerator*>(defaultBus->getGen(0));
    ASSERT_NE(dynamicGenerator, nullptr);
    EXPECT_DOUBLE_EQ(generator->get("p"), dynamicGenerator->get("p"));
}

TEST(ExampleReaderTests, LoadEpcDyrDynamicModels)
{
    griddyn::GridDynSimulation::resetObjectCounters();
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dyrPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" / "ieee14_genrou.dyr";

    ASSERT_TRUE(std::filesystem::exists(epcPath));
    ASSERT_TRUE(std::filesystem::exists(dyrPath));

    auto dyrSimulation = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(dyrSimulation, epcPath.string());
    griddyn::loadFile(dyrSimulation, dyrPath.string());
    EXPECT_EQ(dyrSimulation->getInt("gencount"), 5);
    for (const auto busId : {1, 2, 3, 6, 8}) {
        auto* bus = dynamic_cast<griddyn::GridBus*>(dyrSimulation->findByUserID("bus", busId));
        ASSERT_NE(bus, nullptr) << "bus " << busId;
        auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
        ASSERT_NE(generator, nullptr) << "dynamic generator at bus " << busId;
        EXPECT_NE(generator->find("genmodel"), nullptr) << "GENROU at bus " << busId;
    }
}

TEST(ExampleReaderTests, MapsCompFromDyrAndDydUsingExistingIeeeVC)
{
    const auto directory = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests";
    const std::array<std::pair<int, double>, 3> cases{{{1, .10253}, {2, -.06}, {3, 0.0}}};
    for (const auto* fileName : {"ieee14_comp.dyr", "ieee14_comp.dyd"}) {
        SCOPED_TRACE(fileName);
        auto simulation = std::make_unique<griddyn::GridDynSimulation>();
        griddyn::loadFile(simulation, (directory / "ieee14.raw").string());
        griddyn::loadFile(simulation, (directory / "ieee14_genrou.dyr").string());
        griddyn::loadFile(simulation, (directory / "ieee14_exst1.dyr").string());
        for (const auto& [busId, reactance] : cases) {
            auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", busId));
            ASSERT_NE(bus, nullptr);
            bus->getGen(0)->set("mbase", 125.0 * busId, units::MW);
        }
        ASSERT_NO_THROW(griddyn::loadFile(simulation, (directory / fileName).string()));
        ASSERT_EQ(simulation->dynInitialize(), 0);
        for (const auto& [busId, reactance] : cases) {
            SCOPED_TRACE(busId);
            auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", busId));
            auto* generator = bus->getGen(0);
            auto* compensator =
                dynamic_cast<griddyn::voltagecompensators::VoltageCompensatorIeeeVC*>(
                    generator->find("voltagecompensator"));
            ASSERT_NE(compensator, nullptr);
            EXPECT_DOUBLE_EQ(compensator->get("rc"), 0.0);
            EXPECT_DOUBLE_EQ(compensator->get("xc"), -reactance);

            // Independent phasor calculation from initialized machine-base P/Q.
            // Query the machine directly: the host's callback buffers are not
            // populated until the first solver callback after initialization.
            const double voltage = bus->getVoltage();
            EXPECT_DOUBLE_EQ(generator->get("mbase", units::MW), 125.0 * busId);
            auto* machine = dynamic_cast<griddyn::GenModel*>(generator->find("genmodel"));
            ASSERT_NE(machine, nullptr);
            const griddyn::IOdata inputs{voltage, bus->getAngle(), 1.0};
            const double realPower = machine->getOutput(inputs,
                                                        griddyn::emptyStateData,
                                                        griddyn::cLocalSolverMode,
                                                        griddyn::POUT_LOCATION);
            const double reactivePower = machine->getOutput(inputs,
                                                            griddyn::emptyStateData,
                                                            griddyn::cLocalSolverMode,
                                                            griddyn::QOUT_LOCATION);
            const std::complex<double> current{-realPower / voltage, -reactivePower / voltage};
            const double expected =
                std::abs(voltage - (std::complex<double>{0.0, reactance} * current));
            EXPECT_NEAR(compensator->getOutput(), expected, 1e-10)
                << "voltage " << voltage << " machine current " << current;
        }
        // Equilibrium verifies that the exciter reference includes compensation.
        EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        for (const auto& mode :
             {griddyn::cDaeSolverMode, griddyn::cDynDiffSolverMode, griddyn::cDynAlgSolverMode}) {
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
        }
    }
}

TEST(ExampleReaderTests, RejectsMalformedCompRecords)
{
    const auto directory = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests";
    struct CompRecord {
        int bus;
        std::string_view machine;
        std::string_view payload;
    };
    const std::array cases{CompRecord{.bus = 1, .machine = "1", .payload = ""},
                           CompRecord{.bus = 1, .machine = "1", .payload = "0.1 0.2"},
                           CompRecord{.bus = 1, .machine = "1", .payload = "0.1junk"},
                           CompRecord{.bus = 1, .machine = "1", .payload = "nan"},
                           CompRecord{.bus = 1, .machine = "1", .payload = "inf"},
                           CompRecord{.bus = 1, .machine = "1", .payload = "1e400"},
                           CompRecord{.bus = 1, .machine = "1", .payload = "1e-999"},
                           CompRecord{.bus = 1, .machine = "1", .payload = "1e"},
                           CompRecord{.bus = 1, .machine = "1", .payload = "Xe=0.1"},
                           CompRecord{.bus = 1, .machine = "1", .payload = "0.1 mva=200"},
                           CompRecord{.bus = 999999, .machine = "1", .payload = "0.1"},
                           CompRecord{.bus = 1, .machine = "Z", .payload = "0.1"},
                           CompRecord{.bus = 5, .machine = "1", .payload = "0.1"}};
    for (const auto* extension : {".dyr", ".dyd"}) {
        const auto path = std::filesystem::temp_directory_path() /
            (std::string{"griddyn_invalid_comp"} + extension);
        struct Cleanup {
            std::filesystem::path path;
            ~Cleanup()
            {
                std::error_code error;
                std::filesystem::remove(path, error);
            }
        } cleanup{path};
        for (const auto& record : cases) {
            SCOPED_TRACE(extension);
            SCOPED_TRACE(record.payload);
            auto simulation = std::make_unique<griddyn::GridDynSimulation>();
            griddyn::loadFile(simulation, (directory / "ieee14.raw").string());
            griddyn::loadFile(simulation, (directory / "ieee14_genrou.dyr").string());
            {
                std::ofstream output(path);
                ASSERT_TRUE(output.is_open());
                if (std::string_view{extension} == ".dyr") {
                    output << record.bus << " 'COMP' " << record.machine << ' ' << record.payload
                           << " /\n";
                } else {
                    output << "comp " << record.bus << R"( "Missing bus name" 69 ")"
                           << record.machine << "\" : " << record.payload << " /\n";
                }
            }
            try {
                griddyn::loadFile(simulation, path.string());
                FAIL() << "Malformed COMP record was accepted";
            }
            catch (const griddyn::InvalidParameterValue& error) {
                const std::string message{error.what()};
                EXPECT_NE(message.find("COMP"), std::string::npos);
                EXPECT_NE(message.find(path.filename().string()), std::string::npos);
                EXPECT_NE(message.find("bus " + std::to_string(record.bus)), std::string::npos);
                EXPECT_NE(message.find("machine " + std::string{record.machine}), std::string::npos)
                    << message;
            }
            auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
            ASSERT_NE(bus, nullptr);
            EXPECT_EQ(bus->getGen(0)->find("voltagecompensator"), nullptr);
        }
    }
}

TEST(ExampleReaderTests, RejectsCompForStaticGenerator)
{
    const auto directory = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests";
    for (const auto* fileName : {"ieee14_comp.dyr", "ieee14_comp.dyd"}) {
        auto simulation = std::make_unique<griddyn::GridDynSimulation>();
        auto* bus = new griddyn::GridBus("Bus 1");
        bus->setUserID(1);
        simulation->add(bus);
        auto* generator = new griddyn::Generator("Bus 1_Gen_1");
        bus->add(generator);
        try {
            griddyn::loadFile(simulation, (directory / fileName).string());
            FAIL() << "COMP was attached to a static generator";
        }
        catch (const griddyn::InvalidParameterValue& error) {
            EXPECT_NE(std::string{error.what()}.find("COMP requires a dynamic generator"),
                      std::string::npos);
        }
        EXPECT_EQ(generator->find("voltagecompensator"), nullptr);
    }
}

TEST(ExampleReaderTests, LoadIeeeG2AndIeeeVCFromDyr)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dyrPath = std::filesystem::temp_directory_path() / "griddyn_ieeeg2_ieeevc.dyr";
    {
        std::ofstream output(dyrPath);
        ASSERT_TRUE(output.is_open());
        output << "1 'GENROU' 1 6.5 0.06 0.2 0.05 4.0 0.0 1.8 1.75 0.6 0.8 "
                  "0.23 0.15 0.09 0.38 0 0 0 /\n"
                  "1 'IEEEG2' 1 20.0 50.0 5.0 1.0 1.25 0.0 1.5 /\n"
                  "1 'IEEEVC' 1 0.02 0.10 /\n"
                  "1 'IEEET1' 1 0.06 25.0 0.2 1.0 -1.0 -0.044 0.5 "
                  "0.15 1.0 0.0 1.2692 0.0080931 1.6923 0.011281 /\n";
    }
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    } cleanup{dyrPath};

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(simulation, epcPath.string()));
    ASSERT_NO_THROW(griddyn::loadFile(simulation, dyrPath.string()));
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
    ASSERT_NE(generator, nullptr);
    auto* governor = dynamic_cast<griddyn::governors::GovernorIeeeG2*>(generator->find("governor"));
    ASSERT_NE(governor, nullptr);
    EXPECT_DOUBLE_EQ(governor->get("t4"), 1.5);
    EXPECT_DOUBLE_EQ(governor->get("pmax"), 1.25);
    EXPECT_DOUBLE_EQ(governor->get("pmin"), 0.0);
    auto* compensator = dynamic_cast<griddyn::voltagecompensators::VoltageCompensatorIeeeVC*>(
        generator->find("voltagecompensator"));
    ASSERT_NE(compensator, nullptr);
    EXPECT_DOUBLE_EQ(compensator->get("rc"), 0.02);
    EXPECT_DOUBLE_EQ(compensator->get("xc"), 0.10);
    EXPECT_NE(generator->find("exciter"), nullptr);
    EXPECT_EQ(simulation->dynInitialize(), 0);
}

TEST(ExampleReaderTests, LoadIeeeG2AndIeeeVCFromDyd)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dydPath = std::filesystem::temp_directory_path() / "griddyn_ieeeg2_ieeevc.dyd";
    {
        std::ofstream output(dydPath);
        ASSERT_TRUE(output.is_open());
        output << "models\n"
                  "genrou 1 \"Bus 1\" 138.0 \"1\" : 6.5 0.06 0.2 0.05 4.0 0.0 "
                  "1.8 1.75 0.6 0.8 0.23 0.15 0.09 0.38 0 0 0 /\n"
                  "ieeeg2 1 \"Bus 1\" 138.0 \"1\" : 20.0 50.0 5.0 1.0 1.25 "
                  "0.0 1.5 /\n"
                  "ieeevc 1 \"Bus 1\" 138.0 \"1\" : 0.02 0.10 /\n"
                  "ieeet1 1 \"Bus 1\" 138.0 \"1\" : 0.06 25.0 0.2 1.0 -1.0 "
                  "-0.044 0.5 0.15 1.0 0.0 1.2692 0.0080931 1.6923 0.011281 0 /\n";
    }
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    } cleanup{dydPath};

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(simulation, epcPath.string()));
    ASSERT_NO_THROW(griddyn::loadFile(simulation, dydPath.string()));
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
    ASSERT_NE(generator, nullptr);
    auto* governor = dynamic_cast<griddyn::governors::GovernorIeeeG2*>(generator->find("governor"));
    ASSERT_NE(governor, nullptr);
    EXPECT_DOUBLE_EQ(governor->get("t4"), 1.5);
    EXPECT_DOUBLE_EQ(governor->get("pmax"), 1.25);
    EXPECT_DOUBLE_EQ(governor->get("pmin"), 0.0);
    EXPECT_NE(dynamic_cast<griddyn::voltagecompensators::VoltageCompensatorIeeeVC*>(
                  generator->find("voltagecompensator")),
              nullptr);
    EXPECT_NE(generator->find("exciter"), nullptr);
    EXPECT_EQ(simulation->dynInitialize(), 0);
}

TEST(ExampleReaderTests, LegacyExciterAndGast2aDyrParameterSetsInitializeAndRun)
{
    const auto rawPath = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" /
        "static_wecc_smib" / "case.raw";
    const auto dyrPath =
        std::filesystem::temp_directory_path() / "griddyn_legacy_exciter_gast2a.dyr";
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    } cleanup{dyrPath};
    struct Record {
        std::string_view name;
        std::string_view className;
        std::string_view fields;
        std::string_view checkField;
        double checkValue;
    };
    const std::array<Record, 12> records{{
        {.name = "IEET1A",
         .className = "ExciterIEET1A",
         .fields = "200 .02 0 -5.19 1 .75 .03 1 0 2.6 .25 3.46 .498",
         .checkField = "efdmax",
         .checkValue = 3.46},
        {.name = "IEET1A",
         .className = "ExciterIEET1A",
         .fields = "200 .02 5.1831 -5.1831 1 .75 .03 1 0 2.6 .25 3.46 .498",
         .checkField = "vrmax",
         .checkValue = 5.1831},
        {.name = "IEET1A",
         .className = "ExciterIEET1A",
         .fields = "187 .89 1.7 -1.7 0 1.15 .058 .62 .04 2.6 .05 3.33 .23",
         .checkField = "efdmin",
         .checkValue = 0.04},
        {.name = "IEET1A",
         .className = "ExciterIEET1A",
         .fields = "500 .02 7.8 -7.8 1 1.2 .015 1 -3 1.575 .023 2.1 1.13",
         .checkField = "se2",
         .checkValue = 1.13},
        {.name = "EXAC1A",
         .className = "ExciterEXAC1A",
         .fields = "0 0 0 400 .02 7.3 -6.6 .8 .03 1 .2 .38 1 2.77 .042 3.69 .334",
         .checkField = "kd",
         .checkValue = 0.38},
        {.name = "EXAC1A",
         .className = "ExciterEXAC1A",
         .fields = "0 0 0 400 .02 7.09 -6.38 .168 .03 1 .32 .54 1 5.6 .257 4.2 .019",
         .checkField = "e2",
         .checkValue = 4.2},
        {.name = "BBSEX1",
         .className = "ExciterBBSEX1",
         .fields = "0 300 5.96 1.025 .0535 .0053 5.24 -4.19 4.76 -3.81 0",
         .checkField = "k",
         .checkValue = 300.0},
        {.name = "BBSEX1",
         .className = "ExciterBBSEX1",
         .fields = ".02 63 5.5 1.22 .01 .01 6.6 -5.3 4.42 0 0",
         .checkField = "efdmax",
         .checkValue = 4.42},
        {.name = "GAST2A",
         .className = "GovernorGast2A",
         .fields = "20 0 .05 1 .02 .1 173 .25 1.07 .25 .01 .77 1 .05 1 .4 0 0 .8 "
                   "15 2.5 450 3.3 700 550 -.299 1.3 .5 955 .23 955",
         .checkField = "t",
         .checkValue = 0.25},
        {.name = "GAST2A",
         .className = "GovernorGast2A",
         .fields = "20 0 .05 1 .04 .2 85 0 1.05 .5 .01 1 1 .05 1 .4 0 .2 .8 "
                   "15 2.5 250 3.3 390 306 -.3 1.3 .5 541 0 541",
         .checkField = "trate",
         .checkValue = 85.0},
        {.name = "GAST2A",
         .className = "GovernorGast2A",
         .fields = "25 0 .02 1 .04 .2 179.4 0 1.07 .25 .01 .77 1 .2 1 .2 0 .2 .8 "
                   "15 2.5 1650 3.3 1075 550 -.299 1.3 .5 1100 .23 1100",
         .checkField = "b",
         .checkValue = 0.2},
        {.name = "GAST2A",
         .className = "GovernorGast2A",
         .fields = "25. 0. .02 1. .04 .2 179.3 .1 1.04 0. .01 .77 1. .05 1. .4 0. .2 .8 "
                   "15 2.5 1650. 3.3 1075. 550. -.3 1.3 .5 1100. .23 1200.",
         .checkField = "tc",
         .checkValue = 1200.0},
    }};
    for (const auto& record : records) {
        SCOPED_TRACE(testing::Message() << record.name << ' ' << record.fields);
        const bool gasTurbine = record.name == "GAST2A";
        {
            std::ofstream output(dyrPath);
            ASSERT_TRUE(output.is_open());
            output << "1 'GENROU' 1 6.5 .06 .2 .05 4 0 1.8 1.75 .6 .8 .23 .15 .09 .38 /\n";
            if (gasTurbine) {
                output << "1 'SEXS' 1 .1 1 100 .05 -5 5 /\n";
            }
            output << "1 '" << record.name << "' 1 " << record.fields << " /\n";
            if (record.name == "EXAC1A") {
                output << "1 'OEL3C' 1 2 10.0 0.5 0.02 2 0.4 24 0.3 0.66 -1 0 -1 /\n";
            }
        }
        auto simulation = std::make_unique<griddyn::GridDynSimulation>();
        ASSERT_NO_THROW(griddyn::loadFile(simulation, rawPath.string()));
        ASSERT_NO_THROW(griddyn::loadFile(simulation, dyrPath.string()));
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
        ASSERT_NE(bus, nullptr);
        auto* generator = bus->getGen(0);
        ASSERT_NE(generator, nullptr);
        auto* controller = dynamic_cast<griddyn::GridSubModel*>(
            generator->find(gasTurbine ? "governor" : "exciter"));
        ASSERT_NE(controller, nullptr);
        EXPECT_EQ(controller->getModelDescription().name(), record.className);
        EXPECT_DOUBLE_EQ(controller->get(record.checkField), record.checkValue);
        ASSERT_EQ(simulation->dynInitialize(), 0);
        const double initialOutput = controller->getOutput();
        EXPECT_GT(initialOutput, 0.0);
        if (record.name == "EXAC1A") {
            const auto* limiter =
                dynamic_cast<griddyn::limiters::ExcitationLimiterOEL3C*>(generator->find("oel"));
            ASSERT_NE(limiter, nullptr);
            const auto regulator = controller->findIndex("vr", griddyn::cLocalSolverMode);
            ASSERT_LT(static_cast<std::size_t>(regulator), controller->getStates().size());
            // At equilibrium VR equals VFE. OELInput=2 filters KSCALE * VFE.
            EXPECT_NEAR(limiter->getStates()[1], 0.5 * controller->getStates()[regulator], 1e-10);
            for (const auto& mode : {griddyn::cDaeSolverMode,
                                     griddyn::cDynDiffSolverMode,
                                     griddyn::cDynAlgSolverMode}) {
                EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
            }
        }
        ASSERT_EQ(simulation->run(0.2), 0);
        EXPECT_NEAR(controller->getOutput(), initialOutput, 1e-5);
        auto change = std::make_shared<griddyn::Event>(0.25);
        const bool raiseVoltage = record.name == "IEET1A" && controller->get("vrmax") == 0.0;
        if (gasTurbine) {
            ASSERT_TRUE(change->setTarget(generator, "pset"));
            change->setValue(generator->get("pset") + 0.02);
        } else {
            ASSERT_TRUE(change->setTarget(controller, "vref"));
            change->setValue(controller->get("vref") + (raiseVoltage ? 0.005 : -0.005));
        }
        simulation->add(change);
        // Allow the fuel-control delay and turbine lag to settle before checking direction.
        ASSERT_EQ(simulation->run(gasTurbine ? 1.25 : 0.45), 0);
        if (gasTurbine || raiseVoltage) {
            EXPECT_GT(controller->getOutput(), initialOutput + 1e-4);
        } else {
            EXPECT_LT(controller->getOutput(), initialOutput - 1e-4);
        }
    }
}

TEST(ExampleReaderTests, LegacyExciterAndGast2aRejectMalformedRecords)
{
    const auto rawPath = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" /
        "static_wecc_smib" / "case.raw";
    const auto dyrPath = std::filesystem::temp_directory_path() / "griddyn_bad_legacy_controls.dyr";
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    } cleanup{dyrPath};
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(simulation, rawPath.string());
    {
        std::ofstream output(dyrPath);
        ASSERT_TRUE(output.is_open());
        output << "1 'GENROU' 1 6.5 .06 .2 .05 4 0 1.8 1.75 .6 .8 .23 .15 .09 .38 /\n"
               << "1 'SEXS' 1 .1 1 100 .05 -5 5 /\n"
               << "1 'TGOV1' 1 .05 .1 1 0 .2 .5 0 /\n";
    }
    griddyn::loadFile(simulation, dyrPath.string());
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* generator = bus->getGen(0);
    ASSERT_NE(generator, nullptr);
    const auto* exciter = generator->find("exciter");
    ASSERT_NE(exciter, nullptr);
    const auto* governor = generator->find("governor");
    ASSERT_NE(governor, nullptr);
    for (const char* record :
         {"1 'IEET1A' 1 200 .02 0 -5.19 1 .75 .03 1 0 2.6 .25 3.46 /",
          "1 'EXAC1A' 1 0 0 0 400 .02 7.3 -6.6 .8 .03 1 .2 .38 1 2.77 .042 3.69 nan /",
          "1 'BBSEX1' 1 .02 63 5.5 1.22 .01 .01 6.6 -5.3 4.42 0 2 /",
          "1 'GAST2A' 1 20 0 .05 1 .02 .1 173 .25 1.07 .25 .01 .77 1 .05 1 .4 0 0 .8 "
          "15 2.5 450 3.3 700 550 -.299 1.3 .5 955 .23 inf /",
          "1 'GAST2A' 1 25.bad 0 .05 1 .02 .1 173 .25 1.07 .25 .01 .77 1 .05 1 .4 0 0 .8 "
          "15 2.5 450 3.3 700 550 -.299 1.3 .5 955 .23 955 /",
          "1 'GAST2A' 1 20 0 .05 1 .02 .1 173 .25 .2 .25 .01 .77 1 .05 1 .4 0 0 .8 "
          "15 2.5 450 3.3 700 550 -.299 1.3 .5 955 .23 955 /"}) {
        SCOPED_TRACE(record);
        std::ofstream(dyrPath) << record << '\n';
        EXPECT_THROW(griddyn::loadFile(simulation, dyrPath.string()),
                     griddyn::InvalidParameterValue);
        EXPECT_EQ(generator->find("exciter"), exciter);
        EXPECT_EQ(generator->find("governor"), governor);
    }
}

class SmibControllerTest: public testing::TestWithParam<std::string_view> {
  protected:
    void loadCase(std::string_view caseName, std::string_view controllers)
    {
        const auto rawPath = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" /
            "static_wecc_smib" / "case.raw";
        const auto dyrPath = std::filesystem::temp_directory_path() /
            ("griddyn_" + std::string{caseName} + "_" + std::string{GetParam()} + ".dyr");
        struct Cleanup {
            std::filesystem::path path;
            ~Cleanup()
            {
                std::error_code error;
                std::filesystem::remove(path, error);
            }
        } cleanup{dyrPath};
        {
            std::ofstream output(dyrPath);
            ASSERT_TRUE(output.is_open());
            output << "1 'GENROU' 1 6.5 .06 .2 .05 4 0 1.8 1.75 .6 .8 .23 .15 .09 .38 /\n"
                   << "1 'SEXS' 1 .1 1 100 .05 -5 5 /\n"
                   << controllers;
        }
        if (GetParam() != "ida") {
            simulation->set("dynamicsolvermethod", "partitioned");
            simulation->set("defdyndiff", GetParam());
            simulation->set("timestep", 0.005);
        }
        ASSERT_NO_THROW(griddyn::loadFile(simulation, rawPath.string()));
        ASSERT_NO_THROW(griddyn::loadFile(simulation, dyrPath.string()));
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
        ASSERT_NE(bus, nullptr);
        generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
        ASSERT_NE(generator, nullptr);
    }

    std::unique_ptr<griddyn::GridDynSimulation> simulation =
        std::make_unique<griddyn::GridDynSimulation>();
    griddyn::DynamicGenerator* generator = nullptr;
};

class GovernorRootTest: public SmibControllerTest {};
class Tgov3FastValvingTest: public SmibControllerTest {};
class Stab1ClippingTest: public SmibControllerTest {};

TEST_P(Tgov3FastValvingTest, Stab1AndTgov3DyrInitializeAndRunFastValving)
{
    ASSERT_NO_FATAL_FAILURE(loadCase(
        "stab1_tgov3",
        "1 'STAB1' 1 3 20 2.1 .1 7 .03 .06 /\n"
        "1 'TGOV3' 1 20 .15 0 .2 .2 -.2 .97 .05 .218 .18 5.3 .37 .5 .45 .375 .9 6 .97 /\n"));
    const auto* stabilizer =
        dynamic_cast<griddyn::stabilizers::StabilizerStab1*>(generator->find("pss"));
    auto* governor = dynamic_cast<griddyn::governors::GovernorTgov3*>(generator->find("governor"));
    ASSERT_NE(stabilizer, nullptr);
    ASSERT_NE(governor, nullptr);
    EXPECT_DOUBLE_EQ(stabilizer->get("kt"), 3.0);
    EXPECT_DOUBLE_EQ(stabilizer->get("t1_t3"), 2.1);
    EXPECT_DOUBLE_EQ(stabilizer->get("t2_t4"), 7.0);
    EXPECT_DOUBLE_EQ(governor->get("k2"), 0.37);
    EXPECT_DOUBLE_EQ(governor->get("tc"), 6.0);
    EXPECT_DOUBLE_EQ(governor->get("prmax"), 0.97);
    // Hold the inlet flow fixed so reopening forces a release from the pressure limit.
    EXPECT_DOUBLE_EQ(governor->get("k"), 20.0);
    governor->set("k", 0.0);
    governor->set("prmax", 0.52);
    governor->set("fast_valve_time", 0.2);
    ASSERT_EQ(simulation->dynInitialize(), 0);
    ASSERT_EQ(simulation->run(0.1), 0);
    const double initialPower = governor->getOutput();
    EXPECT_NEAR(initialPower, 0.5, 0.01);
    ASSERT_EQ(simulation->run(0.65), 0);
    EXPECT_LT(governor->getOutput(), 0.85 * initialPower);
    const auto pressure = governor->findIndex("reheater", griddyn::cLocalSolverMode);
    ASSERT_LT(static_cast<std::size_t>(pressure), governor->getStates().size());
    ASSERT_EQ(simulation->run(1.1), 0);
    EXPECT_NEAR(governor->getStates()[pressure], 0.52, 1e-6);
    const double closedPower = governor->getOutput();
    ASSERT_EQ(simulation->run(6.3), 0);
    EXPECT_GT(governor->getOutput(), closedPower);
    EXPECT_LT(governor->getStates()[pressure], 0.52);
}

TEST_P(GovernorRootTest, Gast2aTakesOverOnTemperatureAndReleases)
{
    // Use fast thermal lags and a temperature threshold just above initial dispatch.
    ASSERT_NO_FATAL_FAILURE(
        loadCase("gast2a_temperature",
                 "1 'GAST2A' 1 20 0 .05 1 .02 .1 100 .02 1.07 .05 .01 .77 1 .05 1 .12 0 0 1 "
                 ".2 .1 10 .3 700 0 -.299 1.3 .5 955 .23 710 /\n"));
    const auto* governor = dynamic_cast<griddyn::GridSubModel*>(generator->find("governor"));
    ASSERT_NE(governor, nullptr);
    ASSERT_EQ(simulation->dynInitialize(), 0);
    const auto temperature = governor->findIndex("thermocouple", griddyn::cLocalSolverMode);
    const auto integral = governor->findIndex("temperature_integral", griddyn::cLocalSolverMode);
    const auto speedRequest = governor->findIndex("speed_governor", griddyn::cLocalSolverMode);
    ASSERT_LT(std::max({temperature, integral, speedRequest}), governor->getStates().size());
    const double temperatureLimit = governor->get("tc");
    const double temperatureGain = 0.3 / 10.0;  // T5 / TT in the DYR record.
    ASSERT_LT(governor->getStates()[temperature], temperatureLimit);
    const double initialIntegral = governor->getStates()[integral];
    const double setpoint = generator->get("pset");
    for (const double time : {0.1, 1.0}) {
        auto event = std::make_shared<griddyn::Event>(time);
        ASSERT_TRUE(event->setTarget(generator, "pset"));
        event->setValue(time < 1.0 ? setpoint + 0.12 : setpoint);
        simulation->add(event);
    }

    ASSERT_EQ(simulation->run(0.55), 0);
    const auto& hot = governor->getStates();
    ASSERT_GT(hot[temperature], temperatureLimit);
    EXPECT_LT(hot[integral], initialIntegral - 0.1);
    EXPECT_LT(hot[integral] + (temperatureGain * (temperatureLimit - hot[temperature])),
              hot[speedRequest]);

    ASSERT_EQ(simulation->run(1.8), 0);
    const auto& cool = governor->getStates();
    ASSERT_LT(cool[temperature], temperatureLimit);
    EXPECT_GT(cool[integral] + (temperatureGain * (temperatureLimit - cool[temperature])),
              cool[speedRequest]);
}

TEST_P(Stab1ClippingTest, ImportedStabilizerEntersAndLeavesClipping)
{
    using namespace griddyn;
    ASSERT_NO_FATAL_FAILURE(loadCase("stab1_clipping", "1 'STAB1' 1 10 .25 1 0 1 0 .004 /\n"));
    auto* stabilizer = dynamic_cast<stabilizers::StabilizerStab1*>(generator->find("pss"));
    auto* bus = dynamic_cast<GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(stabilizer, nullptr);
    ASSERT_NE(bus, nullptr);
    const double limit = stabilizer->get("hlim");
    ASSERT_DOUBLE_EQ(limit, 0.004);
    const double gain = stabilizer->get("kt");

    auto* load = new ZipLoad("stab1_disturbance");
    bus->add(load);
    constexpr double pulseEnd = 0.20;
    for (const auto& [time, power] : {std::pair{0.05, 0.18}, std::pair{pulseEnd, 0.0}}) {
        auto event = std::make_shared<Event>(time);
        ASSERT_TRUE(event->setTarget(load, "p"));
        event->setValue(power);
        simulation->add(event);
    }
    simulation->set("tolerance", 1e-8);
    ASSERT_EQ(simulation->dynInitialize(), 0);
    const auto washout = stabilizer->findIndex("washout", cLocalSolverMode);
    ASSERT_LT(washout, stabilizer->getStates().size());
    ASSERT_EQ(simulation->run(0.04), 0);
    EXPECT_NEAR(stabilizer->getOutput(), 0.0, 1e-8);

    bool clipped = false;
    bool released = false;
    for (int sample = 11; sample <= 160 && !released; ++sample) {
        const double time = 0.005 * sample;
        SCOPED_TRACE(time);
        ASSERT_EQ(simulation->run(time), 0);
        const double speed = generator->getFreq(emptyStateData, cLocalSolverMode);
        const double rawSignal = gain * (speed - 1.0 - stabilizer->getState(washout));
        EXPECT_NEAR(stabilizer->getOutput(), std::clamp(rawSignal, -limit, limit), 1e-6);
        if (time < pulseEnd && std::abs(rawSignal) > 1.1 * limit) {
            clipped = true;
        } else if (time > pulseEnd && clipped && std::abs(rawSignal) < 0.9 * limit) {
            released = true;
        }
    }
    EXPECT_TRUE(clipped);
    EXPECT_TRUE(released);
}

constexpr std::string_view rootAwareSolvers[]{
    "ida",
#ifdef GRIDDYN_ENABLE_CVODE
    "cvode",
#endif
};

std::string controllerSolverName(const testing::TestParamInfo<std::string_view>& info)
{
    return std::string{info.param};
}

INSTANTIATE_TEST_SUITE_P(DynamicSolvers,
                         GovernorRootTest,
                         testing::ValuesIn(rootAwareSolvers),
                         controllerSolverName);
INSTANTIATE_TEST_SUITE_P(DynamicSolvers,
                         Tgov3FastValvingTest,
                         testing::ValuesIn(rootAwareSolvers),
                         controllerSolverName);
INSTANTIATE_TEST_SUITE_P(FixedStep,
                         Tgov3FastValvingTest,
                         testing::Values(std::string_view{"basicode"}),
                         controllerSolverName);
INSTANTIATE_TEST_SUITE_P(DynamicSolvers,
                         Stab1ClippingTest,
                         testing::ValuesIn(rootAwareSolvers),
                         controllerSolverName);

TEST(ExampleReaderTests, Stab1AndTgov3DyrValidateFieldsBeforeAttachment)
{
    const auto rawPath = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" /
        "static_wecc_smib" / "case.raw";
    const auto dyrPath = std::filesystem::temp_directory_path() / "griddyn_stab1_tgov3_fields.dyr";
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    } cleanup{dyrPath};
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    simulation->setFlag("disable_stabilizers", true);
    griddyn::loadFile(simulation, rawPath.string());
    {
        std::ofstream output(dyrPath);
        ASSERT_TRUE(output.is_open());
        output
            << "1 'GENROU' 1 6.5 .06 .2 .05 4 0 1.8 1.75 .6 .8 .23 .15 .09 .38 /\n"
            << "1 'STAB1' 1 3 20 2.1 .1 7 .03 .06 /\n"
            << "1 'TGOV3' 1 20 .15 0 .2 .2 -.2 .97 .05 .218 .18 5.3 .37 .5 .45 .375 .9 6 .97 /\n";
    }
    griddyn::loadFile(simulation, dyrPath.string());
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* gen = bus->getGen(0);
    ASSERT_NE(gen, nullptr);
    const auto* stab = gen->find("pss");
    const auto* gov = gen->find("governor");
    ASSERT_NE(stab, nullptr);
    ASSERT_NE(gov, nullptr);
    EXPECT_DOUBLE_EQ(stab->get("kt"), 0.0);
    EXPECT_DOUBLE_EQ(stab->get("hlim"), 0.06);
    EXPECT_DOUBLE_EQ(gov->get("k"), 20.0);
    for (const auto* record :
         {"1 'STAB1' 1 3 20 2.1 .1 7 .03 /",
          "1 'STAB1' 1 nan 20 2.1 .1 7 .03 .06 /",
          "1 'TGOV3' 1 20 .15 0 .2 .2 -.2 .97 .05 .218 .18 5.3 .37 .5 .45 .375 .9 6 /",
          "1 'TGOV3' 1 20 .15 0 .2 .2 -.2 .97 .05 .218 .18 5.3 .37 .5 .45 .375 .9 6 inf /"}) {
        SCOPED_TRACE(record);
        std::ofstream(dyrPath) << record << '\n';
        EXPECT_THROW(griddyn::loadFile(simulation, dyrPath.string()),
                     griddyn::InvalidParameterValue);
        EXPECT_EQ(gen->find("pss"), stab);
        EXPECT_EQ(gen->find("governor"), gov);
    }
}

TEST(ExampleReaderTests, LoadStabilizersFromDyr)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dyrPath = std::filesystem::temp_directory_path() / "griddyn_stabilizers.dyr";
    {
        std::ofstream output(dyrPath);
        ASSERT_TRUE(output.is_open());
        const auto genrou =
            " 6.5 0.06 0.2 0.05 4.0 0.0 1.8 1.75 0.6 0.8 0.23 0.15 0.09 0.38 0 0 0 /\n";
        output << "1 'GENROU' 1" << genrou
               << "1 'IEE2ST' 1 1 0 3 0 2 2 .03 .03 10 10 .15 .05 .15 .05 .15 .05 .1 -.1 0 0 /\n"
               << "2 'GENROU' 1" << genrou
               << "2 'PSS2A' 1 1 0 3 0 2 2 0 2 0 2 .98 1 .5 .1 8 .15 .03 .15 .03 .1 -.1 /\n"
               << "3 'GENROU' 1" << genrou << "3 'STAB3' 1 0 .1 .47 2.38 200 /\n";
    }
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    } cleanup{dyrPath};

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(simulation, epcPath.string()));
    ASSERT_NO_THROW(griddyn::loadFile(simulation, dyrPath.string()));
    auto* bus1 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    auto* bus2 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
    auto* bus3 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 3));
    ASSERT_NE(bus1, nullptr);
    ASSERT_NE(bus2, nullptr);
    ASSERT_NE(bus3, nullptr);
    auto* generator1 = dynamic_cast<griddyn::DynamicGenerator*>(bus1->getGen(0));
    auto* generator2 = dynamic_cast<griddyn::DynamicGenerator*>(bus2->getGen(0));
    auto* generator3 = dynamic_cast<griddyn::DynamicGenerator*>(bus3->getGen(0));
    ASSERT_NE(generator1, nullptr);
    ASSERT_NE(generator2, nullptr);
    ASSERT_NE(generator3, nullptr);
    auto* iee2st = dynamic_cast<griddyn::stabilizers::StabilizerIee2st*>(generator1->find("pss"));
    auto* pss2a = dynamic_cast<griddyn::stabilizers::StabilizerPss2a*>(generator2->find("pss"));
    auto* stab3 = dynamic_cast<griddyn::stabilizers::StabilizerStab3*>(generator3->find("pss"));
    ASSERT_NE(iee2st, nullptr);
    ASSERT_NE(pss2a, nullptr);
    ASSERT_NE(stab3, nullptr);
    EXPECT_DOUBLE_EQ(iee2st->get("mode2"), 3.0);
    EXPECT_DOUBLE_EQ(iee2st->get("t4"), 10.0);
    EXPECT_DOUBLE_EQ(pss2a->get("ks2"), 0.98);
    EXPECT_DOUBLE_EQ(pss2a->get("ks1"), 8.0);
    EXPECT_DOUBLE_EQ(stab3->get("tx2"), 0.47);
    EXPECT_DOUBLE_EQ(stab3->get("kx"), 2.38);
    EXPECT_EQ(simulation->dynInitialize(), 0);
}

TEST(ExampleReaderTests, LoadStabilizersFromDyd)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dydPath = std::filesystem::temp_directory_path() / "griddyn_stabilizers.dyd";
    {
        std::ofstream output(dydPath);
        ASSERT_TRUE(output.is_open());
        output << "models\n"
               << "genrou 1 \"Bus 1\" 138.0 \"1\" : 6.5 0.06 0.2 0.05 4.0 0.0 1.8 1.75 "
                  "0.6 0.8 0.23 0.15 0.09 0.38 0 0 0 /\n"
               << "iee2st 1 \"Bus 1\" 138.0 \"1\" : 1 0 3 0 2 2 .03 .03 10 10 .15 .05 "
                  ".15 .05 .15 .05 .1 -.1 0 0 /\n"
               << "genrou 2 \"Bus 2\" 138.0 \"1\" : 6.5 0.06 0.2 0.05 4.0 0.0 1.8 1.75 "
                  "0.6 0.8 0.23 0.15 0.09 0.38 0 0 0 /\n"
               << "pss2a 2 \"Bus 2\" 138.0 \"1\" : 1 0 3 0 2 2 0 2 0 2 .98 1 .5 .1 8 "
                  ".15 .03 .15 .03 .1 -.1 /\n"
               << "genrou 3 \"Bus 3\" 138.0 \"1\" : 6.5 0.06 0.2 0.05 4.0 0.0 1.8 1.75 "
                  "0.6 0.8 0.23 0.15 0.09 0.38 0 0 0 /\n"
               << "stab3 3 \"Bus 3\" 138.0 \"1\" : 0 .1 .47 2.38 200 /\n";
    }
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    } cleanup{dydPath};

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(simulation, epcPath.string()));
    ASSERT_NO_THROW(griddyn::loadFile(simulation, dydPath.string()));
    auto* bus1 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    auto* bus2 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
    auto* bus3 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 3));
    ASSERT_NE(bus1, nullptr);
    ASSERT_NE(bus2, nullptr);
    ASSERT_NE(bus3, nullptr);
    auto* generator1 = dynamic_cast<griddyn::DynamicGenerator*>(bus1->getGen(0));
    auto* generator2 = dynamic_cast<griddyn::DynamicGenerator*>(bus2->getGen(0));
    auto* generator3 = dynamic_cast<griddyn::DynamicGenerator*>(bus3->getGen(0));
    ASSERT_NE(generator1, nullptr);
    ASSERT_NE(generator2, nullptr);
    ASSERT_NE(generator3, nullptr);
    auto* iee2st = dynamic_cast<griddyn::stabilizers::StabilizerIee2st*>(generator1->find("pss"));
    auto* pss2a = dynamic_cast<griddyn::stabilizers::StabilizerPss2a*>(generator2->find("pss"));
    auto* stab3 = dynamic_cast<griddyn::stabilizers::StabilizerStab3*>(generator3->find("pss"));
    ASSERT_NE(iee2st, nullptr);
    ASSERT_NE(pss2a, nullptr);
    ASSERT_NE(stab3, nullptr);
    EXPECT_DOUBLE_EQ(iee2st->get("mode2"), 3.0);
    EXPECT_DOUBLE_EQ(iee2st->get("t4"), 10.0);
    EXPECT_DOUBLE_EQ(pss2a->get("ks2"), 0.98);
    EXPECT_DOUBLE_EQ(pss2a->get("ks1"), 8.0);
    EXPECT_DOUBLE_EQ(stab3->get("tx2"), 0.47);
    EXPECT_DOUBLE_EQ(stab3->get("kx"), 2.38);
    EXPECT_EQ(simulation->dynInitialize(), 0);
}

TEST(ExampleReaderTests, LoadEpcDydDynamicModels)
{
    griddyn::GridDynSimulation::resetObjectCounters();
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dydPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" / "ieee14_genrou.dyd";

    ASSERT_TRUE(std::filesystem::exists(epcPath));
    ASSERT_TRUE(std::filesystem::exists(dydPath));

    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(gds, epcPath.string());
    auto* shuntBus = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", 9));
    ASSERT_NE(shuntBus, nullptr);
    griddyn::GridLoad* fixedShunt = nullptr;
    for (int index = 0; shuntBus->getLoad(index) != nullptr; ++index) {
        if (shuntBus->getLoad(index)->isFixedShunt()) {
            fixedShunt = shuntBus->getLoad(index);
            break;
        }
    }
    ASSERT_NE(fixedShunt, nullptr);
    const double shuntReactivePower = fixedShunt->getReactivePower(1.0);
    griddyn::loadFile(gds, dydPath.string());

    EXPECT_TRUE(fixedShunt->isFixedShunt());
    EXPECT_NEAR(fixedShunt->getReactivePower(1.0), shuntReactivePower, 1e-12);
    bool shuntRetained = false;
    for (int index = 0; shuntBus->getLoad(index) != nullptr; ++index) {
        shuntRetained |= (shuntBus->getLoad(index) == fixedShunt);
    }
    EXPECT_TRUE(shuntRetained);

    EXPECT_EQ(gds->getInt("gencount"), 5);
    for (const auto busId : {1, 2, 3, 6, 8}) {
        auto* bus = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", busId));
        ASSERT_NE(bus, nullptr) << "bus " << busId;
        auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
        ASSERT_NE(generator, nullptr) << "dynamic generator at bus " << busId;
        EXPECT_NE(generator->find("genmodel"), nullptr) << "GENROU at bus " << busId;
    }
}

TEST(ExampleReaderTests, MapsPslfGenrouDydOrder)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dydPath = std::filesystem::temp_directory_path() / "griddyn_pslf_genrou_order.dyd";
    {
        std::ofstream output(dydPath);
        ASSERT_TRUE(output.is_open());
        output << "models\n"
                  "genrou 1 \"Bus 1\" 138.0 \"1\" : #9 mva=615 "
                  "3.79976 0 0 2.1644 2.0179 0.3156 0.4608 0.1999 0.1549 "
                  "6.4449 1.0248 0.0446 0.0791 0.1495 0.4969 0 0 /\n";
    }
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(simulation.get(), epcPath.string());
    ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), dydPath.string()));
    std::filesystem::remove(dydPath);
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
    ASSERT_NE(generator, nullptr);
    auto* machine = generator->find("genmodel");
    ASSERT_NE(machine, nullptr);
    EXPECT_DOUBLE_EQ(machine->get("tdop"), 6.4449);
    EXPECT_DOUBLE_EQ(machine->get("tdopp"), 0.0446);
    EXPECT_DOUBLE_EQ(machine->get("h"), 3.79976);
    EXPECT_DOUBLE_EQ(machine->get("xd"), 2.1644);
    EXPECT_DOUBLE_EQ(machine->get("xdpp"), 0.1999);
    EXPECT_DOUBLE_EQ(machine->get("xl"), 0.1549);
    EXPECT_DOUBLE_EQ(machine->get("s1"), 0.1495);
    EXPECT_DOUBLE_EQ(machine->get("s12"), 0.4969);
}

TEST(ExampleReaderTests, AlignsWt3pDydSetpointAtInitialization)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dydPath = std::filesystem::temp_directory_path() / "griddyn_wt3p_alignment.dyd";
    {
        std::ofstream output(dydPath);
        ASSERT_TRUE(output.is_open());
        output << "models\n"
                  "wt3p 1 \"Bus 1\" 138.0 \"1\" : #9 150 25 3 30 27 -4 10 0.3 1 /\n";
    }
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(simulation.get(), epcPath.string());
    ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), dydPath.string()));
    std::filesystem::remove(dydPath);
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* generator = dynamic_cast<griddyn::RenewableGenerator*>(bus->getGen(0));
    ASSERT_NE(generator, nullptr);
    auto* pitch = dynamic_cast<griddyn::WTPTA1*>(
        generator->getSubObject("renewable_component",
                                static_cast<index_t>(griddyn::RenewableRole::pitchControl)));
    ASSERT_NE(pitch, nullptr);
    griddyn::IOdata output;
    pitch->dynInitializeB({1.0, 0.8, 0.8, 1.0, 0.0}, {}, output);
    EXPECT_DOUBLE_EQ(pitch->get("pset"), 0.8);
}

TEST(ExampleReaderTests, LoadPslfExciterParameterExtensionsFromDyd)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto genrouPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" / "ieee14_genrou.dyd";
    const auto dydPath =
        std::filesystem::temp_directory_path() / "griddyn_pslf_exciter_extensions.dyd";
    {
        std::ofstream output(dydPath);
        ASSERT_TRUE(output.is_open());
        output << "models\n"
                  "esdc1a 1 \"Bus 1\" 138.0 \"1\" : #9 0.02 10 0.1 0.1 0.05 5 -5 0 1 "
                  "0.1 0 0 1.0 0.01 1.2 0.02 0 1\n"
                  "esdc2a 2 \"Bus 2\" 138.0 \"1\" : #9 0.02 10 0.1 0.1 0.05 5 -5 0 1 "
                  "0.1 0 0 1.0 0.01 1.2 0.02 0 0\n"
                  "esac6a 3 \"Bus 3\" 138.0 \"1\" : #9 0.02 20 0.05 1 0.1 0.05 5 -5 "
                  "5 -5 0.5 1 0.1 0.1 1 5 0.2 0.1 1 1.0 0.01 1.2 0.02 1\n";
    }
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup()
        {
            std::error_code error;
            std::filesystem::remove(path, error);
        }
    } cleanup{dydPath};

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    std::vector<std::string> logMessages;
    simulation->setLogger(
        [&logMessages](int, const std::string& message) { logMessages.push_back(message); });
    ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), epcPath.string()));
    ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), genrouPath.string()));
    EXPECT_NO_THROW(griddyn::loadFile(simulation.get(), dydPath.string()));

    const auto getGenerator = [&simulation](int busId) {
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", busId));
        return (bus == nullptr) ? nullptr :
                                  dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
    };
    auto* generator1 = getGenerator(1);
    auto* generator2 = getGenerator(2);
    auto* generator3 = getGenerator(3);
    ASSERT_NE(generator1, nullptr);
    ASSERT_NE(generator2, nullptr);
    ASSERT_NE(generator3, nullptr);
    EXPECT_NE(dynamic_cast<griddyn::exciters::ExciterDC1A*>(generator1->find("exciter")), nullptr);
    EXPECT_NE(dynamic_cast<griddyn::exciters::ExciterDC2A*>(generator2->find("exciter")), nullptr);
    auto* esac6a = dynamic_cast<griddyn::exciters::ExciterESAC6A*>(generator3->find("exciter"));
    ASSERT_NE(esac6a, nullptr);
    EXPECT_DOUBLE_EQ(esac6a->get("spdmlt"), 1.0);
    EXPECT_DOUBLE_EQ(esac6a->get("vfelim"), 1.0);
    EXPECT_DOUBLE_EQ(esac6a->get("vhmax"), 5.0);
    EXPECT_DOUBLE_EQ(esac6a->get("th"), 0.1);
    EXPECT_DOUBLE_EQ(esac6a->get("tj"), 0.1);
    EXPECT_TRUE(std::ranges::any_of(logMessages, [](const auto& message) {
        return (message.find("ESDC1A/ESDC2A UEL or exclim selectors") != std::string::npos) &&
            (message.find("1 record(s)") != std::string::npos);
    }));
}

TEST(ExampleReaderTests, WarnsWhenDynamicFilesPrecedeStaticNetwork)
{
    const auto tempDirectory = std::filesystem::temp_directory_path();
    const auto dyrPath = tempDirectory / "griddyn_models_before_static.dyr";
    const auto dydPath = tempDirectory / "griddyn_models_before_static.dyd";
    struct TempFileCleanup {
        std::filesystem::path dyr;
        std::filesystem::path dyd;
        ~TempFileCleanup()
        {
            std::error_code error;
            std::filesystem::remove(dyr, error);
            std::filesystem::remove(dyd, error);
        }
    } cleanup{.dyr = dyrPath, .dyd = dydPath};
    {
        std::ofstream dyr(dyrPath);
        ASSERT_TRUE(dyr.is_open());
        dyr << "0 'IEELAL' '*' 1 0 0 1 0 0 0 0 2 0 0 2 0 0 /\n";
        std::ofstream dyd(dydPath);
        ASSERT_TRUE(dyd.is_open());
        dyd << "models\nwlwscc 0 ! ! \"1\" : #9 0 1 1 0 0 0 0 0 0 0 0 /\n";
    }

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    std::vector<std::string> logMessages;
    simulation->setLogger(
        [&logMessages](int, const std::string& message) { logMessages.push_back(message); });
    EXPECT_NO_THROW(griddyn::loadFile(simulation.get(), dyrPath.string()));
    EXPECT_NO_THROW(griddyn::loadFile(simulation.get(), dydPath.string()));
    EXPECT_TRUE(std::ranges::any_of(logMessages, [](const auto& message) {
        return message.find("DYR model file loaded before a static network") != std::string::npos;
    }));
    EXPECT_TRUE(std::ranges::any_of(logMessages, [](const auto& message) {
        return message.find("DYD model file loaded before a static network") != std::string::npos;
    }));
}

TEST(ExampleReaderTests, LoadDydAliasesAndContinuationRecords)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto dydPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" / "dyd_alias_models.dyd";

    ASSERT_TRUE(std::filesystem::exists(epcPath));
    ASSERT_TRUE(std::filesystem::exists(dydPath));

    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(gds, epcPath.string());
    EXPECT_NO_THROW(griddyn::loadFile(gds, dydPath.string()));

    auto* bus1 = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", 1));
    auto* bus2 = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", 2));
    auto* bus3 = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", 3));
    auto* bus6 = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", 6));
    ASSERT_NE(bus1, nullptr);
    ASSERT_NE(bus2, nullptr);
    ASSERT_NE(bus3, nullptr);
    ASSERT_NE(bus6, nullptr);

    auto* synchronous1 = dynamic_cast<griddyn::DynamicGenerator*>(bus1->getGen(0));
    ASSERT_NE(synchronous1, nullptr);
    EXPECT_NE(synchronous1->find("genmodel"), nullptr);
    EXPECT_NE(synchronous1->find("exciter"), nullptr);
    EXPECT_NE(synchronous1->find("governor"), nullptr);

    auto* synchronous2 = dynamic_cast<griddyn::DynamicGenerator*>(bus2->getGen(0));
    ASSERT_NE(synchronous2, nullptr);
    EXPECT_NE(synchronous2->find("genmodel"), nullptr);
    EXPECT_NE(synchronous2->find("exciter"), nullptr);

    auto* renewable = dynamic_cast<griddyn::RenewableGenerator*>(bus3->getGen(0));
    ASSERT_NE(renewable, nullptr);
    EXPECT_EQ(renewable->getSubObjects().size(), 2U);

    auto* synchronous6 = dynamic_cast<griddyn::DynamicGenerator*>(bus6->getGen(0));
    ASSERT_NE(synchronous6, nullptr);
    EXPECT_NE(synchronous6->find("genmodel"), nullptr);
    EXPECT_NE(synchronous6->find("governor"), nullptr);
}

TEST(ExampleReaderTests, LoadGPWSCCDydRecordWithNamedMWCap)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto genrouPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" / "ieee14_genrou.dyd";
    const auto dydPath = std::filesystem::temp_directory_path() / "griddyn_gpwscc_named_mwcap.dyd";
    {
        std::ofstream output(dydPath);
        ASSERT_TRUE(output.is_open());
        // This is the GPWSCC parameter set used by the original PSLF case.
        // Its named MWCap must be retained, whereas other DYD model families
        // obtain their base from the static network data.
        output << "gpwscc 1 ! ! \"1 \" : #9 mwcap=51.9 0.85 0.0 0.055 0.04 0.04 0.13 "
                  "0.3 -0.3 4.0 1.5 2.0 15.0 1.0 0.8 1.0 2.0 0.0 0.0 0.0 "
                  "0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 /\n";
    }

    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(gds, epcPath.string()));
    ASSERT_NO_THROW(griddyn::loadFile(gds, genrouPath.string()));
    EXPECT_NO_THROW(griddyn::loadFile(gds, dydPath.string()));

    auto* bus = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
    ASSERT_NE(generator, nullptr);
    auto* governor = dynamic_cast<griddyn::governors::GovernorGPWSCC*>(generator->find("governor"));
    ASSERT_NE(governor, nullptr);
    EXPECT_DOUBLE_EQ(governor->get("mwcap"), 51.9);
    EXPECT_DOUBLE_EQ(governor->get("gmax"), 0.85);
    EXPECT_DOUBLE_EQ(governor->get("tturb"), 1.0);
    EXPECT_DOUBLE_EQ(governor->get("aturb"), 0.8);
    EXPECT_DOUBLE_EQ(governor->get("bturb"), 1.0);

    std::error_code removeError;
    std::filesystem::remove(dydPath, removeError);
}

TEST(ExampleReaderTests, MapsPslfGgov1DydOrderAndBypassedTemperatureLeadLag)
{
    const auto epcPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE 14 bus.epc";
    const auto genrouPath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" / "ieee14_genrou.dyd";
    const auto dydPath = std::filesystem::temp_directory_path() / "griddyn_pslf_ggov1.dyd";
    {
        std::ofstream output(dydPath);
        ASSERT_TRUE(output.is_open());
        // PSLF GGOV1 order: R, RSEL, TP, ..., Flag, ..., Pmwset, Aset, ... .
        // Tsa=Tsb=0 requests a bypass of the optional temperature lead-lag.
        output << "ggov1 1 ! ! \"1 \" : #1 mwcap=100.0 "
                  "0.10 1.0 1.0 0.2 -0.2 5.3 1.9 4.9 1.0 0.692 0.09 0.2 1.916 "
                  "0.17 0.1 0.0 0.0 0.0 0.0167 10.0 0.0 2.0 0.0 3.3 -3.3 0.0 "
                  "123.0 1.0 10.0 0.0167 0.0 0.0 0.0 1.0 -1.0 /\n";
    }

    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(gds, epcPath.string()));
    ASSERT_NO_THROW(griddyn::loadFile(gds, genrouPath.string()));
    ASSERT_NO_THROW(griddyn::loadFile(gds, dydPath.string()));

    auto* bus = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
    ASSERT_NE(generator, nullptr);
    auto* governor = dynamic_cast<griddyn::governors::GovernorGgov1*>(generator->find("governor"));
    ASSERT_NE(governor, nullptr);
    EXPECT_DOUBLE_EQ(governor->get("rselect"), 1.0);
    EXPECT_DOUBLE_EQ(governor->get("fswitch"), 0.0);
    EXPECT_DOUBLE_EQ(governor->get("r"), 0.10);
    EXPECT_DOUBLE_EQ(governor->get("tpelec"), 1.0);
    EXPECT_DOUBLE_EQ(governor->get("aset"), 1.0);
    EXPECT_DOUBLE_EQ(governor->get("trate"), 0.0);
    EXPECT_DOUBLE_EQ(governor->get("tsb"), 0.0);
    EXPECT_NO_THROW(gds->dynInitialize());

    std::error_code removeError;
    std::filesystem::remove(dydPath, removeError);
}

TEST(ExampleReaderTests, SparseEPCBusIDResolvesDYDModelsAndESAC1ATrailer)
{
    const auto tempDirectory = std::filesystem::temp_directory_path();
    const auto epcPath = tempDirectory / "griddyn_sparse_epc_bus_id.epc";
    const auto dydPath = tempDirectory / "griddyn_sparse_epc_bus_id.dyd";
    struct TempFileCleanup {
        std::filesystem::path epc;
        std::filesystem::path dyd;
        ~TempFileCleanup()
        {
            std::error_code error;
            std::filesystem::remove(epc, error);
            std::filesystem::remove(dyd, error);
        }
    } cleanup{.epc = epcPath, .dyd = dydPath};

    {
        std::ofstream output(epcPath);
        ASSERT_TRUE(output.is_open());
        output << "title\n"
                  "Sparse EPC bus-ID regression fixture\n"
                  "comments\n!\n"
                  "solution parameters\nsbase 100.0\n!\n"
                  "bus data [1]\n"
                  "101 \"Bus 101\" 15.0 : 0 1.0 1.0 0.0 1 1 1.1 0.9 "
                  "400101 391231 0 0 1 0 0.0 0.0 0 0.0 0.0 0.0\n"
                  "branch data [0]\n"
                  "transformer data [0]\n"
                  "generator data [1]\n"
                  "101 \"1_MACH\" 15.0 \"1\" \"\" : 1 101 \"1_MACH\" 15.0 "
                  "0.0 0.0 1 1 100.0 200.0 0.0 10.0 50.0 -50.0 100.0 "
                  "0.0 0.0 0.0 0.0 -1 \"\" 0.0 -1 \"\" 0.0 0.0 /\n"
                  "load data [0]\n"
                  "shunt data [0]\n"
                  "svd data [0]\n"
                  "area data [0]\n"
                  "zone data [0]\n"
                  "interface data [0]\n";
    }
    {
        std::ofstream output(dydPath);
        ASSERT_TRUE(output.is_open());
        output << "models\n"
                  "gensal 101 \"1_MACH\" 15.0 \"1\" : #9 mva=100.0 "
                  "8.5 0.05 0.2 3.6 0 1.1 0.65 0.25 0.25 0.14 0 0 0 0 0 /\n"
                  "esac1a 101 \"1_MACH\" 15.0 \"1\" : #9 "
                  "0.01 0.1 0.2 400 0.05 5.5 -5.5 0.75 0.03 1.2 "
                  "0.2 0.4 1.1 2.0 0.1 4.0 0.2 99 -99 0.25 /\n";
    }

    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), epcPath.string()));
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 101));
    ASSERT_NE(bus, nullptr);
    std::vector<std::string> logMessages;
    simulation->setLogger(
        [&logMessages](int, const std::string& message) { logMessages.push_back(message); });
    ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), dydPath.string()));

    EXPECT_TRUE(std::ranges::any_of(logMessages, [](const auto& message) {
        return message.find("Spdmlt=0.25") != std::string::npos;
    }));

    auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
    ASSERT_NE(generator, nullptr);
    EXPECT_NE(generator->find("genmodel"), nullptr);
    auto* exciter = dynamic_cast<griddyn::exciters::ExciterESAC1A*>(generator->find("exciter"));
    ASSERT_NE(exciter, nullptr);
    const std::array<std::pair<std::string_view, double>, 19> expectedParameters{
        {{"tr", 0.01},
         {"tb", 0.1},
         {"tc", 0.2},
         {"ka", 400.0},
         {"ta", 0.05},
         {"vamax", 5.5},
         {"vamin", -5.5},
         {"te", 0.75},
         {"kf", 0.03},
         {"tf", 1.2},
         {"kc", 0.2},
         {"kd", 0.4},
         {"ke", 1.1},
         {"e1", 2.0},
         {"se1", 0.1},
         {"e2", 4.0},
         {"se2", 0.2},
         {"vrmax", 99.0},
         {"vrmin", -99.0}}};
    for (const auto& [parameter, value] : expectedParameters) {
        EXPECT_DOUBLE_EQ(exciter->get(parameter), value) << parameter;
    }
}

TEST(ExampleReaderTests, IgnoreNonessentialDydModelsWithWarning)
{
    const auto dydPath =
        std::filesystem::temp_directory_path() / "griddyn_ignored_nonessential_models.dyd";
    {
        std::ofstream output(dydPath);
        ASSERT_TRUE(output.is_open());
        output << "fmetr 1001 ! ! \"1 \" : #9 0.0 /\n"
                  "vmetr 1001 ! ! \"1 \" : #9 0.0 /\n"
                  "lsdt1 3107 ! ! \"41\" : #9 59.3 0.1 0.0833 1.0 0.0 0.0 0.0 0.0 0.0 0.0 /\n";
    }

    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    EXPECT_NO_THROW(griddyn::loadFile(gds, dydPath.string()));

    std::error_code removeError;
    std::filesystem::remove(dydPath, removeError);
}

TEST(ExampleReaderTests, LoadMatPowerAreaDefinitions)
{
    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    const auto filePath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "matlab_test_files" / "case24_ieee_rts.m";

    ASSERT_TRUE(std::filesystem::exists(filePath));
    griddyn::loadFile(gds, filePath.string());

    ASSERT_EQ(gds->getInt("totalareacount"), 4);
    const std::array<int, 4> expectedBusCounts{6, 4, 7, 7};
    for (size_t ii = 0; ii < expectedBusCounts.size(); ++ii) {
        auto* area = gds->getGridArea(static_cast<index_t>(ii));
        ASSERT_NE(area, nullptr);
        EXPECT_EQ(area->getInt("buscount"), expectedBusCounts[ii]);
    }
    EXPECT_EQ(gds->getInt("buscount"), 0);
}

TEST(ExampleReaderTests, MatPowerVoltageTargetPolicies)
{
    const auto filePath =
        std::filesystem::temp_directory_path() / "griddyn_matpower_voltage_angle_limits.m";
    {
        std::ofstream output(filePath);
        ASSERT_TRUE(output.is_open());
        output << "function mpc = griddyn_matpower_voltage_angle_limits\n"
                  "mpc.version = '2';\n"
                  "mpc.baseMVA = 100;\n"
                  "mpc.bus = [\n"
                  "1 2 0 0 0 0 1 1.0000 0.0000 230 1 1.1000 0.9000;\n"
                  "2 1 10 2 0 0 1 0.9800 -1.0000 230 1 1.1000 0.9000;\n"
                  "];\n"
                  "mpc.gen = [\n"
                  "1 10 3 50 -20 1.0500 100 1 50 0;\n"
                  "];\n"
                  "mpc.branch = [\n"
                  "1 2 0.01 0.05 0.01 100 100 100 0 0 1 0 0;\n"
                  "1 2 0.02 0.06 0.01 100 100 100 0 0 1 -30 0;\n"
                  "];\n";
    }

    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(gds, filePath.string());

    auto* bus = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    EXPECT_DOUBLE_EQ(bus->getVoltage(), 1.0);
    EXPECT_DOUBLE_EQ(bus->get("vtarget"), 1.05);
    EXPECT_DOUBLE_EQ(bus->get("vmax"), 1.1);
    EXPECT_DOUBLE_EQ(bus->get("vmin"), 0.9);

    griddyn::ReaderInfo readerInfo;
    griddyn::addFlags(readerInfo, "use_bus_voltage_targets");
    auto busTargetGds = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(busTargetGds, filePath.string(), &readerInfo);
    auto* busTargetBus = dynamic_cast<griddyn::GridBus*>(busTargetGds->findByUserID("bus", 1));
    ASSERT_NE(busTargetBus, nullptr);
    EXPECT_DOUBLE_EQ(busTargetBus->getVoltage(), 1.0);
    EXPECT_DOUBLE_EQ(busTargetBus->get("vtarget"), 1.0);

    auto* link = dynamic_cast<griddyn::AcLine*>(gds->findByUserID("link", 1));
    ASSERT_NE(link, nullptr);
    EXPECT_NEAR(link->get("minangle"), -2.0 * griddyn::kPI, 1.0e-6);
    EXPECT_NEAR(link->get("maxangle"), 2.0 * griddyn::kPI, 1.0e-6);

    auto* oneSidedLink = dynamic_cast<griddyn::AcLine*>(gds->findByUserID("link", 2));
    ASSERT_NE(oneSidedLink, nullptr);
    EXPECT_NEAR(oneSidedLink->get("minangle"), -30.0 * griddyn::kPI / 180.0, 1.0e-6);
    EXPECT_NEAR(oneSidedLink->get("maxangle"), 0.0, 1.0e-12);

    std::error_code removeError;
    std::filesystem::remove(filePath, removeError);
}

TEST(ExampleReaderTests, MatPowerOutOfServiceBranchesAreDisabled)
{
    const auto filePath =
        std::filesystem::temp_directory_path() / "griddyn_matpower_out_of_service_branch.m";
    {
        std::ofstream output(filePath);
        ASSERT_TRUE(output.is_open());
        output << "function mpc = griddyn_matpower_out_of_service_branch\n"
                  "mpc.version = '2';\n"
                  "mpc.baseMVA = 100;\n"
                  "mpc.bus = [\n"
                  "1 3 0 0 0 0 1 1.0200 0.0000 230 1 1.1000 0.9000;\n"
                  "2 1 10 2 0 0 1 0.9800 -1.0000 230 1 1.1000 0.9000;\n"
                  "3 4 0 0 0 0 1 1.0000 0.0000 230 1 1.1000 0.9000;\n"
                  "];\n"
                  "mpc.gen = [\n"
                  "1 10 0 50 -50 1.0200 100 1 50 0;\n"
                  "];\n"
                  "mpc.branch = [\n"
                  "1 2 0.01 0.05 0.01 100 100 100 0 0 1 0 0;\n"
                  "2 3 0.02 0.06 0.01 100 100 100 0 0 0 0 0;\n"
                  "];\n";
    }

    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(gds, filePath.string());

    auto* isolatedBus = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", 3));
    ASSERT_NE(isolatedBus, nullptr);
    EXPECT_FALSE(isolatedBus->isEnabled());

    auto* inServiceBranch = dynamic_cast<griddyn::AcLine*>(gds->findByUserID("link", 1));
    ASSERT_NE(inServiceBranch, nullptr);
    EXPECT_TRUE(inServiceBranch->isEnabled());

    auto* outOfServiceBranch = dynamic_cast<griddyn::AcLine*>(gds->findByUserID("link", 2));
    ASSERT_NE(outOfServiceBranch, nullptr);
    EXPECT_FALSE(outOfServiceBranch->isEnabled());

    std::error_code removeError;
    std::filesystem::remove(filePath, removeError);
}

TEST(ExampleReaderTests, PyPowerVoltageTargetPolicies)
{
    const auto filePath =
        std::filesystem::temp_directory_path() / "griddyn_pypower_voltage_angle_limits.py";
    {
        std::ofstream output(filePath);
        ASSERT_TRUE(output.is_open());
        output << "from numpy import array\n"
                  "ppc = {}\n"
                  "ppc['baseMVA'] = 100\n"
                  "ppc['bus'] = array([\n"
                  "[1, 2, 0, 0, 0, 0, 1, 1.0000, 0.0000, 230, 1, 1.1000, 0.9000],\n"
                  "[2, 1, 10, 2, 0, 0, 1, 0.9800, -1.0000, 230, 1, 1.1000, 0.9000]\n"
                  "])\n"
                  "ppc['gen'] = array([\n"
                  "[1, 10, 3, 50, -20, 1.0500, 100, 1, 50, 0]\n"
                  "])\n"
                  "ppc['branch'] = array([\n"
                  "[1, 2, 0.01, 0.05, 0.01, 100, 100, 100, 0, 0, 1, 0, 0],\n"
                  "[1, 2, 0.02, 0.06, 0.01, 100, 100, 100, 0, 0, 1, -30, 0]\n"
                  "])\n";
    }

    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(gds, filePath.string());

    auto* bus = dynamic_cast<griddyn::GridBus*>(gds->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    EXPECT_DOUBLE_EQ(bus->getVoltage(), 1.0);
    EXPECT_DOUBLE_EQ(bus->get("vtarget"), 1.05);
    EXPECT_DOUBLE_EQ(bus->get("vmax"), 1.1);
    EXPECT_DOUBLE_EQ(bus->get("vmin"), 0.9);

    griddyn::ReaderInfo readerInfo;
    griddyn::addFlags(readerInfo, "use_bus_voltage_targets");
    auto busTargetGds = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(busTargetGds, filePath.string(), &readerInfo);
    auto* busTargetBus = dynamic_cast<griddyn::GridBus*>(busTargetGds->findByUserID("bus", 1));
    ASSERT_NE(busTargetBus, nullptr);
    EXPECT_DOUBLE_EQ(busTargetBus->getVoltage(), 1.0);
    EXPECT_DOUBLE_EQ(busTargetBus->get("vtarget"), 1.0);

    auto* link = dynamic_cast<griddyn::AcLine*>(gds->findByUserID("link", 1));
    ASSERT_NE(link, nullptr);
    EXPECT_NEAR(link->get("minangle"), -2.0 * griddyn::kPI, 1.0e-6);
    EXPECT_NEAR(link->get("maxangle"), 2.0 * griddyn::kPI, 1.0e-6);

    auto* oneSidedLink = dynamic_cast<griddyn::AcLine*>(gds->findByUserID("link", 2));
    ASSERT_NE(oneSidedLink, nullptr);
    EXPECT_NEAR(oneSidedLink->get("minangle"), -30.0 * griddyn::kPI / 180.0, 1.0e-6);
    EXPECT_NEAR(oneSidedLink->get("maxangle"), 0.0, 1.0e-12);

    std::error_code removeError;
    std::filesystem::remove(filePath, removeError);
}

TEST(ExampleReaderTests, LoadDynamicImportExampleWithoutRunningDynamics)
{
    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    const auto filePath = makeExamplePath("179busDynamicTest.xml");

    ASSERT_TRUE(std::filesystem::exists(filePath));
    griddyn::loadFile(gds, filePath.string());

    ASSERT_EQ(gds->currentProcessState(), griddyn::GridDynSimulation::GridState::STARTUP);
    EXPECT_EQ(gds->getInt("totalbuscount"), 179);
    EXPECT_EQ(gds->getInt("totallinkcount"), 263);
    EXPECT_EQ(gds->getInt("gencount"), 29);
    EXPECT_EQ(gds->getInt("loadcount"), 144);
}

TEST(ExampleReaderTests, LoadPyPowerCase)
{
    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    const auto filePath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "pypower_tests" / "case2.py";

    ASSERT_TRUE(std::filesystem::exists(filePath));
    griddyn::loadFile(gds, filePath.string());

    EXPECT_DOUBLE_EQ(gds->get("basepower", units::MW), 100.0);
    EXPECT_EQ(gds->getInt("totalbuscount"), 2);
    EXPECT_EQ(gds->getInt("totallinkcount"), 1);
    EXPECT_EQ(gds->getInt("gencount"), 1);
    EXPECT_EQ(gds->getInt("loadcount"), 1);
}

TEST(ExampleReaderTests, PyPowerParsesCompleteIdentifiersAndPreservesPermissiveFields)
{
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    const auto filePath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "pypower_tests" / "numeric_fields.py";
    ASSERT_NO_THROW(griddyn::loadFile(simulation, filePath.string()));

    EXPECT_DOUBLE_EQ(simulation->get("basepower", units::MW), 125.0);
    EXPECT_EQ(simulation->getInt("totalbuscount"), 2);
    EXPECT_EQ(simulation->getInt("totallinkcount"), 1);
    const auto* source = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
    const auto* demand = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
    ASSERT_NE(source, nullptr);
    ASSERT_NE(demand, nullptr);
    const auto* link = dynamic_cast<griddyn::AcLine*>(simulation->findByUserID("link", 1));
    ASSERT_NE(link, nullptr);
    EXPECT_EQ(link->getBus(1), source);
    EXPECT_EQ(link->getBus(2), demand);
    EXPECT_DOUBLE_EQ(link->get("r"), 0.012);
    const auto* load = demand->getLoad(0);
    ASSERT_NE(load, nullptr);
    EXPECT_DOUBLE_EQ(load->get("p", units::MW), 12.5);
    EXPECT_DOUBLE_EQ(load->get("q", units::MVAR), 0.0);
}

TEST(ExampleReaderTests, LoadAndSolvePsatDynamicModel)
{
    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    const auto filePath = makeMatlabTestPath("d_009_fault_mdl.m");

    ASSERT_TRUE(std::filesystem::exists(filePath));
    griddyn::loadFile(gds, filePath.string());

    EXPECT_EQ(gds->getInt("totalbuscount"), 9);
    EXPECT_EQ(gds->getInt("gencount"), 3);
    auto* firstGenerator = gds->findByUserID("gen", 1);
    ASSERT_NE(firstGenerator, nullptr);
    ASSERT_NE(firstGenerator->find("genmodel"), nullptr);
    ASSERT_EQ(gds->pFlowInitialize(), 0);
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_EQ(gds->currentProcessState(),
              griddyn::GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    ASSERT_EQ(gds->dynInitialize(), 0);
    EXPECT_EQ(gds->currentProcessState(),
              griddyn::GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
    ASSERT_TRUE(gds->hasDynamics());
    EXPECT_EQ(gds->run(0.1), 0);
}

TEST(ExampleReaderTests, LoadAndInitializePsatDetailedModels)
{
    auto gds = std::make_unique<griddyn::GridDynSimulation>();
    const auto filePath = makeMatlabTestPath("d_014_dyn_mdl.m");

    ASSERT_TRUE(std::filesystem::exists(filePath));
    griddyn::loadFile(gds, filePath.string());

    EXPECT_EQ(gds->getInt("totalbuscount"), 14);
    EXPECT_EQ(gds->getInt("gencount"), 5);
    auto* firstGenerator = gds->findByUserID("gen", 1);
    ASSERT_NE(firstGenerator, nullptr);
    ASSERT_NE(firstGenerator->find("genmodel"), nullptr);
    ASSERT_NE(firstGenerator->find("exciter"), nullptr);
    ASSERT_EQ(gds->pFlowInitialize(), 0);
    ASSERT_EQ(gds->powerflow(), 0);
    ASSERT_EQ(gds->dynInitialize(), 0);
    EXPECT_TRUE(gds->hasDynamics());
}

TEST(ExampleReaderTests, ExportPyPowerRoundTrip)
{
    const auto source = makeMatlabTestPath("case9.m");
    const auto exported = std::filesystem::temp_directory_path() / "griddyn_pypower_roundtrip.py";
    auto original = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(original, source.string());
    griddyn::stringVec warnings;
    ASSERT_TRUE(griddyn::savePyPowerCase(original.get(), exported.string(), &warnings));
    EXPECT_TRUE(warnings.empty());
    auto imported = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(imported, exported.string());
    EXPECT_EQ(imported->getInt("totalbuscount"), original->getInt("totalbuscount"));
    EXPECT_EQ(imported->getInt("totallinkcount"), original->getInt("totallinkcount"));
    EXPECT_EQ(imported->getInt("gencount"), original->getInt("gencount"));
    EXPECT_EQ(imported->getInt("loadcount"), original->getInt("loadcount"));
    std::filesystem::remove(exported);
}

TEST(ExampleReaderTests, ExportPyPowerInputToRawRoundTrip)
{
    const auto source =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "pypower_tests" / "case2.py";
    const auto exported =
        std::filesystem::temp_directory_path() / "griddyn_pypower_to_raw_roundtrip.raw";
    auto original = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(original, source.string());

    griddyn::stringVec warnings;
    ASSERT_TRUE(griddyn::saveNetworkCaseByExtension(original.get(), exported.string(), &warnings))
        << (warnings.empty() ? "RAW export failed" : warnings.front());
    EXPECT_TRUE(warnings.empty());

    auto imported = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(imported, exported.string());
    EXPECT_EQ(imported->getInt("totalbuscount"), original->getInt("totalbuscount"));
    EXPECT_EQ(imported->getInt("totallinkcount"), original->getInt("totallinkcount"));
    EXPECT_EQ(imported->getInt("gencount"), original->getInt("gencount"));
    EXPECT_EQ(imported->getInt("loadcount"), original->getInt("loadcount"));
    EXPECT_DOUBLE_EQ(imported->get("basepower"), original->get("basepower"));
    EXPECT_DOUBLE_EQ(imported->get("basefrequency", units::Hz), 60.0);

    ASSERT_EQ(original->pFlowInitialize(), 0);
    ASSERT_EQ(original->powerflow(), 0);
    ASSERT_EQ(imported->pFlowInitialize(), 0);
    ASSERT_EQ(imported->powerflow(), 0);
    for (index_t busIndex = 1; busIndex <= original->getInt("totalbuscount"); ++busIndex) {
        const auto* originalBus =
            dynamic_cast<const griddyn::GridBus*>(original->findByUserID("bus", busIndex));
        const auto* importedBus =
            dynamic_cast<const griddyn::GridBus*>(imported->findByUserID("bus", busIndex));
        ASSERT_NE(originalBus, nullptr);
        ASSERT_NE(importedBus, nullptr);
        EXPECT_NEAR(importedBus->getVoltage(), originalBus->getVoltage(), 1.0e-8);
        EXPECT_NEAR(importedBus->getAngle(), originalBus->getAngle(), 1.0e-8);
    }

    std::filesystem::remove(exported);
}

TEST(ExampleReaderTests, ExportMatPowerRoundTrip)
{
    const auto source = makeMatlabTestPath("case9.m");
    const auto exported = std::filesystem::temp_directory_path() / "griddyn_matpower_roundtrip.m";
    auto original = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(original, source.string());
    griddyn::stringVec warnings;
    ASSERT_TRUE(griddyn::saveMatPowerCase(original.get(), exported.string(), &warnings));
    EXPECT_TRUE(warnings.empty());
    auto imported = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(imported, exported.string());
    EXPECT_EQ(imported->getInt("totalbuscount"), original->getInt("totalbuscount"));
    EXPECT_EQ(imported->getInt("totallinkcount"), original->getInt("totallinkcount"));
    EXPECT_EQ(imported->getInt("gencount"), original->getInt("gencount"));
    EXPECT_EQ(imported->getInt("loadcount"), original->getInt("loadcount"));
    ASSERT_EQ(imported->pFlowInitialize(), 0);
    EXPECT_EQ(imported->powerflow(), 0);
    EXPECT_EQ(imported->currentProcessState(),
              griddyn::GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    std::filesystem::remove(exported);
}

TEST(ExampleReaderTests, ExportRawRoundTripByExtension)
{
    const auto source = makeMatlabTestPath("case9.m");
    const auto exported = std::filesystem::temp_directory_path() / "griddyn_raw_roundtrip.raw";
    auto original = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(original, source.string());
    original->set("basefrequency", 50.0, units::Hz);

    ASSERT_TRUE(griddyn::isNetworkCaseOutputFile(exported.string()));
    griddyn::stringVec warnings;
    ASSERT_TRUE(griddyn::saveNetworkCaseByExtension(original.get(), exported.string(), &warnings))
        << (warnings.empty() ? "RAW export failed" : warnings.front());
    EXPECT_TRUE(warnings.empty());

    auto imported = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(imported, exported.string());
    EXPECT_EQ(imported->getInt("totalbuscount"), original->getInt("totalbuscount"));
    EXPECT_EQ(imported->getInt("totallinkcount"), original->getInt("totallinkcount"));
    EXPECT_EQ(imported->getInt("gencount"), original->getInt("gencount"));
    EXPECT_EQ(imported->getInt("loadcount"), original->getInt("loadcount"));
    EXPECT_DOUBLE_EQ(imported->get("basepower"), original->get("basepower"));
    EXPECT_DOUBLE_EQ(imported->get("basefrequency", units::Hz), 50.0);

    for (index_t busIndex = 1; busIndex <= original->getInt("totalbuscount"); ++busIndex) {
        auto* originalBus =
            dynamic_cast<griddyn::GridBus*>(original->findByUserID("bus", busIndex));
        auto* importedBus =
            dynamic_cast<griddyn::GridBus*>(imported->findByUserID("bus", busIndex));
        ASSERT_NE(originalBus, nullptr);
        ASSERT_NE(importedBus, nullptr);
        EXPECT_EQ(importedBus->getBusType(), originalBus->getBusType());
        EXPECT_DOUBLE_EQ(importedBus->get("basevoltage"), originalBus->get("basevoltage"));
        EXPECT_EQ(importedBus->getInt("gencount"), originalBus->getInt("gencount"));
        EXPECT_EQ(importedBus->getInt("loadcount"), originalBus->getInt("loadcount"));
    }

    for (index_t linkIndex = 1; linkIndex <= original->getInt("totallinkcount"); ++linkIndex) {
        auto* originalLink =
            dynamic_cast<griddyn::AcLine*>(original->findByUserID("link", linkIndex));
        auto* importedLink =
            dynamic_cast<griddyn::AcLine*>(imported->findByUserID("link", linkIndex));
        ASSERT_NE(originalLink, nullptr);
        ASSERT_NE(importedLink, nullptr);
        EXPECT_EQ(importedLink->getBus(1)->getUserID(), originalLink->getBus(1)->getUserID());
        EXPECT_EQ(importedLink->getBus(2)->getUserID(), originalLink->getBus(2)->getUserID());
        EXPECT_DOUBLE_EQ(importedLink->get("r"), originalLink->get("r"));
        EXPECT_DOUBLE_EQ(importedLink->get("x"), originalLink->get("x"));
        EXPECT_DOUBLE_EQ(importedLink->get("b"), originalLink->get("b"));
    }

    ASSERT_EQ(original->pFlowInitialize(), 0);
    ASSERT_EQ(original->powerflow(), 0);
    ASSERT_EQ(imported->pFlowInitialize(), 0);
    ASSERT_EQ(imported->powerflow(), 0);
    for (index_t busIndex = 1; busIndex <= original->getInt("totalbuscount"); ++busIndex) {
        const auto* originalBus =
            dynamic_cast<const griddyn::GridBus*>(original->findByUserID("bus", busIndex));
        const auto* importedBus =
            dynamic_cast<const griddyn::GridBus*>(imported->findByUserID("bus", busIndex));
        ASSERT_NE(originalBus, nullptr);
        ASSERT_NE(importedBus, nullptr);
        EXPECT_NEAR(importedBus->getVoltage(), originalBus->getVoltage(), 1.0e-8);
        EXPECT_NEAR(importedBus->getAngle(), originalBus->getAngle(), 1.0e-8);
    }

    std::filesystem::remove(exported);
}

TEST(ExampleReaderTests, ExportRawRemoteRegulationAndInterAreaTransfers)
{
    const auto exported =
        std::filesystem::temp_directory_path() / "griddyn_raw_remote_roundtrip.raw";
    const auto inputDir = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "input_tests";
    for (const auto* source : {"raw_remote_voltage_group.raw", "raw_interarea_transfer.raw"}) {
        SCOPED_TRACE(source);
        auto original = std::make_unique<griddyn::GridDynSimulation>();
        griddyn::loadFile(original, (inputDir / source).string());
        griddyn::stringVec warnings;
        ASSERT_TRUE(griddyn::saveRawCase(original.get(), exported.string(), &warnings));
        auto imported = std::make_unique<griddyn::GridDynSimulation>();
        griddyn::loadFile(imported, exported.string());
        std::filesystem::remove(exported);
        EXPECT_EQ(imported->getInt("totalbuscount"), original->getInt("totalbuscount"));
        EXPECT_EQ(imported->getInt("gencount"), original->getInt("gencount"));
        if (!original->getInterAreaTransfers().empty()) {
            const auto& transfers = imported->getInterAreaTransfers();
            ASSERT_EQ(transfers.size(), 1U);
            EXPECT_EQ(transfers.front().fromAreaID, 1);
            EXPECT_EQ(transfers.front().toAreaID, 2);
            EXPECT_EQ(transfers.front().transferID, "T1");
            EXPECT_DOUBLE_EQ(transfers.front().scheduledMW, -37.5);
        } else {
            for (index_t busNumber : {3, 4}) {
                auto* originalBus =
                    dynamic_cast<griddyn::GridBus*>(original->findByUserID("bus", busNumber));
                auto* importedBus =
                    dynamic_cast<griddyn::GridBus*>(imported->findByUserID("bus", busNumber));
                ASSERT_NE(originalBus, nullptr);
                ASSERT_NE(importedBus, nullptr);
                ASSERT_EQ(importedBus->getInt("gencount"), originalBus->getInt("gencount"));
                for (index_t index = 0; index < originalBus->getInt("gencount"); ++index) {
                    const auto* expected = originalBus->getGen(index);
                    const auto* actual = importedBus->getGen(index);
                    EXPECT_NEAR(actual->get("vcontrolfrac"), expected->get("vcontrolfrac"), 1e-12);
                    EXPECT_NEAR(actual->get("vtarget"), expected->get("vtarget"), 1e-12);
                }
            }
            auto* regulated = dynamic_cast<griddyn::AcBus*>(imported->findByUserID("bus", 2));
            ASSERT_NE(regulated, nullptr);
            ASSERT_EQ(imported->pFlowInitialize(), 0);
            EXPECT_EQ(regulated->voltageControlCount(), 3);
        }
    }
}

TEST(ExampleReaderTests, ExportRawTransformerRetainsTapAndMagnetizingAdmittance)
{
    const auto source = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "input_tests" /
        "raw_transformer_magnetizing.raw";
    const auto exported =
        std::filesystem::temp_directory_path() / "griddyn_raw_transformer_roundtrip.raw";
    auto original = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(original, source.string());
    auto* transformer = dynamic_cast<griddyn::AcLine*>(original->getLink(0));
    ASSERT_NE(transformer, nullptr);
    transformer->set("tap", 1.05);
    transformer->set("tapangle", 5.0, units::deg);
    griddyn::stringVec warnings;
    ASSERT_TRUE(griddyn::saveRawCase(original.get(), exported.string(), &warnings));
    auto imported = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(imported, exported.string());
    std::filesystem::remove(exported);
    ASSERT_EQ(imported->getInt("totallinkcount"), original->getInt("totallinkcount"));
    std::vector<griddyn::Link*> importedLinks;
    imported->getLinkVector(importedLinks);
    ASSERT_EQ(importedLinks.size(), 2U);
    for (index_t index = 0; index < 2; ++index) {
        auto* originalLink = dynamic_cast<griddyn::AcLine*>(original->getLink(index));
        ASSERT_NE(originalLink, nullptr);
        const auto match = std::ranges::find_if(importedLinks, [originalLink](const auto* link) {
            return link->getBus(1)->getUserID() == originalLink->getBus(1)->getUserID() &&
                link->getBus(2)->getUserID() == originalLink->getBus(2)->getUserID();
        });
        ASSERT_NE(match, importedLinks.end());
        auto* importedLink = dynamic_cast<griddyn::AcLine*>(*match);
        ASSERT_NE(importedLink, nullptr);
        for (const auto* field : {"r", "x", "tap", "tapangle", "g1", "b1"}) {
            EXPECT_NEAR(importedLink->get(field), originalLink->get(field), 1.0e-10) << field;
        }
    }
}

TEST(ExampleReaderTests, ExportWarningsForUnsupportedNetworkElements)
{
    griddyn::GridDynSimulation simulation;
    const auto rawOutput = std::filesystem::temp_directory_path() / "griddyn_export_warning.raw";
    const auto pyOutput = std::filesystem::temp_directory_path() / "griddyn_export_warning.py";
    griddyn::stringVec warnings;
    EXPECT_FALSE(griddyn::saveRawCase(nullptr, rawOutput.string(), &warnings));
    EXPECT_FALSE(griddyn::saveRawCase(&simulation, rawOutput.string(), &warnings));
    EXPECT_FALSE(griddyn::savePyPowerCase(&simulation, pyOutput.string(), &warnings));
    auto* firstBus = new griddyn::AcBus("first");
    auto* secondBus = new griddyn::AcBus("second");
    auto* dcBus = new griddyn::DcBus("standaloneDC");
    simulation.add(firstBus);
    simulation.add(secondBus);
    simulation.add(dcBus);
    firstBus->setUserID(1);
    secondBus->setUserID(1);
    auto* load = new griddyn::ZipLoad("currentLoad");
    load->set("p", 0.2);
    load->set("ip", 0.1);
    firstBus->add(load);
    auto* unsupported = new griddyn::links::DcLink(0.01, 0.01);
    unsupported->updateBus(dcBus, 1);
    auto* otherDc = new griddyn::DcBus("otherDC");
    simulation.add(otherDc);
    unsupported->updateBus(otherDc, 2);
    simulation.add(unsupported);
    ASSERT_TRUE(griddyn::savePyPowerCase(&simulation, pyOutput.string(), &warnings));
    EXPECT_TRUE(std::ranges::any_of(warnings, [](const auto& warning) {
        return warning.find("constant-current") != std::string::npos;
    }));
    EXPECT_TRUE(std::ranges::any_of(warnings, [](const auto& warning) {
        return warning.find("standalone DC bus") != std::string::npos;
    }));
    EXPECT_TRUE(std::ranges::any_of(warnings, [](const auto& warning) {
        return warning.find("unique bus ID") != std::string::npos;
    }));
    auto importedPy = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(importedPy, pyOutput.string());
    EXPECT_EQ(importedPy->getInt("totalbuscount"), 2);
    EXPECT_EQ(importedPy->getInt("totallinkcount"), 0);
    ASSERT_TRUE(griddyn::saveRawCase(&simulation, rawOutput.string(), &warnings));
    EXPECT_TRUE(std::ranges::any_of(warnings, [](const auto& warning) {
        return warning.find("unique RAW bus number") != std::string::npos;
    }));
    EXPECT_TRUE(std::ranges::any_of(warnings, [](const auto& warning) {
        return warning.find("no supported RAW representation") != std::string::npos;
    }));
    std::filesystem::remove(pyOutput);
    std::filesystem::remove(rawOutput);
}

TEST(ExampleReaderTests, ExportActivsG500ToRawRoundTripPreservesPowerFlow)
{
    const auto source = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "texas_am" / "ACTIVSg500" /
        "ACTIVSg500.RAW";
    const auto exported =
        std::filesystem::temp_directory_path() / "griddyn_activsg500_raw_roundtrip.raw";
    auto original = std::make_unique<griddyn::GridDynSimulation>();
    original->consolePrintLevel = griddyn::PrintLevel::NO_PRINT;
    ASSERT_TRUE(std::filesystem::exists(source));
    griddyn::loadFile(original, source.string());

    EXPECT_EQ(original->getInt("totalbuscount"), 500);
    EXPECT_EQ(original->getInt("totallinkcount"), 597);
    EXPECT_EQ(original->getInt("gencount"), 90);
    EXPECT_EQ(original->getInt("loadcount"), 221);

    griddyn::stringVec warnings;
    ASSERT_TRUE(griddyn::saveNetworkCaseByExtension(original.get(), exported.string(), &warnings))
        << (warnings.empty() ? "RAW export failed" : warnings.front());
    std::string warningTrace;
    for (const auto& warning : warnings) {
        warningTrace.append("\n").append(warning);
    }
    SCOPED_TRACE(warningTrace);

    auto imported = std::make_unique<griddyn::GridDynSimulation>();
    imported->consolePrintLevel = griddyn::PrintLevel::NO_PRINT;
    griddyn::loadFile(imported, exported.string());
    EXPECT_EQ(imported->getInt("totalbuscount"), original->getInt("totalbuscount"));
    EXPECT_EQ(imported->getInt("totallinkcount"), original->getInt("totallinkcount"));
    EXPECT_EQ(imported->getInt("gencount"), original->getInt("gencount"));
    EXPECT_EQ(imported->getInt("loadcount"), original->getInt("loadcount"));
    EXPECT_DOUBLE_EQ(imported->get("basepower"), original->get("basepower"));

    for (index_t busNumber = 1; busNumber <= original->getInt("totalbuscount"); ++busNumber) {
        const auto* originalBus =
            dynamic_cast<const griddyn::GridBus*>(original->findByUserID("bus", busNumber));
        const auto* importedBus =
            dynamic_cast<const griddyn::GridBus*>(imported->findByUserID("bus", busNumber));
        ASSERT_NE(originalBus, nullptr);
        ASSERT_NE(importedBus, nullptr);
        EXPECT_EQ(importedBus->getBusType(), originalBus->getBusType());
        EXPECT_DOUBLE_EQ(importedBus->get("basevoltage"), originalBus->get("basevoltage"));
        EXPECT_NEAR(importedBus->getVoltage(), originalBus->getVoltage(), 1.0e-8);
        EXPECT_NEAR(importedBus->getAngle(), originalBus->getAngle(), 1.0e-8);
    }

    ASSERT_EQ(original->pFlowInitialize(), 0);
    ASSERT_EQ(imported->pFlowInitialize(), 0);
    ASSERT_EQ(original->powerflow(), 0);
    ASSERT_EQ(imported->powerflow(), 0);
    for (index_t busNumber = 1; busNumber <= original->getInt("totalbuscount"); ++busNumber) {
        const auto* originalBus =
            dynamic_cast<const griddyn::GridBus*>(original->findByUserID("bus", busNumber));
        const auto* importedBus =
            dynamic_cast<const griddyn::GridBus*>(imported->findByUserID("bus", busNumber));
        ASSERT_NE(originalBus, nullptr);
        ASSERT_NE(importedBus, nullptr);
        EXPECT_NEAR(importedBus->getVoltage(), originalBus->getVoltage(), 1.0e-6);
        EXPECT_NEAR(importedBus->getAngle(), originalBus->getAngle(), 1.0e-6);
        EXPECT_EQ(importedBus->getInt("gencount"), originalBus->getInt("gencount"));
        for (index_t generatorIndex = 0;
             generatorIndex < static_cast<index_t>(originalBus->getInt("gencount"));
             ++generatorIndex) {
            const auto* originalGenerator = originalBus->getGen(generatorIndex);
            const auto* importedGenerator = importedBus->getGen(generatorIndex);
            ASSERT_NE(originalGenerator, nullptr);
            ASSERT_NE(importedGenerator, nullptr);
            EXPECT_NEAR(importedGenerator->getRealPower(),
                        originalGenerator->getRealPower(),
                        1.0e-6);
            EXPECT_NEAR(importedGenerator->getReactivePower(),
                        originalGenerator->getReactivePower(),
                        1.0e-6);
        }
        EXPECT_EQ(importedBus->getInt("loadcount"), originalBus->getInt("loadcount"));
        for (index_t loadIndex = 0;
             loadIndex < static_cast<index_t>(originalBus->getInt("loadcount"));
             ++loadIndex) {
            const auto* originalLoad = originalBus->getLoad(loadIndex);
            const auto* importedLoad = importedBus->getLoad(loadIndex);
            ASSERT_NE(originalLoad, nullptr);
            ASSERT_NE(importedLoad, nullptr);
            EXPECT_NEAR(importedLoad->getRealPower(), originalLoad->getRealPower(), 1.0e-6);
            EXPECT_NEAR(importedLoad->getReactivePower(), originalLoad->getReactivePower(), 1.0e-6);
        }
    }

    std::filesystem::remove(exported);
}

TEST(ExampleReaderTests, MapsExpandedUelOelModelsFromDyrAndDyd)
{
    const auto directory = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests";
    for (const auto* name : {"ieee14_uel_oel.dyr", "ieee14_uel_oel.dyd"}) {
        SCOPED_TRACE(name);
        auto simulation = std::make_unique<griddyn::GridDynSimulation>();
        griddyn::loadFile(simulation, (directory / "ieee14.raw").string());
        griddyn::loadFile(simulation, (directory / "ieee14_genrou.dyr").string());
        griddyn::loadFile(simulation, (directory / "ieee14_exst1.dyr").string());
        griddyn::loadFile(simulation, (directory / "ieee14_scrx.dyr").string());
        griddyn::loadFile(simulation, (directory / "ieee14_exac1.dyr").string());
        auto* bus1 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
        auto* bus2 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
        auto* bus3 = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 3));
        ASSERT_NE(bus1, nullptr);
        ASSERT_NE(bus2, nullptr);
        ASSERT_NE(bus3, nullptr);
        bus1->getGen(0)->set("mbase", 250.0, units::MVAR);
        const double expectedQref = bus1->getGen(0)->get("qmax", units::MVAR) / 250.0;
        ASSERT_NO_THROW(griddyn::loadFile(simulation, (directory / name).string()));
        auto* oel4c =
            dynamic_cast<griddyn::limiters::ExcitationLimiterOEL4C*>(bus1->getGen(0)->find("oel"));
        auto* oel3c =
            dynamic_cast<griddyn::limiters::ExcitationLimiterOEL3C*>(bus2->getGen(0)->find("oel"));
        auto* uel1 =
            dynamic_cast<griddyn::limiters::ExcitationLimiterUEL1*>(bus2->getGen(0)->find("uel"));
        auto* uel2c =
            dynamic_cast<griddyn::limiters::ExcitationLimiterUEL2C*>(bus3->getGen(0)->find("uel"));
        ASSERT_NE(oel4c, nullptr);
        ASSERT_NE(oel3c, nullptr);
        ASSERT_NE(uel1, nullptr);
        ASSERT_NE(uel2c, nullptr);
        EXPECT_DOUBLE_EQ(oel4c->get("qref"), expectedQref);
        EXPECT_DOUBLE_EQ(oel3c->get("oelinput"), 2.0);
        EXPECT_DOUBLE_EQ(uel1->get("kuf"), 0.4);
        EXPECT_DOUBLE_EQ(uel2c->get("sw1"), 2.0);
        EXPECT_DOUBLE_EQ(uel2c->get("tqref"), 0.07);
        EXPECT_DOUBLE_EQ(uel2c->get("q2"), -0.2);
        bus3->getGen(0)->add(new griddyn::exciters::ExciterEXST1());
        ASSERT_EQ(simulation->dynInitialize(), 0);
        EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        for (const auto& mode :
             {griddyn::cDaeSolverMode, griddyn::cDynDiffSolverMode, griddyn::cDynAlgSolverMode}) {
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
        }
        EXPECT_EQ(simulation->run(0.05), 0);
        // Move the controls into their unsaturated active regions so the host
        // check includes VF/VFE feedback through the exciter and machine.
        uel1->set("kur", 0.1);
        uel1->set("kuc", 0.0);
        uel1->set("kul", 0.2);
        for (const auto& mode : {griddyn::cDaeSolverMode, griddyn::cDynDiffSolverMode}) {
            auto solver = simulation->getSolverInterface(mode);
            simulation->getSolverReady(solver);
            const auto& activeMode = solver->getSolverMode();
            auto* states = solver->stateData();
            const auto uel1Offset = uel1->getOffsets(activeMode).diffOffset;
            states[uel1Offset] = 0.2;
            states[uel1Offset + 1] = 0.15;
            states[uel1Offset + 2] = 0.1;
            const auto uel2Offset = uel2c->getOffsets(activeMode).diffOffset;
            states[uel2Offset] = 0.03;
            states[uel2Offset + 4] = states[uel2Offset + 2] + 0.2;
            states[uel2Offset + 7] = 0.15;
            states[uel2Offset + 8] = 0.1;
            const auto oel3Offset = oel3c->getOffsets(activeMode).diffOffset;
            states[oel3Offset] = 1.2;
            states[oel3Offset + 1] = -0.2;
            griddyn::StateData activeData(simulation->getSimulationTime(), states);
            activeData.stateSize = solver->size();
            oel3c->rootCheck({}, activeData, activeMode, griddyn::CheckLevel::FULL_CHECK);
        }
        for (const auto selector : {0, 1, 2}) {
            oel3c->set("oelinput", selector);
            for (const auto filterTime : {0.0, 0.02}) {
                oel3c->set("tf", filterTime);
                for (const auto& mode : {griddyn::cDaeSolverMode,
                                         griddyn::cDynDiffSolverMode,
                                         griddyn::cDynAlgSolverMode}) {
                    EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0)
                        << "OELInput " << selector << " TF " << filterTime;
                }
            }
        }
    }
}

TEST(ExampleReaderTests, Oel3cImplicitPickupAndRecoverySwitchThroughZero)
{
    const auto directory = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests";
    for (const auto selector : {0, 1, 2}) {
        SCOPED_TRACE(selector);
        auto simulation = std::make_unique<griddyn::GridDynSimulation>();
        for (const auto* name : {"ieee14.raw", "ieee14_genrou.dyr", "ieee14_exac1.dyr"}) {
            griddyn::loadFile(simulation, (directory / name).string());
        }
        auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 2));
        ASSERT_NE(bus, nullptr);
        auto* limiter = new griddyn::limiters::ExcitationLimiterOEL3C();
        limiter->set("oelinput", selector);
        limiter->set("itfpu", 0.01);
        limiter->set("k1", 2.0);
        limiter->set("koel", 0.02);
        limiter->set("toel", 1.0);
        limiter->set("kpoel", 0.1);
        bus->getGen(0)->add(limiter);
        ASSERT_EQ(simulation->dynInitialize(), 0);
        ASSERT_EQ(simulation->run(0.1), 0);
        EXPECT_LT(limiter->getStates()[2], 0.0);
        EXPECT_GT(limiter->getOutput(), 0.0);
        EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        // Release the overload, cross the proportional-switch root, and
        // continue integration on the inactive side of zero.
        limiter->set("itfpu", 10.0);
        ASSERT_EQ(simulation->run(0.3), 0);
        EXPECT_GT(limiter->getStates()[2], 0.0);
        EXPECT_NEAR(limiter->getOutput(), 0.0, 1e-10);
        EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    }
}

TEST(ExampleReaderTests, RejectsMalformedUelOelRecordsBeforeReplacingControllers)
{
    const auto directory = std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests";
    struct Record {
        std::string_view model;
        std::string_view payload;
    };
    const std::array cases{
        Record{.model = "OEL4C", .payload = "0.1 0.2 1 1"},
        Record{.model = "OEL4C", .payload = "0.1junk 0.2 1 1 -1"},
        Record{.model = "OEL4C", .payload = "0.1 0.2 1 1 -1 extra=1"},
        Record{.model = "OEL4C", .payload = "0.1 0.2 nan 1 -1"},
        Record{.model = "OEL4C", .payload = "0.1 0.2 1e400 1 -1"},
        Record{.model = "OEL4C", .payload = "0.1 -0.2 1 1 -1"},
        Record{.model = "OEL3C", .payload = "3 1.05 1 0.02 2 1 24 1 .66 -1 0 -1"},
        Record{.model = "OEL3C", .payload = "0 1.05 1 0.02 1.5 1 24 1 .66 -1 0 -1"},
        Record{.model = "UEL1", .payload = "1.95 1.38 .4 5.8 5.8 .3 40 18 0 .02 0 .03 .2 18 0"},
        Record{
            .model = "UEL2C",
            .payload =
                ".2 .15 .1 1 1 2 .5 .07 .8 .4 3 .5 .8 1 0 .02 .1 .03 .2 1 0 1 0 0 .1 1.2 0 -.7 1 -.6"},
        Record{
            .model = "UEL2C",
            .payload =
                ".2 .15 .1 1 1 2 .5 .07 .8 .4 2 .5 .8 1 0 .02 .1 .03 .2 1 0 1 0 0 .1 1.2 0 -.7 0 -.6"},
        Record{
            .model = "UEL2C",
            .payload =
                ".2 .15 .1 1 1 2 .5 .07 .8 .4 2 .5 .8 1 0 .02 .1 .03 .2 1 0 1 0 0 .1 1.2 0 -.7 1"}};
    for (const auto* extension : {".dyr", ".dyd"}) {
        const auto path = std::filesystem::temp_directory_path() /
            (std::string{"griddyn_invalid_uel_oel"} + extension);
        struct Cleanup {
            std::filesystem::path path;
            ~Cleanup()
            {
                std::error_code error;
                std::filesystem::remove(path, error);
            }
        } cleanup{path};
        for (const auto& record : cases) {
            SCOPED_TRACE(record.model);
            SCOPED_TRACE(extension);
            auto simulation = std::make_unique<griddyn::GridDynSimulation>();
            griddyn::loadFile(simulation, (directory / "ieee14.raw").string());
            griddyn::loadFile(simulation, (directory / "ieee14_genrou.dyr").string());
            auto* targetBus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
            ASSERT_NE(targetBus, nullptr);
            auto* existingOel = new griddyn::ExcitationLimiter();
            auto* existingUel = new griddyn::ExcitationLimiter();
            existingUel->setRole(griddyn::ExcitationLimiter::Role::UNDER);
            targetBus->getGen(0)->add(existingOel);
            targetBus->getGen(0)->add(existingUel);
            {
                std::ofstream output(path);
                ASSERT_TRUE(output.is_open());
                if (std::string_view{extension} == ".dyr") {
                    output << "1 '" << record.model << "' 1 " << record.payload << " /\n";
                } else {
                    output << record.model << R"( 1 "Bus 1" 69 "1" : )" << record.payload << " /\n";
                }
            }
            EXPECT_THROW(griddyn::loadFile(simulation, path.string()),
                         griddyn::InvalidParameterValue);
            auto* bus = dynamic_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 1));
            ASSERT_NE(bus, nullptr);
            EXPECT_EQ(bus->getGen(0)->find("oel"), existingOel);
            EXPECT_EQ(bus->getGen(0)->find("uel"), existingUel);
        }
    }
}
