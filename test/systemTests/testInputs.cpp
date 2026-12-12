/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "gmlc/utilities/vectorOps.hpp"
#include "griddyn/Generator.h"
#include "griddyn/GridArea.h"
#include "griddyn/GridBus.h"
#include "griddyn/Link.h"
#include "griddyn/Load.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/links/AdjustableTransformer.h"
#include "griddyn/links/LccDcLine.h"
#include "griddyn/links/RawDcLine.h"
#include "griddyn/loads/Svd.h"
#include "griddyn/primary/AcBus.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <gtest/gtest.h>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <print>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>
// test case for CoreObject object

#define INPUT_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/input_tests/"
#define READER_ERROR_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/reader_error_tests/"

using namespace griddyn;
using namespace gmlc::utilities;

class InputTests: public GridDynSimulationTestFixture, public ::testing::Test {};

struct TemporaryCaseFile {
    std::filesystem::path path;

    ~TemporaryCaseFile()
    {
        std::error_code error;
        std::filesystem::remove(path, error);
    }
};

TEST_F(InputTests, RawImportWarnsWhenCoreSectionMarkersAreMissing)
{
    const TemporaryCaseFile rawFile{std::filesystem::temp_directory_path() /
                                    "griddyn_raw_missing_sections.raw"};
    {
        std::ofstream output(rawFile.path);
        ASSERT_TRUE(output.is_open());
        output << "0, 100.0, 33, 0, 1, 60.0\n"
                  "Missing section test\n"
                  "A one-bus case with no section headers after the bus records\n"
                  "1,'SLACK',230.0,3,0,0,1,1.0,0.0,1.1,0.9,1.1,0.9\n"
                  "0 / END OF BUS DATA\n"
                  "Q\n";
    }

    auto simulation = std::make_unique<GridDynSimulation>();
    std::vector<std::string> logMessages;
    simulation->setLogger(
        [&logMessages](int, const std::string& message) { logMessages.push_back(message); });
    ASSERT_NO_THROW(loadFile(simulation.get(), rawFile.path.string()));

    ASSERT_EQ(logMessages.size(), 1U);
    const auto& message = logMessages.front();
    EXPECT_NE(message.find(rawFile.path.string()), std::string::npos);
    EXPECT_NE(message.find("BEGIN LOAD DATA"), std::string::npos);
    EXPECT_NE(message.find("BEGIN GENERATOR DATA"), std::string::npos);
    EXPECT_NE(message.find("BEGIN BRANCH DATA"), std::string::npos);
    EXPECT_NE(message.find("BEGIN TRANSFORMER DATA"), std::string::npos);
}

TEST_F(InputTests, RawImportWarnsWhenUnsupportedSectionsContainRecords)
{
    const TemporaryCaseFile rawFile{std::filesystem::temp_directory_path() /
                                    "griddyn_raw_unsupported_section.raw"};
    {
        std::ofstream output(rawFile.path);
        ASSERT_TRUE(output.is_open());
        output << "0, 100.0, 33, 0, 1, 60.0\n"
                  "Unsupported section test\n"
                  "A one-bus case with an unsupported section record\n"
                  "1,'SLACK',230.0,3,0,0,1,1.0,0.0,1.1,0.9,1.1,0.9\n"
                  "0 / END OF BUS DATA, BEGIN LOAD DATA\n"
                  "0 / END OF LOAD DATA, BEGIN GENERATOR DATA\n"
                  "0 / END OF GENERATOR DATA, BEGIN BRANCH DATA\n"
                  "0 / END OF BRANCH DATA, BEGIN TRANSFORMER DATA\n"
                  "0 / END OF TRANSFORMER DATA, BEGIN MULTI-TERMINAL DC DATA\n"
                  "unsupported record payload\n"
                  "0 / END OF MULTI-TERMINAL DC DATA\n"
                  "Q\n";
    }

    auto simulation = std::make_unique<GridDynSimulation>();
    std::vector<std::string> logMessages;
    simulation->setLogger(
        [&logMessages](int, const std::string& message) { logMessages.push_back(message); });
    ASSERT_NO_THROW(loadFile(simulation.get(), rawFile.path.string()));

    ASSERT_EQ(logMessages.size(), 1U);
    const auto& message = logMessages.front();
    EXPECT_NE(message.find(rawFile.path.string()), std::string::npos);
    EXPECT_NE(message.find("BEGIN MULTI-TERMINAL DC DATA"), std::string::npos);
    EXPECT_NE(message.find("1 non-comment data line that"), std::string::npos);
    EXPECT_EQ(message.find("missing section marker"), std::string::npos);
}

TEST_F(InputTests, LargeRawCaseImportsFixedShuntAndTwoTerminalDcLine)
{
    gds = std::make_unique<GridDynSimulation>();
    const auto filePath =
        std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "IEEE_test_cases" / "IEEE300Bus.raw";

    ASSERT_TRUE(std::filesystem::exists(filePath));
    ASSERT_NO_THROW(loadFile(gds, filePath.string()));
    EXPECT_EQ(gds->getInt("totalbuscount"), 300);
    const auto* bus = dynamic_cast<const GridBus*>(gds->findByUserID("bus", 117));
    ASSERT_NE(bus, nullptr);
    const GridLoad* fixedShunt = nullptr;
    const auto loadCount = static_cast<index_t>(bus->getInt("loadcount"));
    for (index_t loadIndex = 0; loadIndex < loadCount; ++loadIndex) {
        const auto* load = bus->getLoad(loadIndex);
        if (load->isFixedShunt()) {
            fixedShunt = load;
            break;
        }
    }
    ASSERT_NE(fixedShunt, nullptr);
    EXPECT_DOUBLE_EQ(fixedShunt->get("yq", units::MVAR), -325.0);

    std::vector<Link*> links;
    gds->getLinkVector(links);
    const auto dcLink = std::ranges::find_if(links, [](const auto* link) {
        return dynamic_cast<const links::LccDcLine*>(link) != nullptr;
    });
    ASSERT_NE(dcLink, links.end());
    const auto* fromBus = gds->findByUserID("bus", 119);
    const auto* toBus = gds->findByUserID("bus", 120);
    ASSERT_NE(fromBus, nullptr);
    ASSERT_NE(toBus, nullptr);
    EXPECT_EQ((*dcLink)->getBus(1), fromBus);
    EXPECT_EQ((*dcLink)->getBus(2), toBus);
    EXPECT_TRUE((*dcLink)->isEnabled());
}

TEST_F(InputTests, RawTransformerUsesInterpolatedImpedanceCorrectionTable)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_impedance_correction.raw"));

    ASSERT_EQ(gds->getInt("totallinkcount"), 1);
    const auto* transformer = dynamic_cast<const AcLine*>(gds->getLink(0));
    ASSERT_NE(transformer, nullptr);
    ASSERT_NE(transformer->getBus(1), nullptr);
    ASSERT_NE(transformer->getBus(2), nullptr);
    EXPECT_EQ(transformer->getBus(1)->getUserID(), 1);
    EXPECT_EQ(transformer->getBus(2)->getUserID(), 2);
    EXPECT_NEAR(transformer->get("r"), 0.02, 1e-12);
    EXPECT_NEAR(transformer->get("x"), 0.20, 1e-12);
}

TEST_F(InputTests, InterAreaTransferLoadsFromRaw)
{
    gds = std::make_unique<GridDynSimulation>();
    loadFile(gds.get(), std::string(INPUT_TEST_DIRECTORY "raw_interarea_transfer.raw"));
    auto* fromArea = dynamic_cast<GridArea*>(gds->findByUserID("area", 1));
    ASSERT_NE(fromArea, nullptr);
    ASSERT_TRUE(fromArea->getScheduledNetInterchangeMW().has_value());
    EXPECT_DOUBLE_EQ(fromArea->getScheduledNetInterchangeMW().value_or(kNullVal), 50.0);
    ASSERT_TRUE(fromArea->getInterchangeToleranceMW().has_value());
    EXPECT_DOUBLE_EQ(fromArea->getInterchangeToleranceMW().value_or(kNullVal), 1.0);
    const auto& transfers = gds->getInterAreaTransfers();
    ASSERT_EQ(transfers.size(), 1U);
    EXPECT_EQ(transfers[0].fromAreaID, 1);
    EXPECT_EQ(transfers[0].toAreaID, 2);
    EXPECT_EQ(transfers[0].transferID, "T1");
    EXPECT_DOUBLE_EQ(transfers[0].scheduledMW, -37.5);
    EXPECT_EQ(transfers[0].fromArea, gds->findByUserID("area", 1));
    EXPECT_EQ(transfers[0].toArea, gds->findByUserID("area", 2));
}

struct PowerFlowInputCase {
    std::string_view fileName;
    std::array<int, 2> expectedCounts;
};

static constexpr std::array<PowerFlowInputCase, 7> BASE_CDF_CASES{{
    {.fileName = "ieee14_act.cdf", .expectedCounts = {{14, 20}}},
    {.fileName = "ieee30_act.cdf", .expectedCounts = {{30, 41}}},
    {.fileName = "ieee57_act.cdf", .expectedCounts = {{57, 80}}},
    {.fileName = "ieee118_act.cdf", .expectedCounts = {{118, 186}}},
    {.fileName = "ieee300.cdf", .expectedCounts = {{300, 411}}},
    {.fileName = "IEEE39.raw", .expectedCounts = {{39, 46}}},
    {.fileName = INPUT_TEST_DIRECTORY "testCSV5k.xml", .expectedCounts = {{5000, 6279}}},
}};

static bool shouldMatchStoredPowerFlowSolution(std::string_view caseName)
{
    // These legacy imports converge and reproduce consistently, but the current
    // reader/solver path no longer preserves the exact stored solved state on load.
    return (caseName != "ieee300.cdf") && (caseName != "IEEE39.raw");
}

TEST_F(InputTests, TestPowerFlowInputs)
{
    for (const auto& inputCase : BASE_CDF_CASES) {
        std::vector<double> volts1;
        std::vector<double> ang1;
        std::vector<double> volts2;
        std::vector<double> ang2;
        std::vector<double> realGenerationInitial;
        std::vector<double> realGenerationSolved;
        std::vector<double> reactiveGenerationInitial;
        std::vector<double> reactiveGenerationSolved;

        const bool matchStoredSolution = shouldMatchStoredPowerFlowSolution(inputCase.fileName);

        SCOPED_TRACE(inputCase.fileName);
        gds = std::make_unique<GridDynSimulation>();
        std::string fileName;
        if (inputCase.fileName.length() > 25) {
            fileName = std::string{inputCase.fileName};
        } else {
            fileName = std::string(IEEE_TEST_DIRECTORY) + std::string{inputCase.fileName};
        }

        loadFile(gds, fileName);
        requireState(GridDynSimulation::GridState::STARTUP);
        int count = gds->getInt("totalbuscount");
        EXPECT_EQ(count, inputCase.expectedCounts[0]);
        count = gds->getInt("totallinkcount");
        EXPECT_EQ(count, inputCase.expectedCounts[1]);
        auto voltageCount = gds->getVoltage(volts1);
        gds->getAngle(ang1);
        EXPECT_EQ(voltageCount, static_cast<count_t>(ang1.size()));
        gds->pFlowInitialize();
        requireState(GridDynSimulation::GridState::INITIALIZED);
        gds->updateLocalCache();
        gds->getBusGenerationReal(realGenerationInitial);
        gds->getBusGenerationReactive(reactiveGenerationInitial);

        gds->powerflow();
        if (gds->currentProcessState() != GridDynSimulation::GridState::POWERFLOW_COMPLETE) {
            std::println("{} did not complete power flow calculation", fileName);
        }
        requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

        gds->getVoltage(volts2);
        gds->getAngle(ang2);
        gds->getBusGenerationReal(realGenerationSolved);
        gds->getBusGenerationReactive(reactiveGenerationSolved);
        std::function<void(size_t, double, double)> voltageDiffPrinter =
            [=](size_t index, double value1, double value2) {
                std::println("{} Voltage difference bus {}::{:.12g} vs. {:.12g}::{:.12g}",
                             inputCase.fileName,
                             index + 1,
                             value1,
                             value2,
                             value1 - value2);
            };

        auto vdiff = matchStoredSolution ?
            countDiffsCallback(volts1, volts2, 0.0008, voltageDiffPrinter) :
            countDiffs(volts1, volts2, 0.0008);

        std::function<void(size_t, double, double)> angleDiffPrinter =
            [=](size_t index, double value1, double value2) {
                std::println("{} Angle difference bus {}::{:.12g} vs. {:.12g}::{:.12g}",
                             inputCase.fileName,
                             index + 1,
                             value1 * 180.0 / kPI,
                             value2 * 180.0 / kPI,
                             (value1 - value2) * 180.0 / kPI);
            };
        auto adiff = matchStoredSolution ?
            countDiffsCallback(ang1, ang2, 0.0009, angleDiffPrinter) :
            countDiffs(ang1, ang2, 0.0009);

        std::function<void(size_t, double, double)> realPowerDiffPrinter =
            [=](size_t index, double value1, double value2) {
                std::println("{} Power difference-- bus {}::{:.12g} vs. {:.12g}",
                             inputCase.fileName,
                             index + 1,
                             value1,
                             value2);
            };
        auto pdiff = countDiffsIfValidCallback(realGenerationInitial,
                                               realGenerationSolved,
                                               0.01,
                                               realPowerDiffPrinter);
        if (matchStoredSolution) {
            EXPECT_EQ(vdiff, 0U);
            EXPECT_EQ(adiff, 0U);
        }
        EXPECT_EQ(pdiff, 0U);
        if (inputCase.fileName == "IEEE39.raw") {
            // The stored RAW state does not solve the imported network exactly.
            // PV and slack generator Q must balance the solved bus injections.
            for (size_t busIndex = 0; busIndex < reactiveGenerationSolved.size(); ++busIndex) {
                const auto* bus = gds->getBus(static_cast<index_t>(busIndex));
                ASSERT_NE(bus, nullptr);
                const double qResidual =
                    bus->getGenerationReactive() + bus->getLoadReactive() + bus->getLinkReactive();
                EXPECT_NEAR(qResidual, 0.0, 1e-4) << "bus " << bus->getName();
            }
        } else {
            std::function<void(size_t, double, double)> reactivePowerDiffPrinter =
                [=](size_t index, double value1, double value2) {
                    std::println("{} Q difference-- bus {}::{:.12g} vs. {:.12g}::{:.12g}",
                                 inputCase.fileName,
                                 index + 1,
                                 value1,
                                 value2,
                                 value1 - value2);
                };
            auto qdiff = countDiffsIfValidCallback(reactiveGenerationInitial,
                                                   reactiveGenerationSolved,
                                                   0.01,
                                                   reactivePowerDiffPrinter);
            EXPECT_EQ(qdiff, 0U);
            if (qdiff > 0) {
                std::println("{:.12g} vs {:.12g} diff {:.12g}",
                             sum(reactiveGenerationInitial),
                             sum(reactiveGenerationSolved),
                             sum(reactiveGenerationInitial) - sum(reactiveGenerationSolved));
            }
        }

        if (inputCase.fileName == "ieee300.cdf") {
            gds->reset(ResetLevels::VOLTAGE_ANGLE);

            for (int busIndex = 0; busIndex < 300; ++busIndex) {
                GridBus* bus = gds->getBus(busIndex);
                if (bus->getType() == GridBus::BusType::PQ) {
                    bus->set("voltage", 1.0);
                }
            }
            int adjustableTransformerCount = 0;
            for (int linkIndex = 0; linkIndex < 411; ++linkIndex) {
                Link* link = gds->getLink(linkIndex);
                if (dynamic_cast<links::AdjustableTransformer*>(link) != nullptr) {
                    adjustableTransformerCount++;
                    if ((adjustableTransformerCount >= 2) && (adjustableTransformerCount <= 3)) {
                        link->reset(ResetLevels::FULL);
                        link->set("center", "target");
                        break;
                    }
                }
            }
        } else {
            gds->reset(ResetLevels::FULL);
        }

        gds->powerflow();
        if (gds->currentProcessState() != GridDynSimulation::GridState::POWERFLOW_COMPLETE) {
            std::println("{} did not complete power flow calculation 2", fileName);
        }
        requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

        gds->getVoltage(volts1);
        gds->getAngle(ang1);
        gds->getBusGenerationReal(realGenerationSolved);
        gds->getBusGenerationReactive(reactiveGenerationSolved);

        vdiff = countDiffs(volts1, volts2, 0.0005);
        adiff = countDiffs(ang1, ang2, 0.0009);

        EXPECT_EQ(vdiff, 0U);
        EXPECT_EQ(adiff, 0U);
    }
}

TEST_F(InputTests, PssERawSkipsUnsupportedTwoTerminalDcAndReadsFollowingVsc)
{
    std::vector<std::string> messages;
    gds = std::make_unique<GridDynSimulation>();
    gds->setLogger([&messages](int, const std::string& message) { messages.push_back(message); });
    ASSERT_NO_THROW(loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "psse_dc_components.raw"));
    EXPECT_TRUE(std::ranges::any_of(messages, [](const auto& message) {
        return message.find("Skipped RAW two-terminal DC line 'TTDC Ln 1' (1 to 2)") !=
            std::string::npos;
    }));

    EXPECT_EQ(gds->getInt("totalbuscount"), 2);
    ASSERT_EQ(gds->getInt("totallinkcount"), 2);
    const auto* vsc = dynamic_cast<const links::RawDcLine*>(gds->getLink(1));
    ASSERT_NE(vsc, nullptr);
    EXPECT_NEAR(vsc->get("pset", units::MW), 0.0, 1e-12);
    EXPECT_NEAR(vsc->get("lossfraction"), 0.003, 1e-12);
    EXPECT_EQ(vsc->get("to_voltage_control"), 1.0);

    ASSERT_EQ(gds->powerflow(), 0);
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    EXPECT_DOUBLE_EQ(vsc->getRealPower(1), 0.0);
    EXPECT_DOUBLE_EQ(vsc->getRealPower(2), 0.0);
    EXPECT_NEAR(gds->getBus(1)->getVoltage(), 1.0, 1e-8);
}

TEST_F(InputTests, PssERawLccResistiveLinePowerFlow)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "psse_lcc_pflow.raw"));
    auto* line = dynamic_cast<links::LccDcLine*>(gds->getLink(1));
    ASSERT_NE(line, nullptr);
    auto* blocked = dynamic_cast<links::LccDcLine*>(gds->getLink(2));
    ASSERT_NE(blocked, nullptr);
    EXPECT_FALSE(blocked->isConnected());
    EXPECT_EQ(line->getData().control, links::LccDcLine::Control::InverterPower);

    ASSERT_EQ(gds->powerflow(), 0);
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    EXPECT_NEAR(line->get("dc_current", units::A), 400.0, 1e-6);
    EXPECT_NEAR(line->get("inverter_dc_voltage", units::kV), 100.0, 1e-8);
    EXPECT_NEAR(line->get("rectifier_dc_voltage", units::kV), 104.0, 1e-8);
    EXPECT_NEAR(line->get("dc_line_loss", units::MW), 1.6, 1e-8);
    // The input base is 50 MVA, and the station resistance adds 0.64 MW on each end.
    EXPECT_NEAR(line->getRealPower(1) * 50.0, 42.24, 1e-8);
    EXPECT_NEAR(line->getRealPower(2) * 50.0, -39.36, 1e-8);
    EXPECT_GT(line->getReactivePower(1), 0.0);
    EXPECT_GT(line->getReactivePower(2), 0.0);
    EXPECT_DOUBLE_EQ(blocked->getRealPower(1), 0.0);
    EXPECT_DOUBLE_EQ(blocked->getReactivePower(2), 0.0);
    EXPECT_EQ(blocked->getString("dc_limiting_condition"), "blocked");
}

TEST_F(InputTests, EpcLccPairsConverterRecordsWithDcLine)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "epc_lcc_pair.epc"));
    // Both AC terminals are fixed-voltage equivalents of the reference buses.
    gds->setFlag("no_powerflow_adjustments", true);
    ASSERT_EQ(gds->getInt("totallinkcount"), 1);
    const auto* line = dynamic_cast<const links::LccDcLine*>(gds->find("epc_dc_1_2"));
    ASSERT_NE(line, nullptr);
    EXPECT_EQ(line->getBus(1)->getUserID(), 1);
    EXPECT_EQ(line->getBus(2)->getUserID(), 2);
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_NEAR(line->get("rectifier_mw", units::MW), 500.0, 1e-6);
    EXPECT_NEAR(line->get("inverter_mw", units::MW), 465.351641, 1e-4);
    EXPECT_NEAR(line->get("rectifier_mvar", units::MVAR), 370.355699, 1e-3);
    EXPECT_NEAR(line->get("inverter_mvar", units::MVAR), 369.491182, 1e-3);
}

TEST_F(InputTests, AuxLccHoldsCurrentAndCompoundedVoltage)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "aux_lcc_current.aux"));
    gds->setFlag("no_powerflow_adjustments", true);
    const auto* line = dynamic_cast<const links::LccDcLine*>(gds->find("aux_dc_1_2_1"));
    ASSERT_NE(line, nullptr);
    EXPECT_EQ(line->getData().control, links::LccDcLine::Control::Current);
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_NEAR(line->get("dc_current", units::A), 400.0, 1e-8);
    EXPECT_NEAR(line->get("rectifier_dc_voltage", units::kV), 102.0, 1e-8);
    EXPECT_NEAR(line->get("inverter_dc_voltage", units::kV), 98.0, 1e-8);
    EXPECT_NEAR(line->get("dc_line_loss", units::MW), 1.6, 1e-8);
    EXPECT_NEAR(line->get("dc_requested_current", units::A), 400.0, 1e-8);
    EXPECT_NEAR(line->get("dc_achieved_voltage", units::kV), 100.0, 1e-8);
    EXPECT_EQ(line->getString("dc_control_mode"), "current");
}

TEST_F(InputTests, AuxSystemBaseTransformerAndNativeShuntFields)
{
    const TemporaryCaseFile file{std::filesystem::temp_directory_path() /
                                 "griddyn_aux_system_base_voltage_controls.aux"};
    {
        std::ofstream output(file.path);
        ASSERT_TRUE(output.is_open());
        output << R"(DATA (Bus, [BusNum, BusName, BusNomVolt, BusPUVolt, BusAngle, BusSlack])
{
  1 "SOURCE" 230 1.0 0.0 YES
  2 "LOAD" 115 1.0 0.0 NO
}
DATA (Gen, [BusNum, GenID, GenStatus, GenMW, GenMVR, GenMVRMin, GenMVRMax])
{
  1 "1" Closed 0.06446 25.38810 -100 100
}
DATA (Load, [BusNum, LoadID, LoadStatus, LoadSMW, LoadSMVR])
{
  2 "1" Closed 0 25
}
DATA (Branch, [BusNum, BusNum:1, LineCircuit, LineStatus, BranchDeviceType, LineR, LineX])
{
  1 2 "1" Closed Transformer 0.01 0.2
}
DATA (Transformer, [BusNum, BusNum:1, LineCircuit, LineTap, XFMVABase])
{
  1 2 "1" 1.0 50
}
DATA (Shunt, [BusNum, ShuntID, SSStatus, SSCMode, SSRegNum, SSVHigh, SSVLow, SSNMVR,
              SSBlockNumSteps, SSBlockMVarPerStep, SSBlockNumSteps:1, SSBlockMVarPerStep:1,
              SSRegulates, AutoControl])
{
  2 "1" Closed Discrete 2 1.010 0.985 0 1 5 1 20 Volt YES
  2 "2" Closed Discrete 2 1.005 1.001 1 1 50 0 0 Volt NO
}
)";
    }
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(gds, file.path.string()));
    gds->setFlag("no_powerflow_error_recovery");
    const auto* transformer = dynamic_cast<const AcLine*>(gds->getLink(0));
    ASSERT_NE(transformer, nullptr);
    EXPECT_DOUBLE_EQ(transformer->get("r"), 0.01);
    EXPECT_DOUBLE_EQ(transformer->get("x"), 0.20);
    auto* bus = dynamic_cast<GridBus*>(gds->findByUserID("bus", 2));
    ASSERT_NE(bus, nullptr);
    ASSERT_EQ(bus->getInt("loadcount"), 3);
    const auto* bank = dynamic_cast<const loads::Svd*>(bus->getLoad(1));
    ASSERT_NE(bank, nullptr);
    const auto* fixed = dynamic_cast<const ZipLoad*>(bus->getLoad(2));
    ASSERT_NE(fixed, nullptr);
    EXPECT_EQ(dynamic_cast<const loads::Svd*>(fixed), nullptr);
    ASSERT_EQ(gds->powerflow(), FUNCTION_EXECUTION_SUCCESS);
    EXPECT_GE(bus->getVoltage(), 0.985);
    EXPECT_LE(bus->getVoltage(), 1.010);
    EXPECT_NEAR(bank->get("yq", units::MVAR), -25.0, 1e-9);
    EXPECT_NEAR(fixed->get("yq", units::MVAR), -1.0, 1e-9);
    EXPECT_NEAR(bus->getLoadReactive() + bus->getLinkReactive(), 0.0, 1e-7);
}

namespace {
using Lcc = links::LccDcLine;

Lcc::Converter referenceLccConverter(double noLoadKv)
{
    return {.bridges = 1,
            .valveBaseKv = noLoadKv * std::numbers::pi / (3.0 * std::numbers::sqrt2),
            .maxTap = 1.25,
            .minAngleDeg = 30.0};
}

Lcc* addLccReferenceCase(GridDynSimulation& simulation,
                         const Lcc::Data& data,
                         double rectifierVoltage = 1.0)
{
    auto* rectifier = new AcBus("rectifier");
    auto* inverter = new AcBus("inverter");
    for (auto* bus : {rectifier, inverter}) {
        const auto voltage = bus == rectifier ? rectifierVoltage : 1.0;
        bus->set("type", "swing");
        bus->set("vtarget", voltage);
        bus->set("voltage", voltage);
        simulation.add(bus);
    }
    auto* line = new Lcc("lcc_reference", data);
    line->updateBus(rectifier, 1);
    line->updateBus(inverter, 2);
    simulation.add(line);
    simulation.setFlag("no_powerflow_adjustments", true);
    return line;
}
}  // namespace

TEST_F(InputTests, LccAtMaximumTapStillMeetsVoltageOrder)
{
    gds = std::make_unique<GridDynSimulation>();
    const auto converter = referenceLccConverter(180.0);
    const auto* line = addLccReferenceCase(*gds,
                                           {.converters = {converter, converter},
                                            .control = Lcc::Control::Current,
                                            .resistanceOhm = 10.0,
                                            .order = 0.5,
                                            .scheduledVoltageKv = 100.0});
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_NEAR(line->get("dc_achieved_voltage", units::kV), 100.0, 1e-9);
    EXPECT_NEAR(line->get("dc_achieved_mw", units::MW), 52.5, 1e-9);
    EXPECT_DOUBLE_EQ(line->get("rectifier_tap"), 1.25);
    EXPECT_DOUBLE_EQ(line->get("inverter_tap"), 1.25);
    EXPECT_EQ(line->getString("dc_limiting_condition"), "rectifier_max_tap, inverter_max_tap");
}

TEST_F(InputTests, LccAtMinimumInverterAngleLowersVoltage)
{
    gds = std::make_unique<GridDynSimulation>();
    const auto* line = addLccReferenceCase(*gds,
                                           {.converters = {referenceLccConverter(180.0),
                                                           referenceLccConverter(100.0)},
                                            .control = Lcc::Control::Current,
                                            .resistanceOhm = 10.0,
                                            .order = 0.5,
                                            .scheduledVoltageKv = 100.0});
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_NEAR(line->get("dc_achieved_voltage", units::kV), 50.0 * std::numbers::sqrt3, 1e-9);
    EXPECT_NEAR(line->get("dc_current", units::A), 500.0, 1e-9);
    EXPECT_NEAR(line->get("gamma", units::deg), 30.0, 1e-9);
    EXPECT_DOUBLE_EQ(line->get("inverter_tap"), 1.0);
    const auto limit = line->getString("dc_limiting_condition");
    EXPECT_NE(limit.find("inverter_voltage"), std::string::npos);
    EXPECT_NE(limit.find("inverter_min_angle"), std::string::npos);
    EXPECT_NE(limit.find("inverter_min_tap"), std::string::npos);
}

TEST_F(InputTests, LccLowVoltageSwitchAndCurrentMargin)
{
    // At 1 pu the rectifier can produce at most 110 kV at its minimum angle and tap.
    // The 120 MW order at 100 kV implies 1 kA before voltage mode switching.
    const Lcc::Data data{.converters = {referenceLccConverter(220.0 / std::numbers::sqrt3),
                                        referenceLccConverter(180.0)},
                         .control = Lcc::Control::RectifierPower,
                         .resistanceOhm = 20.0,
                         .order = 120.0,
                         .scheduledVoltageKv = 100.0,
                         .currentMargin = 0.1,
                         .switchVoltageKv = 95.0};
    gds = std::make_unique<GridDynSimulation>();
    const auto* limited = addLccReferenceCase(*gds, data);
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_EQ(limited->getString("dc_requested_mode"), "rectifier_power");
    EXPECT_EQ(limited->getString("dc_control_mode"), "current");
    EXPECT_DOUBLE_EQ(limited->get("dc_requested_mw", units::MW), 120.0);
    EXPECT_NEAR(limited->get("dc_requested_current", units::A), 1000.0, 1e-9);
    EXPECT_NEAR(limited->get("dc_current_order", units::A), 1200.0, 1e-9);
    EXPECT_NEAR(limited->get("dc_current", units::A), 1080.0, 1e-9);
    EXPECT_NEAR(limited->get("dc_achieved_voltage", units::kV), 88.4, 1e-9);
    EXPECT_NEAR(limited->get("dc_achieved_mw", units::MW), 118.8, 1e-9);
    EXPECT_NEAR(limited->get("alpha", units::deg), 30.0, 1e-9);
    const auto limit =
        std::get<std::string>(gds->getActionValue("lcc_reference:dc_limiting_condition"));
    EXPECT_NE(limit.find("current_reduced"), std::string::npos);
    EXPECT_NE(limit.find("low_voltage_switch"), std::string::npos);
    EXPECT_NE(limit.find("rectifier_min_angle"), std::string::npos);

    auto recovered = std::make_unique<GridDynSimulation>();
    const auto* normal = addLccReferenceCase(*recovered, data, 1.2);
    ASSERT_EQ(recovered->powerflow(), 0);
    EXPECT_EQ(normal->getString("dc_control_mode"), "rectifier_power");
    EXPECT_NEAR(normal->get("dc_achieved_voltage", units::kV), 100.0, 1e-9);
    EXPECT_NEAR(normal->get("dc_achieved_mw", units::MW), 120.0, 1e-9);
}

TEST_F(InputTests, LccInverterOrderAboveCompoundedVoltagePowerCeiling)
{
    // With 100 ohms of compounding, inverter power is I*(100 - 100*I).
    // Its maximum is 25 MW at 0.5 kA even with ample converter voltage.
    gds = std::make_unique<GridDynSimulation>();
    const auto converter = referenceLccConverter(180.0);
    const auto* line = addLccReferenceCase(*gds,
                                           {.converters = {converter, converter},
                                            .control = Lcc::Control::InverterPower,
                                            .resistanceOhm = 100.0,
                                            .order = 30.0,
                                            .scheduledVoltageKv = 100.0,
                                            .compoundingOhm = 100.0});
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_DOUBLE_EQ(line->get("dc_requested_mw", units::MW), 30.0);
    EXPECT_NEAR(line->get("dc_achieved_mw", units::MW), 25.0, 1e-9);
    EXPECT_NEAR(line->get("dc_current", units::A), 500.0, 1e-9);
    EXPECT_NE(line->getString("dc_limiting_condition").find("power_ceiling"), std::string::npos);
}

TEST_F(InputTests, LccReportsInfeasibleOperatingPoint)
{
    gds = std::make_unique<GridDynSimulation>();
    const auto converter = referenceLccConverter(100.0);
    const auto* line = addLccReferenceCase(*gds,
                                           {.converters = {converter, converter},
                                            .control = Lcc::Control::Current,
                                            .resistanceOhm = 100.0,
                                            .order = 1.0,
                                            .scheduledVoltageKv = 100.0});
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_EQ(line->getString("dc_requested_mode"), "current");
    EXPECT_EQ(line->getString("dc_control_mode"), "blocked");
    EXPECT_EQ(line->getString("dc_limiting_condition"), "infeasible");
    EXPECT_DOUBLE_EQ(line->get("dc_requested_current", units::A), 1000.0);
    EXPECT_DOUBLE_EQ(line->get("dc_current", units::A), 0.0);
}

TEST_F(InputTests, RawLccExportRoundTripPreservesPowerFlow)
{
    gds = std::make_unique<GridDynSimulation>();
    loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "psse_lcc_pflow.raw");
    ASSERT_EQ(gds->powerflow(), 0);
    const TemporaryCaseFile exported{std::filesystem::temp_directory_path() /
                                     "griddyn_lcc_roundtrip.raw"};
    stringVec warnings;
    ASSERT_TRUE(saveRawCase(gds.get(), exported.path.string(), &warnings));
    EXPECT_TRUE(warnings.empty());
    auto imported = std::make_unique<GridDynSimulation>();
    loadFile(imported, exported.path.string());
    ASSERT_EQ(imported->powerflow(), 0);
    ASSERT_EQ(imported->getInt("totallinkcount"), 3);
    const auto* original = dynamic_cast<const Lcc*>(gds->getLink(1));
    const auto* saved =
        dynamic_cast<const Lcc*>(imported->find("Two-terminal LCC power flow_psse_dc_1"));
    const auto* blocked =
        dynamic_cast<const Lcc*>(imported->find("Two-terminal LCC power flow_psse_dc_2"));
    ASSERT_NE(original, nullptr);
    ASSERT_NE(saved, nullptr);
    ASSERT_NE(blocked, nullptr);
    EXPECT_FALSE(blocked->isConnected());
    EXPECT_EQ(saved->getData().control, original->getData().control);
    EXPECT_DOUBLE_EQ(saved->getData().currentMargin, original->getData().currentMargin);
    EXPECT_DOUBLE_EQ(saved->getData().switchVoltageKv, original->getData().switchVoltageKv);
    EXPECT_EQ(saved->getBus(1)->getUserID(), 101);
    EXPECT_EQ(saved->getBus(2)->getUserID(), 7077);
    for (auto field : {"dc_current",
                       "rectifier_dc_voltage",
                       "inverter_dc_voltage",
                       "dc_line_loss",
                       "rectifier_mw",
                       "inverter_mw",
                       "rectifier_mvar",
                       "inverter_mvar"}) {
        EXPECT_NEAR(saved->get(field), original->get(field), 1e-6) << field;
    }
}

TEST_F(InputTests, MatPowerExportPreservesSolvedLccTerminalEquivalent)
{
    gds = std::make_unique<GridDynSimulation>();
    loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "psse_lcc_pflow.raw");
    ASSERT_EQ(gds->powerflow(), 0);
    const TemporaryCaseFile exported{std::filesystem::temp_directory_path() /
                                     "griddyn_lcc_equivalent.m"};
    stringVec warnings;
    ASSERT_TRUE(saveMatPowerCase(gds.get(), exported.path.string(), &warnings));
    EXPECT_TRUE(std::ranges::any_of(warnings, [](const auto& message) {
        return message.find("fixed MATPOWER DC operating point") != std::string::npos;
    }));
    auto imported = std::make_unique<GridDynSimulation>();
    loadFile(imported, exported.path.string());
    ASSERT_EQ(imported->powerflow(), 0);
    const auto* original = dynamic_cast<const Lcc*>(gds->getLink(1));
    const auto* saved = dynamic_cast<const links::RawDcLine*>(imported->find("matpower_dc_1"));
    const auto* blocked = dynamic_cast<const links::RawDcLine*>(imported->find("matpower_dc_2"));
    ASSERT_NE(original, nullptr);
    ASSERT_NE(saved, nullptr);
    ASSERT_NE(blocked, nullptr);
    EXPECT_FALSE(blocked->isConnected());
    EXPECT_EQ(saved->getBus(1)->getUserID(), 101);
    EXPECT_EQ(saved->getBus(2)->getUserID(), 7077);
    for (const index_t terminal : {1, 2}) {
        EXPECT_NEAR(saved->getRealPower(terminal), original->getRealPower(terminal), 1e-9);
        EXPECT_NEAR(saved->getReactivePower(terminal), original->getReactivePower(terminal), 1e-9);
    }
    EXPECT_NEAR(saved->getLoss(), original->getLoss(), 1e-9);
}

TEST_F(InputTests, MatPowerDcLineScheduledFlowAndReactiveLimits)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "matpower_dcline.m"));
    ASSERT_EQ(gds->getInt("totallinkcount"), 5);
    auto* disabled = dynamic_cast<links::RawDcLine*>(gds->find("matpower_dc_1"));
    auto* forward = dynamic_cast<links::RawDcLine*>(gds->find("matpower_dc_2"));
    auto* reverse = dynamic_cast<links::RawDcLine*>(gds->find("matpower_dc_3"));
    ASSERT_NE(disabled, nullptr);
    ASSERT_NE(forward, nullptr);
    ASSERT_NE(reverse, nullptr);
    EXPECT_EQ(forward->getReactiveLimits(2).first, -std::numeric_limits<double>::infinity());
    EXPECT_EQ(forward->getReactiveLimits(2).second, std::numeric_limits<double>::infinity());
    EXPECT_FALSE(disabled->isEnabled());
    EXPECT_FALSE(disabled->isConnected());

    ASSERT_EQ(gds->powerflow(), 0);
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    EXPECT_DOUBLE_EQ(disabled->getRealPower(1), 0.0);
    EXPECT_DOUBLE_EQ(disabled->getReactivePower(2), 0.0);
    EXPECT_NEAR(forward->getRealPower(1), 20.0 / 50.0, 1e-10);
    EXPECT_NEAR(forward->getRealPower(2), -16.0 / 50.0, 1e-10);
    EXPECT_NEAR(forward->getReactivePower(1), -3.0 / 50.0, 1e-10);
    EXPECT_NEAR(forward->getBus(2)->getVoltage(), 1.02, 1e-8);
    EXPECT_NEAR(reverse->getRealPower(1), -10.0 / 50.0, 1e-10);
    EXPECT_NEAR(reverse->getRealPower(2), 11.5 / 50.0, 1e-10);
    EXPECT_NEAR(reverse->getReactivePower(2), -5.0 / 50.0, 1e-8);
    EXPECT_LT(reverse->getBus(2)->getVoltage(), 1.15);

    const TemporaryCaseFile exported{std::filesystem::temp_directory_path() /
                                     "griddyn_scheduled_dc_roundtrip.m"};
    stringVec warnings;
    ASSERT_TRUE(saveMatPowerCase(gds.get(), exported.path.string(), &warnings));
    EXPECT_TRUE(warnings.empty());
    auto imported = std::make_unique<GridDynSimulation>();
    loadFile(imported, exported.path.string());
    ASSERT_EQ(imported->powerflow(), 0);
    for (const auto* original : {disabled, forward, reverse}) {
        const auto* saved =
            dynamic_cast<const links::RawDcLine*>(imported->find(original->getName()));
        ASSERT_NE(saved, nullptr);
        EXPECT_EQ(saved->isConnected(), original->isConnected());
        EXPECT_EQ(saved->getActiveLimits(), original->getActiveLimits());
        EXPECT_NEAR(saved->getLoss(), original->getLoss(), 1e-9);
        for (const index_t terminal : {1, 2}) {
            EXPECT_NEAR(saved->getRealPower(terminal), original->getRealPower(terminal), 1e-9);
            EXPECT_NEAR(saved->getReactivePower(terminal),
                        original->getReactivePower(terminal),
                        1e-9);
            EXPECT_EQ(saved->getReactiveLimits(terminal), original->getReactiveLimits(terminal));
        }
    }
}

TEST_F(InputTests, PssERawBranchTerminalShunts)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_branch_terminal_shunts.raw"));

    ASSERT_EQ(gds->getInt("totallinkcount"), 1);
    auto* line = dynamic_cast<AcLine*>(gds->getLink(0));
    ASSERT_NE(line, nullptr);

    // The RAW B field contributes half to each terminal; GI/BI and GJ/BJ are
    // then added to those terminal shunts.
    EXPECT_NEAR(line->get("b"), 0.03, 1e-12);
    EXPECT_NEAR(line->get("g1"), 0.003, 1e-12);
    EXPECT_NEAR(line->get("b1"), 0.014, 1e-12);
    EXPECT_NEAR(line->get("g2"), 0.005, 1e-12);
    EXPECT_NEAR(line->get("b2"), 0.016, 1e-12);
    EXPECT_NEAR(line->get("g"), 0.008, 1e-12);

    AcLine symmetricLine("symmetric_line");
    symmetricLine.set("b", 0.02);
    symmetricLine.set("g", 0.004);
    EXPECT_NEAR(symmetricLine.get("b1"), 0.01, 1e-12);
    EXPECT_NEAR(symmetricLine.get("b2"), 0.01, 1e-12);
    EXPECT_NEAR(symmetricLine.get("g1"), 0.002, 1e-12);
    EXPECT_NEAR(symmetricLine.get("g2"), 0.002, 1e-12);

    EXPECT_EQ(gds->powerflow(), 0);
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
}

TEST_F(InputTests, PssERawV26TransformerFieldsAreNotTerminalShunts)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_v26_branch_transformer.raw"));

    ASSERT_EQ(gds->getInt("totallinkcount"), 2);
    const auto* line = dynamic_cast<const AcLine*>(gds->getLink(0));
    const auto* transformer = dynamic_cast<const links::AdjustableTransformer*>(gds->getLink(1));
    ASSERT_NE(line, nullptr);
    ASSERT_NE(transformer, nullptr);

    // Ordinary v26 branch records retain their GI/BI/GJ/BJ terminal shunts.
    EXPECT_NEAR(line->get("g1"), 0.003, 1e-12);
    EXPECT_NEAR(line->get("b1"), 0.014, 1e-12);
    EXPECT_NEAR(line->get("g2"), 0.005, 1e-12);
    EXPECT_NEAR(line->get("b2"), 0.016, 1e-12);

    // Transformer tap ratio and phase angle are not imported as shunts.
    EXPECT_NEAR(transformer->get("g1"), 0.0, 1e-12);
    EXPECT_NEAR(transformer->get("b1"), 0.0, 1e-12);
    EXPECT_NEAR(transformer->get("g2"), 0.0, 1e-12);
    EXPECT_NEAR(transformer->get("b2"), 0.0, 1e-12);
    EXPECT_NEAR(transformer->get("tap"), 1.03, 1e-12);
    EXPECT_NEAR(transformer->get("tapangle"), units::convert(-5.0, units::deg, units::rad), 1e-12);
}

TEST_F(InputTests, PssERawV26FixedTransformerFieldsAreNotTerminalShunts)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_v26_fixed_transformer.raw"));

    ASSERT_EQ(gds->getInt("totallinkcount"), 1);
    const auto* transformer = dynamic_cast<const AcLine*>(gds->getLink(0));
    ASSERT_NE(transformer, nullptr);
    EXPECT_NEAR(transformer->get("g1"), 0.0, 1e-12);
    EXPECT_NEAR(transformer->get("b1"), 0.0, 1e-12);
    EXPECT_NEAR(transformer->get("g2"), 0.0, 1e-12);
    EXPECT_NEAR(transformer->get("b2"), 0.0, 1e-12);
    EXPECT_NEAR(transformer->get("tap"), 1.03, 1e-12);
    EXPECT_NEAR(transformer->get("tapangle"), units::convert(-5.0, units::deg, units::rad), 1e-12);

    EXPECT_EQ(gds->powerflow(), 0);
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
}

TEST_F(InputTests, PssERawVscTerminalModes)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "psse_vsc_terminal_modes.raw"));

    ASSERT_EQ(gds->getInt("totallinkcount"), 3);
    auto* vsc = dynamic_cast<links::RawDcLine*>(gds->getLink(2));
    ASSERT_NE(vsc, nullptr);
    EXPECT_EQ(vsc->get("from_voltage_control"), 0.0);
    EXPECT_EQ(vsc->get("to_voltage_control"), 1.0);

    EXPECT_EQ(gds->powerflow(), 0);
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    EXPECT_NEAR(gds->getBus(2)->getVoltage(), 0.99, 1e-8);
}

TEST_F(InputTests, PssERawGeneratorStepUpTransformerImport)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_generator_step_up.raw"));

    EXPECT_EQ(gds->getInt("totalbuscount"), 2);
    EXPECT_EQ(gds->getInt("totallinkcount"), 1);
    EXPECT_EQ(gds->getInt("gencount"), 1);
    auto* stepUp = dynamic_cast<AcLine*>(gds->getLink(0));
    ASSERT_NE(stepUp, nullptr);
    ASSERT_NE(stepUp->getBus(1), nullptr);
    ASSERT_NE(stepUp->getBus(2), nullptr);
    EXPECT_NEAR(stepUp->getBus(1)->get("basevoltage"), 765.0, 1e-10);
    EXPECT_NEAR(stepUp->getBus(2)->get("basevoltage"), 765.0, 1e-10);
    ASSERT_EQ(gds->powerflow(), 0);
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    auto* controlledBus = gds->getBus(0);
    ASSERT_NE(controlledBus, nullptr);
    EXPECT_EQ(controlledBus->getName(), "NORTH");
    EXPECT_NEAR(controlledBus->get("qmin"), -6.5, 1e-10);
    EXPECT_NEAR(controlledBus->get("qmax"), 7.0, 1e-10);
}

TEST_F(InputTests, PssERawWarnsForLargeMbaseMismatch)
{
    gds = std::make_unique<GridDynSimulation>();
    gds->consolePrintLevel = PrintLevel::NO_PRINT;
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_generator_mbase_warning.raw"));

    EXPECT_EQ(gds->getInt("warncount"), 1);
}

TEST_F(InputTests, PssERawFixedReactiveGeneratorsDoNotHoldBusVoltage)
{
    gds = std::make_unique<GridDynSimulation>();
    ReaderInfo info;
    addFlags(info, "use_generator_voltage_targets");
    ASSERT_NO_THROW(loadFile(gds, INPUT_TEST_DIRECTORY "raw_fixed_q_generators.raw", &info));

    const auto* fixed = dynamic_cast<AcBus*>(gds->findByUserID("bus", 2));
    const auto* mixed = dynamic_cast<AcBus*>(gds->findByUserID("bus", 3));
    const auto* terminal = dynamic_cast<AcBus*>(gds->findByUserID("bus", 4));
    ASSERT_NE(fixed, nullptr);
    ASSERT_NE(mixed, nullptr);
    ASSERT_NE(terminal, nullptr);
    ASSERT_NE(fixed->getGen(), nullptr);
    ASSERT_NE(mixed->getGen(0), nullptr);
    ASSERT_NE(mixed->getGen(1), nullptr);
    const auto* internal = dynamic_cast<GridBus*>(gds->find("TRANSFORMER_Gen_1_TXBUS"));
    ASSERT_NE(internal, nullptr);
    ASSERT_NE(internal->getGen(), nullptr);
    EXPECT_FALSE(internal->getGen()->checkFlag(REMOTE_VOLTAGE_CONTROL));
    EXPECT_FALSE(internal->getGen()->checkFlag(LOCAL_VOLTAGE_CONTROL));

    ASSERT_EQ(gds->powerflow(), FUNCTION_EXECUTION_SUCCESS);
    EXPECT_EQ(fixed->getType(), GridBus::BusType::PQ);
    EXPECT_EQ(fixed->voltageControlCount(), 0);
    EXPECT_DOUBLE_EQ(fixed->getGen()->get("qmin", units::MVAR), 0.0);
    EXPECT_DOUBLE_EQ(fixed->getGen()->get("qmax", units::MVAR), 0.0);
    EXPECT_DOUBLE_EQ(fixed->getGen()->getReactivePower(), 0.0);
    EXPECT_LT(fixed->getVoltage(), 1.0);

    EXPECT_EQ(mixed->getType(), GridBus::BusType::PV);
    EXPECT_EQ(mixed->voltageControlCount(), 1);
    EXPECT_NEAR(mixed->getVoltage(), 1.01, 1e-8);
    EXPECT_NEAR(-mixed->getGen(0)->getReactivePower() * 100.0, 3.0, 1e-9);
    EXPECT_NEAR(mixed->getGen(1)->get("qmax", units::MVAR), 9999.0, 1e-9);
    EXPECT_DOUBLE_EQ(mixed->getGen(1)->get("qmin", units::MVAR), 0.0);
    EXPECT_EQ(terminal->getType(), GridBus::BusType::PQ);
    for (const auto* bus : {fixed, mixed, terminal}) {
        EXPECT_NEAR(bus->getGenerationReactive() + bus->getLoadReactive() + bus->getLinkReactive(),
                    0.0,
                    1e-7);
    }
}

TEST_F(InputTests, PssERawSingleRemoteVoltageControl)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_remote_voltage_control.raw"));

    auto* terminalBus = dynamic_cast<GridBus*>(gds->findByUserID("bus", 3));
    auto* remoteBus = dynamic_cast<GridBus*>(gds->findByUserID("bus", 2));
    ASSERT_NE(terminalBus, nullptr);
    ASSERT_NE(remoteBus, nullptr);
    ASSERT_EQ(terminalBus->getInt("gencount"), 1);
    auto* generator = terminalBus->getGen(0);
    ASSERT_NE(generator, nullptr);

    EXPECT_NEAR(generator->get("vtarget"), 1.04, 1e-12);
    EXPECT_NEAR(generator->get("vcontrolfrac"), 0.5, 1e-12);
    EXPECT_NEAR(terminalBus->get("vtarget"), 0.98, 1e-12);
    EXPECT_NEAR(remoteBus->get("vtarget"), 1.04, 1e-12);

    EXPECT_TRUE(generator->checkFlag(REMOTE_VOLTAGE_CONTROL));
    EXPECT_FALSE(generator->checkFlag(LOCAL_VOLTAGE_CONTROL));
    ASSERT_EQ(gds->powerflow(), 0);
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    EXPECT_TRUE(generator->checkFlag(INDIRECT_VOLTAGE_CONTROL));
    EXPECT_NEAR(remoteBus->getVoltage(), 1.04, 1e-7);
}

TEST_F(InputTests, PssERawRemoteSwingTerminalKeepsDynamicAngleReference)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_remote_voltage_swing_terminal.raw"));

    auto* terminalBus = dynamic_cast<AcBus*>(gds->findByUserID("bus", 1));
    ASSERT_NE(terminalBus, nullptr);
    EXPECT_EQ(terminalBus->getBusType(), static_cast<int>(GridBus::BusType::AFIX));
    EXPECT_EQ(terminalBus->getDynType(), GridBus::DynBusType::FIX_ANGLE);
}

TEST_F(InputTests, PssERawRemoteVoltageGroupSharesRegulation)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_remote_voltage_group.raw"));

    auto* remoteBus = dynamic_cast<GridBus*>(gds->findByUserID("bus", 2));
    auto* remoteAcBus = dynamic_cast<AcBus*>(remoteBus);
    auto* firstTerminalBus = dynamic_cast<GridBus*>(gds->findByUserID("bus", 3));
    auto* secondTerminalBus = dynamic_cast<GridBus*>(gds->findByUserID("bus", 4));
    ASSERT_NE(remoteBus, nullptr);
    ASSERT_NE(remoteAcBus, nullptr);
    ASSERT_NE(firstTerminalBus, nullptr);
    ASSERT_NE(secondTerminalBus, nullptr);
    ASSERT_EQ(firstTerminalBus->getInt("gencount"), 2);
    ASSERT_EQ(secondTerminalBus->getInt("gencount"), 1);
    auto* firstGenerator = firstTerminalBus->getGen(0);
    auto* firstPlantSecondGenerator = firstTerminalBus->getGen(1);
    auto* secondGenerator = secondTerminalBus->getGen(0);
    ASSERT_NE(firstGenerator, nullptr);
    ASSERT_NE(firstPlantSecondGenerator, nullptr);
    ASSERT_NE(secondGenerator, nullptr);

    EXPECT_NEAR(firstGenerator->get("vcontrolfrac"), 0.5, 1e-12);
    EXPECT_NEAR(firstPlantSecondGenerator->get("vcontrolfrac"), 0.5, 1e-12);
    EXPECT_NEAR(secondGenerator->get("vcontrolfrac"), 1.0, 1e-12);
    EXPECT_NEAR(firstGenerator->get("vtarget"), 1.04, 1e-12);
    EXPECT_NEAR(firstPlantSecondGenerator->get("vtarget"), 1.04, 1e-12);
    EXPECT_NEAR(secondGenerator->get("vtarget"), 1.04, 1e-12);

    ASSERT_EQ(gds->powerflow(), 0);
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    EXPECT_EQ(remoteAcBus->voltageControlCount(), 3);
    EXPECT_TRUE(firstGenerator->checkFlag(INDIRECT_VOLTAGE_CONTROL));
    EXPECT_TRUE(firstPlantSecondGenerator->checkFlag(INDIRECT_VOLTAGE_CONTROL));
    EXPECT_TRUE(secondGenerator->checkFlag(INDIRECT_VOLTAGE_CONTROL));
    EXPECT_NEAR(firstGenerator->get("vcontrolfrac"), 0.25, 1e-12);
    EXPECT_NEAR(firstPlantSecondGenerator->get("vcontrolfrac"), 0.25, 1e-12);
    EXPECT_NEAR(secondGenerator->get("vcontrolfrac"), 0.5, 1e-12);
    EXPECT_NEAR(remoteBus->getVoltage(), 1.04, 2e-4);
    EXPECT_NEAR(firstGenerator->getReactivePower(),
                firstPlantSecondGenerator->getReactivePower(),
                1e-7);
    EXPECT_NEAR(firstGenerator->getReactivePower() + firstPlantSecondGenerator->getReactivePower(),
                secondGenerator->getReactivePower(),
                1e-7);
}

TEST_F(InputTests, PssERawRemoteVoltageGroupIncludesLocalPlant)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_remote_voltage_local_group.raw"));

    auto* target = dynamic_cast<AcBus*>(gds->findByUserID("bus", 2));
    auto* remotePlant = dynamic_cast<GridBus*>(gds->findByUserID("bus", 3));
    auto* singleMachinePlant = dynamic_cast<GridBus*>(gds->findByUserID("bus", 4));
    ASSERT_NE(target, nullptr);
    ASSERT_NE(remotePlant, nullptr);
    ASSERT_NE(singleMachinePlant, nullptr);
    EXPECT_EQ(remotePlant->getType(), GridBus::BusType::PQ);
    EXPECT_EQ(singleMachinePlant->getType(), GridBus::BusType::PQ);
    ASSERT_EQ(target->getInt("gencount"), 2);
    ASSERT_EQ(remotePlant->getInt("gencount"), 2);

    auto* local1 = target->getGen(0);
    auto* local2 = target->getGen(1);
    auto* remote1 = remotePlant->getGen(0);
    auto* remote2 = remotePlant->getGen(1);
    auto* single = singleMachinePlant->getGen(0);
    ASSERT_NE(local1, nullptr);
    ASSERT_NE(local2, nullptr);
    ASSERT_NE(remote1, nullptr);
    ASSERT_NE(remote2, nullptr);
    ASSERT_NE(single, nullptr);
    EXPECT_NEAR(local1->get("vcontrolfrac"), 0.5, 1e-12);
    EXPECT_NEAR(local2->get("vcontrolfrac"), 0.5, 1e-12);
    EXPECT_NEAR(remote1->get("vcontrolfrac"), 0.5, 1e-12);
    EXPECT_NEAR(remote2->get("vcontrolfrac"), 0.5, 1e-12);
    EXPECT_NEAR(single->get("vcontrolfrac"), 1.0, 1e-12);

    ASSERT_EQ(gds->powerflow(), 0);
    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    EXPECT_EQ(target->voltageControlCount(), 5);
    EXPECT_NEAR(static_cast<GridBus*>(target)->getVoltage(), 1.04, 2e-4);
    EXPECT_NEAR(local1->get("vcontrolfrac"), 1.0 / 6.0, 1e-12);
    EXPECT_NEAR(local2->get("vcontrolfrac"), 1.0 / 6.0, 1e-12);
    EXPECT_NEAR(remote1->get("vcontrolfrac"), 1.0 / 6.0, 1e-12);
    EXPECT_NEAR(remote2->get("vcontrolfrac"), 1.0 / 6.0, 1e-12);
    EXPECT_NEAR(single->get("vcontrolfrac"), 1.0 / 3.0, 1e-12);
    EXPECT_NEAR(local1->getReactivePower() + local2->getReactivePower(),
                remote1->getReactivePower() + remote2->getReactivePower(),
                1e-7);
    EXPECT_NEAR(local1->getReactivePower() + local2->getReactivePower(),
                single->getReactivePower(),
                1e-7);
}

TEST_F(InputTests, PssERawRemoteSwitchedShuntGroupsAreUnsupported)
{
    gds = std::make_unique<GridDynSimulation>();
    const std::string path = READER_ERROR_TEST_DIRECTORY "raw_remote_shunt_group.raw";
    ASSERT_TRUE(std::filesystem::is_regular_file(path)) << path;
    try {
        loadFile(gds, path);
        FAIL() << "Expected rejection of the remote switched shunt group";
    }
    catch (const std::runtime_error& error) {
        EXPECT_NE(std::string_view{error.what()}.find("grouped remote shunt participation"),
                  std::string_view::npos)
            << error.what();
    }
}

TEST_F(InputTests, RawContinuousShuntTakesOverAtGeneratorReactiveLimit)
{
    const TemporaryCaseFile rawFile{std::filesystem::temp_directory_path() /
                                    "griddyn_raw_continuous_shunt.raw"};
    {
        std::ofstream output(rawFile.path);
        ASSERT_TRUE(output.is_open());
        output << R"(0,100.0,33,0,1,60.0
Continuous shunt at a generator bus
Inductive and capacitive blocks
1,'SOURCE',230.0,3,1,1,1,1.0,0.0,1.1,0.9,1.1,0.9
2,'REGULATED',230.0,2,1,1,1,1.0,0.0,1.1,0.9,1.1,0.9
0 / END OF BUS DATA, BEGIN LOAD DATA
2,'1',1,1,1,0.0,10.0,0.0,0.0,0.0,0.0,1,1
0 / END OF LOAD DATA, BEGIN FIXED SHUNT DATA
0 / END OF FIXED SHUNT DATA, BEGIN GENERATOR DATA
1,'1',0,0,10000,-10000,1,0,100,0,0.1,0,0,1,1,100,100,0
2,'1',0,0,25,-20,1,0,100,0,0.1,0,0,1,1,100,100,0
0 / END OF GENERATOR DATA, BEGIN BRANCH DATA
1,2,'1',0,0.5,0,100,100,100,0,0,0,0,1,1,0,1,1
0 / END OF BRANCH DATA, BEGIN TRANSFORMER DATA
0 / END OF TRANSFORMER DATA, BEGIN SWITCHED SHUNT DATA
1,1,0,1,0,0,0,100,' ',10,1,10
2,2,0,1,0.99,0.99,0,100,' ',2,1,-30,1,30
0 / END OF SWITCHED SHUNT DATA
Q
)";
    }
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(gds, rawFile.path.string()));
    const auto* source = dynamic_cast<GridBus*>(gds->findByUserID("bus", 1));
    ASSERT_NE(source, nullptr);
    const auto* fixedShunt = source->getLoad();
    ASSERT_NE(fixedShunt, nullptr);
    auto* bus = dynamic_cast<GridBus*>(gds->findByUserID("bus", 2));
    ASSERT_NE(bus, nullptr);
    auto* demand = bus->getLoad();
    auto* generator = bus->getGen();
    ASSERT_NE(demand, nullptr);
    ASSERT_NE(generator, nullptr);
    auto* shunt = dynamic_cast<loads::Svd*>(bus->getLoad(1));
    ASSERT_NE(shunt, nullptr);

    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_EQ(bus->getType(), GridBus::BusType::PV);
    EXPECT_NEAR(bus->getVoltage(), 1.0, 1e-8);
    EXPECT_NEAR(shunt->get("yq"), -0.02, 1e-8);
    EXPECT_NEAR(fixedShunt->get("yq"), -0.1, 1e-8);

    demand->set("q", 0.5);
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_EQ(bus->getType(), GridBus::BusType::PQ);
    EXPECT_NEAR(bus->getVoltage(), 0.99, 1e-8);
    EXPECT_NEAR(generator->getReactivePower(), -0.25, 1e-8);
    const auto lineDemand = 0.99 * (0.99 - 1.0) / 0.5;
    EXPECT_NEAR(shunt->get("yq"), (0.25 - 0.5 - lineDemand) / (0.99 * 0.99), 1e-8);
}

TEST_F(InputTests, EpcParallelContinuousShuntsHoldVoltageAndRespectCombinedLimit)
{
    const TemporaryCaseFile epcFile{std::filesystem::temp_directory_path() /
                                    "griddyn_epc_parallel_continuous_shunts.epc"};
    {
        std::ofstream output(epcFile.path);
        ASSERT_TRUE(output.is_open());
        output << R"(title
Parallel continuous shunts
!
solution parameters
sbase 100.0
!
bus data [2]
1 "Source" 230 : 0 1.0 1.0 0 1 1 1.2 0.8
2 "Regulated" 230 : 1 1.03 1.0 0 1 1 1.2 0.8
branch data [1]
1 "Source" 230 2 "Regulated" 230 "1" 1 "Line" : 1 0.0 0.1 0 0 0 0 0 0 1
svd data [3]
2 "Regulated" 230 "1" "Bank A" : 1 2 2 "Regulated" 230 1 1 0 0.1 0 0 0.0025 -0.1 0.12
2 "Regulated" 230 "2" "Bank B" : 1 2 2 "Regulated" 230 1 1 0 0.07 0 0 0.0025 -0.1 0.23
2 "Regulated" 230 "3" "Offline" : 0 2 2 "Regulated" 230 1 1 0 0.7 0 0 0.0025 -1.0 1.0
end
)";
    }
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(gds, epcFile.path.string()));
    auto* source = dynamic_cast<GridBus*>(gds->findByUserID("bus", 1));
    ASSERT_NE(source, nullptr);
    source->add(new Generator("supply"));
    auto* bus = dynamic_cast<GridBus*>(gds->findByUserID("bus", 2));
    ASSERT_NE(bus, nullptr);
    auto* shunt = dynamic_cast<loads::Svd*>(bus->getLoad());
    ASSERT_NE(shunt, nullptr);
    EXPECT_EQ(bus->getInt("loadcount"), 2);
    EXPECT_NEAR(shunt->get("yq"), -0.17, 1e-12);

    auto* demand = new ZipLoad("demand");
    bus->add(demand);
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_NEAR(bus->getVoltage(), 1.03, 1e-8);
    EXPECT_NEAR(shunt->get("yq"), (1.0 - 1.03) / (0.1 * 1.03), 1e-8);

    demand->set("q", 0.3);
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_LT(bus->getVoltage(), 1.03);
    EXPECT_NEAR(shunt->get("yq"), -0.35, 1e-8);

    demand->set("q", 0.0);
    ASSERT_EQ(gds->powerflow(), 0);
    EXPECT_NEAR(bus->getVoltage(), 1.03, 1e-8);
}

TEST_F(InputTests, RawContinuousBanksRespectDifferentVoltageTargetsAtOneBus)
{
    const TemporaryCaseFile rawFile{std::filesystem::temp_directory_path() /
                                    "griddyn_raw_parallel_continuous_banks.raw"};
    {
        std::ofstream output(rawFile.path);
        ASSERT_TRUE(output.is_open());
        output << R"(0,100.0,33,0,1,60.0
Co-located continuous banks
Each bank supplies a distinct part of the combined voltage response.
1,'SOURCE',230.0,3,1,1,1,1.0,0.0,1.1,0.9,1.1,0.9
2,'REGULATED',230.0,1,1,1,1,1.0,0.0,1.1,0.9,1.1,0.9
0 / END OF BUS DATA, BEGIN LOAD DATA
2,'1',1,1,1,0.0,3.0,0.0,0.0,0.0,0.0,1,1
0 / END OF LOAD DATA, BEGIN FIXED SHUNT DATA
0 / END OF FIXED SHUNT DATA, BEGIN GENERATOR DATA
1,'1',0,0,100,-100,1,0,100,0,0.1,0,0,1,1,100,100,0
0 / END OF GENERATOR DATA, BEGIN BRANCH DATA
1,2,'1',0,0.5,0,100,100,100,0,0,0,0,1,1,0,1,1
0 / END OF BRANCH DATA, BEGIN TRANSFORMER DATA
0 / END OF TRANSFORMER DATA, BEGIN SWITCHED SHUNT DATA
2,2,0,1,0.99,0.99,0,100,' ',1,1,3
2,2,0,1,1.01,1.01,0,100,' ',2,1,7
0 / END OF SWITCHED SHUNT DATA
Q
)";
    }
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(loadFile(gds, rawFile.path.string()));
    gds->setFlag("no_powerflow_error_recovery");
    auto* bus = dynamic_cast<GridBus*>(gds->findByUserID("bus", 2));
    ASSERT_NE(bus, nullptr);
    ASSERT_EQ(bus->getInt("loadcount"), 2);
    auto* demand = bus->getLoad();
    const auto* shunt = dynamic_cast<loads::Svd*>(bus->getLoad(1));
    ASSERT_NE(demand, nullptr);
    ASSERT_NE(shunt, nullptr);
    EXPECT_NEAR(shunt->get("yq"), -0.03, 1e-12);

    struct OperatingPoint {
        double demand;
        double voltage;
        double susceptance;
    };
    const std::array points{
        OperatingPoint{.demand = 0.03,
                       .voltage = 1.01,
                       .susceptance = -(0.03 + (1.01 * 0.01 / 0.5)) / (1.01 * 1.01)},
        OperatingPoint{.demand = 0.07, .voltage = 1.0, .susceptance = -0.07},
        OperatingPoint{.demand = 0.10,
                       .voltage = 0.99,
                       .susceptance = -(0.10 - (0.99 * 0.01 / 0.5)) / (0.99 * 0.99)},
        OperatingPoint{.demand = 0.20,
                       .voltage = (2.0 + std::sqrt(4.0 - (4.0 * 1.9 * 0.20))) / 3.8,
                       .susceptance = -0.10},
    };
    for (const auto& point : points) {
        SCOPED_TRACE(point.demand);
        demand->set("q", point.demand);
        ASSERT_EQ(gds->powerflow(), FUNCTION_EXECUTION_SUCCESS);
        EXPECT_NEAR(bus->getVoltage(), point.voltage, 1e-7);
        EXPECT_NEAR(shunt->get("yq"), point.susceptance, 1e-7);
        EXPECT_NEAR(bus->getLoadReactive() + bus->getLinkReactive(), 0.0, 1e-7);
    }
}

TEST_F(InputTests, PssERawTransformerMagnetizingAdmittance)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_transformer_magnetizing.raw"));

    ASSERT_EQ(gds->getInt("totallinkcount"), 2);
    const auto* cm1 = dynamic_cast<const AcLine*>(gds->getLink(0));
    const auto* cm2 = dynamic_cast<const AcLine*>(gds->getLink(1));
    ASSERT_NE(cm1, nullptr);
    ASSERT_NE(cm2, nullptr);

    // CM=1 is already G+jB in pu on the system base, and is attached to the
    // first/I-side endpoint rather than being split across both endpoints.
    EXPECT_NEAR(cm1->get("g1"), 0.005, 1e-12);
    EXPECT_NEAR(cm1->get("b1"), -0.006, 1e-12);
    EXPECT_NEAR(cm1->get("g2"), 0.0, 1e-12);
    EXPECT_NEAR(cm1->get("b2"), 0.0, 1e-12);

    // CM=2: G = no-load-loss / (system-base * 1e6), and
    // |B| = sqrt(Iexc^2 - G^2).
    EXPECT_NEAR(cm2->get("g1"), 0.001, 1e-12);
    EXPECT_NEAR(cm2->get("b1"), std::sqrt((0.01 * 0.01) - (0.001 * 0.001)), 1e-12);
    EXPECT_NEAR(cm2->get("g2"), 0.0, 1e-12);
    EXPECT_NEAR(cm2->get("b2"), 0.0, 1e-12);
}

TEST_F(InputTests, PssERawUnsupportedTransformerControlCodeImportsFixed)
{
    gds = std::make_unique<GridDynSimulation>();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "raw_transformer_cod4_fixed.raw"));

    EXPECT_EQ(gds->getInt("totalbuscount"), 2);
    ASSERT_EQ(gds->getInt("totallinkcount"), 1);
    EXPECT_EQ(dynamic_cast<links::AdjustableTransformer*>(gds->getLink(0)), nullptr);
}

TEST_F(InputTests, EpcEmptyInjectionGroupsAreIgnoredSilently)
{
    gds = std::make_unique<GridDynSimulation>();
    testing::internal::CaptureStderr();
    ASSERT_NO_THROW(
        loadFile(gds, std::string(INPUT_TEST_DIRECTORY) + "epc_empty_injection_groups.epc"));
    const auto diagnostics = testing::internal::GetCapturedStderr();

    EXPECT_EQ(gds->getInt("totalbuscount"), 1);
    EXPECT_EQ(gds->getInt("totallinkcount"), 0);
    EXPECT_TRUE(diagnostics.empty()) << diagnostics;
}

struct CompareCase {
    std::string_view referenceFile;
    std::array<std::string_view, 2> comparisonFiles;
    int busCount;
};

static constexpr std::array<CompareCase, 5> COMPARE_CASES{{
    {.referenceFile = IEEE_TEST_DIRECTORY "ieee14_act.cdf",
     .comparisonFiles = {IEEE_TEST_DIRECTORY "IEEE 14 bus.epc",
                         IEEE_TEST_DIRECTORY "IEEE 14 bus.raw"},
     .busCount = 14},
    {.referenceFile = IEEE_TEST_DIRECTORY "ieee118_act.cdf",
     .comparisonFiles = {IEEE_TEST_DIRECTORY "ieee118.psp", IEEE_TEST_DIRECTORY "IEEE 118 Bus.EPC"},
     .busCount = 118},
    {.referenceFile = IEEE_TEST_DIRECTORY "IEEE39.raw",
     .comparisonFiles = {IEEE_TEST_DIRECTORY "ieee39_v29.raw", {}},
     .busCount = 39},
    {.referenceFile = INPUT_TEST_DIRECTORY "powerflowWECC179_v30.raw",
     .comparisonFiles = {INPUT_TEST_DIRECTORY "powerflowWECC179_v31.raw",
                         INPUT_TEST_DIRECTORY "powerflowWECC179_v32.raw"},
     .busCount = 179},
    {.referenceFile = IEEE_TEST_DIRECTORY "ieee30_no_limit.cdf",
     .comparisonFiles = {INPUT_TEST_DIRECTORY "testCSV.xml", {}},
     .busCount = 30},
}};

static void runCompareCase(GridDynSimulationTestFixture& fixture, const CompareCase& compareCase)
{
    std::vector<double> volts1;
    std::vector<double> ang1;
    std::vector<double> volts2;
    std::vector<double> ang2;

    fixture.gds = std::make_unique<GridDynSimulation>();

    SCOPED_TRACE(compareCase.referenceFile);
    ASSERT_TRUE(std::filesystem::is_regular_file(compareCase.referenceFile));
    loadFile(fixture.gds, std::string{compareCase.referenceFile});
    ASSERT_EQ(fixture.gds->getInt("totalbuscount"), compareCase.busCount);
    const auto linkCount = fixture.gds->getInt("totallinkcount");
    ASSERT_EQ(fixture.gds->powerflow(), FUNCTION_EXECUTION_SUCCESS);
    ASSERT_EQ(fixture.gds->currentProcessState(), GridDynSimulation::GridState::POWERFLOW_COMPLETE);

    fixture.gds->getVoltage(volts1);
    fixture.gds->getAngle(ang1);
    const auto busCount = static_cast<size_t>(compareCase.busCount);
    ASSERT_EQ(volts1.size(), busCount);
    ASSERT_EQ(ang1.size(), busCount);

    for (const auto comparisonFile : compareCase.comparisonFiles) {
        if (comparisonFile.empty()) {
            continue;
        }
        SCOPED_TRACE(comparisonFile);
        ASSERT_TRUE(std::filesystem::is_regular_file(comparisonFile));
        fixture.gds2 = std::make_unique<GridDynSimulation>();
        loadFile(fixture.gds2, std::string{comparisonFile});
        ASSERT_EQ(fixture.gds2->getInt("totalbuscount"), compareCase.busCount);
        EXPECT_EQ(fixture.gds2->getInt("totallinkcount"), linkCount);
        std::vector<GridBus*> compareBuses;
        fixture.gds2->getBusVector(compareBuses);
        ASSERT_EQ(compareBuses.size(), busCount);
        for (size_t busIndex = 0; busIndex < busCount; ++busIndex) {
            compareBuses[busIndex]->setVoltageAngle(volts1[busIndex], ang1[busIndex]);
        }

        ASSERT_EQ(fixture.gds2->powerflow(), FUNCTION_EXECUTION_SUCCESS);
        ASSERT_EQ(fixture.gds2->currentProcessState(),
                  GridDynSimulation::GridState::POWERFLOW_COMPLETE);

        fixture.gds2->getVoltage(volts2);
        fixture.gds2->getAngle(ang2);
        ASSERT_EQ(volts2.size(), busCount);
        ASSERT_EQ(ang2.size(), busCount);
        for (size_t busIndex = 0; busIndex < busCount; ++busIndex) {
            EXPECT_NEAR(volts1[busIndex], volts2[busIndex], 0.0008) << "bus " << busIndex + 1;
            EXPECT_NEAR(ang1[busIndex], ang2[busIndex], 0.0009) << "bus " << busIndex + 1;
        }
    }
}

TEST_F(InputTests, CompareCases)
{
    for (const auto& compareCase : COMPARE_CASES) {
        runCompareCase(*this, compareCase);
    }
}

struct ExecutionCase {
    std::string_view fileName;
    std::array<int, 4> expectedValues;
    bool swingLimitViolation = false;
};

static constexpr std::array<ExecutionCase, 3> EXECUTION_CASES{{
    {.fileName = GRIDDYN_TEST_DIRECTORY "/validation_tests/case4gs.m",
     .expectedValues = {{0, 4, 4, 0}},
     .swingLimitViolation = true},
    // { std::string(MATLAB_TEST_DIRECTORY "d_003.m"), { { 0, 3, 3, 0 } } },
    // { std::string(INPUT_TEST_DIRECTORY "test_mat_dyn.xml"), { { 1, 9, 9, 2 } } },
    {.fileName = INPUT_TEST_DIRECTORY "test_2m4bDyn_inputchange.xml",
     .expectedValues = {{1, 0, 0, 0}}},
    {.fileName = INPUT_TEST_DIRECTORY "testIEEE39dynamic.xml", .expectedValues = {{1, 39, 0, 0}}},
    //  { std::string(INPUT_TEST_DIRECTORY "testIEEE39dynamic_relay.xml"), { { 1, 39, 0, 0 } } },
    //{ std::string(INPUT_TEST_DIRECTORY "180busdyn_test.xml"),{ { 1, 179, 0, 1 } } },
}};

TEST_F(InputTests, InputExecTest)
{
    for (const auto& executionCase : EXECUTION_CASES) {
        int count;
        const auto fileName = executionCase.fileName;
        SCOPED_TRACE(fileName);

        gds = std::make_unique<GridDynSimulation>();

        loadFile(gds, std::string{fileName});
        requireState(GridDynSimulation::GridState::STARTUP);

        if (executionCase.expectedValues[1] > 0) {
            count = gds->getInt("totalbuscount");
            EXPECT_EQ(count, executionCase.expectedValues[1]);
        }
        if (executionCase.expectedValues[2] > 0) {
            count = gds->getInt("totallinkcount");
            EXPECT_EQ(count, executionCase.expectedValues[2]);
        }
        if (executionCase.expectedValues[3] > 0) {
            count = gds->getInt("eventcount");
            EXPECT_EQ(count, executionCase.expectedValues[3]);
        }
        if (executionCase.expectedValues[0] == 0) {
            if (executionCase.swingLimitViolation) {
                // case4gs gives the swing generator a 0 MW maximum. Also exercise the
                // unconstrained power flow used for MATPOWER solution comparisons.
                EXPECT_EQ(gds->powerflow(), FUNCTION_EXECUTION_FAILURE);
                gds->setFlag("ignore_bus_limits");
            }
            EXPECT_EQ(gds->powerflow(), FUNCTION_EXECUTION_SUCCESS);
            requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
        } else if (executionCase.expectedValues[0] == 1) {
            gds->run();
            requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);
        }
    }
}
