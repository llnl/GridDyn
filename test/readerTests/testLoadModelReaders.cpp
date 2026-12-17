/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "griddyn/GridBus.h"
#include "griddyn/Load.h"
#include "griddyn/loads/IEELLoad.h"
#include "griddyn/loads/MotorLoad.h"
#include "griddyn/loads/Svd.h"
#include "griddyn/loads/ZipLoad.h"
#include "griddyn/primary/AcBus.h"
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {
class TemporaryLoadModelFile {
  public:
    std::filesystem::path path;

    TemporaryLoadModelFile(std::string_view suffix, std::string_view contents)
    {
        const auto* test = ::testing::UnitTest::GetInstance()->current_test_info();
        path = std::filesystem::temp_directory_path() /
            (std::string{"griddyn_"} + test->test_suite_name() + "_" + test->name() +
             std::string{suffix});
        std::ofstream output(path);
        if (!output.is_open()) {
            throw std::runtime_error("cannot create load reader fixture " + path.string());
        }
        output << contents;
    }

    ~TemporaryLoadModelFile()
    {
        std::error_code error;
        std::filesystem::remove(path, error);
    }
};

std::unique_ptr<griddyn::GridDynSimulation> makeLoadReaderNetwork()
{
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    auto* selected = new griddyn::AcBus("selected");
    selected->setUserID(10);
    auto* first = new griddyn::ZipLoad(0.6, 0.25, "first");
    first->setUserID(1);
    selected->add(first);
    auto* second = new griddyn::ZipLoad(0.2, 0.1, "second");
    second->setUserID(2);
    second->disable();
    second->disconnect();
    selected->add(second);
    auto* fixedShunt = new griddyn::ZipLoad(0.0, 0.15, "fixed_shunt");
    fixedShunt->setFixedShunt();
    selected->add(fixedShunt);
    selected->add(new griddyn::loads::Svd("controlled_shunt"));
    selected->add(new griddyn::loads::MotorLoad("existing_motor"));
    simulation->add(selected);
    auto* other = new griddyn::AcBus("other");
    other->setUserID(20);
    other->add(new griddyn::ZipLoad(0.4, 0.1, "unselected"));
    simulation->add(other);
    return simulation;
}

constexpr std::string_view busIEELRecord =
    "10 'IEELBL' 'BL' 0.2 0.3 0.5 1 0 0 2.3 -0.7 0.5 1.5 0 1.2 0 0 /\n";
constexpr std::string_view systemIEELRecord = "0 'IEELAL' '*' 1 0 0 1 0 0 0 0 2 0 0 2 0 0 /\n";

void expectBusIEELResponse(griddyn::GridLoad& load, double baseP, double baseQ)
{
    const griddyn::IOdata inputs{1.1, 0.0, 1.04};
    EXPECT_NEAR(load.getRealPower(inputs, griddyn::emptyStateData, griddyn::cLocalSolverMode),
                baseP * ((0.2 * std::sqrt(1.1)) + (0.3 * std::pow(1.1, 1.5)) + 0.5) * 1.092,
                1e-12);
    EXPECT_NEAR(load.getReactivePower(inputs, griddyn::emptyStateData, griddyn::cLocalSolverMode),
                baseQ * std::pow(1.1, 1.2) * 0.972,
                1e-12);
}
}  // namespace

TEST(LoadModelReaderTests, IeelblAssignsAllBusLoadsAndPreservesOtherDevices)
{
    auto simulation = makeLoadReaderNetwork();
    auto* selected = static_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 10));
    auto* other = static_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 20));
    std::array<griddyn::GridLoad*, 3> retained{selected->getLoad(2),
                                               selected->getLoad(3),
                                               selected->getLoad(4)};
    auto* unselected = other->getLoad(0);
    TemporaryLoadModelFile file{".dyr", busIEELRecord};
    ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
    ASSERT_NE(dynamic_cast<griddyn::loads::IEELLoad*>(selected->getLoad(0)), nullptr);
    ASSERT_NE(dynamic_cast<griddyn::loads::IEELLoad*>(selected->getLoad(1)), nullptr);
    EXPECT_EQ(selected->getLoad(0)->getName(), "first");
    EXPECT_EQ(selected->getLoad(0)->getUserID(), 1U);
    EXPECT_EQ(selected->getLoad(1)->getName(), "second");
    EXPECT_EQ(selected->getLoad(1)->getUserID(), 2U);
    EXPECT_FALSE(selected->getLoad(1)->isEnabled());
    EXPECT_FALSE(selected->getLoad(1)->isConnected());
    expectBusIEELResponse(*selected->getLoad(0), 0.6, 0.25);
    selected->getLoad(1)->enable();
    selected->getLoad(1)->reconnect();
    expectBusIEELResponse(*selected->getLoad(1), 0.2, 0.1);
    for (std::size_t index = 0; index < retained.size(); ++index) {
        EXPECT_EQ(selected->getLoad(static_cast<index_t>(index + 2)), retained[index]);
    }
    EXPECT_EQ(other->getLoad(0), unselected);
}

TEST(LoadModelReaderTests, IeelblOverridesSystemTemplateInEitherRecordOrder)
{
    for (bool busFirst : {false, true}) {
        SCOPED_TRACE(busFirst);
        auto simulation = makeLoadReaderNetwork();
        const std::string records = busFirst ?
            std::string{busIEELRecord} + std::string{systemIEELRecord} :
            std::string{systemIEELRecord} + std::string{busIEELRecord};
        TemporaryLoadModelFile file{".dyr", records};
        ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
        auto* selected = static_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 10));
        auto* other = static_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 20));
        expectBusIEELResponse(*selected->getLoad(0), 0.6, 0.25);
        EXPECT_NEAR(other->getLoad(0)->getRealPower(1.1), 0.4 * 1.21, 1e-12);
        EXPECT_NEAR(other->getLoad(0)->getReactivePower(1.1), 0.1 * 1.21, 1e-12);
    }
}

TEST(LoadModelReaderTests, IeelblImportsCorpusCurrentAndImpedanceCharacteristic)
{
    struct Case {
        std::string_view record;
        double expectedP;
        double expectedQ;
    };
    // These four characteristics cover all 109 records in the Bus200 corpus.
    for (const auto& item :
         {Case{.record = "10 'IEELBL' BL 0 1 0 1 0 0 0 0 2 1 0 2 1 0 /\n",
               .expectedP = 0.66,
               .expectedQ = 0.3025},
          Case{.record = "10 'IEELBL' BL 1 0 0 1 0 0 0 0 2 1 0 2 1 0 /\n",
               .expectedP = 0.726,
               .expectedQ = 0.3025},
          Case{.record = "10 'IEELBL' BL 0 0.7 0.3 0.55 0.45 0 0 0 2 1 0 2 1 0 /\n",
               .expectedP = 0.642,
               .expectedQ = 0.290125},
          Case{.record = "10 'IEELBL' BL 0.7 0.3 0 0.7 0.3 0 0 0 2 1 0 2 1 0 /\n",
               .expectedP = 0.7062,
               .expectedQ = 0.29425}}) {
        SCOPED_TRACE(item.record);
        auto simulation = makeLoadReaderNetwork();
        TemporaryLoadModelFile file{".dyr", item.record};
        ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
        auto* selected = static_cast<griddyn::GridBus*>(simulation->findByUserID("bus", 10));
        ASSERT_NE(dynamic_cast<griddyn::ZipLoad*>(selected->getLoad(0)), nullptr);
        EXPECT_NEAR(selected->getLoad(0)->getRealPower(1.1), item.expectedP, 1e-12);
        EXPECT_NEAR(selected->getLoad(0)->getReactivePower(1.1), item.expectedQ, 1e-12);
    }
}

TEST(LoadModelReaderTests, IeelblRejectsInvalidScopeAndParameterRecords)
{
    for (const auto* record : {"0 'IEELBL' BL 1 0 0 1 0 0 0 0 2 0 0 2 0 0 /\n",
                               "-10 'IEELBL' BL 1 0 0 1 0 0 0 0 2 0 0 2 0 0 /\n",
                               "10x 'IEELBL' BL 1 0 0 1 0 0 0 0 2 0 0 2 0 0 /\n",
                               "99 'IEELBL' BL 1 0 0 1 0 0 0 0 2 0 0 2 0 0 /\n",
                               "10 'IEELBL' 1 1 0 0 1 0 0 0 0 2 0 0 2 0 0 /\n",
                               "10 'IEELBL' BL 1 0 0 1 0 0 0 0 2 0 0 2 0 /\n",
                               "10 'IEELBL' BL 1 0 0 1 0 0 0 0 2 0 0 2 0 0 0 /\n",
                               "10 'IEELBL' BL nan 0 0 1 0 0 0 0 2 0 0 2 0 0 /\n",
                               "10 'IEELBL' BL invalid 0 0 1 0 0 0 0 2 0 0 2 0 0 /\n"}) {
        SCOPED_TRACE(record);
        auto simulation = makeLoadReaderNetwork();
        TemporaryLoadModelFile file{".dyr", record};
        try {
            griddyn::loadFile(simulation.get(), file.path.string());
            ADD_FAILURE() << "invalid IEELBL record was accepted";
        }
        catch (const griddyn::InvalidParameterValue& error) {
            const std::string message{error.what()};
            EXPECT_NE(message.find(file.path.string() + ":1 IEELBL"), std::string::npos);
        }
    }
}

TEST(LoadModelReaderTests, IeelblImportsExternalBus200Records)
{
    const char* corpus = std::getenv("GRIDDYN_IEELBL_DYR");
    if (corpus == nullptr) {
        GTEST_SKIP() << "set GRIDDYN_IEELBL_DYR to the external Bus200 DYR file";
    }
    std::ifstream input(corpus);
    ASSERT_TRUE(input.is_open());
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    std::string records;
    std::string line;
    std::size_t recordCount = 0;
    std::unordered_map<index_t, std::pair<double, double>> referencePower;
    while (std::getline(input, line)) {
        if (!line.contains("'IEELBL'")) {
            continue;
        }
        // The observed Bus200 IEELBL records are individual, terminated cards.
        ASSERT_NE(line.find('/'), std::string::npos);
        std::istringstream header(line);
        index_t busNumber = 0;
        ASSERT_TRUE(static_cast<bool>(header >> busNumber));
        std::string modelName;
        std::string scope;
        ASSERT_TRUE(static_cast<bool>(header >> modelName >> scope));
        std::array<double, 14> parameters{};
        for (auto& value : parameters) {
            ASSERT_TRUE(static_cast<bool>(header >> value));
        }
        const auto characteristic = [&parameters](std::size_t start) {
            return (parameters[start] * std::pow(1.1, parameters[8 + start])) +
                (parameters[start + 1] * std::pow(1.1, parameters[9 + start])) +
                (parameters[start + 2] * std::pow(1.1, parameters[10 + start]));
        };
        referencePower[busNumber] = {0.6 * characteristic(0), 0.25 * characteristic(3)};
        ASSERT_EQ(simulation->findByUserID("bus", busNumber), nullptr);
        auto* bus = new griddyn::AcBus("corpus_bus_" + std::to_string(busNumber));
        bus->setUserID(busNumber);
        bus->add(new griddyn::ZipLoad(0.6, 0.25, "corpus_load"));
        simulation->add(bus);
        records += line + '\n';
        ++recordCount;
    }
    ASSERT_EQ(recordCount, 109U);
    TemporaryLoadModelFile file{".dyr", records};
    ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
    std::vector<griddyn::GridBus*> buses;
    simulation->getBusVector(buses);
    ASSERT_EQ(buses.size(), recordCount);
    for (auto* bus : buses) {
        SCOPED_TRACE(bus->getUserID());
        ASSERT_NE(dynamic_cast<griddyn::ZipLoad*>(bus->getLoad(0)), nullptr);
        EXPECT_NEAR(bus->getLoad(0)->getRealPower(1.0), 0.6, 1e-12);
        EXPECT_NEAR(bus->getLoad(0)->getReactivePower(1.0), 0.25, 1e-12);
        const auto [expectedP, expectedQ] = referencePower.at(bus->getUserID());
        EXPECT_NEAR(bus->getLoad(0)->getRealPower(1.1), expectedP, 1e-12);
        EXPECT_NEAR(bus->getLoad(0)->getReactivePower(1.1), expectedQ, 1e-12);
    }
}
