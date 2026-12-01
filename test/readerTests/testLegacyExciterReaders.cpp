/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ModelDescription.h"
#include "griddyn/GridBus.h"
#include "griddyn/events/Event.h"
#include "griddyn/exciters/ExciterESAC3A.h"
#include "griddyn/exciters/ExciterEXAC3.h"
#include "griddyn/exciters/ExciterEXST1.h"
#include "griddyn/exciters/ExciterEXST3.h"
#include "griddyn/exciters/ExciterIEEEX2.h"
#include "griddyn/exciters/ExciterIEEX2A.h"
#include "griddyn/generators/DynamicGenerator.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

namespace {
std::filesystem::path comparisonFile(std::string_view name)
{
    return std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" / name;
}

std::unique_ptr<griddyn::GridDynSimulation> dynamicCase()
{
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    griddyn::loadFile(simulation, comparisonFile("ieee14.raw").string());
    griddyn::loadFile(simulation, comparisonFile("ieee14_genrou.dyr").string());
    return simulation;
}

griddyn::DynamicGenerator* generatorAt(griddyn::GridDynSimulation& simulation, int busId)
{
    auto* bus = dynamic_cast<griddyn::GridBus*>(simulation.findByUserID("bus", busId));
    return bus == nullptr ? nullptr : dynamic_cast<griddyn::DynamicGenerator*>(bus->getGen(0));
}

struct TemporaryRecord {
    std::filesystem::path mPath;
    ~TemporaryRecord()
    {
        std::error_code error;
        std::filesystem::remove(mPath, error);
    }
};
}  // namespace

TEST(LegacyExciterReaderTests, DyrAndDydMapAllModelsAndHaveCoupledSolverJacobians)
{
    for (const auto* file : {"ieee14_legacy_exciters.dyr", "ieee14_legacy_exciters.dyd"}) {
        SCOPED_TRACE(file);
        auto simulation = dynamicCase();
        ASSERT_NO_THROW(griddyn::loadFile(simulation, comparisonFile(file).string()));
        const std::array<std::pair<int, std::string_view>, 5> models{std::pair{1, "ExciterESAC3A"},
                                                                     std::pair{2, "ExciterEXAC3"},
                                                                     std::pair{3, "ExciterIEEEX2"},
                                                                     std::pair{6, "ExciterIEEX2A"},
                                                                     std::pair{8, "ExciterEXST3"}};
        for (const auto& [bus, name] : models) {
            auto* generator = generatorAt(*simulation, bus);
            ASSERT_NE(generator, nullptr);
            auto* exciter = generator->find("exciter");
            ASSERT_NE(exciter, nullptr);
            EXPECT_EQ(exciter->getModelDescription().name(), name);
        }
        EXPECT_DOUBLE_EQ(generatorAt(*simulation, 2)->find("exciter")->get("klv"), 0.185);
        EXPECT_DOUBLE_EQ(generatorAt(*simulation, 1)->find("exciter")->get("vfemin"), 0.83);
        EXPECT_DOUBLE_EQ(generatorAt(*simulation, 3)->find("exciter")->get("tf2"), 0.2);
        EXPECT_DOUBLE_EQ(generatorAt(*simulation, 8)->find("exciter")->get("kj"), 200.0);
        ASSERT_EQ(simulation->dynInitialize(), 0);
        EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        for (const auto& mode :
             {griddyn::cDaeSolverMode, griddyn::cDynDiffSolverMode, griddyn::cDynAlgSolverMode}) {
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
        }
        ASSERT_EQ(simulation->run(0.1), 0);
        EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
    }
}

TEST(LegacyExciterReaderTests, ReferenceStepsLimitAndRecoverWithDynamicAndBypassedRegulators)
{
    for (const bool bypass : {false, true}) {
        SCOPED_TRACE(bypass);
        auto simulation = dynamicCase();
        griddyn::loadFile(simulation, comparisonFile("ieee14_legacy_exciters.dyr").string());
        if (bypass) {
            for (const auto bus : {2, 8}) {
                generatorAt(*simulation, bus)->find("exciter")->set("ta", 0.0);
            }
        }
        for (const auto bus : {1, 2, 3, 6, 8}) {
            auto* exciter = generatorAt(*simulation, bus)->find("exciter");
            const double reference = exciter->get("vref");
            auto increase = std::make_shared<griddyn::Event>(0.1);
            ASSERT_TRUE(increase->setTarget(exciter, "vref"));
            increase->setValue(reference + 0.02);
            simulation->add(increase);
            auto restore = std::make_shared<griddyn::Event>(0.4);
            ASSERT_TRUE(restore->setTarget(exciter, "vref"));
            restore->setValue(reference);
            simulation->add(restore);
        }
        ASSERT_EQ(simulation->dynInitialize(), 0);
        ASSERT_EQ(simulation->run(0.3), 0);
        EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        ASSERT_EQ(simulation->run(0.8), 0);
        EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        for (double value : simulation->getState(griddyn::cDaeSolverMode)) {
            EXPECT_TRUE(std::isfinite(value));
        }
    }
}

TEST(LegacyExciterReaderTests, CorpusParameterSetsImportAll148Records)
{
    auto simulation = dynamicCase();
    ASSERT_NO_THROW(
        griddyn::loadFile(simulation,
                          comparisonFile("ieee14_legacy_exciter_inventory.dyr").string()));
    ASSERT_NE(generatorAt(*simulation, 2)->find("exciter"), nullptr);
}

TEST(LegacyExciterReaderTests, InvalidRecordsPreserveExistingExciters)
{
    struct Record {
        std::string_view mName;
        std::string_view mPayload;
    };
    const std::array records{
        Record{.mName = "IEEEX2", .mPayload = ".02 100 .04 0 0 5 -5 1 1 .1 1 .2 1 0 2"},
        Record{.mName = "IEEEX2", .mPayload = ".02 100 .04 0 0 5 -5 1 1 .1 1 .2 1 0 2 nan"},
        Record{.mName = "IEEX2A", .mPayload = "0 100 -.04 0 0 5 -5 1 1 .1 1 1 0 2 0"},
        Record{.mName = "IEEX2A", .mPayload = "0 100 .04 0 0 5 -5 1 1 .1 0 1 0 2 0"},
        Record{.mName = "EXAC3",
               .mPayload = "0 0 0 50 .02 1 -1 1 -.1 1 .1 1 .05 1 .1 0 1 0 2 0 3 0"},
        Record{.mName = "ESAC3A",
               .mPayload = "0 0 0 50 .02 1 -1 1 .2 1 .1 1 .05 1 .1 0 1 -.2 2 0 3 0"},
        Record{.mName = "EXST3", .mPayload = "0 .2 -.2 100 1 0 10 .05 5 -1 1 4 .1 10 .1 0 10 0"},
        Record{.mName = "EXST3", .mPayload = "0 .2 -.2 100 1 10 10 .05 5 -1 1 4 .1 10 .1 0 10 0 2"},
        Record{.mName = "EXST3",
               .mPayload = "0 .2 -.2 100 1 10 10 .05 5 -1 1 4 .1 10 .1 0 10 0junk"},
        Record{.mName = "EXST3",
               .mPayload = "0 .2 -.2 100 1 10 10 .05 5 -1 1 4 .1 10 .1 0 10 0 extra=1"}};
    for (const auto* extension : {".dyr", ".dyd"}) {
        TemporaryRecord file{.mPath = std::filesystem::temp_directory_path() /
                                 (std::string{"griddyn_legacy_exciter_invalid"} + extension)};
        for (const auto& record : records) {
            SCOPED_TRACE(record.mName);
            SCOPED_TRACE(extension);
            auto simulation = dynamicCase();
            auto* generator = generatorAt(*simulation, 2);
            ASSERT_NE(generator, nullptr);
            auto* existing = new griddyn::exciters::ExciterEXST1();
            generator->add(existing);
            {
                std::ofstream output(file.mPath);
                ASSERT_TRUE(output.is_open());
                if (std::string_view{extension} == ".dyr") {
                    output << "2 '" << record.mName << "' 1 " << record.mPayload << " /\n";
                } else {
                    output << record.mName << R"( 2 "Bus 2" 69 "1" : )" << record.mPayload
                           << " /\n";
                }
            }
            EXPECT_THROW(griddyn::loadFile(simulation, file.mPath.string()),
                         griddyn::InvalidParameterValue);
            EXPECT_EQ(generator->find("exciter"), existing);
        }
    }
}

TEST(LegacyExciterReaderTests, NativeSpeedExtensionsAreExplicitAndValidated)
{
    TemporaryRecord file{.mPath = std::filesystem::temp_directory_path() /
                             "griddyn_legacy_exciter_speed.dyr"};
    auto simulation = dynamicCase();
    {
        std::ofstream output(file.mPath);
        output
            << "1 'ESAC3A' 1 0 0 0 50 .02 1 -1 .564 .83 3.77 .09 1.32 .05 2.36 .104 .499 1 7 2.958 .04 3.944 .313 1 /\n";
        output
            << "2 'EXAC3' 1 0 0 0 69.5 .013 1 -.95 3.2 .185 6.77 .143 1 .05 1.63 .148 .949 1 .468 4.49 .087 5.99 .875 9999 1 /\n";
        output << "8 'EXST3' 1 0 .2 -.2 200 1 10 7.3 .4 1 0 1 5.46 6.91 4.95 1.95 .375 6.3 0 1 /\n";
    }
    ASSERT_NO_THROW(griddyn::loadFile(simulation, file.mPath.string()));
    for (const auto bus : {1, 2, 8}) {
        EXPECT_DOUBLE_EQ(generatorAt(*simulation, bus)->find("exciter")->get("spdmlt"), 1.0);
    }
    ASSERT_EQ(simulation->dynInitialize(), 0);
    for (const auto& mode :
         {griddyn::cDaeSolverMode, griddyn::cDynDiffSolverMode, griddyn::cDynAlgSolverMode}) {
        EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
    }
}

TEST(LegacyExciterReaderTests, PartitionedIntegrationPreservesTheOperatingPointAndProcessesEvents)
{
    const std::array solvers{
        "basicode",
#ifdef GRIDDYN_ENABLE_CVODE
        "cvode",
#endif
    };
    for (const auto* solver : solvers) {
        SCOPED_TRACE(solver);
        auto simulation = dynamicCase();
        griddyn::loadFile(simulation, comparisonFile("ieee14_legacy_exciters.dyr").string());
        simulation->set("dynamicsolvermethod", "partitioned");
        simulation->set("defdyndiff", solver);
        simulation->set("timestep", 0.001);
        ASSERT_EQ(simulation->dynInitialize(), 0);
        std::array<double, 5> initialFields{};
        constexpr std::array buses{1, 2, 3, 6, 8};
        for (std::size_t index = 0; index < buses.size(); ++index) {
            auto* exciter = dynamic_cast<griddyn::Exciter*>(
                generatorAt(*simulation, buses[index])->find("exciter"));
            ASSERT_NE(exciter, nullptr);
            initialFields[index] = exciter->getOutput();
        }
        ASSERT_EQ(simulation->run(0.05), 0);
        const auto algMode = simulation->getSolverMode("dynalg");
        const auto diffMode = simulation->getSolverMode("dyndiff");
        for (const auto& mode : {algMode, diffMode}) {
            EXPECT_EQ(runResidualCheck(simulation, mode, false), 0);
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
        }
        for (std::size_t index = 0; index < buses.size(); ++index) {
            auto* exciter = dynamic_cast<griddyn::Exciter*>(
                generatorAt(*simulation, buses[index])->find("exciter"));
            ASSERT_NE(exciter, nullptr);
            EXPECT_NEAR(exciter->getOutput(), initialFields[index], 2e-5) << buses[index];
            const double reference = exciter->get("vref");
            auto increase = std::make_shared<griddyn::Event>(0.06);
            ASSERT_TRUE(increase->setTarget(exciter, "vref"));
            increase->setValue(reference + 0.005);
            simulation->add(increase);
            auto restore = std::make_shared<griddyn::Event>(0.1);
            ASSERT_TRUE(restore->setTarget(exciter, "vref"));
            restore->setValue(reference);
            simulation->add(restore);
        }
        ASSERT_EQ(simulation->run(0.09), 0);
        ASSERT_GE(simulation->getSimulationTime(), 0.09);
        double maximumChange = 0.0;
        for (std::size_t index = 0; index < buses.size(); ++index) {
            auto* exciter = dynamic_cast<griddyn::Exciter*>(
                generatorAt(*simulation, buses[index])->find("exciter"));
            maximumChange =
                std::max(maximumChange, std::abs(exciter->getOutput() - initialFields[index]));
        }
        EXPECT_GT(maximumChange, 1e-5);
        ASSERT_EQ(simulation->run(0.15), 0);
        ASSERT_GE(simulation->getSimulationTime(), 0.15);
        for (const auto& mode : {algMode, diffMode}) {
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
            for (const double value : simulation->getState(mode)) {
                EXPECT_TRUE(std::isfinite(value));
            }
        }
    }
}
