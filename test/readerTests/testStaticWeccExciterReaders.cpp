/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ModelDescription.h"
#include "core/ObjectFactory.hpp"
#include "griddyn/ExcitationLimiter.h"
#include "griddyn/Exciter.h"
#include "griddyn/GridBus.h"
#include "griddyn/VoltageCompensator.h"
#include "griddyn/events/Event.h"
#include "griddyn/generators/DynamicGenerator.h"
#include "griddyn/limiters/ExcitationLimiterUEL2C.h"
#include "griddyn/loads/ZipLoad.h"
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace griddyn;  // NOLINT
namespace {
std::filesystem::path staticCaseFile(std::string_view name)
{
    return std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" / name;
}
std::unique_ptr<GridDynSimulation> staticNetwork()
{
    auto simulation = std::make_unique<GridDynSimulation>();
    loadFile(simulation, staticCaseFile("ieee14.raw").string());
    loadFile(simulation, staticCaseFile("ieee14_genrou.dyr").string());
    return simulation;
}
DynamicGenerator* staticGenerator(GridDynSimulation& simulation, int busId)
{
    auto* bus = dynamic_cast<GridBus*>(simulation.findByUserID("bus", busId));
    return bus == nullptr ? nullptr : dynamic_cast<DynamicGenerator*>(bus->getGen(0));
}
void loadSmib(GridDynSimulation& simulation, const std::string& exciter)
{
    const auto directory = staticCaseFile("static_wecc_smib");
    loadFile(&simulation, (directory / "case.raw").string());
    loadFile(&simulation, (directory / (exciter + ".dyr")).string());
    auto* bus = dynamic_cast<GridBus*>(simulation.findByUserID("bus", 2));
    ASSERT_NE(bus, nullptr);
    ASSERT_NE(bus->getLoad(0), nullptr);
    bus->getLoad(0)->setFlag("converttoimpedance");
    simulation.set("tolerance", 1e-9);
}
struct StaticTemporaryRecord {
    std::filesystem::path mPath;
    ~StaticTemporaryRecord()
    {
        std::error_code error;
        std::filesystem::remove(mPath, error);
    }
};
}  // namespace

TEST(StaticWeccExciterReaderTests, DyrAndDydPreserveEveryParameterInTheirDistinctSchemas)
{
    struct Schema {
        int mBus;
        std::string_view mModel;
        std::vector<std::string> mFields;
        std::string_view mPayload;
    };
    const std::array schemas{
        Schema{.mBus = 1,
               .mModel = "ExciterST6B",
               .mFields = {"oel",
                           "tr",
                           "kpa",
                           "kia",
                           "kda",
                           "tda",
                           "vamax",
                           "vamin",
                           "kff",
                           "km",
                           "kcl",
                           "klr",
                           "ilr",
                           "vrmax",
                           "vrmin",
                           "kg",
                           "tg"},
               .mPayload = "1 .04 3 4 .5 .1 10 -10 .4 .6 1.1 1.2 100 5 -5 .2 .3"},
        Schema{.mBus = 2,
               .mModel = "ExciterST6B",
               .mFields = {"tr",
                           "kpa",
                           "kia",
                           "vamax",
                           "vamin",
                           "kff",
                           "km",
                           "kg",
                           "tg",
                           "vrmax",
                           "vrmin",
                           "kcl",
                           "klr",
                           "ilr",
                           "oel",
                           "vrmult",
                           "ts"},
               .mPayload = ".04 3 4 10 -10 .4 .6 .2 .3 5 -5 1.1 1.2 100 2 1 .2"},
        Schema{.mBus = 3,
               .mModel = "ExciterST7B",
               .mFields = {"oel",
                           "uel",
                           "tr",
                           "tg",
                           "tf",
                           "vmax",
                           "vmin",
                           "kpa",
                           "vrmax",
                           "vrmin",
                           "kh",
                           "kl",
                           "tc",
                           "tb",
                           "kia",
                           "tia"},
               .mPayload = "1 2 .02 .2 .4 5 -5 4 10 -10 .7 .8 .3 .5 1 1.5"},
        Schema{.mBus = 6,
               .mModel = "ExciterESST7B",
               .mFields = {"tr",
                           "kpa",
                           "kia",
                           "tia",
                           "tb",
                           "tc",
                           "tf",
                           "tg",
                           "kl",
                           "kh",
                           "vrmax",
                           "vrmin",
                           "vmax",
                           "vmin",
                           "oel",
                           "uel",
                           "ta"},
               .mPayload = ".02 4 1 1.5 .5 .3 .4 .2 .8 .7 10 -10 5 -5 1 2 .2"},
        Schema{.mBus = 8,
               .mModel = "ExciterST7C",
               .mFields = {"oel",
                           "uel",
                           "tr",
                           "tg",
                           "tf",
                           "vmax",
                           "vmin",
                           "kpa",
                           "vrmax",
                           "vrmin",
                           "kh",
                           "kl",
                           "tc",
                           "tb",
                           "kia",
                           "tia",
                           "ta"},
               .mPayload = "1 2 .02 .2 .4 5 -5 4 10 -10 .7 .8 .3 .5 1 1.5 .2"}};
    for (const auto* file : {"ieee14_static_wecc.dyr", "ieee14_static_wecc.dyd"}) {
        SCOPED_TRACE(file);
        auto simulation = staticNetwork();
        ASSERT_NO_THROW(loadFile(simulation, staticCaseFile(file).string()));
        for (const auto& schema : schemas) {
            auto* model = staticGenerator(*simulation, schema.mBus)->find("exciter");
            ASSERT_NE(model, nullptr);
            EXPECT_EQ(model->getModelDescription().name(), schema.mModel);
            std::istringstream values(std::string{schema.mPayload});
            for (const auto& field : schema.mFields) {
                double value = 0.0;
                ASSERT_TRUE(values >> value);
                EXPECT_DOUBLE_EQ(model->get(field), value) << schema.mModel << ' ' << field;
            }
        }
        ASSERT_EQ(simulation->dynInitialize(), 0);
        EXPECT_EQ(runResidualCheck(simulation, cDaeSolverMode, false), 0);
        for (const auto& mode : {cDaeSolverMode, cDynDiffSolverMode, cDynAlgSolverMode}) {
            EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
        }
        ASSERT_EQ(simulation->run(0.05), 0);
        EXPECT_EQ(runResidualCheck(simulation, cDaeSolverMode, false), 0);
    }
}
TEST(StaticWeccExciterReaderTests, CorpusDefaultRecordsUseTheDocumentedSampleProfile)
{
    auto simulation = staticNetwork();
    ASSERT_NO_THROW(
        loadFile(simulation, staticCaseFile("ieee14_static_wecc_defaults.dyd").string()));
    auto* st6 = staticGenerator(*simulation, 2)->find("exciter");
    auto* st7 = staticGenerator(*simulation, 6)->find("exciter");
    ASSERT_NE(st6, nullptr);
    ASSERT_NE(st7, nullptr);
    EXPECT_EQ(st6->getModelDescription().name(), "ExciterST6B");
    EXPECT_EQ(st7->getModelDescription().name(), "ExciterESST7B");
    EXPECT_DOUBLE_EQ(st6->get("kpa"), 18.038);
    EXPECT_DOUBLE_EQ(st6->get("kia"), 45.094);
    EXPECT_DOUBLE_EQ(st6->get("kcl"), 1.0577);
    EXPECT_DOUBLE_EQ(st7->get("kpa"), 40.0);
    EXPECT_DOUBLE_EQ(st7->get("kia"), 0.1);
    EXPECT_DOUBLE_EQ(st7->get("ta"), 0.02);
    ASSERT_EQ(simulation->dynInitialize(), 0);
    EXPECT_EQ(runResidualCheck(simulation, cDaeSolverMode, false), 0);
    ASSERT_EQ(simulation->run(0.02), 0);
}
TEST(StaticWeccExciterReaderTests, ReferenceEventsWorkWithDaeAndPartitionedSolvers)
{
    const std::array solvers{
        "ida",
        "basicode",
#ifdef GRIDDYN_ENABLE_CVODE
        "cvode",
#endif
    };
    for (const auto* solver : solvers) {
        SCOPED_TRACE(solver);
        auto simulation = staticNetwork();
        loadFile(simulation, staticCaseFile("ieee14_static_wecc.dyr").string());
        simulation->set("tolerance", 1e-9);
        if (std::string_view{solver} != "ida") {
            simulation->set("dynamicsolvermethod", "partitioned");
            simulation->set("defdyndiff", solver);
            simulation->set("timestep", 0.001);
        }
        ASSERT_EQ(simulation->dynInitialize(), 0);
        for (const auto bus : {1, 2, 3, 6, 8}) {
            auto* model = staticGenerator(*simulation, bus)->find("exciter");
            const double reference = model->get("vref");
            auto pickup = std::make_shared<Event>(0.03);
            ASSERT_TRUE(pickup->setTarget(model, "vref"));
            pickup->setValue(reference + 0.005);
            simulation->add(pickup);
            auto release = std::make_shared<Event>(0.06);
            ASSERT_TRUE(release->setTarget(model, "vref"));
            release->setValue(reference);
            simulation->add(release);
        }
        ASSERT_EQ(simulation->run(0.05), 0);
        for (const auto& mode : {cDaeSolverMode, cDynDiffSolverMode, cDynAlgSolverMode}) {
            if (std::string_view{solver} == "ida" || mode != cDaeSolverMode) {
                EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
            }
        }
        ASSERT_EQ(simulation->run(0.1), 0);
        for (double value : simulation->getState(cDaeSolverMode)) {
            EXPECT_TRUE(std::isfinite(value));
        }
    }
}
TEST(StaticWeccExciterReaderTests, St7cRoutesNonzeroUel2cKfbWithCoupledJacobians)
{
    const std::array solvers{
        "ida",
        "basicode",
#ifdef GRIDDYN_ENABLE_CVODE
        "cvode",
#endif
    };
    for (const bool filtered : {false, true}) {
        SCOPED_TRACE(filtered);
        for (const auto* solver : solvers) {
            SCOPED_TRACE(solver);
            auto simulation = staticNetwork();
            simulation->set("tolerance", 1e-9);
            if (std::string_view{solver} != "ida") {
                simulation->set("dynamicsolvermethod", "partitioned");
                simulation->set("defdyndiff", solver);
                simulation->set("timestep", 0.001);
            }
            auto* generator = staticGenerator(*simulation, 2);
            auto* exciter = static_cast<Exciter*>(
                CoreObjectFactory::instance()->createObject("exciter", "st7c"));
            generator->add(exciter);
            if (filtered) {
                auto* compensator = static_cast<VoltageCompensator*>(
                    CoreObjectFactory::instance()->createObject("voltagecompensator", "ieeevc"));
                compensator->set("xc", 0.08);
                generator->add(compensator);
            }
            auto* limiter = new limiters::ExcitationLimiterUEL2C();
            limiter->set("p0", 0.0);
            limiter->set("q0", -0.3);
            limiter->set("p1", 1.0);
            limiter->set("q1", -0.2);
            limiter->set("kfb", 0.2);
            limiter->set("tul", filtered ? 0.1 : 0.0);
            limiter->set("vulmax1", 3.0);
            limiter->set("vulmax2", 3.0);
            limiter->set("vuimax", 3.0);
            generator->add(limiter);
            ASSERT_EQ(simulation->dynInitialize(), 0);
            IOdata feedbackInputs(exciterInputCount, 0.0);
            feedbackInputs[exciterVsetInLocation] = 1.0;
            feedbackInputs[exciterVuelInLocation] = limiter->getOutput();
            const double referenceFeedback =
                exciter
                    ->getLimiterFeedback(ExciterFeedbackSignal::UEL_FEEDBACK,
                                         feedbackInputs,
                                         emptyStateData,
                                         cLocalSolverMode)
                    .value;
            ASSERT_GT(limiter->getStates().size(), 7U);
            EXPECT_NEAR(limiter->getStates()[7], 0.2 * referenceFeedback, 1e-8);
            std::vector<SolverMode> modes;
            if (std::string_view{solver} == "ida") {
                modes = {cDaeSolverMode};
            } else {
                modes = {simulation->getSolverMode("dyndiff"), simulation->getSolverMode("dynalg")};
            }
            const double initialField = exciter->getOutput();
            // Check the active solver states after startup, rather than unused diagnostic modes.
            ASSERT_EQ(simulation->run(0.02), 0);
            EXPECT_NEAR(exciter->getOutput(), initialField, 2e-5);
            for (const auto& mode : modes) {
                EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
                EXPECT_EQ(runResidualCheck(simulation, mode, false), 0);
            }
            auto event = std::make_shared<Event>(0.03);
            ASSERT_TRUE(event->setTarget(exciter, "vref"));
            event->setValue(exciter->get("vref") + 0.005);
            simulation->add(event);
            for (const auto* parameter : {"q0", "q1"}) {
                auto pickup = std::make_shared<Event>(0.03);
                ASSERT_TRUE(pickup->setTarget(limiter, parameter));
                pickup->setValue(std::string_view{parameter} == "q0" ? 0.8 : 0.9);
                simulation->add(pickup);
            }
            ASSERT_EQ(simulation->run(0.05), 0);
            EXPECT_GT(limiter->getOutput(), 0.0);
            for (const auto& mode : modes) {
                EXPECT_EQ(runJacobianCheck(simulation, mode, false), 0);
            }
        }
    }
}
TEST(StaticWeccExciterReaderTests, St7VoltageReferencePulseMatchesPsseCheckpoints)
{
    for (const std::string name : {"st7b", "st7c"}) {
        SCOPED_TRACE(name);
        auto simulation = std::make_unique<GridDynSimulation>();
        ASSERT_NO_FATAL_FAILURE(loadSmib(*simulation, name));
        ASSERT_EQ(simulation->dynInitialize(), 0);
        auto* generator = staticGenerator(*simulation, 1);
        ASSERT_NE(generator, nullptr);
        auto* exciter = dynamic_cast<Exciter*>(generator->find("exciter"));
        ASSERT_NE(exciter, nullptr);
        const auto feedback = exciter->findIndex("field_feedback", cLocalSolverMode);
        ASSERT_NE(feedback, kInvalidLocation);
        const double reference = exciter->get("vref");
        for (const double time : {0.05, 0.1}) {
            auto event = std::make_shared<Event>(time);
            ASSERT_TRUE(event->setTarget(exciter, "vref"));
            event->setValue(time == 0.05 ? reference + 0.001 : reference);
            simulation->add(event);
        }
        // PSS/E 36.7 pulse, release and recovery samples (see st6-st7-exciters.md).
        const std::array samples{std::array{0.0735, 1.19987, 1.106638, 1.17456, 1.106194},
                                 std::array{0.1235, 1.07432, 1.107163, 1.11897, 1.107234},
                                 std::array{0.2485, 1.09446, 1.106135, 1.08383, 1.106250}};
        for (const auto& [time, fieldB, feedbackB, fieldC, feedbackC] : samples) {
            SCOPED_TRACE(time);
            ASSERT_EQ(simulation->run(time), 0);
            EXPECT_NEAR(exciter->getOutput(),
                        name == "st7b" ? fieldB : fieldC,
                        name == "st7b" ? 0.00255 : 0.00212);
            EXPECT_NEAR(exciter->getState(feedback),
                        name == "st7b" ? feedbackB : feedbackC,
                        name == "st7b" ? 0.000053 : 0.000062);
        }
    }
}
TEST(StaticWeccExciterReaderTests, St6ThreeCycleFaultMatchesIndependentCheckpoints)
{
    auto simulation = std::make_unique<GridDynSimulation>();
    ASSERT_NO_FATAL_FAILURE(loadSmib(*simulation, "st6b"));
    auto* bus = dynamic_cast<GridBus*>(simulation->findByUserID("bus", 1));
    ASSERT_NE(bus, nullptr);
    auto* fault = new ZipLoad("fault");
    bus->add(fault);
    for (const double time : {0.05, 0.1}) {
        auto event = std::make_shared<Event>(time);
        ASSERT_TRUE(event->setTarget(fault, "yq"));
        event->setValue(time == 0.05 ? 5.0 : 0.0);
        simulation->add(event);
    }
    ASSERT_EQ(simulation->dynInitialize(), 0);
    auto* generator = staticGenerator(*simulation, 1);
    ASSERT_NE(generator, nullptr);
    auto* exciter = dynamic_cast<Exciter*>(generator->find("exciter"));
    ASSERT_NE(exciter, nullptr);
    const auto feedbackIndex = exciter->findIndex("vg", cLocalSolverMode);
    const auto measured = exciter->findIndex("vmeas", cLocalSolverMode);
    ASSERT_NE(feedbackIndex, kInvalidLocation);
    ASSERT_NE(measured, kInvalidLocation);
    // Fault-on, just after clearing, and recovery (see st6-st7-exciters.md).
    const std::array samples{std::array{0.0545, 0.91295, 0.990301, 0.220540},
                             std::array{0.105, 1.66330, 0.908340, 0.223605},
                             std::array{1.0, 1.16072, 0.999734, 0.231821}};
    for (const auto& [time, field, sensedVoltage, feedback] : samples) {
        SCOPED_TRACE(time);
        ASSERT_EQ(simulation->run(time), 0);
        EXPECT_NEAR(exciter->getOutput(), field, 0.00844);
        EXPECT_NEAR(exciter->getState(measured), sensedVoltage, 0.00025);
        EXPECT_NEAR(exciter->getState(feedbackIndex), feedback, 0.0000783);
    }
}
TEST(StaticWeccExciterReaderTests, InvalidNumericPayloadsAndCountsPreserveThePreviousExciter)
{
    const std::array records{std::pair{"ST6B", "1 .04 3 4 .5 0 10 -10 .4 .6 1 1 100 5 -5 .2 .3"},
                             std::pair{"ESST6B", ".04 3 4 10 -10 .4 .6 .2 .3 5 -5 1 1 100 1 2 .2"},
                             std::pair{"ST7B", "1 1 .02 .2 .4 5 -5 4 10 -10 1 1 .3 .5 1"},
                             std::pair{"ESST7B", ".02 4 1 1 .5 .3 .4 .2 1 1 10 -10 5 -5 1 1 nan"},
                             std::pair{"ST7C",
                                       "1 2 .02 .2 .4 5 -5 4 10 -10 .7 .8 .3 .5 1 1.5 .2 extra=1"}};
    for (const auto* extension : {".dyr", ".dyd"}) {
        StaticTemporaryRecord file{std::filesystem::temp_directory_path() /
                                   (std::string{"griddyn_static_wecc_invalid"} + extension)};
        for (const auto& [model, payload] : records) {
            SCOPED_TRACE(model);
            auto simulation = staticNetwork();
            auto* generator = staticGenerator(*simulation, 2);
            auto* original = static_cast<Exciter*>(
                CoreObjectFactory::instance()->createObject("exciter", "scrx"));
            generator->add(original);
            {
                std::ofstream output(file.mPath);
                if (std::string_view{extension} == ".dyr") {
                    output << "2 '" << model << "' 1 ";
                } else {
                    output << model << " 2 ! ! \"1\" : ";
                }
                output << payload << " /\n";
            }
            EXPECT_THROW(loadFile(simulation, file.mPath.string()), InvalidParameterValue);
            EXPECT_EQ(generator->find("exciter"), original);
        }
    }
}
