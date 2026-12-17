/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ObjectFactory.hpp"
#include "gmlc/utilities/stringOps.h"
#include "griddyn/GridBus.h"
#include "griddyn/exciters/ExciterAC8B.h"
#include "griddyn/exciters/ExciterESAC8B.h"
#include "griddyn/generators/DynamicGenerator.h"
#include "griddyn/governors/GovernorWehgov.h"
#include "griddyn/governors/GovernorWsieg1.h"
#include "griddyn/primary/AcBus.h"
#include "griddyn/simulation/Diagnostics.h"
#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {
constexpr std::string_view wsieg1Parameters =
    "26.67 0.1 0 0.1 0.0765 -0.7655 0.85 0 0.1 0.285 0 2.8 0.419 0 0.25 0.296 0 0 0 0 "
    "0 0 0 0.2 0.312 0.4 0.628 0.6 0.784 0.8 0.889 1 0.913 0";
constexpr std::string_view wehgovParameters =
    "0 0.035 0 0.01 1.5 0.22 0.5 0.1 0.5 0.01 0.04 0.118 -0.229 1 0 0 1.7 0.001 0.01 0.1 "
    "0.07 0.4 0.7 0.9 1 0.06 0.19 0.42 0.76 1 "
    "0 0.06 0.19 0.28 0.42 0.51 0.63 0.76 0.91 1 "
    "-0.3 0 0.167 0.28 0.44 0.56 0.67 0.83 0.94 1";
constexpr std::string_view wehgovCompact =
    "0 0.035 0 0.01 1.5 0.22 0.5 0.1 0.5 0.01 0.04 0.118 -0.229 1 0 0 1.7 0.001 0.01 0.1 "
    "0 1 0 1 0 0.2 0.4 0.6 0.8 1 0 0.2 0.4 0.6 0.8 1";
constexpr std::string_view esac8bParameters =
    "0.01 155.5 138.7 48 0.04 0.5 0.01 16.4 -14.7 1.4 1 1.95 0 2.6 0";

class ControllerFile {
  public:
    std::filesystem::path path;
    ControllerFile(std::string_view format, std::string_view text)
    {
        const auto* test = ::testing::UnitTest::GetInstance()->current_test_info();
        path = std::filesystem::temp_directory_path() /
            (std::string{"griddyn_controller_"} + test->name() + "." + std::string{format});
        std::ofstream output(path);
        output << text;
        if (!output) {
            throw std::runtime_error("cannot write controller test file");
        }
    }
    ~ControllerFile()
    {
        std::error_code error;
        std::filesystem::remove(path, error);
    }
};
std::unique_ptr<griddyn::GridDynSimulation> controllerNetwork(int busNumber = 10,
                                                              std::string_view machine = "1")
{
    auto simulation = std::make_unique<griddyn::GridDynSimulation>();
    auto* bus = new griddyn::AcBus("controller_bus");
    bus->setUserID(busNumber);
    auto* generator = new griddyn::DynamicGenerator("controller_bus_Gen_" + std::string{machine});
    generator->set("mbase", 100.0);
    generator->setUserID(1);
    bus->add(generator);
    simulation->add(bus);
    return simulation;
}
griddyn::DynamicGenerator* primary(griddyn::GridDynSimulation& simulation, int bus = 10)
{
    return static_cast<griddyn::DynamicGenerator*>(
        static_cast<griddyn::GridBus*>(simulation.findByUserID("bus", bus))->getGen(0));
}
std::string
    modelRecord(std::string_view format, std::string_view model, std::string_view parameters)
{
    if (format == "dyr") {
        return "10 '" + std::string{model} + "' '1' " + std::string{parameters} + " /\n";
    }
    return "models\n" + std::string{model} + " 10 controller_bus 120 1 : #9 " +
        std::string{parameters} + " /\n";
}
}  // namespace

TEST(ControllerVariantReaderTests, ImportsWsieg1FullAndStandaloneLists)
{
    for (const auto* format : {"dyr", "dyd"}) {
        for (bool full : {false, true}) {
            SCOPED_TRACE(format);
            SCOPED_TRACE(full);
            auto simulation = controllerNetwork();
            ControllerFile file{format,
                                modelRecord(format,
                                            "WSIEG1",
                                            (full ? std::string{"0 2 "} : std::string{}) +
                                                std::string{wsieg1Parameters})};
            ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
            auto* model = dynamic_cast<griddyn::governors::GovernorWsieg1*>(
                primary(*simulation)->find("governor"));
            ASSERT_NE(model, nullptr);
            EXPECT_DOUBLE_EQ(model->get("k"), 26.67);
            EXPECT_DOUBLE_EQ(model->get("t5"), 2.8);
            EXPECT_DOUBLE_EQ(model->get("gv1"), 0.2);
            EXPECT_DOUBLE_EQ(model->get("pgv5"), 0.913);
            model->dynInitializeA(0.0, 0);
            griddyn::IOdata fields;
            ASSERT_NO_THROW(model->dynInitializeB({1.0, griddyn::kNullVal, 0.5}, {0.5}, fields));
        }
    }
}
TEST(ControllerVariantReaderTests, ImportsWehgovFullAndCompactCurves)
{
    for (const auto* format : {"dyr", "dyd"}) {
        for (bool full : {false, true}) {
            SCOPED_TRACE(format);
            SCOPED_TRACE(full);
            auto simulation = controllerNetwork();
            ControllerFile file{
                format, modelRecord(format, "WEHGOV", full ? wehgovParameters : wehgovCompact)};
            ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
            auto* model = dynamic_cast<griddyn::governors::GovernorWehgov*>(
                primary(*simulation)->find("governor"));
            ASSERT_NE(model, nullptr);
            EXPECT_DOUBLE_EQ(model->get("kp"), 1.5);
            EXPECT_DOUBLE_EQ(model->get("tw"), 1.7);
            EXPECT_DOUBLE_EQ(model->get("gate5"), 1.0);
            EXPECT_DOUBLE_EQ(model->get("flowp10"), 1.0);
            model->dynInitializeA(0.0, 0);
            griddyn::IOdata fields;
            ASSERT_NO_THROW(model->dynInitializeB({1.0, griddyn::kNullVal, 0.5}, {0.5}, fields));
        }
    }
}
TEST(ControllerVariantReaderTests, BindsWsieg1CrossCompoundMachineByStringId)
{
    auto simulation = controllerNetwork();
    auto* bus = new griddyn::AcBus("secondary");
    bus->setUserID(20);
    auto* generator = new griddyn::DynamicGenerator("secondary_Gen_LP/2");
    generator->setUserID(1);
    bus->add(generator);
    simulation->add(bus);
    auto tokens = gmlc::utilities::stringOps::splitline(wsieg1Parameters, ' ');
    ASSERT_EQ(tokens.size(), 34U);
    for (std::size_t index : {9U, 10U, 12U, 13U, 15U, 16U, 18U, 19U}) {
        tokens[index] = "0";
    }
    tokens[9] = "0.6";
    tokens[10] = "0.4";
    std::string parameters = "20 'LP/2'";
    for (const auto& token : tokens) {
        parameters += ' ' + token;
    }
    ControllerFile file{"dyr", modelRecord("dyr", "WSIEG1", parameters)};
    ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
    auto* model = primary(*simulation)->find("governor");
    ASSERT_NE(model, nullptr);
    EXPECT_EQ(generator->getMechanicalPowerSource(), model);
    EXPECT_EQ(generator->getMechanicalPowerOutput(), 1U);
}
TEST(ControllerVariantReaderTests, ReadsMultilineRecordsWithAttachedComments)
{
    auto simulation = controllerNetwork();
    auto parameters = std::string{wsieg1Parameters};
    parameters.replace(parameters.find(" 0 "), 3, " 0. ");
    parameters.replace(parameters.find(' ', 30), 1, ",\n\t");
    ControllerFile file{"dyr",
                        "/10 'WEHGOV' '1' disabled model /\n"
                        "10 'WSIEG1' '1' 0 0 " +
                            parameters + "/Steam governor comment\n" +
                            modelRecord("dyr", "ESAC8B", esac8bParameters)};
    ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
    EXPECT_NE(dynamic_cast<griddyn::governors::GovernorWsieg1*>(
                  primary(*simulation)->find("governor")),
              nullptr);
    EXPECT_NE(dynamic_cast<griddyn::exciters::ExciterESAC8B*>(
                  primary(*simulation)->find("exciter")),
              nullptr);
}
TEST(ControllerVariantReaderTests, CouplesImportedControllersToGenrou)
{
    for (const auto& [name, parameters] :
         {std::pair{"WSIEG1", std::string{"0 0 "} + std::string{wsieg1Parameters}},
          std::pair{"WEHGOV", std::string{wehgovParameters}},
          std::pair{"ESAC8B", std::string{esac8bParameters}}}) {
        SCOPED_TRACE(name);
        auto simulation =
            griddyn::readSimXMLFile(GRIDDYN_TEST_DIRECTORY "/genmodel_tests/test_model1.xml");
        ASSERT_NE(simulation, nullptr);
        auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(simulation->getGen(0));
        ASSERT_NE(generator, nullptr);
        generator->getParent()->setUserID(10);
        auto factory = griddyn::CoreObjectFactory::instance();
        generator->add(factory->createObject("genmodel", "genrou"));
        ControllerFile file{"dyr", modelRecord("dyr", name, parameters)};
        ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
        ASSERT_EQ(simulation->dynInitialize(), 0);
        EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        auto* controller = dynamic_cast<griddyn::GridSubModel*>(
            generator->find(std::string_view{name} == "ESAC8B" ? "exciter" : "governor"));
        ASSERT_NE(controller, nullptr);
        const double initial = controller->getOutput();
        ASSERT_EQ(simulation->run(0.2), 0);
        EXPECT_NEAR(controller->getOutput(), initial, 1e-6);
        if (std::string_view{name} == "ESAC8B") {
            controller->set("vref", controller->get("vref") + 0.005);
        } else {
            generator->set("pset", generator->get("pset") + 0.005);
        }
        ASSERT_EQ(simulation->run(0.7), 0);
        EXPECT_TRUE(std::isfinite(controller->getOutput()));
        EXPECT_GT(std::abs(controller->getOutput() - initial), 1e-5);
    }
}
TEST(ControllerVariantReaderTests, ImportsEsac8bWithCorrectKaTaOrder)
{
    for (const auto* format : {"dyr", "dyd"}) {
        auto simulation = controllerNetwork();
        ControllerFile file{format, modelRecord(format, "ESAC8B", esac8bParameters)};
        ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
        auto* model =
            dynamic_cast<griddyn::exciters::ExciterESAC8B*>(primary(*simulation)->find("exciter"));
        ASSERT_NE(model, nullptr);
        EXPECT_DOUBLE_EQ(model->get("ka"), 0.5);
        EXPECT_DOUBLE_EQ(model->get("ta"), 0.01);
        EXPECT_DOUBLE_EQ(model->get("kd"), 48.0);
        EXPECT_DOUBLE_EQ(model->get("te"), 1.4);
        EXPECT_EQ(dynamic_cast<griddyn::exciters::ExciterAC8B*>(model), nullptr);
    }
}
TEST(ControllerVariantReaderTests, RejectsUnknownParameterLayoutsAndActiveUnsupportedOptions)
{
    for (const auto& [model, parameters] :
         {std::pair{"WSIEG1", std::string{"1 2 3"}},
          std::pair{"WEHGOV", std::string{wehgovParameters} + " 1"},
          std::pair{"ESAC8B", std::string{esac8bParameters} + " 0 0 0 0 0 0"},
          std::pair{"ESAC8B", std::string{"nan "} + std::string{esac8bParameters}.substr(5)}}) {
        auto simulation = controllerNetwork();
        ControllerFile file{"dyr", modelRecord("dyr", model, parameters)};
        EXPECT_THROW(griddyn::loadFile(simulation.get(), file.path.string()),
                     griddyn::InvalidParameterValue);
    }
}
TEST(ControllerVariantReaderTests, RegistersNamedNativeFactories)
{
    auto factory = griddyn::CoreObjectFactory::instance();
    std::unique_ptr<griddyn::CoreObject> steam(factory->createObject("governor", "wsieg1"));
    std::unique_ptr<griddyn::CoreObject> hydro(factory->createObject("governor", "wehgov"));
    std::unique_ptr<griddyn::CoreObject> exciter(factory->createObject("exciter", "esac8b"));
    ASSERT_NE(dynamic_cast<griddyn::governors::GovernorWsieg1*>(steam.get()), nullptr);
    ASSERT_NE(dynamic_cast<griddyn::governors::GovernorWehgov*>(hydro.get()), nullptr);
    ASSERT_NE(dynamic_cast<griddyn::exciters::ExciterESAC8B*>(exciter.get()), nullptr);
    EXPECT_DOUBLE_EQ(exciter->get("ka"), 100.0);
    EXPECT_DOUBLE_EQ(exciter->get("ta"), 0.5);
}

TEST(ControllerVariantReaderTests, ImportsExplicitReferenceDefaultProfiles)
{
    for (const auto* name : {"WSIEG1", "WEHGOV", "ESAC8B"}) {
        SCOPED_TRACE(name);
        auto simulation = controllerNetwork();
        ControllerFile file{"dyd", modelRecord("dyd", name, "DeF")};
        ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
        auto* model = dynamic_cast<griddyn::GridSubModel*>(
            primary(*simulation)
                ->find(std::string_view{name} == "ESAC8B" ? "exciter" : "governor"));
        ASSERT_NE(model, nullptr);
        model->dynInitializeA(0.0, 0);
        griddyn::IOdata fields;
        if (std::string_view{name} == "ESAC8B") {
            EXPECT_DOUBLE_EQ(model->get("ka"), 100.0);
            EXPECT_DOUBLE_EQ(model->get("ta"), 0.5);
            griddyn::IOdata signals(griddyn::exciterInputCount, 0.0);
            signals[0] = signals[1] = 1.0;
            ASSERT_NO_THROW(model->dynInitializeB(signals, {1.0}, fields));
        } else {
            if (std::string_view{name} == "WSIEG1") {
                EXPECT_DOUBLE_EQ(model->get("k1"), 0.307);
                EXPECT_DOUBLE_EQ(model->get("k4"), 0.0);
                EXPECT_DOUBLE_EQ(model->get("k6"), 0.0);
            } else {
                EXPECT_DOUBLE_EQ(model->get("feedback"), 1.0);
                EXPECT_DOUBLE_EQ(model->get("flowp10"), 1.0);
            }
            ASSERT_NO_THROW(model->dynInitializeB({1.0, griddyn::kNullVal, 0.5}, {0.5}, fields));
        }
        for (const auto* invalid : {"def 1", "deff", "def gain=1"}) {
            auto rejected = controllerNetwork();
            ControllerFile invalidFile{"dyd", modelRecord("dyd", name, invalid)};
            EXPECT_THROW(griddyn::loadFile(rejected.get(), invalidFile.path.string()),
                         griddyn::InvalidParameterValue);
        }
        auto rejected = controllerNetwork();
        ControllerFile dyrFile{"dyr", modelRecord("dyr", name, "def")};
        EXPECT_THROW(griddyn::loadFile(rejected.get(), dyrFile.path.string()),
                     griddyn::InvalidParameterValue);
    }
}

TEST(ControllerVariantReaderTests, ImportsNonzeroBacklashAndClosedHydraulicInitialization)
{
    for (const auto* format : {"dyr", "dyd"}) {
        SCOPED_TRACE(format);
        auto simulation = controllerNetwork();
        auto tokens = gmlc::utilities::stringOps::splitline(wsieg1Parameters, ' ');
        tokens[22] = "0.02";
        std::string parameters;
        for (const auto& token : tokens) {
            parameters += ' ' + token;
        }
        ControllerFile file{format, modelRecord(format, "WSIEG1", parameters)};
        ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
        auto* steam = dynamic_cast<griddyn::governors::GovernorWsieg1*>(
            primary(*simulation)->find("governor"));
        ASSERT_NE(steam, nullptr);
        steam->dynInitializeA(0.0, 0);
        griddyn::IOdata fields;
        ASSERT_NO_THROW(steam->dynInitializeB({1.0, griddyn::kNullVal, 0.5}, {0.5}, fields));
        EXPECT_DOUBLE_EQ(steam->get("db2"), 0.02);
        ControllerFile hydroFile{format, modelRecord(format, "WEHGOV", wehgovCompact)};
        ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), hydroFile.path.string()));
        auto* hydro = dynamic_cast<griddyn::governors::GovernorWehgov*>(
            primary(*simulation)->find("governor"));
        ASSERT_NE(hydro, nullptr);
        hydro->dynInitializeA(0.0, 0);
        ASSERT_NO_THROW(hydro->dynInitializeB({1.0, griddyn::kNullVal, 0.0}, {0.0}, fields));
        EXPECT_DOUBLE_EQ(hydro->getOutput(), 0.0);
    }
}

TEST(ControllerVariantReaderTests, CouplesBacklashAndHydraulicRootTransitionsToGenrou)
{
    for (const auto* name : {"WSIEG1", "WEHGOV"}) {
        SCOPED_TRACE(name);
        auto simulation =
            griddyn::readSimXMLFile(GRIDDYN_TEST_DIRECTORY "/genmodel_tests/test_model1.xml");
        ASSERT_NE(simulation, nullptr);
        auto* generator = dynamic_cast<griddyn::DynamicGenerator*>(simulation->getGen(0));
        ASSERT_NE(generator, nullptr);
        generator->getParent()->setUserID(10);
        auto factory = griddyn::CoreObjectFactory::instance();
        generator->add(factory->createObject("genmodel", "genrou"));
        std::string parameters{wehgovCompact};
        if (std::string_view{name} == "WSIEG1") {
            auto tokens = gmlc::utilities::stringOps::splitline(wsieg1Parameters, ' ');
            tokens[22] = "0.01";
            parameters = "0 0";
            for (const auto& token : tokens) {
                parameters += ' ' + token;
            }
        } else {
            generator->set("p", 0.0);
        }
        ControllerFile file{"dyr", modelRecord("dyr", name, parameters)};
        ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
        if (std::string_view{name} == "WEHGOV") {
            // Adding a governor synchronizes the generator's power limits.
            // Permit a closing command after that synchronization; GMIN stays zero.
            generator->set("pmin", -1.0);
        }
        ASSERT_EQ(simulation->dynInitialize(), 0);
        EXPECT_EQ(runResidualCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        EXPECT_EQ(runJacobianCheck(simulation, griddyn::cDaeSolverMode, false), 0);
        auto* governor = dynamic_cast<griddyn::Governor*>(generator->find("governor"));
        ASSERT_NE(governor, nullptr);
        const double initial = governor->getOutput();
        ASSERT_EQ(simulation->run(0.2), 0);
        EXPECT_NEAR(governor->getOutput(), initial, 1e-6);
        generator->set("pset", generator->get("pset") + 0.02);
        ASSERT_EQ(simulation->run(0.8), 0);
        EXPECT_GT(governor->getOutput(), initial);
        generator->set("pset", std::string_view{name} == "WSIEG1" ? initial - 0.02 : -0.5);
        ASSERT_EQ(simulation->run(3.5), 0);
        EXPECT_TRUE(std::isfinite(governor->getOutput()));
        if (std::string_view{name} == "WEHGOV") {
            EXPECT_LT(generator->get("pmin"), 0.0);
            EXPECT_DOUBLE_EQ(governor->getOutput(), 0.0);
            // A startup request overcomes the retained integral's shutdown limit.
            generator->set("pset", 0.2);
            ASSERT_EQ(simulation->run(6.0), 0);
            EXPECT_GT(governor->getOutput(), 0.0);
        }
    }
}

TEST(ControllerVariantReaderTests, ImportsAllAesoControllerRecordsWhenAvailable)
{
    const char* source = std::getenv("GRIDDYN_AESODYNAMIC_DYR");
    if (source == nullptr) {
        GTEST_SKIP() << "set GRIDDYN_AESODYNAMIC_DYR to an AESO archive DYR export";
    }
    std::ifstream input(source);
    ASSERT_TRUE(input.is_open());
    std::string line;
    std::string record;
    std::array<unsigned, 3> counts{};
    while (std::getline(input, line)) {
        auto trimmed = line;
        gmlc::utilities::stringOps::trimString(trimmed);
        if (trimmed.empty() || trimmed.starts_with("/*") || trimmed.starts_with("//") ||
            trimmed.starts_with('#') || trimmed.starts_with('@') ||
            (record.empty() && trimmed.starts_with('/'))) {
            continue;
        }
        record += line + '\n';
        if (!line.contains('/')) {
            continue;
        }
        const auto tokens = gmlc::utilities::stringOps::splitlineQuotes(
            record,
            " \t\r\n,/",
            gmlc::utilities::stringOps::default_quote_chars,
            gmlc::utilities::stringOps::delimiter_compression::on);
        if (tokens.size() >= 3) {
            const auto modelName = gmlc::utilities::stringOps::removeQuotes(tokens[1]);
            if (modelName == "WSIEG1" || modelName == "WEHGOV" || modelName == "ESAC8B") {
                SCOPED_TRACE(record);
                const auto machine = gmlc::utilities::stringOps::removeQuotes(tokens[2]);
                const int bus = std::stoi(tokens[0]);
                auto simulation = controllerNetwork(bus, machine);
                ControllerFile file{"dyr", record};
                ASSERT_NO_THROW(griddyn::loadFile(simulation.get(), file.path.string()));
                griddyn::IOdata fields;
                if (modelName == "ESAC8B") {
                    auto* model = dynamic_cast<griddyn::exciters::ExciterESAC8B*>(
                        primary(*simulation, bus)->find("exciter"));
                    ASSERT_NE(model, nullptr);
                    ASSERT_NO_THROW(model->dynInitializeA(0.0, 0));
                    griddyn::IOdata signals(griddyn::exciterInputCount, 0.0);
                    signals[0] = signals[1] = 1.0;
                    ASSERT_NO_THROW(model->dynInitializeB(signals, {1.0}, fields));
                    std::vector<double> residual(model->getStates().size(), 0.0);
                    model->residual(signals,
                                    griddyn::emptyStateData,
                                    residual.data(),
                                    griddyn::cLocalSolverMode);
                    for (double value : residual) {
                        EXPECT_NEAR(value, 0.0, 1e-6);
                    }
                    ++counts[2];
                } else {
                    auto* model = dynamic_cast<griddyn::Governor*>(
                        primary(*simulation, bus)->find("governor"));
                    ASSERT_NE(model, nullptr);
                    ASSERT_NO_THROW(model->dynInitializeA(0.0, 0));
                    ASSERT_NO_THROW(
                        model->dynInitializeB({1.0, griddyn::kNullVal, 0.5}, {0.5}, fields));
                    std::vector<double> residual(model->getStates().size(), 0.0);
                    model->residual({1.0, fields[1], 0.5},
                                    griddyn::emptyStateData,
                                    residual.data(),
                                    griddyn::cLocalSolverMode);
                    for (double value : residual) {
                        EXPECT_NEAR(value, 0.0, 1e-6);
                    }
                    ++counts[modelName == "WSIEG1" ? 0 : 1];
                }
            }
        }
        record.clear();
    }
    EXPECT_EQ(counts, (std::array<unsigned, 3>{24, 4, 39}));
}
