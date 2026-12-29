/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// Tests for FMI 2 description parsing and FMU loading. Directory-based FMUs are built in a
// temporary directory; the binary-backed cases copy the minimal stub library built by CMake.

#include "fmi/fmi_import/fmiImport.h"
#include "fmi/fmi_import/fmiInfo.h"
#include "fmi/fmi_import/fmiObjects.h"
#include "temporaryFmuDirectory.h"
#include <filesystem>
#include <gtest/gtest.h>
#include <limits>
#include <string>
#include <string_view>

namespace {

/// Path to the complete stub binary, supplied by the build.
std::filesystem::path stubBinaryPath()
{
    return {GRIDDYN_FMI2_TEST_BINARY};
}

/// Path to the stub binary that omits fmi2DoStep, supplied by the build.
std::filesystem::path stubNoDoStepBinaryPath()
{
    return {GRIDDYN_FMI2_TEST_BINARY_NO_DOSTEP};
}

/// Location of a binary inside a directory FMU for the platform this test was built for.
std::filesystem::path binaryRelativePath(const std::string& identifier)
{
#ifdef _WIN32
    return std::filesystem::path("binaries/win64") / (identifier + ".dll");
#else
#    ifdef __APPLE__
    return std::filesystem::path("binaries/darwin64") / (identifier + ".dylib");
#    else
    return std::filesystem::path("binaries/linux64") / (identifier + ".so");
#    endif
#endif
}

/// Copy a built stub binary into the FMU directory under the given model identifier.
void installStub(const fmi_test::TemporaryDirectory& dir,
                 const std::filesystem::path& stub,
                 const std::string& identifier)
{
    const auto target = dir.path() / binaryRelativePath(identifier);
    std::filesystem::create_directories(target.parent_path());
    std::filesystem::copy_file(stub, target, std::filesystem::copy_options::overwrite_existing);
}

}  // namespace

TEST(FmiInfoLoading, SeparatesModelExchangeAndCoSimulationFlags)
{
    fmi_test::TemporaryDirectory dir;
    fmi_test::ModelDescriptionOptions options;
    options.modelExchange = true;
    options.coSimulation = false;
    options.canGetAndSetState = true;
    dir.writeText("modelDescription.xml", fmi_test::modelDescriptionXml(options));

    FmiInfo info;
    ASSERT_EQ(info.loadFile((dir.path() / "modelDescription.xml").string()), 0);
    EXPECT_TRUE(info.checkFlag(MODEL_EXCHANGE_CAPABLE));
    EXPECT_FALSE(info.checkFlag(CO_SIMULATION_CAPABLE));
    EXPECT_TRUE(info.checkFlag(CAN_GET_AND_SET_FMU_STATE, FmuType::MODEL_EXCHANGE));
    EXPECT_FALSE(info.checkFlag(CAN_GET_AND_SET_FMU_STATE, FmuType::COSIMULATION));
}

TEST(FmiInfoLoading, CoSimulationOnlyFlagsStayOnTheCoSimulationInterface)
{
    fmi_test::TemporaryDirectory dir;
    fmi_test::ModelDescriptionOptions options;
    options.modelExchange = false;
    options.coSimulation = true;
    options.canSerializeState = true;
    dir.writeText("modelDescription.xml", fmi_test::modelDescriptionXml(options));

    FmiInfo info;
    ASSERT_EQ(info.loadFile((dir.path() / "modelDescription.xml").string()), 0);
    EXPECT_FALSE(info.checkFlag(MODEL_EXCHANGE_CAPABLE));
    EXPECT_TRUE(info.checkFlag(CO_SIMULATION_CAPABLE));
    EXPECT_TRUE(info.checkFlag(CAN_SERIALIZE_FMU_STATE, FmuType::COSIMULATION));
    EXPECT_FALSE(info.checkFlag(CAN_SERIALIZE_FMU_STATE, FmuType::MODEL_EXCHANGE));
}

TEST(FmiInfoLoading, CountsEventIndicatorsAndStates)
{
    fmi_test::TemporaryDirectory dir;
    fmi_test::ModelDescriptionOptions options;
    options.numberOfEventIndicators = 3;
    dir.writeText("modelDescription.xml", fmi_test::modelDescriptionXml(options));

    FmiInfo info;
    ASSERT_EQ(info.loadFile((dir.path() / "modelDescription.xml").string()), 0);
    EXPECT_EQ(info.getCounts("events"), 3);
    // The description has one derivative, so exactly one continuous state.
    EXPECT_EQ(info.getCounts("states"), 1);
}

TEST(FmiInfoLoading, PreservesExactReferencesAndExperimentDefaults)
{
    fmi_test::TemporaryDirectory dir;
    dir.writeText("modelDescription.xml", R"(
        <fmiModelDescription fmiVersion="2.0" numberOfEventIndicators=" +3 ">
          <ModelExchange modelIdentifier="TestModel"/>
          <DefaultExperiment stopTime="12.5seconds"/>
          <ModelVariables>
            <ScalarVariable name="x" valueReference="0"><Real/></ScalarVariable>
            <ScalarVariable name="y" valueReference="4294967295" causality="output"><Real/></ScalarVariable>
          </ModelVariables>
          <ModelStructure><Outputs><Unknown index="+2" dependencies="1"/></Outputs></ModelStructure>
        </fmiModelDescription>)");
    FmiInfo info;
    ASSERT_EQ(info.loadFile((dir.path() / "modelDescription.xml").string()), 0);
    EXPECT_EQ(info.getCounts("events"), 3);
    EXPECT_EQ(info.getVariableInformation("x").valueRef, 0U);
    EXPECT_EQ(info.getVariableInformation("y").valueRef,
              std::numeric_limits<fmi2ValueReference>::max());
    EXPECT_DOUBLE_EQ(info.getReal("stopTime"), 12.5);
    EXPECT_DOUBLE_EQ(info.getReal("tolerance"), 1e-8);
    const auto& dependencies = info.getOutputDependencies(1);
    ASSERT_EQ(dependencies.size(), 1U);
    EXPECT_EQ(dependencies.front().first, 0);
    EXPECT_EQ(dependencies.front().second, 1);
}

TEST(FmiInfoLoading, RejectsInvalidCountsReferencesAndStructureIndices)
{
    fmi_test::TemporaryDirectory dir;
    fmi_test::ModelDescriptionOptions options;
    options.numberOfEventIndicators = 3;
    const auto baseline = fmi_test::modelDescriptionXml(options);
    struct Case {
        std::string_view original;
        std::string_view replacement;
    };
    constexpr Case cases[] = {
        {"numberOfEventIndicators=\"3\"", "numberOfEventIndicators=\"2147483648\""},
        {"CoSimulation modelIdentifier=\"TestModel\"",
         "CoSimulation modelIdentifier=\"TestModel\" maxOutputDerivativeOrder=\"3.5\""},
        {"valueReference=\"0\"", "valueReference=\"4294967296\""},
        {"valueReference=\"0\"", "valueReference=\"-1\""},
        {"valueReference=\"0\"", "valueReference=\"0suffix\""},
        {"derivative=\"1\"", "derivative=\"7\""},
        {"index=\"2\"", "index=\"9\""},
        {"index=\"4\"", "index=\"4.5\""},
        {"index=\"4\"", "index=\"4\" dependencies=\"1 2\" dependenciesKind=\"fixed\""},
        {"index=\"4\"", "index=\"4\" dependencies=\"7\""},
    };
    const auto path = (dir.path() / "modelDescription.xml").string();
    FmiInfo info;
    for (const auto& [original, replacement] : cases) {
        SCOPED_TRACE(replacement);
        dir.writeText("modelDescription.xml", baseline);
        ASSERT_EQ(info.loadFile(path), 0);
        auto invalid = baseline;
        const auto position = invalid.find(original);
        ASSERT_NE(position, std::string::npos);
        invalid.replace(position, original.size(), replacement);
        dir.writeText("modelDescription.xml", invalid);
        EXPECT_EQ(info.loadFile(path), FmiInfo::invalidDescription);
        EXPECT_EQ(info.getCounts("variables"), 0);
    }
}

TEST(FmiInfoLoading, RejectsUnsupportedAndMalformedDescriptions)
{
    fmi_test::TemporaryDirectory dir;

    fmi_test::ModelDescriptionOptions future;
    future.fmiVersion = "3.0";
    dir.writeText("future.xml", fmi_test::modelDescriptionXml(future));
    FmiInfo unsupported;
    EXPECT_EQ(unsupported.loadFile((dir.path() / "future.xml").string()),
              FmiInfo::unsupportedVersion);

    auto missingVersion = fmi_test::modelDescriptionXml();
    const auto attribute = missingVersion.find("fmiVersion=\"2.0\" ");
    ASSERT_NE(attribute, std::string::npos);
    missingVersion.erase(attribute, std::string("fmiVersion=\"2.0\" ").size());
    dir.writeText("noversion.xml", missingVersion);
    FmiInfo noVersion;
    EXPECT_EQ(noVersion.loadFile((dir.path() / "noversion.xml").string()), FmiInfo::invalidVersion);

    dir.writeText("other.xml", "<notAModel/>\n");
    FmiInfo wrongRoot;
    EXPECT_EQ(wrongRoot.loadFile((dir.path() / "other.xml").string()), FmiInfo::invalidDescription);
}

TEST(FmiLibraryLoading, MissingPathReportsInvalidDescription)
{
    fmi_test::TemporaryDirectory dir;
    FmiLibrary library;
    EXPECT_FALSE(library.loadFmu((dir.path() / "missing.fmu").string()));
    EXPECT_FALSE(library.isXmlLoaded());
    EXPECT_EQ(library.getErrorCode(), FmiInfo::invalidDescription);
}

TEST(FmiLibraryLoading, DirectoryFmuWithoutBinaryLoadsDescriptionOnly)
{
    fmi_test::TemporaryDirectory dir;
    dir.writeText("modelDescription.xml", fmi_test::modelDescriptionXml());

    FmiLibrary library(dir.path().string());
    EXPECT_TRUE(library.isXmlLoaded());
    EXPECT_NO_THROW(library.loadSharedLibrary(FmuType::COSIMULATION));
    EXPECT_FALSE(library.isSoLoaded(FmuType::COSIMULATION));
}

TEST(FmiLibraryLoading, RejectsPathTraversalInModelIdentifier)
{
    fmi_test::TemporaryDirectory dir;
    fmi_test::ModelDescriptionOptions options;
    options.identifier = "../escape";
    dir.writeText("modelDescription.xml", fmi_test::modelDescriptionXml(options));
    // Place a binary where an unchecked identifier would resolve it.
    std::filesystem::copy_file(stubBinaryPath(),
                               dir.path() / "escape.dll",
                               std::filesystem::copy_options::overwrite_existing);

    FmiLibrary library(dir.path().string());
    ASSERT_TRUE(library.isXmlLoaded());
    EXPECT_NO_THROW(library.loadSharedLibrary(FmuType::COSIMULATION));
    EXPECT_FALSE(library.isSoLoaded(FmuType::COSIMULATION));
}

TEST(FmiLibraryLoading, LoadsStubBinaryAndCreatesCoSimulationInstance)
{
    fmi_test::TemporaryDirectory dir;
    fmi_test::ModelDescriptionOptions options;
    options.modelExchange = false;
    dir.writeText("modelDescription.xml", fmi_test::modelDescriptionXml(options));
    installStub(dir, stubBinaryPath(), "TestModel");

    FmiLibrary library(dir.path().string());
    ASSERT_TRUE(library.isXmlLoaded());
    library.loadSharedLibrary(FmuType::COSIMULATION);
    EXPECT_TRUE(library.isSoLoaded(FmuType::COSIMULATION));
    EXPECT_EQ(library.getVersion(), "2.0");
    EXPECT_EQ(library.getTypes(), "default");

    auto instance = library.createCoSimulationInstance("sim");
    EXPECT_NE(instance, nullptr);
}

TEST(FmiLibraryLoading, MissingRequiredCoSimulationSymbolIsReported)
{
    fmi_test::TemporaryDirectory dir;
    fmi_test::ModelDescriptionOptions options;
    options.modelExchange = false;
    dir.writeText("modelDescription.xml", fmi_test::modelDescriptionXml(options));
    installStub(dir, stubNoDoStepBinaryPath(), "TestModel");

    FmiLibrary library(dir.path().string());
    ASSERT_TRUE(library.isXmlLoaded());
    try {
        library.loadSharedLibrary(FmuType::COSIMULATION);
        FAIL() << "a binary without fmi2DoStep must be rejected";
    }
    catch (const std::runtime_error& error) {
        EXPECT_NE(std::string(error.what()).find("fmi2DoStep"), std::string::npos);
    }
    EXPECT_FALSE(library.isSoLoaded(FmuType::COSIMULATION));
}

TEST(FmiLibraryLoading, FailedReloadDoesNotKeepThePreviousDescription)
{
    fmi_test::TemporaryDirectory good;
    good.writeText("modelDescription.xml", fmi_test::modelDescriptionXml());
    fmi_test::TemporaryDirectory bad;
    fmi_test::ModelDescriptionOptions future;
    future.fmiVersion = "3.0";
    bad.writeText("modelDescription.xml", fmi_test::modelDescriptionXml(future));

    FmiLibrary library;
    ASSERT_TRUE(library.loadFmu(good.path().string()));
    EXPECT_TRUE(library.isXmlLoaded());
    EXPECT_FALSE(library.loadFmu(bad.path().string()));
    EXPECT_FALSE(library.isXmlLoaded());
    EXPECT_EQ(library.getErrorCode(), FmiInfo::unsupportedVersion);
}

TEST(FmiLibraryLoading, NonArchiveFileIsRejectedWithAnErrorCode)
{
    fmi_test::TemporaryDirectory dir;
    dir.writeText("dummy.fmu", "this is not a zip archive\n");
    FmiLibrary library;
    EXPECT_FALSE(library.loadFmu((dir.path() / "dummy.fmu").string()));
    EXPECT_FALSE(library.isXmlLoaded());
    EXPECT_NE(library.getErrorCode(), 0);
}
