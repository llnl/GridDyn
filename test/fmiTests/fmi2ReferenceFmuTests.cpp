/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// Reference FMUs from the HELICS-FMI test suite that are not shipped with GridDyn. Each test
// skips with a message naming the missing file, and runs its load check if the file is added.

#include "fmi/fmi_import/fmiImport.h"
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <string>
#include <string_view>

namespace {
constexpr std::string_view referenceDirectory = GRIDDYN_TEST_DIRECTORY "/fmi_tests/test_fmus/";
}  // namespace

TEST(FmiReferenceFmu, FeedThrough)
{
    const std::filesystem::path file =
        std::filesystem::path(referenceDirectory) / "Feedthrough.fmu";
    if (!std::filesystem::exists(file)) {
        GTEST_SKIP() << "Feedthrough.fmu is not in test/test_files/fmi_tests/test_fmus";
    }
    FmiLibrary library(file.string());
    EXPECT_TRUE(library.isXmlLoaded());
}

TEST(FmiReferenceFmu, BouncingBall)
{
    const std::filesystem::path file =
        std::filesystem::path(referenceDirectory) / "BouncingBall.fmu";
    if (!std::filesystem::exists(file)) {
        GTEST_SKIP() << "BouncingBall.fmu is not in test/test_files/fmi_tests/test_fmus";
    }
    FmiLibrary library(file.string());
    EXPECT_TRUE(library.isXmlLoaded());
}

TEST(FmiReferenceFmu, Resource)
{
    const std::filesystem::path file = std::filesystem::path(referenceDirectory) / "Resource.fmu";
    if (!std::filesystem::exists(file)) {
        GTEST_SKIP() << "Resource.fmu is not in test/test_files/fmi_tests/test_fmus";
    }
    FmiLibrary library(file.string());
    EXPECT_TRUE(library.isXmlLoaded());
}

TEST(FmiReferenceFmu, Dahlquist)
{
    const std::filesystem::path file = std::filesystem::path(referenceDirectory) / "Dahlquist.fmu";
    if (!std::filesystem::exists(file)) {
        GTEST_SKIP() << "Dahlquist.fmu is not in test/test_files/fmi_tests/test_fmus";
    }
    FmiLibrary library(file.string());
    EXPECT_TRUE(library.isXmlLoaded());
}

TEST(FmiReferenceFmu, Stair)
{
    const std::filesystem::path file = std::filesystem::path(referenceDirectory) / "Stair.fmu";
    if (!std::filesystem::exists(file)) {
        GTEST_SKIP() << "Stair.fmu is not in test/test_files/fmi_tests/test_fmus";
    }
    FmiLibrary library(file.string());
    EXPECT_TRUE(library.isXmlLoaded());
}

TEST(FmiReferenceFmu, VanDerPolLocalCopy)
{
    const std::filesystem::path file = std::filesystem::path(referenceDirectory) / "vanDerPol.fmu";
    if (!std::filesystem::exists(file)) {
        GTEST_SKIP() << "vanDerPol.fmu is not in test/test_files/fmi_tests/test_fmus";
    }
    // The tracked file is an HTML page rather than a zip archive, so it cannot be an FMU.
    std::ifstream stream(file, std::ios::binary);
    std::string signature(2, '\0');
    stream.read(signature.data(), 2);
    if (signature != "PK") {
        GTEST_SKIP() << "vanDerPol.fmu is not a zip archive (it is an HTML page), so it cannot be "
                        "loaded as an FMU";
    }
    FmiLibrary library(file.string());
    EXPECT_TRUE(library.isXmlLoaded());
}
