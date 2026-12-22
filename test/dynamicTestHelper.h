/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "fileInput/ReaderInfo.h"
#include "gtestHelper.h"
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn::test {
// The same small cases support reader, interaction, and independent reference tests.
inline std::string dynamicTestPath(std::string_view fileName)
{
    return (std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "comparison_tests" / fileName).string();
}

inline std::string readerErrorTestPath(std::string_view fileName)
{
    return (std::filesystem::path{GRIDDYN_TEST_DIRECTORY} / "reader_error_tests" / fileName)
        .string();
}

inline std::unique_ptr<GridDynSimulation>
    loadDynamicTestCase(std::string_view machineDyrFile,
                        const std::vector<std::string_view>& controllerDyrFiles,
                        ReaderInfo* readerInfo = nullptr)
{
    auto simulation = std::make_unique<GridDynSimulation>();
    loadFile(simulation.get(), dynamicTestPath("ieee14.raw"), readerInfo);
    if (!machineDyrFile.empty()) {
        loadFile(simulation.get(), dynamicTestPath(machineDyrFile));
    }
    for (const auto file : controllerDyrFiles) {
        loadFile(simulation.get(), dynamicTestPath(file));
    }
    return simulation;
}
}  // namespace griddyn::test
