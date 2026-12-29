/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <system_error>

namespace fmi_test {

/** A uniquely named directory that is removed, along with its contents, when it goes out of
 * scope.*/
class TemporaryDirectory {
  public:
    TemporaryDirectory()
    {
        static std::atomic<unsigned int> counter{0};
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = std::filesystem::temp_directory_path() /
            ("griddyn_fmi2_test_" + std::to_string(stamp) + "_" + std::to_string(counter++));
        std::filesystem::create_directories(path_);
    }
    ~TemporaryDirectory()
    {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }
    TemporaryDirectory(const TemporaryDirectory&) = delete;
    TemporaryDirectory& operator=(const TemporaryDirectory&) = delete;
    TemporaryDirectory(TemporaryDirectory&&) = delete;
    TemporaryDirectory& operator=(TemporaryDirectory&&) = delete;

    /// Return the directory path.
    const std::filesystem::path& path() const { return path_; }

    /// Write a text file at a path relative to this directory, creating parent directories.
    void writeText(const std::filesystem::path& relative, std::string_view text) const
    {
        const auto file = path_ / relative;
        std::filesystem::create_directories(file.parent_path());
        std::ofstream out(file, std::ios::binary);
        out << text;
    }

  private:
    std::filesystem::path path_;
};

/** Options controlling the minimal FMI 2 model description produced by modelDescriptionXml.*/
struct ModelDescriptionOptions {
    std::string fmiVersion{"2.0"};  //!< Value of the fmiVersion attribute.
    std::string identifier{"TestModel"};  //!< Model identifier used by both interfaces.
    bool modelExchange{true};  //!< Declare a Model Exchange interface.
    bool coSimulation{true};  //!< Declare a Co-Simulation interface.
    bool canGetAndSetState{false};  //!< Advertise canGetAndSetFMUstate on both interfaces.
    bool canSerializeState{false};  //!< Advertise canSerializeFMUstate on both interfaces.
    bool providesDirectionalDerivative{false};  //!< Advertise directional derivatives.
    int numberOfEventIndicators{0};  //!< Value of numberOfEventIndicators.
};

/** Build a small FMI 2 model description with one state, one derivative, one input, one output,
 *  an Integer parameter, and a Boolean parameter.
 *  Variables: x(0, state), der(x)(1), u(2, input), y(3, output), n(4, Integer), flag(5, Boolean).
 */
inline std::string modelDescriptionXml(const ModelDescriptionOptions& options = {})
{
    std::string xml;
    xml += R"(<?xml version="1.0" encoding="UTF-8"?>)";
    xml += "\n<fmiModelDescription fmiVersion=\"" + options.fmiVersion +
        "\" modelName=\"TestModel\" guid=\"{00000000-0000-0000-0000-000000000001}\"";
    if (options.modelExchange && options.numberOfEventIndicators > 0) {
        xml +=
            " numberOfEventIndicators=\"" + std::to_string(options.numberOfEventIndicators) + "\"";
    }
    xml += ">\n";
    const std::string capabilities =
        std::string(options.canGetAndSetState ? " canGetAndSetFMUstate=\"true\"" : "") +
        (options.canSerializeState ? " canSerializeFMUstate=\"true\"" : "") +
        (options.providesDirectionalDerivative ? " providesDirectionalDerivative=\"true\"" : "");
    if (options.modelExchange) {
        xml += "  <ModelExchange modelIdentifier=\"" + options.identifier + "\"" + capabilities +
            "/>\n";
    }
    if (options.coSimulation) {
        xml += "  <CoSimulation modelIdentifier=\"" + options.identifier + "\"" + capabilities +
            "/>\n";
    }
    xml += R"xml(  <ModelVariables>
    <ScalarVariable name="x" valueReference="0" causality="local" variability="continuous" initial="calculated"><Real start="0.0"/></ScalarVariable>
    <ScalarVariable name="der(x)" valueReference="1" causality="local" variability="continuous" initial="calculated"><Real derivative="1"/></ScalarVariable>
    <ScalarVariable name="u" valueReference="2" causality="input" variability="continuous"><Real start="0.0"/></ScalarVariable>
    <ScalarVariable name="y" valueReference="3" causality="output" variability="continuous" initial="calculated"><Real/></ScalarVariable>
    <ScalarVariable name="n" valueReference="4" causality="parameter" variability="fixed"><Integer start="3"/></ScalarVariable>
    <ScalarVariable name="flag" valueReference="5" causality="parameter" variability="fixed"><Boolean start="true"/></ScalarVariable>
  </ModelVariables>
  <ModelStructure>
    <Outputs><Unknown index="4"/></Outputs>
    <Derivatives><Unknown index="2"/></Derivatives>
  </ModelStructure>
</fmiModelDescription>
)xml";
    return xml;
}

}  // namespace fmi_test
