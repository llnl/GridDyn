/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/** @file
 * Cross-model regression test for explicit stepping.
 *
 * For every factory-registered governor and exciter that initializes at a standard operating
 * point, a single short timestep() must advance each differential state by approximately
 * h*derivative().  This catches models whose timestep() integrates the wrong state indices,
 * skips states, or silently inherits a base implementation that does not match the model.
 */

#include "../gtestHelper.h"
#include "core/ObjectFactory.hpp"
#include "griddyn/Exciter.h"
#include "griddyn/Governor.h"
#include "griddyn/gridDynDefinitions.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <gtest/gtest.h>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <vector>

using namespace griddyn;

namespace {
constexpr double stepSize = 1e-7;

struct StepCheckResult {
    bool initialized = false;
    std::string failure;
};

/** Check that one short explicit step matches the model's derivative for every differential
 * state.  Returns initialized=false when the model cannot initialize at the generic operating
 * point (those models are reported and covered by dedicated tests instead). */
StepCheckResult checkExplicitStep(GridSubModel& model,
                                  IOdata inputs,
                                  const IOdata& desiredOutput,
                                  const std::vector<std::pair<std::size_t, double>>& perturbation)
{
    StepCheckResult result;
    IOdata fieldSet(std::max<std::size_t>(2, inputs.size()), 0.0);
    try {
        model.dynInitializeA(0.0, 0);
        model.dynInitializeB(inputs, desiredOutput, fieldSet);
    }
    catch (const std::exception&) {
        return result;
    }
    if (!model.getSubObjects().empty()) {
        // Block-composed models keep their states in child objects; the local state vector
        // does not describe them.
        return result;
    }
    const auto algCount = static_cast<std::size_t>(model.algSize(cLocalSolverMode));
    const auto diffCount = static_cast<std::size_t>(model.diffSize(cLocalSolverMode));
    if (diffCount == 0 || model.getStates().size() != algCount + diffCount) {
        return result;
    }
    result.initialized = true;

    // Use the initialization-supplied references so only the perturbation drives the model.
    for (std::size_t index = 1; index < std::min(fieldSet.size(), inputs.size()); ++index) {
        if (fieldSet[index] != 0.0) {
            inputs[index] = fieldSet[index];
        }
    }
    for (const auto& [index, delta] : perturbation) {
        inputs[index] += delta;
    }

    const std::vector<double> before = model.getStates();
    std::vector<double> rates(before.size(), 0.0);
    model.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
    model.timestep(stepSize, inputs, cLocalSolverMode);
    const auto& after = model.getStates();

    double maximumRate = 0.0;
    for (std::size_t index = algCount; index < before.size(); ++index) {
        maximumRate = std::max(maximumRate, std::abs(rates[index]));
    }
    for (std::size_t index = algCount; index < before.size(); ++index) {
        const double expected = stepSize * rates[index];
        const double actual = after[index] - before[index];
        // The explicit integrators differ (Euler, Heun, RK4), so only first-order agreement is
        // required.  Higher-order integrators legitimately move states whose initial rate is
        // zero by about h^2*(J*f); bound that by a small fraction of the largest first-order
        // change, which still exposes skipped or misindexed states.
        const double tolerance =
            (0.05 * std::abs(expected)) + (0.01 * stepSize * maximumRate) + 1e-14;
        if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
            result.failure += std::format("state {}: expected change {:.6e} got {:.6e}; ",
                                          index,
                                          expected,
                                          actual);
        }
    }
    return result;
}

template<class ModelType>
std::unique_ptr<ModelType> createModel(std::string_view component, const std::string& name)
{
    auto* object = CoreObjectFactory::instance()->createObject(component, name);
    auto* model = dynamic_cast<ModelType*>(object);
    if (model == nullptr) {
        delete object;
        return nullptr;
    }
    return std::unique_ptr<ModelType>(model);
}
}  // namespace

TEST(ExplicitTimestepTests, GovernorTimestepMatchesDerivative)
{
    // Models with known-correct dedicated explicit-step coverage must not silently drop out.
    const std::set<std::string> required{
        "ieeesimple", "reheat", "steamnr", "steamtcsr", "ieeeg2", "tg2"};
    std::set<std::string> covered;
    for (const auto& name : CoreObjectFactory::instance()->getTypeNames("governor")) {
        if (name.starts_with("fmi")) {
            continue;
        }
        SCOPED_TRACE(name);
        auto governor = createModel<Governor>("governor", name);
        ASSERT_NE(governor, nullptr);
        IOdata inputs(std::max<count_t>(governor->numInputs(), 3), 0.0);
        inputs[govOmegaInLocation] = 1.0;
        inputs[govpSetInLocation] = 0.6;
        inputs[govElectricalPowerInLocation] = 0.6;
        const auto result =
            checkExplicitStep(*governor, inputs, {0.6}, {{govOmegaInLocation, -0.002}});
        if (!result.initialized) {
            continue;
        }
        covered.insert(name);
        EXPECT_TRUE(result.failure.empty()) << name << ": " << result.failure;
    }
    for (const auto& name : required) {
        EXPECT_TRUE(covered.contains(name)) << name << " was not exercised";
    }
}

TEST(ExplicitTimestepTests, ExciterTimestepMatchesDerivative)
{
    const std::set<std::string> required{"type1", "dc1a", "dc2a", "type2", "sexs"};
    std::set<std::string> covered;
    for (const auto& name : CoreObjectFactory::instance()->getTypeNames("exciter")) {
        if (name.starts_with("fmi")) {
            continue;
        }
        SCOPED_TRACE(name);
        auto exciter = createModel<Exciter>("exciter", name);
        ASSERT_NE(exciter, nullptr);
        IOdata inputs(exciterInputCount, 0.0);
        inputs[exciterVoltageInLocation] = 1.0;
        inputs[exciterVsetInLocation] = 1.0;
        inputs[exciterPmechInLocation] = 0.8;
        inputs[exciterOmegaInLocation] = 1.0;
        inputs[exciterIdInLocation] = 0.4;
        inputs[exciterIqInLocation] = 0.6;
        inputs[exciterVdInLocation] = 0.5;
        inputs[exciterVqInLocation] = std::sqrt(0.75);
        inputs[exciterElectricalPowerInLocation] = 0.8;
        inputs[exciterElectricalTorqueInLocation] = 0.8;
        inputs[exciterXadIfdInLocation] = 1.6;
        const auto result =
            checkExplicitStep(*exciter, inputs, {1.6}, {{exciterVoltageInLocation, -0.002}});
        if (!result.initialized) {
            continue;
        }
        covered.insert(name);
        EXPECT_TRUE(result.failure.empty()) << name << ": " << result.failure;
    }
    for (const auto& name : required) {
        EXPECT_TRUE(covered.contains(name)) << name << " was not exercised";
    }
}
