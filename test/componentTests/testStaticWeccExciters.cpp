/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ModelDescription.h"
#include "core/ObjectFactory.hpp"
#include "griddyn/Exciter.h"
#include "utilities/MatrixDataSparse.hpp"
#include <array>
#include <cmath>
#include <cstddef>
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <vector>

using namespace griddyn;  // NOLINT
namespace {
IOdata inputsForStaticExciter()
{
    IOdata inputs(exciterInputCount, 0.0);
    inputs[exciterVoltageInLocation] = inputs[exciterVsetInLocation] = 1.0;
    inputs[exciterOmegaInLocation] = 1.0;
    inputs[exciterVdInLocation] = 1.0;
    inputs[exciterXadIfdInLocation] = 1.1;
    return inputs;
}
std::unique_ptr<Exciter> makeStaticExciter(const std::string& name)
{
    return std::unique_ptr<Exciter>(
        static_cast<Exciter*>(CoreObjectFactory::instance()->createObject("exciter", name)));
}
void initializeStatic(Exciter& model, const IOdata& inputs)
{
    model.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    model.dynInitializeB(inputs, {2.0}, fieldSet);
}
void checkStaticJacobian(Exciter& model, const IOdata& inputs, std::vector<double> states)
{
    model.setOffset(0, cDaeSolverMode);
    std::vector<double> rates(states.size(), 0.0);
    IOlocs locations(exciterInputCount);
    for (index_t index = 0; index < exciterInputCount; ++index) {
        locations[index] = static_cast<index_t>(states.size()) + index;
    }
    StateData data(0.1, states.data(), rates.data());
    data.stateSize = static_cast<count_t>(states.size());
    data.cj = 1.3;
    model.rootCheck(inputs, data, cDaeSolverMode, CheckLevel::FULL_CHECK);
    MatrixDataSparse<double> matrix;
    model.jacobianElements(inputs, data, matrix, locations, cDaeSolverMode);
    constexpr double step = 1e-6;
    for (std::size_t column = 0; column < states.size() + inputs.size(); ++column) {
        auto plusStates = states;
        auto minusStates = states;
        auto plusInputs = inputs;
        auto minusInputs = inputs;
        auto plusRates = rates;
        auto minusRates = rates;
        if (column < states.size()) {
            plusStates[column] += step;
            minusStates[column] -= step;
            if (column > 0) {
                plusRates[column] += data.cj * step;
                minusRates[column] -= data.cj * step;
            }
        } else {
            plusInputs[column - states.size()] += step;
            minusInputs[column - states.size()] -= step;
        }
        std::vector<double> plusResidual(states.size());
        std::vector<double> minusResidual(states.size());
        StateData plus(0.1, plusStates.data(), plusRates.data());
        StateData minus(0.1, minusStates.data(), minusRates.data());
        plus.stateSize = minus.stateSize = static_cast<count_t>(states.size());
        model.residual(plusInputs, plus, plusResidual.data(), cDaeSolverMode);
        model.residual(minusInputs, minus, minusResidual.data(), cDaeSolverMode);
        for (std::size_t row = 0; row < states.size(); ++row) {
            EXPECT_NEAR(matrix.at(static_cast<index_t>(row), static_cast<index_t>(column)),
                        (plusResidual[row] - minusResidual[row]) / (2.0 * step),
                        2e-5)
                << "row " << row << " column " << column;
        }
    }
}
void configureSt6EquationCase(Exciter& model)
{
    model.set("tr", 0.1);
    model.set("kpa", 3.0);
    model.set("kia", 4.0);
    model.set("kda", 0.5);
    model.set("tda", 0.1);
    model.set("vamax", 10.0);
    model.set("vamin", -10.0);
    model.set("kff", 0.4);
    model.set("km", 0.6);
    model.set("kg", 0.2);
    model.set("tg", 0.3);
    model.set("klr", 1.0);
    model.set("ilr", 100.0);
    model.set("vrmult", 0.0);
    model.set("ts", 0.2);
}
void configureSt7EquationCase(Exciter& model)
{
    model.set("tr", 0.0);
    model.set("tg", 0.0);
    model.set("tf", 0.0);
    model.set("tc", 0.0);
    model.set("tb", 0.0);
    model.set("kpa", 4.0);
    model.set("kia", 1.0);
    model.set("tia", 1.0);
    model.set("vmax", 5.0);
    model.set("vmin", -5.0);
    model.set("vrmax", 10.0);
    model.set("vrmin", -10.0);
}
}  // namespace

TEST(StaticWeccExciterTests, FactoriesCloneAndInitializeAllFiveNames)
{
    const auto inputs = inputsForStaticExciter();
    for (const auto* name : {"st6b", "esst6b", "st7b", "esst7b", "st7c"}) {
        SCOPED_TRACE(name);
        auto model = makeStaticExciter(name);
        ASSERT_NE(model, nullptr);
        model->set("tr", 0.04);
        initializeStatic(*model, inputs);
        EXPECT_DOUBLE_EQ(model->getOutput(), 2.0);
        std::vector<double> residual(model->getStates().size());
        model->residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
        for (double value : residual) {
            EXPECT_NEAR(value, 0.0, 1e-10);
        }
        std::unique_ptr<CoreObject> clonedObject(model->clone());
        auto* cloned = dynamic_cast<Exciter*>(clonedObject.get());
        ASSERT_NE(cloned, nullptr);
        EXPECT_EQ(cloned->getModelDescription().name(), model->getModelDescription().name());
        EXPECT_DOUBLE_EQ(cloned->get("tr"), 0.04);
        initializeStatic(*cloned, inputs);
        checkStaticJacobian(*model, inputs, model->getStates());
    }
}
TEST(StaticWeccExciterTests, St6PidInnerFeedbackAndFiringLagMatchTheEquations)
{
    auto model = makeStaticExciter("st6b");
    configureSt6EquationCase(*model);
    auto inputs = inputsForStaticExciter();
    initializeStatic(*model, inputs);
    EXPECT_NEAR(model->getStates()[2], 2.24, 1e-12);
    inputs[exciterVsetInLocation] += 0.1;
    std::vector<double> rates(model->getStates().size());
    model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
    EXPECT_NEAR(rates[2], 0.4, 1e-12);
    EXPECT_NEAR(rates[3], 1.0, 1e-12);
    EXPECT_NEAR(rates[4], 0.16 / 0.3, 1e-12);
    EXPECT_NEAR(rates[5], 4.0, 1e-12);
    checkStaticJacobian(*model, inputs, model->getStates());
    model->set("tg", 0.0);
    model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
    EXPECT_NEAR(rates[5], ((3.04 / 1.12) - 2.0) / 0.2, 1e-12);
    checkStaticJacobian(*model, inputs, model->getStates());
}
TEST(StaticWeccExciterTests, St6CurrentLimitAndActualSourceMagnitudeHaveCorrectDerivatives)
{
    auto model = makeStaticExciter("esst6b");
    model->set("klr", 1.0);
    model->set("kcl", 1.0);
    model->set("ilr", 100.0);
    model->set("vrmin", -5.0);
    model->set("vrmult", 1.0);
    auto inputs = inputsForStaticExciter();
    initializeStatic(*model, inputs);
    model->set("ilr", 1.0);
    inputs[exciterXadIfdInLocation] = 3.0;
    inputs[exciterVdInLocation] = 0.3;
    inputs[exciterVqInLocation] = 0.4;
    model->timestep(0.0, inputs, cLocalSolverMode);
    EXPECT_NEAR(model->getOutput(), -1.0, 1e-12);
    checkStaticJacobian(*model, inputs, model->getStates());
    inputs[exciterXadIfdInLocation] = 10.0;
    model->timestep(0.0, inputs, cLocalSolverMode);
    EXPECT_NEAR(model->getOutput(), -2.5, 1e-12);
    checkStaticJacobian(*model, inputs, model->getStates());
    model->set("vrmult", 0.0);
    model->timestep(0.0, inputs, cLocalSolverMode);
    EXPECT_DOUBLE_EQ(model->getOutput(), -5.0);
}
TEST(StaticWeccExciterTests, St6FeedbackIncludesTheSourceBeforeTheFiringLag)
{
    auto model = makeStaticExciter("esst6b");
    configureSt6EquationCase(*model);
    model->set("vrmult", 1.0);
    auto inputs = inputsForStaticExciter();
    inputs[exciterVdInLocation] = 0.8;
    initializeStatic(*model, inputs);
    EXPECT_NEAR(model->getStates()[4], 0.4, 1e-12);
    EXPECT_NEAR(model->getStates()[2], 2.5 + (0.6 * 0.4), 1e-12);
    inputs[exciterVdInLocation] = 0.6;
    std::vector<double> rates(model->getStates().size());
    model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
    EXPECT_NEAR(rates[4], ((0.2 * 1.5) - 0.4) / 0.3, 1e-12);
    EXPECT_NEAR(rates[5], (1.5 - 2.0) / 0.2, 1e-12);
    checkStaticJacobian(*model, inputs, model->getStates());
    model->set("tg", 0.0);
    model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
    const double field = 0.6 * 2.74 / (1.0 + (0.6 * 0.2 * 0.6));
    EXPECT_NEAR(rates[5], (field - 2.0) / 0.2, 1e-12);
    checkStaticJacobian(*model, inputs, model->getStates());
}
TEST(StaticWeccExciterTests, St6CombinedPidNonWindupLimitReleasesForInwardError)
{
    auto model = makeStaticExciter("st6b");
    configureSt6EquationCase(*model);
    model->set("vamax", 3.0);
    model->set("vamin", -3.0);
    const auto baseline = inputsForStaticExciter();
    initializeStatic(*model, baseline);
    auto states = model->getStates();
    states[2] = 4.0;
    model->setOffset(0, cDaeSolverMode);
    StateData data(0.1, states.data());
    auto inputs = baseline;
    inputs[exciterVsetInLocation] += 0.1;
    std::vector<double> rates(states.size());
    model->rootCheck(inputs, data, cDaeSolverMode, CheckLevel::FULL_CHECK);
    model->derivative(inputs, data, rates.data(), cDaeSolverMode);
    EXPECT_DOUBLE_EQ(rates[2], 0.0);
    inputs[exciterVsetInLocation] = 0.9;
    model->rootCheck(inputs, data, cDaeSolverMode, CheckLevel::FULL_CHECK);
    model->derivative(inputs, data, rates.data(), cDaeSolverMode);
    EXPECT_LT(rates[2], 0.0);
    checkStaticJacobian(*model, inputs, states);
}
TEST(StaticWeccExciterTests, St7PositiveFeedbackProducesTheIndependentIntegralResponse)
{
    for (const auto* name : {"st7b", "esst7b", "st7c"}) {
        SCOPED_TRACE(name);
        auto model = makeStaticExciter(name);
        configureSt7EquationCase(*model);
        const bool firing = std::string{name} != "st7b";
        if (firing) {
            model->set("ta", 0.2);
        }
        auto inputs = inputsForStaticExciter();
        initializeStatic(*model, inputs);
        inputs[exciterVsetInLocation] += 0.01;
        for (const double time : {0.2, 1.0}) {
            model->timestep(time, inputs, cLocalSolverMode);
            const double change = firing ?
                0.04 * ((time / 1.2) + ((1.0 - std::exp(-6.0 * time)) / 1.44)) :
                0.04 * (1.0 + time);
            EXPECT_NEAR(model->getOutput(), 2.0 + change, 2e-6);
        }
        checkStaticJacobian(*model, inputs, model->getStates());
    }
}
TEST(StaticWeccExciterTests, St7LeadLagPathsAndMovingFeedbackGatesHaveCorrectJacobians)
{
    for (const auto* name : {"st7b", "esst7b", "st7c"}) {
        SCOPED_TRACE(name);
        auto model = makeStaticExciter(name);
        model->set("tr", 0.1);
        model->set("tg", 0.2);
        model->set("tf", 0.4);
        model->set("tc", 0.3);
        model->set("tb", 0.5);
        model->set("kpa", 2.0);
        model->set("kia", 0.2);
        model->set("vmax", 5.0);
        model->set("vmin", -5.0);
        auto inputs = inputsForStaticExciter();
        initializeStatic(*model, inputs);
        auto states = model->getStates();
        states[2] += 0.1;
        states[3] -= 0.1;
        inputs[exciterVsetInLocation] += 0.02;
        checkStaticJacobian(*model, inputs, states);
        inputs[exciterVdInLocation] = 0.5;
        inputs[exciterVsetInLocation] = 10.0;
        checkStaticJacobian(*model, inputs, states);
        inputs[exciterVsetInLocation] = -10.0;
        checkStaticJacobian(*model, inputs, states);
    }
}
TEST(StaticWeccExciterTests, St7cExportsTheLimitedReferenceAndItsChainRuleDerivatives)
{
    auto model = makeStaticExciter("st7c");
    configureSt7EquationCase(*model);
    auto inputs = inputsForStaticExciter();
    initializeStatic(*model, inputs);
    model->set("vref", 2.5);
    inputs[exciterVuelInLocation] = 0.1;
    inputs[exciterVoelInLocation] = 0.2;
    inputs[exciterVoltageInLocation] = 0.4;
    inputs[exciterVssInLocation] = 0.05;
    auto feedback = model->getLimiterFeedback(ExciterFeedbackSignal::UEL_FEEDBACK,
                                              inputs,
                                              emptyStateData,
                                              cLocalSolverMode);
    EXPECT_NEAR(feedback.value, 2.4, 1e-12);
    EXPECT_TRUE(feedback.stateDerivatives.empty());
    EXPECT_DOUBLE_EQ(feedback.inputDerivatives[exciterVsetInLocation], 1.0);
    EXPECT_DOUBLE_EQ(feedback.inputDerivatives[exciterVuelInLocation], 1.0);
    EXPECT_DOUBLE_EQ(feedback.inputDerivatives[exciterVoelInLocation], -1.0);
    EXPECT_DOUBLE_EQ(feedback.inputDerivatives[exciterVoltageInLocation], 0.0);
    EXPECT_DOUBLE_EQ(feedback.inputDerivatives[exciterVssInLocation], 0.0);
    model->set("vmax", 2.0);
    feedback = model->getLimiterFeedback(ExciterFeedbackSignal::UEL_FEEDBACK,
                                         inputs,
                                         emptyStateData,
                                         cLocalSolverMode);
    EXPECT_DOUBLE_EQ(feedback.value, 2.0);
    for (double value : feedback.inputDerivatives) {
        EXPECT_DOUBLE_EQ(value, 0.0);
    }
    for (const auto* name : {"st6b", "esst6b", "st7b", "esst7b"}) {
        EXPECT_FALSE(
            makeStaticExciter(name)->providesLimiterFeedback(ExciterFeedbackSignal::UEL_FEEDBACK));
    }
}
TEST(StaticWeccExciterTests, HostTakeoverRootsRetainAndRearmAtEverySupportedLocation)
{
    for (const auto* name : {"st6b", "st7b", "esst7b", "st7c"}) {
        SCOPED_TRACE(name);
        for (const int position : {1, 2, 3}) {
            if (std::string{name} == "st6b" && position == 3) {
                continue;
            }
            auto model = makeStaticExciter(name);
            model->set("oel", position);
            if (std::string{name} != "st6b") {
                model->set("uel", position);
            }
            const auto baseline = inputsForStaticExciter();
            initializeStatic(*model, baseline);
            model->setRootOffset(0, cLocalSolverMode);
            std::array<double, 7> roots{};
            std::vector<int> mask(7, 0);
            for (const auto port : {exciterVuelInLocation, exciterVoelInLocation}) {
                auto inputs = baseline;
                inputs[port] = 0.01;
                const std::size_t root = port == exciterVuelInLocation ? 5U : 6U;
                model->rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
                const bool takeover =
                    std::string{name} == "st6b" ? port == exciterVuelInLocation : position >= 2;
                if (!takeover) {
                    EXPECT_DOUBLE_EQ(roots[root], 1.0);
                    EXPECT_EQ(model->rootCheck(
                                  inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK),
                              ChangeCode::NO_CHANGE);
                    continue;
                }
                EXPECT_LT(roots[root], 0.0);
                mask[root] = 1;
                model->rootTrigger(0.0, inputs, mask, cLocalSolverMode);
                model->rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
                EXPECT_GT(roots[root], 0.0);
                checkStaticJacobian(*model, inputs, model->getStates());
                model->rootTest(baseline, emptyStateData, roots.data(), cLocalSolverMode);
                EXPECT_LT(roots[root], 0.0);
                model->rootTrigger(0.0, baseline, mask, cLocalSolverMode);
                mask[root] = 0;
            }
        }
    }
}
TEST(StaticWeccExciterTests, SimultaneousAbsoluteTakeoversFollowEachDiagram)
{
    for (const std::string name : {"st7b", "esst7b", "st7c"}) {
        SCOPED_TRACE(name);
        for (const int position : {2, 3}) {
            auto model = makeStaticExciter(name);
            configureSt7EquationCase(*model);
            model->set("ta", 0.0);
            model->set("absolute_limiter_inputs", 1.0);
            model->set("oel", position);
            model->set("uel", position);
            auto inputs = inputsForStaticExciter();
            inputs[exciterVuelInLocation] = -10.0;
            inputs[exciterVoelInLocation] = 10.0;
            initializeStatic(*model, inputs);
            inputs[exciterVuelInLocation] = 1.5;
            inputs[exciterVoelInLocation] = 0.75;
            model->timestep(0.0, inputs, cLocalSolverMode);
            const double level = name == "st7c" ? 0.75 : 1.5;
            EXPECT_NEAR(model->getOutput(),
                        position == 2 ? 2.0 + (4.0 * (level - 1.0)) : level,
                        1e-12);
            checkStaticJacobian(*model, inputs, model->getStates());
        }
    }
}
TEST(StaticWeccExciterTests, AbsoluteTakeoverLevelsPreserveTheirPublishedGateLocations)
{
    for (const int position : {1, 2}) {
        auto model = makeStaticExciter("st6b");
        configureSt6EquationCase(*model);
        model->set("absolute_limiter_inputs", 1.0);
        model->set("oel", position);
        auto inputs = inputsForStaticExciter();
        initializeStatic(*model, inputs);
        inputs[exciterVsetInLocation] += 0.1;
        inputs[exciterVoelInLocation] = 0.2;
        std::vector<double> rates(model->getStates().size());
        model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_NEAR(rates[2], position == 1 ? 0.0 : -0.4, 1e-12);
    }
    for (const int position : {2, 3}) {
        auto model = makeStaticExciter("st7b");
        configureSt7EquationCase(*model);
        model->set("absolute_limiter_inputs", 1.0);
        model->set("oel", position);
        model->set("uel", position);
        auto inputs = inputsForStaticExciter();
        inputs[exciterVuelInLocation] = -100.0;
        inputs[exciterVoelInLocation] = 100.0;
        initializeStatic(*model, inputs);
        inputs[exciterVuelInLocation] = position == 2 ? 2.0 : 3.0;
        model->timestep(0.0, inputs, cLocalSolverMode);
        EXPECT_NEAR(model->getOutput(), position == 2 ? 6.0 : 3.0, 1e-12);
        checkStaticJacobian(*model, inputs, model->getStates());
    }
}
TEST(StaticWeccExciterTests, St7cFieldStateRetainsMovingLimitsAndReleasesForInwardDrive)
{
    auto model = makeStaticExciter("st7c");
    configureSt7EquationCase(*model);
    model->set("vrmax", 3.0);
    model->set("ta", 0.1);
    auto inputs = inputsForStaticExciter();
    initializeStatic(*model, inputs);
    inputs[exciterVsetInLocation] = 10.0;
    model->timestep(0.5, inputs, cLocalSolverMode);
    EXPECT_LE(model->getOutput(), 3.0);
    inputs[exciterVdInLocation] = 0.5;
    model->timestep(0.6, inputs, cLocalSolverMode);
    EXPECT_DOUBLE_EQ(model->getOutput(), 1.5);
    inputs[exciterVsetInLocation] = -10.0;
    model->timestep(0.7, inputs, cLocalSolverMode);
    EXPECT_LT(model->getOutput(), 1.5);
}

TEST(StaticWeccExciterTests, RejectsInvalidSelectorsUnrealizableBypassesAndInitialLimits)
{
    auto st6 = makeStaticExciter("st6b");
    EXPECT_THROW(st6->set("oel", 1.5), InvalidParameterValue);
    EXPECT_THROW(st6->set("vrmult", 2.0), InvalidParameterValue);
    st6->set("kda", 1.0);
    st6->set("tda", 0.0);
    EXPECT_THROW(st6->dynInitializeA(0.0, 0), InvalidParameterValue);
    auto st7 = makeStaticExciter("st7b");
    EXPECT_THROW(st7->set("ta", 0.1), InvalidParameterValue);
    EXPECT_THROW(st7->set("uel", 4.0), InvalidParameterValue);
    st7->set("tf", 0.0);
    EXPECT_THROW(st7->dynInitializeA(0.0, 0), InvalidParameterValue);
    st7->set("tg", 0.0);
    st7->set("tia", 0.0);
    EXPECT_THROW(st7->dynInitializeA(0.0, 0), InvalidParameterValue);
    for (const auto* name : {"st6b", "st7b", "esst7b", "st7c"}) {
        auto model = makeStaticExciter(name);
        model->set("vrmax", 1.0);
        model->dynInitializeA(0.0, 1U << STRICT_EXCITER_LIMITS);
        IOdata fieldSet;
        EXPECT_THROW(model->dynInitializeB(inputsForStaticExciter(), {2.0}, fieldSet),
                     InvalidParameterValue);
    }
}
