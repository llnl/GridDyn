/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ModelDescription.h"
#include "core/ObjectFactory.hpp"
#include "griddyn/exciters/ExciterESAC3A.h"
#include "griddyn/exciters/ExciterEXAC3.h"
#include "griddyn/exciters/ExciterEXST3.h"
#include "griddyn/exciters/ExciterIEEET4.h"
#include "griddyn/exciters/ExciterIEEET5.h"
#include "griddyn/exciters/ExciterIEEEX2.h"
#include "griddyn/exciters/ExciterIEEEX4.h"
#include "griddyn/exciters/ExciterIEET5A.h"
#include "griddyn/exciters/ExciterIEEX2A.h"
#include "griddyn/exciters/ExciterLegacyVariants.h"
#include "griddyn/exciters/ExciterST5B.h"
#include "utilities/MatrixDataSparse.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <gtest/gtest.h>
#include <memory>
#include <numbers>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using namespace griddyn;  // NOLINT
namespace {
IOdata machineInputs()
{
    IOdata inputs(exciterInputCount, 0.0);
    inputs[exciterVoltageInLocation] = inputs[exciterVsetInLocation] = 1.0;
    inputs[exciterOmegaInLocation] = 1.0;
    inputs[exciterIdInLocation] = 0.3;
    inputs[exciterIqInLocation] = 0.2;
    inputs[exciterVdInLocation] = 1.0;
    inputs[exciterXadIfdInLocation] = 1.1;
    return inputs;
}

std::unique_ptr<Exciter> makeExciter(const std::string& name)
{
    return std::unique_ptr<Exciter>(
        static_cast<Exciter*>(CoreObjectFactory::instance()->createObject("exciter", name)));
}

void initialize(Exciter& model, const IOdata& inputs)
{
    model.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    model.dynInitializeB(inputs, {2.0}, fieldSet);
    ASSERT_EQ(fieldSet.size(), 2U);
}

void checkJacobian(Exciter& model, const IOdata& inputs, std::vector<double> states)
{
    model.setOffset(0, cDaeSolverMode);
    const auto count = states.size();
    std::vector<double> rates(count, 0.0);
    IOlocs locations(exciterInputCount);
    for (index_t index = 0; index < exciterInputCount; ++index) {
        locations[index] = static_cast<index_t>(count) + index;
    }
    constexpr double step = 1e-6;
    constexpr double jacobianFactor = 1.3;
    StateData data(0.1, states.data(), rates.data());
    data.stateSize = static_cast<count_t>(count);
    data.cj = jacobianFactor;
    model.rootCheck(inputs, data, cDaeSolverMode, CheckLevel::FULL_CHECK);
    MatrixDataSparse<double> matrix;
    model.jacobianElements(inputs, data, matrix, locations, cDaeSolverMode);
    for (std::size_t column = 0; column < count + inputs.size(); ++column) {
        auto plusStates = states;
        auto minusStates = states;
        auto plusInputs = inputs;
        auto minusInputs = inputs;
        auto plusRates = rates;
        auto minusRates = rates;
        if (column < count) {
            plusStates[column] += step;
            minusStates[column] -= step;
            if (column > 0) {
                plusRates[column] += jacobianFactor * step;
                minusRates[column] -= jacobianFactor * step;
            }
        } else {
            plusInputs[column - count] += step;
            minusInputs[column - count] -= step;
        }
        std::vector<double> plusResidual(count);
        std::vector<double> minusResidual(count);
        StateData plus(0.1, plusStates.data(), plusRates.data());
        StateData minus(0.1, minusStates.data(), minusRates.data());
        plus.stateSize = minus.stateSize = static_cast<count_t>(count);
        model.residual(plusInputs, plus, plusResidual.data(), cDaeSolverMode);
        model.residual(minusInputs, minus, minusResidual.data(), cDaeSolverMode);
        for (std::size_t row = 0; row < count; ++row) {
            EXPECT_NEAR(matrix.at(static_cast<index_t>(row), static_cast<index_t>(column)),
                        (plusResidual[row] - minusResidual[row]) / (2.0 * step),
                        2e-5)
                << "row " << row << " column " << column;
        }
    }
}
}  // namespace

TEST(LegacyExciterTests, FactoriesCloneAndInitializeAllFiveModels)
{
    const auto inputs = machineInputs();
    for (const auto* name : {"ieeex2", "ieex2a", "exac3", "esac3a", "exst3"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        ASSERT_NE(model, nullptr);
        model->set("ka", 73.0);
        model->set("vrmax", 4.0);
        initialize(*model, inputs);
        EXPECT_NEAR(model->getOutput(), 2.0, 1e-10);
        const auto count = model->getStates().size();
        std::vector<double> residual(count);
        model->residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
        for (double value : residual) {
            EXPECT_NEAR(value, 0.0, 1e-9);
        }
        std::unique_ptr<CoreObject> cloned(model->clone());
        auto* exciter = dynamic_cast<Exciter*>(cloned.get());
        ASSERT_NE(exciter, nullptr);
        EXPECT_EQ(exciter->getModelDescription().name(), model->getModelDescription().name());
        EXPECT_DOUBLE_EQ(exciter->get("ka"), 73.0);
        initialize(*exciter, inputs);
        EXPECT_NEAR(exciter->getOutput(), 2.0, 1e-10);
    }
}

TEST(LegacyExciterTests, Ieet1aLimitsTheOutputAndWashesOutTheSaturatedFieldFeedback)
{
    exciters::ExciterIEET1A model;
    model.set("ka", 10.0);
    model.set("ta", 0.25);
    model.set("te", 0.5);
    model.set("kf", 0.2);
    model.set("tf", 0.4);
    model.set("e1", 1.0);
    model.set("efdmax", 2.0);
    model.set("se2", 0.5);
    const auto inputs = machineInputs();
    model.dynInitializeA(0.0, 0);
    IOdata fields;
    model.dynInitializeB(inputs, {1.5}, fields);
    ASSERT_EQ(model.getStates().size(), 4U);
    EXPECT_NEAR(model.getStates()[3], 1.75, 1e-12);
    EXPECT_NEAR(model.getOutput(), 1.5, 1e-12);

    // At VE=2.2 the field output clips at 2.0, while VFE is 2.2 + (2.2-1)^2.
    const std::vector<double> states{2.0, 2.2, 2.5, 3.0};
    const std::vector<double> derivatives(states.size(), 0.0);
    std::vector<double> result(states.size());
    model.setState(0.0, states.data(), derivatives.data(), cLocalSolverMode);
    model.residual(inputs, emptyStateData, result.data(), cLocalSolverMode);
    EXPECT_NEAR(result[0], 0.0, 1e-12);
    EXPECT_NEAR(result[1], -2.28, 1e-12);
    EXPECT_NEAR(result[2], -15.8, 1e-12);
    EXPECT_NEAR(result[3], 1.6, 1e-12);
    const auto rateFeedback = model.getLimiterFeedback(ExciterFeedbackSignal::STABILIZING,
                                                       inputs,
                                                       emptyStateData,
                                                       cLocalSolverMode);
    EXPECT_NEAR(rateFeedback.value, 0.32, 1e-12);
    checkJacobian(model, inputs, states);
}

TEST(LegacyExciterTests, Ieet1aAutomaticDcParametersPreserveTheImportedValues)
{
    exciters::ExciterIEET1A model;
    model.set("e1", 2.6);
    model.set("se1", 0.25);
    model.set("efdmax", 3.46);
    model.set("se2", 0.498);
    model.set("vrmax", 0.0);
    model.set("vrmin", -5.19);
    model.set("ta", 0.0);
    model.dynInitializeA(0.0, 1U << STRICT_EXCITER_LIMITS);
    auto inputs = machineInputs();
    IOdata fields;
    model.dynInitializeB(inputs, {2.0}, fields);
    EXPECT_DOUBLE_EQ(model.get("vrmax"), 0.0);
    EXPECT_DOUBLE_EQ(model.get("vrmin"), -5.19);
    std::array<double, 4> rates{};
    const double initialFeedback = model.getStates()[2];
    for (const double sign : {1.0, -1.0}) {
        inputs[exciterVsetInLocation] = 1.0 + sign;
        model.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_NEAR(initialFeedback + (0.75 * rates[1]), sign * 5.18308, 1e-12);
    }

    inputs = machineInputs();
    model.set("vrmax", 1.7);
    model.set("ke", 0.0);
    model.dynInitializeA(0.0, 1U << STRICT_EXCITER_LIMITS);
    model.dynInitializeB(inputs, {2.6}, fields);
    EXPECT_DOUBLE_EQ(model.get("ke"), 0.0);
    EXPECT_NEAR(model.getStates()[2], 0.17, 1e-12);
}

TEST(LegacyExciterTests, Exac1aUsesEfdForWashoutAndVfeForTheFieldLoop)
{
    auto model = makeExciter("exac1a");
    ASSERT_NE(model, nullptr);
    model->set("tr", 0.03);
    model->set("tb", 0.2);
    model->set("tc", 0.1);
    model->set("e1", 1.0);
    model->set("e2", 2.0);
    model->set("se2", 0.5);
    auto inputs = machineInputs();
    initialize(*model, inputs);
    ASSERT_EQ(model->getStates().size(), 6U);
    EXPECT_NEAR(model->getStates()[5], 2.0, 1e-12);
    auto states = model->getStates();
    states[3] = 2.2;
    states[4] = 1.6;
    states[5] = 1.3;
    inputs[exciterXadIfdInLocation] = 1.27;
    const std::vector<double> derivatives(states.size(), 0.0);
    std::vector<double> result(states.size());
    model->setState(0.0, states.data(), derivatives.data(), cLocalSolverMode);
    model->residual(inputs, emptyStateData, result.data(), cLocalSolverMode);
    constexpr double rectifierSlope = 577.0 / 1000.0;
    const double efd = 1.6 - (rectifierSlope * 0.2 * 1.27);
    // At VE=1.6 the saturation voltage is (VE-1)^2, with slope 2*(VE-1).
    const double vfe = 1.6 + 0.36 + (0.38 * 1.27);
    EXPECT_NEAR(result[0], efd - 2.0, 1e-12);
    EXPECT_NEAR(result[4], (2.2 - vfe) / 0.8, 1e-12);
    EXPECT_NEAR(result[5], efd - 1.3, 1e-12);
    const auto feedback = model->getLimiterFeedback(ExciterFeedbackSignal::STABILIZING,
                                                    inputs,
                                                    emptyStateData,
                                                    cLocalSolverMode);
    EXPECT_NEAR(feedback.inputDerivatives[exciterXadIfdInLocation],
                -0.03 * rectifierSlope * 0.2,
                1e-12);
    const auto fieldFeedback = model->getLimiterFeedback(ExciterFeedbackSignal::FIELD_CURRENT,
                                                         inputs,
                                                         emptyStateData,
                                                         cLocalSolverMode);
    EXPECT_NEAR(fieldFeedback.value, vfe, 1e-12);
    EXPECT_DOUBLE_EQ(fieldFeedback.inputDerivatives[exciterXadIfdInLocation], 0.38);
    ASSERT_EQ(fieldFeedback.stateDerivatives.size(), 1U);
    EXPECT_EQ(fieldFeedback.stateDerivatives[0].location, model->findIndex("ve", cLocalSolverMode));
    EXPECT_NEAR(fieldFeedback.stateDerivatives[0].value, 2.2, 1e-12);
    checkJacobian(*model, inputs, states);

    // A nearly collapsed field is still fully blocked when KC*IFD exceeds VE.
    states[0] = 0.0;
    states[4] = 1e-13;
    model->setState(0.1, states.data(), derivatives.data(), cLocalSolverMode);
    model->residual(inputs, emptyStateData, result.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(result[0], 0.0);
    inputs[exciterXadIfdInLocation] = 1e-13;
    model->residual(inputs, emptyStateData, result.data(), cLocalSolverMode);
    EXPECT_NEAR(result[0], 1e-13 * (1.0 - (rectifierSlope * 0.2)), 1e-27);
}

TEST(LegacyExciterTests, Bbsex1SupplementalSwitchAndTerminalVoltageLimits)
{
    for (const int connection : {0, 1}) {
        auto model = makeExciter("bbsex1");
        ASSERT_NE(model, nullptr);
        model->set("k", 10.0);
        model->set("tf", 0.0);
        model->set("t1", 2.0);
        model->set("t2", 1.0);
        model->set("t3", 0.0);
        model->set("t4", 0.0);
        model->set("efdmax", 1.25);
        model->set("switch", connection);
        auto inputs = machineInputs();
        model->dynInitializeA(0.0, 0);
        IOdata fields;
        model->dynInitializeB(inputs, {1.0}, fields);
        EXPECT_NEAR(model->getOutput(), 1.0, 1e-12);
        EXPECT_TRUE(model->providesLimiterFeedback(ExciterFeedbackSignal::STABILIZING));
        EXPECT_FALSE(model->providesLimiterFeedback(ExciterFeedbackSignal::FIELD_CURRENT));
        const auto stabilizing = model->getLimiterFeedback(ExciterFeedbackSignal::STABILIZING,
                                                           inputs,
                                                           emptyStateData,
                                                           cLocalSolverMode);
        EXPECT_DOUBLE_EQ(stabilizing.value, 0.0);
        EXPECT_TRUE(stabilizing.stateDerivatives.empty());
        const auto state = model->getStates();
        std::vector<double> result(state.size());
        inputs[exciterVssInLocation] = 0.05;
        inputs[exciterVdInLocation] = 0.8;
        model->residual(inputs, emptyStateData, result.data(), cLocalSolverMode);
        // The same PSS signal either increases the regulator input or subtracts from VR.
        EXPECT_NEAR(result[0], connection == 0 ? 0.0 : -0.05, 1e-12);
        EXPECT_NEAR(result[3], connection == 0 ? 0.25 : 0.0, 1e-12);
        checkJacobian(*model, inputs, state);
        // Saturating VR also limits what enters the regulator's feedback lag.
        model->set("vrmax", 1.5);
        model->dynInitializeA(0.0, 0);
        model->dynInitializeB(machineInputs(), {1.0}, fields);
        inputs[exciterVsetInLocation] = 1.5;
        model->residual(inputs, emptyStateData, result.data(), cLocalSolverMode);
        EXPECT_NEAR(result[3], 0.5, 1e-12);
    }
}

TEST(LegacyExciterTests, Type5AndCompoundFactoriesCloneInitializeAndExportFeedback)
{
    const auto inputs = machineInputs();
    for (const auto* name : {"ieeet5", "ieet5a", "ieeex3", "exst2", "exst2a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        ASSERT_NE(model, nullptr);
        model->set("te", 0.6);
        initialize(*model, inputs);
        EXPECT_NEAR(model->getOutput(), 2.0, 1e-12);
        std::vector<double> residual(model->getStates().size());
        model->residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
        for (double value : residual) {
            EXPECT_NEAR(value, 0.0, 1e-10);
        }
        EXPECT_TRUE(model->supportsLimiterSignal(ExciterLimiterSignal::UNDER));
        EXPECT_TRUE(model->supportsLimiterSignal(ExciterLimiterSignal::OVER));
        EXPECT_TRUE(model->providesLimiterFeedback(ExciterFeedbackSignal::STABILIZING));
        EXPECT_FALSE(model->providesLimiterFeedback(ExciterFeedbackSignal::UEL_FEEDBACK));
        EXPECT_NEAR(model
                        ->getLimiterFeedback(ExciterFeedbackSignal::STABILIZING,
                                             inputs,
                                             emptyStateData,
                                             cLocalSolverMode)
                        .value,
                    0.0,
                    1e-12);
        std::unique_ptr<CoreObject> copy(model->clone());
        auto* cloned = dynamic_cast<Exciter*>(copy.get());
        ASSERT_NE(cloned, nullptr);
        EXPECT_EQ(cloned->getModelDescription().name(), model->getModelDescription().name());
        EXPECT_DOUBLE_EQ(cloned->get("te"), 0.6);
        initialize(*cloned, inputs);
        checkJacobian(*model, inputs, model->getStates());
    }
}

TEST(LegacyExciterTests, Type5ContinuousTravelAndIeet5aLagHaveDistinctContactInputs)
{
    const auto baseline = machineInputs();
    for (const bool lag : {false, true}) {
        SCOPED_TRACE(lag);
        auto model = makeExciter(lag ? "ieet5a" : "ieeet5");
        model->set("ka", 4.0);
        model->set("trh", 2.0);
        model->set("vrmax", 5.0);
        model->set("vrmin", -1.0);
        initialize(*model, baseline);
        auto inputs = baseline;
        inputs[exciterVsetInLocation] += 0.02;
        std::vector<double> rates(model->getStates().size());
        model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_NEAR(rates[2], lag ? 0.04 : 0.01, 1e-12);
        EXPECT_NEAR(rates[1], 0.0, 1e-12);
        checkJacobian(*model, inputs, model->getStates());
        // A reference step crosses only IEEET5's fast threshold.
        inputs[exciterVsetInLocation] += 0.06;
        model->rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
        model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_NEAR(rates[1], lag ? 0.0 : 3.0, 1e-12);
        if (lag) {
            inputs = baseline;
            inputs[exciterVoltageInLocation] = 0.92;
            model->rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
            model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
            EXPECT_NEAR(rates[1], 3.0, 1e-12);
            inputs[exciterVoltageInLocation] = 1.08;
            model->rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
            model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
            EXPECT_NEAR(rates[1], -3.0, 1e-12);
        }
        checkJacobian(*model, inputs, model->getStates());
    }
}

TEST(LegacyExciterTests, Ieet5aZeroTrhIsAnIntegratorAndFieldLimitIsAfterTheInternalState)
{
    auto inputs = machineInputs();
    exciters::ExciterIEET5A model;
    model.set("ka", 4.0);
    model.set("trh", 0.0);
    model.set("vrmax", 10.0);
    model.set("efdmax", 3.0);
    initialize(model, inputs);
    inputs[exciterVsetInLocation] += 0.02;
    std::vector<double> rates(model.getStates().size());
    model.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
    EXPECT_NEAR(rates[2], 0.08, 1e-12);
    auto states = model.getStates();
    states[1] = 6.5;
    states[2] = 9.0;
    model.setOffset(0, cDaeSolverMode);
    StateData data(0.1, states.data());
    model.derivative(inputs, data, rates.data(), cDaeSolverMode);
    EXPECT_NEAR(rates[1], 2.5, 1e-12);
    std::vector<double> update(states.size());
    model.algebraicUpdate(inputs, data, update.data(), cDaeSolverMode, 1.0);
    EXPECT_DOUBLE_EQ(update[0], 3.0);
    checkJacobian(model, inputs, states);
}

TEST(LegacyExciterTests, Type5SaturationAndAutomaticInitializationPreserveImportedParameters)
{
    auto inputs = machineInputs();
    for (const auto* name : {"ieeet5", "ieet5a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("vrmax", 0.0);
        model->set("vrmin", 0.0);
        model->set("ke", 0.0);
        model->set("e1", 2.0);
        model->set("se1", 0.1);
        model->set("e2", 3.0);
        model->set("se2", 0.2);
        initialize(*model, inputs);
        EXPECT_DOUBLE_EQ(model->get("ke"), 0.0);
        EXPECT_DOUBLE_EQ(model->get("vrmax"), 0.0);
        EXPECT_NEAR(model->get("vrmax_effective"), 0.6, 1e-12);
        EXPECT_NEAR(model->get("ke_effective"), -0.07, 1e-12);
        EXPECT_NEAR(model->getStates()[2], 0.06, 1e-12);
        checkJacobian(*model, inputs, model->getStates());
    }
}

TEST(LegacyExciterTests, Type5FastContactRootsRearmAfterBothDirections)
{
    const auto baseline = machineInputs();
    for (const auto* name : {"ieeet5", "ieet5a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        initialize(*model, baseline);
        model->setRootOffset(0, cLocalSolverMode);
        std::array<double, 4> roots{};
        std::vector<int> mask(4, 0);
        std::vector<double> rates(model->getStates().size());
        for (const double shift : {0.1, -0.1, 0.1}) {
            auto inputs = baseline;
            inputs[exciterVoltageInLocation] -= shift;
            const std::size_t root = shift > 0.0 ? 2U : 3U;
            model->rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
            EXPECT_LT(roots[root], 0.0);
            mask[root] = 1;
            model->rootTrigger(0.0, inputs, mask, cLocalSolverMode);
            model->rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
            EXPECT_GT(roots[root], 0.0);
            model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
            EXPECT_GT(rates[1] * shift, 0.0);
            model->rootTest(baseline, emptyStateData, roots.data(), cLocalSolverMode);
            EXPECT_LT(roots[root], 0.0);
            model->rootTrigger(0.0, baseline, mask, cLocalSolverMode);
            model->derivative(baseline, emptyStateData, rates.data(), cLocalSolverMode);
            EXPECT_NEAR(rates[1], 0.0, 1e-12);
            mask[root] = 0;
        }
    }
}

TEST(LegacyExciterTests, Type5AndCompoundStrictInitializationPreservesRejectedLimits)
{
    for (const auto* name : {"ieeet5", "ieet5a", "ieeex3", "exst2", "exst2a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("vrmax", 0.1);
        if (std::string{name} == "ieeex3") {
            model->set("kp", 1.0);
            model->set("ki", 0.0);
        }
        model->dynInitializeA(0.0, 1U << STRICT_EXCITER_LIMITS);
        IOdata fieldSet;
        EXPECT_THROW(model->dynInitializeB(machineInputs(), {2.0}, fieldSet),
                     InvalidParameterValue);
        EXPECT_DOUBLE_EQ(model->get("vrmax"), 0.1);
    }
    for (const auto* name : {"ieet5a", "exst2", "exst2a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("efdmax", 1.0);
        model->dynInitializeA(0.0, 1U << STRICT_EXCITER_LIMITS);
        IOdata fieldSet;
        EXPECT_THROW(model->dynInitializeB(machineInputs(), {2.0}, fieldSet),
                     InvalidParameterValue);
        EXPECT_DOUBLE_EQ(model->get("efdmax"), 1.0);
    }
}

TEST(LegacyExciterTests, CompoundSourceCouplingsAndIeeex3SourceLimitMatchTheDiagrams)
{
    auto inputs = machineInputs();
    inputs[exciterIdInLocation] = inputs[exciterIqInLocation] = 0.0;
    inputs[exciterXadIfdInLocation] = 0.1;
    for (const auto* name : {"ieeex3", "exst2", "exst2a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("kp", 2.0);
        model->set("ki", 0.0);
        model->set("kf", 0.0);
        model->set("te", 0.5);
        if (std::string{name} == "ieeex3") {
            model->set("vbmax", 1.5);
        }
        initialize(*model, inputs);
        model->setOffset(0, cDaeSolverMode);
        auto states = model->getStates();
        states[1] = 1.2;
        states[3] = 0.4;
        StateData data(0.1, states.data());
        std::vector<double> rates(states.size());
        model->derivative(inputs, data, rates.data(), cDaeSolverMode);
        double expected = std::string{name} == "exst2" ? 2.4 : -0.8;
        if (std::string{name} == "ieeex3") {
            expected = 1.4;
        }
        EXPECT_NEAR(rates[1], expected, 1e-12);
        checkJacobian(*model, inputs, states);
        if (std::string{name} == "ieeex3") {
            // The source ceiling does not clip the regulator-plus-source sum.
            states[3] = 3.0;
            model->derivative(inputs, data, rates.data(), cDaeSolverMode);
            EXPECT_NEAR(rates[1], 6.6, 1e-12);
            model->set("vbmax", 10.0);
            const double source = std::sqrt(4.0 - (0.078 * 0.078));
            model->derivative(inputs, data, rates.data(), cDaeSolverMode);
            EXPECT_NEAR(rates[1], (3.0 + source - 1.2) / 0.5, 1e-12);
            checkJacobian(*model, inputs, states);
        }
    }
}

TEST(LegacyExciterTests, St2RectifierRegionsAndConstantSourceFallbackHaveCorrectJacobians)
{
    auto inputs = machineInputs();
    inputs[exciterIdInLocation] = inputs[exciterIqInLocation] = 0.0;
    for (const auto* name : {"exst2", "exst2a"}) {
        SCOPED_TRACE(name);
        inputs[exciterXadIfdInLocation] = 1.1;
        auto model = makeExciter(name);
        model->set("kp", 2.0);
        model->set("ki", 0.0);
        model->set("kf", 0.0);
        model->set("kc", 1.0);
        initialize(*model, inputs);
        model->setOffset(0, cDaeSolverMode);
        auto states = model->getStates();
        states[1] = 1.2;
        states[3] = 0.4;
        StateData data(0.1, states.data());
        std::vector<double> rates(states.size());
        for (const double normalized : {0.2, 0.5, 0.9, 1.2}) {
            SCOPED_TRACE(normalized);
            inputs[exciterXadIfdInLocation] = 2.0 * normalized;
            double factor = 0.0;
            if (normalized < 0.433) {
                factor = 1.0 - ((577.0 / 1000.0) * normalized);
            } else if (normalized < 0.75) {
                factor = std::sqrt(0.75 - (normalized * normalized));
            } else if (normalized < 1.0) {
                factor = (1732.0 / 1000.0) * (1.0 - normalized);
            }
            const double excitation =
                std::string{name} == "exst2" ? 0.4 + (2.0 * factor) : 0.4 * 2.0 * factor;
            model->derivative(inputs, data, rates.data(), cDaeSolverMode);
            EXPECT_NEAR(rates[1], excitation - 1.2, 1e-12);
            checkJacobian(*model, inputs, states);
        }
        model->set("kp", 0.0);
        model->derivative(inputs, data, rates.data(), cDaeSolverMode);
        EXPECT_NEAR(rates[1], std::string{name} == "exst2" ? 0.2 : -0.8, 1e-12);
        checkJacobian(*model, inputs, states);
    }
}

TEST(LegacyExciterTests, CompoundBypassesLeadLagAndWashoutFeedbackHaveCorrectJacobians)
{
    auto inputs = machineInputs();
    for (const auto* name : {"ieeex3", "exst2", "exst2a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("tr", 0.0);
        model->set("ta", 0.0);
        if (std::string{name} != "ieeex3") {
            model->set("tb", 0.4);
            model->set("tc", 0.1);
        }
        initialize(*model, inputs);
        auto states = model->getStates();
        states[4] -= 0.03;
        inputs[exciterVsetInLocation] += 0.005;
        checkJacobian(*model, inputs, states);
        model->setOffset(0, cDaeSolverMode);
        StateData data(0.1, states.data());
        const auto feedback = model->getLimiterFeedback(ExciterFeedbackSignal::STABILIZING,
                                                        inputs,
                                                        data,
                                                        cDaeSolverMode);
        EXPECT_NEAR(feedback.value, 0.003, 1e-12);
        ASSERT_EQ(feedback.stateDerivatives.size(), 2U);
        EXPECT_DOUBLE_EQ(feedback.stateDerivatives[0].value, 0.1);
        EXPECT_DOUBLE_EQ(feedback.stateDerivatives[1].value, -0.1);
    }
}

TEST(LegacyExciterTests, Type5AndCompoundExplicitStepsMatchIndependentAnalyticSolutions)
{
    const auto baseline = machineInputs();
    for (const auto* name : {"ieeet5", "ieet5a", "ieeex3", "exst2", "exst2a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("ka", 4.0);
        model->set("te", 1.0);
        if (std::string{name} == "ieeet5" || std::string{name} == "ieet5a") {
            model->set("trh", 2.0);
        } else {
            model->set("kp", 2.0);
            model->set("ki", 0.0);
            model->set("kf", 0.0);
            model->set("tr", 0.0);
            model->set("ta", 0.0);
        }
        initialize(*model, baseline);
        auto inputs = baseline;
        constexpr double shift = 0.01;
        inputs[exciterVsetInLocation] += shift;
        for (int step = 1; step <= 1000; ++step) {
            model->timestep(step * 0.001, inputs, cLocalSolverMode);
        }
        double expected = 2.0;
        if (std::string{name} == "ieeet5") {
            expected += shift / 2.0 * std::exp(-1.0);
        } else if (std::string{name} == "ieet5a") {
            expected += 4.0 * shift * (1.0 - (2.0 * std::exp(-0.5)) + std::exp(-1.0));
        } else {
            const double sourceMultiplier = std::string{name} == "exst2a" ? 2.0 : 1.0;
            expected += sourceMultiplier * 4.0 * shift * (1.0 - std::exp(-1.0));
        }
        EXPECT_NEAR(model->getOutput(), expected, 2e-8);
    }
}

TEST(LegacyExciterTests, CompoundParametersRejectOptionsFromOtherVariants)
{
    auto ieee = makeExciter("ieeex3");
    for (const auto* parameter : {"kc", "efdmax", "tb", "tc"}) {
        SCOPED_TRACE(parameter);
        EXPECT_THROW(ieee->set(parameter, 0.2), UnrecognizedParameter);
    }
    for (const auto* name : {"exst2", "exst2a"}) {
        auto model = makeExciter(name);
        EXPECT_THROW(model->set("vbmax", 3.0), UnrecognizedParameter);
    }
}

TEST(LegacyExciterTests, CompoundModelsRejectNegativeInitialField)
{
    for (const auto* name : {"ieeex3", "exst2", "exst2a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->dynInitializeA(0.0, 0);
        IOdata fieldSet;
        EXPECT_THROW(model->dynInitializeB(machineInputs(), {-0.1}, fieldSet),
                     InvalidParameterValue);
    }
}

TEST(LegacyExciterTests, Ieeex3FieldFloorRetainsAndReleasesInDaeAndExplicitModes)
{
    auto inputs = machineInputs();
    inputs[exciterXadIfdInLocation] = 0.0;
    auto model = makeExciter("ieeex3");
    model->set("kp", 1.0);
    model->set("ki", 0.0);
    model->set("kf", 0.0);
    model->set("tr", 0.0);
    model->set("ta", 0.0);
    model->set("ka", 4.0);
    model->set("te", 0.1);
    initialize(*model, inputs);
    inputs[exciterVsetInLocation] = 0.0;
    model->timestep(0.5, inputs, cLocalSolverMode);
    EXPECT_DOUBLE_EQ(model->getOutput(), 0.0);
    EXPECT_DOUBLE_EQ(model->getStates()[1], 0.0);

    model->setOffset(0, cDaeSolverMode);
    auto states = model->getStates();
    states[1] = 0.0;
    StateData data(0.5, states.data());
    std::vector<double> rates(states.size());
    model->rootCheck(inputs, data, cDaeSolverMode, CheckLevel::FULL_CHECK);
    model->derivative(inputs, data, rates.data(), cDaeSolverMode);
    EXPECT_DOUBLE_EQ(rates[1], 0.0);
    inputs[exciterVsetInLocation] = 2.0;
    model->rootCheck(inputs, data, cDaeSolverMode, CheckLevel::FULL_CHECK);
    model->derivative(inputs, data, rates.data(), cDaeSolverMode);
    EXPECT_GT(rates[1], 0.0);
    model->timestep(0.6, inputs, cLocalSolverMode);
    EXPECT_GT(model->getOutput(), 0.0);
}

TEST(LegacyExciterTests, CompoundHighGainBypassStepMatchesClosedLoopAnalyticResponse)
{
    for (const auto* name : {"ieeex3", "exst2", "exst2a"}) {
        SCOPED_TRACE(name);
        auto inputs = machineInputs();
        inputs[exciterXadIfdInLocation] = 0.0;
        auto model = makeExciter(name);
        model->set("ka", 1000.0);
        model->set("ta", 0.0);
        model->set("tr", 0.0);
        model->set("kf", 0.1);
        model->set("tf", 0.1);
        model->set("te", 1.0);
        model->set("ke", 1.0);
        model->set("kp", 2.0);
        model->set("ki", 0.0);
        initialize(*model, inputs);
        constexpr double shift = 0.001;
        const double sourceMultiplier = std::string{name} == "exst2a" ? 2.0 : 1.0;
        // The unclipped field/washout system has characteristic polynomial
        // lambda^2 + (KE + g*KA*KF/TF + 1/TF)*lambda + KE/TF.
        const double linear = 11.0 + (sourceMultiplier * 1000.0);
        const double discriminant = std::sqrt((linear * linear) - 40.0);
        const double slow = -20.0 / (linear + discriminant);
        const double fast = -(linear + discriminant) / 2.0;
        const double steady = sourceMultiplier * 1000.0 * shift;
        const double slowCoefficient = steady * (1.0 + fast) / (slow - fast);
        const double fastCoefficient = -steady - slowCoefficient;
        inputs[exciterVsetInLocation] += shift;
        for (const double time : {0.002, 0.1}) {
            model->timestep(time, inputs, cLocalSolverMode);
            const double expected = 2.0 + steady + (slowCoefficient * std::exp(slow * time)) +
                (fastCoefficient * std::exp(fast * time));
            EXPECT_NEAR(model->getOutput(), expected, 1e-6);
        }
    }
}

TEST(LegacyExciterTests, St2FieldAndRegulatorNonWindupLimitsReleaseForInwardDrive)
{
    const auto baseline = machineInputs();
    auto model = makeExciter("exst2a");
    model->set("efdmax", 3.0);
    model->set("vrmax", 4.0);
    model->set("vrmin", -1.0);
    initialize(*model, baseline);
    model->setOffset(0, cDaeSolverMode);
    auto states = model->getStates();
    states[1] = 3.0;
    states[3] = 4.0;
    StateData data(0.1, states.data());
    auto inputs = baseline;
    inputs[exciterVsetInLocation] += 1.0;
    std::vector<double> rates(states.size());
    model->rootCheck(inputs, data, cDaeSolverMode, CheckLevel::FULL_CHECK);
    model->derivative(inputs, data, rates.data(), cDaeSolverMode);
    EXPECT_DOUBLE_EQ(rates[1], 0.0);
    EXPECT_DOUBLE_EQ(rates[3], 0.0);
    states[3] = -0.5;
    inputs[exciterVsetInLocation] = 0.5;
    model->rootCheck(inputs, data, cDaeSolverMode, CheckLevel::FULL_CHECK);
    model->derivative(inputs, data, rates.data(), cDaeSolverMode);
    EXPECT_LT(rates[1], 0.0);
    EXPECT_LT(rates[3], 0.0);
}

TEST(LegacyExciterTests, RheostatAndSt5bFactoriesCloneAndInitialize)
{
    const auto inputs = machineInputs();
    for (const auto* name : {"ieeet4", "ieeex4", "exdc4", "st5b", "esst5b"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        ASSERT_NE(model, nullptr);
        initialize(*model, inputs);
        EXPECT_NEAR(model->getOutput(), 2.0, 1e-12);
        std::vector<double> residual(model->getStates().size(), 0.0);
        model->residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
        for (const double value : residual) {
            EXPECT_NEAR(value, 0.0, 1e-10);
        }
        std::unique_ptr<CoreObject> cloned(model->clone());
        auto* exciter = dynamic_cast<Exciter*>(cloned.get());
        ASSERT_NE(exciter, nullptr);
        EXPECT_EQ(exciter->getModelDescription().name(), model->getModelDescription().name());
        initialize(*exciter, inputs);
        EXPECT_NEAR(exciter->getOutput(), 2.0, 1e-12);
    }
}

TEST(LegacyExciterTests, RheostatDeadbandTravelAndFastContactsMatchPublishedEquations)
{
    const auto baseline = machineInputs();
    for (const auto* name : {"ieeet4", "ieeex4"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("vrmax", 5.0);
        model->set("vrmin", -1.0);
        if (std::string{name} == "ieeex4") {
            model->set("tr", 0.0);
        }
        initialize(*model, baseline);
        for (const double error : {0.01, 0.03, 0.08, -0.08}) {
            auto inputs = baseline;
            inputs[exciterVsetInLocation] += error;
            std::vector<double> rates(model->getStates().size(), 0.0);
            model->rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
            model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
            double travel = 6.0 * std::clamp(error, -0.05, 0.05);
            if (std::string{name} == "ieeet4") {
                travel = std::abs(error) < 0.02 ? 0.0 : std::copysign(0.05, error);
            }
            double fieldRate = 0.0;
            if (std::abs(error) >= 0.05) {
                fieldRate = error > 0.0 ? 3.0 : -3.0;
            }
            EXPECT_NEAR(rates[2], travel, 1e-12);
            EXPECT_NEAR(rates[1], fieldRate, 1e-12);
            checkJacobian(*model, inputs, model->getStates());
        }
    }
    exciters::ExciterIEEET4 continuous;
    continuous.set("kr", 0.0);
    initialize(continuous, baseline);
    auto inputs = baseline;
    inputs[exciterVsetInLocation] += 0.01;
    std::array<double, 4> rates{};
    continuous.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
    EXPECT_NEAR(rates[2], 0.01 / 20.0, 1e-12);
    checkJacobian(continuous, inputs, continuous.getStates());
}

TEST(LegacyExciterTests, RheostatAutomaticFieldResistanceAndCeilingUseTheOperatingPoint)
{
    const auto inputs = machineInputs();
    for (const auto* name : {"ieeet4", "ieeex4"}) {
        auto model = makeExciter(name);
        model->set("ke", 0.0);
        model->set("vrmax", 5.0);
        model->set("vrmin", -1.0);
        model->set("e1", 2.0);
        model->set("se1", 0.1);
        model->set("e2", 3.0);
        model->set("se2", 0.3);
        initialize(*model, inputs);
        EXPECT_NEAR(model->get("ke_effective"), 0.15, 1e-12);
        EXPECT_NEAR(model->getStates()[2], 0.5, 1e-12);
        model->set("vrmax", 0.0);
        initialize(*model, inputs);
        EXPECT_NEAR(model->get("vrmax_effective"), 0.9, 1e-12);
        EXPECT_NEAR(model->get("vrmin_effective"), -0.9, 1e-12);
        EXPECT_NEAR(model->get("ke_effective"), -0.055, 1e-12);
        EXPECT_NEAR(model->getStates()[2], 0.09, 1e-12);
    }
}

TEST(LegacyExciterTests, RheostatContactRootsEnterReleaseAndRearm)
{
    exciters::ExciterIEEET4 model;
    const auto baseline = machineInputs();
    initialize(model, baseline);
    model.setRootOffset(0, cLocalSolverMode);
    std::array<double, 7> roots{};
    for (const auto& [threshold, root] : {std::pair{0.05, 3U}, std::pair{0.02, 5U}}) {
        auto inputs = baseline;
        model.rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
        inputs[exciterVsetInLocation] += threshold + 2e-7;
        model.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_LT(roots[root], 0.0);
        std::vector<int> mask(7, 0);
        mask[root] = 1;
        model.rootTrigger(0.0, inputs, mask, cLocalSolverMode);
        model.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_GT(roots[root], 0.0);
        inputs[exciterVsetInLocation] = baseline[exciterVsetInLocation] + threshold - 2e-7;
        model.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_LT(roots[root], 0.0);
        model.rootTrigger(0.0, inputs, mask, cLocalSolverMode);
        model.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_GT(roots[root], 0.0);
    }
}

TEST(LegacyExciterTests, RheostatSpeedScalingFollowsTheVariantDefaultAndExplicitOverride)
{
    auto inputs = machineInputs();
    inputs[exciterOmegaInLocation] = 1.1;
    for (const auto* name : {"ieeet4", "ieeex4", "exdc4"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        const bool defaultScaling = std::string{name} == "exdc4";
        EXPECT_DOUBLE_EQ(model->get("spdmlt"), defaultScaling ? 1.0 : 0.0);
        for (const bool scaling : {defaultScaling, !defaultScaling}) {
            model->set("spdmlt", scaling ? 1.0 : 0.0);
            initialize(*model, inputs);
            EXPECT_NEAR(model->getStates()[1], scaling ? 2.0 / 1.1 : 2.0, 1e-12);
            auto states = model->getStates();
            states[1] = 2.0;
            std::vector<double> rates(states.size(), 0.0);
            model->setState(0.0, states.data(), rates.data(), cLocalSolverMode);
            model->timestep(0.0, inputs, cLocalSolverMode);
            EXPECT_NEAR(model->getOutput(), scaling ? 2.2 : 2.0, 1e-12);
            checkJacobian(*model, inputs, model->getStates());
        }
        EXPECT_THROW(model->set("spdmlt", 2.0), InvalidParameterValue);
    }
}

TEST(LegacyExciterTests, St5bAllThreeFilterPathsUseTheirOwnTimeConstants)
{
    exciters::ExciterST5B model;
    auto baseline = machineInputs();
    model.set("tr", 0.0);
    model.set("kr", 2.0);
    model.set("vrmax", 8.0);
    model.set("vrmin", -4.0);
    model.set("kc", 0.2);
    model.set("t1", 0.5);
    model.set("tc1", 0.1);
    model.set("tb1", 0.4);
    model.set("tc2", 0.2);
    model.set("tb2", 0.4);
    model.set("tuc1", 0.3);
    model.set("tub1", 0.4);
    model.set("tuc2", 0.1);
    model.set("tub2", 0.2);
    model.set("toc1", 0.05);
    model.set("tob1", 0.2);
    model.set("toc2", 0.15);
    model.set("tob2", 0.3);
    initialize(model, baseline);
    model.set("absolute_limiter_inputs", 1.0);
    auto states = model.getStates();
    for (std::size_t index = 2; index < 8; ++index) {
        states[index] = 0.3 + (0.1 * static_cast<double>(index));
    }
    model.setOffset(0, cDaeSolverMode);
    struct Branch {
        double mUnder;
        double mOver;
        double mFieldRate;
    };
    const std::array branches{Branch{.mUnder = -10.0, .mOver = 10.0, .mFieldRate = -1.865},
                              Branch{.mUnder = 1.5, .mOver = 2.0, .mFieldRate = -0.165},
                              // Hand-calculated rate, unrelated to inverse sqrt(pi).
                              // NOLINTNEXTLINE(modernize-use-std-numbers)
                              Branch{.mUnder = -10.0, .mOver = 1.0, .mFieldRate = -0.565}};
    for (const auto& branch : branches) {
        auto inputs = baseline;
        inputs[exciterVsetInLocation] += 0.09;
        inputs[exciterVssInLocation] = 0.05;
        inputs[exciterVuelInLocation] = branch.mUnder;
        inputs[exciterVoelInLocation] = branch.mOver;
        StateData data(0.1, states.data());
        data.stateSize = static_cast<count_t>(states.size());
        std::vector<double> rates(states.size(), 0.0);
        model.rootCheck(inputs, data, cDaeSolverMode, CheckLevel::FULL_CHECK);
        model.derivative(inputs, data, rates.data(), cDaeSolverMode);
        EXPECT_NEAR(rates[8], branch.mFieldRate, 1e-11);
        checkJacobian(model, inputs, states);
    }
}

TEST(LegacyExciterTests, RheostatTrajectoriesMatchClosedFormRampAndFastContactSolutions)
{
    for (const auto* name : {"ieeet4", "ieeex4"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("vrmax", 5.0);
        model->set("vrmin", -1.0);
        model->set("te", 0.5);
        if (std::string{name} == "ieeex4") {
            model->set("tr", 0.0);
        }
        auto inputs = machineInputs();
        initialize(*model, inputs);
        inputs[exciterVsetInLocation] += 0.03;
        const double slope = std::string{name} == "ieeet4" ? 0.05 : 0.18;
        // A ramp driving the KE=1, TE=.5 field loop has this exact response.
        for (int step = 1; step <= 1000; ++step) {
            const double time = 0.001 * step;
            model->timestep(time, inputs, cLocalSolverMode);
            const double expected = 2.0 + (slope * (time - (0.5 * (1.0 - std::exp(-2.0 * time)))));
            EXPECT_NEAR(model->getOutput(), expected, 2e-7);
        }
        const double atContact = model->getOutput();
        inputs[exciterVsetInLocation] += 0.05;
        // Fast contact bypasses rheostat travel and applies VRMAX directly.
        for (int step = 1; step <= 1000; ++step) {
            const double elapsed = 0.001 * step;
            model->timestep(1.0 + elapsed, inputs, cLocalSolverMode);
            EXPECT_NEAR(model->getOutput(),
                        5.0 + ((atContact - 5.0) * std::exp(-2.0 * elapsed)),
                        2e-6);
        }
    }
}

TEST(LegacyExciterTests, St5bStepResponseMatchesItsPublishedTransferFunction)
{
    exciters::ExciterST5B model;
    auto inputs = machineInputs();
    model.set("tr", 0.0);
    model.set("kc", 0.0);
    model.set("kr", 2.0);
    model.set("tc1", 0.05);
    model.set("tb1", 0.2);
    model.set("tc2", 0.3);
    model.set("tb2", 0.6);
    model.set("t1", 0.4);
    initialize(model, inputs);
    inputs[exciterVsetInLocation] += 0.05;
    // Partial fractions of (1+.05s)(1+.3s)/(s(1+.2s)(1+.6s)(1+.4s)).
    // Independent of the limited-feedback state realization in the model.
    for (int step = 1; step <= 1000; ++step) {
        const double time = 0.001 * step;
        model.timestep(time, inputs, cLocalSolverMode);
        const double response = 1.0 + (0.1875 * std::exp(-time / 0.2)) -
            (2.0625 * std::exp(-time / 0.6)) + (0.875 * std::exp(-time / 0.4));
        EXPECT_NEAR(model.getOutput(), 2.0 + (0.1 * response), 2e-7);
    }
}

TEST(LegacyExciterTests, St5bBypassesAndFieldLimitsUseActualTerminalVoltage)
{
    exciters::ExciterST5B model;
    auto inputs = machineInputs();
    for (const auto* parameter : {"tr",
                                  "t1",
                                  "tc1",
                                  "tb1",
                                  "tc2",
                                  "tb2",
                                  "tuc1",
                                  "tub1",
                                  "tuc2",
                                  "tub2",
                                  "toc1",
                                  "tob1",
                                  "toc2",
                                  "tob2"}) {
        model.set(parameter, 0.0);
    }
    model.set("kr", 2.0);
    model.set("vrmax", 3.0);
    model.set("vrmin", -1.0);
    model.set("kc", 0.1);
    initialize(model, inputs);
    inputs[exciterVsetInLocation] += 1.0;
    inputs[exciterVuelInLocation] = inputs[exciterVoelInLocation] = -0.01;
    model.timestep(0.0, inputs, cLocalSolverMode);
    EXPECT_NEAR(model.getOutput(), 2.89, 1e-12);
    checkJacobian(model, inputs, model.getStates());
    inputs[exciterVdInLocation] = 0.5;
    model.timestep(0.0, inputs, cLocalSolverMode);
    EXPECT_NEAR(model.getOutput(), 1.5, 1e-12);
    checkJacobian(model, inputs, model.getStates());
}

TEST(LegacyExciterTests, St5bLimiterActionsTakeOverWithTheOppositeGateInactive)
{
    exciters::ExciterST5B model;
    const auto baseline = machineInputs();
    model.set("tr", 0.0);
    model.set("tc1", 1.0);
    model.set("tb1", 1.0);
    model.set("kr", 2.0);
    model.set("t1", 0.5);
    initialize(model, baseline);
    model.setRootOffset(0, cLocalSolverMode);
    std::array<double, 10> roots{};
    std::vector<int> mask(10, 0);
    std::vector<double> rates(model.getStates().size(), 0.0);
    for (const auto& [port, action, expectedRate, root] :
         {std::tuple{exciterVuelInLocation, 0.2, 0.8, 8},
          std::tuple{exciterVoelInLocation, 0.3, -1.2, 9}}) {
        auto inputs = baseline;
        inputs[port] = action;
        model.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_LT(roots[root], 0.0);
        mask[root] = 1;
        model.rootTrigger(0.0, inputs, mask, cLocalSolverMode);
        model.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_GT(roots[root], 0.0);
        model.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_NEAR(rates[8], expectedRate, 1e-12);
        inputs[port == exciterVuelInLocation ? exciterVoelInLocation : exciterVuelInLocation] =
            -0.01;
        checkJacobian(model, inputs, model.getStates());
        model.rootTest(baseline, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_LT(roots[root], 0.0);
        model.rootTrigger(0.0, baseline, mask, cLocalSolverMode);
        model.derivative(baseline, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_NEAR(rates[8], 0.0, 1e-12);
        mask[root] = 0;
    }
}

TEST(LegacyExciterTests, St5bNeutralLimiterProbesPreserveTheSelectedFilterPath)
{
    exciters::ExciterST5B model;
    const auto inputs = machineInputs();
    initialize(model, inputs);
    auto states = model.getStates();
    // Different histories persist after release. Probing a zero limiter
    // must not switch histories before the corresponding root event.
    states[4] += 0.1;
    states[6] -= 0.1;
    checkJacobian(model, inputs, states);
}

TEST(LegacyExciterTests, St5bMovingFieldCeilingRetainsAndReleasesItsState)
{
    for (const bool explicitStep : {false, true}) {
        SCOPED_TRACE(explicitStep);
        exciters::ExciterST5B model;
        auto inputs = machineInputs();
        model.set("tr", 0.0);
        model.set("tc1", 1.0);
        model.set("tb1", 1.0);
        model.set("kr", 2.0);
        model.set("kc", 0.0);
        model.set("t1", 1.0);
        model.set("vrmax", 3.0);
        initialize(model, inputs);
        model.setRootOffset(0, cLocalSolverMode);
        inputs[exciterVsetInLocation] += 1.0;
        inputs[exciterVdInLocation] = 2.0 / 3.0;
        model.rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
        inputs[exciterVdInLocation] = 0.5;
        if (explicitStep) {
            model.timestep(0.01, inputs, cLocalSolverMode);
        } else {
            model.rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
        }
        EXPECT_NEAR(model.getStates()[8], 2.0, 1e-12);
        std::vector<double> rates(model.getStates().size(), 0.0);
        std::vector<double> output(rates.size(), 0.0);
        model.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_DOUBLE_EQ(rates[8], 0.0);
        model.algebraicUpdate(inputs, emptyStateData, output.data(), cLocalSolverMode, 1.0);
        EXPECT_NEAR(output[0], 1.5, 1e-12);
        inputs[exciterVsetInLocation] -= 1.5;
        if (explicitStep) {
            model.timestep(0.02, inputs, cLocalSolverMode);
            EXPECT_LT(model.getStates()[8], 1.5);
            EXPECT_GT(model.getStates()[8], 1.49);
        } else {
            std::array<double, 10> roots{};
            std::vector<int> mask(10, 0);
            mask[7] = 1;
            model.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
            EXPECT_LT(roots[7], 0.0);
            model.rootTrigger(0.0, inputs, mask, cLocalSolverMode);
            EXPECT_NEAR(model.getStates()[8], 1.5, 1e-12);
            model.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
            EXPECT_NEAR(rates[8], -0.5, 1e-12);
        }
    }
}

TEST(LegacyExciterTests, RheostatAndSt5bRejectInvalidParametersAndMissingMachineSignals)
{
    for (const auto* name : {"ieeet4", "ieeex4", "st5b"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set(std::string{name} == "st5b" ? "tb1" : "trh", 0.0);
        EXPECT_THROW(model->dynInitializeA(0.0, 0), InvalidParameterValue);
        model = makeExciter(name);
        model->dynInitializeA(0.0, 0);
        IOdata fieldSet;
        EXPECT_THROW(model->dynInitializeB(machineInputs(), {}, fieldSet), InvalidParameterValue);
    }
    exciters::ExciterST5B model;
    model.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    for (const auto port : {exciterXadIfdInLocation, exciterVdInLocation, exciterVqInLocation}) {
        auto inputs = machineInputs();
        inputs[port] = kNullVal;
        EXPECT_THROW(model.dynInitializeB(inputs, {2.0}, fieldSet), InvalidParameterValue);
    }
}

TEST(LegacyExciterTests, Type2DampingUsesRegulatorFilterAndType2AUsesSaturatedFieldLoop)
{
    exciters::ExciterIEEEX2 type2;
    exciters::ExciterIEEX2A type2a;
    const auto inputs = machineInputs();
    for (auto* model : {static_cast<Exciter*>(&type2), static_cast<Exciter*>(&type2a)}) {
        model->set("ka", 5.0);
        model->set("vrmax", 5.0);
        model->set("kf", 0.6);
        model->set("tf1", 0.2);
        model->set("e1", 1.0);
        model->set("se1", 0.1);
        model->set("e2", 2.0);
        model->set("se2", 0.4);
        initialize(*model, inputs);
        model->setOffset(0, cDaeSolverMode);
        auto states = model->getStates();
        states[1] = 2.1;
        StateData data(0.1, states.data());
        data.stateSize = static_cast<count_t>(states.size());
        const auto feedback = model->getLimiterFeedback(ExciterFeedbackSignal::STABILIZING,
                                                        inputs,
                                                        data,
                                                        cDaeSolverMode);
        if (model == &type2) {
            EXPECT_NEAR(feedback.value, 0.0, 1e-12);
            states[5] += 0.3;
            EXPECT_NEAR(model
                            ->getLimiterFeedback(
                                ExciterFeedbackSignal::STABILIZING, inputs, data, cDaeSolverMode)
                            .value,
                        0.9,
                        1e-12);
        } else {
            const double saturatedField = 2.1 * (1.0 + (0.1 * std::pow(4.0, 1.1)));
            EXPECT_NEAR(feedback.value, 3.0 * (saturatedField - 2.8), 1e-12);
        }
        checkJacobian(*model, inputs, states);
    }
}

TEST(LegacyExciterTests, Type2AStopsAtZeroAndType2PermitsNegativeFieldVoltage)
{
    auto inputs = machineInputs();
    inputs[exciterVsetInLocation] = -10.0;
    for (const auto* name : {"ieeex2", "ieex2a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("vrmin", -5.0);
        model->set("te", 0.1);
        initialize(*model, machineInputs());
        model->timestep(0.5, inputs, cLocalSolverMode);
        if (std::string{name} == "ieex2a") {
            EXPECT_GE(model->getOutput(), 0.0);
        } else {
            EXPECT_LT(model->getOutput(), 0.0);
        }
    }
}

TEST(LegacyExciterTests, Type2UsesLiteralZeroRegulatorLimitAndStrictInitialFieldChecks)
{
    const auto baseline = machineInputs();
    for (const auto* name : {"ieeex2", "ieex2a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("tr", 0.0);
        model->set("ta", 0.0);
        model->set("kf", 0.0);
        model->set("vrmax", 0.0);
        model->set("vrmin", -2.0);
        model->dynInitializeA(0.0, 0);
        IOdata fieldSet;
        ASSERT_NO_THROW(model->dynInitializeB(baseline, {0.0}, fieldSet));
        auto inputs = baseline;
        inputs[exciterVsetInLocation] += 0.1;
        model->timestep(0.1, inputs, cLocalSolverMode);
        EXPECT_DOUBLE_EQ(model->getOutput(), 0.0);
        EXPECT_DOUBLE_EQ(model->get("vrmax"), 0.0);

        model->dynInitializeA(0.0, 1U << STRICT_EXCITER_LIMITS);
        EXPECT_THROW(model->dynInitializeB(baseline, {1.0}, fieldSet), InvalidParameterValue);
        EXPECT_DOUBLE_EQ(model->get("vrmax"), 0.0);
    }
}

TEST(LegacyExciterTests, Type2RejectsOverflowedInitialSaturationWithoutChangingRegulatorLimit)
{
    const auto inputs = machineInputs();
    for (const auto* name : {"ieeex2", "ieex2a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("vrmax", 5.0);
        model->set("e1", 1e-6);
        model->set("e2", 2e-6);
        model->set("se1", 0.1);
        model->set("se2", 0.4);
        ASSERT_NO_THROW(model->dynInitializeA(0.0, 0));
        IOdata fieldSet;
        EXPECT_THROW(model->dynInitializeB(inputs, {2.0}, fieldSet), InvalidParameterValue);
        EXPECT_DOUBLE_EQ(model->get("vrmax"), 5.0);
        for (const double state : model->getStates()) {
            EXPECT_TRUE(std::isfinite(state));
        }
    }
}

TEST(LegacyExciterTests, Type2DirectDampingLoopIncludesLeadLagRatioAndRegulatorLimits)
{
    exciters::ExciterIEEEX2 model;
    const auto baseline = machineInputs();
    model.set("tr", 0.0);
    model.set("ka", 10.0);
    model.set("ta", 0.0);
    model.set("tb", 0.4);
    model.set("tc", 0.1);
    model.set("kf", 0.2);
    model.set("tf1", 0.5);
    model.set("tf2", 0.0);
    model.set("te", 0.5);
    model.set("vrmax", 3.0);
    model.set("vrmin", -1.0);
    initialize(model, baseline);
    model.setOffset(0, cDaeSolverMode);
    auto states = model.getStates();
    states[0] = states[1] = 1.5;
    states[3] = 0.15;
    states[6] = 0.8;
    struct Trial {
        double mReferenceShift;
        double mFeedback;
        double mFieldRate;
        double mLagRate;
        double mWashoutRate;
    };
    // The direct loop has denominator 1 + KA*(TC/TB)*KF/TF1 = 2.
    // Its interior regulator output is 1.275, with bounded cases at 3 and -1.
    const std::array trials{Trial{.mReferenceShift = 0.05,
                                  .mFeedback = 0.19,
                                  .mFieldRate = -0.45,
                                  .mLagRate = -0.225,
                                  .mWashoutRate = 0.95},
                            Trial{.mReferenceShift = 3.0,
                                  .mFeedback = 0.88,
                                  .mFieldRate = 3.0,
                                  .mLagRate = 5.425,
                                  .mWashoutRate = 4.4},
                            Trial{.mReferenceShift = -3.0,
                                  .mFeedback = -0.72,
                                  .mFieldRate = -5.0,
                                  .mLagRate = -5.575,
                                  .mWashoutRate = -3.6}};
    for (const auto& trial : trials) {
        SCOPED_TRACE(trial.mReferenceShift);
        auto inputs = baseline;
        inputs[exciterVsetInLocation] += trial.mReferenceShift;
        StateData data(0.1, states.data());
        data.stateSize = static_cast<count_t>(states.size());
        std::vector<double> rates(states.size(), 0.0);
        model.derivative(inputs, data, rates.data(), cDaeSolverMode);
        const auto feedback = model.getLimiterFeedback(ExciterFeedbackSignal::STABILIZING,
                                                       inputs,
                                                       data,
                                                       cDaeSolverMode);
        EXPECT_NEAR(feedback.value, trial.mFeedback, 1e-12);
        EXPECT_NEAR(rates[1], trial.mFieldRate, 1e-12);
        EXPECT_NEAR(rates[3], trial.mLagRate, 1e-12);
        EXPECT_DOUBLE_EQ(rates[4], 0.0);
        EXPECT_NEAR(rates[6], trial.mWashoutRate, 1e-12);
        checkJacobian(model, inputs, states);
    }
}

TEST(LegacyExciterTests, Ac3SelfExcitationMinimumGateAndAc3aTakeoverAreDistinct)
{
    const auto baseline = machineInputs();
    for (const auto* name : {"exac3", "esac3a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("kc", 0.0);
        model->set("kr", 2.0);
        model->set("vrmax", 3.0);
        model->set("ta", 0.0);
        if (std::string{name} == "exac3") {
            model->set("vlv", 3.0);
            model->set("klv", 0.001);
        }
        initialize(*model, baseline);
        EXPECT_NEAR(model->getStates()[4], 0.5, 1e-12);
        auto inputs = baseline;
        inputs[exciterVsetInLocation] -= 1.0;
        if (std::string{name} == "esac3a") {
            inputs[exciterVuelInLocation] = 0.02;
        }
        std::array<double, 6> rates{};
        model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_NEAR(rates[1], std::string{name} == "exac3" ? -1.8 : 2.0, 1e-10);
        checkJacobian(*model, inputs, model->getStates());
    }
}

TEST(LegacyExciterTests, ActiveFiltersNonlinearDampingRectifiersAndSpeedHaveAnalyticJacobians)
{
    auto inputs = machineInputs();
    inputs[exciterOmegaInLocation] = 1.01;
    for (const auto* name : {"ieeex2", "ieex2a", "exac3", "esac3a", "exst3"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("tr", 0.03);
        model->set("tb", 0.2);
        model->set("tc", 0.05);
        model->set("ta", 0.04);
        model->set("vrmax", 5.0);
        if (std::string{name} == "exac3" || std::string{name} == "esac3a") {
            model->set("kc", 0.2);
            model->set("kd", 0.3);
            model->set("kr", 1.5);
            model->set("kf", 0.25);
            model->set("kn", 0.5);
            model->set("efdn", 1.7);
            model->set("e1", 1.5);
            model->set("se1", 0.05);
            model->set("e2", 3.0);
            model->set("se2", 0.2);
            model->set("spdmlt", 1.0);
        } else if (std::string{name} == "exst3") {
            model->set("xl", 0.05);
            model->set("thetap", 20.0);
            model->set("ki", 0.3);
            model->set("kg", 0.7);
            model->set("spdmlt", 1.0);
        }
        initialize(*model, inputs);
        auto states = model->getStates();
        for (std::size_t index = 1; index < states.size(); ++index) {
            states[index] += 0.002 * static_cast<double>(index);
        }
        inputs[exciterVsetInLocation] += 0.005;
        checkJacobian(*model, inputs, states);
    }
}

TEST(LegacyExciterTests, ZeroTimeBypassesSolveTheDirectFeedbackLoops)
{
    const auto inputs = machineInputs();
    for (const auto* name : {"ieeex2", "ieex2a", "exac3", "esac3a", "exst3"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("tr", 0.0);
        model->set("tb", 0.0);
        model->set("tc", 0.0);
        model->set("ta", 0.0);
        model->set("vrmax", 5.0);
        if (std::string{name} == "ieeex2") {
            model->set("tf2", 0.0);
        }
        initialize(*model, inputs);
        EXPECT_NEAR(model->getOutput(), 2.0, 1e-10);
        checkJacobian(*model, inputs, model->getStates());
        model->timestep(0.05, inputs, cLocalSolverMode);
        EXPECT_NEAR(model->getOutput(), 2.0, 1e-8);
    }
}

TEST(LegacyExciterTests, Ac3aFieldCurrentCeilingIncludesItsInputDerivative)
{
    exciters::ExciterESAC3A model;
    auto inputs = machineInputs();
    model.set("vfemax", 4.0);
    model.set("vfemin", 0.2);
    model.set("kd", 0.5);
    model.set("vrmax", 5.0);
    initialize(model, inputs);
    auto states = model.getStates();
    states[1] = 10.0;
    model.setOffset(0, cDaeSolverMode);
    StateData data(0.1, states.data());
    data.stateSize = static_cast<count_t>(states.size());
    const auto feedback = model.getLimiterFeedback(ExciterFeedbackSignal::FIELD_CURRENT,
                                                   inputs,
                                                   data,
                                                   cDaeSolverMode);
    EXPECT_NEAR(feedback.value, 4.0, 1e-12);
    EXPECT_NEAR(feedback.inputDerivatives[exciterXadIfdInLocation], 0.0, 1e-12);
    checkJacobian(model, inputs, states);
}

TEST(LegacyExciterTests, FeedbackExportsMatchFiniteDifferences)
{
    const auto inputs = machineInputs();
    for (const auto* name : {"ieeex2", "ieex2a", "exac3", "esac3a", "exst3"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("vrmax", 4.0);
        initialize(*model, inputs);
        model->setOffset(0, cDaeSolverMode);
        const auto states = model->getStates();
        constexpr double step = 1e-6;
        for (auto signal :
             {ExciterFeedbackSignal::STABILIZING, ExciterFeedbackSignal::FIELD_CURRENT}) {
            if (!model->providesLimiterFeedback(signal)) {
                continue;
            }
            StateData data(0.1, states.data());
            data.stateSize = static_cast<count_t>(states.size());
            const auto feedback = model->getLimiterFeedback(signal, inputs, data, cDaeSolverMode);
            for (std::size_t column = 0; column < states.size() + inputs.size(); ++column) {
                auto plusStates = states;
                auto minusStates = states;
                auto plusInputs = inputs;
                auto minusInputs = inputs;
                double analytic = 0.0;
                if (column < states.size()) {
                    plusStates[column] += step;
                    minusStates[column] -= step;
                    for (const auto& derivative : feedback.stateDerivatives) {
                        if (std::cmp_equal(derivative.location, column)) {
                            analytic += derivative.value;
                        }
                    }
                } else {
                    plusInputs[column - states.size()] += step;
                    minusInputs[column - states.size()] -= step;
                    analytic = feedback.inputDerivatives[column - states.size()];
                }
                StateData plus(0.1, plusStates.data());
                StateData minus(0.1, minusStates.data());
                plus.stateSize = minus.stateSize = static_cast<count_t>(states.size());
                const double difference =
                    model->getLimiterFeedback(signal, plusInputs, plus, cDaeSolverMode).value -
                    model->getLimiterFeedback(signal, minusInputs, minus, cDaeSolverMode).value;
                EXPECT_NEAR(analytic, difference / (2.0 * step), 2e-6) << "column " << column;
            }
        }
    }
}

TEST(LegacyExciterTests, Ac3SaturationPreservesBothPointsInReversedVoltageOrder)
{
    const auto inputs = machineInputs();
    for (const auto* name : {"exac3", "esac3a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("vrmax", 5.0);
        model->set("kc", 0.0);
        model->set("e1", 5.447);
        model->set("se1", 0.0964);
        model->set("e2", 4.085);
        model->set("se2", 0.114);
        initialize(*model, inputs);
        model->setOffset(0, cDaeSolverMode);
        auto states = model->getStates();
        StateData data(0.1, states.data());
        data.stateSize = static_cast<count_t>(states.size());
        for (const auto& [voltage, factor] : {std::pair{5.447, 0.0964}, std::pair{4.085, 0.114}}) {
            states[1] = voltage;
            const auto feedback = model->getLimiterFeedback(ExciterFeedbackSignal::FIELD_CURRENT,
                                                            inputs,
                                                            data,
                                                            cDaeSolverMode);
            EXPECT_NEAR(feedback.value, voltage * (1.0 + factor), 1e-11);
        }
        EXPECT_DOUBLE_EQ(model->get("e1"), 5.447);
        EXPECT_DOUBLE_EQ(model->get("se1"), 0.0964);
    }
}

TEST(LegacyExciterTests, RegulatorRootsClampAndReleaseBothLimits)
{
    const auto baseline = machineInputs();
    for (const auto* name : {"ieeex2", "ieex2a", "exac3", "esac3a", "exst3"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("tr", 0.0);
        model->set("tb", 0.0);
        model->set("tc", 0.0);
        model->set("ta", 0.1);
        model->set("vrmax", 3.0);
        model->set("vrmin", -3.0);
        if (std::string{name} == "exst3") {
            model->set("kj", 1.0);
            model->set("kg", 0.0);
            model->set("vimax", 2.0);
            model->set("vimin", -2.0);
        }
        initialize(*model, baseline);
        model->setRootOffset(0, cLocalSolverMode);
        const std::size_t regulator = std::string{name} == "exst3" ? 3 : 4;
        std::vector<double> roots(model->rootSize(cLocalSolverMode), 0.0);
        std::vector<int> mask(roots.size(), 0);
        mask[regulator - 1] = 1;
        for (const double direction : {1.0, -1.0}) {
            auto inputs = baseline;
            inputs[exciterVsetInLocation] += direction;
            if (std::string{name} == "esac3a") {
                inputs[exciterVuelInLocation] = direction;
            }
            auto states = model->getStates();
            std::vector<double> rates(states.size(), 0.0);
            states[regulator] = direction * (3.0 + 1e-6);
            model->setState(0.0, states.data(), rates.data(), cLocalSolverMode);
            model->rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
            EXPECT_LT(roots[regulator - 1], 0.0);
            model->rootTrigger(0.0, inputs, mask, cLocalSolverMode);
            EXPECT_DOUBLE_EQ(model->getStates()[regulator], direction * 3.0);
            model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
            EXPECT_DOUBLE_EQ(rates[regulator], 0.0);
            model->rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
            EXPECT_GT(roots[regulator - 1], 0.0);
            model->rootTest(baseline, emptyStateData, roots.data(), cLocalSolverMode);
            EXPECT_LT(roots[regulator - 1], 0.0);
            model->rootTrigger(0.0, baseline, mask, cLocalSolverMode);
            model->derivative(baseline, emptyStateData, rates.data(), cLocalSolverMode);
            EXPECT_LT(direction * rates[regulator], 0.0);
        }
    }
}

TEST(LegacyExciterTests, InitializationValidatesSignalsWithoutRejectingFiniteSolverProbes)
{
    auto inputs = machineInputs();
    for (const auto* name : {"ieeex2", "ieex2a", "exac3", "esac3a", "exst3"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        initialize(*model, inputs);
        auto trialInputs = inputs;
        trialInputs[exciterVoltageInLocation] = -1e40;
        std::vector<double> rates(model->getStates().size(), 0.0);
        EXPECT_NO_THROW(
            model->derivative(trialInputs, emptyStateData, rates.data(), cLocalSolverMode));
        for (const double rate : rates) {
            EXPECT_TRUE(std::isfinite(rate));
        }
    }
    inputs[exciterXadIfdInLocation] = kNullVal;
    for (const auto* name : {"exac3", "esac3a", "exst3"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->dynInitializeA(0.0, 0);
        IOdata fieldSet;
        EXPECT_THROW(model->dynInitializeB(inputs, {2.0}, fieldSet), InvalidParameterValue);
    }
}

TEST(LegacyExciterTests, Ac3aRejectsAnInitialFieldFloorAboveItsCurrentCeiling)
{
    exciters::ExciterESAC3A model;
    auto inputs = machineInputs();
    model.set("vfemax", 3.0);
    model.set("vfemin", 2.0);
    model.set("ke", 1.0);
    model.set("kd", 1.0);
    model.set("kc", 0.0);
    model.set("kr", 1.0);
    model.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    for (const double current : {1.0, 2.0}) {
        inputs[exciterXadIfdInLocation] = current;
        EXPECT_THROW(model.dynInitializeB(inputs, {2.0}, fieldSet), InvalidParameterValue);
    }
}

TEST(LegacyExciterTests, Ac3aValidatesFieldVoltageAndCurrentLimitsInTheirOwnUnits)
{
    exciters::ExciterESAC3A model;
    const auto inputs = machineInputs();
    model.set("vfemax", 1.0);
    model.set("vfemin", 2.0);
    model.set("ke", 0.1);
    model.set("kd", 0.0);
    model.set("kc", 0.0);
    model.set("kr", 1.0);
    ASSERT_NO_THROW(initialize(model, inputs));
    EXPECT_NEAR(model.getOutput(), 2.0, 1e-12);
    std::vector<double> residual(model.getStates().size(), 0.0);
    model.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (const double value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-10);
    }
}

TEST(LegacyExciterTests, St3DirectFeedbackMatchesEachPublishedLimitBranch)
{
    struct LimitCase {
        const char* mName;
        double mFeedbackMaximum;
        double mFieldMaximum;
        double mRegulatorMaximum;
        double mRegulatorMinimum;
        double mError;
        double mFieldBeforeSpeed;
    };
    const std::array cases{LimitCase{.mName = "unlimited",
                                     .mFeedbackMaximum = 100.0,
                                     .mFieldMaximum = 100.0,
                                     .mRegulatorMaximum = 100.0,
                                     .mRegulatorMinimum = -100.0,
                                     .mError = 3.0,
                                     .mFieldBeforeSpeed = 2.0},
                           LimitCase{.mName = "feedback ceiling",
                                     .mFeedbackMaximum = 0.5,
                                     .mFieldMaximum = 100.0,
                                     .mRegulatorMaximum = 100.0,
                                     .mRegulatorMinimum = -100.0,
                                     .mError = 3.0,
                                     .mFieldBeforeSpeed = 5.0},
                           LimitCase{.mName = "field ceiling",
                                     .mFeedbackMaximum = 100.0,
                                     .mFieldMaximum = 1.5,
                                     .mRegulatorMaximum = 100.0,
                                     .mRegulatorMinimum = -100.0,
                                     .mError = 3.0,
                                     .mFieldBeforeSpeed = 1.5},
                           LimitCase{.mName = "both ceilings",
                                     .mFeedbackMaximum = 0.5,
                                     .mFieldMaximum = 1.5,
                                     .mRegulatorMaximum = 100.0,
                                     .mRegulatorMinimum = -100.0,
                                     .mError = 3.0,
                                     .mFieldBeforeSpeed = 1.5},
                           LimitCase{.mName = "regulator upper",
                                     .mFeedbackMaximum = 100.0,
                                     .mFieldMaximum = 100.0,
                                     .mRegulatorMaximum = 1.2,
                                     .mRegulatorMinimum = -100.0,
                                     .mError = 3.0,
                                     .mFieldBeforeSpeed = 1.2},
                           LimitCase{.mName = "regulator lower",
                                     .mFeedbackMaximum = 100.0,
                                     .mFieldMaximum = 100.0,
                                     .mRegulatorMaximum = 100.0,
                                     .mRegulatorMinimum = -0.5,
                                     .mError = -3.0,
                                     .mFieldBeforeSpeed = -0.5}};
    for (const auto& parameters : cases) {
        SCOPED_TRACE(parameters.mName);
        exciters::ExciterEXST3 model;
        auto inputs = machineInputs();
        inputs[exciterOmegaInLocation] = 1.1;
        model.set("tr", 0.0);
        model.set("tb", 0.0);
        model.set("tc", 0.0);
        model.set("ta", 0.0);
        model.set("ka", 2.0);
        model.set("kj", 1.0);
        model.set("kg", 1.0);
        model.set("kp", 1.0);
        model.set("ki", 0.0);
        model.set("kc", 0.0);
        model.set("vimax", 10.0);
        model.set("vimin", -10.0);
        model.set("vgmax", parameters.mFeedbackMaximum);
        model.set("efdmax", parameters.mFieldMaximum);
        model.set("vrmax", parameters.mRegulatorMaximum);
        model.set("vrmin", parameters.mRegulatorMinimum);
        model.set("spdmlt", 1.0);
        model.dynInitializeA(0.0, 0);
        IOdata fieldSet;
        model.dynInitializeB(inputs, {1.1}, fieldSet);
        const double initialError = 0.5 + std::min(1.0, parameters.mFeedbackMaximum);
        inputs[exciterVsetInLocation] += parameters.mError - initialError;
        model.timestep(0.0, inputs, cLocalSolverMode);
        EXPECT_NEAR(model.getOutput(), 1.1 * parameters.mFieldBeforeSpeed, 1e-12);
        checkJacobian(model, inputs, model.getStates());
    }
}

TEST(LegacyExciterTests, St3CompoundSourceMatchesItsComplexPhasorEquation)
{
    exciters::ExciterEXST3 model;
    auto inputs = machineInputs();
    model.set("tr", 0.0);
    model.set("tb", 0.0);
    model.set("tc", 0.0);
    model.set("ta", 0.0);
    model.set("ka", 1.0);
    model.set("kj", 1.0);
    model.set("kg", 0.0);
    model.set("kp", 2.0);
    model.set("ki", 0.3);
    model.set("kc", 0.0);
    model.set("xl", 0.1);
    model.set("thetap", 30.0);
    model.set("vimax", 10.0);
    model.set("vimin", -10.0);
    const auto potential = std::polar(2.0, std::numbers::pi_v<double> / 6.0);
    const std::complex<double> voltage{-inputs[exciterVdInLocation], inputs[exciterVqInLocation]};
    const std::complex<double> current{-inputs[exciterIdInLocation], inputs[exciterIqInLocation]};
    const double source = std::abs(
        potential * voltage + std::complex<double>{0.0, 1.0} * (0.3 + 0.1 * potential) * current);
    initialize(model, inputs);
    inputs[exciterVsetInLocation] += 1.0 - model.getStates()[3];
    model.timestep(0.0, inputs, cLocalSolverMode);
    EXPECT_NEAR(model.getOutput(), source, 1e-12);
    checkJacobian(model, inputs, model.getStates());
}

TEST(LegacyExciterTests, Ac3DampingAndGatePlacementMatchPublishedBlockEquations)
{
    const auto baseline = machineInputs();
    for (const auto* name : {"exac3", "esac3a"}) {
        SCOPED_TRACE(name);
        auto model = makeExciter(name);
        model->set("tr", 0.0);
        model->set("tb", 0.2);
        model->set("tc", 0.05);
        model->set("ta", 0.1);
        model->set("ka", 50.0);
        model->set("vrmax", 5.0);
        model->set("vrmin", -5.0);
        model->set("kc", 0.0);
        model->set("kd", 0.0);
        model->set("ke", 1.0);
        model->set("kr", 1.0);
        model->set("kf", 1.0);
        model->set("kn", 2.0);
        model->set("efdn", 1.0);
        model->set("tf", 1.0);
        if (std::string{name} == "exac3") {
            model->set("klv", 0.0);
        }
        initialize(*model, baseline);
        auto states = model->getStates();
        states[1] = 2.0;
        states[3] = 0.2;
        states[4] = 0.5;
        states[5] = 2.0;
        std::vector<double> rates(states.size(), 0.0);
        model->setState(0.0, states.data(), rates.data(), cLocalSolverMode);
        auto inputs = baseline;
        inputs[exciterVsetInLocation] += 0.28;
        if (std::string{name} == "esac3a") {
            inputs[exciterVuelInLocation] = 0.25;
        }
        model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        // h(2)=1*1+2*(2-1)=3 and VF=(3-2)/1=1. EXAC3 feeds
        // error-VF through the lead-lag, then selects its minimum gate.
        // ESAC3A selects max(lead-lag, VUEL), then subtracts VF.
        EXPECT_NEAR(rates[1], -1.0, 1e-12);
        EXPECT_NEAR(rates[5], 1.0, 1e-12);
        if (std::string{name} == "exac3") {
            EXPECT_NEAR(rates[3], -4.5, 1e-12);
            EXPECT_NEAR(rates[4], -5.0, 1e-12);
        } else {
            EXPECT_NEAR(rates[3], 0.5, 1e-12);
            EXPECT_NEAR(rates[4], -380.0, 1e-10);
        }
        EXPECT_NEAR(model
                        ->getLimiterFeedback(ExciterFeedbackSignal::STABILIZING,
                                             inputs,
                                             emptyStateData,
                                             cLocalSolverMode)
                        .value,
                    1.0,
                    1e-12);
    }
}

TEST(LegacyExciterTests, Ac3aMovingCeilingRetainsAndReleasesTheLimitedIntegrator)
{
    for (const auto* method : {"root callbacks", "root checks", "explicit stepping"}) {
        SCOPED_TRACE(method);
        const bool explicitStep = std::string{method} == "explicit stepping";
        const bool rootCallback = std::string{method} == "root callbacks";
        auto model = makeExciter("esac3a");
        model->set("tr", 0.0);
        model->set("tb", 0.0);
        model->set("tc", 0.0);
        model->set("ta", 0.0);
        model->set("ka", 1.0);
        model->set("vrmax", 5.0);
        model->set("vrmin", -5.0);
        model->set("te", 1.0);
        model->set("kc", 0.0);
        model->set("kd", 1.0);
        model->set("ke", 1.0);
        model->set("kr", 1.0);
        model->set("kf", 0.0);
        model->set("kn", 0.0);
        model->set("tf", 0.0);
        model->set("vfemax", 3.0);
        model->set("vfemin", 0.0);
        auto inputs = machineInputs();
        inputs[exciterXadIfdInLocation] = 0.5;
        initialize(*model, inputs);
        model->setRootOffset(0, cLocalSolverMode);
        std::vector<double> rates(model->getStates().size(), 0.0);
        std::vector<double> update(rates.size(), 0.0);
        std::vector<double> roots(model->rootSize(cLocalSolverMode), 0.0);
        std::vector<int> mask(roots.size(), 0);
        mask[0] = 1;

        // With zero saturation, the ceiling is VEmax=3-Ifd. Enter at VE=2.
        inputs[exciterXadIfdInLocation] = 1.0;
        inputs[exciterVuelInLocation] = 4.0;
        if (explicitStep) {
            model->timestep(0.0, inputs, cLocalSolverMode);
        } else {
            EXPECT_EQ(
                model->rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK),
                ChangeCode::JACOBIAN_CHANGE);
        }
        model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_NEAR(model->getStates()[1], 2.0, 1e-12);
        EXPECT_DOUBLE_EQ(rates[1], 0.0);

        // OpenIPSL IntegratorLimVar holds its internal state while an outward
        // drive is limited, and its output follows a tighter variable bound.
        inputs[exciterXadIfdInLocation] = 2.0;
        if (explicitStep) {
            model->timestep(0.01, inputs, cLocalSolverMode);
        } else {
            EXPECT_EQ(
                model->rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK),
                ChangeCode::NO_CHANGE);
        }
        model->rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_GT(roots[0], 0.0);
        model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_NEAR(model->getStates()[1], 2.0, 1e-12);
        EXPECT_DOUBLE_EQ(rates[1], 0.0);
        model->algebraicUpdate(inputs, emptyStateData, update.data(), cLocalSolverMode, 1.0);
        EXPECT_NEAR(update[0], 1.0, 1e-12);

        // Relaxing the bound beyond the retained state releases the integrator
        // even though the field drive still points upward.
        inputs[exciterXadIfdInLocation] = 0.0;
        model->rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_LT(roots[0], 0.0);
        if (explicitStep) {
            model->timestep(0.02, inputs, cLocalSolverMode);
            EXPECT_GT(model->getStates()[1], 2.0);
            EXPECT_LT(model->getStates()[1], 3.0);
        } else {
            if (rootCallback) {
                model->rootTrigger(0.0, inputs, mask, cLocalSolverMode);
            } else {
                EXPECT_EQ(model->rootCheck(
                              inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK),
                          ChangeCode::JACOBIAN_CHANGE);
            }
            EXPECT_NEAR(model->getStates()[1], 2.0, 1e-12);
            model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
            EXPECT_NEAR(rates[1], 6.0, 1e-12);
        }

        const double retainedVoltage = model->getStates()[1];
        inputs[exciterXadIfdInLocation] = 2.0;
        if (explicitStep) {
            model->timestep(0.03, inputs, cLocalSolverMode);
        } else {
            EXPECT_EQ(
                model->rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK),
                ChangeCode::JACOBIAN_CHANGE);
        }
        EXPECT_DOUBLE_EQ(model->getStates()[1], retainedVoltage);

        // An inward drive reinitializes the retained state to the current
        // bound before integration resumes, as IntegratorLimVar specifies.
        inputs[exciterVuelInLocation] = 0.0;
        model->rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_LT(roots[0], 0.0);
        if (explicitStep) {
            model->timestep(0.04, inputs, cLocalSolverMode);
            EXPECT_LT(model->getStates()[1], 1.0);
            EXPECT_GT(model->getStates()[1], 0.97);
        } else {
            if (rootCallback) {
                model->rootTrigger(0.0, inputs, mask, cLocalSolverMode);
            } else {
                EXPECT_EQ(model->rootCheck(
                              inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK),
                          ChangeCode::JACOBIAN_CHANGE);
            }
            EXPECT_NEAR(model->getStates()[1], 1.0, 1e-12);
            model->derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
            EXPECT_NEAR(rates[1], -1.75, 1e-12);
        }
    }
}
