/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ModelDescription.h"
#include "core/ObjectFactory.hpp"
#include "griddyn/Generator.h"
#include "griddyn/GridBus.h"
#include "griddyn/generators/DynamicGenerator.h"
#include "griddyn/genmodels/GenModel6.h"
#include "griddyn/governors/GovernorGPWSCC.h"
#include "griddyn/governors/GovernorGast.h"
#include "griddyn/governors/GovernorGast2A.h"
#include "griddyn/governors/GovernorGgov1.h"
#include "griddyn/governors/GovernorHydro.h"
#include "griddyn/governors/GovernorHygov.h"
#include "griddyn/governors/GovernorHygov4.h"
#include "griddyn/governors/GovernorHygovDB.h"
#include "griddyn/governors/GovernorIeeeG1.h"
#include "griddyn/governors/GovernorIeeeG2.h"
#include "griddyn/governors/GovernorIeeeG3.h"
#include "griddyn/governors/GovernorIeeeSimple.h"
#include "griddyn/governors/GovernorReheat.h"
#include "griddyn/governors/GovernorSteamNR.h"
#include "griddyn/governors/GovernorSteamTCSR.h"
#include "griddyn/governors/GovernorTG2.h"
#include "griddyn/governors/GovernorTgov1.h"
#include "griddyn/governors/GovernorTgov1Variants.h"
#include "griddyn/governors/GovernorTgov3.h"
#include "griddyn/governors/GovernorWehgov.h"
#include "griddyn/governors/GovernorWpidHy.h"
#include "griddyn/governors/GovernorWsieg1.h"
#include "griddyn/simulation/Diagnostics.h"
#include "utilities/MatrixDataSparse.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <print>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
// test case for CoreObject object

#define GOVERNOR_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/governor_tests/"

using namespace griddyn;

class GovernorTests: public GridDynSimulationTestFixture, public ::testing::Test {};

TEST(GovernorModelTests, DeadbandsInHertzUseTheConfiguredFrequencyBase)
{
    Governor governor;
    governor.set("basefrequency", 50.0, units::Hz);
    governor.set("deadband", 0.05, units::Hz);
    EXPECT_NEAR(governor.get("deadbandhigh"), 0.001, 1e-12);
    EXPECT_NEAR(governor.get("deadbandlow"), -0.001, 1e-12);

    governor.set("deadbandhigh", 0.1, units::Hz);
    governor.set("deadbandlow", 0.15, units::Hz);
    EXPECT_NEAR(governor.get("deadbandhigh"), 0.002, 1e-12);
    EXPECT_NEAR(governor.get("deadbandlow"), -0.003, 1e-12);
    EXPECT_NEAR(governor.get("deadbandhigh", units::Hz), 0.1, 1e-12);
    EXPECT_NEAR(governor.get("deadbandlow", units::Hz), -0.15, 1e-12);
}

namespace {
void configureTgov1(governors::GovernorTgov1& governor)
{
    governor.set("r", 0.05);
    governor.set("t1", 0.05);
    governor.set("pmax", 1.05);
    governor.set("pmin", 0.30);
    governor.set("t2", 1.0);
    governor.set("t3", 2.1);
    governor.set("dt", 0.1);
}

TEST(GovernorDescriptionTests, EveryGovernorHasAnExactParameterSnapshot)
{
    std::vector<std::unique_ptr<Governor>> models;
    models.emplace_back(std::make_unique<Governor>());
    models.emplace_back(std::make_unique<governors::GovernorGast>());
    models.emplace_back(std::make_unique<governors::GovernorGPWSCC>());
    models.emplace_back(std::make_unique<governors::GovernorGgov1>());
    models.emplace_back(std::make_unique<governors::GovernorHydro>());
    models.emplace_back(std::make_unique<governors::GovernorHygov>());
    models.emplace_back(std::make_unique<governors::GovernorHygov4>());
    models.emplace_back(std::make_unique<governors::GovernorHygovDB>());
    models.emplace_back(std::make_unique<governors::GovernorIeeeG1>());
    models.emplace_back(std::make_unique<governors::GovernorIeeeG2>());
    models.emplace_back(std::make_unique<governors::GovernorIeeeSimple>());
    models.emplace_back(std::make_unique<governors::GovernorReheat>());
    models.emplace_back(std::make_unique<governors::GovernorSteamNR>());
    models.emplace_back(std::make_unique<governors::GovernorSteamTCSR>());
    models.emplace_back(std::make_unique<governors::GovernorTG2>());
    models.emplace_back(std::make_unique<governors::GovernorTgov1>());
    models.emplace_back(std::make_unique<governors::GovernorTgov1Variant>("variant"));
    models.emplace_back(std::make_unique<governors::GovernorTgov1DB>());
    models.emplace_back(std::make_unique<governors::GovernorTgov1N>());
    models.emplace_back(std::make_unique<governors::GovernorTgov1NDB>());
    for (auto& model : models) {
        SCOPED_TRACE(model->getModelDescription().name());
        const auto saved = ModelFieldSnapshot::capture(*model, FieldSnapshotLevel::PARAMETERS);
        EXPECT_NO_THROW(saved.restore(*model));
    }
}

TEST(GovernorDescriptionTests, FlagsAndIndexedParametersUseSharedGetAndSet)
{
    governors::GovernorTG2 tg2;
    EXPECT_DOUBLE_EQ(tg2.get("deadbandenabled"), 0.0);
    EXPECT_DOUBLE_EQ(tg2.get("hardlimit"), 1.0);
    tg2.set("deadband", 2.0);
    tg2.set("hardlimit", 0.0);
    EXPECT_DOUBLE_EQ(tg2.get("deadband"), 1.0);
    EXPECT_DOUBLE_EQ(tg2.get("hardlimit"), 0.0);
    EXPECT_THROW(tg2.set("deadband", std::numeric_limits<double>::quiet_NaN()),
                 InvalidParameterValue);

    governors::GovernorIeeeG1 ieeeG1;
    ieeeG1.set("t4", 500.0, units::ms);
    ieeeG1.set("k8", 0.2);
    EXPECT_NEAR(ieeeG1.get("t4"), 0.5, 1e-6);
    EXPECT_DOUBLE_EQ(ieeeG1.get("k8"), 0.2);
    EXPECT_THROW(ieeeG1.set("k8", -0.1), InvalidParameterValue);
    auto saved = ModelFieldSnapshot::capture(ieeeG1, FieldSnapshotLevel::PARAMETERS);
    ieeeG1.set("k8", 0.3);
    saved.restore(ieeeG1);
    EXPECT_DOUBLE_EQ(ieeeG1.get("k8"), 0.2);

    governors::GovernorGPWSCC gpwscc;
    gpwscc.set("gv2", 0.4);
    gpwscc.set("pgv2", 0.6);
    gpwscc.set("db1", 0.01);
    gpwscc.set("eps", 0.001);
    gpwscc.set("db2", 0.02);
    EXPECT_DOUBLE_EQ(gpwscc.get("gv2"), 0.4);
    EXPECT_DOUBLE_EQ(gpwscc.get("pgv2"), 0.6);
    EXPECT_NEAR(gpwscc.get("db1"), 0.01, 1e-6);
    EXPECT_NEAR(gpwscc.get("eps"), 0.001, 1e-6);
    EXPECT_NEAR(gpwscc.get("db2"), 0.02, 1e-6);

    governors::GovernorGgov1 ggov1;
    ggov1.set("rselect", -1.0);
    EXPECT_DOUBLE_EQ(ggov1.get("rselect"), -1.0);
    EXPECT_THROW(ggov1.set("rselect", 1.5), InvalidParameterValue);
}

TEST(GovernorDescriptionTests, IgnoredInputsSkipOutputLimitUpdates)
{
    governors::GovernorGPWSCC governor;
    governor.set("mwcap", 100.0);
    governor.set("mvabase", 100.0);
    governor.set("pmax", 0.37);
    EXPECT_NO_THROW(governor.set("", std::numeric_limits<double>::quiet_NaN()));
    EXPECT_NO_THROW(governor.set("# ignored", std::numeric_limits<double>::infinity()));
    EXPECT_NO_THROW(governor.set("# ignored", 1.0));
    EXPECT_DOUBLE_EQ(governor.get("pmax"), 0.37);
    EXPECT_THROW(governor.set("mwcap", -1.0), InvalidParameterValue);
    EXPECT_DOUBLE_EQ(governor.get("pmax"), 0.37);
    governor.set("mwcap", 125.0);
    EXPECT_DOUBLE_EQ(governor.get("pmax"), 1.25);
}

TEST(GovernorDescriptionTests, RejectsInvalidScalarValuesAtSet)
{
    governors::GovernorGPWSCC gpwscc;
    gpwscc.set("velclose", 0.0);
    EXPECT_THROW(gpwscc.set("velclose", 0.1), InvalidParameterValue);
    EXPECT_DOUBLE_EQ(gpwscc.get("velclose"), 0.0);

    governors::GovernorSteamTCSR steam;
    EXPECT_THROW(steam.set("t5", 0.0), InvalidParameterValue);
    EXPECT_THROW(steam.set("fhp", -0.1), InvalidParameterValue);
    steam.set("fhp", 1.2);
    EXPECT_NEAR(steam.get("fch"), 1.2, 1e-6);

    governors::GovernorReheat reheat;
    reheat.set("k2", 100.0, units::percent);
    EXPECT_THROW(reheat.set("k2", 101.0, units::percent), InvalidParameterValue);
    EXPECT_NEAR(reheat.get("k2"), 1.0, 1e-6);
}

TEST(GovernorDescriptionTests, UsesDeclaredUnitsAndPreservesSpecialSetterPaths)
{
    Governor base;
    EXPECT_EQ(base.getModelDescription().trySetLocal(base, "r", 0.05), SetResult::COMMAND);
    base.set("droop", 20.0);
    EXPECT_DOUBLE_EQ(base.get("k"), 20.0);
    EXPECT_DOUBLE_EQ(base.get("r"), 0.05);
    base.set("t1", 500.0, units::ms);
    EXPECT_NEAR(base.get("t1"), 0.5, 1e-6);
    EXPECT_THROW(base.set("t1", 2.0, units::MW), InvalidParameterValue);
    EXPECT_NEAR(base.get("t1"), 0.5, 1e-6);

    governors::GovernorIeeeSimple simple;
    simple.set("t3", 250.0, units::ms);
    EXPECT_NEAR(simple.get("t3"), 0.25, 1e-6);
    simple.set("ramplimit", 10.0, units::MW);
    EXPECT_NEAR(simple.get("pup", units::MW), 10.0, 1e-6);
    EXPECT_NEAR(simple.get("pdown", units::MW), 10.0, 1e-6);

    governors::GovernorTG2 tg2;
    tg2.setFlag("deadbandenabled", true);
    EXPECT_DOUBLE_EQ(tg2.get("deadband"), 1.0);
    tg2.set("deadband", 0.0);
    EXPECT_FALSE(tg2.getFlag("deadbandenabled"));
}

TEST(GovernorDescriptionTests, CustomFractionAndGateAliasesAreDeclared)
{
    governors::GovernorReheat reheat;
    ASSERT_NE(reheat.getModelDescription().findLocal("k1"), nullptr);
    EXPECT_EQ(reheat.getModelDescription().trySetLocal(reheat, "k1", 0.3), SetResult::COMMAND);
    reheat.set("k1", 0.3);
    EXPECT_NEAR(reheat.get("k1"), 0.3, 1e-6);
    governors::GovernorHygov hydro;
    for (const auto* name : {"gmax", "gmin"}) {
        ASSERT_NE(hydro.getModelDescription().findLocal(name), nullptr);
        EXPECT_EQ(hydro.getModelDescription().trySetLocal(hydro, name, 0.5), SetResult::COMMAND);
        hydro.set(name, 0.5);
        EXPECT_DOUBLE_EQ(hydro.get(name), 0.5);
    }
}

TEST(GovernorDescriptionTests, ValveLimitAliasesUseInheritedLimits)
{
    governors::GovernorGgov1 ggov1;
    governors::GovernorGast gast;
    for (auto* model : std::array<Governor*, 2>{&ggov1, &gast}) {
        const auto& description = model->getModelDescription();
        EXPECT_EQ(description.findLocal("pmax"), nullptr);
        EXPECT_EQ(description.findLocal("pmin"), nullptr);
        ASSERT_NE(description.find("pmax"), nullptr);
        ASSERT_NE(description.find("pmin"), nullptr);

        model->set("pmax", 80.0, units::MW);
        model->set("vmin", 10.0, units::MW);
        EXPECT_NEAR(model->get("vmax"), 0.8, 1e-6);
        EXPECT_NEAR(model->get("pmin"), 0.1, 1e-6);
        EXPECT_NEAR(model->get("vmax", units::MW), 80.0, 1e-6);
        EXPECT_NEAR(model->get("pmin", units::MW), 10.0, 1e-6);
    }
}

void configureIeeeG1(governors::GovernorIeeeG1& governor)
{
    governor.set("k", 20.0);
    governor.set("t1", 0.2);
    governor.set("t2", 0.05);
    governor.set("t3", 0.1);
    governor.set("uo", 0.3);
    governor.set("uc", -0.25);
    governor.set("pmax", 1.2);
    governor.set("pmin", 0.1);
    governor.set("t4", 0.4);
    governor.set("k1", 0.3);
    governor.set("k2", 0.1);
    governor.set("t5", 0.0);
    governor.set("k3", 0.2);
    governor.set("k4", 0.1);
    governor.set("t6", 0.5);
    governor.set("k5", 0.1);
    governor.set("k6", 0.05);
    governor.set("t7", 0.2);
    governor.set("k7", 0.1);
    governor.set("k8", 0.05);
}

void configureIeeeG2(governors::GovernorIeeeG2& governor)
{
    governor.set("k", 20.0);
    governor.set("t1", 50.0);
    governor.set("t2", 5.0);
    governor.set("t3", 1.0);
    governor.set("t4", 1.5);
    governor.set("pmax", 1.25);
    governor.set("pmin", 0.0);
}

void configureHydro(governors::GovernorHydro& governor)
{
    governor.set("k", 5.0);
    governor.set("t1", 0.25);
    governor.set("t2", 0.0);
    governor.set("t3", 0.1);
    governor.set("tw", 0.04);
    governor.set("pmax", 2.0);
    governor.set("pmin", 0.0);
}

void configureHygov(governors::GovernorHygov& governor)
{
    governor.set("r", 0.05);
    governor.set("temporarydroop", 0.3);
    governor.set("tr", 5.0);
    governor.set("tf", 0.05);
    governor.set("tg", 0.5);
    governor.set("velm", 0.2);
    governor.set("gmax", 0.9);
    governor.set("gmin", 0.0);
    governor.set("tw", 1.25);
    governor.set("at", 1.2);
    governor.set("dturb", 0.2);
    governor.set("qnl", 0.08);
}

void configureGast(governors::GovernorGast& governor)
{
    governor.set("r", 0.05);
    governor.set("t1", 0.4);
    governor.set("t2", 0.1);
    governor.set("t3", 3.0);
    governor.set("at", 1.2);
    governor.set("kt", 2.0);
    governor.set("vmax", 1.5);
    governor.set("vmin", -0.05);
    governor.set("dt", 0.1);
}

void configureGPWSCC(governors::GovernorGPWSCC& governor)
{
    governor.set("mwcap", 100.0);
    governor.set("mvabase", 100.0);
    governor.set("gmax", 0.85);
    governor.set("gmin", 0.0);
    governor.set("r", 0.055);
    governor.set("td", 0.04);
    governor.set("tf", 0.04);
    governor.set("tp", 0.13);
    governor.set("velopen", 0.3);
    governor.set("velclose", -0.3);
    governor.set("kp", 4.0);
    governor.set("kd", 1.5);
    governor.set("ki", 2.0);
    governor.set("kg", 15.0);
    governor.set("tturb", 1.0);
    governor.set("aturb", 0.8);
    governor.set("bturb", 1.0);
    governor.set("tt", 2.0);
    // The supplied PSLF records use an all-zero Gv/Pgv curve.  GPWSCC treats
    // that documented-default form as Pgv=Gv.
}

void configureSteam(governors::GovernorSteamNR& governor)
{
    governor.set("k", 10.0);
    governor.set("t1", 0.5);
    governor.set("t2", 0.1);
    governor.set("t3", 1.0);
    governor.set("tch", 1.2);
    governor.set("pup", 1.2);
    governor.set("pdown", -1.2);
    governor.set("pmax", 2.0);
    governor.set("pmin", 0.0);
}

void expectGovernorDaeJacobian(Governor& governor,
                               const IOdata& inputs,
                               const std::vector<double>& state,
                               double cj,
                               double tolerance = 2e-5)
{
    constexpr double step = 1e-6;
    const auto stateCount = state.size();
    ASSERT_EQ(governor.stateSize(cDaeSolverMode), state.size());
    governor.setOffset(0, cDaeSolverMode);
    std::vector<double> stateDerivative(state.size(), 0.0);
    StateData stateData(0.0, state.data(), stateDerivative.data());
    stateData.stateSize = static_cast<count_t>(state.size());
    stateData.cj = cj;
    MatrixDataSparse<double> jacobian;
    IOlocs inputLocs(inputs.size(), kNullLocation);
    for (std::size_t index = 0; index < inputLocs.size(); ++index) {
        inputLocs[index] = static_cast<index_t>(20U + index);
    }
    governor.jacobianElements(inputs, stateData, jacobian, inputLocs, cDaeSolverMode);
    jacobian.compact();

    const auto residualAt = [&governor, &inputs](const std::vector<double>& trialState,
                                                 const std::vector<double>& trialDerivative) {
        StateData trialData(0.0, trialState.data(), trialDerivative.data());
        trialData.stateSize = static_cast<count_t>(trialState.size());
        std::vector<double> residual(trialState.size(), 0.0);
        governor.residual(inputs, trialData, residual.data(), cDaeSolverMode);
        return residual;
    };

    const auto baseResidual = residualAt(state, stateDerivative);
    for (std::size_t column = 0; column < stateCount; ++column) {
        auto trialState = state;
        auto trialDerivative = stateDerivative;
        trialState[column] += step;
        trialDerivative[column] += cj * step;
        const auto trialResidual = residualAt(trialState, trialDerivative);
        for (std::size_t row = 0; row < stateCount; ++row) {
            const double numerical = (trialResidual[row] - baseResidual[row]) / step;
            EXPECT_NEAR(jacobian.at(static_cast<index_t>(row), static_cast<index_t>(column)),
                        numerical,
                        tolerance)
                << "state row " << row << " column " << column;
        }
    }
}

void expectGovernorEquationConsistency(Governor& governor,
                                       const IOdata& inputs,
                                       const std::vector<double>& state,
                                       double tolerance = 2e-5)
{
    expectGovernorDaeJacobian(governor, inputs, state, 1.0, tolerance);

    constexpr double step = 1e-6;
    constexpr index_t firstInputColumn = 20;
    governor.setOffset(0, cDaeSolverMode);
    std::vector<double> stateDerivative(state.size(), 0.0);
    for (std::size_t index = 1; index < state.size(); ++index) {
        stateDerivative[index] = 0.01 * static_cast<double>(index);
    }
    StateData stateData(0.0, state.data(), stateDerivative.data());
    stateData.stateSize = static_cast<count_t>(state.size());
    stateData.cj = 1.0;
    std::vector<double> derivative(state.size(), 0.0);
    std::vector<double> residual(state.size(), 0.0);
    governor.derivative(inputs, stateData, derivative.data(), cDaeSolverMode);
    governor.residual(inputs, stateData, residual.data(), cDaeSolverMode);
    for (std::size_t index = 1; index < state.size(); ++index) {
        EXPECT_NEAR(residual[index], derivative[index] - stateDerivative[index], tolerance)
            << "differential residual row " << index;
    }

    MatrixDataSparse<double> jacobian;
    IOlocs inputLocs(inputs.size(), kNullLocation);
    for (std::size_t index = 0; index < inputs.size(); ++index) {
        inputLocs[index] = firstInputColumn + static_cast<index_t>(index);
    }
    governor.jacobianElements(inputs, stateData, jacobian, inputLocs, cDaeSolverMode);
    jacobian.compact();
    for (std::size_t input = 0; input < inputs.size(); ++input) {
        auto trialInputs = inputs;
        trialInputs[input] += step;
        std::vector<double> trialResidual(state.size(), 0.0);
        governor.residual(trialInputs, stateData, trialResidual.data(), cDaeSolverMode);
        for (std::size_t row = 0; row < state.size(); ++row) {
            const double numerical = (trialResidual[row] - residual[row]) / step;
            EXPECT_NEAR(jacobian.at(static_cast<index_t>(row),
                                    firstInputColumn + static_cast<index_t>(input)),
                        numerical,
                        tolerance)
                << "input row " << row << " column " << input;
        }
    }
}
}  // namespace

TEST(GovernorModelTests, IeeeG3UsesHydraulicPartialDerivatives)
{
    governors::GovernorIeeeG3 governor;
    governor.set("a23", 1.25);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.75};
    IOdata fieldSet;
    governor.dynInitializeB(inputs, {0.75}, fieldSet);
    ASSERT_EQ(governor.getStates().size(), 5U);
    EXPECT_EQ(governor.solverStateNames(),
              (stringVec{"pmech", "gate", "washout", "pilot", "water"}));
    EXPECT_NEAR(governor.getStates()[1], 0.6, 1e-14);
    std::vector<double> residual(5);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (double value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-13);
    }

    // Gate, washout lag, pilot error, water lag. Independent TGTypeIII
    // realization gives Pm=(1.25-3)*0.65+3*0.6 and water'=0.1.
    const std::vector<double> state{0.75, 0.65, 0.6, 0.01, 0.6};
    std::vector<double> dstate(5);
    std::vector<double> derivative(5);
    std::vector<double> update(5);
    governor.setState(0.0, state.data(), dstate.data(), cLocalSolverMode);
    inputs[0] = 0.99;
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], 0.05, 1e-13);
    EXPECT_NEAR(derivative[2], 0.01, 1e-13);
    EXPECT_NEAR(derivative[3], -0.5, 1e-13);
    EXPECT_NEAR(derivative[4], 0.1, 1e-13);
    governor.algebraicUpdate(inputs, emptyStateData, update.data(), cLocalSolverMode, 1.0);
    EXPECT_NEAR(update[0], 0.6625, 1e-13);
    expectGovernorEquationConsistency(governor, inputs, state);
    expectGovernorDaeJacobian(governor, inputs, state, 0.0);
}

TEST(GovernorModelTests, IeeeG3PreservesGateWindupAndZeroTimeBypasses)
{
    governors::GovernorIeeeG3 governor;
    governor.set("tp", 0.0);
    governor.set("tr", 0.0);
    governor.set("tw", 0.0);
    governor.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    governor.dynInitializeB({1.0, 0.8}, {0.8}, fieldSet);
    ASSERT_EQ(governor.getStates().size(), 2U);
    EXPECT_EQ(governor.solverStateNames(), (stringVec{"pmech", "gate"}));
    const std::vector<double> state{1.0, 1.2};
    std::vector<double> dstate(2);
    std::vector<double> derivative(2);
    std::vector<double> update(2);
    governor.setState(0.0, state.data(), dstate.data(), cLocalSolverMode);
    governor.derivative({0.8, 0.8}, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[1], governor.get("uo"));
    governor.algebraicUpdate({0.8, 0.8}, emptyStateData, update.data(), cLocalSolverMode, 1.0);
    EXPECT_DOUBLE_EQ(update[0], 1.0);
    governor.derivative({1.2, 0.8}, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[1], governor.get("uc"));
    expectGovernorEquationConsistency(governor, {1.2, 0.8}, state);
    expectGovernorEquationConsistency(governor, {0.999, 0.8}, {0.8, 0.82});
}

TEST(GovernorModelTests, WpidHyUsesSignedElectricalFeedbackAndPidServo)
{
    governors::GovernorWpidHy governor;
    governor.set("reg", -0.05);
    governor.set("kd", 0.1);
    governor.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    IOdata inputs{1.0, 0.77, 0.77};
    governor.dynInitializeB(inputs, {0.75}, fieldSet);
    ASSERT_EQ(governor.getStates().size(), 9U);
    EXPECT_DOUBLE_EQ(fieldSet[govpSetInLocation], 0.77);
    EXPECT_NEAR(governor.getStates()[7], 0.75, 1e-14);
    std::vector<double> residual(9);
    std::vector<double> derivative(9);
    std::vector<double> update(9);
    std::vector<double> dstate(9);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (double value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-13);
    }
    inputs[2] = 0.87;
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], -0.005, 1e-14);

    inputs = {0.99, 0.77, 0.87};
    // Independent block outputs: error=.012, PID=.096, servo velocity=.15
    // limited to .1,
    // curve(.6)=.5833333, hydro output=3*.62-2*.5833333, damping=-2*(-.01).
    const std::vector<double> state{0.75, 0.002, 0.012, 0.006, 0.08, 0.04, 0.025, 0.6, 0.62};
    governor.setState(0.0, state.data(), dstate.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], -0.007, 1e-13);
    EXPECT_NEAR(derivative[2], 0.006, 1e-13);
    EXPECT_NEAR(derivative[3], 0.6, 1e-13);
    EXPECT_NEAR(derivative[4], 0.64, 1e-12);
    EXPECT_NEAR(derivative[5], 1.6, 1e-13);
    EXPECT_NEAR(derivative[6], 0.15, 1e-13);
    EXPECT_NEAR(derivative[7], 0.1, 1e-13);
    EXPECT_NEAR(derivative[8], (0.5833333333333333 - 0.62) * 2.0 / 2.3, 1e-13);
    governor.algebraicUpdate(inputs, emptyStateData, update.data(), cLocalSolverMode, 1.0);
    EXPECT_NEAR(update[0], 0.7133333333333333, 1e-13);
    expectGovernorEquationConsistency(governor, inputs, state);
    for (const double gate : {0.05, 0.2, 0.6, 0.9, 1.2}) {
        auto trial = state;
        trial[7] = gate;
        expectGovernorEquationConsistency(governor, inputs, trial);
    }
}

TEST(GovernorModelTests, HydroModelsRegisterCloneAndRejectInvalidParameters)
{
    for (const auto* name : {"ieeeg3", "wpidhy"}) {
        std::unique_ptr<CoreObject> object(
            CoreObjectFactory::instance()->createObject("governor", name));
        auto* governor = dynamic_cast<Governor*>(object.get());
        ASSERT_NE(governor, nullptr);
        governor->set("tw", 1.7);
        auto saved = ModelFieldSnapshot::capture(*governor, FieldSnapshotLevel::PARAMETERS);
        governor->set("tw", 2.7);
        saved.restore(*governor);
        EXPECT_DOUBLE_EQ(governor->get("tw"), 1.7);
        std::unique_ptr<CoreObject> copy(governor->clone());
        ASSERT_NE(copy, nullptr);
        EXPECT_DOUBLE_EQ(copy->get("tw"), 1.7);
    }
    governors::GovernorIeeeG3 singular;
    singular.set("a11", 0.0);
    EXPECT_THROW(singular.dynInitializeA(0.0, 0), InvalidParameterValue);
    governors::GovernorWpidHy singularPid;
    singularPid.set("ta", 0.0);
    EXPECT_THROW(singularPid.dynInitializeA(0.0, 0), InvalidParameterValue);
    governors::GovernorWpidHy invalidCurve;
    invalidCurve.set("g1", 0.0);
    invalidCurve.set("g2", 0.0);
    invalidCurve.set("p1", 0.0);
    invalidCurve.set("p2", 0.0);
    EXPECT_THROW(invalidCurve.dynInitializeA(0.0, 0), InvalidParameterValue);
}

TEST(GovernorModelTests, HydroExplicitStepsMatchAnalyticWaterLag)
{
    governors::GovernorIeeeG3 ieeeG3;
    ieeeG3.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    ieeeG3.dynInitializeB({1.0, 0.6}, {0.6}, fieldSet);
    const std::vector<double> g3State{0.0, 0.6, 0.6, 0.0, 0.4};
    std::vector<double> dstate(9);
    ieeeG3.setState(0.0, g3State.data(), dstate.data(), cLocalSolverMode);
    ieeeG3.timestep(0.5, {1.0, 0.6}, cLocalSolverMode);
    EXPECT_NEAR(ieeeG3.getOutput(), 0.6 - (0.6 * std::exp(-1.0)), 1e-8);

    governors::GovernorWpidHy pid;
    pid.dynInitializeA(0.0, 0);
    // Different terminal power and mechanical command must initialize at rest.
    pid.dynInitializeB({1.0, 0.8, 0.77}, {0.75}, fieldSet);
    std::vector<double> residual(9);
    pid.residual({1.0, 0.8, 0.77}, emptyStateData, residual.data(), cLocalSolverMode);
    for (double value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-13);
    }
    const std::vector<double> pidState{0.0, 0, 0, 0, 0, 0, 0, 0.6, 0.4};
    pid.setState(0.0, pidState.data(), dstate.data(), cLocalSolverMode);
    pid.timestep(0.4, {1.0, 0.8, 0.77}, cLocalSolverMode);
    const double power = 0.5833333333333333;
    const double water = power + ((0.4 - power) * std::exp(-0.4 / 1.15));
    EXPECT_NEAR(pid.getOutput(), (3.0 * water) - (2.0 * power), 1e-8);
    governors::GovernorWpidHy inferred;
    inferred.dynInitializeA(0.0, 0);
    inferred.dynInitializeB({1.0, kNullVal, 0.77}, {0.8}, fieldSet);
    inferred.residual({1.0, 0.8, 0.77}, emptyStateData, residual.data(), cLocalSolverMode);
    for (double value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-13);
    }
}

TEST(GovernorModelTests, IeeeSimpleAutoAdjustedLimitIsTheRuntimeBoundary)
{
    governors::GovernorIeeeSimple governor;
    governor.set("k", 10.0);
    governor.set("t1", 0.1);
    governor.set("t2", 0.15);
    governor.set("t3", 0.05);
    governor.set("pmin", 0.0);
    governor.set("pmax", 0.5);
    governor.dynInitializeA(0.0, 0);
    governor.setRootOffset(0, cLocalSolverMode);

    const IOdata inputs{1.0, 1.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {1.0}, fieldSet);
    EXPECT_DOUBLE_EQ(governor.get("pmax"), 1.0);
    ASSERT_EQ(governor.getStates().size(), 2U);
    EXPECT_DOUBLE_EQ(governor.getStates()[0], 1.0);

    double root = 0.0;
    governor.rootTest(inputs, emptyStateData, &root, cLocalSolverMode);
    // The 0.5 pu limit correction gives this model 20% overdrive.  At the
    // adjusted upper bound, the active release root reflects that margin.
    EXPECT_NEAR(root, (0.2 * (1.0 - 0.5) / 0.05) + 1e-5, 1e-12);
    for (const double speed : {1.0 - 1e-5, 1.0 + 1e-5}) {
        governor.rootTest({speed, 1.0}, emptyStateData, &root, cLocalSolverMode);
        EXPECT_GT(root, 0.0) << speed;
    }

    std::vector<double> derivative(2, 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[0], 0.0);
    expectGovernorDaeJacobian(governor, inputs, governor.getStates(), 1.0);

    governors::GovernorIeeeSimple strictGovernor;
    strictGovernor.set("k", 10.0);
    strictGovernor.set("t1", 0.1);
    strictGovernor.set("t2", 0.15);
    strictGovernor.set("t3", 0.05);
    strictGovernor.set("pmin", 0.0);
    strictGovernor.set("pmax", 0.5);
    strictGovernor.dynInitializeA(0.0, 1U << STRICT_GOVERNOR_LIMITS);
    EXPECT_THROW(strictGovernor.dynInitializeB(inputs, {1.0}, fieldSet), InvalidParameterValue);
}

TEST(GovernorModelTests, SteamNrInitializesAndImplementsSteamChestDynamics)
{
    governors::GovernorSteamNR governor;
    configureSteam(governor);
    EXPECT_DOUBLE_EQ(governor.get("tch"), 1.2);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.8};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.8}, fieldSet);

    const auto& initialized = governor.getStates();
    ASSERT_EQ(initialized.size(), 4U);
    EXPECT_DOUBLE_EQ(initialized[0], 0.8);
    EXPECT_DOUBLE_EQ(initialized[1], 0.8);
    EXPECT_DOUBLE_EQ(initialized[2], 0.0);
    EXPECT_DOUBLE_EQ(initialized[3], 0.8);
    EXPECT_DOUBLE_EQ(fieldSet[govpSetInLocation], 0.8);

    std::vector<double> residual(initialized.size(), 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (double value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-14);
    }

    inputs[govOmegaInLocation] = 0.99;
    inputs[govpSetInLocation] = 0.9;
    std::vector<double> derivative(initialized.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], 0.12, 1e-14);
    EXPECT_NEAR(derivative[2], -0.016, 1e-14);
    EXPECT_NEAR(derivative[3], 0.0, 1e-14);
}

TEST(GovernorModelTests, SteamTcsrInitializesAndWeightsThreeSteamStages)
{
    governors::GovernorSteamTCSR governor;
    configureSteam(governor);
    governor.set("trh", 1.2);
    governor.set("tco", 1.2);
    governor.set("fch", 0.2);
    governor.set("fip", 0.3);
    governor.set("flp", 0.5);
    EXPECT_DOUBLE_EQ(governor.get("trh"), 1.2);
    EXPECT_DOUBLE_EQ(governor.get("tco"), 1.2);
    EXPECT_DOUBLE_EQ(governor.get("fch"), 0.2);
    EXPECT_DOUBLE_EQ(governor.get("fip"), 0.3);
    EXPECT_DOUBLE_EQ(governor.get("flp"), 0.5);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.8};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.8}, fieldSet);

    const auto& initialized = governor.getStates();
    ASSERT_EQ(initialized.size(), 6U);
    EXPECT_DOUBLE_EQ(initialized[0], 0.8);
    EXPECT_DOUBLE_EQ(initialized[1], 0.8);
    EXPECT_DOUBLE_EQ(initialized[2], 0.0);
    EXPECT_DOUBLE_EQ(initialized[3], 0.8);
    EXPECT_DOUBLE_EQ(initialized[4], 0.8);
    EXPECT_DOUBLE_EQ(initialized[5], 0.8);

    std::vector<double> state{0.8, 0.9, 0.0, 0.6, 0.7, 0.8};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    std::vector<double> residual(state.size(), 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    EXPECT_NEAR(residual[0], -0.07, 1e-14);
    EXPECT_NEAR(residual[3], 0.25, 1e-14);
    EXPECT_NEAR(residual[4], -1.0 / 12.0, 1e-14);
    EXPECT_NEAR(residual[5], -1.0 / 12.0, 1e-14);
}

TEST(GovernorModelTests, GastMatchesOpenIpslAndesEquations)
{
    governors::GovernorGast governor;
    configureGast(governor);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.0, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.8}, fieldSet);

    const auto& initialized = governor.getStates();
    ASSERT_EQ(initialized.size(), 4U);
    EXPECT_DOUBLE_EQ(initialized[0], 0.8);
    EXPECT_DOUBLE_EQ(initialized[1], 0.8);
    EXPECT_DOUBLE_EQ(initialized[2], 0.8);
    EXPECT_DOUBLE_EQ(initialized[3], 0.8);
    EXPECT_DOUBLE_EQ(fieldSet[govpSetInLocation], 0.8);

    std::vector<double> state{0.82, 0.80, 0.77, 0.75};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    inputs[govOmegaInLocation] = 0.99;
    inputs[govpSetInLocation] = 0.8;
    std::vector<double> derivative(state.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    // The speed-droop request is 1.0 while the temperature limit is 2.1,
    // so the low-value gate selects the droop path.
    EXPECT_NEAR(derivative[1], 0.5, 1e-14);
    EXPECT_NEAR(derivative[2], 0.30, 1e-14);
    EXPECT_NEAR(derivative[3], 0.006666666666666667, 1e-14);

    std::vector<double> residual(state.size(), 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    EXPECT_NEAR(residual[0], -0.049, 1e-14);
    EXPECT_NEAR(residual[1], 0.5, 1e-14);
    EXPECT_NEAR(residual[2], 0.30, 1e-14);
    EXPECT_NEAR(residual[3], 0.006666666666666667, 1e-14);
}

TEST(GovernorModelTests, GastTemperatureSelectorAndValveAntiwindup)
{
    governors::GovernorGast governor;
    configureGast(governor);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.8, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.8}, fieldSet);

    // V_D=1.0 and V_T=0.8, so the temperature branch drives the valve down.
    inputs[govOmegaInLocation] = 0.99;
    std::vector<double> state{0.8, 0.9, 0.9, 1.4};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    std::vector<double> derivative(state.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], -0.25, 1e-14);

    // At the upper response limit an outward request is blocked, while an
    // inward request remains active.
    state[1] = 1.5;
    state[3] = 0.0;
    inputs[govOmegaInLocation] = 0.95;
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[1], 0.0);
    inputs[govOmegaInLocation] = 1.02;
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_LT(derivative[1], 0.0);
}

TEST(GovernorModelTests, GastInitializationIncludesDampingAndRetainsInitialFlow)
{
    governors::GovernorGast governor;
    configureGast(governor);
    governor.set("vmax", 0.7);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.01, 0.0, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.8}, fieldSet);

    const double initialFlow = 0.801;
    const auto& initialized = governor.getStates();
    ASSERT_EQ(initialized.size(), 4U);
    EXPECT_DOUBLE_EQ(initialized[0], 0.8);
    EXPECT_NEAR(initialized[1], initialFlow, 1e-14);
    EXPECT_NEAR(initialized[2], initialFlow, 1e-14);
    EXPECT_NEAR(initialized[3], initialFlow, 1e-14);
    EXPECT_NEAR(fieldSet[govpSetInLocation], 1.001, 1e-14);

    inputs[govpSetInLocation] = fieldSet[govpSetInLocation];
    std::vector<double> residual(initialized.size(), 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (double value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-12);
    }

    // The response bound is extended to the initial flow. An outward request
    // is blocked but an inward request can return the state toward VMAX.
    inputs[govOmegaInLocation] = 1.0;
    inputs[govpSetInLocation] = 0.9;
    std::vector<double> derivative(initialized.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[1], 0.0);
    inputs[govpSetInLocation] = 0.6;
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_LT(derivative[1], 0.0);
}

TEST(GovernorModelTests, GastCanonicalDefaultsFactoryCloneAndTimeFloor)
{
    auto factory = CoreObjectFactory::instance();
    std::unique_ptr<CoreObject> object(factory->createObject("governor", "gast"));
    auto* governor = dynamic_cast<governors::GovernorGast*>(object.get());
    ASSERT_NE(governor, nullptr);
    EXPECT_DOUBLE_EQ(governor->get("r"), 0.05);
    EXPECT_DOUBLE_EQ(governor->get("t1"), 0.4);
    EXPECT_DOUBLE_EQ(governor->get("t2"), 0.1);
    EXPECT_DOUBLE_EQ(governor->get("t3"), 3.0);
    EXPECT_DOUBLE_EQ(governor->get("at"), 1.0);
    EXPECT_DOUBLE_EQ(governor->get("kt"), 2.0);
    EXPECT_DOUBLE_EQ(governor->get("vmax"), 1.0);
    EXPECT_DOUBLE_EQ(governor->get("vmin"), 0.0);

    governor->set("t1", 0.0);
    governor->set("t2", 0.0);
    governor->set("t3", 0.0);
    governor->dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.5, 0.0};
    IOdata fieldSet(2, 0.0);
    governor->dynInitializeB(inputs, {0.5}, fieldSet);
    std::vector<double> state{0.5, 0.4, 0.3, 0.2};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor->setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    std::vector<double> derivative(state.size(), 0.0);
    governor->derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], 100.0, 1e-10);
    EXPECT_NEAR(derivative[2], 100.0, 1e-10);
    EXPECT_NEAR(derivative[3], 100.0, 1e-10);
    governor->timestep(0.001, inputs, cLocalSolverMode);
    EXPECT_NEAR(governor->getStates()[1], 0.5, 1e-12);

    std::unique_ptr<CoreObject> cloneObject(governor->clone());
    auto* clone = dynamic_cast<governors::GovernorGast*>(cloneObject.get());
    ASSERT_NE(clone, nullptr);
    EXPECT_DOUBLE_EQ(clone->get("t1"), 0.0);

    governors::GovernorGast temperatureLimited;
    temperatureLimited.set("at", 0.5);
    temperatureLimited.set("kt", 2.0);
    temperatureLimited.dynInitializeA(0.0, 0);
    EXPECT_THROW(temperatureLimited.dynInitializeB({1.0, 0.0, 0.0}, {0.8}, fieldSet),
                 InvalidParameterValue);
}

TEST(GovernorModelTests, GPWSCCMatchesPidGateAndTurbineDiagram)
{
    governors::GovernorGPWSCC governor;
    configureGPWSCC(governor);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.5, 0.5};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.5}, fieldSet);

    const auto& initialized = governor.getStates();
    ASSERT_EQ(initialized.size(), 8U);
    EXPECT_DOUBLE_EQ(initialized[0], 0.5);
    EXPECT_DOUBLE_EQ(initialized[1], 0.0);
    EXPECT_DOUBLE_EQ(initialized[2], 0.5);
    EXPECT_DOUBLE_EQ(initialized[3], 0.0);
    EXPECT_DOUBLE_EQ(initialized[4], 0.5);
    EXPECT_DOUBLE_EQ(initialized[5], 0.0);
    EXPECT_DOUBLE_EQ(initialized[6], 0.5);
    EXPECT_DOUBLE_EQ(initialized[7], 0.5);
    EXPECT_DOUBLE_EQ(fieldSet[govpSetInLocation], 0.5);

    std::vector<double> residual(initialized.size(), 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (const auto value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-14);
    }

    // xD=.01, xDer=.005 gives CV=.7275.  At a 1% speed drop the documented
    // sign convention raises the gate command.  The all-zero curve is the
    // identity and the turbine is (1+.8s)/(1+s).
    std::vector<double> state{0.5, 0.01, 0.5, 0.005, 0.48, 0.02, 0.5, 0.48};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    inputs[govOmegaInLocation] = 0.99;
    std::vector<double> derivative(state.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], 0.0275, 1e-14);
    EXPECT_NEAR(derivative[2], 0.02, 1e-14);
    EXPECT_NEAR(derivative[3], 0.125, 1e-14);
    EXPECT_NEAR(derivative[4], 0.01, 1e-14);
    EXPECT_NEAR(derivative[5], 26.096153846153847, 1e-13);
    EXPECT_NEAR(derivative[6], 0.02, 1e-14);
    EXPECT_NEAR(derivative[7], 0.02, 1e-14);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    EXPECT_NEAR(residual[0], -0.004, 1e-14);

    expectGovernorEquationConsistency(governor, inputs, state, 5e-5);
}

TEST(GovernorModelTests, GPWSCCScalesCapacityBaseAndInvertsGateCurve)
{
    governors::GovernorGPWSCC governor;
    configureGPWSCC(governor);
    governor.set("mwcap", 50.0);
    governor.set("mvabase", 100.0);
    governor.set("gmax", 1.0);
    governor.set("gv1", 0.0);
    governor.set("pgv1", 0.0);
    governor.set("gv2", 0.5);
    governor.set("pgv2", 0.4);
    governor.set("gv3", 1.0);
    governor.set("pgv3", 1.0);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.25, 0.25};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.25}, fieldSet);

    // 0.25 pu on the 100 MVA machine base is 0.5 pu on MWCap.  Inverting
    // the 0/.0, .5/.4, 1/1 characteristic gives a raw gate of 7/12.
    const auto& initialized = governor.getStates();
    ASSERT_EQ(initialized.size(), 8U);
    EXPECT_NEAR(initialized[6], 7.0 / 12.0, 1e-14);
    EXPECT_NEAR(initialized[7], 0.5, 1e-14);
    EXPECT_NEAR(governor.get("pmax"), 0.5, 1e-14);

    // Gate limits block outward motion and the PID integrator freezes only
    // while it would make the saturated command still larger.
    std::vector<double> state{0.25, 0.01, 1.0, 0.0, 0.5, 0.2, 1.0, 0.8};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    std::vector<double> derivative(state.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[2], 0.0);
    EXPECT_DOUBLE_EQ(derivative[6], 0.0);
}

TEST(GovernorModelTests, GPWSCCFactoryAndOriginalParameterSetAreAvailable)
{
    auto factory = CoreObjectFactory::instance();
    std::unique_ptr<CoreObject> object(factory->createObject("governor", "gpwscc"));
    auto* governor = dynamic_cast<governors::GovernorGPWSCC*>(object.get());
    ASSERT_NE(governor, nullptr);
    configureGPWSCC(*governor);
    EXPECT_DOUBLE_EQ(governor->get("mwcap"), 100.0);
    EXPECT_DOUBLE_EQ(governor->get("gmax"), 0.85);
    EXPECT_DOUBLE_EQ(governor->get("tturb"), 1.0);
    EXPECT_DOUBLE_EQ(governor->get("aturb"), 0.8);
    EXPECT_DOUBLE_EQ(governor->get("bturb"), 1.0);
}

TEST(GovernorModelTests, HydroMatchesCgmesSimpleHydroEquations)
{
    governors::GovernorHydro governor;
    configureHydro(governor);
    governor.dynInitializeA(0.0, 0);
    EXPECT_DOUBLE_EQ(governor.get("t4"), 0.04);

    IOdata inputs{1.0, 0.8};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.8}, fieldSet);

    const auto& initialized = governor.getStates();
    ASSERT_EQ(initialized.size(), 4U);
    EXPECT_DOUBLE_EQ(initialized[0], 0.8);
    EXPECT_DOUBLE_EQ(initialized[1], 0.0);
    EXPECT_DOUBLE_EQ(initialized[2], 0.0);
    EXPECT_DOUBLE_EQ(initialized[3], 0.8);
    EXPECT_DOUBLE_EQ(fieldSet[govpSetInLocation], 0.8);

    std::vector<double> state{0.75, 0.01, 0.02, 0.81};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    inputs[govOmegaInLocation] = 0.99;

    std::vector<double> derivative(state.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], -0.08, 1e-14);
    EXPECT_NEAR(derivative[2], 0.30, 1e-14);
    EXPECT_NEAR(derivative[3], -0.90, 1e-14);

    std::vector<double> residual(state.size(), 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    EXPECT_NEAR(residual[0], 0.06, 1e-14);
    EXPECT_NEAR(residual[1], -0.08, 1e-14);
    EXPECT_NEAR(residual[2], 0.30, 1e-14);
    EXPECT_NEAR(residual[3], -0.90, 1e-14);
}

TEST(GovernorModelTests, HygovMatchesOpenIpslInitializationAndPerturbedEquations)
{
    governors::GovernorHygov governor;
    configureHygov(governor);
    governor.dynInitializeA(0.0, 0);

    IOdata inputs{1.0, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.4}, fieldSet);

    const double initialFlow = (0.4 / 1.2) + 0.08;
    const auto& initialized = governor.getStates();
    ASSERT_EQ(initialized.size(), 5U);
    EXPECT_DOUBLE_EQ(initialized[0], 0.4);
    EXPECT_NEAR(initialized[1], 0.0, 1e-14);
    EXPECT_NEAR(initialized[2], initialFlow, 1e-14);
    EXPECT_NEAR(initialized[3], initialFlow, 1e-14);
    EXPECT_NEAR(initialized[4], initialFlow, 1e-14);
    EXPECT_NEAR(fieldSet[govpSetInLocation], 0.05 * initialFlow, 1e-14);

    std::vector<double> initialResidual(initialized.size(), 0.0);
    governor.residual(inputs, emptyStateData, initialResidual.data(), cLocalSolverMode);
    for (const auto value : initialResidual) {
        EXPECT_NEAR(value, 0.0, 1e-14);
    }

    std::vector<double> state{0.42, 0.02, 0.40, 0.41, 0.42};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    inputs[govOmegaInLocation] = 0.99;
    inputs[govpSetInLocation] = fieldSet[govpSetInLocation];

    const double governorError =
        fieldSet[govpSetInLocation] - (inputs[govOmegaInLocation] - 1.0) - (0.05 * state[2]);
    const double filterDerivative = (governorError - state[1]) / 0.05;
    const double gateRate =
        std::clamp(((5.0 * filterDerivative) + state[1]) / (0.3 * 5.0), -0.2, 0.2);
    const double head = (state[4] / state[3]) * (state[4] / state[3]);

    std::vector<double> derivative(state.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], filterDerivative, 1e-14);
    EXPECT_NEAR(derivative[2], gateRate, 1e-14);
    EXPECT_NEAR(derivative[3], (state[2] - state[3]) / 0.5, 1e-14);
    EXPECT_NEAR(derivative[4], (1.0 - head) / 1.25, 1e-14);

    std::vector<double> residual(state.size(), 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    const double pmech =
        (1.2 * head * (state[4] - 0.08)) - (0.2 * (inputs[govOmegaInLocation] - 1.0) * state[3]);
    EXPECT_NEAR(residual[0], pmech - state[0], 1e-14);
}

TEST(GovernorModelTests, HygovEnforcesVelocityAndGatePositionLimits)
{
    governors::GovernorHygov governor;
    configureHygov(governor);
    governor.dynInitializeA(0.0, 0);

    IOdata inputs{0.95, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.4}, fieldSet);

    std::vector<double> state{0.4, 0.0, 0.4, 0.4, 0.4};
    std::vector<double> stateDerivative(state.size(), 0.0);
    std::vector<double> derivative(state.size(), 0.0);

    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[2], 0.2);

    state[2] = 0.9;
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[2], 0.0);

    inputs[govOmegaInLocation] = 1.05;
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[2], -0.2);

    state[2] = 0.0;
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[2], 0.0);
}

TEST(GovernorModelTests, HygovLatchesRateLimitRootTransitions)
{
    governors::GovernorHygov governor;
    configureHygov(governor);
    governor.dynInitializeA(0.0, 0);
    governor.setRootOffset(0, cLocalSolverMode);

    IOdata inputs{0.95, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.4}, fieldSet);
    const std::vector<double> state{0.4, 0.0, 0.4, 0.4, 0.4};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);

    std::array<double, 2> roots{};
    governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
    EXPECT_LT(roots[0], 0.0);
    governor.rootTrigger(0.0, inputs, {-1, 0}, cLocalSolverMode);
    EXPECT_TRUE(governor.checkFlag(governors::GovernorHygov::GATE_RATE_LIMITED));
    EXPECT_TRUE(governor.checkFlag(governors::GovernorHygov::GATE_RATE_LIMIT_HIGH));
    EXPECT_EQ(
        governor.rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::REVERSABLE_ONLY),
        ChangeCode::NO_CHANGE);

    governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
    const double heldRateRoot = roots[0];
    for (const double delta : {-1e-5, 1e-5}) {
        inputs[govOmegaInLocation] = 0.95 + delta;
        governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_GT(roots[0] * heldRateRoot, 0.0) << delta;
        EXPECT_GT(std::abs(roots[0]), 1e-5) << delta;
    }

    // A root in the opposite direction releases the upper rate limiter even
    // if the value is still on the floating-point boundary.
    inputs[govOmegaInLocation] = 1.05;
    governor.rootTrigger(0.0, inputs, {1, 0}, cLocalSolverMode);
    EXPECT_FALSE(governor.checkFlag(governors::GovernorHygov::GATE_RATE_LIMITED));
    EXPECT_EQ(
        governor.rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::REVERSABLE_ONLY),
        ChangeCode::NO_CHANGE);

    inputs[govOmegaInLocation] = 1.057;
    governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
    EXPECT_LT(roots[0], 0.0);
    governor.rootTrigger(0.0, inputs, {-1, 0}, cLocalSolverMode);
    EXPECT_TRUE(governor.checkFlag(governors::GovernorHygov::GATE_RATE_LIMITED));
    EXPECT_FALSE(governor.checkFlag(governors::GovernorHygov::GATE_RATE_LIMIT_HIGH));
    EXPECT_EQ(
        governor.rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::REVERSABLE_ONLY),
        ChangeCode::NO_CHANGE);

    inputs[govOmegaInLocation] = 0.95;
    governor.rootTrigger(0.0, inputs, {1, 0}, cLocalSolverMode);
    EXPECT_FALSE(governor.checkFlag(governors::GovernorHygov::GATE_RATE_LIMITED));
    EXPECT_EQ(
        governor.rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::REVERSABLE_ONLY),
        ChangeCode::NO_CHANGE);
}

TEST(GovernorModelTests, HygovFactoryCloneAndParameterValidation)
{
    auto factory = CoreObjectFactory::instance();
    std::unique_ptr<CoreObject> object(factory->createObject("governor", "hygov"));
    auto* governor = dynamic_cast<governors::GovernorHygov*>(object.get());
    ASSERT_NE(governor, nullptr);
    EXPECT_DOUBLE_EQ(governor->get("tr"), 5.0);
    EXPECT_DOUBLE_EQ(governor->get("t1"), 5.0);
    configureHygov(*governor);

    std::unique_ptr<CoreObject> clonedObject(governor->clone());
    auto* clone = dynamic_cast<governors::GovernorHygov*>(clonedObject.get());
    ASSERT_NE(clone, nullptr);
    EXPECT_DOUBLE_EQ(clone->get("r"), 0.05);
    EXPECT_DOUBLE_EQ(clone->get("temporarydroop"), 0.3);
    EXPECT_DOUBLE_EQ(clone->get("velm"), 0.2);
    EXPECT_DOUBLE_EQ(clone->get("qnl"), 0.08);

    EXPECT_ANY_THROW(governor->set("tf", 0.0));
    EXPECT_ANY_THROW(governor->set("tg", 0.0));
    EXPECT_ANY_THROW(governor->set("tw", 0.0));
    EXPECT_ANY_THROW(governor->set("temporarydroop", 0.0));
    governor->set("gmax", -0.1);
    EXPECT_ANY_THROW(governor->dynInitializeA(0.0, 0));

    governors::GovernorHygov singularGovernor;
    singularGovernor.set("qnl", 0.0);
    singularGovernor.dynInitializeA(0.0, 0);
    IOdata fieldSet(2, 0.0);
    EXPECT_ANY_THROW(singularGovernor.dynInitializeB({1.0, 0.0}, {0.0}, fieldSet));
}

TEST(GovernorModelTests, Gast2aCombustionDelaysAndTurbineBaseMatchReference)
{
    std::unique_ptr<CoreObject> object(
        CoreObjectFactory::instance()->createObject("governor", "gast2a"));
    auto* governor = dynamic_cast<governors::GovernorGast2A*>(object.get());
    ASSERT_NE(governor, nullptr);
    governor->set("mvabase", 125.0);
    governor->set("trate", 100.0);
    governor->set("x", 0.025);
    governor->set("t", 0.1);
    governor->set("ecr", 0.02);
    governor->set("etd", 0.04);
    governor->set("tcd", 0.2);
    constexpr double ratedPower = 0.45;
    const IOdata initialInputs{1.0, ratedPower};
    governor->dynInitializeA(0.0, 0);
    IOdata fields;
    governor->dynInitializeB(initialInputs, {ratedPower}, fields);
    const auto initial = governor->getStates();
    ASSERT_EQ(initial.size(), 14U);
    // F2 = -0.299 + 1.3 * fuel and TRATE/MBASE = 0.8.
    const double initialFuel = ((ratedPower / 0.8) + 0.299) / 1.3;
    const double initialDemand = (initialFuel - 0.23) / 0.77;
    EXPECT_NEAR(initial[1], initialDemand, 1e-12);
    EXPECT_NEAR(initial[3], initialFuel, 1e-12);
    EXPECT_NEAR(governor->getOutput(), ratedPower, 1e-12);
    std::vector<double> result(initial.size(), 0.0);
    governor->residual(initialInputs, emptyStateData, result.data(), cLocalSolverMode);
    for (const double residual : result) {
        EXPECT_NEAR(residual, 0.0, 1e-10);
    }

    const std::vector<double> state{
        ratedPower, 0.58, 0.62, 0.61, 130.0, 900.0, 1.2, 0.62, 0.41, 0.04, 0.59, 0.03, 0.57, 0.02};
    const IOdata inputs{0.997, ratedPower};
    const std::vector<double> rates(state.size(), 0.0);
    governor->setState(0.1, state.data(), rates.data(), cLocalSolverMode);
    governor->residual(inputs, emptyStateData, result.data(), cLocalSolverMode);
    const double speedDemand = 0.5 * (0.58 + initialDemand + 0.06);
    const double fuelRequest = 0.77 * 0.997 * speedDemand;
    // In the Padé realization the outlet is the inlet minus the normalized lag rate.
    const double exhaust = 955.0 - (700.0 * (1.0 - 0.56)) + (550.0 * 0.003);
    EXPECT_NEAR(result[0],
                (0.8 * 0.997 * (-0.299 + (1.3 * 0.62) + (0.5 * 0.003))) - ratedPower,
                1e-12);
    EXPECT_NEAR(result[1], (speedDemand - 0.58) / 0.025, 1e-12);
    EXPECT_NEAR(result[2], (fuelRequest - 0.04 + 0.23 - 0.62) / 0.05, 1e-12);
    EXPECT_NEAR(result[3], 0.01 / 0.4, 1e-12);
    EXPECT_NEAR(result[4], ((0.2 * exhaust) - 130.0) / 15.0, 1e-12);
    EXPECT_NEAR(result[5], ((0.8 * exhaust) + 130.0 - 900.0) / 2.5, 1e-12);
    EXPECT_NEAR(result[6], 55.0 / 450.0, 1e-12);
    EXPECT_NEAR(result[7], (0.58 - 0.62) / 0.2, 1e-12);
    EXPECT_NEAR(result[8], 0.04 / 0.1, 1e-12);
    EXPECT_NEAR(result[9], 120.0 * (fuelRequest - 0.41 - 0.02), 1e-12);
    EXPECT_NEAR(result[11], 600.0 * (0.61 - 0.59 - 0.015), 1e-12);
    EXPECT_NEAR(result[13], 300.0 * (0.58 - 0.57 - 0.01), 1e-12);
    // The forward difference of the Padé input contains a quadratic speed term.
    expectGovernorEquationConsistency(*governor, inputs, state, 1e-3);

    std::unique_ptr<CoreObject> copy(governor->clone());
    EXPECT_DOUBLE_EQ(copy->get("trate"), 100.0);
    EXPECT_DOUBLE_EQ(copy->get("ecr"), 0.02);
}

TEST(GovernorModelTests, Gast2aResetsTemperaturePIOnlyWhenCrossingIntoTheHotRegion)
{
    governors::GovernorGast2A governor;
    governor.set("ecr", 0.0);
    governor.set("etd", 0.0);
    governor.set("tcd", 0.0);
    governor.dynInitializeA(0.0, 0);
    governor.setRootOffset(0, cLocalSolverMode);
    IOdata fields;
    const IOdata inputs{1.0, 0.5};
    governor.dynInitializeB(inputs, {0.5}, fields);
    auto state = governor.getStates();
    const std::vector<double> rates(state.size(), 0.0);
    const auto speed = governor.findIndex("speed_governor", cLocalSolverMode);
    const auto temperature = governor.findIndex("thermocouple", cLocalSolverMode);
    const auto integral = governor.findIndex("temperature_integral", cLocalSolverMode);
    state[temperature] = 960.0;
    governor.setState(0.1, state.data(), rates.data(), cLocalSolverMode);
    std::array<double, 3> roots{};
    governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(roots[0], -5.0);
    governor.rootTrigger(0.1, inputs, {1, 0, 0}, cLocalSolverMode);
    EXPECT_DOUBLE_EQ(governor.getStates()[integral], state[integral]);
    governor.rootTrigger(0.1, inputs, {-1, 0, 0}, cLocalSolverMode);
    EXPECT_NEAR(governor.getStates()[integral], state[speed] + (3.3 * 5.0 / 450.0), 1e-12);
    governor.timestep(0.11, inputs, cLocalSolverMode);
    EXPECT_TRUE(std::isfinite(governor.getOutput()));

    governors::GovernorGast2A isochronous;
    isochronous.set("z", 0.0);
    isochronous.dynInitializeA(0.0, 0);
    isochronous.dynInitializeB(inputs, {0.5}, fields);
    std::vector<double> derivative(isochronous.getStates().size());
    isochronous.derivative({1.002, 0.5}, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[speed], -0.8, 1e-12);
}

TEST(GovernorModelTests, Gast2aInitialTemperatureThresholdAndSmallGovernorLead)
{
    governors::GovernorGast2A governor;
    governor.set("x", 1e-16);
    governor.set("af1", 0.0);
    governor.set("k4", 1.0);
    governor.set("k5", 0.0);
    governor.dynInitializeA(0.0, 0);
    IOdata fields;
    governor.dynInitializeB({1.0, 0.5}, {0.5}, fields);
    const auto& states = governor.getStates();
    const auto speed = governor.findIndex("speed_governor", cLocalSolverMode);
    const auto integral = governor.findIndex("temperature_integral", cLocalSolverMode);
    EXPECT_DOUBLE_EQ(states[governor.findIndex("thermocouple", cLocalSolverMode)],
                     governor.get("tc"));
    EXPECT_NEAR(states[integral], states[speed], 1e-12);
    std::vector<double> derivative(states.size());
    governor.derivative({0.9999, 0.5}, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[speed], 20.0 * 0.0001 / 0.05, 1e-12);

    // With held speed the unbounded Y lag crosses MAX, then the storage approaches MAX on X.
    governor.set("x", 0.01);
    governor.dynInitializeA(0.0, 0);
    governor.dynInitializeB({1.0, 0.5}, {0.5}, fields);
    const double initial = governor.getStates()[speed];
    const double drive = initial + 1.0;
    const double limit = governor.get("max");
    const double hit = 0.05 * std::log((drive - initial - 0.2) / (drive - limit));
    ASSERT_GT(hit, 0.0);
    ASSERT_LT(hit, 0.05);
    const double atHit = drive + ((initial - drive) * std::exp(-hit / 0.05));
    const double atEnd = limit + ((atHit - limit) * std::exp(-(0.05 - hit) / 0.01));
    governor.timestep(0.05, {0.95, 0.5}, cLocalSolverMode);
    EXPECT_NEAR(governor.getStates()[speed], atEnd, 1e-10);
    governor.timestep(0.1, {1.0, 0.5}, cLocalSolverMode);
    EXPECT_NEAR(governor.getStates()[speed], initial + ((atEnd - initial) * std::exp(-1.0)), 1e-8);
}

TEST(GovernorModelTests, Tgov3FastValveFlowAndPressureLimitMatchReference)
{
    governors::GovernorTgov3 governor;
    governor.set("t1", 0.0);
    governor.set("t2", 0.0);
    governor.set("fast_valve_time", 1.0);
    governor.dynInitializeA(0.0, 0);
    IOdata fields;
    const IOdata inputs{1.0, 0.6};
    governor.dynInitializeB(inputs, {0.6}, fields);
    ASSERT_EQ(governor.getStates().size(), 5U);
    const auto valve = governor.findIndex("valve", cLocalSolverMode);
    const auto reheater = governor.findIndex("reheater", cLocalSolverMode);
    const auto crossover = governor.findIndex("crossover", cLocalSolverMode);
    std::vector<double> result(5, 0.0);
    governor.residual(inputs, emptyStateData, result.data(), cLocalSolverMode);
    for (const auto value : result) {
        EXPECT_NEAR(value, 0.0, 1e-12);
    }

    const double closedFlow = std::exp(-5.28107);
    // Advance the local clock into the closed interval; local calls use the stored state and time.
    governor.timestep(1.5, inputs, cLocalSolverMode);
    EXPECT_NEAR(governor.getOutput(), 0.6 + (0.5 * 0.6 * (closedFlow - 1.0)), 1e-12);
    governor.residual(inputs, emptyStateData, result.data(), cLocalSolverMode);
    EXPECT_NEAR(result[0], 0.0, 1e-12);
    EXPECT_NEAR(result[reheater], 0.6 * (1.0 - closedFlow) / 7.0, 1e-12);
    EXPECT_NEAR(result[crossover], 0.6 * (closedFlow - 1.0) / 0.6, 1e-12);
    MatrixDataSparse<double> matrix;
    governor.jacobianElements(inputs, emptyStateData, matrix, {5, 6}, cLocalSolverMode);
    EXPECT_NEAR(matrix.at(0, reheater), 0.5 * closedFlow, 1e-12);
    EXPECT_NEAR(matrix.at(valve, 5), -100.0, 1e-12);

    governor.derivative({0.99, 0.6}, emptyStateData, result.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(result[valve], 0.1);
    governor.derivative({1.01, 0.6}, emptyStateData, result.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(result[valve], -0.2);
    auto state = governor.getStates();
    state[reheater] = 1.0;
    const std::vector<double> rates(5, 0.0);
    governor.setState(1.5, state.data(), rates.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, result.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(result[reheater], 0.0);
    governor.setState(7.1, state.data(), rates.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, result.data(), cLocalSolverMode);
    EXPECT_NEAR(result[reheater], -0.4 / 7.0, 1e-12);
    EXPECT_THROW(governor.set("t1", 0.2), InvalidParameterValue);
    for (const double limit : {0.0, 1.0}) {
        state[valve] = limit;
        governor.setState(7.1, state.data(), rates.data(), cLocalSolverMode);
        const double outwardCommand = limit == 1.0 ? 1.1 : -0.1;
        governor.derivative({1.0, outwardCommand}, emptyStateData, result.data(), cLocalSolverMode);
        EXPECT_DOUBLE_EQ(result[valve], 0.0);
        governor.derivative(inputs, emptyStateData, result.data(), cLocalSolverMode);
        EXPECT_DOUBLE_EQ(result[valve], limit == 1.0 ? -0.2 : 0.1);

        state[valve] = limit == 1.0 ? 0.999 : 0.001;
        governor.setState(7.1, state.data(), rates.data(), cLocalSolverMode);
        StateData euler;
        euler.eulerStep = 0.1;
        governor.derivative({1.0, outwardCommand}, euler, result.data(), cLocalSolverMode);
        EXPECT_NEAR(std::fma(euler.eulerStep, result[valve], state[valve]), limit, 1e-12);
    }
}

TEST(GovernorModelTests, Tgov3InstantaneousClosureAtInitializationHasConsistentStates)
{
    governors::GovernorTgov3 governor;
    governor.set("ta", 0.0);
    governor.set("fast_valve_time", 2.0);
    governor.dynInitializeA(2.0, 0);
    IOdata fields;
    const IOdata inputs{1.0, 0.6};
    governor.dynInitializeB(inputs, {0.6}, fields);
    const double outlet = 0.6 * std::exp(-5.28107);
    EXPECT_NEAR(governor.getOutput(), (0.2 * 0.6) + (0.5 * outlet) + (0.3 * 0.6), 1e-13);
    std::vector<double> result(governor.getStates().size());
    governor.residual(inputs, emptyStateData, result.data(), cLocalSolverMode);
    for (const double value : result) {
        EXPECT_NEAR(value, 0.0, 1e-13);
    }
}

TEST(GovernorModelTests, Tgov3SpeedFeedbackAndSteamStagesMatchBlockDiagram)
{
    governors::GovernorTgov3 governor;
    governor.set("k", 2.0);
    governor.set("t1", 0.4);
    governor.set("t2", 0.1);
    governor.set("k2", 0.4);
    governor.set("k3", 0.2);
    governor.set("ta", 0.5);
    governor.set("tb", 1.0);
    governor.set("tc", 2.0);
    governor.set("fast_valve_time", 1.0);
    governor.dynInitializeA(0.0, 0);
    IOdata fields;
    governor.dynInitializeB({0.99, 0.45}, {0.4}, fields);
    EXPECT_EQ(governor.solverStateNames(),
              (stringVec{"pmech", "valve", "bowl", "reheater", "crossover", "speed_lag"}));
    // Initial stage flow = 0.4/(0.2+0.4+0.2), with the speed lag already at equilibrium.
    ASSERT_EQ(governor.getStates().size(), 6U);
    for (int i = 1; i <= 4; ++i) {
        EXPECT_NEAR(governor.getStates()[i], 0.5, 1e-13);
    }
    EXPECT_NEAR(governor.getStates()[5], 0.01, 1e-13);
    std::vector<double> initialResidual(6);
    governor.residual({0.99, 0.45}, emptyStateData, initialResidual.data(), cLocalSolverMode);
    for (const double value : initialResidual) {
        EXPECT_NEAR(value, 0.0, 1e-13);
    }
    const IOdata inputs{1.002, 0.46};
    const std::vector<double> state{0.4, 0.48, 0.46, 0.52, 0.4, 0.004};
    const std::vector<double> rates(6);
    expectGovernorEquationConsistency(governor, inputs, state);
    // The intercept valve passes through half travel at 1.25 s and again at 2.5 s.
    const double closed = std::exp(-5.28107);
    const double halfOpen = 1.0 - std::exp(-5.28107 / 2.0) + closed;
    for (const auto& [time, flow] :
         std::initializer_list<std::pair<double, double>>{{0.0, 1.0},
                                                          {1.25, halfOpen},
                                                          {1.5, closed},
                                                          {2.0, closed},
                                                          {2.5, halfOpen},
                                                          {3.0, 1.0}}) {
        SCOPED_TRACE(time);
        const double outlet = flow * 0.52;
        std::vector<double> result(6);
        governor.residual(inputs,
                          StateData(time, state.data(), rates.data()),
                          result.data(),
                          cDaeSolverMode);
        EXPECT_NEAR(result[0], (0.2 * 0.46) + (0.4 * outlet) + (0.2 * 0.4) - 0.4, 1e-13);
        EXPECT_NEAR(result[1], 0.075, 1e-13);
        EXPECT_NEAR(result[2], 0.05, 1e-13);
        EXPECT_NEAR(result[3], (0.46 - outlet) / 7.0, 1e-13);
        EXPECT_NEAR(result[4], (outlet - 0.4) / 0.6, 1e-13);
        EXPECT_NEAR(result[5], -0.015, 1e-13);
    }
}

namespace {
void configureWsieg1(governors::GovernorWsieg1& governor)
{
    governor.set("k", 10.0);
    governor.set("t1", 0.5);
    governor.set("t2", 0.1);
    governor.set("t3", 0.2);
    governor.set("uo", 0.5);
    governor.set("uc", -0.5);
    governor.set("pmax", 1.5);
    governor.set("pmin", 0.1);
    governor.set("db1", 0.0);
    for (int i = 1; i <= 8; ++i) {
        governor.set("k" + std::to_string(i), 0.0);
    }
    for (const auto& [name, value] : {std::pair{"k1", 0.3},
                                      {"k3", 0.2},
                                      {"k5", 0.4},
                                      {"k7", 0.1},
                                      {"t4", 0.4},
                                      {"t5", 0.6},
                                      {"t6", 0.0},
                                      {"t7", 0.8}}) {
        governor.set(name, value);
    }
    const std::array gate{0.0, 0.25, 0.5, 0.75, 1.0};
    const std::array power{0.0, 0.2, 0.45, 0.7, 1.0};
    for (int i = 0; i < 5; ++i) {
        governor.set("gv" + std::to_string(i + 1), gate[i]);
        governor.set("pgv" + std::to_string(i + 1), power[i]);
    }
}
void configureWehgov(governors::GovernorWehgov& governor)
{
    for (const auto& [name, value] : {std::pair{"feedback", 0.0},
                                      {"rpermgate", 0.05},
                                      {"rpermpe", 0.05},
                                      {"tpe", 0.1},
                                      {"kp", 2.0},
                                      {"ki", 0.2},
                                      {"kd", 0.1},
                                      {"td", 0.05},
                                      {"tp", 0.1},
                                      {"tdv", 0.1},
                                      {"tg", 0.2},
                                      {"gtmxop", 0.1},
                                      {"gtmxcl", -0.1},
                                      {"gmax", 1.0},
                                      {"gmin", 0.1},
                                      {"dturb", 0.2},
                                      {"tw", 1.0},
                                      {"speeddeadband", 0.0},
                                      {"dpv", 0.05},
                                      {"dicn", 0.1}}) {
        governor.set(name, value);
    }
    for (int i = 0; i < 5; ++i) {
        governor.set("gate" + std::to_string(i + 1), 0.25 * i);
        governor.set("flowg" + std::to_string(i + 1), 0.25 * i);
    }
    for (int i = 0; i < 10; ++i) {
        governor.set("flowp" + std::to_string(i + 1), i / 9.0);
        governor.set("pmech" + std::to_string(i + 1), i / 9.0);
    }
}
}  // namespace

TEST(GovernorModelTests, Wsieg1MatchesValveCurveAndSteamEquations)
{
    governors::GovernorWsieg1 governor;
    configureWsieg1(governor);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.65, 0.6};
    IOdata fields;
    governor.dynInitializeB(inputs, {0.6}, fields);
    ASSERT_EQ(governor.getStates().size(), 8U);
    EXPECT_NEAR(governor.getStates()[governor.findIndex("valve", cLocalSolverMode)], 0.65, 1e-12);
    EXPECT_NEAR(governor.getOutput(), 0.6, 1e-12);
    std::vector<double> equilibrium(8, 0.0);
    governor.residual(inputs, emptyStateData, equilibrium.data(), cLocalSolverMode);
    for (double value : equilibrium) {
        EXPECT_NEAR(value, 0.0, 1e-12);
    }
    std::vector<double> states{0.58, 0.0, 0.02, 0.7, 0.5, 0.6, 0.6, 0.65};
    std::vector<double> rates(8, 0.0);
    std::vector<double> stateRates(8, 0.0);
    inputs[0] = 0.99;
    governor.setState(0.0, states.data(), stateRates.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
    EXPECT_NEAR(rates[2], -0.02, 1e-12);
    EXPECT_NEAR(rates[3], 0.5, 1e-12);
    EXPECT_NEAR(rates[4], 0.375, 1e-12);
    EXPECT_NEAR(rates[5], -1.0 / 6.0, 1e-12);
    EXPECT_DOUBLE_EQ(rates[6], 0.0);
    EXPECT_NEAR(rates[7], -0.0625, 1e-12);
    expectGovernorDaeJacobian(governor, inputs, states, 0.7);
}
TEST(GovernorModelTests, Wsieg1SupportsDeadbandCrossCompoundAndBlocking)
{
    governors::GovernorWsieg1 governor;
    configureWsieg1(governor);
    governor.set("db1", 0.02);
    governor.set("t1", 0.0);
    governor.set("t2", 0.0);
    governor.set("iblock", 1.0);
    governor.set("pmin", 0.0);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.65, 0.6};
    IOdata fields;
    governor.dynInitializeB(inputs, {0.6}, fields);
    EXPECT_NEAR(governor.get("pmin"), 0.65, 1e-12);
    inputs[0] = 0.99;
    std::vector<double> rates(8, 0.0);
    governor.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
    EXPECT_NEAR(rates[3], 0.0, 1e-12);
    inputs[0] = 0.97;
    governor.timestep(0.2, inputs, cLocalSolverMode);
    EXPECT_GT(governor.getStates()[governor.findIndex("valve", cLocalSolverMode)], 0.65);
    inputs[0] = 1.1;
    governor.timestep(2.0, inputs, cLocalSolverMode);
    EXPECT_GE(governor.getStates()[governor.findIndex("valve", cLocalSolverMode)],
              governor.get("pmin"));

    governors::GovernorWsieg1 cross;
    configureWsieg1(cross);
    for (int i = 1; i <= 8; ++i) {
        cross.set("k" + std::to_string(i), 0.0);
    }
    cross.set("k1", 0.6);
    cross.set("k2", 0.4);
    cross.dynInitializeA(0.0, 0);
    cross.setOutputInitializationTarget(1, 0.4);
    cross.dynInitializeB({1.0, kNullVal, 0.6}, {0.6}, fields);
    EXPECT_NEAR(cross.getOutput(0), 0.6, 1e-12);
    EXPECT_NEAR(cross.getOutput(1), 0.4, 1e-12);
    EXPECT_THROW(cross.setOutputInitializationTarget(1, 0.5), InvalidParameterValue);
    governors::GovernorWsieg1 unsupported;
    unsupported.set("db2", -0.01);
    EXPECT_THROW(unsupported.dynInitializeA(0.0, 0), InvalidParameterValue);

    governors::GovernorWsieg1 padded;
    configureWsieg1(padded);
    padded.set("gv2", 1.0);
    padded.set("pgv2", 1.0);
    for (int i = 3; i <= 5; ++i) {
        padded.set("gv" + std::to_string(i), 0.0);
        padded.set("pgv" + std::to_string(i), 0.0);
    }
    padded.dynInitializeA(0.0, 0);
    padded.dynInitializeB({1.0, kNullVal, 0.6}, {0.6}, fields);
    EXPECT_NEAR(padded.getOutput(), 0.6, 1e-12);
    EXPECT_NEAR(padded.getStates()[3], 0.6, 1e-12);
}
TEST(GovernorModelTests, WehgovMatchesPidServoAndHydraulicEquations)
{
    governors::GovernorWehgov governor;
    configureWehgov(governor);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.6, 0.55};
    IOdata fields;
    governor.dynInitializeB(inputs, {0.6}, fields);
    ASSERT_EQ(governor.getStates().size(), 8U);
    EXPECT_NEAR(governor.getStates()[governor.findIndex("gate", cLocalSolverMode)], 0.6, 1e-12);
    std::vector<double> residual(8, 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (double value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-12);
    }
    auto states = governor.getStates();
    states[7] = 0.66;
    std::vector<double> stateRates(8, 0.0);
    std::vector<double> rates(8, 0.0);
    governor.setState(0.0, states.data(), stateRates.data(), cLocalSolverMode);
    inputs[0] = 1.02;
    governor.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
    EXPECT_NEAR(rates[2], -0.004, 1e-12);
    EXPECT_NEAR(rates[3], -0.4, 1e-12);
    EXPECT_NEAR(rates[4], -0.8, 1e-12);
    EXPECT_NEAR(rates[7], -0.21, 1e-12);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    EXPECT_NEAR(residual[0], 0.7962 - 0.6, 1e-12);
    expectGovernorEquationConsistency(governor, inputs, states, 3e-5);
}
TEST(GovernorModelTests, WehgovHandlesGateFeedbackBypassesAndCurvePadding)
{
    governors::GovernorWehgov governor;
    configureWehgov(governor);
    governor.set("feedback", 1.0);
    governor.set("tpe", 0.0);
    governor.set("tp", 0.0);
    governor.set("td", 0.0);
    governor.set("kd", 0.0);
    for (int i = 2; i <= 5; ++i) {
        governor.set("gate" + std::to_string(i), 1.0);
        governor.set("flowg" + std::to_string(i), 1.0);
    }
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.6, 0.55};
    IOdata fields;
    governor.dynInitializeB(inputs, {0.6}, fields);
    std::vector<double> residual(8, 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (double value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-12);
    }
    expectGovernorEquationConsistency(governor, inputs, governor.getStates(), 3e-5);
    inputs[1] += 0.005;
    governor.timestep(0.2, inputs, cLocalSolverMode);
    EXPECT_GT(governor.getStates()[governor.findIndex("gate", cLocalSolverMode)], 0.6);
    EXPECT_LE(governor.getStates()[governor.findIndex("distribution", cLocalSolverMode)],
              (governor.get("gtmxop") * governor.get("tg")) + 1e-12);
    governors::GovernorWehgov invalid;
    configureWehgov(invalid);
    invalid.set("gate2", -1.0);
    EXPECT_THROW(invalid.dynInitializeA(0.0, 0), InvalidParameterValue);
}
TEST(GovernorModelTests, WehgovSolvesPidFeedbackAcrossBothDeadbandBranches)
{
    governors::GovernorWehgov governor;
    configureWehgov(governor);
    governor.set("feedback", 1.0);
    governor.set("speeddeadband", 0.01);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.6, 0.55};
    IOdata fields;
    governor.dynInitializeB(inputs, {0.6}, fields);
    const auto states = governor.getStates();
    for (double step : {-0.03, 0.0, 0.03}) {
        SCOPED_TRACE(step);
        inputs[1] = 0.6 + step;
        std::vector<double> rates(8, 0.0);
        governor.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        // e + 0.05*(2 + 0.1/0.05)*deadzone(e) = step.
        // Outside the deadband, deadzone(e) = (step - sign(step)*0.01)/1.2.
        const double error = step == 0.0 ? 0.0 : (step - std::copysign(0.01, step)) / 1.2;
        EXPECT_NEAR(rates[2], 0.2 * error, 1e-12);
        EXPECT_NEAR(rates[3], error / 0.05, 1e-12);
        EXPECT_NEAR(rates[4], 4.0 * error / 0.1, 1e-12);
        expectGovernorEquationConsistency(governor, inputs, states, 3e-5);
    }
}

TEST(GovernorModelTests, Wsieg1BacklashRetainsReversalHistoryAndAnalyticJacobians)
{
    governors::GovernorWsieg1 governor;
    configureWsieg1(governor);
    governor.set("t1", 0.0);
    governor.set("t2", 0.0);
    governor.set("db2", 0.05);
    for (int i = 1; i <= 8; ++i) {
        governor.set("k" + std::to_string(i), i == 1 ? 1.0 : 0.0);
    }
    for (int i = 1; i <= 5; ++i) {
        governor.set("gv" + std::to_string(i), 0.25 * (i - 1));
        governor.set("pgv" + std::to_string(i), 0.25 * (i - 1));
    }
    for (int i = 4; i <= 7; ++i) {
        governor.set("t" + std::to_string(i), 0.0);
    }
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.6, 0.6};
    IOdata fields;
    governor.dynInitializeB(inputs, {0.6}, fields);
    ASSERT_EQ(governor.rootSize(cLocalSolverMode), 7U);
    struct Checkpoint {
        double valve, reference, power;
        int direction;
    };
    // Backlash width is measured on each side of the retained output. A
    // reversal holds the power until the valve travels through the full 2*DB2 band.
    const std::array checkpoints{
        Checkpoint{.valve = 0.63, .reference = 0.65, .power = 0.6, .direction = 0},
        Checkpoint{.valve = 0.68, .reference = 0.8, .power = 0.63, .direction = 1},
        Checkpoint{.valve = 0.72, .reference = 0.9, .power = 0.67, .direction = 1},
        Checkpoint{.valve = 0.72, .reference = 0.5, .power = 0.67, .direction = 0},
        Checkpoint{.valve = 0.70, .reference = 0.5, .power = 0.67, .direction = 0},
        Checkpoint{.valve = 0.64, .reference = 0.5, .power = 0.67, .direction = 0},
        Checkpoint{.valve = 0.61, .reference = 0.5, .power = 0.66, .direction = -1},
        Checkpoint{.valve = 0.57, .reference = 0.4, .power = 0.62, .direction = -1},
        Checkpoint{.valve = 0.57, .reference = 0.9, .power = 0.62, .direction = 0},
        Checkpoint{.valve = 0.60, .reference = 0.9, .power = 0.62, .direction = 0},
        Checkpoint{.valve = 0.69, .reference = 0.9, .power = 0.64, .direction = 1}};
    for (const auto& checkpoint : checkpoints) {
        SCOPED_TRACE(checkpoint.valve);
        SCOPED_TRACE(checkpoint.reference);
        auto states = governor.getStates();
        states[3] = checkpoint.valve;
        std::vector<double> stateRates(states.size(), 0.0);
        std::vector<double> rates(states.size(), 0.0);
        std::vector<double> output(states.size(), 0.0);
        inputs[1] = checkpoint.reference;
        governor.setState(0.0, states.data(), stateRates.data(), cLocalSolverMode);
        governor.rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
        governor.algebraicUpdate(inputs, emptyStateData, output.data(), cLocalSolverMode, 1.0);
        EXPECT_NEAR(output[0], checkpoint.power, 1e-12);
        governor.derivative(inputs, emptyStateData, rates.data(), cLocalSolverMode);
        EXPECT_NEAR(rates[3],
                    std::clamp((checkpoint.reference - checkpoint.power) / 0.2, -0.5, 0.5),
                    1e-12);
        const auto* memory = governor.getModelDescription().findLocal("held_valve");
        const auto* direction = governor.getModelDescription().findLocal("backlash_direction");
        ASSERT_NE(memory, nullptr);
        ASSERT_NE(direction, nullptr);
        EXPECT_EQ(std::get<std::int64_t>(direction->value(governor)), checkpoint.direction);
        const auto savedMemory = memory->value(governor);
        const auto savedDirection = direction->value(governor);
        auto jacobianStates = states;
        const double held = std::get<double>(savedMemory);
        if (checkpoint.direction == 0 && std::abs(std::abs(states[3] - held) - 0.05) < 1e-6) {
            // Probe the held branch away from its nondifferentiable contact.
            jacobianStates[3] += std::copysign(1e-4, held - states[3]);
        }
        expectGovernorDaeJacobian(governor, inputs, jacobianStates, 0.7);
        EXPECT_EQ(memory->value(governor), savedMemory);
        EXPECT_EQ(direction->value(governor), savedDirection);
    }
    const auto saved = ModelFieldSnapshot::capture(governor, FieldSnapshotLevel::LOCAL_STATE);
    const auto savedStates = governor.getStates();
    governor.timestep(0.2, {1.0, 0.2, 0.6}, cLocalSolverMode);
    saved.restore(governor);
    std::vector<double> stateRates(savedStates.size(), 0.0);
    std::vector<double> output(savedStates.size(), 0.0);
    governor.setState(0.0, savedStates.data(), stateRates.data(), cLocalSolverMode);
    governor.algebraicUpdate(inputs, emptyStateData, output.data(), cLocalSolverMode, 1.0);
    EXPECT_NEAR(output[0], 0.64, 1e-12);
}

TEST(GovernorModelTests, WehgovInitializesClosesAndRestartsAtZeroFlow)
{
    governors::GovernorWehgov governor;
    configureWehgov(governor);
    governor.set("gmin", 0.0);
    governor.set("dturb", 0.0);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.0, 0.0};
    IOdata fields;
    governor.setRootOffset(0, cLocalSolverMode);
    ASSERT_NO_THROW(governor.dynInitializeB(inputs, {0.0}, fields));
    ASSERT_EQ(governor.rootSize(cLocalSolverMode), 8U);
    std::vector<double> residual(8, 0.0);
    std::vector<double> roots(8, 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (double value : residual) {
        EXPECT_DOUBLE_EQ(value, 0.0);
    }
    expectGovernorDaeJacobian(governor, inputs, governor.getStates(), 0.7);
    governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
    EXPECT_LT(roots.back(), 0.0);
    inputs[1] = 0.5;
    governor.timestep(1.0, inputs, cLocalSolverMode);
    EXPECT_GT(governor.getStates()[6], 0.01);
    EXPECT_GT(governor.getStates()[7], 0.0);
    EXPECT_GT(governor.getOutput(), 0.0);
    inputs[1] = -0.5;
    governor.timestep(5.0, inputs, cLocalSolverMode);
    EXPECT_NEAR(governor.getStates()[6], 0.0, 1e-12);
    EXPECT_DOUBLE_EQ(governor.getStates()[7], 0.0);
    EXPECT_DOUBLE_EQ(governor.getOutput(), 0.0);
    inputs[1] = 0.5;
    governor.timestep(8.0, inputs, cLocalSolverMode);
    EXPECT_GT(governor.getStates()[7], 0.0);
    EXPECT_GT(governor.getOutput(), 0.0);
    EXPECT_TRUE(std::ranges::all_of(governor.getStates(),
                                    [](double value) { return std::isfinite(value); }));
}

TEST(GovernorModelTests, WehgovIntegratesFastWaterDynamicsAtSmallPositiveGate)
{
    governors::GovernorWehgov governor;
    configureWehgov(governor);
    governor.set("gmin", 0.0);
    governor.set("dturb", 0.0);
    governor.set("ki", 0.0);
    governor.set("kd", 0.0);
    governor.set("kp", 0.0);
    governor.dynInitializeA(0.0, 0);
    constexpr double gate = 1e-5;
    constexpr double initialWater = 0.005;
    constexpr double interval = 0.002;
    IOdata inputs{1.0, gate, gate};
    IOdata fields;
    governor.dynInitializeB(inputs, {gate}, fields);
    auto states = governor.getStates();
    states[7] = initialWater;
    std::vector<double> stateRates(8, 0.0);
    governor.setState(0.0, states.data(), stateRates.data(), cLocalSolverMode);
    governor.timestep(interval, inputs, cLocalSolverMode);
    const double response = std::tanh(interval / gate);  // TW=1 in this fixture.
    const double expected =
        gate * (initialWater + (gate * response)) / (gate + (initialWater * response));
    EXPECT_NEAR(governor.getStates()[7], expected, 1e-12);
    EXPECT_NEAR(governor.getStates()[6], gate, 1e-12);
    EXPECT_TRUE(std::isfinite(governor.getOutput()));
}

TEST(GovernorModelTests, IeeeG1AuxiliaryReferencePreservesDefaultAndConvertsUnits)
{
    governors::GovernorIeeeG1 governor;
    configureIeeeG1(governor);
    governor.dynInitializeA(0.0, 0);
    governor.setOutputInitializationTarget(governors::GovernorIeeeG1::lpOutput, 0.3);
    IOdata inputs{1.0, 1.0};
    IOdata fieldSet;
    governor.dynInitializeB(inputs, {0.7}, fieldSet);
    const auto valve = governor.findIndex("valve", cLocalSolverMode);
    std::vector<double> derivative(governor.getStates().size(), 0.0);
    ASSERT_LT(valve, derivative.size());
    EXPECT_DOUBLE_EQ(governor.get("paux"), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[valve], 0.0, 1e-14);

    governor.set("paux", 1.0, units::MW);
    EXPECT_DOUBLE_EQ(governor.get("paux"), 0.01);
    EXPECT_DOUBLE_EQ(governor.get("paux", units::MW), 1.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[valve], 0.1, 1e-14);
    std::unique_ptr<governors::GovernorIeeeG1> copy(
        static_cast<governors::GovernorIeeeG1*>(governor.clone()));
    EXPECT_DOUBLE_EQ(copy->get("paux"), 0.01);
    governor.set("paux", 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[valve], 0.0, 1e-14);
    EXPECT_THROW(governor.set("paux", std::numeric_limits<double>::quiet_NaN()),
                 InvalidParameterValue);
}

TEST(GovernorModelTests, IeeeG1MatchesAndesInitializationAndPerturbedEquations)
{
    governors::GovernorIeeeG1 governor;
    configureIeeeG1(governor);
    governor.dynInitializeA(0.0, 0);
    governor.setOutputInitializationTarget(governors::GovernorIeeeG1::lpOutput, 0.3);

    IOdata inputs{1.0, 0.7};
    IOdata desiredOutput{0.7};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, desiredOutput, fieldSet);

    // Frozen ANDES initializes the lead-lag state to zero and the valve and
    // all non-bypassed turbine stages to tm0 + tm02. T5=0 is an exact bypass.
    const auto& initialized = governor.getStates();
    const std::vector<double> expectedInitial{0.7, 0.3, 0.0, 1.0, 1.0, 1.0, 1.0};
    ASSERT_EQ(initialized.size(), expectedInitial.size());
    for (std::size_t index = 0; index < expectedInitial.size(); ++index) {
        EXPECT_NEAR(initialized[index], expectedInitial[index], 1e-14) << index;
    }
    EXPECT_DOUBLE_EQ(fieldSet[govpSetInLocation], 1.0);

    // Local order is [PHP, PLP, LL_x, valve, L4, L6, L7]. These references
    // are a direct evaluation of frozen ANDES IEEEG1 away from equilibrium.
    std::vector<double> state{0.69, 0.31, 0.02, 0.90, 0.85, 0.80, 0.75};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    inputs[govOmegaInLocation] = 0.99;

    std::vector<double> derivative(state.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[2], -0.05, 1e-14);
    EXPECT_NEAR(derivative[3], 0.30, 1e-14);
    EXPECT_NEAR(derivative[4], 0.125, 1e-14);
    EXPECT_NEAR(derivative[5], 0.10, 1e-14);
    EXPECT_NEAR(derivative[6], 0.25, 1e-14);

    std::vector<double> residual(state.size(), 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    EXPECT_NEAR(residual[0], -0.11, 1e-14);
    EXPECT_NEAR(residual[1], -0.0625, 1e-14);
    for (std::size_t index = 2; index < state.size(); ++index) {
        EXPECT_NEAR(residual[index], derivative[index], 1e-14) << index;
    }
}

TEST(GovernorModelTests, IeeeG2MatchesOpenIpslBlockDiagramAndJacobian)
{
    governors::GovernorIeeeG2 governor;
    configureIeeeG2(governor);
    EXPECT_DOUBLE_EQ(governor.get("t4"), 1.5);
    governor.dynInitializeA(0.0, 0);

    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB({1.0, 0.8}, {0.8}, fieldSet);
    const auto& initialized = governor.getStates();
    ASSERT_EQ(initialized.size(), 4U);
    EXPECT_DOUBLE_EQ(initialized[0], 0.8);
    EXPECT_DOUBLE_EQ(initialized[1], 0.0);
    EXPECT_DOUBLE_EQ(initialized[2], 0.0);
    EXPECT_DOUBLE_EQ(initialized[3], 0.8);
    EXPECT_DOUBLE_EQ(fieldSet[govpSetInLocation], 0.8);

    const std::vector<double> state{0.78, 0.02, 0.01, 0.75};
    const std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    const IOdata inputs{0.99, 0.8};
    std::vector<double> derivative(state.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], -0.0002, 1e-14);
    EXPECT_NEAR(derivative[2], 0.37, 1e-14);
    EXPECT_NEAR(derivative[3], 0.08, 1e-14);

    std::vector<double> residual(state.size(), 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    EXPECT_NEAR(residual[0], -0.15, 1e-14);
    for (std::size_t index = 1; index < state.size(); ++index) {
        EXPECT_NEAR(residual[index], derivative[index], 1e-14);
    }
    expectGovernorEquationConsistency(governor, inputs, state);
}

TEST(GovernorModelTests, IeeeG1AdjustsInitialUpperLimitByDefault)
{
    governors::GovernorIeeeG1 governor;
    configureIeeeG1(governor);
    governor.dynInitializeA(0.0, 0);
    governor.setOutputInitializationTarget(governors::GovernorIeeeG1::lpOutput, 0.39);

    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB({1.0, 0.0}, {0.91}, fieldSet);

    // HP and LP fractions are 0.7 and 0.3, so these targets initialize the
    // total valve position at 1.3, above the entered PMAX of 1.2.
    EXPECT_DOUBLE_EQ(governor.get("pmax"), 1.3);
    EXPECT_DOUBLE_EQ(fieldSet[govpSetInLocation], 1.3);
    // The public state vector contains the two algebraic outputs first,
    // followed by the differential states; the valve is therefore index 3.
    EXPECT_DOUBLE_EQ(governor.getStates()[3], 1.3);

    governor.setRootOffset(0, cLocalSolverMode);
    std::array<double, 2> roots{};
    governor.rootTest({1.0, 0.0}, emptyStateData, roots.data(), cLocalSolverMode);
    // The corrected PMAX starts on the active position branch with an
    // outward unconstrained valve request.
    EXPECT_GT(roots[0], 0.0);
    EXPECT_LT(roots[1], 0.0);

    const auto state = governor.getStates();
    std::vector<double> derivative(state.size(), 0.0);
    std::vector<double> residual(state.size(), 0.0);
    governor.derivative({1.0, 0.0}, emptyStateData, derivative.data(), cLocalSolverMode);
    governor.residual({1.0, 0.0}, emptyStateData, residual.data(), cLocalSolverMode);
    for (std::size_t index = 0; index < state.size(); ++index) {
        EXPECT_NEAR(derivative[index], 0.0, 1e-12) << index;
        EXPECT_NEAR(residual[index], 0.0, 1e-12) << index;
    }
    // The exact PMAX point is a limiter switching surface. Check the DAE
    // Jacobian on its smooth interior side, then separately verify the
    // boundary's root and small-signal behavior above.
    auto jacobianState = state;
    jacobianState[3] -= 1e-3;
    expectGovernorDaeJacobian(governor, {1.0, 0.0}, jacobianState, 1.0);

    // Ten times the default relative tolerance on either side should remain
    // a smooth small-signal response, with both root functions away from zero.
    for (const double speed : {1.0 - 1e-5, 1.0 + 1e-5}) {
        const IOdata perturbedInputs{speed, 0.0};
        governor.derivative(perturbedInputs, emptyStateData, derivative.data(), cLocalSolverMode);
        governor.rootTest(perturbedInputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_GT(roots[0], 0.0);
        EXPECT_LT(roots[1], 0.0);
        for (std::size_t index = 0; index < derivative.size(); ++index) {
            EXPECT_TRUE(std::isfinite(derivative[index])) << index;
            EXPECT_LT(std::abs(derivative[index]), 1e-3) << index;
        }
    }
}

TEST(GovernorModelTests, GovernorStrictInitialUpperLimitPolicyRejectsViolation)
{
    governors::GovernorIeeeG1 governor;
    configureIeeeG1(governor);
    governor.dynInitializeA(0.0, 1U << STRICT_GOVERNOR_LIMITS);
    governor.setOutputInitializationTarget(governors::GovernorIeeeG1::lpOutput, 0.39);

    IOdata fieldSet(2, 0.0);
    EXPECT_THROW(governor.dynInitializeB({1.0, 0.0}, {0.91}, fieldSet), InvalidParameterValue);
}

TEST(GovernorModelTests, HygovAdjustsInitialGateUpperLimitByDefault)
{
    governors::GovernorHygov governor;
    configureHygov(governor);
    governor.dynInitializeA(0.0, 0);

    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB({1.0, 0.0}, {1.2}, fieldSet);

    // At=1.2, h0=1, and qNL=0.08 produce an initial gate of 1.08,
    // above the entered GMAX of 0.9.
    EXPECT_DOUBLE_EQ(governor.get("gmax"), 1.08);
    EXPECT_DOUBLE_EQ(governor.getStates()[2], 1.08);

    governor.setRootOffset(0, cLocalSolverMode);
    std::array<double, 2> roots{};
    governor.rootTest({1.0, 0.0}, emptyStateData, roots.data(), cLocalSolverMode);
    // The corrected GMAX starts on the held branch with an outward rate.
    EXPECT_LT(roots[1], 0.0);
}

TEST(GovernorModelTests, HygovPositionLimitReleaseRootHasHysteresis)
{
    governors::GovernorHygov governor;
    configureHygov(governor);
    governor.dynInitializeA(0.0, 0);
    governor.setRootOffset(0, cLocalSolverMode);

    IOdata inputs{1.0, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {1.2}, fieldSet);
    std::vector<double> state = governor.getStates();
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);

    std::array<double, 2> roots{};
    governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
    EXPECT_LT(roots[1], 0.0);

    const double heldPositionRoot = roots[1];
    for (const double delta : {-1e-5, 1e-5}) {
        inputs[govOmegaInLocation] = 1.0 + delta;
        governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
        EXPECT_GT(roots[1] * heldPositionRoot, 0.0) << delta;
        EXPECT_GT(std::abs(roots[1]), 1e-5) << delta;
    }

    inputs[govOmegaInLocation] = 1.05;
    governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
    EXPECT_GT(roots[1], 0.0);
    governor.rootTrigger(0.0, inputs, {0, 1}, cLocalSolverMode);
    expectGovernorDaeJacobian(governor, inputs, governor.getStates(), 1.0);
}

TEST(GovernorModelTests, Tgov1VariantsMatchLeadLagAndDeadbandEquations)
{
    for (const std::string_view model : {"tgov1db", "tgov1n", "tgov1ndb"}) {
        SCOPED_TRACE(std::string(model));
        std::unique_ptr<CoreObject> object(
            CoreObjectFactory::instance()->createObject("governor", model));
        auto* governor = dynamic_cast<governors::GovernorTgov1Variant*>(object.get());
        ASSERT_NE(governor, nullptr);
        governor->set("r", 0.05);
        governor->set("t1", 0.2);
        governor->set("t2", 0.4);
        governor->set("t3", 2.0);
        governor->set("pmin", 0.0);
        governor->set("pmax", 1.2);
        governor->set("dt", 0.1);
        governor->set("dbl", -0.02);
        governor->set("dbu", 0.02);
        governor->set("paux", 0.01);
        governor->dynInitializeA(0.0, 0);
        IOdata input{1.0, 0.0};
        IOdata fieldSet(2, 0.0);
        governor->dynInitializeB(input, {0.5}, fieldSet);
        governor->set("paux", 0.02);
        ASSERT_EQ(governor->getStates().size(), 3U);
        EXPECT_NEAR(governor->getStates()[0], 0.5, 1e-14);
        input[govOmegaInLocation] = 1.03;
        input[govpSetInLocation] = fieldSet[govpSetInLocation];
        const std::vector<double> state{0.49, 0.52, 0.48};
        std::vector<double> zero(3, 0.0);
        std::vector<double> deriv(3, 0.0);
        std::vector<double> resid(3, 0.0);
        governor->setState(0.0, state.data(), zero.data(), cLocalSolverMode);
        governor->derivative(input, emptyStateData, deriv.data(), cLocalSolverMode);
        governor->residual(input, emptyStateData, resid.data(), cLocalSolverMode);
        const bool deadbandEnabled = model != "tgov1n";
        const double speedDeviation = deadbandEnabled ? 0.01 : 0.03;
        const double pauxGain = model == "tgov1db" ? 20.0 : 1.0;
        EXPECT_NEAR(deriv[1],
                    (fieldSet[govpSetInLocation] + (pauxGain * 0.01) - (20.0 * speedDeviation) -
                     0.52) /
                        0.2,
                    1e-12);
        EXPECT_NEAR(deriv[2], (0.52 - 0.48) / 2.0, 1e-12);
        EXPECT_NEAR(resid[0], 0.48 + (0.2 * (0.52 - 0.48)) - (0.1 * speedDeviation) - 0.49, 1e-12);
        EXPECT_NEAR(resid[1], deriv[1], 1e-12);
        EXPECT_NEAR(resid[2], deriv[2], 1e-12);
        expectGovernorEquationConsistency(*governor, input, state);
    }
}

TEST(GovernorModelTests, Tg2MatchesLeadLagAndLimitBranches)
{
    governors::GovernorTG2 governor;
    governor.set("r", 0.05);
    governor.set("t1", 0.2);
    governor.set("t2", 2.0);
    governor.set("pmin", 0.0);
    governor.set("pmax", 1.0);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.6}, fieldSet);
    EXPECT_NEAR(governor.getStates()[0], 0.6, 1e-14);
    EXPECT_NEAR(governor.getStates()[1], 0.0, 1e-14);
    inputs = {0.99, fieldSet[govpSetInLocation]};
    std::vector<double> state{0.62, 0.04};
    std::vector<double> zero(2, 0.0);
    std::vector<double> deriv(2, 0.0);
    std::vector<double> resid(2, 0.0);
    governor.setState(0.0, state.data(), zero.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, deriv.data(), cLocalSolverMode);
    governor.residual(inputs, emptyStateData, resid.data(), cLocalSolverMode);
    EXPECT_NEAR(deriv[1], ((20.0 * 0.01) - 0.04) / 2.0, 1e-12);
    EXPECT_NEAR(resid[0], 0.6 + 0.04 + (0.1 * (0.2 - 0.04)) - 0.62, 1e-12);
    expectGovernorEquationConsistency(governor, inputs, state);
    governor.set("deadbandenabled", 1.0);
    governor.set("dbl", -0.02);
    governor.set("dbu", 0.02);
    governor.residual(inputs, emptyStateData, resid.data(), cLocalSolverMode);
    EXPECT_NEAR(resid[0], 0.6 + 0.04 + (0.1 * (0.0 - 0.04)) - 0.62, 1e-12);
    expectGovernorEquationConsistency(governor, inputs, state);
    inputs[govOmegaInLocation] = 0.97;
    governor.residual(inputs, emptyStateData, resid.data(), cLocalSolverMode);
    EXPECT_NEAR(resid[0], 0.6 + 0.04 + (0.1 * (0.6 - 0.04)) - 0.62, 1e-12);
    governor.set("pmax", 0.64);
    EXPECT_NEAR(governor.get("pmax"), 0.64, 1e-14);
    governor.residual(inputs, emptyStateData, resid.data(), cLocalSolverMode);
    EXPECT_NEAR(resid[0], 0.64 - 0.62, 1e-12);
    expectGovernorEquationConsistency(governor, inputs, state);
}

TEST(GovernorModelTests, HygovDbAppliesDeadbandOnlyToController)
{
    governors::GovernorHygovDB governor;
    configureHygov(governor);
    governor.set("dbl", -0.02);
    governor.set("dbu", 0.02);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.4}, fieldSet);
    inputs = {1.01, fieldSet[govpSetInLocation]};
    std::vector<double> state{0.4, 0.01, 0.4, 0.41, 0.42};
    std::vector<double> zero(5, 0.0);
    std::vector<double> deriv(5, 0.0);
    std::vector<double> resid(5, 0.0);
    governor.setState(0.0, state.data(), zero.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, deriv.data(), cLocalSolverMode);
    governor.residual(inputs, emptyStateData, resid.data(), cLocalSolverMode);
    const double desiredGate = (0.01 / 0.3) + 0.4;
    EXPECT_NEAR(deriv[1], (fieldSet[1] - (0.05 * desiredGate) - 0.01) / 0.05, 1e-12);
    EXPECT_NEAR(deriv[2], 0.01, 1e-12);
    EXPECT_NEAR(deriv[3], (desiredGate - 0.41) / 0.5, 1e-12);
    const double head = (0.42 / 0.41) * (0.42 / 0.41);
    EXPECT_NEAR(resid[0], (1.2 * head * (0.42 - 0.08)) - (0.2 * 0.41 * 0.01) - 0.4, 1e-12);
    expectGovernorEquationConsistency(governor, inputs, state);
    inputs[govOmegaInLocation] = 1.03;
    governor.derivative(inputs, emptyStateData, deriv.data(), cLocalSolverMode);
    EXPECT_NEAR(deriv[1], (fieldSet[1] - 0.01 - (0.05 * desiredGate) - 0.01) / 0.05, 1e-12);
    expectGovernorEquationConsistency(governor, inputs, state);
}

TEST(GovernorModelTests, Hygov4MatchesWashoutServoAndWaterEquations)
{
    governors::GovernorHygov4 governor;
    governor.set("rperm", 0.1);
    governor.set("rtemp", 0.2);
    governor.set("uo", 0.3);
    governor.set("uc", -0.3);
    governor.set("pmax", 1.0);
    governor.set("pmin", 0.0);
    governor.set("tp", 0.4);
    governor.set("tg", 0.5);
    governor.set("tr", 2.0);
    governor.set("tw", 1.25);
    governor.set("at", 1.2);
    governor.set("dturb", 0.2);
    governor.set("hdam", 1.0);
    governor.set("qnl", 0.08);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.4}, fieldSet);
    const double initialFlow = 0.08 + (0.4 / 1.2);
    EXPECT_NEAR(governor.getStates()[1], initialFlow, 1e-12);
    EXPECT_NEAR(fieldSet[1], 0.1 * initialFlow, 1e-12);
    inputs = {1.01, 0.4};
    std::vector<double> state{0.41, 0.42, 0.40, 0.03, 0.43};
    std::vector<double> zero(5, 0.0);
    std::vector<double> deriv(5, 0.0);
    std::vector<double> resid(5, 0.0);
    governor.setState(0.0, state.data(), zero.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, deriv.data(), cLocalSolverMode);
    governor.residual(inputs, emptyStateData, resid.data(), cLocalSolverMode);
    const double head = (0.43 / 0.42) * (0.43 / 0.42);
    EXPECT_NEAR(deriv[1], 0.03 / 0.5, 1e-12);
    EXPECT_NEAR(deriv[2], (0.42 - 0.40) / 2.0, 1e-12);
    EXPECT_NEAR(deriv[3],
                (fieldSet[1] - (0.1 * 0.42) - (0.2 * (0.42 - 0.40)) - 0.01 - 0.03) / 0.4,
                1e-12);
    EXPECT_NEAR(deriv[4], (1.0 - head) / 1.25, 1e-12);
    EXPECT_NEAR(resid[0], (1.2 * head * (0.43 - 0.08)) - (0.2 * 0.42 * 0.01) - 0.41, 1e-12);
    expectGovernorEquationConsistency(governor, inputs, state);
    state[3] = 0.3;
    governor.setState(0.0, state.data(), zero.data(), cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, deriv.data(), cLocalSolverMode);
    EXPECT_NEAR(deriv[1], 0.3, 1e-12);
    expectGovernorEquationConsistency(governor, inputs, state);
}

TEST(GovernorModelTests, Tg2SpeedStepMatchesAnalyticTrajectory)
{
    governors::GovernorTG2 governor;
    governor.set("r", 0.05);
    governor.set("t1", 0.2);
    governor.set("t2", 2.0);
    governor.set("pmin", 0.0);
    governor.set("pmax", 2.0);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.0};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.6}, fieldSet);
    inputs = {0.99, fieldSet[1]};
    for (int step = 1; step <= 1000; ++step) {
        governor.timestep(step * 0.001, inputs, cLocalSolverMode);
    }
    const double lag = 0.2 * (1.0 - std::exp(-0.5));
    const auto& state = governor.getStates();
    EXPECT_NEAR(state[1], lag, 5e-5);
    EXPECT_NEAR(state[0], 0.6 + lag + (0.1 * (0.2 - lag)), 5e-5);
}

TEST(GovernorModelTests, Tgov1ZeroTurbineLagUsesValveDirectly)
{
    governors::GovernorTgov1N governor;
    governor.set("r", 0.05);
    governor.set("t1", 0.1);
    governor.set("t2", 0.2);
    governor.set("t3", 0.0);
    governor.set("pmax", 1.0);
    governor.set("pmin", 0.0);
    governor.dynInitializeA(0.0, 0);
    IOdata inputs{1.01, 0.5};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.5}, fieldSet);
    std::vector<double> state{0.55, 0.6, 0.4};
    std::vector<double> zero(3, 0.0);
    std::vector<double> resid(3, 0.0);
    governor.setState(0.0, state.data(), zero.data(), cLocalSolverMode);
    governor.residual(inputs, emptyStateData, resid.data(), cLocalSolverMode);
    EXPECT_NEAR(resid[0], 0.6 - 0.55, 1e-12);
    EXPECT_NEAR(resid[2], 0.0, 1e-12);
    expectGovernorEquationConsistency(governor, inputs, state);
}

TEST(GovernorModelTests, GovernorVariantFactoryClonesPreserveModelAndParameters)
{
    for (const std::string_view name :
         {"tg2", "tgov1db", "tgov1n", "tgov1ndb", "hygovdb", "hygov4"}) {
        SCOPED_TRACE(std::string(name));
        std::unique_ptr<CoreObject> original(
            CoreObjectFactory::instance()->createObject("governor", name));
        ASSERT_NE(original, nullptr);
        auto* governor = dynamic_cast<Governor*>(original.get());
        ASSERT_NE(governor, nullptr);
        const std::string_view parameter = name == "hygov4" ? "rperm" : "r";
        governor->set(parameter, 0.07);
        std::unique_ptr<CoreObject> cloned(original->clone());
        ASSERT_NE(cloned, nullptr);
        const CoreObject* originalObject = original.get();
        const CoreObject* clonedObject = cloned.get();
        EXPECT_EQ(typeid(*originalObject), typeid(*clonedObject));
        auto* copied = dynamic_cast<Governor*>(cloned.get());
        ASSERT_NE(copied, nullptr);
        EXPECT_DOUBLE_EQ(copied->get(parameter), 0.07);
    }
}

TEST(GovernorModelTests, Ggov1FactoryTracksInactiveLoadLimiterAndValidatesDelay)
{
    auto factory = CoreObjectFactory::instance();
    std::unique_ptr<CoreObject> object(factory->createObject("governor", "ggov1"));
    auto* governor = dynamic_cast<governors::GovernorGgov1*>(object.get());
    ASSERT_NE(governor, nullptr);
    governor->set("rselect", 1.0);
    governor->set("fswitch", 0.0);
    governor->set("vmax", 2.0);
    governor->set("vmin", 0.0);
    // LDREF is the temperature/load limit rather than the present dispatch.
    // The inactive load PI controller must track the fuel request, otherwise
    // its integrator winds up even in a no-disturbance initialization.
    governor->set("ldref", 1.2);
    governor->dynInitializeA(0.0, 0);
    IOdata inputs{1.0, 0.8, 0.8};
    IOdata fieldSet(3, 0.0);
    governor->dynInitializeB(inputs, {0.8}, fieldSet);
    const auto& initialized = governor->getStates();
    ASSERT_EQ(initialized.size(), 11U);
    // Leave the inactive temperature selector just above the dispatch so the
    // low-value selector starts in a smooth regime for Jacobian evaluation.
    EXPECT_NEAR(initialized[9], 0.20001, 1e-12);
    std::vector<double> residual(governor->getStates().size(), 0.0);
    governor->residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (double value : residual) {
        EXPECT_NEAR(value, 0.0, 1e-12);
    }
    EXPECT_DOUBLE_EQ(fieldSet[govpSetInLocation], 0.8);

    // The permissive initialization policy raises the effective valve limit
    // when the dispatched fuel flow is slightly above Vmax.  The temperature
    // controller must use that same adjusted boundary rather than a separate
    // literal 1.0 cap.
    governors::GovernorGgov1 aboveNominalFuel;
    aboveNominalFuel.set("vmax", 1.0);
    aboveNominalFuel.set("vmin", 0.0);
    aboveNominalFuel.set("ldref", 1.3);
    aboveNominalFuel.dynInitializeA(0.0, 0);
    IOdata highInputs{1.0, 1.3, 1.3};
    IOdata highFieldSet(3, 0.0);
    aboveNominalFuel.dynInitializeB(highInputs, {1.3}, highFieldSet);
    std::vector<double> highResidual(aboveNominalFuel.getStates().size(), 0.0);
    aboveNominalFuel.residual(highInputs, emptyStateData, highResidual.data(), cLocalSolverMode);
    for (double value : highResidual) {
        EXPECT_NEAR(value, 0.0, 1e-12);
    }

    std::unique_ptr<CoreObject> cloned(governor->clone());
    ASSERT_NE(dynamic_cast<governors::GovernorGgov1*>(cloned.get()), nullptr);

    governors::GovernorGgov1 delayed;
    delayed.set("teng", 0.25);
    EXPECT_THROW(delayed.dynInitializeA(0.0, 0), InvalidParameterValue);
}

TEST(GovernorModelTests, Ggov1InitializedSelectorIsStableToSmallSpeedNoise)
{
    governors::GovernorGgov1 governor;
    governor.set("rselect", 1.0);
    governor.set("fswitch", 0.0);
    governor.set("vmax", 2.0);
    governor.set("vmin", 0.0);
    governor.set("ldref", 1.2);
    governor.dynInitializeA(0.0, 0);

    IOdata inputs{1.0, 0.8, 0.8};
    IOdata fieldSet(3, 0.0);
    governor.dynInitializeB(inputs, {0.8}, fieldSet);
    const auto state = governor.getStates();
    ASSERT_EQ(state.size(), 11U);
    EXPECT_NEAR(state[9], 0.20001, 1e-12);

    std::vector<double> derivative(state.size(), 0.0);
    std::vector<double> residual(state.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    for (std::size_t index = 0; index < state.size(); ++index) {
        EXPECT_NEAR(derivative[index], 0.0, 1e-12) << index;
        EXPECT_NEAR(residual[index], 0.0, 1e-12) << index;
    }
    // Move the temperature request away from the low-value selector's
    // switching surface for a meaningful single-branch Jacobian check.
    auto jacobianState = state;
    jacobianState[9] += 0.01;
    expectGovernorDaeJacobian(governor, inputs, jacobianState, 1.0);
    // With yp fixed (cj=0), the inactive load integrator contributes a zero
    // residual row.  IDA_Y_INIT cannot factor such a masked startup system.
    expectGovernorDaeJacobian(governor, inputs, jacobianState, 0.0);

    // The inactive temperature controller starts with an interior selector
    // margin. Ten times the default relative tolerance must not wake its
    // integrator; the acceleration state still responds to speed normally.
    for (const double speed : {1.0 - 1e-5, 1.0 + 1e-5}) {
        inputs[govOmegaInLocation] = speed;
        governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
        governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
        EXPECT_NEAR(derivative[8], 0.0, 1e-12);
        EXPECT_TRUE(std::isfinite(derivative[9]));
        for (std::size_t index = 0; index < state.size(); ++index) {
            EXPECT_TRUE(std::isfinite(derivative[index])) << index;
            EXPECT_NEAR(residual[index], derivative[index], 1e-12) << index;
        }
        EXPECT_EQ(governor.getStates(), state);
    }
}

TEST_F(GovernorTests, Ggov1CouplesElectricalPowerAndHasAnalyticJacobian)
{
    gds = readSimXMLFile(std::string(GOVERNOR_TEST_DIRECTORY "test_gov_stability.xml"));
    auto* generator = dynamic_cast<DynamicGenerator*>(gds->getGen(0));
    ASSERT_NE(generator, nullptr);
    auto* machine = generator->find("genmodel");
    ASSERT_NE(machine, nullptr);
    // A nonzero stator resistance distinguishes the GGOV1 terminal-power
    // input from the machine's air-gap electrical-torque signal.
    machine->set("r", 0.02);
    auto* governor = new governors::GovernorGgov1();
    governor->set("vmax", 2.0);
    governor->set("vmin", 0.0);
    governor->set("kturb", 2.0);
    governor->set("ldref", 1.2);
    governor->set("kiload", 0.0);
    governor->set("fswitch", 0.0);
    governor->set("rselect", -2.0);
    generator->add(governor);
    ASSERT_EQ(gds->dynInitialize(), 0);
    EXPECT_EQ(runResidualCheck(gds, cDaeSolverMode, false), 0);
    // Move the temperature limiter away from its initialization tie with the
    // normal governor branch before checking the piecewise analytic Jacobian.
    auto state = gds->getState(cDaeSolverMode);
    std::vector<double> stateDerivative(state.size(), 0.0);
    const auto& offsets = governor->getOffsets(cDaeSolverMode);
    state[offsets.diffOffset + 8] += 0.1;
    gds->setState(0.0, state.data(), stateDerivative.data(), cDaeSolverMode);
    EXPECT_EQ(runJacobianCheck(gds, cDaeSolverMode, false), 0);
}

TEST(GovernorModelTests, IeeeG1RateAndAntiWindupLimitTransitions)
{
    governors::GovernorIeeeG1 governor;
    configureIeeeG1(governor);
    governor.dynInitializeA(0.0, 0);
    governor.setRootOffset(0, cLocalSolverMode);
    governor.setOutputInitializationTarget(governors::GovernorIeeeG1::lpOutput, 0.3);

    // A 10% underspeed drives the valve rate upward at Pmax, so the
    // non-windup limiter must hold the valve state.
    IOdata inputs{0.90, 0.7};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {0.7}, fieldSet);

    std::vector<double> state{0.7, 0.3, 0.0, 1.2, 1.0, 1.0, 1.0};
    std::vector<double> stateDerivative(state.size(), 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);

    std::array<double, 2> roots{};
    governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(roots[1], 1e-4);
    governor.rootTrigger(0.0, inputs, {1, 1}, cLocalSolverMode);

    // This is now a clear upper-position-limiter branch, away from the
    // zero-rate switching surface. Check the constrained DAE Jacobian while
    // small state perturbations keep the outward drive active.
    expectGovernorDaeJacobian(governor, inputs, state, 1.0);

    std::vector<double> derivative(state.size(), 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[3], 0.0);

    inputs[govOmegaInLocation] = 1.10;
    governor.rootTest(inputs, emptyStateData, roots.data(), cLocalSolverMode);
    EXPECT_GT(roots[1], 0.0);
    governor.rootTrigger(0.0, inputs, {1, 1}, cLocalSolverMode);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[3], -0.25);
}

TEST(GovernorModelTests, IeeeG1FactoryCloneAndParameterValidation)
{
    auto factory = CoreObjectFactory::instance();
    std::unique_ptr<CoreObject> object(factory->createObject("governor", "ieeeg1"));
    auto* governor = dynamic_cast<governors::GovernorIeeeG1*>(object.get());
    ASSERT_NE(governor, nullptr);
    configureIeeeG1(*governor);

    std::unique_ptr<CoreObject> clonedObject(governor->clone());
    auto* clone = dynamic_cast<governors::GovernorIeeeG1*>(clonedObject.get());
    ASSERT_NE(clone, nullptr);
    EXPECT_DOUBLE_EQ(clone->get("uo"), 0.3);
    EXPECT_DOUBLE_EQ(clone->get("t7"), 0.2);
    EXPECT_DOUBLE_EQ(clone->get("k8"), 0.05);

    EXPECT_ANY_THROW(governor->set("t3", 0.0));
    EXPECT_ANY_THROW(governor->set("uo", -0.1));
    EXPECT_ANY_THROW(governor->set("uc", 0.1));
    EXPECT_ANY_THROW(governor->set("k4", -0.1));
    governor->set("pmax", 0.05);
    EXPECT_ANY_THROW(governor->dynInitializeA(0.0, 0));
}

TEST(GovernorModelTests, Tgov1MatchesAndesInitializationAndPerturbedEquations)
{
    governors::GovernorTgov1 governor;
    configureTgov1(governor);
    governor.dynInitializeA(0.0, 0);

    IOdata inputs{1.0, 0.8};
    IOdata desiredOutput{0.8};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, desiredOutput, fieldSet);

    // ANDES initializes the valve, lead-lag output, and mechanical output to
    // tm0 when the speed deviation is zero.
    const auto& initialized = governor.getStates();
    ASSERT_EQ(initialized.size(), 3U);
    EXPECT_DOUBLE_EQ(initialized[0], 0.8);
    EXPECT_DOUBLE_EQ(initialized[1], 0.8);
    EXPECT_DOUBLE_EQ(initialized[2], 0.8);
    EXPECT_DOUBLE_EQ(fieldSet[govpSetInLocation], 0.8);

    // Local storage order is [pmech, turbine output state, valve state]. The
    // expected values are a direct evaluation of ANDES TGOV1Model away from
    // equilibrium, using its 1/R gain and T2/T3 lead-lag convention.
    std::vector<double> state{0.85, 0.75, 0.80};
    std::vector<double> stateDerivative(3, 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    inputs[govOmegaInLocation] = 1.01;
    inputs[govpSetInLocation] = 0.90;

    std::vector<double> derivative(3, 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_NEAR(derivative[1], -13.0 / 14.0, 1e-14);
    EXPECT_NEAR(derivative[2], -2.0, 1e-14);

    std::vector<double> residual(3, 0.0);
    governor.residual(inputs, emptyStateData, residual.data(), cLocalSolverMode);
    EXPECT_NEAR(residual[0], 0.101, 1e-14);
    EXPECT_NEAR(residual[1], -13.0 / 14.0, 1e-14);
    EXPECT_NEAR(residual[2], -2.0, 1e-14);
}

TEST(GovernorModelTests, Tgov1AppliesValveLimitsAndRejectsSingularParameters)
{
    governors::GovernorTgov1 governor;
    configureTgov1(governor);
    governor.dynInitializeA(0.0, 0);
    governor.setRootOffset(0, cLocalSolverMode);

    IOdata inputs{1.0, 0.8};
    IOdata desiredOutput{0.8};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, desiredOutput, fieldSet);

    std::vector<double> state{0.8, 0.8, 1.05};
    std::vector<double> stateDerivative(3, 0.0);
    governor.setState(0.0, state.data(), stateDerivative.data(), cLocalSolverMode);
    inputs[govOmegaInLocation] = 0.99;
    inputs[govpSetInLocation] = 0.9;

    double root = 0.0;
    governor.rootTest(inputs, emptyStateData, &root, cLocalSolverMode);
    // The valve state is exactly at Pmax; the positive value is the root
    // tolerance added to the zero distance from the limit.
    EXPECT_NEAR(root, 1e-5, 1e-12);
    governor.rootTrigger(0.0, inputs, {1}, cLocalSolverMode);

    std::vector<double> derivative(3, 0.0);
    governor.derivative(inputs, emptyStateData, derivative.data(), cLocalSolverMode);
    EXPECT_DOUBLE_EQ(derivative[2], 0.0);
    EXPECT_NEAR(derivative[1], 0.25 / 2.1, 1e-14);

    // The limited valve is an algebraic hold on its differential state.  Its
    // Jacobian must retain the turbine lead-lag state equation while removing
    // the unconstrained valve-input derivatives.
    MatrixDataSparse<double> jacobian;
    IOlocs inputLocs{3, 4};
    governor.jacobianElements(inputs, emptyStateData, jacobian, inputLocs, cLocalSolverMode);
    EXPECT_NEAR(jacobian.at(1, 1), -(1.0 / 2.1) - 1.0, 1e-14);
    EXPECT_NEAR(jacobian.at(1, 2), 1.0 / 2.1, 1e-14);
    EXPECT_DOUBLE_EQ(jacobian.at(2, 2), -1.0);

    governors::GovernorTgov1 invalidGovernor;
    configureTgov1(invalidGovernor);
    EXPECT_ANY_THROW(invalidGovernor.set("t1", 0.0));
    EXPECT_DOUBLE_EQ(invalidGovernor.get("t1"), 0.05);

    // Valve-limit ordering is deferred until the complete record is loaded.
    invalidGovernor.set("pmax", 0.2);
    EXPECT_ANY_THROW(invalidGovernor.dynInitializeA(0.0, 0));
}

TEST(GovernorModelTests, Tgov1InitializedUpperLimitReleasesForInwardDrive)
{
    governors::GovernorTgov1 governor;
    configureTgov1(governor);
    governor.dynInitializeA(0.0, 0);
    governor.setRootOffset(0, cLocalSolverMode);
    const IOdata inputs{1.0, 1.05};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, {1.05}, fieldSet);

    double root = 0.0;
    governor.rootTest(inputs, emptyStateData, &root, cLocalSolverMode);
    EXPECT_NEAR(root, 1e-5, 1e-12);
    governor.rootTest({1.0 - 1e-5, 1.05}, emptyStateData, &root, cLocalSolverMode);
    EXPECT_GT(root, 0.0);
    governor.rootTest({1.0 + 1e-5, 1.05}, emptyStateData, &root, cLocalSolverMode);
    EXPECT_LT(root, 0.0);
    governor.rootTrigger(0.0, {1.0 + 1e-5, 1.05}, {1}, cLocalSolverMode);
    EXPECT_FALSE(governor.checkFlag(Governor::POWER_LIMITED));
    governor.rootTest({1.0 + 1e-5, 1.05}, emptyStateData, &root, cLocalSolverMode);
    EXPECT_GT(root, 0.0);
}

TEST(GovernorModelTests, Tgov1LowerLimitProjectsValveAndRearmsAfterRelease)
{
    governors::GovernorTgov1 governor;
    configureTgov1(governor);
    governor.dynInitializeA(0.0, 0);
    governor.setRootOffset(0, cLocalSolverMode);
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB({1.0, 0.8}, {0.8}, fieldSet);
    std::vector<double> state{0.5, 0.5, 0.3 - 1e-5};
    std::vector<double> derivative(3, 0.0);
    governor.setState(0.0, state.data(), derivative.data(), cLocalSolverMode);
    governor.rootTrigger(0.0, {1.03, 0.8}, {1}, cLocalSolverMode);
    EXPECT_TRUE(governor.checkFlag(Governor::POWER_LIMITED));
    EXPECT_DOUBLE_EQ(governor.getStates()[2], 0.3);
    EXPECT_DOUBLE_EQ(governor.getStates()[1], 0.5);
    double root = 0.0;
    governor.rootTest({1.0, 0.8}, emptyStateData, &root, cLocalSolverMode);
    EXPECT_LT(root, 0.0);
    governor.rootTrigger(0.0, {1.0, 0.8}, {1}, cLocalSolverMode);
    EXPECT_FALSE(governor.checkFlag(Governor::POWER_LIMITED));
    governor.rootTest({1.0, 0.8}, emptyStateData, &root, cLocalSolverMode);
    EXPECT_GT(root, 0.0);
}

TEST(GovernorModelTests, Tgov1SpeedStepTrajectoryMatchesAndesEquations)
{
    governors::GovernorTgov1 governor;
    configureTgov1(governor);
    governor.dynInitializeA(0.0, 0);

    IOdata inputs{1.0, 0.8};
    IOdata desiredOutput{0.8};
    IOdata fieldSet(2, 0.0);
    governor.dynInitializeB(inputs, desiredOutput, fieldSet);
    inputs[govOmegaInLocation] = 0.99;

    // Closed-form samples of ANDES's positive-lead turbine section:
    // valve = 1 - 0.2 exp(-t/0.05),
    // turbine = 1 - (4.4/41) exp(-t/2.1) - (3.8/41) exp(-t/0.05).
    // Pmech includes the +0.001 damping contribution. The explicit local step is
    // deliberately small enough that its discretization error stays below
    // the declared tolerance.
    constexpr double step = 1e-4;
    for (int index = 1; index <= 10000; ++index) {
        governor.timestep(index * step, inputs, cLocalSolverMode);
        const auto& state = governor.getStates();
        if (index == 1000) {
            EXPECT_NEAR(state[0], 0.8861302273764285, 2e-4);
            EXPECT_NEAR(state[1], 0.8851302273764285, 2e-4);
            EXPECT_NEAR(state[2], 0.9729329433526738, 2e-4);
        } else if (index == 5000) {
            EXPECT_NEAR(state[0], 0.9164162419070131, 2e-4);
            EXPECT_NEAR(state[1], 0.9154162419070131, 2e-4);
            EXPECT_NEAR(state[2], 0.9999909200140873, 2e-4);
        } else if (index == 10000) {
            EXPECT_NEAR(state[0], 0.9343405194795031, 2e-4);
            EXPECT_NEAR(state[1], 0.9333405194795031, 2e-4);
            EXPECT_NEAR(state[2], 0.9999999995877648, 2e-4);
        }
    }
}

TEST_F(GovernorTests, GPWSCCCouplesToDynamicGeneratorAndHasAnalyticJacobian)
{
    const std::string fileName = std::string(GOVERNOR_TEST_DIRECTORY "test_gov_stability.xml");

    GridDynSimulation::resetObjectCounters();
    gds = readSimXMLFile(fileName);
    auto* generator = dynamic_cast<DynamicGenerator*>(gds->findByUserID("gen", 2));
    ASSERT_NE(generator, nullptr);

    auto* governor = new governors::GovernorGPWSCC();
    configureGPWSCC(*governor);
    // Keep the fixture's 1.2 pu dispatch within the entered gate range and
    // stay inside the speed-deadband branch for a smooth system Jacobian.
    governor->set("gmax", 2.0);
    governor->set("db1", 0.01);
    generator->add(governor);

    ASSERT_EQ(gds->dynInitialize(), 0);
    EXPECT_EQ(runResidualCheck(gds, cDaeSolverMode), 0);
    EXPECT_EQ(runJacobianCheck(gds, cDaeSolverMode), 0);
}

TEST_F(GovernorTests, GovStabilityTest)
{
    std::string fileName = std::string(GOVERNOR_TEST_DIRECTORY "test_gov_stability.xml");

    GridDynSimulation::resetObjectCounters();
    gds = readSimXMLFile(fileName);
    auto* gen = static_cast<Generator*>(gds->findByUserID("gen", 2));
    ASSERT_NE(gen, nullptr);

    auto cof = CoreObjectFactory::instance();
    CoreObject* obj = cof->createObject("governor", "basic");
    ASSERT_NE(obj, nullptr);

    gen->add(obj);

    int retval = gds->dynInitialize();
    EXPECT_EQ(retval, 0);
    requireState(GridDynSimulation::GridState::DYNAMIC_INITIALIZED);

    EXPECT_EQ(runJacobianCheck(gds, cDaeSolverMode), 0);
    gds->run(0.005);
    EXPECT_EQ(runJacobianCheck(gds, cDaeSolverMode), 0);

    gds->run(400.0);
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);
    const std::vector<double> state = gds->getState();
    gds->run(500.0);
    gds->saveRecorders();
    const std::vector<double> finalState = gds->getState();

    // check for stability
    ASSERT_EQ(state.size(), finalState.size());
    int ncnt = 0;
    const double referenceAngle = finalState[0];
    for (size_t kk = 0; kk < state.size(); ++kk) {
        if (std::abs(state[kk] - finalState[kk]) > 0.0001) {
            if (std::abs(state[kk] - finalState[kk] + referenceAngle) >
                0.005 * ((std::max)(state[kk], finalState[kk]))) {
                std::println("state[{}] orig={:f} new={:f}", kk, state[kk], finalState[kk]);
                ncnt++;
            }
        }
    }
    EXPECT_EQ(ncnt, 0);
}

TEST_F(GovernorTests, Tgov1AnalyticJacobianMatchesFiniteDifferences)
{
    std::string fileName = std::string(GOVERNOR_TEST_DIRECTORY "test_gov_stability.xml");

    GridDynSimulation::resetObjectCounters();
    gds = readSimXMLFile(fileName);
    auto* gen = static_cast<Generator*>(gds->findByUserID("gen", 2));
    ASSERT_NE(gen, nullptr);

    auto* governor = new governors::GovernorTgov1();
    configureTgov1(*governor);
    gen->add(governor);

    ASSERT_EQ(gds->dynInitialize(), 0);
    EXPECT_EQ(runJacobianCheck(gds, cDaeSolverMode), 0);
}

TEST_F(GovernorTests, IeeeG1AnalyticJacobianMatchesFiniteDifferences)
{
    const std::string fileName = std::string(GOVERNOR_TEST_DIRECTORY "test_gov_stability.xml");

    GridDynSimulation::resetObjectCounters();
    gds = readSimXMLFile(fileName);
    auto* generator = dynamic_cast<DynamicGenerator*>(gds->findByUserID("gen", 2));
    ASSERT_NE(generator, nullptr);

    auto* governor = new governors::GovernorIeeeG1();
    configureIeeeG1(*governor);
    governor->set("pmax", 2.0);
    governor->set("pmin", 0.0);
    for (const auto* coefficient : {"k2", "k4", "k6", "k8"}) {
        governor->set(coefficient, 0.0);
    }
    generator->add(governor);

    ASSERT_EQ(gds->dynInitialize(), 0);
    EXPECT_EQ(runResidualCheck(gds, cDaeSolverMode), 0);
    EXPECT_EQ(runJacobianCheck(gds, cDaeSolverMode), 0);
}

TEST_F(GovernorTests, IeeeG1CouplesMixedGeneratorModelsExactlyOnce)
{
    const std::string fileName = std::string(GOVERNOR_TEST_DIRECTORY "test_gov_stability.xml");

    GridDynSimulation::resetObjectCounters();
    gds = readSimXMLFile(fileName);
    auto* primary = dynamic_cast<DynamicGenerator*>(gds->findByUserID("gen", 1));
    auto* secondary = dynamic_cast<DynamicGenerator*>(gds->findByUserID("gen", 2));
    ASSERT_NE(primary, nullptr);
    ASSERT_NE(secondary, nullptr);

    // The lossless fixture dispatches 0.3 pu from gen1 and 1.2 pu from gen2.
    // Use different synchronous-machine classes to verify that the shared
    // governor connection is independent of the generator-model type.
    secondary->add(new genmodels::GenModel6());
    auto* unusedLocalGovernor = new governors::GovernorTgov1();
    configureTgov1(*unusedLocalGovernor);
    unusedLocalGovernor->set("pmax", 2.0);
    unusedLocalGovernor->set("pmin", 0.0);
    secondary->add(unusedLocalGovernor);
    auto* governor = new governors::GovernorIeeeG1("cross_compound_ieeeg1");
    configureIeeeG1(*governor);
    governor->set("pmax", 2.0);
    governor->set("pmin", 0.0);
    for (const auto* coefficient : {"k1", "k2", "k3", "k4", "k5", "k6", "k7", "k8"}) {
        governor->set(coefficient, 0.0);
    }
    governor->set("k1", 0.2);
    governor->set("k2", 0.8);
    primary->add(governor);
    secondary->setMechanicalPowerSource(governor, governors::GovernorIeeeG1::lpOutput);

    ASSERT_EQ(gds->dynInitialize(), 0);
    EXPECT_EQ(primary->getMechanicalPowerSource(), governor);
    EXPECT_EQ(primary->getMechanicalPowerOutput(), governors::GovernorIeeeG1::hpOutput);
    EXPECT_EQ(secondary->getMechanicalPowerSource(), governor);
    EXPECT_EQ(secondary->getMechanicalPowerOutput(), governors::GovernorIeeeG1::lpOutput);
    EXPECT_EQ(secondary->find("governor"), unusedLocalGovernor);
    EXPECT_EQ(runResidualCheck(gds, cDaeSolverMode), 0);
    EXPECT_EQ(runJacobianCheck(gds, cDaeSolverMode), 0);
}

TEST_F(GovernorTests, PartitionedGovernorEquationSweep)
{
    using Parameter = std::pair<std::string, double>;
    struct GovernorCase {
        std::string_view name;
        std::vector<Parameter> parameters;
    };
    const std::array cases{
        GovernorCase{.name = "tgov1",
                     .parameters = {{"r", 0.05},
                                    {"t1", 0.05},
                                    {"pmax", 2.0},
                                    {"pmin", 0.0},
                                    {"t2", 1.0},
                                    {"t3", 2.1},
                                    {"dt", 0.1}}},
        GovernorCase{.name = "gast",
                     .parameters = {{"r", 0.05},
                                    {"t1", 0.4},
                                    {"t2", 0.1},
                                    {"t3", 3.0},
                                    {"at", 1.5},
                                    {"kt", 2.0},
                                    {"vmax", 1.5},
                                    {"vmin", -0.05},
                                    {"dt", 0.1}}},
        GovernorCase{.name = "hydro",
                     .parameters = {{"k", 5.0},
                                    {"t1", 0.25},
                                    {"t2", 0.0},
                                    {"t3", 0.1},
                                    {"tw", 0.04},
                                    {"pmax", 2.0},
                                    {"pmin", 0.0}}},
        GovernorCase{.name = "hygov",
                     .parameters = {{"r", 0.05},
                                    {"temporarydroop", 0.3},
                                    {"tr", 5.0},
                                    {"tf", 0.05},
                                    {"tg", 0.5},
                                    {"velm", 0.2},
                                    {"gmax", 1.5},
                                    {"gmin", 0.0},
                                    {"tw", 1.25},
                                    {"at", 1.2},
                                    {"dturb", 0.2},
                                    {"qnl", 0.08}}},
        GovernorCase{.name = "ieeeg1",
                     .parameters = {{"k", 20.0}, {"t1", 0.2},   {"t2", 0.05},  {"t3", 0.1},
                                    {"uo", 0.3}, {"uc", -0.25}, {"pmax", 2.0}, {"pmin", 0.0},
                                    {"t4", 0.4}, {"k1", 0.3},   {"k2", 0.0},   {"t5", 0.0},
                                    {"k3", 0.2}, {"k4", 0.0},   {"t6", 0.5},   {"k5", 0.1},
                                    {"k6", 0.0}, {"t7", 0.2},   {"k7", 0.1},   {"k8", 0.0}}},
        GovernorCase{.name = "ggov1",
                     .parameters = {{"vmax", 2.0},
                                    {"vmin", 0.0},
                                    {"kturb", 2.0},
                                    {"ldref", 1.2},
                                    {"kiload", 0.0},
                                    {"fswitch", 0.0},
                                    {"rselect", -2.0}}},
        GovernorCase{.name = "gpwscc",
                     .parameters = {{"mwcap", 100.0},
                                    {"mvabase", 100.0},
                                    {"gmax", 2.0},
                                    {"gmin", 0.0},
                                    {"r", 0.055},
                                    {"td", 0.04},
                                    {"tf", 0.04},
                                    {"tp", 0.13},
                                    {"velopen", 0.3},
                                    {"velclose", -0.3},
                                    {"kp", 4.0},
                                    {"kd", 1.5},
                                    {"ki", 2.0},
                                    {"kg", 15.0},
                                    {"tturb", 1.0},
                                    {"aturb", 0.8},
                                    {"bturb", 1.0},
                                    {"tt", 2.0},
                                    {"db1", 0.01}}},
    };

    for (const auto& governorCase : cases) {
        SCOPED_TRACE(governorCase.name);
        GridDynSimulation::resetObjectCounters();
        gds = readSimXMLFile(std::string(GOVERNOR_TEST_DIRECTORY "test_gov_stability.xml"));
        ASSERT_NE(gds, nullptr);
        gds->set("dynamicsolvermethod", "partitioned");
        gds->set("defdyndiff", "basicode");
        gds->set("timestep", 0.005);

        auto* generator = dynamic_cast<DynamicGenerator*>(gds->findByUserID("gen", 2));
        ASSERT_NE(generator, nullptr);
        auto factory = CoreObjectFactory::instance();
        std::unique_ptr<CoreObject> object(factory->createObject("governor", governorCase.name));
        ASSERT_NE(object, nullptr) << "Could not create governor " << governorCase.name;
        for (const auto& [parameter, value] : governorCase.parameters) {
            object->set(parameter, value);
        }
        generator->add(object.release());

        {
            SCOPED_TRACE("dynamic initialization");
            ASSERT_EQ(gds->dynInitialize(), 0) << "dynInitialize for " << governorCase.name;
        }
        {
            SCOPED_TRACE("partitioned startup");
            ASSERT_EQ(gds->run(0.005), 0) << "partitioned startup for " << governorCase.name;
        }
        const auto algMode = gds->getSolverMode("dynalg");
        const auto diffMode = gds->getSolverMode("dyndiff");
        ASSERT_GT(gds->stateSize(algMode), 0U);
        ASSERT_GT(gds->stateSize(diffMode), 0U);

        {
            SCOPED_TRACE("partitioned diagnostics");
            {
                SCOPED_TRACE("algebraic residual");
                EXPECT_EQ(runResidualCheck(gds, algMode, false), 0);
            }
            {
                SCOPED_TRACE("differential residual");
                EXPECT_EQ(runResidualCheck(gds, diffMode, false), 0);
            }
            {
                SCOPED_TRACE("algebraic update");
                EXPECT_EQ(runAlgebraicCheck(gds, algMode, false), 0);
            }
            {
                SCOPED_TRACE("derivative");
                EXPECT_EQ(runDerivativeCheck(gds, diffMode, false), 0);
            }
            {
                SCOPED_TRACE("algebraic Jacobian");
                EXPECT_EQ(runJacobianCheck(gds, algMode, false), 0);
            }
            {
                SCOPED_TRACE("differential Jacobian");
                EXPECT_EQ(runJacobianCheck(gds, diffMode, false), 0);
            }
        }

        ASSERT_EQ(gds->run(0.05), 0) << "short integration for " << governorCase.name;
        for (const auto mode : {algMode, diffMode}) {
            const auto state = gds->getState(mode);
            EXPECT_TRUE(std::all_of(state.begin(), state.end(), [](double value) {
                return std::isfinite(value) && std::abs(value) < 100.0;
            })) << "non-finite or unbounded partition state";
        }
    }
}
