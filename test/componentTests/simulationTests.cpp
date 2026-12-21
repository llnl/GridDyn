/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "core/CoreOwningPtr.hpp"
#include "core/ModelDescription.h"
#include "core/ObjectFactoryTemplates.hpp"
#include "gmlc/utilities/vectorOps.hpp"
#include "griddyn/GridArea.h"
#include "griddyn/GridDynSimulation.h"
#include "griddyn/griddyn-config.h"
#include "griddyn/simulation/FaultResetRecovery.h"
#include "griddyn/solvers/SolverInterface.h"
#include <algorithm>
#include <array>
#include <cstdio>
#include <gtest/gtest.h>
#include <iostream>
#include <memory>
#include <new>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#ifdef GRIDDYN_ENABLE_OPTIMIZATION_LIBRARY
#    include "optimization/optObjectFactory.h"
#endif

namespace {
class OrderingTestSimulation: public griddyn::GridDynSimulation {
  public:
    OffsetOrdering ordering() const { return default_ordering; }
};

class CachedRootTestSimulation: public griddyn::GridDynSimulation {
    count_t cachedGeneration = 0;
    double cachedInput = 0.0;

  public:
    CachedRootTestSimulation() { residCount = 1; }
    void rootTest([[maybe_unused]] const griddyn::IOdata& inputs,
                  const griddyn::StateData& stateData,
                  double roots[],
                  [[maybe_unused]] const griddyn::SolverMode& sMode) override
    {
        if (stateData.updateRequired(cachedGeneration)) {
            cachedInput = stateData.state[0];
            cachedGeneration = stateData.seqID;
        }
        roots[0] = cachedInput;
    }
};

class FaultResetTestSolver: public griddyn::SolverInterface {
  public:
    int initialConditionCalls = 0;
    int successfulCall = 0;
    int result;
    std::array<double, 1> state{};
    std::array<double, 1> derivative{};

    FaultResetTestSolver(griddyn::GridDynSimulation* simulation, int solveResult):
        SolverInterface(simulation, griddyn::cDaeSolverMode), result(solveResult)
    {
    }

    double* stateData() noexcept override { return state.data(); }
    double* derivData() noexcept override { return derivative.data(); }
    void getCurrentData() override {}
    int calcIC([[maybe_unused]] griddyn::CoreTime initialTime,
               [[maybe_unused]] griddyn::CoreTime tstep0,
               [[maybe_unused]] IcModes solverMode,
               [[maybe_unused]] bool constraints) override
    {
        ++initialConditionCalls;
        if (successfulCall > 0 && initialConditionCalls >= successfulCall) {
            return 0;
        }
        return result;
    }
};

class SolverConfigurationProbe: public griddyn::SolverInterface {
  public:
    using SolverInterface::checkFlag;
    [[nodiscard]] const auto& mask() const { return maskElements; }
    [[nodiscard]] int backendPrintLevel() const { return solverPrintLevel; }
};
}  // namespace

TEST(SolverConfigurationTests, ParsesMasksApproximationsAndModeFlags)
{
    using namespace griddyn;
    SolverConfigurationProbe solver;
    solver.set("mask", " 1; 4 ,invalid, , 9;2x");
    EXPECT_EQ(solver.mask(), (std::vector<index_t>{1, 4, 9}));
    solver.setMaskElements({2, 3});
    solver.addMaskElements({5, 7});
    solver.set("maskelement", 11.0);
    EXPECT_EQ(solver.mask(), (std::vector<index_t>{2, 3, 5, 7, 11}));
    solver.setFlag("mask", true);
    EXPECT_TRUE(solver.getFlag("mask"));

    struct ApproximationCase {
        const char* name;
        ApproxKeyMask mask;
    };
    for (const auto& entry :
         {ApproximationCase{.name = "normal", .mask = ApproxKeyMask::NONE},
          ApproximationCase{.name = "simple", .mask = ApproxKeyMask::SIMPLIFIED},
          ApproximationCase{.name = "small_angle", .mask = ApproxKeyMask::SM_ANGLE},
          ApproximationCase{.name = "small_angle_decoupled",
                            .mask = ApproxKeyMask::SM_ANGLE_DECOUPLED},
          ApproximationCase{.name = "simplified_decoupled",
                            .mask = ApproxKeyMask::SIMPLIFIED_DECOUPLED},
          ApproximationCase{.name = "small_angle_simplified",
                            .mask = ApproxKeyMask::SIMPLIFIED_SM_ANGLE},
          ApproximationCase{.name = "decoupled", .mask = ApproxKeyMask::DECOUPLED},
          ApproximationCase{.name = "linear", .mask = ApproxKeyMask::LINEAR},
          ApproximationCase{.name = "fdpf", .mask = ApproxKeyMask::FAST_DECOUPLED}}) {
        SCOPED_TRACE(entry.name);
        solver.set("approx", entry.name);
        EXPECT_DOUBLE_EQ(solver.get("approx"), static_cast<double>(entry.mask));
    }
    solver.set("approx", "normal");
    solver.setFlag("r", true);
    solver.setFlag("angle", true);
    solver.setFlag("coupling", true);
    EXPECT_DOUBLE_EQ(solver.get("approx"), static_cast<double>(ApproxKeyMask::FAST_DECOUPLED));
    EXPECT_THROW(solver.set("approx", "invalid"), InvalidParameterValue);

    solver.setFlag("powerflow", true);
    auto mode = solver.getSolverMode();
    EXPECT_TRUE(mode.algebraic);
    EXPECT_FALSE(mode.dynamic);
    EXPECT_FALSE(mode.differential);
    solver.setFlag("dae", true);
    solver.setFlag("local", true);
    solver.setFlag("extended", true);
    solver.setFlag("dc", true);
    solver.set("index", 5.0);
    solver.set("pair", 6.0);
    mode = solver.getSolverMode();
    EXPECT_TRUE(mode.algebraic);
    EXPECT_TRUE(mode.differential);
    EXPECT_TRUE(mode.dynamic);
    EXPECT_TRUE(mode.local);
    EXPECT_TRUE(mode.extended_state);
    EXPECT_TRUE(mode.approx[DC]);
    EXPECT_EQ(mode.offsetIndex, 5);
    EXPECT_EQ(mode.pairedOffsetIndex, 6);
    solver.setFlag("primary", true);
    solver.setFlag("ac", true);
    EXPECT_FALSE(solver.getSolverMode().extended_state);
    EXPECT_FALSE(solver.getSolverMode().approx[DC]);
    EXPECT_THROW(solver.setFlag("unknown", false), UnrecognizedParameter);
}

TEST(SolverConfigurationTests, HandlesPrintLevelsAndBackendFailureCodes)
{
    using namespace griddyn;
    SolverConfigurationProbe solver;
    for (const auto& [level, expected] : {std::pair{"trap", 0.0},
                                          std::pair{"none", 0.0},
                                          std::pair{"error", 1.0},
                                          std::pair{"debug", 2.0}}) {
        solver.set("printlevel", level);
        EXPECT_DOUBLE_EQ(solver.get("printlevel"), expected);
    }
    for (double level : {0.0, 1.0, 2.0}) {
        solver.set("printlevel", level);
        EXPECT_DOUBLE_EQ(solver.get("printlevel"), level);
    }
    EXPECT_THROW(solver.set("printlevel", "invalid"), InvalidParameterValue);
    EXPECT_THROW(solver.set("printlevel", 3.0), InvalidParameterValue);
    solver.set("solverprintlevel", "none");
    EXPECT_EQ(solver.backendPrintLevel(), 0);
    solver.set("solverprintlevel", "log");
    EXPECT_EQ(solver.backendPrintLevel(), 1);
    solver.set("solverprintlevel", "debug");
    EXPECT_EQ(solver.backendPrintLevel(), 2);
    solver.set("solverprintlevel", "trace");
    EXPECT_EQ(solver.backendPrintLevel(), 3);
    EXPECT_THROW(solver.set("solverprintlevel", "invalid"), InvalidParameterValue);
    EXPECT_THROW(solver.set("solverprintlevel", -1.0), InvalidParameterValue);
    solver.set("solverprintlevel", 2.0);
    EXPECT_EQ(solver.backendPrintLevel(), 2);

    int code = 0;
    EXPECT_NO_THROW(solver.checkFlag(&code, "backend", 0, false));
    EXPECT_NO_THROW(solver.checkFlag(&code, "backend", 1, false));
    EXPECT_THROW(solver.checkFlag(nullptr, "backend", 0, false), std::bad_alloc);
    code = -7;
    try {
        solver.checkFlag(&code, "backend", 1, false);
        FAIL() << "negative backend status was accepted";
    }
    catch (const SolverException& error) {
        EXPECT_EQ(error.code(), -7);
        EXPECT_STREQ(error.what(), "backend failed (error code -7)");
    }
}

TEST(SimulationRootTests, EachInterpolatedRootCallbackRefreshesCachedInputs)
{
    CachedRootTestSimulation simulation;
    double state = 1.0;
    double derivative = 0.0;
    double root = 0.0;
    ASSERT_EQ(
        simulation.rootFindingFunction(1.0, &state, &derivative, &root, griddyn::cDaeSolverMode),
        0);
    EXPECT_DOUBLE_EQ(root, 1.0);
    state = -1.0;
    ASSERT_EQ(
        simulation.rootFindingFunction(1.0, &state, &derivative, &root, griddyn::cDaeSolverMode),
        0);
    EXPECT_DOUBLE_EQ(root, -1.0);
}

TEST(FaultResetRecoveryTests, StopsAfterFirstSuccessfulRecovery)
{
    griddyn::GridDynSimulation simulation;
    auto solver = std::make_shared<FaultResetTestSolver>(&simulation, 0);
    griddyn::faultResetRecovery recovery(&simulation, solver);

    EXPECT_EQ(recovery.attemptFix(), 0);
    EXPECT_EQ(recovery.attempts(), 1);
    EXPECT_EQ(solver->initialConditionCalls, 1);
}

TEST(FaultResetRecoveryTests, ExhaustedSolvesCannotReportSuccess)
{
    griddyn::GridDynSimulation simulation;
    auto solver = std::make_shared<FaultResetTestSolver>(&simulation, SOLVER_CONVERGENCE_ERROR);
    griddyn::faultResetRecovery recovery(&simulation, solver);

    EXPECT_EQ(recovery.attemptFix(), SOLVER_CONVERGENCE_ERROR);
    EXPECT_FALSE(recovery.hasMoreFixes());
    EXPECT_GT(solver->initialConditionCalls, 0);
    EXPECT_LT(recovery.attemptFix(), 0);
}

TEST(FaultResetRecoveryTests, VoltageSearchStopsAtFirstValidSolution)
{
    griddyn::GridDynSimulation simulation;
    auto solver = std::make_shared<FaultResetTestSolver>(&simulation, SOLVER_CONVERGENCE_ERROR);
    // The first four strategies make seven failed IC calls. The voltage-search
    // strategy then obtains a valid solution on its first trial.
    solver->successfulCall = 8;
    griddyn::faultResetRecovery recovery(&simulation, solver);

    EXPECT_EQ(recovery.attemptFix(), 0);
    EXPECT_EQ(recovery.attempts(), 5);
    EXPECT_EQ(solver->initialConditionCalls, 8);
}

TEST(SimulationOrderingTests, SupportedNamesSelectExpectedOrdering)
{
    using Ordering = griddyn::GridDynSimulation::OffsetOrdering;
    constexpr std::array<std::pair<std::string_view, Ordering>, 6> orderings{{
        {"mixed", Ordering::MIXED},
        {"grouped", Ordering::GROUPED},
        {"algebraic_grouped", Ordering::ALGEBRAIC_GROUPED},
        {"voltage_first", Ordering::VOLTAGE_FIRST},
        {"angle_first", Ordering::ANGLE_FIRST},
        {"differential_first", Ordering::DIFFERENTIAL_FIRST},
    }};

    OrderingTestSimulation simulation;
    for (const auto& [name, expected] : orderings) {
        SCOPED_TRACE(name);
        simulation.set("ordering", name);
        EXPECT_EQ(simulation.ordering(), expected);
    }
}

TEST(SimulationOrderingTests, UnknownNameIsRejected)
{
    OrderingTestSimulation simulation;
    EXPECT_THROW(simulation.set("ordering", "unknown_order"), griddyn::InvalidParameterValue);
}

namespace {
class CountingRootObject: public griddyn::CoreObject {
  public:
    int addCount = 0;
    std::vector<griddyn::CoreObject*> addedObjects;

    void add(griddyn::CoreObject* obj) override
    {
        if (obj == nullptr) {
            return;
        }

        ++addCount;
        obj->addOwningReference();
        obj->setParent(this);
        addedObjects.push_back(obj);
    }

    void remove(griddyn::CoreObject* obj) override
    {
        const auto foundObject = std::find(addedObjects.begin(), addedObjects.end(), obj);
        if (foundObject == addedObjects.end()) {
            return;
        }

        griddyn::removeReference(*foundObject, this);
        addedObjects.erase(foundObject);
    }

    ~CountingRootObject() override
    {
        for (auto* obj : addedObjects) {
            griddyn::removeReference(obj, this);
        }
    }
};

class FactoryTestGridObject: public griddyn::CoreObject {
  public:
    FactoryTestGridObject() = default;
    explicit FactoryTestGridObject(const std::string& objectName): CoreObject(objectName) {}
};
}  // namespace

TEST(CoreFactoryTests, PrepObjectsIgnoresInvalidRequests)
{
    CountingRootObject root;
    griddyn::TypeFactory<FactoryTestGridObject> factory("core-factory-prep-invalid-test", "object");

    factory.prepObjects(0, &root);
    EXPECT_EQ(root.addCount, 0);
    EXPECT_EQ(factory.remainingPrepped(), 0U);

    factory.prepObjects(2, nullptr);
    EXPECT_EQ(root.addCount, 0);
    EXPECT_EQ(factory.remainingPrepped(), 0U);
}

TEST(CoreFactoryTests, PrepObjectsCreatesNonEmptyHolderOnce)
{
    CountingRootObject root;
    griddyn::TypeFactory<FactoryTestGridObject> factory("core-factory-prep-test", "object");

    factory.prepObjects(3, &root);
    EXPECT_EQ(root.addCount, 1);
    EXPECT_EQ(factory.remainingPrepped(), 3U);

    factory.prepObjects(2, &root);
    EXPECT_EQ(root.addCount, 1);
    EXPECT_EQ(factory.remainingPrepped(), 3U);

    griddyn::CoreOwningPtr<FactoryTestGridObject> object{factory.makeTypeObject()};
    ASSERT_TRUE(static_cast<bool>(object));
    EXPECT_EQ(factory.remainingPrepped(), 2U);

    factory.prepObjects(2, &root);
    EXPECT_EQ(root.addCount, 1);
    EXPECT_EQ(factory.remainingPrepped(), 2U);

    factory.prepObjects(5, &root);
    EXPECT_EQ(root.addCount, 1);
    EXPECT_EQ(factory.remainingPrepped(), 5U);

    std::vector<griddyn::CoreOwningPtr<FactoryTestGridObject>> objects;
    objects.emplace_back(factory.makeTypeObject());
    objects.emplace_back(factory.makeTypeObject());
    EXPECT_EQ(root.addCount, 1);
    EXPECT_EQ(factory.remainingPrepped(), 3U);

    objects.emplace_back(factory.makeTypeObject());
    EXPECT_EQ(root.addCount, 2);
    EXPECT_EQ(factory.remainingPrepped(), 2U);
}

#ifdef GRIDDYN_ENABLE_OPTIMIZATION_LIBRARY
namespace {
class FactoryTestOptObject: public griddyn::GridOptObject {
  public:
    FactoryTestOptObject() = default;
    explicit FactoryTestOptObject(griddyn::CoreObject* obj): source(obj) {}

    griddyn::CoreObject* source = nullptr;

    [[nodiscard]] griddyn::CoreObject* sourceObject() const override { return source; }

    void add(griddyn::CoreObject* obj) override { source = obj; }
};
}  // namespace

TEST(OptimizationFactoryTests, PrepObjectsReusesAttachedHolder)
{
    CountingRootObject root;
    FactoryTestGridObject gridObject;
    griddyn::OptObjectFactory<FactoryTestOptObject, FactoryTestGridObject> factory(
        "factory-prep-test", "object");

    factory.prepObjects(3, &root);
    EXPECT_EQ(root.addCount, 1);
    EXPECT_EQ(factory.remainingPrepped(), 3U);

    factory.prepObjects(2, &root);
    EXPECT_EQ(root.addCount, 1);
    EXPECT_EQ(factory.remainingPrepped(), 3U);

    griddyn::CoreOwningPtr<FactoryTestOptObject> optObject{factory.makeTypeObject(&gridObject)};
    ASSERT_TRUE(static_cast<bool>(optObject));
    EXPECT_EQ(optObject->source, &gridObject);
    EXPECT_EQ(factory.remainingPrepped(), 2U);

    factory.prepObjects(2, &root);
    EXPECT_EQ(root.addCount, 1);
    EXPECT_EQ(factory.remainingPrepped(), 2U);

    factory.prepObjects(3, &root);
    EXPECT_EQ(root.addCount, 2);
    EXPECT_EQ(factory.remainingPrepped(), 3U);
}

TEST(OptimizationFactoryTests, PrepObjectsIgnoresInvalidRequests)
{
    CountingRootObject root;
    griddyn::OptObjectFactory<FactoryTestOptObject, FactoryTestGridObject> factory(
        "factory-prep-invalid-test", "object");

    factory.prepObjects(0, &root);
    EXPECT_EQ(root.addCount, 0);
    EXPECT_EQ(factory.remainingPrepped(), 0U);

    factory.prepObjects(2, nullptr);
    EXPECT_EQ(root.addCount, 0);
    EXPECT_EQ(factory.remainingPrepped(), 0U);
}
#endif

TEST(SimulationDescriptionTests, EngineeringTolerancesUseTheirOwnBases)
{
    griddyn::GridDynSimulation simulation;
    simulation.set("basepower", 125.0, units::MW);
    simulation.set("basevoltage", 20.0, units::kV);
    simulation.set("voltagetolerance", 2.0, units::V);
    simulation.set("poweradjustthreshold", 250.0, units::kW);
    EXPECT_NEAR(simulation.get("voltagetolerance"), 1e-4, 1e-12);
    EXPECT_NEAR(simulation.get("voltagetolerance", units::V), 2.0, 1e-12);
    EXPECT_NEAR(simulation.get("poweradjustthreshold"), 0.002, 1e-12);
    EXPECT_NEAR(simulation.get("poweradjustthreshold", units::kW), 250.0, 1e-12);
}

TEST(SimulationDescriptionTests, InheritedClockSettingsAndSimulationFlags)
{
    griddyn::GridDynSimulation simulation;
    const auto& description = simulation.getModelDescription();
    ASSERT_TRUE(description.describesExactType(simulation));
    ASSERT_NE(description.parent(), nullptr);
    EXPECT_EQ(description.parent()->name(), "GridSimulation");
    ASSERT_NE(description.parent()->parent(), nullptr);
    EXPECT_EQ(description.parent()->parent()->name(), "GridArea");

    simulation.set("step", 250.0, units::ms);
    simulation.set("timetolerance", 2.0, units::ms);
    simulation.set("rtol", 1e-6);
    EXPECT_NEAR(simulation.get("stepsize"), 0.25, 1e-7);
    EXPECT_NEAR(simulation.get("timetolerance", units::ms), 2.0, 1e-6);
    EXPECT_DOUBLE_EQ(simulation.get("tolerance"), 1e-6);

    simulation.set("strictgovernorlimits", 0.01);
    EXPECT_TRUE(simulation.getFlag("strict_governor_limits"));
    EXPECT_DOUBLE_EQ(simulation.get("strict_governor_limits"), 1.0);
    simulation.set("sparse", 0.0);
    EXPECT_TRUE(simulation.getFlag("dense"));
    simulation.set("reverse_converge", 1.0);
    EXPECT_TRUE(simulation.getFlag("reverse_converge"));

    simulation.set("schedulednetinterchange", 0.25, units::puMW);
    EXPECT_DOUBLE_EQ(simulation.get("schedulednetinterchange", units::MW),
                     0.25 * simulation.get("basepower", units::MW));
}
