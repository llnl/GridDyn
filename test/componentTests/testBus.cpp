/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "core/CoreOwningPtr.hpp"
#include "griddyn/Generator.h"
#include "griddyn/GridBus.h"
#include "griddyn/GridDynSimulation.h"
#include "griddyn/Link.h"
#include "griddyn/Load.h"
#include "griddyn/generators/DynamicGenerator.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/links/DcLink.h"
#include "griddyn/loads/RampLoad.h"
#include "griddyn/loads/ZipLoad.h"
#include "griddyn/primary/AcBus.h"
#include "griddyn/primary/BusControls.h"
#include "griddyn/primary/DcBus.h"
#include "griddyn/primary/DcBusControls.h"
#include "griddyn/primary/InfiniteBus.h"
#include "griddyn/solvers/SolverInterface.h"
#include "units/units.hpp"
#include "utilities/MatrixDataCompact.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <gtest/gtest.h>
#include <iterator>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

using namespace griddyn;

TEST(BusComparisonTests, DetectsTopologyConfigurationAndElectricalDifferences)
{
    AcBus first;
    AcBus second;
    EXPECT_TRUE(compareBus(&first, &second, true, true));
    second.set("dyntype", "fixangle");
    second.set("basevoltage", 230.0, units::kV);
    second.set("basepower", 75.0, units::MW);
    EXPECT_FALSE(compareBus(&first, &second, false, true));

    auto* firstLoad = new ZipLoad(0.2, 0.1);
    auto* secondLoad = new ZipLoad(0.6, 0.4);
    first.add(firstLoad);
    EXPECT_FALSE(compareBus(&first, &second));
    second.add(secondLoad);
    auto* firstGenerator = new Generator;
    auto* secondGenerator = new Generator;
    firstGenerator->set("p", 0.2);
    firstGenerator->set("q", 0.1);
    secondGenerator->set("p", 0.7);
    secondGenerator->set("q", 0.35);
    first.add(firstGenerator);
    EXPECT_FALSE(compareBus(&first, &second));
    second.add(secondGenerator);

    AcBus firstPeer;
    AcBus secondPeer;
    AcLine firstLink(0.01, 0.1);
    AcLine secondLink(0.01, 0.1);
    firstLink.updateBus(&first, 1);
    firstLink.updateBus(&firstPeer, 2);
    secondLink.updateBus(&second, 1);
    secondLink.updateBus(&secondPeer, 2);
    first.setVoltageAngle(1.02, 0.08);
    second.setVoltageAngle(0.96, -0.04);
    firstLink.updateLocalCache();
    secondLink.updateLocalCache();
    EXPECT_FALSE(compareBus(&first, &second, true, true));

    for (const auto output : {VOLTAGE_IN_LOCATION, ANGLE_IN_LOCATION, FREQUENCY_IN_LOCATION}) {
        EXPECT_DOUBLE_EQ(first.getOutput(output),
                         first.getOutput(noInputs, emptyStateData, cLocalSolverMode, output));
    }
    EXPECT_DOUBLE_EQ(first.getOutput(VOLTAGE_IN_LOCATION), 1.02);
    EXPECT_DOUBLE_EQ(first.getOutput(ANGLE_IN_LOCATION), 0.08);
    EXPECT_EQ(first.outputUnits(VOLTAGE_IN_LOCATION), units::puV);
    EXPECT_EQ(first.outputUnits(ANGLE_IN_LOCATION), units::rad);
    EXPECT_EQ(first.outputUnits(FREQUENCY_IN_LOCATION), units::puHz);
    EXPECT_EQ(first.outputUnits(9), units::defunit);
    EXPECT_DOUBLE_EQ(first.getOutput(9), kNullVal);

    EXPECT_TRUE(compareLink(&firstLink, &secondLink));
    EXPECT_FALSE(compareLink(&firstLink, &secondLink, true));
    for (const auto* field : {"r", "x", "b"}) {
        SCOPED_TRACE(field);
        const double original = secondLink.get(field);
        secondLink.set(field, original + 0.05);
        EXPECT_FALSE(compareLink(&firstLink, &secondLink, false, true));
        secondLink.set(field, original);
        EXPECT_TRUE(compareLink(&firstLink, &secondLink));
    }
    Link differentType;
    EXPECT_FALSE(compareLink(&firstLink, &differentType, false, true));
}

TEST(AcBusControlTests, RegisterRemoveAndNormalizeLocalGeneratorControls)
{
    AcBus bus;
    BusControls controls(&bus);
    Generator first;
    Generator second;
    first.set("pset", 0.5);
    first.set("pmax", 1.4);
    first.set("pmin", 0.2);
    first.set("qmax", 0.6);
    first.set("qmin", -0.4);
    first.set("participation", 2.0);
    first.set("vcontrolfrac", 3.0);
    second.set("pset", 0.3);
    second.set("pmax", 1.0);
    second.set("pmin", 0.1);
    second.set("qmax", 0.5);
    second.set("qmin", -0.2);
    second.set("participation", 1.0);
    second.set("vcontrolfrac", 1.0);

    controls.addPowerControlObject(&bus, false);
    controls.addVoltageControlObject(&bus, false);
    EXPECT_FALSE(controls.hasPowerAdjustments(first.getID()));
    EXPECT_FALSE(controls.hasVoltageAdjustments(first.getID()));
    controls.addPowerControlObject(&first, false);
    controls.addPowerControlObject(&first, false);
    controls.addPowerControlObject(&second, true);
    controls.addVoltageControlObject(&first, true);
    EXPECT_FALSE(controls.checkIdenticalControls());
    controls.addVoltageControlObject(&second, true);
    controls.addVoltageControlObject(&second, true);
    EXPECT_TRUE(controls.checkIdenticalControls());
    ASSERT_EQ(controls.pControlObjects.size(), 2U);
    ASSERT_EQ(controls.vControlObjects.size(), 2U);
    EXPECT_TRUE(controls.hasPowerAdjustments(first.getID()));
    EXPECT_TRUE(controls.hasVoltageAdjustments(second.getID()));
    EXPECT_NEAR(controls.pcfrac[0], 2.0 / 3.0, 1e-12);
    EXPECT_NEAR(controls.pcfrac[1], 1.0 / 3.0, 1e-12);
    EXPECT_DOUBLE_EQ(controls.vcfrac[0], 0.75);
    EXPECT_DOUBLE_EQ(controls.vcfrac[1], 0.25);
    EXPECT_NEAR(controls.Pmax, 2.4, 1e-12);
    EXPECT_NEAR(controls.Pmin, 0.3, 1e-12);
    EXPECT_NEAR(controls.Qmax, 1.1, 1e-12);
    EXPECT_NEAR(controls.Qmin, -0.6, 1e-12);
    EXPECT_NEAR(controls.getAdjustableCapacityUp(1.0), 1.6, 1e-12);
    EXPECT_NEAR(controls.getAdjustableCapacityDown(1.0), 0.5, 1e-12);

    second.set("pmax", 1.2);
    second.set("qmax", 0.7);
    controls.updatePowerControlLimits();
    controls.updateVoltageControlLimits();
    EXPECT_NEAR(controls.Pmax, 2.6, 1e-12);
    EXPECT_NEAR(controls.Qmax, 1.3, 1e-12);
    controls.removePowerControlObject(second.getID(), true);
    controls.removeVoltageControlObject(first.getID(), true);
    EXPECT_FALSE(controls.checkIdenticalControls());
    EXPECT_FALSE(controls.hasPowerAdjustments(second.getID()));
    EXPECT_FALSE(controls.hasVoltageAdjustments(first.getID()));
    EXPECT_DOUBLE_EQ(controls.Pmax, 1.4);
    EXPECT_DOUBLE_EQ(controls.Qmax, 0.7);
    EXPECT_DOUBLE_EQ(controls.vcfrac[0], 1.0);

    controls.removePowerControlObject(first.getID(), true);
    controls.removeVoltageControlObject(second.getID(), true);
    EXPECT_TRUE(controls.checkIdenticalControls());
    EXPECT_DOUBLE_EQ(controls.Pmax, 0.0);
    EXPECT_DOUBLE_EQ(controls.Qmax, 0.0);
}

TEST(AcBusControlTests, MergeChoosesStableMasterAcrossGroups)
{
    AcBus first;
    AcBus second;
    AcBus third;
    AcBus fourth;
    DcBus dcBus;
    first.mergeBus(&dcBus);
    EXPECT_FALSE(first.checkFlag(AcBus::SLAVE_BUS));
    second.mergeBus(&first);
    fourth.mergeBus(&third);
    EXPECT_FALSE(first.checkFlag(AcBus::SLAVE_BUS));
    EXPECT_TRUE(second.checkFlag(AcBus::SLAVE_BUS));
    EXPECT_FALSE(third.checkFlag(AcBus::SLAVE_BUS));
    EXPECT_TRUE(fourth.checkFlag(AcBus::SLAVE_BUS));
    fourth.mergeBus(&second);
    EXPECT_TRUE(third.checkFlag(AcBus::SLAVE_BUS));
    EXPECT_TRUE(fourth.checkFlag(AcBus::SLAVE_BUS));
    first.mergeBus(&fourth);
    third.unmergeBus(&dcBus);
    fourth.unmergeBus(&second);
    EXPECT_FALSE(first.checkFlag(AcBus::SLAVE_BUS));
    EXPECT_FALSE(second.checkFlag(AcBus::SLAVE_BUS));
    EXPECT_FALSE(third.checkFlag(AcBus::SLAVE_BUS));
    EXPECT_FALSE(fourth.checkFlag(AcBus::SLAVE_BUS));
}

TEST(AcBusConvergenceTests, LocalAndSolverStateCorrectionsReducePowerMismatch)
{
    class ConvergenceProbe: public AcBus {
      public:
        using AcBus::AcBus;
        using AcBus::computeError;
    };
    GridDynSimulation simulation("local_convergence");
    auto* slack = new AcBus("slack");
    auto* demand = new ConvergenceProbe("demand");
    slack->set("type", "slk");
    slack->setVoltageAngle(1.0, 0.0);
    slack->add(new Generator);
    demand->add(new ZipLoad(0.5, 0.2));
    simulation.add(slack);
    simulation.add(demand);
    auto* line = new AcLine(0.01, 0.1);
    line->updateBus(slack, 1);
    line->updateBus(demand, 2);
    simulation.add(line);
    ASSERT_EQ(simulation.pFlowInitialize(), FUNCTION_EXECUTION_SUCCESS);
    const auto stateCount = simulation.stateSize(cPflowSolverMode);
    ASSERT_GT(stateCount, 0);
    std::vector<double> state(stateCount, 0.0);
    simulation.guessState(0.0, state.data(), nullptr, cPflowSolverMode);
    const auto voltage = demand->getOutputLoc(cPflowSolverMode, VOLTAGE_IN_LOCATION);
    const auto angle = demand->getOutputLoc(cPflowSolverMode, ANGLE_IN_LOCATION);
    ASSERT_NE(voltage, kNullLocation);
    ASSERT_NE(angle, kNullLocation);
    ASSERT_LT(voltage, std::ssize(state));
    ASSERT_LT(angle, std::ssize(state));
    StateData data(0.0, state.data());
    EXPECT_DOUBLE_EQ(slack->getVoltage(data, cPflowSolverMode), 1.0);
    EXPECT_DOUBLE_EQ(slack->getAngle(data, cPflowSolverMode), 0.0);
    for (auto mode : {ConvergeMode::SINGLE_ITERATION,
                      ConvergeMode::LOCAL_ITERATION,
                      ConvergeMode::FORCE_STRONG_ITERATION}) {
        SCOPED_TRACE(static_cast<int>(mode));
        state[voltage] = 0.9;
        state[angle] = 0.15;
        const double initialError = demand->computeError(data, cPflowSolverMode);
        ASSERT_GT(initialError, 0.5);
        demand->converge(0.0, state.data(), nullptr, cPflowSolverMode, mode, 1e-8);
        EXPECT_LT(demand->computeError(data, cPflowSolverMode), initialError);
        EXPECT_TRUE(std::isfinite(state[voltage]));
        EXPECT_GT(state[voltage], 0.0);
    }

    // Exercise the high-error voltage correction with an initially high voltage.
    state[voltage] = 1.2;
    state[angle] = -0.05;
    const double highInitialError = demand->computeError(data, cPflowSolverMode);
    ASSERT_GT(highInitialError, 2.0);
    demand->converge(
        0.0, state.data(), nullptr, cPflowSolverMode, ConvergeMode::HIGH_ERROR_ONLY, 1e-8);
    EXPECT_LT(demand->computeError(data, cPflowSolverMode), highInitialError);
    EXPECT_TRUE(std::isfinite(state[voltage]));
    EXPECT_GT(state[voltage], 0.0);

    state[voltage] = 0.5;
    state[angle] = -0.05;
    demand->converge(
        0.0, state.data(), nullptr, cPflowSolverMode, ConvergeMode::FORCE_VOLTAGE_ONLY, 1e-8);
    EXPECT_GT(state[voltage], 0.5);
    EXPECT_DOUBLE_EQ(state[angle], -0.05);

    for (int mode : {0, 1}) {
        SCOPED_TRACE(mode);
        demand->setVoltageAngle(0.9, 0.1);
        const double initialError = demand->computeError(emptyStateData, cLocalSolverMode);
        demand->localConverge(cLocalSolverMode, mode, 1e-8);
        EXPECT_LT(demand->computeError(emptyStateData, cLocalSolverMode), initialError);
        EXPECT_GT(demand->getVoltage(), 0.0);
    }
}

namespace {
class PowerflowInitializedBus: public GridBus {
  public:
    using GridBus::GridBus;

    void markPowerflowInitialized() { opFlags.set(POWERFLOW_INITIALIZED); }
};

class FixedCapacityLink: public Link {
  public:
    explicit FixedCapacityLink(double capacity): transferCapacity(capacity) {}

    [[nodiscard]] double getMaxTransfer() const override { return transferCapacity; }

  private:
    double transferCapacity;
};

class SampledAcBus: public AcBus {
  public:
    [[nodiscard]] double angleRate() const { return m_dstate_dt[ANGLE_IN_LOCATION]; }
    [[nodiscard]] double voltageRate() const { return m_dstate_dt[VOLTAGE_IN_LOCATION]; }
};

class KeyGeneratorProbe: public DynamicGenerator {
  public:
    KeyGeneratorProbe(): DynamicGenerator(DynModel::SIMPLE)
    {
        opFlags.set(Generator::INTERNAL_FREQUENCY_CALCULATION);
    }
};

// Use public size/offset APIs so the numerical checks exercise real solver layouts.
void expectJacobianMatchesResidual(GridBus& bus, const SolverMode& mode)
{
    const auto count = bus.stateSize(mode);
    ASSERT_GT(count, 0U);
    ASSERT_LT(count, 6U);
    bus.setOffset(0, mode);
    std::vector<double> state(count, 1.1);
    MatrixDataCompact<6, 6> jacobian;
    StateData data(0.0, state.data());
    bus.jacobianElements(noInputs, data, jacobian, {}, mode);
    constexpr double delta = 1.0e-6;
    for (index_t column = 0; column < count; ++column) {
        std::vector<double> lower(count + 1, 12345.0);
        std::vector<double> upper(count + 1, 12345.0);
        state[column] -= delta;
        bus.residual(noInputs, data, lower.data(), mode);
        state[column] += 2.0 * delta;
        bus.residual(noInputs, data, upper.data(), mode);
        state[column] -= delta;
        EXPECT_DOUBLE_EQ(lower[count], 12345.0);
        EXPECT_DOUBLE_EQ(upper[count], 12345.0);
        for (index_t row = 0; row < count; ++row) {
            EXPECT_NEAR(jacobian.at(row, column), (upper[row] - lower[row]) / (2.0 * delta), 1.0e-7)
                << "row=" << row << " column=" << column;
        }
    }
}
}  // namespace

TEST(BusTests, ConnectedFlagMatchesRequestedState)
{
    GridBus bus("bus");
    ASSERT_TRUE(bus.isConnected());

    bus.setFlag("connected", false);
    EXPECT_FALSE(bus.isConnected());
    bus.setFlag("connected", false);
    EXPECT_FALSE(bus.isConnected());

    bus.setFlag("connected", true);
    EXPECT_TRUE(bus.isConnected());
    bus.setFlag("connected", true);
    EXPECT_TRUE(bus.isConnected());
}

TEST(BusTests, AcBusConnectedFlagMatchesRequestedState)
{
    AcBus bus("ac_bus");
    ASSERT_TRUE(bus.isConnected());

    bus.setFlag("connected", false);
    EXPECT_FALSE(bus.isConnected());
    bus.setFlag("connected", true);
    EXPECT_TRUE(bus.isConnected());
}

TEST(BusTests, BaseVoltageUnitsPropagateToAttachedComponents)
{
    auto* generator = new Generator("generator");
    auto* load = new GridLoad("load");
    GridBus bus("bus");
    bus.add(generator);
    bus.add(load);

    bus.set("basevoltage", 230000.0, units::V);

    EXPECT_DOUBLE_EQ(bus.get("basevoltage", units::V), 230000.0);
    EXPECT_DOUBLE_EQ(generator->get("basevoltage", units::V), 230000.0);
    EXPECT_DOUBLE_EQ(load->get("basevoltage", units::V), 230000.0);
}

TEST(BusTests, ZipLoadBaseVoltageUsesExplicitUnitsAtApiBoundary)
{
    auto* zip = new ZipLoad("zip");
    GridBus bus("bus");
    bus.add(zip);

    EXPECT_DOUBLE_EQ(zip->get("basevoltage"), 120.0);
    EXPECT_DOUBLE_EQ(zip->get("basevoltage", units::V), 120000.0);
    zip->set("basevoltage", 200000.0, units::V);
    EXPECT_DOUBLE_EQ(zip->get("vbase"), 200.0);
    EXPECT_DOUBLE_EQ(zip->get("basevoltage", units::V), 200000.0);

    bus.set("basevoltage", 200.0, units::kV);
    auto* ramp = new loads::RampLoad("ramp");
    bus.add(ramp);
    EXPECT_DOUBLE_EQ(ramp->get("basevoltage", units::V), 200000.0);
    std::unique_ptr<ZipLoad> copy(static_cast<ZipLoad*>(zip->clone()));
    EXPECT_DOUBLE_EQ(copy->get("basevoltage", units::V), 200000.0);
}

TEST(BusTests, ZipLoadVoltageLimitsUseTheBusBaseInVolts)
{
    GridBus bus("bus");
    bus.set("basevoltage", 12.47, units::kV);
    auto* zip = new ZipLoad(1.0, 0.0);
    bus.add(zip);
    zip->set("vpqmin", 11.223, units::kV);
    zip->set("vpqmax", 13717.0, units::V);

    EXPECT_NEAR(zip->getRealPower(0.8), (0.8 * 0.8) / (0.9 * 0.9), 1e-9);
    EXPECT_DOUBLE_EQ(zip->getRealPower(1.0), 1.0);
    EXPECT_NEAR(zip->getRealPower(1.2), (1.2 * 1.2) / (1.1 * 1.1), 1e-9);
}

TEST(BusTests, InfiniteBusRampsUsePhysicalRatesAndIntegratedFrequency)
{
    infiniteBus bus(1.0, 0.0, "ramp_bus");
    bus.set("basevoltage", 20.0, units::kV);
    bus.set("basefrequency", 50.0, units::Hz);
    bus.set("dvdt", 1.0, units::kV / units::s);
    bus.set("dfdt", 0.5, units::Hz / units::s);
    bus.pFlowInitializeA(0.0, 0);

    double unusedState = 0.0;
    StateData state{2.0, &unusedState};
    EXPECT_NEAR(bus.getVoltage(state, cLocalSolverMode), 1.1, 1e-12);
    EXPECT_NEAR(bus.getFreq(state, cLocalSolverMode), 1.02, 1e-12);
    EXPECT_NEAR(bus.getAngle(state, cLocalSolverMode), 2.0 * kPI, 1e-12);
    bus.timestep(1.0, noInputs, cLocalSolverMode);
    bus.timestep(2.0, noInputs, cLocalSolverMode);
    EXPECT_NEAR(bus.getAngle(state, cLocalSolverMode), 2.0 * kPI, 1e-12);
}

TEST(BusTests, CheckCapableRejectsLoadAboveMaximumGeneration)
{
    auto* generator = new Generator("generator");
    auto* load = new GridLoad(2.0, 0.0, "load");
    PowerflowInitializedBus bus("bus");
    generator->set("pmin", 0.0);
    generator->set("pmax", 1.0);
    bus.add(generator);
    bus.add(load);
    bus.markPowerflowInitialized();

    EXPECT_FALSE(bus.checkCapable());
}

TEST(BusTests, CheckCapableRejectsMinimumGenerationAboveLoad)
{
    auto* generator = new Generator("generator");
    PowerflowInitializedBus bus("bus");
    generator->set("pmin", 1.0);
    generator->set("pmax", 2.0);
    bus.add(generator);
    bus.markPowerflowInitialized();

    EXPECT_FALSE(bus.checkCapable());
}

TEST(BusTests, CheckCapableAcceptsFeasibleGenerationRange)
{
    auto* generator = new Generator("generator");
    auto* load = new GridLoad(0.5, 0.0, "load");
    PowerflowInitializedBus bus("bus");
    generator->set("pmin", 0.0);
    generator->set("pmax", 1.0);
    bus.add(generator);
    bus.add(load);
    bus.markPowerflowInitialized();

    EXPECT_TRUE(bus.checkCapable());
}

TEST(BusTests, CheckCapableAllowsOnlyConfiguredSolverToleranceAtCapacityBoundaries)
{
    GridDynSimulation simulation("capacity_tolerance");
    simulation.set("tolerance", 1.0e-4);
    EXPECT_DOUBLE_EQ(simulation.get("tolerance"), 1.0e-4);
    EXPECT_DOUBLE_EQ(simulation.get("rtol"), 1.0e-4);
    auto* bus = new PowerflowInitializedBus("bus");
    auto* generator = new Generator("generator");
    auto* load = new GridLoad(0.3 + 5.0e-5, 0.0, "load");
    generator->set("pmin", 0.0);
    generator->set("pmax", 0.3);
    bus->add(generator);
    bus->add(load);
    bus->markPowerflowInitialized();
    simulation.add(bus);

    EXPECT_TRUE(bus->checkCapable());
    load->set("p", 0.3 + 2.0e-4);
    EXPECT_FALSE(bus->checkCapable());

    load->set("p", 0.2);
    generator->set("pmin", 0.2 + 5.0e-5);
    EXPECT_TRUE(bus->checkCapable());
    generator->set("pmin", 0.2 + 2.0e-4);
    EXPECT_FALSE(bus->checkCapable());

    const auto solver = simulation.getSolverInterface("powerflow");
    ASSERT_NE(solver, nullptr);
    solver->set("tolerance", 1.0e-6);
    load->set("p", 0.3 + 5.0e-7);
    generator->set("pmin", 0.0);
    EXPECT_TRUE(bus->checkCapable());
    load->set("p", 0.3 + 2.0e-6);
    EXPECT_FALSE(bus->checkCapable());
}

TEST(BusTests, CheckCapableIgnoresDisabledGeneration)
{
    auto* generator = new Generator("generator");
    auto* load = new GridLoad(1.0, 0.0, "load");
    PowerflowInitializedBus bus("bus");
    generator->set("pmin", 0.0);
    generator->set("pmax", 2.0);
    bus.add(generator);
    bus.add(load);
    generator->disable();
    bus.markPowerflowInitialized();

    EXPECT_FALSE(bus.checkCapable());
}

TEST(BusTests, CheckCapableIgnoresDisabledLoad)
{
    auto* load = new GridLoad(1.0, 0.0, "load");
    PowerflowInitializedBus bus("bus");
    bus.add(load);
    load->disable();
    bus.markPowerflowInitialized();

    EXPECT_TRUE(bus.checkCapable());
}

TEST(BusTests, CheckCapableIgnoresDisabledLinkTransfer)
{
    auto* load = new GridLoad(1.0, 0.0, "load");
    FixedCapacityLink link(2.0);
    PowerflowInitializedBus bus("bus");
    bus.add(&link);
    bus.add(load);
    link.disable();
    bus.markPowerflowInitialized();

    EXPECT_FALSE(bus.checkCapable());
}

TEST(BusTests, AlternateConstructorsSupportCachingAndDisconnect)
{
    GridBus fixed(1.04, 0.2);
    AcBus acBus(1.04, 0.2);
    for (GridBus* bus : std::array<GridBus*, 2>{&fixed, &acBus}) {
        bus->updateLocalCache(noInputs, emptyStateData, cLocalSolverMode);
        ASSERT_EQ(bus->getOutputsRef().size(), 3U);
        EXPECT_DOUBLE_EQ(bus->getOutputsRef()[VOLTAGE_IN_LOCATION], 1.04);
        EXPECT_DOUBLE_EQ(bus->getOutputsRef()[ANGLE_IN_LOCATION], 0.2);
        bus->disconnect();
        EXPECT_FALSE(bus->isConnected());
        EXPECT_DOUBLE_EQ(bus->getVoltage(), 0.0);
    }
}

TEST(BusTests, LoadRemovalPreservesSubsequentRemovalAndReplacement)
{
    auto first = makeOwningPtr<GridLoad>("first");
    auto second = makeOwningPtr<GridLoad>("second");
    auto third = makeOwningPtr<GridLoad>("third");
    auto replacement = makeOwningPtr<GridLoad>("replacement");
    GridBus bus;
    bus.add(first.get());
    bus.add(second.get());
    bus.add(third.get());
    bus.remove(first.get());
    EXPECT_EQ(bus.getLoad(0), second.get());
    bus.replaceLoad(third.get(), replacement.get());
    EXPECT_EQ(bus.getLoad(1), replacement.get());
    bus.remove(second.get());
    bus.remove(replacement.get());
    EXPECT_EQ(bus.getLoad(), nullptr);
    EXPECT_DOUBLE_EQ(bus.get("subobjectcount"), 0.0);
}

TEST(BusTests, GeneratorRemovalPreservesSubsequentRemovalAndReplacement)
{
    auto first = makeOwningPtr<Generator>("first");
    auto second = makeOwningPtr<Generator>("second");
    auto third = makeOwningPtr<Generator>("third");
    auto replacement = makeOwningPtr<Generator>("replacement");
    GridBus bus;
    bus.add(first.get());
    bus.add(second.get());
    bus.add(third.get());
    bus.remove(first.get());
    EXPECT_EQ(bus.getGen(0), second.get());
    bus.replaceGenerator(third.get(), replacement.get());
    EXPECT_EQ(bus.getGen(1), replacement.get());
    bus.remove(second.get());
    bus.remove(replacement.get());
    EXPECT_EQ(bus.getGen(), nullptr);
    EXPECT_DOUBLE_EQ(bus.get("subobjectcount"), 0.0);
}

TEST(BusTests, ReplacementHandlesAliasedComponentsWithoutCorruptingOwnership)
{
    GridBus bus;
    auto* first = new Generator("first");
    auto* second = new Generator("second");
    auto* load = new GridLoad("load");
    auto* otherLoad = new GridLoad("otherLoad");
    bus.add(first);
    bus.add(second);
    bus.add(load);
    bus.add(otherLoad);
    bus.replaceGenerator(first, first);
    bus.replaceLoad(load, load);
    EXPECT_THROW(bus.replaceGenerator(first, second), ObjectAddFailure);
    EXPECT_THROW(bus.replaceLoad(load, otherLoad), ObjectAddFailure);
    EXPECT_EQ(bus.getGen(0), first);
    EXPECT_EQ(bus.getGen(1), second);
    EXPECT_EQ(bus.getLoad(0), load);
    EXPECT_EQ(bus.getLoad(1), otherLoad);
}

TEST(BusTests, BulkUpdatesReachOwnedComponents)
{
    GridBus bus;
    auto* generator = new Generator;
    auto* load = new GridLoad;
    bus.add(generator);
    bus.add(load);
    bus.set("basepower", 50.0);
    EXPECT_DOUBLE_EQ(generator->basePower(), 50.0);
    EXPECT_DOUBLE_EQ(load->basePower(), 50.0);
    bus.setAll("all", "basefrequency", 50.0, units::Hz);
    EXPECT_NEAR(generator->get("basefrequency", units::Hz), 50.0, 1.0e-10);
    EXPECT_NEAR(load->get("basefrequency", units::Hz), 50.0, 1.0e-10);
}

TEST(BusTests, ReactiveGenerationUsesSystemPowerBase)
{
    GridBus bus;
    bus.set("basepower", 50.0);
    bus.set("q", 25.0, units::MVAR);
    ASSERT_NE(bus.getGen(), nullptr);
    EXPECT_DOUBLE_EQ(bus.getGen()->getReactivePower(), -0.5);
}

TEST(BusTests, DefaultBaseVoltageReachesNewAndExistingComponentsInVolts)
{
    GridBus bus;
    auto* generator = new Generator;
    bus.add(generator);
    EXPECT_DOUBLE_EQ(generator->get("basevoltage", units::V), 120000.0);
    bus.set("basevoltage", 200.0);
    auto* load = new GridLoad;
    bus.add(load);
    EXPECT_DOUBLE_EQ(bus.baseVoltage(), 200000.0);
    EXPECT_DOUBLE_EQ(generator->get("basevoltage", units::V), 200000.0);
    EXPECT_DOUBLE_EQ(load->get("basevoltage", units::V), 200000.0);
    auto* replacement = new GridLoad;
    bus.replaceLoad(load, replacement);
    EXPECT_DOUBLE_EQ(replacement->get("basevoltage", units::V), 200000.0);
    bus.set("voltage", 190.0, units::kV);
    EXPECT_DOUBLE_EQ(bus.getVoltage(), 0.95);
    EXPECT_DOUBLE_EQ(bus.get("voltage", units::V), 190000.0);
}

TEST(BusTests, DirectPathsFollowUnbranchedActiveLinks)
{
    GridBus start("start");
    GridBus middle("middle");
    GridBus target("target");
    GridBus branch("branch");
    Link first("first");
    Link second("second");
    Link extra("extra");
    first.updateBus(&start, 1);
    first.updateBus(&middle, 2);
    second.updateBus(&middle, 1);
    second.updateBus(&target, 2);
    EXPECT_TRUE(start.directPath(&target));
    EXPECT_EQ(start.getDirectPath(&target),
              (std::vector<GridComponent*>{&start, &first, &second, &target}));
    EXPECT_TRUE(middle.directPath(&target, &first));
    extra.updateBus(&middle, 1);
    extra.updateBus(&branch, 2);
    EXPECT_FALSE(start.directPath(&target));
    extra.disable();
    EXPECT_TRUE(start.directPath(&target));
    second.disconnect();
    EXPECT_FALSE(start.directPath(&target));
    EXPECT_FALSE(start.directPath(nullptr));
}

TEST(BusTests, DirectPathTerminatesOnCycles)
{
    GridBus first("first");
    GridBus second("second");
    GridBus third("third");
    GridBus absent("absent");
    Link one("one");
    Link two("two");
    Link three("three");
    one.updateBus(&first, 1);
    one.updateBus(&second, 2);
    two.updateBus(&second, 1);
    two.updateBus(&third, 2);
    three.updateBus(&third, 1);
    three.updateBus(&first, 2);
    EXPECT_TRUE(first.getDirectPath(&absent, &three).empty());
}

TEST(AcBusTests, VoltageAndPowerLimitsRespectExplicitUnits)
{
    AcBus bus;
    bus.set("basevoltage", 200.0);
    bus.set("basepower", 50.0);
    bus.set("voltage", 190.0, units::kV);
    bus.set("vtarget", 210.0, units::kV);
    bus.set("vmin", 180.0, units::kV);
    bus.set("vmax", 220.0, units::kV);
    bus.set("pmin", 10.0, units::MW);
    bus.set("pmax", 40.0, units::MW);
    bus.set("qmin", -15.0, units::MVAR);
    bus.set("qmax", 20.0, units::MVAR);
    EXPECT_DOUBLE_EQ(bus.getVoltage(), 0.95);
    EXPECT_DOUBLE_EQ(bus.get("vtarget"), 1.05);
    EXPECT_DOUBLE_EQ(bus.get("vmin"), 0.9);
    EXPECT_DOUBLE_EQ(bus.get("vmax"), 1.1);
    EXPECT_DOUBLE_EQ(bus.get("pmin", units::MW), 10.0);
    EXPECT_DOUBLE_EQ(bus.get("pmax", units::MW), 40.0);
    EXPECT_DOUBLE_EQ(bus.get("qmin", units::MVAR), -15.0);
    EXPECT_DOUBLE_EQ(bus.get("qmax", units::MVAR), 20.0);
}

TEST(AcBusTests, PowerMinimumInitializationDoesNotOverwriteReactiveMinimum)
{
    AcBus bus;
    bus.set("vtol", 1.0e-6);
    bus.set("atol", 1.0e-6);
    bus.set("type", "slk");
    bus.set("pmin", 0.2);
    auto* generator = new Generator;
    generator->set("qmin", -0.4);
    bus.add(generator);
    bus.pFlowInitializeA(0.0, 0);
    EXPECT_DOUBLE_EQ(generator->getPmin(), 0.2);
    EXPECT_DOUBLE_EQ(generator->getQmin(), -0.4);
}

TEST(AcBusTests, ReactiveLimitBypassPreservesBoundsAndDispatchesBeyondThem)
{
    for (const auto busType : {"pv", "slk"}) {
        for (const double requiredQ : {-0.3, 0.3}) {
            for (const bool ignoreLimits : {false, true}) {
                SCOPED_TRACE(busType);
                SCOPED_TRACE(requiredQ);
                SCOPED_TRACE(ignoreLimits);
                AcBus bus;
                bus.set("type", busType);
                bus.set("vtol", 1e-6);
                bus.set("atol", 1e-6);
                auto* generator = new Generator;
                generator->set("qmin", -0.1);
                generator->set("qmax", 0.1);
                bus.add(generator);
                bus.add(new ZipLoad(0.0, requiredQ));
                const auto flags = ignoreLimits ? (1U << IGNORE_REACTIVE_POWER_LIMITS) : 0U;
                bus.pFlowInitializeA(0.0, flags);
                bus.pFlowInitializeB();
                bus.powerFlowAdjust(noInputs, flags, CheckLevel::FULL_CHECK);
                if (ignoreLimits) {
                    EXPECT_EQ(bus.getType(),
                              std::string_view(busType) == "pv" ? GridBus::BusType::PV :
                                                                  GridBus::BusType::SLK);
                    EXPECT_NEAR(-generator->getReactivePower(), requiredQ, 1e-12);
                } else {
                    EXPECT_EQ(bus.getType(),
                              std::string_view(busType) == "pv" ? GridBus::BusType::PQ :
                                                                  GridBus::BusType::AFIX);
                    EXPECT_NEAR(-generator->getReactivePower(),
                                std::copysign(0.1, requiredQ),
                                1e-12);
                }
                EXPECT_DOUBLE_EQ(generator->getQmin(), -0.1);
                EXPECT_DOUBLE_EQ(generator->getQmax(), 0.1);
            }
        }
    }
}

TEST(AcBusTests, PvRecoveryUsesTheAppliedReactiveLimit)
{
    for (const double requiredQ : {-0.3, 0.3}) {
        SCOPED_TRACE(requiredQ);
        AcBus bus;
        bus.set("type", "pv");
        bus.set("vtol", 1e-6);
        bus.set("atol", 1e-6);
        auto* generator = new Generator;
        generator->set("qmin", -0.1);
        generator->set("qmax", 0.1);
        bus.add(generator);
        bus.add(new ZipLoad(0.0, requiredQ));
        bus.pFlowInitializeA(0.0, 0);
        bus.pFlowInitializeB();

        EXPECT_EQ(bus.powerFlowAdjust(noInputs, 0, CheckLevel::FULL_CHECK),
                  ChangeCode::JACOBIAN_CHANGE);
        ASSERT_EQ(bus.getType(), GridBus::BusType::PQ);
        const double bound = std::copysign(0.1, requiredQ);
        EXPECT_DOUBLE_EQ(-generator->getReactivePower(), bound);

        // The estimated Q requirement differs from the actual fixed generator Q.
        const double voltageDeviation = std::copysign(0.01, requiredQ);
        bus.set("voltage", 1.0 - voltageDeviation);
        EXPECT_EQ(bus.powerFlowAdjust(noInputs, 0, CheckLevel::FULL_CHECK), ChangeCode::NO_CHANGE);
        EXPECT_EQ(bus.getType(), GridBus::BusType::PQ);
        EXPECT_DOUBLE_EQ(-generator->getReactivePower(), bound);

        bus.set("voltage", 1.0 + voltageDeviation);
        EXPECT_EQ(bus.powerFlowAdjust(noInputs, 0, CheckLevel::FULL_CHECK),
                  ChangeCode::JACOBIAN_CHANGE);
        EXPECT_EQ(bus.getType(), GridBus::BusType::PV);
        EXPECT_DOUBLE_EQ(bus.getVoltage(), 1.0);
    }
}

TEST(AcBusTests, SwingLimitChecksUseTheMagnitudeOfTheViolatedBound)
{
    AcBus bus;
    bus.set("type", "afix");
    bus.set("vtol", 1e-6);
    bus.set("atol", 1e-6);
    auto* generator = new Generator;
    generator->set("pmin", -0.1);
    generator->set("pmax", 0.1);
    bus.add(generator);
    bus.add(new ZipLoad(-0.1009, 0.0));
    bus.pFlowInitializeA(0.0, 0);
    bus.pFlowInitializeB();
    EXPECT_TRUE(bus.checkSwingPowerLimit(1.0));
    EXPECT_FALSE(bus.checkSwingPowerLimit(0.0));
    EXPECT_EQ(bus.getType(), GridBus::BusType::AFIX);
    EXPECT_DOUBLE_EQ(generator->getPmin(), -0.1);
    EXPECT_DOUBLE_EQ(generator->getPmax(), 0.1);
}

TEST(AcBusTests, ClonePreservesTargetsAndBusTypes)
{
    AcBus original;
    original.set("type", "slk");
    original.set("dyntype", "fixedvoltage");
    original.set("vtarget", 1.04);
    original.set("atarget", 0.3);
    std::unique_ptr<AcBus> copy(static_cast<AcBus*>(original.clone()));
    EXPECT_DOUBLE_EQ(copy->get("atarget"), 0.3);
    EXPECT_DOUBLE_EQ(copy->get("vtarget"), 1.04);
    EXPECT_EQ(copy->getType(), original.getType());
    EXPECT_EQ(copy->getDynType(), original.getDynType());
}

TEST(AcBusTests, FrequencyEstimatorCanBeEnabledAndDisabledBeforeInitialization)
{
    AcBus bus;
    bus.setFlag("compute_frequency", true);
    EXPECT_TRUE(bus.getFlag("compute_frequency"));
    EXPECT_DOUBLE_EQ(bus.get("subobjectcount"), 1.0);
    bus.setFlag("compute_frequency", false);
    EXPECT_FALSE(bus.getFlag("compute_frequency"));
    EXPECT_DOUBLE_EQ(bus.get("subobjectcount"), 0.0);
    bus.setFlag("use_frequency", true);
    EXPECT_TRUE(bus.getFlag("compute_frequency"));
    bus.configureFrequencyFilter(0.02, 0.1, 60.0);
    EXPECT_DOUBLE_EQ(bus.get("subobjectcount"), 1.0);
    bus.setFlag("use_frequency", false);
    EXPECT_FALSE(bus.getFlag("use_frequency"));
    EXPECT_DOUBLE_EQ(bus.get("subobjectcount"), 0.0);
    stringVec parameters;
    bus.getParameterStrings(parameters, ParamStringType::flags);
    EXPECT_NE(std::find(parameters.begin(), parameters.end(), "compute_frequency"),
              parameters.end());
}

TEST(AcBusTests, StoredFrequencyRemainsAvailableBeforeEstimatorInitialization)
{
    AcBus bus;
    bus.set("frequency", 1.02);
    bus.setFlag("compute_frequency", true);

    EXPECT_DOUBLE_EQ(bus.getFreq(emptyStateData, cDynAlgSolverMode), 1.02);
    EXPECT_DOUBLE_EQ(bus.getFreq(emptyStateData, cLocalSolverMode), 1.02);
    EXPECT_EQ(bus.getOutputLoc(cPflowSolverMode, FREQUENCY_IN_LOCATION), kNullLocation);
    EXPECT_EQ(bus.getOutputLoc(cDynAlgSolverMode, FREQUENCY_IN_LOCATION), kNullLocation);
}

TEST(AcBusTests, InternalGeneratorFrequencyHasNoLocationInAlgebraicOnlyMode)
{
    AcBus bus;
    auto* generator = new KeyGeneratorProbe();
    bus.add(generator);
    bus.dynInitializeA(0.0, 0);
    bus.stateSize(cDynAlgSolverMode);
    bus.setOffset(0, cDynAlgSolverMode);

    EXPECT_EQ(bus.getOutputLoc(cDynAlgSolverMode, FREQUENCY_IN_LOCATION), kNullLocation);

    const auto differentialSize = bus.stateSize(cDaeSolverMode);
    bus.setOffset(0, cDaeSolverMode);
    const auto frequencyLocation = bus.getOutputLoc(cDaeSolverMode, FREQUENCY_IN_LOCATION);
    EXPECT_NE(frequencyLocation, kNullLocation);
    EXPECT_LT(frequencyLocation, differentialSize);
}

TEST(AcBusTests, SampledAngleRateUsesConsecutiveSamples)
{
    SampledAcBus bus;
    bus.set("vtol", 1.0e-6);
    bus.set("atol", 1.0e-6);
    bus.set("angle", 0.2);
    bus.pFlowInitializeA(0.0, 0);
    bus.pFlowInitializeB();
    bus.stateSize(cDynAlgSolverMode);
    bus.setOffset(0, cDynAlgSolverMode);
    std::array<double, 2> state{};
    const auto& offsets = bus.getOffsets(cDynAlgSolverMode);
    state[offsets.vOffset] = 1.0;
    state[offsets.aOffset] = 0.3;
    bus.setState(1.0, state.data(), nullptr, cDynAlgSolverMode);
    EXPECT_NEAR(bus.angleRate(), 0.1, 1.0e-12);
    state[offsets.aOffset] = 0.4;
    bus.setState(2.0, state.data(), nullptr, cDynAlgSolverMode);
    EXPECT_NEAR(bus.angleRate(), 0.1, 1.0e-12);
    bus.setState(3.0, state.data(), nullptr, cDynAlgSolverMode);
    EXPECT_DOUBLE_EQ(bus.angleRate(), 0.0);
}

TEST(AcBusTests, SampledRatesUseAcceptedStatesAcrossPredictorSteps)
{
    SampledAcBus bus;
    bus.set("vtol", 1.0e-6);
    bus.set("atol", 1.0e-6);
    bus.pFlowInitializeA(0.0, 0);
    bus.pFlowInitializeB();
    bus.stateSize(cDynAlgSolverMode);
    bus.setOffset(0, cDynAlgSolverMode);
    std::array<double, 2> state{};
    const auto& offsets = bus.getOffsets(cDynAlgSolverMode);
    state[offsets.vOffset] = 1.1;
    state[offsets.aOffset] = 0.3;
    bus.setState(1.0, state.data(), nullptr, cDynAlgSolverMode);
    bus.timestep(1.5, noInputs, cDynAlgSolverMode);

    state[offsets.vOffset] = 1.2;
    state[offsets.aOffset] = 0.4;
    bus.setState(2.0, state.data(), nullptr, cDynAlgSolverMode);
    EXPECT_NEAR(bus.voltageRate(), 0.1, 1.0e-12);
    EXPECT_NEAR(bus.angleRate(), 0.1, 1.0e-12);
}

TEST(BusTests, StateAccessFallsBackWithoutAnExternalState)
{
    AcBus acBus;
    DcBus dcBus;
    for (GridBus* bus : std::array<GridBus*, 2>{&acBus, &dcBus}) {
        bus->setVoltageAngle(1.03, 0.25);
        bus->stateSize(cPflowSolverMode);
        bus->setOffset(0, cPflowSolverMode);
        EXPECT_DOUBLE_EQ(bus->getVoltage(emptyStateData, cPflowSolverMode), 1.03);
        EXPECT_DOUBLE_EQ(bus->getVoltage(nullptr, cPflowSolverMode), 1.03);
        EXPECT_DOUBLE_EQ(bus->getAngle(emptyStateData, cPflowSolverMode), 0.25);
    }
}

TEST(BusTests, PartitionedVoltageAccessUsesPairedAlgebraicState)
{
    AcBus acBus;
    DcBus dcBus;
    SolverMode differential = cDynDiffSolverMode;
    differential.pairedOffsetIndex = DYNAMIC_ALGEBRAIC;
    for (GridBus* bus : std::array<GridBus*, 2>{&acBus, &dcBus}) {
        const auto count = bus->stateSize(cDynAlgSolverMode);
        bus->setOffset(0, cDynAlgSolverMode);
        std::vector<double> algebraic(count, 1.07);
        std::array<double, 1> differentialValues{0.0};
        StateData data(0.0, differentialValues.data());
        data.algState = algebraic.data();
        EXPECT_DOUBLE_EQ(bus->getVoltage(data, differential), 1.07);
        data.fullState = data.algState;
        data.algState = nullptr;
        EXPECT_DOUBLE_EQ(bus->getVoltage(data, differential), 1.07);
    }
}

TEST(DcBusTests, AcceptsOnlyDcCapableLinksThroughEitherAddOverload)
{
    DcBus bus;
    Link acLink;
    links::DcLink dcLink;
    EXPECT_THROW(bus.add(&acLink), UnrecognizedObjectException);
    EXPECT_THROW(bus.add(static_cast<CoreObject*>(&acLink)), UnrecognizedObjectException);
    bus.add(&dcLink);
    bus.add(&dcLink);
    EXPECT_EQ(bus.getLink(0), &dcLink);
    EXPECT_EQ(bus.getLink(1), nullptr);
}

TEST(DcBusTests, VoltageUsageAndLocationsRespectModeAndConnectivity)
{
    DcBus bus;
    EXPECT_TRUE(bus.useVoltage(cPflowSolverMode));
    EXPECT_FALSE(bus.useVoltage(cDynDiffSolverMode));
    EXPECT_FALSE(bus.useVoltage(cEmptySolverMode));
    bus.stateSize(cPflowSolverMode);
    bus.setOffset(0, cPflowSolverMode);
    EXPECT_NE(bus.getOutputLoc(cPflowSolverMode), kNullLocation);
    bus.set("type", "pv");
    EXPECT_FALSE(bus.useVoltage(cPflowSolverMode));
    bus.set("type", "pq");
    bus.disconnect();
    EXPECT_FALSE(bus.useVoltage(cPflowSolverMode));
    EXPECT_EQ(bus.getOutputLoc(cPflowSolverMode), kNullLocation);
}

TEST(DcBusTests, StateNamesRetainCallerPrefix)
{
    DcBus bus("dc");
    bus.stateSize(cPflowSolverMode);
    bus.setOffset(0, cPflowSolverMode);
    stringVec names;
    bus.getStateName(names, cPflowSolverMode, "area:");
    ASSERT_FALSE(names.empty());
    EXPECT_EQ(names[0], "area:dc:voltage");
}

TEST(DcBusTests, ControlGroupNormalizesParticipationAndSumsGeneratorCapacity)
{
    DcBus bus;
    DcBusControls controls(&bus);
    DynamicGenerator firstGenerator;
    DynamicGenerator secondGenerator;
    firstGenerator.set("pset", 0.6);
    firstGenerator.set("pmax", 1.5);
    firstGenerator.set("pmin", 0.1);
    firstGenerator.set("participation", 2.0);
    secondGenerator.set("pset", 0.4);
    secondGenerator.set("pmax", 1.0);
    secondGenerator.set("pmin", 0.2);
    secondGenerator.set("participation", 1.0);
    EXPECT_FALSE(controls.hasAdjustments());
    EXPECT_FALSE(controls.hasAdjustments(firstGenerator.getID()));
    controls.addControlObject(&firstGenerator, false);
    controls.addControlObject(&secondGenerator, false);
    controls.addControlObject(&firstGenerator, false);
    controls.addControlObject(&bus, false);
    ASSERT_EQ(controls.controlObjects.size(), 2U);
    controls.updateControls();
    EXPECT_TRUE(controls.hasAdjustments());
    EXPECT_TRUE(controls.hasAdjustments(firstGenerator.getID()));
    EXPECT_TRUE(controls.hasAdjustments(secondGenerator.getID()));
    EXPECT_NEAR(firstGenerator.get("participation"), 2.0 / 3.0, 1e-12);
    EXPECT_NEAR(secondGenerator.get("participation"), 1.0 / 3.0, 1e-12);
    EXPECT_NEAR(controls.Pmax, 2.5, 1e-12);
    EXPECT_NEAR(controls.Pmin, 0.3, 1e-12);
    EXPECT_NEAR(controls.getAdjustableCapacityUp(0.0), 1.5, 1e-12);
    EXPECT_NEAR(controls.getAdjustableCapacityDown(0.0), 0.7, 1e-12);
    controls.removeControlObject(firstGenerator.getID(), true);
    EXPECT_FALSE(controls.hasAdjustments(firstGenerator.getID()));
    EXPECT_NEAR(controls.Pmax, 1.0, 1e-12);
    EXPECT_NEAR(controls.Pmin, 0.2, 1e-12);
    controls.removeControlObject(secondGenerator.getID(), true);
    EXPECT_FALSE(controls.hasAdjustments());
    EXPECT_DOUBLE_EQ(controls.Pmax, 0.0);
    EXPECT_DOUBLE_EQ(controls.Pmin, 0.0);
    controls.checkMerge();
}

TEST(BusTests, AcAndDcJacobiansMatchPowerBalanceResiduals)
{
    AcBus acBus;
    DcBus dcBus;
    for (GridBus* bus : std::array<GridBus*, 2>{&acBus, &dcBus}) {
        auto* load = new ZipLoad;
        load->set("yp", 2.0);
        load->set("yq", 1.0);
        bus->add(load);
        expectJacobianMatchesResidual(*bus, cPflowSolverMode);
        load->disable();
        expectJacobianMatchesResidual(*bus, cPflowSolverMode);
        load->enable();
        bus->set("type", "slk");
        expectJacobianMatchesResidual(*bus, cPflowSolverMode);
    }
}

TEST(BusTests, ExtendedDcStatesDoNotReadOrWriteReactivePowerSlots)
{
    AcBus acBus;
    DcBus dcBus;
    SolverMode mode = cPflowSolverMode;
    mode.extended_state = true;
    setDC(mode);
    for (GridBus* bus : std::array<GridBus*, 2>{&acBus, &dcBus}) {
        expectJacobianMatchesResidual(*bus, mode);
        EXPECT_DOUBLE_EQ(bus->getLoadReactive(), 0.0);
    }
}

TEST(BusTests, CachedOutputLocationsMatchModeSpecificQueries)
{
    GridBus fixed;
    AcBus acBus;
    DcBus dcBus;
    for (GridBus* bus : std::array<GridBus*, 3>{&fixed, &acBus, &dcBus}) {
        bus->stateSize(cPflowSolverMode);
        bus->setOffset(2, cPflowSolverMode);
        std::array<double, 6> state{1.0, 1.0, 1.0, 0.2, 0.0, 0.0};
        StateData data(0.0, state.data());
        bus->updateLocalCache(noInputs, data, cPflowSolverMode);
        EXPECT_EQ(bus->getOutputLocsRef(), bus->getOutputLocs(cPflowSolverMode));
        for (index_t output = 0; output < 3; ++output) {
            EXPECT_EQ(bus->getOutputLoc(cPflowSolverMode, output),
                      bus->getOutputLocs(cPflowSolverMode)[output]);
        }
        bus->disconnect();
        EXPECT_EQ(bus->getOutputLocsRef(), (IOlocs{kNullLocation, kNullLocation, kNullLocation}));
    }
}

TEST(AcBusTests, BusTypesSelectExpectedPowerBalanceEquations)
{
    AcBus bus;
    struct Case {
        const char* name;
        bool angle;
        bool voltage;
    };
    const std::array<Case, 4> powerflow{{
        {.name = "pq", .angle = true, .voltage = true},
        {.name = "afix", .angle = false, .voltage = true},
        {.name = "pv", .angle = true, .voltage = false},
        {.name = "slk", .angle = false, .voltage = false},
    }};
    for (const auto& entry : powerflow) {
        bus.set("pflowtype", entry.name);
        EXPECT_EQ(bus.useAngle(cPflowSolverMode), entry.angle) << entry.name;
        EXPECT_EQ(bus.useVoltage(cPflowSolverMode), entry.voltage) << entry.name;
    }
    const std::array<Case, 4> dynamics{{
        {.name = "normal", .angle = true, .voltage = true},
        {.name = "fixedangle", .angle = false, .voltage = true},
        {.name = "fixedvoltage", .angle = true, .voltage = false},
        {.name = "dynslk", .angle = false, .voltage = false},
    }};
    for (const auto& entry : dynamics) {
        bus.set("dyntype", entry.name);
        EXPECT_EQ(bus.useAngle(cDaeSolverMode), entry.angle) << entry.name;
        EXPECT_EQ(bus.useVoltage(cDaeSolverMode), entry.voltage) << entry.name;
    }
    EXPECT_THROW(bus.set("pflowtype", "invalid"), InvalidParameterValue);
    EXPECT_THROW(bus.set("dyntype", "invalid"), InvalidParameterValue);
}

TEST(DcBusTests, BusTypesSelectExpectedVoltageEquation)
{
    DcBus bus;
    for (const auto* type : {"pq", "afix"}) {
        bus.set("pflowtype", type);
        EXPECT_TRUE(bus.useVoltage(cPflowSolverMode));
    }
    for (const auto* type : {"pv", "slk"}) {
        bus.set("pflowtype", type);
        EXPECT_FALSE(bus.useVoltage(cPflowSolverMode));
    }
    for (const auto* type : {"normal", "fixedangle"}) {
        bus.set("dyntype", type);
        EXPECT_TRUE(bus.useVoltage(cDaeSolverMode));
    }
    for (const auto* type : {"fixedvoltage", "dynslk"}) {
        bus.set("dyntype", type);
        EXPECT_FALSE(bus.useVoltage(cDaeSolverMode));
    }
    EXPECT_THROW(bus.set("pflowtype", "invalid"), InvalidParameterValue);
    stringVec parameters;
    bus.getParameterStrings(parameters, ParamStringType::str);
    EXPECT_NE(std::find(parameters.begin(), parameters.end(), "pflowtype"), parameters.end());
}

TEST(DcBusTests, TwoBusResistiveNetworkSolvesToAnalyticalVoltage)
{
    GridDynSimulation simulation("dc_network");
    auto* source = new DcBus("source");
    auto* demand = new DcBus("demand");
    auto* line = new links::DcLink(0.1, 0.0, "line");
    source->set("type", "slk");
    auto* generator = new Generator("supply");
    generator->set("pmin", 0.0);
    generator->set("pmax", 2.0);
    source->add(generator);
    demand->add(new GridLoad(0.5, 0.0, "load"));
    simulation.add(source);
    simulation.add(demand);
    line->updateBus(source, 1);
    line->updateBus(demand, 2);
    simulation.add(line);

    simulation.powerflow();

    ASSERT_EQ(simulation.currentProcessState(), GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    EXPECT_EQ(demand->getType(), GridBus::BusType::PQ);
    // V * (1 - V) / R = P for a constant-power load and a 1 pu source.
    const double expectedVoltage = (1.0 + std::sqrt(1.0 - (4.0 * 0.1 * 0.5))) / 2.0;
    EXPECT_NEAR(demand->getVoltage(), expectedVoltage, 1.0e-7);
    EXPECT_DOUBLE_EQ(source->getVoltage(), 1.0);
    demand->updateLocalCache();
    EXPECT_NEAR(demand->lastError(), 0.0, 1.0e-7);
}

TEST(DcBusTests, CoupledLinkJacobianMatchesBothBusPowerBalances)
{
    DcBus source("source");
    DcBus demand("demand");
    links::DcLink line(0.1, 0.0);
    line.updateBus(&source, 1);
    line.updateBus(&demand, 2);
    source.stateSize(cPflowSolverMode);
    demand.stateSize(cPflowSolverMode);
    source.setOffset(0, cPflowSolverMode);
    demand.setOffset(1, cPflowSolverMode);
    line.stateSize(cPflowSolverMode);
    std::array<double, 2> state{1.05, 0.95};
    StateData data(0.0, state.data());
    MatrixDataCompact<2, 2> jacobian;
    source.jacobianElements(noInputs, data, jacobian, {}, cPflowSolverMode);
    demand.jacobianElements(noInputs, data, jacobian, {}, cPflowSolverMode);
    constexpr double delta = 1.0e-6;
    for (index_t column = 0; column < 2; ++column) {
        std::array<double, 2> lower{};
        std::array<double, 2> upper{};
        state[column] -= delta;
        source.residual(noInputs, data, lower.data(), cPflowSolverMode);
        demand.residual(noInputs, data, lower.data(), cPflowSolverMode);
        state[column] += 2.0 * delta;
        source.residual(noInputs, data, upper.data(), cPflowSolverMode);
        demand.residual(noInputs, data, upper.data(), cPflowSolverMode);
        state[column] -= delta;
        for (index_t row = 0; row < 2; ++row) {
            EXPECT_NEAR(jacobian.at(row, column),
                        (upper[row] - lower[row]) / (2.0 * delta),
                        1.0e-7);
        }
    }
}

TEST(BusTests, DisconnectionClearsCachedPowerAndVoltage)
{
    GridBus fixed;
    AcBus acBus;
    DcBus dcBus;
    for (GridBus* bus : std::array<GridBus*, 3>{&fixed, &acBus, &dcBus}) {
        bus->add(new GridLoad(0.25, 0.0));
        bus->updateLocalCache();
        ASSERT_DOUBLE_EQ(bus->getLoadReal(), 0.25);
        bus->disconnect();
        bus->updateLocalCache();
        EXPECT_DOUBLE_EQ(bus->getLoadReal(), 0.0);
        EXPECT_DOUBLE_EQ(bus->lastError(), 0.0);
        EXPECT_DOUBLE_EQ(bus->getOutputsRef()[VOLTAGE_IN_LOCATION], 0.0);
    }
}

TEST(AcBusTests, PartialDesiredOutputsAndEstimatorLifecycleAreSafe)
{
    AcBus bus;
    bus.set("vtol", 1.0e-6);
    bus.set("atol", 1.0e-6);
    bus.set("angle", 0.3);
    bus.configureFrequencyFilter(0.02, 0.1);
    bus.setFlag("compute_frequency", false);
    bus.pFlowInitializeA(0.0, 0);
    bus.pFlowInitializeB();
    bus.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    bus.dynInitializeB(noInputs, {1.02}, fieldSet);
    EXPECT_DOUBLE_EQ(bus.getVoltage(), 1.02);
    EXPECT_DOUBLE_EQ(bus.getAngle(), 0.3);
    EXPECT_FALSE(bus.getFlag("compute_frequency"));
    EXPECT_THROW(bus.setFlag("compute_frequency", true), InvalidParameterValue);
    EXPECT_THROW(bus.configureFrequencyFilter(0.02, 0.1), InvalidParameterValue);
}
