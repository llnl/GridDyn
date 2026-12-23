/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "fileInput/fileInput.h"
#include "gmlc/utilities/TimeSeries.hpp"
#include "griddyn/Generator.h"
#include "griddyn/blocks/PidBlock.h"
#include "griddyn/links/AcDcConverter.h"
#include "griddyn/links/DcLink.h"
#include "griddyn/primary/AcBus.h"
#include "griddyn/primary/DcBus.h"
#include "griddyn/simulation/Diagnostics.h"
#include "utilities/MatrixDataSparse.hpp"
#include <array>
#include <cmath>
#include <cstdio>
#include <gtest/gtest.h>
#include <memory>
#include <numbers>
#include <string>
#include <string_view>
#include <vector>

#define HVDC_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/dcLink_tests/"

class HvdcTests: public GridDynSimulationTestFixture, public ::testing::Test {};

using namespace griddyn;

TEST(DcBusTests, BusTypesSelectVoltageEquationsInEachSolverMode)
{
    DcBus bus;
    for (const auto* type : {"slack", "pv", "pq", "afix"}) {
        SCOPED_TRACE(type);
        bus.set("type", type);
        const auto typeValue = bus.getType();
        EXPECT_EQ(bus.getMode(cPflowSolverMode), static_cast<int>(typeValue) | 1);
        EXPECT_EQ(bus.useVoltage(cPflowSolverMode),
                  typeValue != GridBus::BusType::SLK && typeValue != GridBus::BusType::PV);
    }
    bus.set("type", "infinite");
    EXPECT_EQ(bus.getType(), GridBus::BusType::SLK);
    EXPECT_FALSE(bus.useVoltage(cDaeSolverMode));
    bus.set("type", "fixedangle");
    EXPECT_TRUE(bus.useVoltage(cDaeSolverMode));
    bus.set("type", "fixedvoltage");
    EXPECT_FALSE(bus.useVoltage(cDaeSolverMode));
    bus.set("type", "normal");
    EXPECT_TRUE(bus.useVoltage(cDaeSolverMode));
    for (const auto* type : {"slk", "ref", "fixedvoltage", "pq"}) {
        bus.set("dyntype", type);
        EXPECT_FALSE(bus.useVoltage(cDynDiffSolverMode));
        EXPECT_EQ(bus.getMode(cDynDiffSolverMode), 3);
    }
    EXPECT_THROW(bus.set("type", "invalid"), InvalidParameterValue);
    EXPECT_THROW(bus.set("dyntype", "invalid"), InvalidParameterValue);
    bus.set("type", "pq");
    bus.set("voltage", 1.08);
    bus.pFlowInitializeA(timeZero, 0);
    bus.setOffset(0, cPflowSolverMode);
    const double state[] = {0.92};
    EXPECT_DOUBLE_EQ(bus.getVoltage(state, cPflowSolverMode), 0.92);
    EXPECT_DOUBLE_EQ(bus.getVoltage(state, cLocalSolverMode), 1.08);
    EXPECT_EQ(bus.propogatePower(true), 0);
    EXPECT_EQ(bus.getType(), GridBus::BusType::SLK);
}

TEST(DcBusTests, ControllerParticipationAndLimitsFollowMembership)
{
    DcBus bus;
    Generator first("first");
    Generator second("second");
    first.set("participation", 0.8);
    second.set("participation", 0.8);
    first.set("pmax", 1.5);
    first.set("pmin", 0.1);
    second.set("pmax", 1.0);
    second.set("pmin", 0.2);
    DcBusControls controls(&bus);
    EXPECT_FALSE(controls.hasAdjustments());
    controls.addControlObject(&first, false);
    controls.addControlObject(&first, false);
    controls.addControlObject(&second, true);
    ASSERT_EQ(controls.controlObjects.size(), 2U);
    EXPECT_TRUE(controls.hasAdjustments(first.getID()));
    EXPECT_TRUE(controls.hasAdjustments(second.getID()));
    EXPECT_NEAR(controls.cfrac[0], 0.5, 1e-12);
    EXPECT_NEAR(controls.cfrac[1], 0.5, 1e-12);
    EXPECT_NEAR(controls.Pmax, 2.5, 1e-12);
    EXPECT_NEAR(controls.Pmin, 0.3, 1e-12);
    controls.removeControlObject(first.getID(), true);
    EXPECT_FALSE(controls.hasAdjustments(first.getID()));
    EXPECT_TRUE(controls.hasAdjustments(second.getID()));
    EXPECT_DOUBLE_EQ(controls.Pmax, 1.0);
    EXPECT_DOUBLE_EQ(controls.Pmin, 0.2);
    controls.removeControlObject(second.getID(), true);
    EXPECT_FALSE(controls.hasAdjustments());
    EXPECT_DOUBLE_EQ(controls.Pmax, 0.0);
    EXPECT_DOUBLE_EQ(controls.Pmin, 0.0);
}

TEST(DcLinkTests, DynamicTopologiesHaveConsistentResidualJacobians)
{
    struct TopologyCase {
        const char* name;
        count_t algebraicStates;
        count_t differentialStates;
    };
    const auto& mode = cDaeSolverMode;
    for (const auto& test :
         {TopologyCase{.name = "rl", .algebraicStates = 0, .differentialStates = 1},
          TopologyCase{.name = "c", .algebraicStates = 1, .differentialStates = 1},
          TopologyCase{.name = "rcp", .algebraicStates = 1, .differentialStates = 1},
          TopologyCase{.name = "rlcp", .algebraicStates = 1, .differentialStates = 2},
          TopologyCase{.name = "rcs", .algebraicStates = 1, .differentialStates = 1},
          TopologyCase{.name = "rlcs", .algebraicStates = 1, .differentialStates = 2}}) {
        SCOPED_TRACE(test.name);
        DcBus sending;
        DcBus receiving;
        links::DcLink line(0.1, 0.2);
        line.updateBus(&sending, 1);
        line.updateBus(&receiving, 2);
        line.set("topology", test.name);
        line.set("c", 0.4);
        sending.dynInitializeA(0.0, 0);
        receiving.dynInitializeA(0.0, 0);
        line.dynInitializeA(0.0, 0);
        ASSERT_EQ(sending.stateSize(mode), 1);
        ASSERT_EQ(receiving.stateSize(mode), 1);
        ASSERT_EQ(line.algSize(mode), test.algebraicStates);
        ASSERT_EQ(line.diffSize(mode), test.differentialStates);
        sending.setOffset(0, mode);
        receiving.setOffset(1, mode);
        line.setOffset(2, mode);

        std::array<double, 5> state{1.05, 0.97, 0.34, -0.22, 0.08};
        std::array<double, 5> derivative{0.0, 0.0, 0.13, 0.04, -0.06};
        StateData stateData(0.1, state.data(), derivative.data());
        stateData.cj = 2.0;
        MatrixDataSparse<double> jacobian;
        line.jacobianElements(noInputs, stateData, jacobian, {}, mode);
        jacobian.compact();

        constexpr double step = 1e-6;
        const index_t totalStates = 2 + line.stateSize(mode);
        for (index_t column = 0; column < totalStates; ++column) {
            std::array<double, 5> residualUp{};
            std::array<double, 5> residualDown{};
            state[column] += step;
            derivative[column] += stateData.cj * step;
            line.residual(noInputs, stateData, residualUp.data(), mode);
            state[column] -= 2.0 * step;
            derivative[column] -= 2.0 * stateData.cj * step;
            line.residual(noInputs, stateData, residualDown.data(), mode);
            state[column] += step;
            derivative[column] += stateData.cj * step;
            for (index_t row = 2; row < totalStates; ++row) {
                EXPECT_NEAR(jacobian.at(row, column),
                            (residualUp[row] - residualDown[row]) / (2.0 * step),
                            1e-8)
                    << "row " << row << ", column " << column;
            }
        }

        line.setState(0.1, state.data(), derivative.data(), mode);
        std::array<double, 5> guessedState{};
        std::array<double, 5> guessedDerivative{};
        line.guessState(0.1, guessedState.data(), guessedDerivative.data(), mode);
        for (index_t index = 2; index < totalStates; ++index) {
            EXPECT_DOUBLE_EQ(guessedState[index], state[index]);
        }
        for (index_t index = 2 + line.algSize(mode); index < totalStates; ++index) {
            EXPECT_DOUBLE_EQ(guessedDerivative[index], derivative[index]);
        }
    }
}

TEST(DcLinkTests, PowerFlowDistinguishesSeriesCapacitorsFromConductingBranches)
{
    DcBus sending;
    DcBus receiving;
    AcBus incompatibleBus;
    links::DcLink line(0.1, 0.2);
    EXPECT_THROW(line.updateBus(&incompatibleBus, 1), UnrecognizedObjectException);
    line.updateBus(&sending, 1);
    line.updateBus(&receiving, 2);
    EXPECT_THROW(line.set("topology", "unknown"), InvalidParameterValue);

    sending.setVoltageAngle(1.05, 0.0);
    receiving.setVoltageAngle(0.95, 0.0);
    for (const auto* topology : {"rl", "rcp", "rlcp"}) {
        SCOPED_TRACE(topology);
        line.set("topology", topology);
        line.set("current_balance", "false");
        line.updateLocalCache(noInputs, emptyStateData, cPflowSolverMode);
        EXPECT_NEAR(line.getRealPower(1), 1.05, 1e-10);
        EXPECT_NEAR(line.getRealPower(2), -0.95, 1e-10);
        line.set("current_balance", "current");
        line.updateLocalCache(noInputs, emptyStateData, cPflowSolverMode);
        EXPECT_NEAR(line.getRealPower(1), 1.0, 1e-10);
        EXPECT_NEAR(line.getRealPower(2), -1.0, 1e-10);
    }
    for (const auto* topology : {"c", "rcs", "rlcs"}) {
        SCOPED_TRACE(topology);
        line.set("topology", topology);
        line.updateLocalCache(noInputs, emptyStateData, cPflowSolverMode);
        EXPECT_DOUBLE_EQ(line.getRealPower(1), 0.0);
        EXPECT_DOUBLE_EQ(line.getRealPower(2), 0.0);
    }
}

namespace {

void checkConverterJacobians(links::AcDcConverter& converter,
                             AcBus& acBus,
                             DcBus& dcBus,
                             const SolverMode& mode)
{
    const auto busStates = acBus.stateSize(mode) + dcBus.stateSize(mode);
    const auto totalStates = busStates + converter.stateSize(mode);
    acBus.setOffset(0, mode);
    dcBus.setOffset(acBus.stateSize(mode), mode);
    converter.setOffset(busStates, mode);

    std::vector<double> state(totalStates);
    std::vector<double> derivative(totalStates);
    const auto acVoltage = acBus.getOutputLoc(mode, VOLTAGE_IN_LOCATION);
    const auto dcVoltage = dcBus.getOutputLoc(mode, VOLTAGE_IN_LOCATION);
    ASSERT_LT(acVoltage, busStates);
    ASSERT_LT(dcVoltage, busStates);
    const auto converterState = converter.getOffsets(mode).algOffset;
    EXPECT_EQ(converter.findIndex(isDynamic(mode) ? "Idc" : "cos(firing_angle)", mode),
              converterState);
    EXPECT_EQ(converter.findIndex(isDynamic(mode) ? "cos(firing_angle)" : "Idc", mode),
              kInvalidLocation);
    state[acVoltage] = acBus.getVoltage();
    state[dcVoltage] = dcBus.getVoltage();
    converter.guessState(0.0, state.data(), derivative.data(), mode);

    StateData stateData(0.0, state.data(), derivative.data(), 1);
    stateData.cj = 2.0;
    std::vector<double> residual(totalStates);
    converter.residual(noInputs, stateData, residual.data(), mode);
    for (index_t row = busStates; row < totalStates; ++row) {
        EXPECT_NEAR(residual[row], 0.0, 1e-9) << "initial residual row " << row;
    }

    MatrixDataSparse<double> jacobian;
    MatrixDataSparse<double> acJacobian;
    MatrixDataSparse<double> dcJacobian;
    MatrixDataSparse<double> stateOutputJacobian;
    converter.jacobianElements(noInputs, stateData, jacobian, {}, mode);
    converter.ioPartialDerivatives(
        acBus.getID(), stateData, acJacobian, acBus.getOutputLocs(mode), mode);
    converter.ioPartialDerivatives(
        dcBus.getID(), stateData, dcJacobian, dcBus.getOutputLocs(mode), mode);
    converter.outputPartialDerivatives(acBus.getID(), stateData, acJacobian, mode);
    converter.outputPartialDerivatives(dcBus.getID(), stateData, dcJacobian, mode);
    converter.outputPartialDerivatives(noInputs, stateData, stateOutputJacobian, mode);
    jacobian.compact();
    acJacobian.compact();
    dcJacobian.compact();
    stateOutputJacobian.compact();
    stateData.seqID = 0;

    const auto flows = [&]() {
        return std::array{converter.getRealPower(1),
                          converter.getReactivePower(1),
                          converter.getRealPower(2),
                          converter.getReactivePower(2)};
    };
    constexpr double step = 1e-6;
    for (index_t column = 0; column < totalStates; ++column) {
        SCOPED_TRACE(column);
        std::vector<double> residualUp(totalStates);
        std::vector<double> residualDown(totalStates);
        state[column] += step;
        derivative[column] += stateData.cj * step;
        converter.residual(noInputs, stateData, residualUp.data(), mode);
        const auto flowUp = flows();
        state[column] -= 2.0 * step;
        derivative[column] -= 2.0 * stateData.cj * step;
        converter.residual(noInputs, stateData, residualDown.data(), mode);
        const auto flowDown = flows();
        state[column] += step;
        derivative[column] += stateData.cj * step;
        for (index_t row = busStates; row < totalStates; ++row) {
            EXPECT_NEAR(jacobian.at(row, column),
                        (residualUp[row] - residualDown[row]) / (2.0 * step),
                        1e-6)
                << "residual row " << row;
        }
        for (index_t row = 0; row < 2; ++row) {
            EXPECT_NEAR(acJacobian.at(row, column),
                        (flowUp[row] - flowDown[row]) / (2.0 * step),
                        1e-7);
            EXPECT_NEAR(dcJacobian.at(row, column),
                        (flowUp[row + 2] - flowDown[row + 2]) / (2.0 * step),
                        1e-7);
        }
        if (column >= busStates) {
            for (index_t row = 0; row < 4; ++row) {
                EXPECT_NEAR(stateOutputJacobian.at(row, column),
                            (flowUp[row] - flowDown[row]) / (2.0 * step),
                            1e-7);
            }
        }
    }

    converter.setState(0.0, state.data(), derivative.data(), mode);
    std::vector<double> guessedState(totalStates);
    std::vector<double> guessedDerivative(totalStates);
    converter.guessState(0.0, guessedState.data(), guessedDerivative.data(), mode);
    for (index_t row = busStates; row < totalStates; ++row) {
        EXPECT_NEAR(guessedState[row], state[row], 1e-12);
    }
}

}  // namespace

TEST(AcDcConverterTests, PowerFlowResidualAndTerminalPower)
{
    constexpr double acVoltage = 1.04;
    constexpr double dcVoltage = 0.92;
    constexpr double tap = 2.0;
    constexpr double power = 0.45;
    const double conversionFactor = 3.0 * std::numbers::sqrt2 / kPI;
    for (const auto* direction : {"rectifier", "inverter", "bidirectional"}) {
        for (const bool fixedPower : {false, true}) {
            SCOPED_TRACE(direction);
            SCOPED_TRACE(fixedPower);
            AcBus acBus;
            DcBus dcBus;
            acBus.setVoltageAngle(acVoltage, 0.0);
            dcBus.setVoltageAngle(dcVoltage, 0.0);
            links::AcDcConverter converter(0.01, 0.08);
            converter.updateBus(&dcBus, 1);
            converter.updateBus(&acBus, 2);
            EXPECT_EQ(converter.getBus(1), &acBus);
            EXPECT_EQ(converter.getBus(2), &dcBus);
            converter.set("mode", direction);
            converter.set("tap", tap);
            if (fixedPower) {
                converter.set("pset", power);
            }
            acBus.pFlowInitializeA(0.0, 0);
            dcBus.pFlowInitializeA(0.0, 0);
            converter.pFlowInitializeA(0.0, 0);
            converter.updateLocalCache(noInputs, emptyStateData, cPflowSolverMode);
            const double current = fixedPower ? power / dcVoltage : acVoltage / tap;
            const double realPower = dcVoltage * current;
            const double sign = std::string_view(direction) == "inverter" ? -1.0 : 1.0;
            EXPECT_NEAR(converter.getRealPower(1), sign * realPower, 1e-12);
            EXPECT_NEAR(converter.getRealPower(2), -sign * realPower, 1e-12);
            EXPECT_NEAR(converter.getReactivePower(1),
                        -current *
                            std::sqrt(std::pow(conversionFactor * acVoltage, 2) -
                                      (dcVoltage * dcVoltage)),
                        1e-12);
            EXPECT_DOUBLE_EQ(converter.getReactivePower(2), 0.0);
            EXPECT_EQ(converter.stateSize(cPflowSolverMode), 1);
            EXPECT_EQ(converter.outputDependencyCount(0, cPflowSolverMode), 1);
            checkConverterJacobians(converter, acBus, dcBus, cPflowSolverMode);
        }
    }
}

TEST(AcDcConverterTests, DynamicControlsAndTerminalJacobians)
{
    struct ControlCase {
        bool fixedPower;
        double delay;
        count_t differentialStates;
        const char* direction;
    };
    for (const auto& test :
         {ControlCase{
              .fixedPower = true, .delay = 0.01, .differentialStates = 3, .direction = "rectifier"},
          ControlCase{
              .fixedPower = false, .delay = 0.0, .differentialStates = 6, .direction = "rectifier"},
          ControlCase{.fixedPower = false,
                      .delay = 0.01,
                      .differentialStates = 7,
                      .direction = "rectifier"},
          ControlCase{.fixedPower = false,
                      .delay = 0.01,
                      .differentialStates = 7,
                      .direction = "inverter"}}) {
        SCOPED_TRACE(test.fixedPower);
        SCOPED_TRACE(test.delay);
        SCOPED_TRACE(test.direction);
        AcBus acBus;
        DcBus dcBus;
        acBus.setVoltageAngle(1.04, 0.0);
        dcBus.setVoltageAngle(0.92, 0.0);
        links::AcDcConverter converter(0.01, 0.08);
        converter.updateBus(&acBus, 1);
        converter.updateBus(&dcBus, 2);
        converter.set("mode", test.direction);
        converter.set("tap", 2.0);
        converter.set("td", test.delay);
        if (test.fixedPower) {
            converter.set("pset", 0.45);
        }
        acBus.pFlowInitializeA(0.0, 0);
        dcBus.pFlowInitializeA(0.0, 0);
        converter.pFlowInitializeA(0.0, 0);
        acBus.dynInitializeA(0.0, 0);
        dcBus.dynInitializeA(0.0, 0);
        converter.dynInitializeA(0.0, 0);
        IOdata fieldSet;
        converter.dynInitializeB(noInputs, noInputs, fieldSet);
        ASSERT_EQ(converter.algSize(cDaeSolverMode), 1);
        ASSERT_EQ(converter.diffSize(cDaeSolverMode), test.differentialStates);
        EXPECT_EQ(converter.outputDependencyCount(0, cDaeSolverMode), 2);
        checkConverterJacobians(converter, acBus, dcBus, cDaeSolverMode);
    }
}

TEST(AcDcConverterTests, ControlSettingsAndPowerLimits)
{
    using Converter = links::AcDcConverter;
    AcBus acBus;
    DcBus dcBus;
    Converter converter(Converter::Mode::INVERTER);
    EXPECT_TRUE(converter.getName().starts_with("inverter_"));
    Converter rectifier(Converter::Mode::RECTIFIER);
    EXPECT_TRUE(rectifier.getName().starts_with("rectifier_"));
    Converter bidirectional(Converter::Mode::BIDIRECTIONAL, "converter");
    EXPECT_EQ(bidirectional.getName(), "converter");

    auto* firingControl = converter.find("angleControl");
    auto* powerControl = dynamic_cast<blocks::PidBlock*>(converter.find("powerControl"));
    ASSERT_NE(firingControl, nullptr);
    ASSERT_NE(powerControl, nullptr);
    converter.set("kp", 0.8);
    converter.set("ki", 0.2);
    EXPECT_DOUBLE_EQ(firingControl->get("p"), 0.8);
    EXPECT_DOUBLE_EQ(firingControl->get("i"), 0.2);
    converter.set("mode", "rectifier");
    EXPECT_DOUBLE_EQ(firingControl->get("p"), -0.8);
    EXPECT_DOUBLE_EQ(firingControl->get("i"), -0.2);
    converter.set("kp", 0.6);
    converter.set("tp", 4.0);
    EXPECT_DOUBLE_EQ(firingControl->get("p"), -0.6);
    EXPECT_DOUBLE_EQ(firingControl->get("i"), -0.25);
    converter.set("mode", "inverter");
    EXPECT_DOUBLE_EQ(firingControl->get("p"), 0.6);
    EXPECT_DOUBLE_EQ(firingControl->get("i"), 0.25);
    converter.set("mode", "bidirectional");
    EXPECT_DOUBLE_EQ(firingControl->get("p"), -0.6);
    EXPECT_DOUBLE_EQ(firingControl->get("i"), -0.25);
    EXPECT_THROW(converter.set("mode", "invalid"), InvalidParameterValue);

    converter.set("controlkp", -0.5);
    converter.set("controlki", -0.1);
    EXPECT_DOUBLE_EQ(powerControl->get("p"), -0.5);
    EXPECT_DOUBLE_EQ(powerControl->get("i"), -0.1);
    converter.set("idcmax", 0.8);
    converter.set("idcmin", -0.4);
    powerControl->dynInitializeA(0.0, 0);
    IOdata fieldSet;
    powerControl->dynInitializeB({0.0}, {0.2}, fieldSet);
    EXPECT_DOUBLE_EQ(fieldSet[0], 0.2);

    converter.set("r", 0.02);
    converter.set("x", 0.08);
    converter.set("tap", 2.0);
    const std::unique_ptr<CoreObject> clonedObject(converter.clone());
    auto* clone = dynamic_cast<Converter*>(clonedObject.get());
    ASSERT_NE(clone, nullptr);
    EXPECT_DOUBLE_EQ(clone->get("r"), 0.02);
    EXPECT_DOUBLE_EQ(clone->get("x"), 0.08);
    auto* clonedControl = clone->find("angleControl");
    ASSERT_NE(clonedControl, nullptr);
    EXPECT_DOUBLE_EQ(clonedControl->get("p"), firingControl->get("p"));
    EXPECT_DOUBLE_EQ(clonedControl->get("i"), firingControl->get("i"));

    acBus.setVoltageAngle(1.04, 0.0);
    dcBus.setVoltageAngle(0.92, 0.0);
    converter.updateBus(&acBus, 1);
    converter.updateBus(&dcBus, 2);
    converter.updateLocalCache(noInputs, emptyStateData, cPflowSolverMode);
    EXPECT_NEAR(converter.getMaxTransfer(), 0.92 * 0.8, 1e-12);
    EXPECT_EQ(converter.fixRealPower(0.3, 1, 1), 0);
    EXPECT_EQ(converter.fixRealPower(0.3, 1, 2), 1);
    EXPECT_NEAR(converter.getRealPower(1), 0.3, 1e-12);
    EXPECT_NEAR(converter.getRealPower(2), -0.3, 1e-12);
    converter.set("mode", "inverter");
    EXPECT_EQ(converter.fixRealPower(-0.4, 1, 2), 1);
    EXPECT_NEAR(converter.getRealPower(1), -0.4, 1e-12);
    EXPECT_NEAR(converter.getRealPower(2), 0.4, 1e-12);
    EXPECT_EQ(converter.fixPower(0.4, 0.1, 1, 2), 0);
    converter.timestep(0.1, noInputs, cPflowSolverMode);

    MatrixDataSparse<double> jacobian;
    converter.ioPartialDerivatives(
        acBus.getID(), emptyStateData, jacobian, {kNullLocation}, cPflowSolverMode);
    EXPECT_EQ(jacobian.size(), 0);
    converter.disconnect();
    EXPECT_DOUBLE_EQ(converter.getMaxTransfer(), 0.0);
    converter.disable();
    converter.timestep(0.2, noInputs, cPflowSolverMode);
    converter.updateLocalCache(noInputs, emptyStateData, cPflowSolverMode);
    converter.ioPartialDerivatives(acBus.getID(), emptyStateData, jacobian, {0}, cPflowSolverMode);
    converter.outputPartialDerivatives(acBus.getID(), emptyStateData, jacobian, cPflowSolverMode);
    converter.outputPartialDerivatives(noInputs, emptyStateData, jacobian, cPflowSolverMode);
    EXPECT_EQ(jacobian.size(), 0);
}

#ifdef GRIDDYN_ENABLE_EXPERIMENTAL_TEST_CASES
TEST_F(HvdcTests, HvdcTest1)
{
    std::string fileName = std::string(HVDC_TEST_DIRECTORY "test_hvdc1.xml");
    gds = readSimXMLFile(fileName);
    requireState(GridDynSimulation::GridState::STARTUP);

    gds->pFlowInitialize();
    requireState(GridDynSimulation::GridState::INITIALIZED);

    int mmatch = jacobianCheck(gds, cPflowSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cPflowSolverMode);
    }
    ASSERT_EQ(mmatch, 0);

    gds->powerflow();

    requireState(GridDynSimulation::GridState::POWERFLOW_COMPLETE);
    gds->dynInitialize();
    requireState(GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
    mmatch = residualCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);

    mmatch = jacobianCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);
}
#endif

#ifdef GRIDDYN_ENABLE_EXPERIMENTAL_TEST_CASES
TEST_F(HvdcTests, HvdcTest2)
{
    std::string fileName = std::string(HVDC_TEST_DIRECTORY "test_hvdc2.xml");
    gds = readSimXMLFile(fileName);
    requireState(GridDynSimulation::GridState::STARTUP);

    gds->dynInitialize();
    requireState(GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
    int mmatch = residualCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);

    mmatch = jacobianCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);

    gds->run(20);
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);

    gds->run(40);
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);
}

TEST_F(HvdcTests, HvdcTest3)
{
    std::string fileName = std::string(HVDC_TEST_DIRECTORY "test_hvdc3_sc.xml");
    gds = readSimXMLFile(fileName);
    requireState(GridDynSimulation::GridState::STARTUP);

    gds->dynInitialize();
    requireState(GridDynSimulation::GridState::DYNAMIC_INITIALIZED);
    int mmatch = residualCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);

    mmatch = jacobianCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        printStateNames(gds, cDaeSolverMode);
    }
    ASSERT_EQ(mmatch, 0);
    gds->run(20);
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);

    gds->run(40);
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);
}
#endif
