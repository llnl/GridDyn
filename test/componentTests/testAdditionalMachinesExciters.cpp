/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ObjectFactory.hpp"
#include "griddyn/Exciter.h"
#include "griddyn/GenModel.h"
#include "utilities/MatrixDataSparse.hpp"
#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <vector>
using namespace griddyn;  // NOLINT
namespace {
IOdata controllerInputs()
{
    IOdata inputs(exciterInputCount, 0.0);
    inputs[exciterVoltageInLocation] = inputs[exciterVsetInLocation] = 1.0;
    inputs[exciterOmegaInLocation] = 1.0;
    inputs[exciterVdInLocation] = 1.0;
    inputs[exciterXadIfdInLocation] = 1.0;
    return inputs;
}
void checkExciterJacobian(Exciter& model, const IOdata& inputs)
{
    model.setOffset(0, cDaeSolverMode);
    auto states = model.getStates();
    for (std::size_t index = 1; index < states.size(); ++index) {
        states[index] += 0.013 * static_cast<double>(index);
    }
    std::vector<double> rates(states.size());
    IOlocs locations(inputs.size());
    for (std::size_t index = 0; index < locations.size(); ++index) {
        locations[index] = static_cast<index_t>(states.size() + index);
    }
    StateData data(0.0, states.data(), rates.data());
    data.cj = 1.2;
    MatrixDataSparse<double> matrix;
    model.jacobianElements(inputs, data, matrix, locations, cDaeSolverMode);
    matrix.compact();
    const double step = 1e-6;
    for (std::size_t column = 0; column < states.size() + inputs.size(); ++column) {
        auto plus = states;
        auto minus = states;
        auto plusInputs = inputs;
        auto minusInputs = inputs;
        auto plusRates = rates;
        auto minusRates = rates;
        if (column < states.size()) {
            plus[column] += step;
            minus[column] -= step;
            if (column != 0) {
                plusRates[column] += data.cj * step;
                minusRates[column] -= data.cj * step;
            }
        } else {
            plusInputs[column - states.size()] += step;
            minusInputs[column - states.size()] -= step;
        }
        std::vector<double> plusResidual(states.size());
        std::vector<double> minusResidual(states.size());
        model.residual(plusInputs,
                       StateData(0.0, plus.data(), plusRates.data()),
                       plusResidual.data(),
                       cDaeSolverMode);
        model.residual(minusInputs,
                       StateData(0.0, minus.data(), minusRates.data()),
                       minusResidual.data(),
                       cDaeSolverMode);
        for (std::size_t row = 0; row < states.size(); ++row) {
            EXPECT_NEAR(matrix.at(static_cast<index_t>(row), static_cast<index_t>(column)),
                        (plusResidual[row] - minusResidual[row]) / (2 * step),
                        2e-5)
                << row << ',' << column;
        }
    }
}
}  // namespace
TEST(AdditionalExciterTests, Urst5tSubtractsRectifierDropAfterFiringLag)
{
    std::unique_ptr<Exciter> model(
        static_cast<Exciter*>(CoreObjectFactory::instance()->createObject("exciter", "urst5t")));
    ASSERT_NE(model, nullptr);
    model->set("tr", 0);
    model->set("tc1", 0);
    model->set("tb1", 0);
    model->set("tc2", 0);
    model->set("tb2", 0);
    model->set("kr", 2);
    model->set("kc", 0.3);
    model->set("t1", 0.1);
    auto inputs = controllerInputs();
    model->dynInitializeA(0.0, 0);
    IOdata fieldSet;
    model->dynInitializeB(inputs, {2.0}, fieldSet);
    EXPECT_NEAR(model->getStates()[8], 2.3, 1e-12);
    inputs[exciterXadIfdInLocation] = 2.0;
    model->setOffset(0, cDaeSolverMode);
    auto states = model->getStates();
    std::vector<double> update(states.size());
    std::vector<double> rates(states.size());
    StateData data(0.0, states.data());
    model->algebraicUpdate(inputs, data, update.data(), cDaeSolverMode, 1.0);
    model->derivative(inputs, data, rates.data(), cDaeSolverMode);
    EXPECT_NEAR(update[0], 1.7, 1e-12);
    EXPECT_NEAR(rates[8], 0.0, 1e-12);
    std::unique_ptr<CoreObject> clone(model->clone());
    EXPECT_DOUBLE_EQ(clone->get("kr"), 2.0);
}
TEST(AdditionalExciterTests, Urst5tAndExdc1HaveAnalyticCoupledJacobians)
{
    for (const std::string name : {"urst5t", "exdc1"}) {
        std::unique_ptr<Exciter> model(
            static_cast<Exciter*>(CoreObjectFactory::instance()->createObject("exciter", name)));
        ASSERT_NE(model, nullptr);
        model->set("vrmax", 10);
        model->set("vrmin", -10);
        if (name == "exdc1") {
            model->set("tr", .04);
            model->set("tb", .2);
            model->set("tc", .03);
            model->set("tf2", .2);
            model->set("se1", 0);
            model->set("se2", 0);
        }
        auto inputs = controllerInputs();
        model->dynInitializeA(0.0, 0);
        IOdata fieldSet;
        model->dynInitializeB(inputs, {2.0}, fieldSet);
        checkExciterJacobian(*model, inputs);
    }
}
TEST(AdditionalExciterTests, Exdc1InitializesZeroLimitsAndPreservesSpeedScaling)
{
    std::unique_ptr<Exciter> model(
        static_cast<Exciter*>(CoreObjectFactory::instance()->createObject("exciter", "exdc1")));
    model->set("vrmax", 0);
    model->set("vrmin", 0);
    model->set("ke", 0);
    model->set("tf2", .2);
    auto inputs = controllerInputs();
    inputs[exciterOmegaInLocation] = 1.02;
    model->dynInitializeA(0.0, 0);
    IOdata fieldSet;
    model->dynInitializeB(inputs, {2.0}, fieldSet);
    auto states = model->getStates();
    EXPECT_NEAR(states[0], 2.0, 1e-12);
    model->setOffset(0, cDaeSolverMode);
    inputs[exciterOmegaInLocation] = .95;
    std::vector<double> update(states.size());
    model->algebraicUpdate(
        inputs, StateData(0.0, states.data()), update.data(), cDaeSolverMode, 1.0);
    EXPECT_NEAR(update[0], 2.0 * .95 / 1.02, 1e-12);
}
TEST(AdditionalExciterTests, Exdc1ReferenceStepMatchesClosedFormRegulatorAndFieldResponse)
{
    std::unique_ptr<Exciter> model(
        static_cast<Exciter*>(CoreObjectFactory::instance()->createObject("exciter", "exdc1")));
    model->set("tr", 0);
    model->set("tb", 0);
    model->set("tc", 0);
    model->set("ka", 2);
    model->set("ta", .1);
    model->set("ke", 1);
    model->set("te", .5);
    model->set("kf", 0);
    model->set("se1", 0);
    model->set("se2", 0);
    auto inputs = controllerInputs();
    model->dynInitializeA(0.0, 0);
    IOdata fieldSet;
    model->dynInitializeB(inputs, {2.0}, fieldSet);
    inputs[exciterVsetInLocation] += .01;
    for (int step = 1; step <= 200; ++step) {
        model->timestep(.001 * step, inputs, cLocalSolverMode);
    }
    const double expected =
        2.0 + (.02 * (1.0 - (((.5 * std::exp(-.2 / .5)) - (.1 * std::exp(-.2 / .1))) / .4)));
    EXPECT_NEAR(model->getStates()[0], expected, 2e-6);
}
TEST(AdditionalMachineTests, GentpfMatchesTypeJWithZeroCurrentCorrection)
{
    std::vector<double> reference;
    for (const std::string name : {"gentpj", "gentpf"}) {
        std::unique_ptr<GenModel> model(
            static_cast<GenModel*>(CoreObjectFactory::instance()->createObject("genmodel", name)));
        ASSERT_NE(model, nullptr);
        for (const auto& [parameter, value] :
             std::vector<std::pair<std::string, double>>{{"tdop", 6},
                                                         {"tdopp", .025},
                                                         {"tqop", 1},
                                                         {"tqopp", .04},
                                                         {"h", 3},
                                                         {"d", 0},
                                                         {"xd", 2},
                                                         {"xq", 1.9},
                                                         {"xdp", .22},
                                                         {"xqp", .4},
                                                         {"xdpp", .2},
                                                         {"xqpp", .2},
                                                         {"xl", .15},
                                                         {"s10", .1},
                                                         {"s12", .4},
                                                         {"rs", .0036},
                                                         {"kis", 0}}) {
            model->set(parameter, value);
        }
        model->dynInitializeA(0.0, 0);
        IOdata fields(4);
        model->dynInitializeB({1.0, 0.0, 0.0, 0.0}, {.5, .15}, fields);
        if (reference.empty()) {
            reference = model->getStates();
        } else {
            ASSERT_EQ(reference.size(), model->getStates().size());
            for (std::size_t index = 0; index < reference.size(); ++index) {
                EXPECT_NEAR(reference[index], model->getStates()[index], 1e-12);
            }
            EXPECT_THROW(model->set("kis", .1), InvalidParameterValue);
        }
    }
}
