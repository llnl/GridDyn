/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ModelDescription.h"
#include "core/ObjectFactory.hpp"
#include "gmlc/utilities/TimeSeriesMulti.hpp"
#include "gmlc/utilities/vectorOps.hpp"
#include "griddyn/Relay.h"
#include "griddyn/blocks/DeadbandBlock.h"
#include "griddyn/blocks/RampLimiter.h"
#include "griddyn/blocks/ValueLimiter.h"
#include "griddyn/blocks/blockLibrary.h"
#include "griddyn/simulation/Diagnostics.h"
#include "utilities/MatrixDataCompact.hpp"
#include <cmath>
#include <cstdio>
#include <gtest/gtest.h>
#include <iostream>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

#define BLOCK_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/block_tests/"

static const char block_test_directory[] = GRIDDYN_TEST_DIRECTORY "/block_tests/";
using namespace griddyn;
using namespace griddyn::blocks;
using namespace gmlc::utilities;

class BlockTests: public GridDynSimulationTestFixture, public ::testing::Test {};

class BlockCompareTests:
    public GridDynSimulationTestFixture,
    public ::testing::TestWithParam<int> {};

TEST(DeadbandBlockTests, RampedAndShiftedOutputsHaveMatchingJacobiansAndRoots)
{
    for (bool shifted : {false, true}) {
        SCOPED_TRACE(shifted);
        DeadbandBlock block(0.2);
        block.set("gain", 2.0);
        block.set("ramp", 0.1);
        block.setFlag("shifted", shifted);
        block.dynInitializeA(0.0, 0);
        IOdata fieldSet;
        block.dynInitializeB({0.0}, {}, fieldSet);
        ASSERT_EQ(block.stateSize(cDaeSolverMode), 1U);
        block.setOffset(0, cDaeSolverMode);
        block.setRootOffset(0, cDaeSolverMode);

        double root = 0.0;
        block.rootTest({0.1}, emptyStateData, &root, cDaeSolverMode);
        EXPECT_GT(root, 0.0);
        for (double sign : {1.0, -1.0}) {
            SCOPED_TRACE(sign);
            EXPECT_DOUBLE_EQ(block.step(1.0, 0.0), 0.0);
            block.rootTest({0.25 * sign}, emptyStateData, &root, cDaeSolverMode);
            EXPECT_LT(root, 0.0);
            const double input = 0.25 * sign;
            const double expected = (shifted ? 0.1 : 0.3) * sign;
            EXPECT_NEAR(block.step(2.0, input), expected, 1e-12);
            double update = 0.0;
            block.blockAlgebraicUpdate(input, emptyStateData, &update, cDaeSolverMode);
            EXPECT_NEAR(update, expected, 1e-12);
            MatrixDataCompact<2, 2> jacobian;
            block.blockJacobianElements(input, 0.0, emptyStateData, jacobian, 1, cDaeSolverMode);
            EXPECT_DOUBLE_EQ(jacobian.at(0, 0), -1.0);
            EXPECT_NEAR(jacobian.at(0, 1), shifted ? 2.0 : 6.0, 1e-12);
            block.rootTest({input}, emptyStateData, &root, cDaeSolverMode);
            EXPECT_GT(root, 0.0);
            EXPECT_NEAR(block.step(3.0, 0.4 * sign), (shifted ? 0.4 : 0.8) * sign, 1e-12);
            block.rootTest({0.4 * sign}, emptyStateData, &root, cDaeSolverMode);
            EXPECT_GT(root, 0.0);
            if (!shifted) {
                block.rootTrigger(3.5, {0.2 * sign}, {1}, cDaeSolverMode);
                block.rootTest({0.15 * sign}, emptyStateData, &root, cDaeSolverMode);
                EXPECT_GT(root, 0.0);
            }
            EXPECT_DOUBLE_EQ(block.step(4.0, 0.0), 0.0);
        }
    }
}

TEST(BlockFactoryTests, ParsesConstructorsGainsAndTrailingParameters)
{
    auto basic = make_block("2*basic() bias=0.5, simplified");
    ASSERT_NE(basic, nullptr);
    EXPECT_EQ(basic->getModelDescription().name(), "GridBlock");
    EXPECT_DOUBLE_EQ(basic->get("gain"), 2.0);
    EXPECT_DOUBLE_EQ(basic->get("bias"), 0.5);

    for (const auto* description : {"der()", "3*Derivative (0.2)"}) {
        const auto block = make_block(description);
        ASSERT_NE(block, nullptr);
        EXPECT_EQ(block->getModelDescription().name(), "DerivativeBlock");
    }
    const auto derivative = make_block("3*derivative(0.2)");
    ASSERT_NE(derivative, nullptr);
    EXPECT_DOUBLE_EQ(derivative->get("t1"), 0.2);
    EXPECT_DOUBLE_EQ(derivative->get("gain"), 3.0);

    const auto integral = make_block("4 * integrator()");
    ASSERT_NE(integral, nullptr);
    EXPECT_EQ(integral->getModelDescription().name(), "IntegralBlock");
    EXPECT_DOUBLE_EQ(integral->get("gain"), 4.0);

    for (const auto* description : {"control()", "control(0.5)", "2*control(0.5,0.25)"}) {
        const auto block = make_block(description);
        ASSERT_NE(block, nullptr);
        EXPECT_EQ(block->getModelDescription().name(), "ControlBlock");
    }
    const auto control = make_block("2*control(0.5,0.25)");
    ASSERT_NE(control, nullptr);
    EXPECT_DOUBLE_EQ(control->get("t1"), 0.5);
    EXPECT_DOUBLE_EQ(control->get("t2"), 0.25);
    EXPECT_DOUBLE_EQ(control->get("gain"), 2.0);

    for (const auto* description : {"delay()", "2*delay(0.3)"}) {
        const auto block = make_block(description);
        ASSERT_NE(block, nullptr);
        EXPECT_EQ(block->getModelDescription().name(), "DelayBlock");
    }
    const auto delay = make_block("2*delay(0.3)");
    ASSERT_NE(delay, nullptr);
    EXPECT_DOUBLE_EQ(delay->get("gain"), 2.0);
    delay->dynInitializeA(0.0, 0);
    IOdata delayFields;
    delay->dynInitializeB({0.0}, {}, delayFields);
    EXPECT_NEAR(delay->step(0.01, 1.0), 0.01 / 0.3, 1e-12);
    EXPECT_DOUBLE_EQ(delay->step(2.0, 1.0), 2.0);

    for (const auto* description : {"deadband()", "2*deadband(0.1)"}) {
        const auto block = make_block(description);
        ASSERT_NE(block, nullptr);
        EXPECT_EQ(block->getModelDescription().name(), "DeadbandBlock");
    }
    for (const auto* description : {"pid()", "pid(2)", "pid(2,3)", "4*pid(2,3,0.2)"}) {
        const auto block = make_block(description);
        ASSERT_NE(block, nullptr);
        EXPECT_EQ(block->getModelDescription().name(), "PidBlock");
    }
    const auto pid = make_block("4*pid(2,3,0.2)");
    ASSERT_NE(pid, nullptr);
    EXPECT_DOUBLE_EQ(pid->get("p"), 2.0);
    EXPECT_DOUBLE_EQ(pid->get("i"), 3.0);
    EXPECT_DOUBLE_EQ(pid->get("gain"), 4.0);

    for (const auto* description : {"function(abs)", "function() function=abs"}) {
        auto block = make_block(description);
        ASSERT_NE(block, nullptr);
        EXPECT_EQ(block->getModelDescription().name(), "FunctionBlock");
        block->dynInitializeA(0.0, 0);
        IOdata fieldSet;
        block->dynInitializeB({-1.0}, {}, fieldSet);
        EXPECT_DOUBLE_EQ(block->getBlockOutput(), 1.0);
    }
    auto scaledFunction = make_block("2*function(sin)");
    ASSERT_NE(scaledFunction, nullptr);
    scaledFunction->dynInitializeA(0.0, 0);
    IOdata fieldSet;
    scaledFunction->dynInitializeB({0.25}, {}, fieldSet);
    EXPECT_NEAR(scaledFunction->getBlockOutput(), std::sin(0.5), 1e-12);

    EXPECT_EQ(make_block("unknown(1.0)"), nullptr);
    EXPECT_EQ(make_block("delay"), nullptr);
    EXPECT_EQ(make_block("delay(0.1"), nullptr);
}

TEST_F(BlockTests, TestGainBlock)
{
    std::string fileName = std::string(block_test_directory) + "block_tests1.xml";

    gds = readSimXMLFile(fileName);

    dynamicInitializationCheck(fileName);
    gds->set("recorddirectory", BLOCK_TEST_DIRECTORY);
    gds->run();
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);

    std::string recname = std::string(BLOCK_TEST_DIRECTORY "blocktest.dat");
    TimeSeriesMulti<> ts3;
    ts3.loadBinaryFile(recname);
    ASSERT_GE(ts3.size(), 15U);
    EXPECT_NEAR(ts3.data(0, 5) * 5, ts3.data(1, 5), (std::abs(ts3.data(1, 5)) * 1e-8) + 1e-12);
    EXPECT_NEAR(ts3.data(0, 15) * 5, ts3.data(1, 15), (std::abs(ts3.data(1, 15)) * 1e-8) + 1e-12);
    int ret = remove(recname.c_str());

    EXPECT_EQ(ret, 0);
}

TEST_F(BlockTests, BlockTest2)
{
    std::string fileName = std::string(BLOCK_TEST_DIRECTORY "block_tests2.xml");

    dynamicInitializationCheck(fileName);
    gds->set("recorddirectory", BLOCK_TEST_DIRECTORY);
    gds->run();
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);

    std::string recname = std::string(BLOCK_TEST_DIRECTORY "blocktest.dat");
    TimeSeriesMulti<> ts3(recname);

    EXPECT_NEAR(ts3.data(0, 5) * 5, ts3.data(1, 5), (std::abs(ts3.data(1, 5)) * 1e-5) + 1e-12);
    EXPECT_NEAR(ts3.data(0, 280) * 5,
                ts3.data(1, 280),
                (std::abs(ts3.data(1, 280)) * 1e-5) + 1e-12);
    int ret = remove(recname.c_str());

    EXPECT_EQ(ret, 0);
}

TEST_F(BlockTests, BlockTest3)
{
    std::string fileName = std::string(BLOCK_TEST_DIRECTORY "block_tests3.xml");

    dynamicInitializationCheck(fileName);
    gds->set("recorddirectory", BLOCK_TEST_DIRECTORY);
    gds->run();
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);

    std::string recname = std::string(BLOCK_TEST_DIRECTORY "blocktest.dat");
    TimeSeriesMulti<> ts3(recname);
    // ts3.loadBinaryFile(recname);

    EXPECT_NEAR(ts3.data(1, 5), 0.0, 1e-5);
    EXPECT_NEAR(ts3.data(1, 280), 0.0, 1e-3);
    int ret = remove(recname.c_str());

    EXPECT_EQ(ret, 0);
}

TEST_F(BlockTests, BlockTest4)
{
    std::string fileName = std::string(BLOCK_TEST_DIRECTORY "block_tests4.xml");

    dynamicInitializationCheck(fileName);

    gds->set("recorddirectory", BLOCK_TEST_DIRECTORY);
    gds->run();
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);

    std::string recname = std::string(BLOCK_TEST_DIRECTORY "blocktest.dat");
    TimeSeriesMulti<> ts3;
    ts3.loadBinaryFile(recname);

    EXPECT_NEAR(ts3.data(1, 5), -0.5, (std::abs(-0.5) * 1e-4) + 1e-12);
    double initialValue = -0.5;
    index_t pointIndex = 0;
    for (pointIndex = 0; std::cmp_less(pointIndex, ts3.size()); ++pointIndex) {
        initialValue += 100 * ts3.data(0, pointIndex) * 0.01;
    }
    EXPECT_NEAR(ts3.data(1, pointIndex - 1), initialValue, (std::abs(initialValue) * 1e-2) + 1e-12);
    int ret = remove(recname.c_str());

    EXPECT_EQ(ret, 0);
}

TEST_F(BlockTests, BlockTest5)
{
    std::string fileName = std::string(BLOCK_TEST_DIRECTORY "block_tests5.xml");

    dynamicInitializationCheck(fileName);
    gds->set("recorddirectory", BLOCK_TEST_DIRECTORY);
    gds->run();
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);

    std::string recname = std::string(BLOCK_TEST_DIRECTORY "blocktest.dat");
    TimeSeriesMulti<> ts3;
    ts3.loadBinaryFile(recname);

    EXPECT_NEAR(ts3.data(1, 5), 0.0, 1e-4);
    auto maxInputMagnitude = absMax(ts3[0]);
    auto maxOutputMagnitude = absMax(ts3[1]);
    EXPECT_NEAR(maxOutputMagnitude,
                maxInputMagnitude * 5,
                (std::abs(maxInputMagnitude * 5) * 1e-2) + 1e-12);
    int ret = remove(recname.c_str());

    EXPECT_EQ(ret, 0);
}

TEST_F(BlockTests, BlockTest6)
{
    std::string fileName = std::string(BLOCK_TEST_DIRECTORY "block_tests6.xml");

    dynamicInitializationCheck(fileName);
    gds->set("recorddirectory", BLOCK_TEST_DIRECTORY);
    gds->run();
    requireState(GridDynSimulation::GridState::DYNAMIC_COMPLETE);

    std::string recname = std::string(BLOCK_TEST_DIRECTORY "blocktest.dat");
    TimeSeriesMulti<> ts3(recname);
    // ts3.loadBinaryFile(recname);

    EXPECT_NEAR(ts3.data(1, 5), 1.0, 1e-4);

    EXPECT_NEAR(ts3.data(1, 2000), 1.0, 1e-4);
    (void)remove(recname.c_str());

    recname = std::string(BLOCK_TEST_DIRECTORY "blocktest2.dat");
    ts3.loadBinaryFile(recname);

    EXPECT_NEAR(ts3.data(1, 5), 1.0, 1e-4);

    EXPECT_NEAR(ts3.data(1, 200), 1.0, 1e-4);
    int ret = remove(recname.c_str());

    EXPECT_EQ(ret, 0);
}

TEST_F(BlockTests, DeadbandBlockTest)
{
    std::string fileName = std::string(BLOCK_TEST_DIRECTORY "block_tests_deadband.xml");

    gds = readSimXMLFile(fileName);
    gds->solverSet("powerflow", "printlevel", 0);
    gds->solverSet("dynamic", "printlevel", 0);
    int retval = gds->dynInitialize();

    EXPECT_EQ(retval, 0);

    int mmatch = runJacobianCheck(gds, cDaeSolverMode, 1e-5);

    ASSERT_EQ(mmatch, 0);
    mmatch = runResidualCheck(gds, cDaeSolverMode);

    ASSERT_EQ(mmatch, 0);
    gds->set("recorddirectory", BLOCK_TEST_DIRECTORY);
    gds->run();
    ASSERT_GT(double(gds->getSimulationTime()), 7.9);

    std::string recname = std::string(BLOCK_TEST_DIRECTORY "blocktest.dat");
    TimeSeriesMulti<> ts3;
    ts3.loadBinaryFile(recname);

    auto hasDeadbandViolation = std::any_of(ts3[1].begin(), ts3[1].end(), [](double value) {
        return ((value > 0.400001) && (value < 0.4999999));
    });
    EXPECT_FALSE(hasDeadbandViolation);

    int ret = remove(recname.c_str());

    EXPECT_EQ(ret, 0);
}

TEST_F(BlockTests, TransferFunctionInitializationAndStep)
{
    // G(s) = 1 / (1 + s).  The companion state equals the output because
    // the numerator has no direct feedthrough.
    TransferFunctionBlock block({1.0, 1.0}, {1.0});
    block.dynInitializeA(0.0, 0U);
    IOdata fieldSet;
    block.dynInitializeB({2.0}, {}, fieldSet);
    EXPECT_NEAR(fieldSet[0], 2.0, 1e-12);
    EXPECT_NEAR(block.getBlockOutput(), 2.0, 1e-12);

    // The local stepping path uses an implicit trapezoidal update and treats
    // successive inputs as a linear interpolation.  The input therefore
    // ramps from 2 to 0 over this first 0.01 s interval.
    const double output = block.step(0.01, 0.0);
    EXPECT_NEAR(output, 2.0 / 1.005, 1e-12);

    // Desired-output initialization back-solves through the finite DC gain.
    TransferFunctionBlock initializedBlock({2.0, 1.0}, {4.0});
    initializedBlock.dynInitializeA(0.0, 0U);
    initializedBlock.dynInitializeB({}, {3.0}, fieldSet);
    EXPECT_NEAR(fieldSet[0], 1.5, 1e-12);
    EXPECT_NEAR(initializedBlock.getBlockOutput(), 3.0, 1e-12);
}

TEST_F(BlockTests, TransferFunctionOutputLimitAndParameterValidation)
{
    TransferFunctionBlock limitedBlock({1.0, 1.0}, {1.0});
    limitedBlock.set("max", 0.5);
    limitedBlock.set("min", -0.5);
    limitedBlock.dynInitializeA(0.0, 0U);
    IOdata fieldSet;
    limitedBlock.dynInitializeB({2.0}, {}, fieldSet);
    EXPECT_NEAR(limitedBlock.getBlockOutput(), 0.5, 1e-12);
    // The output limiter releases when the unbounded companion output returns
    // within range; it does not freeze the transfer-function state.
    EXPECT_NEAR(limitedBlock.step(10.0, 0.0), 1.0 / 3.0, 1e-12);

    TransferFunctionBlock invalidBlock;
    EXPECT_THROW(invalidBlock.set("b", "1,2,3"), InvalidParameterValue);
    invalidBlock.set("a", "1,0");
    EXPECT_THROW(invalidBlock.dynInitializeA(0.0, 0U), InvalidParameterValue);
}

TEST_F(BlockTests, TransferFunctionIndexedCommandsPreserveBoundsAndInheritedSettings)
{
    TransferFunctionBlock block;
    block.set("a_2", 1.0);
    block.set("b0", 2.0);
    block.set("gain", 2.0);
    EXPECT_THROW(block.set("b3", 1.0), InvalidParameterValue);
    EXPECT_THROW(block.set("a2extra", 1.0), UnrecognizedParameter);
    EXPECT_THROW(block.set("a-1", 1.0), UnrecognizedParameter);
    EXPECT_NO_THROW(block.set("# comment", kNullVal));
    block.dynInitializeA(0.0, 0U);
    EXPECT_EQ(block.diffSize(cLocalSolverMode), 2);
    IOdata fieldSet;
    block.dynInitializeB({3.0}, {}, fieldSet);
    EXPECT_NEAR(block.getBlockOutput(), 12.0, 1e-12);

    const auto* indexed = block.getModelDescription().find("a2");
    ASSERT_NE(indexed, nullptr);
    EXPECT_EQ(indexed->kind(), ModelFieldKind::INDEXED_COMMAND);
    EXPECT_EQ(indexed->name(), "a");
    EXPECT_EQ(block.getModelDescription().find("a")->kind(), ModelFieldKind::COMMAND);
}

TEST_F(BlockTests, LeadLagKernelAndBlock)
{
    // G(s) = 2(1 + 0.5s)/(1 + 2s).  The equilibrium state equals the input.
    LeadLagKernel kernel(0.5, 2.0, 2.0);
    EXPECT_TRUE(kernel.isValid());
    EXPECT_NEAR(kernel.output(3.0, 1.0), 3.0, 1e-12);
    EXPECT_NEAR(kernel.derivative(3.0, 1.0), 1.0, 1e-12);
    EXPECT_NEAR(kernel.outputInputJacobian(), 0.5, 1e-12);
    EXPECT_NEAR(kernel.outputStateJacobian(), 1.5, 1e-12);

    LeadLagBlock block(2.0, 0.5, 2.0);
    block.dynInitializeA(0.0, 0U);
    IOdata fieldSet;
    block.dynInitializeB({3.0}, {}, fieldSet);
    EXPECT_NEAR(fieldSet[0], 6.0, 1e-12);
    EXPECT_NEAR(block.getBlockOutput(), 6.0, 1e-12);

    // The lag state has the exact zero-order-hold response in the local-step path.
    EXPECT_NEAR(block.step(2.0, 1.0), 2.0 + (3.0 / std::exp(1.0)), 1e-12);

    LeadLagBlock invalidBlock;
    EXPECT_THROW(invalidBlock.set("tb", 0.0), InvalidParameterValue);
}

TEST_F(BlockTests, LutBlockInterpolationInitializationAndLimits)
{
    LutBlock inherited;
    inherited.set("gain", 2.0);
    inherited.set("name", "inherited LUT");
    EXPECT_DOUBLE_EQ(inherited.get("gain"), 2.0);
    EXPECT_EQ(inherited.getName(), "inherited LUT");
    EXPECT_NO_THROW(inherited.set("", std::numeric_limits<double>::quiet_NaN()));
    EXPECT_NO_THROW(inherited.set("# ignored", std::numeric_limits<double>::infinity()));
    EXPECT_THROW(inherited.set("unknown", std::numeric_limits<double>::quiet_NaN()),
                 InvalidParameterValue);

    LutBlock block;
    block.set("lut", "0,0;1,2;2,2");
    EXPECT_NEAR(block.computeValue(-1.0), 0.0, 1e-12);
    EXPECT_NEAR(block.computeValue(0.5), 1.0, 1e-12);
    EXPECT_NEAR(block.computeValue(1.5), 2.0, 1e-12);
    EXPECT_NEAR(block.computeValue(3.0), 2.0, 1e-12);

    block.dynInitializeA(0.0, 0U);
    IOdata fieldSet;
    block.dynInitializeB({0.5}, {}, fieldSet);
    EXPECT_NEAR(fieldSet[0], 1.0, 1e-12);
    EXPECT_NEAR(block.getBlockOutput(), 1.0, 1e-12);

    LutBlock initializedBlock;
    initializedBlock.set("lut", "0,0;1,2;2,4");
    initializedBlock.dynInitializeA(0.0, 0U);
    initializedBlock.dynInitializeB({}, {3.0}, fieldSet);
    EXPECT_NEAR(fieldSet[0], 1.5, 1e-12);
    EXPECT_NEAR(initializedBlock.getBlockOutput(), 3.0, 1e-12);

    LutBlock invalidBlock;
    EXPECT_THROW(invalidBlock.set("lut", "0,0,1"), InvalidParameterValue);
    EXPECT_THROW(invalidBlock.set("lut", "0,0;0,1"), InvalidParameterValue);
}

TEST_F(BlockTests, FunctionBlockRejectsUnknownFunction)
{
    EXPECT_THROW(FunctionBlock("not_a_function"), InvalidParameterValue);

    FunctionBlock block("sin");
    EXPECT_THROW(block.set("func", "not_a_function"), InvalidParameterValue);
    block.dynInitializeA(0.0, 0U);
    IOdata fieldSet;
    block.dynInitializeB({0.5}, {}, fieldSet);
    EXPECT_NEAR(block.getBlockOutput(), std::sin(0.5), 1e-12);
}

TEST_F(BlockTests, DefaultLimitersDoNotClampNegativeValues)
{
    ValueLimiter valueLimiter;
    EXPECT_NEAR(valueLimiter.clampOutput(-1.0), -1.0, 1e-12);
    valueLimiter.changeLimitActivation(-1.0);
    EXPECT_FALSE(valueLimiter.isActive());

    RampLimiter rampLimiter;
    EXPECT_NEAR(rampLimiter.clampOutputRamp(-1.0), -1.0, 1e-12);
}

using blockdescpair = std::pair<std::string, std::vector<std::pair<std::string, double>>>;

std::vector<blockdescpair> makeBlockParameterMap()
{
    return {
        {"basic", {std::make_pair("k", 2.3), std::make_pair("max", 0.1)}},
        {"delay", {std::make_pair("t1", 0.5)}},
        {"integral", {std::make_pair("iv", 0.14)}},
        {"derivative", {std::make_pair("t", 0.25)}},
        {"fder", {std::make_pair("t1", 0.25), std::make_pair("t2", 0.1)}},
        {"deadband", {std::make_pair("db", 0.1), std::make_pair("ramp", 0.03)}},
        {"db", {std::make_pair("db", 0.08)}},
        {"pid",
         {std::make_pair("p", 0.7),
          std::make_pair("i", 0.02),
          std::make_pair("d", 0.28),
          std::make_pair("t", 0.2)}},
        {"control", {std::make_pair("t1", 0.2), std::make_pair("t2", 0.1)}},
        {"leadlag", {std::make_pair("tb", 0.2), std::make_pair("ta", 0.1)}},
        {"function", {std::make_pair("gain", kPI), std::make_pair("bias", -0.05)}},
        {"func", {std::make_pair("arg", 2.35)}},
        {"tf", {}},
        {"lut", {}},
    };
}

std::map<std::string, std::vector<std::pair<std::string, std::string>>>
    makeStringBlockParameterMap()
{
    return {
        {"function", {std::make_pair("func", "sin")}},
        {"func", {std::make_pair("func", "pow")}},
        {"db", {std::make_pair("flags", "shifted")}},
        {"tf", {{"a", "1,3,2"}, {"b", "1"}}},
        {"lut", {{"lut", "-1,-2;1,2;2,3"}}},
    };
}

TEST_P(BlockCompareTests, CompareBlockTest)
{
    const auto caseIndex = GetParam();
    std::string fileName = std::string(BLOCK_TEST_DIRECTORY "block_test_compare.xml");
    auto blockFactory = CoreObjectFactory::instance()->getFactory("block");

    gds = readSimXMLFile(fileName);
    ASSERT_NE(gds, nullptr);
    gds->solverSet("powerflow", "printlevel", 0);
    gds->solverSet("dynamic", "printlevel", 0);
    gds->set("recorddirectory", BLOCK_TEST_DIRECTORY);
    gds->consolePrintLevel = PrintLevel::WARNING;
    auto rel1 = gds->getRelay(0);
    auto rel2 = gds->getRelay(1);
    const auto blockParameterMap = makeBlockParameterMap();
    const auto stringBlockParameterMap = makeStringBlockParameterMap();
    auto& plist = blockParameterMap[caseIndex];

    auto bb1 = static_cast<GridBlock*>(blockFactory->makeObject(plist.first));
    auto bb2 = static_cast<GridBlock*>(blockFactory->makeObject(plist.first));

    ASSERT_NE(bb1, nullptr);
    ASSERT_NE(bb2, nullptr);
    for (const auto& parameterValue : plist.second) {
        bb1->set(parameterValue.first, parameterValue.second);
        bb2->set(parameterValue.first, parameterValue.second);
    }

    auto kfind = stringBlockParameterMap.find(plist.first);
    if (kfind != stringBlockParameterMap.end()) {
        auto blockParameters = stringBlockParameterMap.at(plist.first);
        for (const auto& parameterValue : blockParameters) {
            bb1->set(parameterValue.first, parameterValue.second);

            bb2->set(parameterValue.first, parameterValue.second);
        }
    }
    rel1->add(bb1);
    rel2->add(bb2);
    int retval = gds->dynInitialize();

    EXPECT_EQ(retval, 0);

    int mmatch = runJacobianCheck(gds, cDaeSolverMode, 1e-5);
    if (mmatch > 0) {
        std::cout << " mismatching Jacobian in " << plist.first << '\n';
        ASSERT_EQ(mmatch, 0);
    }

    mmatch = runResidualCheck(gds, cDaeSolverMode);
    if (mmatch > 0) {
        std::cout << " mismatching residual in " << plist.first << '\n';
        ASSERT_EQ(mmatch, 0);
    }

    gds->run();
    if (gds->getSimulationTime() < 7.99) {
        runJacobianCheck(gds, cDaeSolverMode);
        runResidualCheck(gds, cDaeSolverMode);
        ASSERT_GT(gds->getSimulationTime(), 7.99)
            << "GridBlock " << plist.first << " failed to solve";
    }

    std::string recname = std::string(BLOCK_TEST_DIRECTORY "blocktest.dat");
    TimeSeriesMulti<> ts3;
    ts3.loadBinaryFile(recname);
    std::vector<double> difference(ts3.size());
    compareVec(ts3[1], ts3[2], difference);
    auto maxDifference = absMax(difference);
    auto meanDifference = mean(difference);
    EXPECT_TRUE((maxDifference < 1e-2) || (meanDifference < 2e-3));
    int ret = remove(recname.c_str());

    if ((maxDifference > 1e-2) && (meanDifference > 2e-3)) {
        std::cout << " mismatching results in " << plist.first << '\n';
    }
    EXPECT_EQ(ret, 0);
}

INSTANTIATE_TEST_SUITE_P(AllBlocks, BlockCompareTests, ::testing::Range(0, 14));

#ifdef GRIDDYN_ENABLE_CVODE
/** test the control block if they can handle a differential only Jacobian and an algebraic only
 * Jacobian
 */
TEST_P(BlockCompareTests, BlockAlgDiffJacTest)
{
    const auto caseIndex = GetParam();
    std::string fileName = std::string(BLOCK_TEST_DIRECTORY "block_test_compare.xml");

    auto blockFactory = CoreObjectFactory::instance()->getFactory("block");
    const auto blockParameterMap = makeBlockParameterMap();
    const auto stringBlockParameterMap = makeStringBlockParameterMap();
    auto& plist = blockParameterMap[caseIndex];

    gds = readSimXMLFile(fileName);
    ASSERT_NE(gds, nullptr);
    gds->solverSet("powerflow", "printlevel", 0);
    gds->solverSet("dynamic", "printlevel", 0);
    gds->set("recorddirectory", BLOCK_TEST_DIRECTORY);
    gds->consolePrintLevel = PrintLevel::WARNING;
    auto rel1 = gds->getRelay(0);
    auto rel2 = gds->getRelay(1);

    auto bb1 = static_cast<GridBlock*>(blockFactory->makeObject(plist.first));
    auto bb2 = static_cast<GridBlock*>(blockFactory->makeObject(plist.first));

    ASSERT_NE(bb1, nullptr);
    ASSERT_NE(bb2, nullptr);
    for (const auto& parameterValue : plist.second) {
        bb1->set(parameterValue.first, parameterValue.second);

        bb2->set(parameterValue.first, parameterValue.second);
    }

    auto kfind = stringBlockParameterMap.find(plist.first);
    if (kfind != stringBlockParameterMap.end()) {
        auto blockParameters = stringBlockParameterMap.at(plist.first);
        for (const auto& parameterValue : blockParameters) {
            bb1->set(parameterValue.first, parameterValue.second);

            bb2->set(parameterValue.first, parameterValue.second);
        }
    }
    rel1->add(bb1);
    rel2->add(bb2);
    int retval = gds->dynInitialize();

    EXPECT_EQ(retval, 0);
    auto mmatch = runResidualCheck(gds, cDaeSolverMode);
    ASSERT_EQ(mmatch, 0) << "GridBlock " << plist.first << " residual issue";
    mmatch = runDerivativeCheck(gds, cDaeSolverMode);
    ASSERT_EQ(mmatch, 0) << "GridBlock " << plist.first << " derivative issue";
    mmatch = runAlgebraicCheck(gds, cDaeSolverMode);
    ASSERT_EQ(mmatch, 0) << "GridBlock " << plist.first << " algebraic issue";
    mmatch = runJacobianCheck(gds, cDynDiffSolverMode);
    ASSERT_EQ(mmatch, 0) << "GridBlock " << plist.first << " Jacobian dynDiff issue";
    mmatch = runJacobianCheck(gds, cDynAlgSolverMode);
    ASSERT_EQ(mmatch, 0) << "GridBlock " << plist.first << " Jacobian dynAlg issue";
}

#endif

TEST(BlockDescriptionTests, InheritedSettingsAndClassManagedLimits)
{
    ControlBlock block;
    ASSERT_TRUE(block.getModelDescription().describesExactType(block));
    block.set("gain", 2.0);
    block.set("t", 0.2);
    block.set("t2", 0.1);
    EXPECT_DOUBLE_EQ(block.get("k"), 2.0);
    EXPECT_DOUBLE_EQ(block.get("t1"), 0.2);
    EXPECT_DOUBLE_EQ(block.get("t2"), 0.1);
    EXPECT_NO_THROW(block.set("# unused", kNullVal));

    const auto* limit = block.getModelDescription().find("max");
    ASSERT_NE(limit, nullptr);
    EXPECT_EQ(limit->kind(), ModelFieldKind::COMMAND);
    EXPECT_NO_THROW(block.set("max", 1.0));
}
