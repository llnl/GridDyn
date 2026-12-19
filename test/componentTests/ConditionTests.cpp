/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "griddyn/GridBus.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/measurement/Condition.h"
#include "griddyn/measurement/GrabberSet.h"
#include <array>
#include <gtest/gtest.h>
#include <memory>
#include <string_view>
#include <utility>
#include <vector>
// test case for CoreObject object

using namespace griddyn;

/** test basic operations */
TEST(ConditionTests, BasicTests)
{
    GridBus B;
    B.setVoltageAngle(1.0, 0.05);

    auto cond = makeCondition("voltage", "<", 0.7, &B);
    ASSERT_NE(cond, nullptr);

    EXPECT_NEAR(cond->evalCondition(), 0.3, std::abs(0.3) * 1e-6 + 1e-12);

    EXPECT_FALSE(cond->checkCondition());
    EXPECT_NEAR(cond->getVal(1), 1.0, 1e-7);

    EXPECT_NEAR(cond->getVal(2), 0.7, 1e-7);
}

/** test basic operations */
TEST(ConditionTests, BasicTest2)
{
    GridBus B;
    B.setVoltageAngle(1.0, 0.05);

    auto cond = makeCondition("voltage-0.4", "<", 0.7, &B);
    ASSERT_NE(cond, nullptr);

    EXPECT_NEAR(cond->evalCondition(), -0.1, std::abs(-0.1) * 1e-6 + 1e-12);

    EXPECT_TRUE(cond->checkCondition());
    EXPECT_NEAR(cond->getVal(1), 0.6, 1e-7);

    EXPECT_NEAR(cond->getVal(2), 0.7, 1e-7);
}

/** test basic operations */
TEST(ConditionTests, LinkTests)
{
    GridBus B1;
    B1.setVoltageAngle(1.0, 0.05);
    GridBus B2;
    B2.setVoltageAngle(1.05, -0.05);
    AcLine L2;
    L2.set("x", 0.01);
    L2.set("r", 0.001);

    L2.updateBus(&B1, 1);
    L2.updateBus(&B2, 2);
    L2.updateLocalCache();

    auto cond = makeCondition("current1>current2", &L2);
    ASSERT_NE(cond, nullptr);

    auto C1 = L2.getCurrent(1);
    auto C2 = L2.getCurrent(2);
    EXPECT_NEAR(cond->evalCondition() - (C1 - C2), 0.0, 1e-4);

    EXPECT_EQ(cond->checkCondition(), C1 > C2);
    EXPECT_NEAR(cond->getVal(1), C1, std::abs(C1) * 1e-6 + 1e-12);
    EXPECT_NEAR(cond->getVal(2), C2, std::abs(C2) * 1e-6 + 1e-12);
}

/** test basic operations */
TEST(ConditionTests, LinkTestsQueries)
{
    GridBus B1;
    B1.setVoltageAngle(1.0, 0.05);
    GridBus B2;
    B2.setVoltageAngle(1.05, -0.05);
    AcLine L2;
    L2.set("x", 0.01);
    L2.set("r", 0.001);
    L2.set("g", 0.05);

    L2.updateBus(&B1, 1);
    L2.updateBus(&B2, 2);
    L2.updateLocalCache();

    auto cond = makeCondition("current1-current2", ">", 0.01, &L2);
    ASSERT_NE(cond, nullptr);

    auto C1 = L2.getCurrent(1);
    auto C2 = L2.getCurrent(2);

    EXPECT_NEAR(cond->getVal(1), C1 - C2, std::abs(C1 - C2) * 1e-6 + 1e-12);
    EXPECT_NEAR(cond->getVal(2), 0.01, 1e-7);
}

/** test basic operations */
TEST(ConditionTests, LinkTestsQueries2)
{
    GridBus B1;
    B1.setVoltageAngle(1.0, 0.05);
    GridBus B2;
    B2.setVoltageAngle(1.05, -0.05);
    AcLine L2;
    L2.set("x", 0.01);
    L2.set("r", 0.001);
    L2.set("g", 0.05);

    L2.updateBus(&B1, 1);
    L2.updateBus(&B2, 2);
    L2.updateLocalCache();

    auto cond = makeCondition("(current1-current2)*(current1-current2)", ">", 0.01, &L2);
    ASSERT_NE(cond, nullptr);

    auto C1 = L2.getCurrent(1);
    auto C2 = L2.getCurrent(2);

    EXPECT_NEAR(cond->getVal(1),
                (C1 - C2) * (C1 - C2),
                std::abs((C1 - C2) * (C1 - C2)) * 1e-6 + 1e-12);
    EXPECT_NEAR(cond->getVal(2), 0.01, 1e-7);
}

/** test basic operations */
TEST(ConditionTests, LinkTestsQueries3)
{
    GridBus B1;
    B1.setVoltageAngle(1.0, 0.05);
    GridBus B2;
    B2.setVoltageAngle(1.05, -0.05);
    AcLine L2;
    L2.set("x", 0.01);
    L2.set("r", 0.001);
    L2.set("g", 0.05);

    L2.updateBus(&B1, 1);
    L2.updateBus(&B2, 2);
    L2.updateLocalCache();

    auto cond =
        makeCondition("hypot(abs(realcurrent1-realcurrent2),abs(imagcurrent1-imagcurrent2))",
                      ">",
                      0.01,
                      &L2);
    ASSERT_NE(cond, nullptr);

    auto R1 = L2.getRealCurrent(1);
    auto R2 = L2.getRealCurrent(2);
    auto I1 = L2.getImagCurrent(1);
    auto I2 = L2.getImagCurrent(2);

    EXPECT_NEAR(cond->getVal(1),
                std::hypot(std::abs(R1 - R2), std::abs(I1 - I2)),
                std::abs(std::hypot(std::abs(R1 - R2), std::abs(I1 - I2))) * 1e-6 + 1e-12);
    EXPECT_NEAR(cond->getVal(2), 0.01, 1e-7);
}

TEST(ConditionTests, ComparisonNamesAndEqualityMargins)
{
    GridBus bus;
    bus.setVoltageAngle(1.0, 0.0);
    const std::pair<std::string_view, ComparisonType> comparisons[] = {{">", ComparisonType::GT},
                                                                       {">=", ComparisonType::GE},
                                                                       {"<", ComparisonType::LT},
                                                                       {"<=", ComparisonType::LE},
                                                                       {"==", ComparisonType::EQ},
                                                                       {"!=", ComparisonType::NE}};
    for (const auto& [name, type] : comparisons) {
        SCOPED_TRACE(name);
        EXPECT_EQ(comparisonFromString(name), type);
        EXPECT_EQ(to_string(type), name);
        auto condition = makeCondition("voltage", type, 1.0, &bus);
        ASSERT_NE(condition, nullptr);
        const bool equality =
            type == ComparisonType::GE || type == ComparisonType::LE || type == ComparisonType::EQ;
        EXPECT_EQ(condition->checkCondition(), equality);
        EXPECT_EQ(condition->checkCondition(emptyStateData, cLocalSolverMode), equality);
    }
    EXPECT_EQ(comparisonFromString("unsupported"), ComparisonType::NULL_COMPARISON);
    EXPECT_EQ(to_string(ComparisonType::NULL_COMPARISON), "??");

    auto condition = makeCondition("voltage", ComparisonType::EQ, 1.0, &bus);
    ASSERT_NE(condition, nullptr);
    bus.setVoltageAngle(1.0625, 0.0);
    EXPECT_FALSE(condition->checkCondition());
    condition->setMargin(0.0625);
    condition->useMargin(true);
    EXPECT_DOUBLE_EQ(condition->evalCondition(), 0.0);
    EXPECT_TRUE(condition->checkCondition());
    bus.setVoltageAngle(1.125, 0.0);
    EXPECT_FALSE(condition->checkCondition());
    condition->setComparison("ne");
    EXPECT_TRUE(condition->checkCondition());
    condition->setMargin(0.125);
    EXPECT_FALSE(condition->checkCondition());
    condition->useMargin(false);
    EXPECT_TRUE(condition->checkCondition());
}

TEST(ConditionTests, RetargetsBothSidesOfAnExpression)
{
    GridBus original;
    original.setVoltageAngle(1.0, 0.5);
    GridBus replacement;
    replacement.setVoltageAngle(0.5, 0.75);

    Condition condition(std::make_shared<GrabberSet>("voltage", &original));
    condition.setConditionRHS(std::make_shared<GrabberSet>("angle", &original));
    condition.setComparison(ComparisonType::GT);
    EXPECT_TRUE(condition.checkCondition());
    EXPECT_EQ(condition.getObject(), &original);
    condition.updateObject(&replacement);
    EXPECT_EQ(condition.getObject(), &replacement);
    EXPECT_DOUBLE_EQ(condition.getVal(1), 0.5);
    EXPECT_DOUBLE_EQ(condition.getVal(2), 0.75);
    EXPECT_FALSE(condition.checkCondition());
    std::vector<CoreObject*> objects;
    condition.getObjects(objects);
    EXPECT_FALSE(objects.empty());
    for (const auto* object : objects) {
        EXPECT_EQ(object, &replacement);
    }
}

TEST(CompoundConditionTests, CountBasedModesEvaluateTheirTruthTables)
{
    using Mode = CompoundCondition::CompoundMode;
    GridBus bus;
    CompoundCondition compound;
    EXPECT_THROW(compound.add(nullptr), AddFailureException);
    for (double threshold : {0.5, 1.0, 1.5}) {
        auto condition = makeCondition("voltage", ComparisonType::GT, threshold, &bus);
        ASSERT_NE(condition, nullptr);
        compound.add(std::move(condition));
    }
    struct TruthTable {
        Mode mode;
        std::array<bool, 4> expected;
    };
    const TruthTable tables[] = {{Mode::AND, {false, false, false, true}},
                                 {Mode::ALL, {false, false, false, true}},
                                 {Mode::OR, {false, true, true, true}},
                                 {Mode::ANY, {false, true, true, true}},
                                 {Mode::NONE, {true, false, false, false}},
                                 {Mode::ONE_OF, {false, true, false, false}},
                                 {Mode::TWO_OF, {false, false, true, false}},
                                 {Mode::THREE_OF, {false, false, false, true}},
                                 {Mode::TWO_OR_MORE, {false, false, true, true}},
                                 {Mode::THREE_OR_MORE, {false, false, false, true}},
                                 {Mode::XOR, {false, true, false, true}},
                                 {Mode::ODD, {false, true, false, true}},
                                 {Mode::EVEN, {true, false, true, false}},
                                 {Mode::EVEN_MIN, {false, false, true, false}}};
    for (const auto& table : tables) {
        SCOPED_TRACE(static_cast<int>(table.mode));
        compound.setMode(table.mode);
        for (std::size_t count = 0; count < table.expected.size(); ++count) {
            SCOPED_TRACE(count);
            bus.setVoltageAngle(0.25 + 0.5 * static_cast<double>(count), 0.0);
            EXPECT_EQ(compound.checkCondition(), table.expected[count]);
            EXPECT_EQ(compound.checkCondition(emptyStateData, cLocalSolverMode),
                      table.expected[count]);
        }
    }
}
