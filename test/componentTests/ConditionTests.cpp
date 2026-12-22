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
    GridBus bus;
    bus.setVoltageAngle(1.0, 0.05);

    auto cond = makeCondition("voltage", "<", 0.7, &bus);
    ASSERT_NE(cond, nullptr);

    EXPECT_NEAR(cond->evalCondition(), 0.3, (std::abs(0.3) * 1e-6) + 1e-12);

    EXPECT_FALSE(cond->checkCondition());
    EXPECT_NEAR(cond->getVal(1), 1.0, 1e-7);

    EXPECT_NEAR(cond->getVal(2), 0.7, 1e-7);
}

/** test basic operations */
TEST(ConditionTests, BasicTest2)
{
    GridBus bus;
    bus.setVoltageAngle(1.0, 0.05);

    auto cond = makeCondition("voltage-0.4", "<", 0.7, &bus);
    ASSERT_NE(cond, nullptr);

    EXPECT_NEAR(cond->evalCondition(), -0.1, (std::abs(-0.1) * 1e-6) + 1e-12);

    EXPECT_TRUE(cond->checkCondition());
    EXPECT_NEAR(cond->getVal(1), 0.6, 1e-7);

    EXPECT_NEAR(cond->getVal(2), 0.7, 1e-7);
}

/** test basic operations */
TEST(ConditionTests, LinkTests)
{
    GridBus bus1;
    bus1.setVoltageAngle(1.0, 0.05);
    GridBus bus2;
    bus2.setVoltageAngle(1.05, -0.05);
    AcLine line;
    line.set("x", 0.01);
    line.set("r", 0.001);

    line.updateBus(&bus1, 1);
    line.updateBus(&bus2, 2);
    line.updateLocalCache();

    auto cond = makeCondition("current1>current2", &line);
    ASSERT_NE(cond, nullptr);

    auto current1 = line.getCurrent(1);
    auto current2 = line.getCurrent(2);
    EXPECT_NEAR(cond->evalCondition() - (current1 - current2), 0.0, 1e-4);

    EXPECT_EQ(cond->checkCondition(), current1 > current2);
    EXPECT_NEAR(cond->getVal(1), current1, (std::abs(current1) * 1e-6) + 1e-12);
    EXPECT_NEAR(cond->getVal(2), current2, (std::abs(current2) * 1e-6) + 1e-12);
}

/** test basic operations */
TEST(ConditionTests, LinkTestsQueries)
{
    GridBus bus1;
    bus1.setVoltageAngle(1.0, 0.05);
    GridBus bus2;
    bus2.setVoltageAngle(1.05, -0.05);
    AcLine line;
    line.set("x", 0.01);
    line.set("r", 0.001);
    line.set("g", 0.05);

    line.updateBus(&bus1, 1);
    line.updateBus(&bus2, 2);
    line.updateLocalCache();

    auto cond = makeCondition("current1-current2", ">", 0.01, &line);
    ASSERT_NE(cond, nullptr);

    auto current1 = line.getCurrent(1);
    auto current2 = line.getCurrent(2);

    EXPECT_NEAR(cond->getVal(1),
                current1 - current2,
                (std::abs(current1 - current2) * 1e-6) + 1e-12);
    EXPECT_NEAR(cond->getVal(2), 0.01, 1e-7);
}

/** test basic operations */
TEST(ConditionTests, LinkTestsQueries2)
{
    GridBus bus1;
    bus1.setVoltageAngle(1.0, 0.05);
    GridBus bus2;
    bus2.setVoltageAngle(1.05, -0.05);
    AcLine line;
    line.set("x", 0.01);
    line.set("r", 0.001);
    line.set("g", 0.05);

    line.updateBus(&bus1, 1);
    line.updateBus(&bus2, 2);
    line.updateLocalCache();

    auto cond = makeCondition("(current1-current2)*(current1-current2)", ">", 0.01, &line);
    ASSERT_NE(cond, nullptr);

    auto current1 = line.getCurrent(1);
    auto current2 = line.getCurrent(2);

    EXPECT_NEAR(cond->getVal(1),
                (current1 - current2) * (current1 - current2),
                (std::abs((current1 - current2) * (current1 - current2)) * 1e-6) + 1e-12);
    EXPECT_NEAR(cond->getVal(2), 0.01, 1e-7);
}

/** test basic operations */
TEST(ConditionTests, LinkTestsQueries3)
{
    GridBus bus1;
    bus1.setVoltageAngle(1.0, 0.05);
    GridBus bus2;
    bus2.setVoltageAngle(1.05, -0.05);
    AcLine line;
    line.set("x", 0.01);
    line.set("r", 0.001);
    line.set("g", 0.05);

    line.updateBus(&bus1, 1);
    line.updateBus(&bus2, 2);
    line.updateLocalCache();

    auto cond =
        makeCondition("hypot(abs(realcurrent1-realcurrent2),abs(imagcurrent1-imagcurrent2))",
                      ">",
                      0.01,
                      &line);
    ASSERT_NE(cond, nullptr);

    auto realCurrent1 = line.getRealCurrent(1);
    auto realCurrent2 = line.getRealCurrent(2);
    auto imagCurrent1 = line.getImagCurrent(1);
    auto imagCurrent2 = line.getImagCurrent(2);

    EXPECT_NEAR(cond->getVal(1),
                std::hypot(std::abs(realCurrent1 - realCurrent2),
                           std::abs(imagCurrent1 - imagCurrent2)),
                (std::abs(std::hypot(std::abs(realCurrent1 - realCurrent2),
                                     std::abs(imagCurrent1 - imagCurrent2))) *
                 1e-6) +
                    1e-12);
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

TEST(ConditionTests, ClonesPreserveComparisonMarginAndIndependentTargets)
{
    GridBus original;
    original.setVoltageAngle(0.9, 0.8);
    GridBus replacement;
    replacement.setVoltageAngle(0.5, 0.7);
    Condition condition(std::make_shared<GrabberSet>("voltage", &original));
    condition.setConditionRHS(std::make_shared<GrabberSet>("angle", &original));
    condition.setComparison(ComparisonType::LE);
    condition.setMargin(0.05);
    condition.useMargin(true);
    auto cloned = condition.clone();
    ASSERT_NE(cloned, nullptr);
    EXPECT_FALSE(cloned->checkCondition());
    EXPECT_NEAR(cloned->evalCondition(), 0.15, 1e-12);
    cloned->updateObject(&replacement);
    EXPECT_TRUE(cloned->checkCondition());
    EXPECT_TRUE(cloned->checkCondition(emptyStateData, cLocalSolverMode));
    EXPECT_NEAR(cloned->evalCondition(emptyStateData, cLocalSolverMode), -0.15, 1e-12);
    EXPECT_DOUBLE_EQ(cloned->getVal(2, emptyStateData, cLocalSolverMode), 0.7);
    EXPECT_EQ(condition.getObject(), &original);
    EXPECT_FALSE(condition.checkCondition());

    // Reuse the clone with a constant RHS and a different comparison operator.
    condition.setConditionRHS(0.85);
    condition.setComparison(ComparisonType::GT);
    condition.cloneTo(cloned.get());
    EXPECT_TRUE(cloned->checkCondition());
    EXPECT_DOUBLE_EQ(cloned->getVal(2, emptyStateData, cLocalSolverMode), 0.85);
    EXPECT_TRUE(cloned->checkCondition(emptyStateData, cLocalSolverMode));
    std::vector<CoreObject*> objects;
    cloned->getObjects(objects);
    ASSERT_FALSE(objects.empty());
    for (const auto* object : objects) {
        EXPECT_EQ(object, &original);
    }
    Condition emptyCondition;
    EXPECT_EQ(emptyCondition.getObject(), nullptr);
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
    const TruthTable tables[] = {{.mode = Mode::AND, .expected = {false, false, false, true}},
                                 {.mode = Mode::ALL, .expected = {false, false, false, true}},
                                 {.mode = Mode::OR, .expected = {false, true, true, true}},
                                 {.mode = Mode::ANY, .expected = {false, true, true, true}},
                                 {.mode = Mode::NONE, .expected = {true, false, false, false}},
                                 {.mode = Mode::ONE_OF, .expected = {false, true, false, false}},
                                 {.mode = Mode::TWO_OF, .expected = {false, false, true, false}},
                                 {.mode = Mode::THREE_OF, .expected = {false, false, false, true}},
                                 {.mode = Mode::TWO_OR_MORE,
                                  .expected = {false, false, true, true}},
                                 {.mode = Mode::THREE_OR_MORE,
                                  .expected = {false, false, false, true}},
                                 {.mode = Mode::XOR, .expected = {false, true, false, true}},
                                 {.mode = Mode::ODD, .expected = {false, true, false, true}},
                                 {.mode = Mode::EVEN, .expected = {true, false, true, false}},
                                 {.mode = Mode::EVEN_MIN, .expected = {false, false, true, false}}};
    for (const auto& table : tables) {
        SCOPED_TRACE(static_cast<int>(table.mode));
        compound.setMode(table.mode);
        for (std::size_t count = 0; count < table.expected.size(); ++count) {
            SCOPED_TRACE(count);
            bus.setVoltageAngle(0.25 + (0.5 * static_cast<double>(count)), 0.0);
            EXPECT_EQ(compound.checkCondition(), table.expected[count]);
            EXPECT_EQ(compound.checkCondition(emptyStateData, cLocalSolverMode),
                      table.expected[count]);
        }
    }
}
