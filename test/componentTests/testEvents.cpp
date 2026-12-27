/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/CoreObject.h"
#include "fileInput/fileInput.h"
#include "griddyn/GridBus.h"
#include "griddyn/Load.h"
#include "griddyn/events/CompoundEventPlayer.h"
#include "griddyn/events/Event.h"
#include "griddyn/events/EventQueue.h"
#include "griddyn/events/InterpolatingPlayer.h"
#include "griddyn/events/ParameterOperator.h"
#include "griddyn/events/Player.h"
#include "griddyn/events/ReversibleEvent.h"
#include "griddyn/loads/ZipLoad.h"
#include "griddyn/measurement/Recorder.h"
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <string>
#include <vector>

// test case for CoreObject object

static const char event_test_directory[] = GRIDDYN_TEST_DIRECTORY "/event_tests/";

class EventTests: public GridDynSimulationTestFixture, public ::testing::Test {};

namespace {
class InterpolatingEventTarget: public griddyn::CoreObject {
  public:
    double value = 0.0;
    double slope = 0.0;

    void set(std::string_view param, double val, units::unit unitType) override
    {
        if (param == "value") {
            value = val;
        } else if (param == "slope") {
            slope = val;
        } else {
            griddyn::CoreObject::set(param, val, unitType);
        }
    }
};

class StringReversibleEvent: public griddyn::events::ReversibleEvent {
  public:
    StringReversibleEvent(): griddyn::events::ReversibleEvent(0.0) { stringEvent = true; }
};

}  // namespace

TEST_F(EventTests, HelpersIgnoreEmptyAndCommentKeys)
{
    griddyn::events::CompoundEventPlayer player;
    griddyn::Recorder recorder;
    for (auto* helper : {static_cast<griddyn::HelperObject*>(&player),
                         static_cast<griddyn::HelperObject*>(&recorder)}) {
        for (const auto* key : {"", "# comment"}) {
            EXPECT_NO_THROW(helper->set(key, "ignored"));
            EXPECT_NO_THROW(helper->set(key, std::numeric_limits<double>::quiet_NaN()));
            EXPECT_NO_THROW(helper->setFlag(key, true));
        }
        EXPECT_THROW(helper->set("unknown", "value"), griddyn::UnrecognizedParameter);
    }
}

TEST_F(EventTests, NumericArmedUsesTheHelperFlagRule)
{
    griddyn::Event event;
    event.set("armed", -0.05);
    EXPECT_TRUE(event.isArmed());
    event.set("armed", 0.0);
    EXPECT_FALSE(event.isArmed());
    EXPECT_THROW(event.set("armed", std::numeric_limits<double>::quiet_NaN()),
                 griddyn::InvalidParameterValue);
    EXPECT_FALSE(event.isArmed());
}

TEST_F(EventTests, EventTestLoadstring)
{
    std::string fileName = std::string(event_test_directory) + "event_test_loadstring.xml";
    gds = griddyn::readSimXMLFile(fileName);

    griddyn::EventInfo gdEI;
    gdEI.loadString("@2+3|LINK#1:param(MW)=13", gds->getRoot());

    ASSERT_NE(gdEI.targetObjs[0], nullptr);
    EXPECT_EQ(gdEI.fieldList[0], "param");
    EXPECT_EQ(gdEI.value[0], 13);
    EXPECT_EQ(gdEI.units[0], units::MW);
    EXPECT_EQ(gdEI.time[0], griddyn::CoreTime(2));
    EXPECT_EQ(gdEI.period, griddyn::CoreTime(3));
}

TEST_F(EventTests, EventInfoParsesSampleListsFilesAndInvalidSchedules)
{
    griddyn::CoreObject target;
    griddyn::EventInfo samples("@1, 2+5|value=3, 4", &target);
    ASSERT_EQ(samples.time.size(), 2U);
    ASSERT_EQ(samples.value.size(), 2U);
    EXPECT_EQ(samples.time[0], griddyn::CoreTime(1.0));
    EXPECT_EQ(samples.time[1], griddyn::CoreTime(2.0));
    EXPECT_EQ(samples.period, griddyn::CoreTime(5.0));
    EXPECT_DOUBLE_EQ(samples.value[0], 3.0);
    EXPECT_DOUBLE_EQ(samples.value[1], 4.0);

    griddyn::EventInfo trailingTime("value=8 @3", &target);
    ASSERT_EQ(trailingTime.time.size(), 1U);
    EXPECT_EQ(trailingTime.time[0], griddyn::CoreTime(3.0));
    EXPECT_DOUBLE_EQ(trailingTime.value[0], 8.0);

    griddyn::EventInfo fileEvent("@1|value={samples.csv#3}+4", &target);
    EXPECT_EQ(fileEvent.file, "samples.csv");
    ASSERT_EQ(fileEvent.columns.size(), 1U);
    EXPECT_EQ(fileEvent.columns[0], 3);
    EXPECT_EQ(fileEvent.period, griddyn::CoreTime(4.0));

    EXPECT_THROW(griddyn::EventInfo("@nan|value=1", &target), griddyn::InvalidParameterValue);
    EXPECT_THROW(griddyn::EventInfo("@1|value=nan", &target), griddyn::InvalidParameterValue);
    EXPECT_THROW(griddyn::EventInfo("@1|value", &target), griddyn::InvalidParameterValue);
    EXPECT_THROW(griddyn::EventInfo("@1|value={}", &target), griddyn::InvalidParameterValue);
}

TEST(EventFactoryTests, BasicEventFactoryConvertsUnitsAndReportsFailedUpdates)
{
    using namespace griddyn;
    ZipLoad load("target");
    load.set("basepower", 100.0);
    auto event = makeEvent("p(MW)", 30.0, 2.0, &load);
    ASSERT_NE(event, nullptr);
    EXPECT_EQ(event->trigger(1.0), ChangeCode::NOT_TRIGGERED);
    event->setValue(20000.0, units::kW);
    EXPECT_EQ(event->trigger(2.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_NEAR(load.get("p"), 0.2, 1e-12);
    EXPECT_FALSE(event->isArmed());
    auto parsed = makeEvent("@3|q(MW)=15", &load);
    ASSERT_NE(parsed, nullptr);
    EXPECT_EQ(parsed->trigger(3.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_NEAR(load.get("q"), 0.15, 1e-12);
    parsed->set("field", "invalid_field");
    EXPECT_EQ(parsed->trigger(), ChangeCode::EXECUTION_FAILURE);
    EXPECT_EQ(parsed->trigger(4.0), ChangeCode::EXECUTION_FAILURE);
    Event unattached;
    EXPECT_EQ(unattached.trigger(), ChangeCode::EXECUTION_FAILURE);
    unattached.setTime(0.0);
    EXPECT_EQ(unattached.trigger(1.0), ChangeCode::EXECUTION_FAILURE);
    EXPECT_THROW(EventInfo("@1value=2", &load), InvalidParameterValue);
    EXPECT_THROW(EventInfo("@1|p=2x", &load), InvalidParameterValue);
    EXPECT_THROW(EventInfo("@1|p={samples.csv}bad", &load), InvalidParameterValue);
}

TEST(EventFactoryTests, CompoundPlayerClonesAndExecutesScheduledScalarAssignment)
{
    using namespace griddyn;
    InterpolatingEventTarget target;
    EventInfo info;
    info.type = "compoundplayer";
    info.targetObjs = {&target};
    info.fieldList = {"value"};
    info.units = {units::MW};
    info.value = {1.0};
    info.time = {2.0};
    info.period = 3.0;
    auto event = makeEvent(info, &target);
    auto* compoundPlayer = dynamic_cast<events::CompoundEventPlayer*>(event.get());
    ASSERT_NE(compoundPlayer, nullptr);
    auto& player = *compoundPlayer;
    ASSERT_TRUE(player.setTarget(&target, "value"));
    player.setTimeValue(4.0, 8.0);
    player.initialize();
    EXPECT_NE(player.to_string().find("value(MW)"), std::string::npos);
    EXPECT_EQ(player.trigger(3.0), ChangeCode::NOT_TRIGGERED);
    auto copy = player.clone();
    EXPECT_EQ(copy->nextTriggerTime(), CoreTime(4.0));
    EXPECT_EQ(copy->trigger(), ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.value, 8.0);
    player.setTime(5.0);
    EXPECT_EQ(player.trigger(5.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.value, 8.0);
    EXPECT_EQ(player.nextTriggerTime(), CoreTime(8.0));
    player.setTarget(&target, "invalid_field");
    EXPECT_EQ(player.trigger(), ChangeCode::EXECUTION_FAILURE);
    player.setTime(6.0);
    EXPECT_EQ(player.trigger(6.0), ChangeCode::EXECUTION_FAILURE);
    EXPECT_FALSE(player.setTarget(nullptr));
    info.period = timeZero;
    events::CompoundEventPlayer oneShot(info, &target);
    ASSERT_TRUE(oneShot.setTarget(&target, "value"));
    EXPECT_EQ(oneShot.trigger(2.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_FALSE(oneShot.isArmed());
}

TEST(EventFactoryTests, CompoundPlayerDefaultAndSentinelPeriodsFireOnlyOnce)
{
    using namespace griddyn;
    InterpolatingEventTarget target;
    events::CompoundEventPlayer player;
    ASSERT_TRUE(player.setTarget(&target, "value"));
    player.setTimeValue(2.0, 3.0);
    EXPECT_EQ(player.trigger(1.0), ChangeCode::NOT_TRIGGERED);
    EXPECT_EQ(player.trigger(2.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.value, 3.0);
    EXPECT_FALSE(player.isArmed());
    target.value = 4.0;
    EXPECT_EQ(player.trigger(3.0), ChangeCode::NOT_TRIGGERED);
    EXPECT_DOUBLE_EQ(target.value, 4.0);

    EventInfo info;
    info.type = "compoundplayer";
    info.time = {2.0};
    info.value = {5.0};
    info.fieldList = {"value"};
    info.period = maxTime;
    auto sentinel = makeEvent(info, &target);
    ASSERT_NE(sentinel, nullptr);
    EXPECT_EQ(sentinel->trigger(2.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.value, 5.0);
    EXPECT_FALSE(sentinel->isArmed());

    auto queued = std::make_shared<events::CompoundEventPlayer>();
    ASSERT_TRUE(queued->setTarget(&target, "value"));
    queued->setTimeValue(4.0, 6.0);
    EventQueue queue;
    queue.insert(queued);
    EXPECT_EQ(queue.getNextTime(), CoreTime(4.0));
    EXPECT_EQ(queue.executeEvents(4.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.value, 6.0);
    EXPECT_FALSE(queued->isArmed());
    EXPECT_EQ(queue.getNextTime(), maxTime);
}

TEST(EventFactoryTests, CompoundPlayerCatchesUpAndStopsAtTimeLimit)
{
    using namespace griddyn;
    InterpolatingEventTarget target;
    EventInfo info;
    info.type = "compoundplayer";
    info.time = {-1e-6};
    info.value = {1.0};
    info.fieldList = {"value"};
    info.period = CoreTime(1e-6);
    auto player = makeEvent(info, &target);
    ASSERT_NE(player, nullptr);
    EXPECT_EQ(player->trigger(1000.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(player->nextTriggerTime(), CoreTime(1000.0) + info.period);
    EXPECT_TRUE(player->isArmed());

    info.time = {maxTime - CoreTime(1.0)};
    info.period = 2.0;
    auto last = makeEvent(info, &target);
    ASSERT_NE(last, nullptr);
    EXPECT_EQ(last->trigger(info.time[0]), ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(last->nextTriggerTime(), maxTime);
    EXPECT_FALSE(last->isArmed());
}

TEST(EventFactoryTests, CompoundPlayerFileScheduleWrapsAndEndsSafely)
{
    using namespace griddyn;
    InterpolatingEventTarget target;
    EventInfo info;
    info.fieldList = {"value"};
    info.value = {1.0};
    info.period = 5.0;
    const std::string schedule = std::string(event_test_directory) + "compound_player_times.csv";
    events::CompoundEventPlayer periodic(info, &target);
    periodic.loadEventFile(schedule);
    EXPECT_EQ(periodic.nextTriggerTime(), CoreTime(1.0));
    EXPECT_EQ(periodic.trigger(1.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(periodic.nextTriggerTime(), CoreTime(3.0));
    EXPECT_EQ(periodic.trigger(3.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(periodic.nextTriggerTime(), CoreTime(6.0));
    EXPECT_EQ(periodic.trigger(6.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(periodic.nextTriggerTime(), CoreTime(8.0));
    auto copy = periodic.clone();
    EXPECT_EQ(copy->trigger(8.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(copy->nextTriggerTime(), CoreTime(11.0));
    EXPECT_EQ(periodic.trigger(18.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(periodic.nextTriggerTime(), CoreTime(21.0));

    info.period = timeZero;
    events::CompoundEventPlayer oneShot(info, &target);
    oneShot.loadEventFile(schedule);
    EXPECT_EQ(oneShot.trigger(1.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(oneShot.trigger(3.0), ChangeCode::PARAMETER_CHANGE);
    EXPECT_FALSE(oneShot.isArmed());
    EXPECT_EQ(oneShot.trigger(4.0), ChangeCode::NOT_TRIGGERED);
}

TEST_F(EventTests, CompoundEventAppliesAndClonesMultipleAssignments)
{
    InterpolatingEventTarget first;
    InterpolatingEventTarget second;
    griddyn::EventInfo info;
    info.targetObjs = {&first, &second};
    info.fieldList = {"value", "slope"};
    info.units = {units::MW, units::MW};
    info.value = {1.0, 2.0};
    info.time = {3.0};

    auto event = griddyn::makeEvent(info, &first);
    auto* compound = dynamic_cast<griddyn::events::CompoundEvent*>(event.get());
    ASSERT_NE(compound, nullptr);
    EXPECT_EQ(compound->getObject(), &first);
    std::vector<griddyn::CoreObject*> targets;
    compound->getObjects(targets);
    EXPECT_EQ(targets, (std::vector<griddyn::CoreObject*>{&first, &second}));
    EXPECT_NE(compound->to_string().find("value(MW)"), std::string::npos);

    auto clone = compound->clone();
    auto* compoundClone = dynamic_cast<griddyn::events::CompoundEvent*>(clone.get());
    ASSERT_NE(compoundClone, nullptr);
    EXPECT_EQ(compoundClone->getObject(), &first);

    compound->setValue(std::vector<double>{4.0, 5.0});
    EXPECT_EQ(compound->trigger(2.0), griddyn::ChangeCode::NOT_TRIGGERED);
    EXPECT_EQ(compound->trigger(3.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(first.value, 4.0);
    EXPECT_DOUBLE_EQ(second.slope, 5.0);
    EXPECT_FALSE(compound->isArmed());

    EXPECT_EQ(clone->trigger(), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(first.value, 1.0);
    EXPECT_DOUBLE_EQ(second.slope, 2.0);
}

TEST_F(EventTests, PlayerPeriodChangesRepeatTimeWithoutChangingTheSample)
{
    griddyn::CoreObject target;
    griddyn::events::Player player;
    ASSERT_TRUE(player.setTarget(&target, "id"));
    player.setTimeValue(std::vector<griddyn::CoreTime>{1.0, 2.0}, std::vector<double>{3.0, 4.0});
    player.set("period", 5.0);

    player.trigger(1.0);
    EXPECT_EQ(target.getUserID(), 3);
    player.trigger(2.0);
    EXPECT_EQ(target.getUserID(), 4);
    EXPECT_EQ(player.nextTriggerTime(), griddyn::CoreTime(6.0));
}

TEST(PlayerTests, ClonePreservesCurrentSampleAndTimeOffset)
{
    InterpolatingEventTarget target;
    griddyn::events::Player player;
    ASSERT_TRUE(player.setTarget(&target, "value"));
    player.set("timeoffset", 0.25);
    player.setTimeValue(std::vector<griddyn::CoreTime>{1.0, 2.0}, std::vector<double>{3.0, 4.0});

    auto clone = player.clone();
    EXPECT_EQ(clone->nextTriggerTime(), griddyn::CoreTime(1.25));
    EXPECT_EQ(clone->to_string(), player.to_string());
    EXPECT_EQ(clone->trigger(1.25), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.value, 3.0);
    EXPECT_EQ(clone->nextTriggerTime(), griddyn::CoreTime(2.25));
}

TEST(InterpolatingPlayerTests, SamplesLinearSegmentsAtTheConfiguredRate)
{
    griddyn::CoreObject target;
    griddyn::EventInfo info;
    info.type = "interpolating";
    info.targetObjs.push_back(&target);
    info.fieldList.emplace_back("nextupdatetime");
    info.time = {0.0, 1.0, 2.0};
    info.value = {0.0, 10.0, 30.0};

    auto event = griddyn::makeEvent(info, &target);
    auto* player = dynamic_cast<griddyn::events::InterpolatingPlayer*>(event.get());
    ASSERT_NE(player, nullptr);
    player->set("samplerate", 2.0);

    EXPECT_EQ(player->nextTriggerTime(), griddyn::CoreTime(0.0));
    EXPECT_EQ(player->trigger(0.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 0.0);
    EXPECT_EQ(player->nextTriggerTime(), griddyn::CoreTime(0.5));

    EXPECT_EQ(player->trigger(0.49), griddyn::ChangeCode::NOT_TRIGGERED);
    EXPECT_EQ(player->trigger(0.5), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 5.0);
    EXPECT_EQ(player->trigger(1.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 10.0);
    EXPECT_EQ(player->trigger(1.5), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 20.0);
    EXPECT_EQ(player->trigger(2.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 30.0);

    auto clone = player->clone();
    ASSERT_NE(dynamic_cast<griddyn::events::InterpolatingPlayer*>(clone.get()), nullptr);
    EXPECT_EQ(clone->to_string(), player->to_string());
}

TEST(InterpolatingPlayerTests, RejectsInvalidSamplingRatesAndAllowsConfigurationBeforeData)
{
    griddyn::events::InterpolatingPlayer player;
    EXPECT_THROW(player.set("sampleperiod", 0.0), griddyn::InvalidParameterValue);
    EXPECT_THROW(player.set("sampleperiod", -0.5), griddyn::InvalidParameterValue);
    EXPECT_THROW(player.set("sampleperiod", std::numeric_limits<double>::infinity()),
                 griddyn::InvalidParameterValue);
    EXPECT_THROW(player.set("samplerate", 0.0), griddyn::InvalidParameterValue);
    EXPECT_THROW(player.set("samplerate", std::numeric_limits<double>::infinity()),
                 griddyn::InvalidParameterValue);

    EXPECT_NO_THROW(player.set("slopefield", "slope"));
    EXPECT_NO_THROW(player.setFlag("useslopefield", false));
    EXPECT_NO_THROW(player.setTimeValue(std::vector<griddyn::CoreTime>{0.0, 1.0},
                                        std::vector<double>{2.0, 4.0}));
}

TEST(InterpolatingPlayerTests, SlopeFieldModeEmitsEachPointAndItsForwardSlope)
{
    InterpolatingEventTarget target;
    griddyn::events::InterpolatingPlayer player;
    ASSERT_TRUE(player.setTarget(&target, "value"));
    player.setTimeValue(std::vector<griddyn::CoreTime>{0.0, 1.0, 2.0},
                        std::vector<double>{0.0, 10.0, 30.0});
    player.set("slopefield", "slope");

    EXPECT_EQ(player.trigger(0.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.value, 0.0);
    EXPECT_DOUBLE_EQ(target.slope, 10.0);
    EXPECT_EQ(player.trigger(1.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.value, 10.0);
    EXPECT_DOUBLE_EQ(target.slope, 20.0);
}

TEST(InterpolatingPlayerTests, PeriodicSeriesInterpolatesAcrossTheLoopBoundary)
{
    griddyn::CoreObject target;
    griddyn::events::InterpolatingPlayer player(0.0, 3.0);
    ASSERT_TRUE(player.setTarget(&target, "nextupdatetime"));
    player.set("sampleperiod", 0.5);
    player.setTimeValue(std::vector<griddyn::CoreTime>{0.0, 1.0, 2.0},
                        std::vector<double>{0.0, 10.0, 30.0});

    EXPECT_EQ(player.trigger(0.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(player.trigger(0.5), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(player.trigger(1.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(player.trigger(1.5), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(player.trigger(2.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 30.0);
    EXPECT_EQ(player.nextTriggerTime(), griddyn::CoreTime(2.5));

    EXPECT_EQ(player.trigger(2.5), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 15.0);
    EXPECT_EQ(player.trigger(3.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 0.0);
}

TEST(ReversibleEventTests, ScheduledEventsCaptureUndoOnlyWhenTheyFire)
{
    griddyn::CoreObject target;
    target.set("nextupdatetime", 3.0);

    griddyn::EventInfo info;
    info.type = "reversible";
    info.targetObjs.push_back(&target);
    info.fieldList.emplace_back("nextupdatetime");
    info.time.emplace_back(2.0);
    info.value.push_back(10.0);

    auto event = griddyn::makeEvent(info, &target);
    auto* reversible = dynamic_cast<griddyn::events::ReversibleEvent*>(event.get());
    ASSERT_NE(reversible, nullptr);
    EXPECT_DOUBLE_EQ(reversible->query(), 3.0);

    EXPECT_EQ(reversible->trigger(1.0), griddyn::ChangeCode::NOT_TRIGGERED);
    target.set("nextupdatetime", 5.0);
    EXPECT_EQ(reversible->undo(), griddyn::ChangeCode::NOT_TRIGGERED);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 5.0);

    auto clone = reversible->clone();
    auto* reversibleClone = dynamic_cast<griddyn::events::ReversibleEvent*>(clone.get());
    ASSERT_NE(reversibleClone, nullptr);
    EXPECT_DOUBLE_EQ(reversibleClone->query(), 5.0);

    EXPECT_EQ(reversible->trigger(2.0), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 10.0);
    EXPECT_EQ(reversible->undo(), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(target.getNextUpdateTime(), 5.0);
    EXPECT_EQ(reversible->undo(), griddyn::ChangeCode::NOT_TRIGGERED);
}

TEST(ReversibleEventTests, UnconfiguredEventsCanBeCloned)
{
    griddyn::events::ReversibleEvent event("unconfigured");

    auto clone = event.clone();

    ASSERT_NE(clone, nullptr);
    EXPECT_NE(dynamic_cast<griddyn::events::ReversibleEvent*>(clone.get()), nullptr);
}

TEST(ReversibleEventTests, RetargetingDiscardsThePreviousUndoSnapshot)
{
    griddyn::CoreObject originalTarget;
    originalTarget.set("nextupdatetime", 3.0);
    griddyn::CoreObject replacementTarget;
    replacementTarget.set("nextupdatetime", 7.0);
    griddyn::events::ReversibleEvent event;
    ASSERT_TRUE(event.setTarget(&originalTarget, "nextupdatetime"));
    event.setValue(10.0);

    EXPECT_EQ(event.trigger(), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_DOUBLE_EQ(originalTarget.getNextUpdateTime(), 10.0);
    ASSERT_TRUE(event.setTarget(&replacementTarget, "nextupdatetime"));

    EXPECT_EQ(event.undo(), griddyn::ChangeCode::NOT_TRIGGERED);
    EXPECT_DOUBLE_EQ(originalTarget.getNextUpdateTime(), 10.0);
    EXPECT_DOUBLE_EQ(replacementTarget.getNextUpdateTime(), 7.0);
}

TEST(ReversibleEventTests, StringEventsRestorePreviousSupportedValues)
{
    griddyn::CoreObject target;
    target.set("description", "before");
    StringReversibleEvent event;
    ASSERT_TRUE(event.setTarget(&target, "description"));
    event.updateStringValue("after");

    EXPECT_EQ(event.trigger(), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(target.getDescription(), "after");
    EXPECT_EQ(event.undo(), griddyn::ChangeCode::PARAMETER_CHANGE);
    EXPECT_EQ(target.getDescription(), "before");
}

TEST(ParameterOperatorTests, NamedParameterAndParameterSetUpdateGridComponent)
{
    griddyn::GridLoad load("load");
    load.set("p", 0.25);
    load.set("q", 0.1);

    auto parameter = griddyn::make_parameterOperator("p as activePower", &load);
    ASSERT_NE(parameter, nullptr);
    EXPECT_EQ(parameter->getName(), "activePower");
    EXPECT_EQ(parameter->getObject(), &load);
    EXPECT_DOUBLE_EQ(parameter->getParameter(), 0.25);

    parameter->setParameter(0.5);
    EXPECT_DOUBLE_EQ(load.get("p"), 0.5);
    parameter->setTarget(&load, "q");
    EXPECT_DOUBLE_EQ(parameter->getParameter(), 0.1);
    parameter->setTarget(nullptr);
    parameter->setParameter(0.2);
    EXPECT_DOUBLE_EQ(load.get("q"), 0.2);

    std::vector<griddyn::CoreObject*> objects;
    parameter->getObjects(objects);
    EXPECT_EQ(objects, (std::vector<griddyn::CoreObject*>{&load}));

    griddyn::ParameterSet parameters;
    const auto index = parameters.add("p", &load);
    ASSERT_EQ(index, 0);
    ASSERT_NE(parameters[index], nullptr);
    parameters[index]->setParameter(0.75);
    EXPECT_DOUBLE_EQ(load.get("p"), 0.75);
}

TEST(ParameterOperatorTests, RetargetsDirectlyAndMatchesEquivalentComponent)
{
    griddyn::GridBus originalRoot("bus");
    auto* originalLoad = new griddyn::GridLoad("load");
    originalRoot.add(originalLoad);
    griddyn::GridBus replacementRoot("bus");
    auto* replacementLoad = new griddyn::GridLoad("load");
    replacementRoot.add(replacementLoad);

    griddyn::ParameterOperator parameter(originalLoad, "p");
    parameter.updateObject(&replacementRoot, griddyn::ObjectUpdateMode::MATCH);
    EXPECT_EQ(parameter.getObject(), replacementLoad);
    parameter.setParameter(0.3);
    EXPECT_DOUBLE_EQ(replacementLoad->get("p"), 0.3);
    EXPECT_DOUBLE_EQ(originalLoad->get("p"), 0.0);

    griddyn::GridBus unmatchedRoot("bus");
    unmatchedRoot.add(new griddyn::GridLoad("other"));
    EXPECT_THROW(parameter.updateObject(&unmatchedRoot, griddyn::ObjectUpdateMode::MATCH),
                 griddyn::ObjectUpdateFailException);
    EXPECT_EQ(parameter.getObject(), replacementLoad);

    griddyn::GridLoad directReplacement("direct");
    parameter.updateObject(&directReplacement);
    EXPECT_EQ(parameter.getObject(), &directReplacement);
    parameter.setParameter(0.4);
    EXPECT_DOUBLE_EQ(directReplacement.get("p"), 0.4);

    griddyn::CoreObject wrongType;
    EXPECT_THROW(parameter.updateObject(&wrongType), griddyn::ObjectUpdateFailException);
    EXPECT_EQ(parameter.getObject(), &directReplacement);
    EXPECT_THROW(parameter.updateObject(nullptr, griddyn::ObjectUpdateMode::MATCH),
                 griddyn::ObjectUpdateFailException);
}
