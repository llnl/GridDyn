/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/ModelDescription.h"
#include "fileInput/readElement.h"
#include "griddyn/comms/Communicator.h"
#include "griddyn/comms/SchedulerMessage.h"
#include "griddyn/controllers/ReserveDispatcher.h"
#include "griddyn/controllers/Scheduler.h"
#include "griddyn/generators/IsocController.h"
#include "griddyn/sources/FileSource.h"
#include "griddyn/sources/sourceTypes.h"
#include <cstdio>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#define SOURCE_TEST_DIRECTORY GRIDDYN_TEST_DIRECTORY "/source_tests/"

class SourceTests: public GridDynSimulationTestFixture, public ::testing::Test {};

using namespace griddyn;
using namespace griddyn::sources;

TEST(SchedulerTests, PredictsSortedTargetsAndProcessesScheduleMessages)
{
    using Payload = comms::SchedulerMessagePayload;
    Scheduler scheduler(0.5);
    scheduler.set("commname", "coverageScheduler");
    scheduler.set("commtype", "basic");
    scheduler.set("base", 50.0, units::MW);
    scheduler.set("min", 10.0, units::MW);
    scheduler.set("max", 100.0, units::MW);
    EXPECT_DOUBLE_EQ(scheduler.get("min", units::MW), 10.0);
    EXPECT_DOUBLE_EQ(scheduler.get("max", units::MW), 100.0);
    EXPECT_DOUBLE_EQ(scheduler.getMin(), 0.2);
    EXPECT_DOUBLE_EQ(scheduler.getMax(), 2.0);
    scheduler.dynInitializeA(0.0, 0);
    IOdata fields;
    scheduler.dynInitializeB(noInputs, {0.5}, fields);
    auto client = makeCommunicator("basic", "coverageSchedulerClient", 0);
    client->initialize();
    const auto transmit = [&](Payload::SchedulerMessageType type,
                              std::vector<double> times,
                              std::vector<double> targets) {
        auto message = std::make_shared<CommMessage>(type);
        auto* payload = message->getPayload<Payload>();
        ASSERT_NE(payload, nullptr);
        payload->loadMessage(std::move(times), std::move(targets));
        client->transmit("coverageScheduler", message);
    };
    transmit(Payload::ADD_TARGETS, {3.0, 1.0, 2.0}, {1.75, 0.8, 3.0});
    EXPECT_EQ(scheduler.getNextUpdateTime(), 1.0);
    EXPECT_DOUBLE_EQ(scheduler.getTarget(), 0.8);
    EXPECT_DOUBLE_EQ(scheduler.predict(0.5), 0.5);
    EXPECT_DOUBLE_EQ(scheduler.predict(2.5), 2.0);
    EXPECT_DOUBLE_EQ(scheduler.predict(3.0), 1.75);
    EXPECT_DOUBLE_EQ(scheduler.getScheduledPower(), 0.5);
    scheduler.updateA(2.5);
    EXPECT_DOUBLE_EQ(scheduler.getScheduledPower(), 2.0);
    EXPECT_EQ(scheduler.getNextUpdateTime(), 3.0);
    scheduler.updateA(3.0);
    EXPECT_DOUBLE_EQ(scheduler.getScheduledPower(), 1.75);
    EXPECT_EQ(scheduler.getNextUpdateTime(), maxTime);
    EXPECT_DOUBLE_EQ(scheduler.predict(maxTime), 1.75);

    scheduler.setTarget(7.0, 1.2);
    scheduler.setTarget(6.0, 1.4);
    scheduler.setTarget(8.0, 0.9);
    transmit(Payload::UPDATE_TARGETS, {5.0}, {0.1});
    EXPECT_EQ(scheduler.getNextUpdateTime(), 5.0);
    scheduler.updateA(5.0);
    EXPECT_DOUBLE_EQ(scheduler.getScheduledPower(), 0.2);
    EXPECT_EQ(scheduler.getNextUpdateTime(), maxTime);
    scheduler.setTarget(7.0, 1.0);
    transmit(Payload::CLEAR_TARGETS, {}, {});
    EXPECT_EQ(scheduler.getNextUpdateTime(), maxTime);
    EXPECT_DOUBLE_EQ(scheduler.getTarget(), 0.2);
    transmit(Payload::REGISTER_DISPATCHER, {}, {});
    transmit(Payload::STARTUP, {}, {});
    transmit(Payload::SHUTDOWN, {}, {});
    std::vector<double> times{1.0};
    std::vector<double> targets;
    EXPECT_THROW(scheduler.setTarget(times, targets), InvalidParameterValue);
    times.clear();
    EXPECT_NO_THROW(scheduler.setTarget(times, targets));
}

TEST(SchedulerTests, RegulationLimitsPredictionAndCloneFollowAsymmetricRampRates)
{
    SchedulerReg scheduler(0.6, 0.0, "regulation");
    scheduler.set("rating", 100.0, units::MW);
    scheduler.set("max", 1.5, units::puMW);
    scheduler.set("min", 0.1, units::puMW);
    scheduler.set("rampup", 0.05, units::puMW / units::s);
    scheduler.set("rampdown", 0.04, units::puMW / units::s);
    scheduler.set("regupfrac", 0.2);
    scheduler.set("regdownfrac", 0.1);
    scheduler.set("regenabled", 1.0);
    EXPECT_NEAR(scheduler.getMax(), 1.3, 1e-12);
    EXPECT_NEAR(scheduler.getMin(), 0.2, 1e-12);
    EXPECT_THROW(scheduler.set("regfrac", 1.1), InvalidParameterValue);
    EXPECT_THROW(scheduler.set("rampdown", -0.01), InvalidParameterValue);
    EXPECT_THROW(scheduler.set("reserve", 2.0, units::puMW), InvalidParameterValue);
    EXPECT_THROW(scheduler.setReg(std::numeric_limits<double>::infinity()), InvalidParameterValue);
    scheduler.dynInitializeA(0.0, 0);
    IOdata fieldSet;
    scheduler.dynInitializeB(noInputs, {0.6, 0.0, 0.05}, fieldSet);
    scheduler.updateA(0.0);
    scheduler.setReg(0.4);
    EXPECT_NEAR(scheduler.getRegTarget(), 0.2, 1e-12);
    const double startingRegulation = scheduler.getReg();
    EXPECT_NEAR(scheduler.getRamp(), 0.05, 1e-12);
    EXPECT_NEAR(scheduler.getRampTime(), (0.2 - startingRegulation) / 0.05, 1e-10);
    const double predicted = scheduler.predict(1.0);
    scheduler.updateA(1.0);
    EXPECT_NEAR(scheduler.getReg(), startingRegulation + 0.05, 1e-12);
    EXPECT_NEAR(scheduler.predict(1.0), predicted, 1e-12);

    scheduler.setReg(-0.5);
    EXPECT_NEAR(scheduler.getRegTarget(), -0.1, 1e-12);
    EXPECT_NEAR(scheduler.getRamp(), -0.04, 1e-12);
    EXPECT_NEAR(scheduler.getRampTime(), (scheduler.getReg() + 0.1) / 0.04, 1e-10);
    std::unique_ptr<CoreObject> schedulerCopy(scheduler.clone());
    auto* cloned = dynamic_cast<SchedulerReg*>(schedulerCopy.get());
    ASSERT_NE(cloned, nullptr);
    EXPECT_TRUE(cloned->getRegEnabled());
    EXPECT_NEAR(cloned->getRegTarget(), -0.1, 1e-12);
    EXPECT_NEAR(cloned->getRegUpAvailable(), 0.2, 1e-12);
    EXPECT_NEAR(cloned->getRegDownAvailable(), 0.1, 1e-12);
    cloned->set("regenabled", 0.0);
    EXPECT_FALSE(cloned->getRegEnabled());
    EXPECT_TRUE(scheduler.getRegEnabled());
    EXPECT_NEAR(cloned->getMax(), 1.5, 1e-12);
    EXPECT_NEAR(cloned->getMin(), 0.1, 1e-12);
}

TEST(SchedulerMessageTests, RoundTripsTargetsAndRejectsMalformedPayloads)
{
    using Payload = comms::SchedulerMessagePayload;
    const Payload schedule({1.25, 4.0}, {0.75, -0.5});
    for (auto type : {Payload::ADD_TARGETS,
                      Payload::UPDATE_TARGETS,
                      Payload::UPDATE_RESERVES,
                      Payload::UPDATE_REGULATION_RESERVE,
                      Payload::USE_RESERVE,
                      Payload::UPDATE_REGULATION_TARGET}) {
        const auto text = schedule.to_string(type, 0);
        Payload decoded;
        decoded.from_string(type, 0, text, 0);
        EXPECT_EQ(decoded.m_time, schedule.m_time);
        EXPECT_EQ(decoded.m_target, schedule.m_target);
    }
    Payload decoded;
    const Payload startup({2.5}, {});
    for (auto type : {Payload::STARTUP, Payload::SHUTDOWN}) {
        decoded.from_string(type, 0, startup.to_string(type, 0), 0);
        EXPECT_EQ(decoded.m_time, startup.m_time);
        EXPECT_TRUE(decoded.m_target.empty());
        EXPECT_THROW(Payload{}.to_string(type, 0), std::invalid_argument);
    }
    EXPECT_THROW(decoded.from_string(Payload::ADD_TARGETS, 0, "1@bad", 0), std::invalid_argument);
    EXPECT_THROW(decoded.from_string(Payload::ADD_TARGETS, 0, "1@2 3", 0), std::invalid_argument);
    EXPECT_THROW(decoded.from_string(Payload::ADD_TARGETS, 0, "1@2", 5), std::invalid_argument);
    EXPECT_THROW(decoded.from_string(Payload::STARTUP, 0, "", 0), std::invalid_argument);
    const Payload mismatched({1.0}, {});
    EXPECT_THROW(mismatched.to_string(Payload::UPDATE_TARGETS, 0), std::invalid_argument);
    EXPECT_TRUE(decoded.to_string(Payload::CLEAR_TARGETS, 0).empty());
}

TEST(IsocControllerTests, FrequencyStepsDeadbandAndOutputLimits)
{
    class InspectableController: public IsocController {
      public:
        [[nodiscard]] double output() const { return m_output; }
    };
    InspectableController controller;
    controller.set("deadband", 0.01);
    controller.set("upstep", -0.2);
    controller.set("downstep", 0.1);
    controller.set("upperiod", 0.5);
    controller.set("downperiod", 0.25);
    controller.setLimits(0.3, -0.3);
    controller.dynInitializeA(0.0, 0);
    IOdata fieldSet(1);
    controller.dynInitializeB({-0.02}, {0.0}, fieldSet);
    EXPECT_DOUBLE_EQ(fieldSet[0], 0.0);
    controller.activate(0.0);
    EXPECT_NEAR(controller.getNextUpdateTime(), 0.5, 1e-9);
    controller.timestep(0.5, {-0.02}, cLocalSolverMode);
    EXPECT_DOUBLE_EQ(controller.output(), 0.1);
    controller.timestep(0.75, {-0.02}, cLocalSolverMode);
    EXPECT_DOUBLE_EQ(controller.output(), 0.2);
    controller.timestep(1.0, {-0.02}, cLocalSolverMode);
    EXPECT_DOUBLE_EQ(controller.output(), 0.3);
    controller.timestep(1.25, {0.02}, cLocalSolverMode);
    EXPECT_NEAR(controller.output(), 0.1, 1e-12);
    controller.timestep(1.75, {0.0}, cLocalSolverMode);
    EXPECT_NEAR(controller.output(), 0.1, 1e-12);
    controller.setLevel(-2.0);
    EXPECT_DOUBLE_EQ(controller.output(), -0.3);
    controller.set("m_output", 0.15);
    EXPECT_DOUBLE_EQ(controller.output(), 0.15);
    controller.setFreq(0.02);
    controller.updateA(2.25);
    EXPECT_NEAR(controller.output(), -0.05, 1e-12);
    controller.deactivate();
    EXPECT_DOUBLE_EQ(controller.output(), 0.0);
    EXPECT_EQ(controller.getNextUpdateTime(), maxTime);
    const std::unique_ptr<CoreObject> clonedObject(controller.clone());
    const auto* cloned = dynamic_cast<const IsocController*>(clonedObject.get());
    ASSERT_NE(cloned, nullptr);
    EXPECT_DOUBLE_EQ(cloned->get("deadband"), 0.01);
    EXPECT_DOUBLE_EQ(cloned->get("upstep"), -0.2);
    EXPECT_DOUBLE_EQ(cloned->get("downstep"), 0.1);
}

TEST(SchedulerTests, RampModesStartAndFinishAtTheirScheduledTimes)
{
    struct RampCase {
        const char* mode;
        double start;
        double finish;
    };
    for (const auto& test : {RampCase{.mode = "interp", .start = 0.0, .finish = 10.0},
                             RampCase{.mode = "midpoint", .start = 3.0, .finish = 7.0},
                             RampCase{.mode = "justintime", .start = 8.0, .finish = 10.0},
                             RampCase{.mode = "ontargetramp", .start = 10.0, .finish = 12.0},
                             RampCase{.mode = "delayed", .start = 10.0, .finish = 14.0}}) {
        SCOPED_TRACE(test.mode);
        SchedulerRamp scheduler(1.0);
        scheduler.set("ramp", 1.0);
        scheduler.set("ramptime", 4.0);
        scheduler.set("rampmode", test.mode);
        IOdata fieldSet;
        scheduler.dynInitializeA(0.0, 0);
        scheduler.dynInitializeB(noInputs, {1.0}, fieldSet);
        scheduler.setTarget(0.0, 1.0);
        scheduler.setTarget(10.0, 3.0);
        scheduler.setTarget(20.0, 3.0);

        scheduler.updateA(test.start);
        EXPECT_NEAR(scheduler.getScheduledPower(), 1.0, 1e-9);
        const double midpoint = (test.start + test.finish) / 2.0;
        EXPECT_NEAR(scheduler.predict(midpoint), 2.0, 1e-9);
        EXPECT_NEAR(scheduler.getScheduledPower(), 1.0, 1e-9);
        scheduler.updateA(midpoint);
        EXPECT_NEAR(scheduler.getScheduledPower(), 2.0, 1e-9);
        scheduler.updateA(test.finish);
        EXPECT_NEAR(scheduler.getScheduledPower(), 3.0, 1e-9);
        scheduler.updateA(20.0);
        EXPECT_NEAR(scheduler.getScheduledPower(), 3.0, 1e-9);
        EXPECT_DOUBLE_EQ(scheduler.getRamp(), 0.0);
    }
}

TEST(SchedulerTests, RateLimitsAndBoundsApplyWhileCompletingTheLastTarget)
{
    SchedulerRamp scheduler(1.0);
    scheduler.set("max", 4.0);
    scheduler.set("min", 0.0);
    scheduler.set("rampup", 1.0);
    scheduler.set("rampdown", 0.5);
    IOdata fieldSet;
    scheduler.dynInitializeA(0.0, 0);
    scheduler.dynInitializeB(noInputs, {1.0}, fieldSet);
    scheduler.setTarget(1.0, 9.0);
    scheduler.updateA(1.0);
    EXPECT_DOUBLE_EQ(scheduler.getScheduledPower(), 2.0);
    EXPECT_DOUBLE_EQ(scheduler.getNextUpdateTime(), 3.0);
    scheduler.updateA(3.0);
    EXPECT_DOUBLE_EQ(scheduler.getScheduledPower(), 4.0);

    scheduler.setTarget(4.0, -1.0);
    scheduler.updateA(4.0);
    EXPECT_DOUBLE_EQ(scheduler.getScheduledPower(), 3.5);
    EXPECT_DOUBLE_EQ(scheduler.getNextUpdateTime(), 11.0);
    scheduler.updateA(11.0);
    EXPECT_DOUBLE_EQ(scheduler.getScheduledPower(), 0.0);
    EXPECT_EQ(scheduler.getNextUpdateTime(), maxTime);
}

TEST(SchedulerTests, DownwardAndZeroRateRampsRespectTheirTiming)
{
    for (const auto* mode : {"justintime", "midpoint", "delayed", "ontargetramp"}) {
        SCOPED_TRACE(mode);
        SchedulerRamp scheduler(3.0);
        scheduler.set("rampup", 0.5);
        scheduler.set("rampdown", 1.0);
        scheduler.set("ramptime", 4.0);
        scheduler.set("rampmode", mode);
        IOdata fields;
        scheduler.dynInitializeA(0.0, 0);
        scheduler.dynInitializeB(noInputs, {3.0}, fields);
        scheduler.setTarget(0.0, 3.0);
        scheduler.setTarget(10.0, 1.0);
        const auto start = scheduler.getNextUpdateTime();
        scheduler.updateA(start);
        EXPECT_DOUBLE_EQ(scheduler.getScheduledPower(), 3.0);
        EXPECT_LT(scheduler.getRamp(), 0.0);
        EXPECT_LE(-scheduler.getRamp(), 1.0);
        const auto finish = scheduler.getNextUpdateTime();
        EXPECT_GE(finish, start);
        scheduler.updateA(finish);
        EXPECT_NEAR(scheduler.getScheduledPower(), 1.0, 1e-9);
        EXPECT_DOUBLE_EQ(scheduler.getRamp(), 0.0);
    }

    SchedulerRamp held(1.0);
    held.set("rampmode", "justintime");
    held.set("ramp", 0.0);
    IOdata fields;
    held.dynInitializeA(0.0, 0);
    held.dynInitializeB(noInputs, {1.0}, fields);
    held.setTarget(5.0, 2.0);
    EXPECT_DOUBLE_EQ(held.getRamp(), 0.0);
    held.updateA(5.0);
    EXPECT_DOUBLE_EQ(held.getScheduledPower(), 1.0);
    EXPECT_EQ(held.getNextUpdateTime(), maxTime);
}

TEST(SchedulerTests, EngineeringLimitsAndReserveConstraintsSurviveCloning)
{
    SchedulerRamp scheduler;
    scheduler.set("base", 200.0, units::MW);
    scheduler.set("min", 20.0, units::MW);
    scheduler.set("max", 180.0, units::MW);
    scheduler.set("reserve", 40.0, units::MW);
    scheduler.set("reserveramptime", 2.0, units::minute);
    const auto rampUnits = units::MW / units::s;
    for (const auto* field : {"ramp", "rampup", "rampdown"}) {
        scheduler.set(field, 10.0, rampUnits);
        EXPECT_NEAR(scheduler.get(field, rampUnits), 10.0, 1e-10);
        EXPECT_THROW(scheduler.set(field, -1.0, rampUnits), InvalidParameterValue);
    }
    for (const auto* field :
         {"ramp10", "ramp10up", "ramp10down", "ramp30", "ramp30up", "ramp30down"}) {
        scheduler.set(field, 80.0, units::MW);
        EXPECT_NEAR(scheduler.get(field, units::MW), 80.0, 1e-10);
        EXPECT_THROW(scheduler.set(field, -1.0, units::MW), InvalidParameterValue);
    }
    EXPECT_THROW(scheduler.set("reserveramptime", 0.0), InvalidParameterValue);
    EXPECT_THROW(scheduler.set("reserve", 200.0, units::MW), InvalidParameterValue);
    EXPECT_THROW(scheduler.set("max", 50.0, units::MW), InvalidParameterValue);
    EXPECT_THROW(scheduler.set("rampmode", "unknown"), InvalidParameterValue);
    EXPECT_THROW(scheduler.setReserveTarget(-1.0), InvalidParameterValue);
    scheduler.setReserveTarget(0.4);

    std::unique_ptr<CoreObject> schedulerCopy(scheduler.clone());
    auto* cloned = dynamic_cast<SchedulerRamp*>(schedulerCopy.get());
    ASSERT_NE(cloned, nullptr);
    EXPECT_NEAR(cloned->get("reserve", units::MW), 40.0, 1e-10);
    EXPECT_NEAR(cloned->get("reserveramptime", units::s), 120.0, 1e-10);
    EXPECT_NEAR(cloned->get("ramp10up", units::MW), 80.0, 1e-10);
    EXPECT_NEAR(cloned->getMin(), 0.1, 1e-10);
    EXPECT_NEAR(cloned->getMax(), 0.7, 1e-10);
    EXPECT_NEAR(cloned->getReserveTarget(), 0.2, 1e-10);
}

TEST(ReserveDispatcherTests, DispatchRespectsCapacityIntervalAndStopThreshold)
{
    SchedulerRamp large;
    SchedulerRamp small;
    large.set("reserve", 0.5);
    small.set("reserve", 0.25);
    ReserveDispatcher dispatcher;
    dispatcher.set("thresholdstart", 0.25);
    dispatcher.set("thresholdstop", 0.125);
    dispatcher.set("interval", 5.0);
    dispatcher.add(&large);
    dispatcher.add(static_cast<CoreObject*>(&small));
    dispatcher.add(&large);
    dispatcher.add(static_cast<SchedulerRamp*>(nullptr));
    CoreObject unsupported;
    EXPECT_THROW(dispatcher.add(&unsupported), UnrecognizedObjectException);
    EXPECT_DOUBLE_EQ(dispatcher.getAvailable(), 0.75);
    EXPECT_DOUBLE_EQ(dispatcher.dynInitializeA(0.0, 0.125), 0.125);
    EXPECT_DOUBLE_EQ(large.getReserveTarget(), 0.125);
    EXPECT_DOUBLE_EQ(dispatcher.updateP(5.0, 1.0), 0.125);
    EXPECT_DOUBLE_EQ(dispatcher.updateP(6.0, 1.0), 0.75);
    EXPECT_DOUBLE_EQ(small.getReserveTarget(), 0.25);
    EXPECT_DOUBLE_EQ(dispatcher.getAvailable(), 0.0);
    EXPECT_DOUBLE_EQ(dispatcher.testP(12.0, -0.125), 0.625);
    EXPECT_DOUBLE_EQ(dispatcher.getOutput(), 0.75);
    EXPECT_DOUBLE_EQ(dispatcher.updateP(12.0, -0.125), 0.625);
    EXPECT_DOUBLE_EQ(dispatcher.updateP(18.0, -0.5625), 0.0);
    EXPECT_DOUBLE_EQ(large.getReserveTarget(), 0.0);
    EXPECT_DOUBLE_EQ(small.getReserveTarget(), 0.0);
    EXPECT_DOUBLE_EQ(dispatcher.updateP(24.0, 0.25), 0.0);
    EXPECT_DOUBLE_EQ(dispatcher.updateP(24.0, 0.375), 0.375);
}

TEST(ReserveDispatcherTests, MovingSchedulersTransfersTheirCapacityAndActiveDispatch)
{
    SchedulerRamp scheduler;
    scheduler.set("reserve", 0.5);
    scheduler.setReserveTarget(0.125);
    ReserveDispatcher original;
    ReserveDispatcher receiver;
    original.add(&scheduler);
    receiver.moveSchedulers(nullptr);
    receiver.moveSchedulers(&receiver);
    receiver.moveSchedulers(&original);
    EXPECT_DOUBLE_EQ(original.getOutput(), 0.0);
    EXPECT_DOUBLE_EQ(original.getAvailable(), 0.0);
    EXPECT_DOUBLE_EQ(receiver.getOutput(), 0.125);
    EXPECT_DOUBLE_EQ(receiver.getAvailable(), 0.375);

    receiver.remove(static_cast<CoreObject*>(&scheduler));
    EXPECT_DOUBLE_EQ(receiver.getOutput(), 0.0);
    EXPECT_DOUBLE_EQ(receiver.getAvailable(), 0.0);
    EXPECT_DOUBLE_EQ(scheduler.getReserveTarget(), 0.125);
}

TEST(SourceUnitTests, WaveformTimingAndPhaseUseExplicitUnits)
{
    PulseSource pulse;
    pulse.set("period", 500.0, units::ms);
    EXPECT_NEAR(pulse.get("period", units::s), 0.5, 1e-6);
    pulse.set("frequency", 120.0, units::one / units::minute);
    EXPECT_NEAR(pulse.get("period", units::s), 0.5, 1e-6);

    struct SineProbe: SineSource {
        using SineSource::frequency;
    } sine;
    sine.set("frequency", 120.0, units::one / units::minute);
    EXPECT_NEAR(sine.frequency, 2.0, 1e-6);
    sine.set("period", 250.0, units::ms);
    EXPECT_NEAR(sine.frequency, 4.0, 1e-6);
    sine.set("phase", 90.0, units::deg);
    sine.set("dfdt", 60.0, units::Hz / units::minute);
    EXPECT_NEAR(sine.get("phase", units::rad), kPI / 2.0, 1e-6);
    EXPECT_NEAR(sine.get("dfdt", units::Hz / units::s), 1.0, 1e-6);
}

TEST_F(SourceTests, SourceTest1)
{
    auto* src1 = new Source("gs", 45.0);

    EXPECT_NEAR(src1->getOutput(), 45.0, 0.001);
    src1->set("value", 22.0);
    EXPECT_NEAR(src1->getOutput(), 22.0, 0.001);
    delete src1;

    src1 = new RampSource("rs", 1.0);

    EXPECT_NEAR(src1->getOutput(), 1.0, 0.001);
    src1->set("rate", 0.5);
    src1->dynInitializeA(0.0, 0);
    src1->timestep(3.0, noInputs, cLocalSolverMode);
    double rval = src1->getOutput();
    EXPECT_NEAR(rval, 2.5, 0.001);
    src1->set("rate", -0.75);
    src1->timestep(5.0, noInputs, cLocalSolverMode);
    rval = src1->getOutput();
    EXPECT_NEAR(rval, 1.0, 0.001);
    delete src1;

    src1 = new PulseSource("ps", 1.0);

    EXPECT_NEAR(src1->getOutput(), 1.0, 0.001);
    src1->set("type", "square");
    src1->set("period", 2);
    src1->set("a", 1.0);
    src1->dynInitializeA(0.0, 0);
    src1->timestep(2.5, noInputs, cLocalSolverMode);
    rval = src1->getOutput();
    EXPECT_NEAR(rval, 2.0, 0.001);
    src1->set("period", 1);
    src1->timestep(2.75, noInputs, cLocalSolverMode);
    rval = src1->getOutput();
    EXPECT_NEAR(rval, 1.0, 0.001);
    delete src1;
}

TEST_F(SourceTests, SineSourceTest)
{
    auto src1 = new SineSource("ss", 0.0);
    src1->set("freq", 1.0);
    src1->set("amp", 1.0);
    auto src2 = new SineSource("ss", 0.0);
    src2->set("freq", 1.0);
    src2->set("amp", 1.0);
    src1->pFlowInitializeA(0.0, 0);
    src2->pFlowInitializeA(0.0, 0);
    src1->dynInitializeA(0.0, 0);
    src2->dynInitializeA(0.0, 0);
    for (int sample = 1; sample <= 24; ++sample) {
        const double time = 0.2 * sample;
        src1->updateOutput(time);
        EXPECT_NEAR(std::abs(src1->getOutput() - src2->computeOutput(time)), 0.0, 1e-7);
        EXPECT_NEAR(std::abs(src1->getOutput() - sin(2.0 * griddyn::kPI * time)), 0.0, 1e-7);
    }
    delete src1;
    delete src2;
}

TEST_F(SourceTests, DescriptionPreservesSourceAliasesAndFileFlags)
{
    RampSource ramp;
    ASSERT_TRUE(ramp.getModelDescription().describesExactType(ramp));
    ramp.set("purpose", "pset");
    ramp.set("dodt", 0.5);
    EXPECT_EQ(ramp.getString("purpose"), "pset");
    EXPECT_DOUBLE_EQ(ramp.get("rate"), 0.5);

    FileSource file;
    ASSERT_TRUE(file.getModelDescription().describesExactType(file));
    file.set("filename", GRIDDYN_TEST_DIRECTORY "/load_tests/FileLoadInfo.bin");
    file.updateA(timeZero);
    EXPECT_DOUBLE_EQ(file.computeOutput(timeZero), 0.5);
    file.set("relative", 1.0);
    EXPECT_FALSE(file.getFlag("absolute"));
    file.set("step", 1.0);
    EXPECT_DOUBLE_EQ(file.get("step"), 1.0);
    file.setFlag("interpolate", true);
    EXPECT_FALSE(file.getFlag("step"));
}
