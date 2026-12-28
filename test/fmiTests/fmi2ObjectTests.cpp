/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// Behavioral tests for the FMI 2 object wrappers. The FMI entry points are replaced with
// std::function mocks so the wrappers can be exercised without a compiled FMU.

#include "fmi/fmi_import/fmiImport.h"
#include "fmi/fmi_import/fmiInfo.h"
#include "fmi/fmi_import/fmiObjects.h"
#include "temporaryFmuDirectory.h"
#include <algorithm>
#include <cstdint>
#include <gtest/gtest.h>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

/// Fixture that owns a model description on disk and mock FMI function tables for it.
class Fmi2ObjectTest: public ::testing::Test {
  protected:
    void SetUp() override
    {
        common = std::make_shared<FmiCommonFunctions>();
        me = std::make_shared<FmiModelExchangeFunctions>();
        cs = std::make_shared<FmiCoSimFunctions>();
        realStore.assign(8, 0.0);
        integerStore.assign(8, 0);
        loadDescription(fmi_test::ModelDescriptionOptions{});
    }

    /// Write a model description with the given options and parse it.
    void loadDescription(const fmi_test::ModelDescriptionOptions& options)
    {
        dir.writeText("modelDescription.xml", fmi_test::modelDescriptionXml(options));
        info = std::make_shared<FmiInfo>((dir.path() / "modelDescription.xml").string());
        installMocks();
    }

    /// Install mocks that log their calls, return fmi2OK, and echo values from simple stores.
    void installMocks()
    {
        common->fmi2FreeInstance = [](fmi2Component) {};
        common->fmi2EnterInitializationMode = [this](fmi2Component) {
            calls.emplace_back("fmi2EnterInitializationMode");
            return fmi2OK;
        };
        common->fmi2ExitInitializationMode = [this](fmi2Component) {
            calls.emplace_back("fmi2ExitInitializationMode");
            return fmi2OK;
        };
        common->fmi2Terminate = [this](fmi2Component) {
            calls.emplace_back("fmi2Terminate");
            return fmi2OK;
        };
        common->fmi2SetupExperiment =
            [this](fmi2Component, fmi2Boolean, fmi2Real, fmi2Real, fmi2Boolean, fmi2Real) {
                calls.emplace_back("fmi2SetupExperiment");
                return fmi2OK;
            };
        common->fmi2GetReal = [this](fmi2Component,
                                     const fmi2ValueReference valueRefs[],
                                     size_t nvr,
                                     fmi2Real values[]) {
            for (size_t i = 0; i < nvr; ++i) {
                values[i] = realStore[valueRefs[i]];
            }
            return getStatus;
        };
        common->fmi2SetReal = [this](fmi2Component,
                                     const fmi2ValueReference valueRefs[],
                                     size_t nvr,
                                     const fmi2Real values[]) {
            for (size_t i = 0; i < nvr; ++i) {
                realWrites.emplace_back(valueRefs[i], values[i]);
            }
            return fmi2OK;
        };
        common->fmi2GetInteger = [this](fmi2Component,
                                        const fmi2ValueReference valueRefs[],
                                        size_t nvr,
                                        fmi2Integer values[]) {
            for (size_t i = 0; i < nvr; ++i) {
                values[i] = integerStore[valueRefs[i]];
            }
            return fmi2OK;
        };
        common->fmi2SetInteger = [this](fmi2Component,
                                        const fmi2ValueReference valueRefs[],
                                        size_t nvr,
                                        const fmi2Integer values[]) {
            for (size_t i = 0; i < nvr; ++i) {
                integerWrites.emplace_back(valueRefs[i], values[i]);
            }
            return fmi2OK;
        };
        common->fmi2SetBoolean = [this](fmi2Component,
                                        const fmi2ValueReference valueRefs[],
                                        size_t nvr,
                                        const fmi2Boolean values[]) {
            for (size_t i = 0; i < nvr; ++i) {
                booleanWrites.emplace_back(valueRefs[i], values[i]);
            }
            return fmi2OK;
        };
        common->fmi2GetFMUstate = [this](fmi2Component, fmi2FMUstate* state) {
            calls.emplace_back("fmi2GetFMUstate");
            *state = &stateToken;
            return fmi2OK;
        };
        common->fmi2SetFMUstate = [this](fmi2Component, fmi2FMUstate state) {
            calls.emplace_back("fmi2SetFMUstate");
            restoredState = state;
            return fmi2OK;
        };
        common->fmi2FreeFMUstate = [this](fmi2Component, fmi2FMUstate* state) {
            calls.emplace_back("fmi2FreeFMUstate");
            *state = nullptr;
            return fmi2OK;
        };

        me->fmi2EnterEventMode = [this](fmi2Component) {
            calls.emplace_back("fmi2EnterEventMode");
            return fmi2OK;
        };
        me->fmi2NewDiscreteStates = [this](fmi2Component, fmi2EventInfo* info) {
            calls.emplace_back("fmi2NewDiscreteStates");
            *info = fmi2EventInfo{};
            info->newDiscreteStatesNeeded = discreteStatesNeededCount > 0 ? fmi2True : fmi2False;
            if (discreteStatesNeededCount > 0) {
                --discreteStatesNeededCount;
            }
            return fmi2OK;
        };
        me->fmi2EnterContinuousTimeMode = [this](fmi2Component) {
            calls.emplace_back("fmi2EnterContinuousTimeMode");
            return fmi2OK;
        };

        cs->fmi2SetRealInputDerivatives = [this](fmi2Component,
                                                 const fmi2ValueReference valueRefs[],
                                                 size_t nvr,
                                                 const fmi2Integer order[],
                                                 const fmi2Real value[]) {
            for (size_t i = 0; i < nvr; ++i) {
                inputDerivatives.push_back(
                    {.vr = valueRefs[i], .order = order[i], .value = value[i]});
            }
            return fmi2OK;
        };
        cs->fmi2GetRealOutputDerivatives = [this](fmi2Component,
                                                  const fmi2ValueReference valueRefs[],
                                                  size_t nvr,
                                                  const fmi2Integer order[],
                                                  fmi2Real value[]) {
            for (size_t i = 0; i < nvr; ++i) {
                value[i] = 4.0 * order[i];
                outputDerivativeRequests.emplace_back(valueRefs[i], order[i]);
            }
            return fmi2OK;
        };
        cs->fmi2DoStep = [this](fmi2Component, fmi2Real, fmi2Real, fmi2Boolean) {
            calls.emplace_back("fmi2DoStep");
            return doStepStatus;
        };
        cs->fmi2CancelStep = [this](fmi2Component) {
            calls.emplace_back("fmi2CancelStep");
            return fmi2OK;
        };
        cs->fmi2GetStatus = [this](fmi2Component, fmi2StatusKind, fmi2Status* status) {
            *status = asyncStatus;
            return fmi2OK;
        };
        cs->fmi2GetStringStatus = [](fmi2Component, fmi2StatusKind, fmi2String* value) {
            static const std::string running{"running"};
            *value = running.c_str();
            return fmi2OK;
        };
    }

    fmi_test::TemporaryDirectory dir;
    std::shared_ptr<const FmiInfo> info;
    std::shared_ptr<FmiCommonFunctions> common;
    std::shared_ptr<FmiModelExchangeFunctions> me;
    std::shared_ptr<FmiCoSimFunctions> cs;

    int sentinel{0};  //!< Stands in for the component handle; the mocks never dereference it.
    int otherSentinel{0};  //!< A second component handle for ownership checks.
    fmi2Status getStatus{fmi2OK};  //!< Status returned by the real getter.
    fmi2Status doStepStatus{fmi2OK};  //!< Status returned by fmi2DoStep.
    fmi2Status asyncStatus{fmi2OK};  //!< Value reported through fmi2GetStatus.
    int discreteStatesNeededCount{0};  //!< Number of discrete updates that report more work.
    int stateToken{0};  //!< Opaque FMU state handle returned by the mock.
    fmi2FMUstate restoredState{nullptr};  //!< Last state passed to fmi2SetFMUstate.
    std::vector<std::string> calls;  //!< Ordered log of mocked entry point calls.
    std::vector<std::pair<fmi2ValueReference, fmi2Real>> realWrites;
    std::vector<std::pair<fmi2ValueReference, fmi2Integer>> integerWrites;
    std::vector<std::pair<fmi2ValueReference, fmi2Boolean>> booleanWrites;
    std::vector<fmi2Real> realStore;  //!< Values returned by real getters, indexed by reference.
    std::vector<fmi2Integer> integerStore;  //!< Values returned by integer getters.
    struct InputDerivative {
        fmi2ValueReference vr;
        fmi2Integer order;
        fmi2Real value;
    };
    std::vector<InputDerivative> inputDerivatives;
    std::vector<std::pair<fmi2ValueReference, fmi2Integer>> outputDerivativeRequests;
};

}  // namespace

TEST_F(Fmi2ObjectTest, IntegerSetUsesIntegerSetter)
{
    Fmi2Object object(&sentinel, info, common);
    object.set("n", 7);
    ASSERT_EQ(integerWrites.size(), 1U);
    EXPECT_EQ(integerWrites[0].first, 4U);
    EXPECT_EQ(integerWrites[0].second, 7);
}

TEST_F(Fmi2ObjectTest, IntegerSetChecksRangeBeforeCallingFmi2)
{
    Fmi2Object object(&sentinel, info, common);
    EXPECT_THROW(object.set("n", std::int64_t{1} << 40), std::out_of_range);
    EXPECT_TRUE(integerWrites.empty());
}

TEST_F(Fmi2ObjectTest, BooleanSetChecksTypeBeforeCallingFmi2)
{
    Fmi2Object object(&sentinel, info, common);
    EXPECT_THROW(object.set("flag", 0.5), std::out_of_range);
    EXPECT_TRUE(booleanWrites.empty());
    object.set("flag", 1);
    ASSERT_EQ(booleanWrites.size(), 1U);
    EXPECT_EQ(booleanWrites[0].first, 5U);
    EXPECT_EQ(booleanWrites[0].second, fmi2True);
}

TEST_F(Fmi2ObjectTest, RealSetUsesRealSetter)
{
    Fmi2Object object(&sentinel, info, common);
    object.set("u", 2.5);
    ASSERT_EQ(realWrites.size(), 1U);
    EXPECT_EQ(realWrites[0].first, 2U);
    EXPECT_DOUBLE_EQ(realWrites[0].second, 2.5);
}

TEST_F(Fmi2ObjectTest, StringSetRejectsNullAndNonNumericValues)
{
    Fmi2Object object(&sentinel, info, common);
    EXPECT_THROW(object.set("u", static_cast<const char*>(nullptr)), std::invalid_argument);
    EXPECT_THROW(object.set("u", "abc"), std::invalid_argument);
    object.set("u", "2.5");
    ASSERT_EQ(realWrites.size(), 1U);
    EXPECT_DOUBLE_EQ(realWrites[0].second, 2.5);
}

TEST_F(Fmi2ObjectTest, ScalarGetReturnsValueWhenStatusIsOk)
{
    Fmi2Object object(&sentinel, info, common);
    realStore[3] = 2.5;
    integerStore[4] = 3;
    EXPECT_DOUBLE_EQ(object.get<double>("y"), 2.5);
    EXPECT_EQ(object.get<int>("n"), 3);
}

TEST_F(Fmi2ObjectTest, ScalarGetChecksStatusBeforeConverting)
{
    Fmi2Object object(&sentinel, info, common);
    getStatus = fmi2Error;
    EXPECT_THROW(object.get<double>("y"), FmiErrorException);
}

TEST_F(Fmi2ObjectTest, ScalarGetRejectsPendingStatus)
{
    Fmi2Object object(&sentinel, info, common);
    getStatus = fmi2Pending;
    EXPECT_THROW(object.get<double>("y"), FmiErrorException);
}

TEST_F(Fmi2ObjectTest, CoSimDerivativeCallsUseSelectedReferences)
{
    Fmi2CoSimObject object(&sentinel, info, common, cs);
    object.setInputVariables(std::vector<std::string>{"u"});
    object.setOutputVariables(std::vector<std::string>{"y"});
    const fmi2Real derivative[] = {0.5};
    object.setInputDerivatives(2, derivative);
    ASSERT_EQ(inputDerivatives.size(), 1U);
    EXPECT_EQ(inputDerivatives[0].vr, 2U);
    EXPECT_EQ(inputDerivatives[0].order, 2);
    EXPECT_DOUBLE_EQ(inputDerivatives[0].value, 0.5);

    fmi2Real output[] = {0.0};
    object.getOutputDerivatives(1, output);
    ASSERT_EQ(outputDerivativeRequests.size(), 1U);
    EXPECT_EQ(outputDerivativeRequests[0].first, 3U);
    EXPECT_EQ(outputDerivativeRequests[0].second, 1);
    EXPECT_DOUBLE_EQ(output[0], 4.0);
}

TEST_F(Fmi2ObjectTest, CoSimDerivativeOrderMustBePositive)
{
    Fmi2CoSimObject object(&sentinel, info, common, cs);
    object.setInputVariables(std::vector<std::string>{"u"});
    const fmi2Real derivative[] = {0.5};
    EXPECT_THROW(object.setInputDerivatives(0, derivative), std::invalid_argument);
    EXPECT_TRUE(inputDerivatives.empty());
}

TEST_F(Fmi2ObjectTest, CoSimStepIsPendingUntilStatusReportsCompletion)
{
    Fmi2CoSimObject object(&sentinel, info, common, cs);
    doStepStatus = fmi2Pending;
    object.doStep(0.0, 0.1, fmi2False);
    EXPECT_THROW(object.doStep(0.1, 0.1, fmi2False), std::runtime_error);
    EXPECT_EQ(object.getStatus(), "running");

    asyncStatus = fmi2Pending;
    EXPECT_TRUE(object.isPending());
    asyncStatus = fmi2OK;
    EXPECT_FALSE(object.isPending());
    EXPECT_EQ(object.getStatus(), "");

    doStepStatus = fmi2OK;
    EXPECT_NO_THROW(object.doStep(0.1, 0.1, fmi2False));
}

TEST_F(Fmi2ObjectTest, CoSimPendingStatusRequiresGetStatusEntryPoint)
{
    Fmi2CoSimObject object(&sentinel, info, common, cs);
    doStepStatus = fmi2Pending;
    object.doStep(0.0, 0.1, fmi2False);
    cs->fmi2GetStatus = nullptr;
    EXPECT_THROW(object.isPending(), std::runtime_error);
}

TEST_F(Fmi2ObjectTest, CoSimCancelRequiresPendingStep)
{
    Fmi2CoSimObject object(&sentinel, info, common, cs);
    EXPECT_THROW(object.cancelStep(), std::runtime_error);
    doStepStatus = fmi2Pending;
    object.doStep(0.0, 0.1, fmi2False);
    EXPECT_NO_THROW(object.cancelStep());
    EXPECT_FALSE(object.isPending());
}

TEST_F(Fmi2ObjectTest, SaveAndRestoreRoundTripsThroughTheFmuState)
{
    common->canGetAndSetState = true;
    Fmi2Object object(&sentinel, info, common);
    {
        Fmi2SavedState saved = object.saveState();
        ASSERT_TRUE(static_cast<bool>(saved));
        object.restoreState(saved);
        EXPECT_EQ(restoredState, static_cast<fmi2FMUstate>(&stateToken));
    }
    // Releasing the saved state frees the FMU-side state through the owning instance.
    EXPECT_EQ(std::count(calls.begin(), calls.end(), std::string("fmi2FreeFMUstate")), 1);
}

TEST_F(Fmi2ObjectTest, SaveStateRejectsUnadvertisedStateSupport)
{
    ASSERT_FALSE(common->canGetAndSetState);
    Fmi2Object object(&sentinel, info, common);
    EXPECT_THROW(object.saveState(), std::runtime_error);
}

TEST_F(Fmi2ObjectTest, RestoreRejectsEmptyAndForeignStates)
{
    common->canGetAndSetState = true;
    Fmi2Object object(&sentinel, info, common);
    Fmi2Object other(&otherSentinel, info, common);
    EXPECT_THROW(object.restoreState(Fmi2SavedState{}), std::invalid_argument);

    Fmi2SavedState saved = object.saveState();
    ASSERT_TRUE(static_cast<bool>(saved));
    EXPECT_THROW(other.restoreState(saved), std::invalid_argument);
}

TEST_F(Fmi2ObjectTest, ModelExchangeInitializationRunsEventIterationBeforeContinuousTime)
{
    Fmi2ModelExchangeObject object(&sentinel, info, common, me);
    object.setMode(FmuMode::INITIALIZATION_MODE);
    object.setMode(FmuMode::CONTINUOUS_TIME_MODE);
    EXPECT_EQ(object.getCurrentMode(), FmuMode::CONTINUOUS_TIME_MODE);
    const std::vector<std::string> expected{"fmi2EnterInitializationMode",
                                            "fmi2ExitInitializationMode",
                                            "fmi2NewDiscreteStates",
                                            "fmi2EnterContinuousTimeMode"};
    EXPECT_EQ(calls, expected);
}

TEST_F(Fmi2ObjectTest, ModelExchangeEventIterationRepeatsUntilDiscreteStatesSettle)
{
    discreteStatesNeededCount = 2;
    Fmi2ModelExchangeObject object(&sentinel, info, common, me);
    object.setMode(FmuMode::INITIALIZATION_MODE);
    object.setMode(FmuMode::CONTINUOUS_TIME_MODE);
    EXPECT_EQ(std::count(calls.begin(), calls.end(), std::string("fmi2NewDiscreteStates")), 3);
}

TEST_F(Fmi2ObjectTest, ModelExchangeNonConvergingEventIterationFails)
{
    discreteStatesNeededCount = 1 << 20;
    Fmi2ModelExchangeObject object(&sentinel, info, common, me);
    object.setMode(FmuMode::INITIALIZATION_MODE);
    EXPECT_THROW(object.setMode(FmuMode::CONTINUOUS_TIME_MODE), FmiErrorException);
    EXPECT_EQ(std::count(calls.begin(), calls.end(), std::string("fmi2NewDiscreteStates")), 1000);
}

TEST_F(Fmi2ObjectTest, ModelExchangeReentersEventModeFromContinuousTime)
{
    Fmi2ModelExchangeObject object(&sentinel, info, common, me);
    object.setMode(FmuMode::INITIALIZATION_MODE);
    object.setMode(FmuMode::CONTINUOUS_TIME_MODE);
    object.setMode(FmuMode::EVENT_MODE);
    EXPECT_EQ(object.getCurrentMode(), FmuMode::EVENT_MODE);
    EXPECT_EQ(calls.back(), "fmi2EnterEventMode");
}
