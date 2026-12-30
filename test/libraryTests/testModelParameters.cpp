/*
 * Copyright (c) 2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include <algorithm>
#include <array>
#include <bitset>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace griddyn {
namespace {
    // Match the public CoreObject::set/get defaults in these test models.
    // NOLINTBEGIN(google-default-arguments)
    class ParameterModel: public CoreObject {
      public:
        struct Settings {
            double delay = 0.5;
            int selector = 0;
            std::array<double, 2> coefficients{0.25, 0.75};
        };
        Settings mSettings;
        enum class Mode : std::uint8_t { FIRST, SECOND };
        double mGain = 1.0;
        double mDelay = 0.5;
        double mUnchecked = 0.0;
        double mHooked = 1.0;
        int mHookCalls = 0;
        int mCount = 2;
        float mCoefficient = 1.0F;
        Mode mMode = Mode::FIRST;
        CoreTime mDeadline = timeOneSecond;
        std::uint64_t mTicket = std::numeric_limits<std::uint64_t>::max();
        bool mSwitch = false;
        std::string mLabel = "original";
        CoreTime mRememberedTime = timeZero;
        std::vector<double> mSamples{1.0, 2.0};
        std::bitset<64> mFlags;
        std::bitset<64> mOptions;

        [[nodiscard]] bool objectDependentValidator(double value) const { return value > mGain; }

        void setHooked(double value)
        {
            if (value > 10.0) {
                throw InvalidParameterValue("hooked maximum is 10");
            }
            ++mHookCalls;
            mHooked = value;
        }

        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            static const auto description = ModelDescription::define<ParameterModel>(
                "ParameterModel",
                &CoreObject::getModelDescription(),
                {parameter({"nested_delay", "nested_t"},
                           &ParameterModel::mSettings,
                           &Settings::delay,
                           units::second,
                           "Structured delay",
                           parameterValidators::positive),
                 parameter({"nested_selector"},
                           &ParameterModel::mSettings,
                           &Settings::selector,
                           units::one,
                           "Structured selector",
                           parameterValidators::binary),
                 parameter({"nested_coefficient"},
                           &ParameterModel::mSettings,
                           &Settings::coefficients,
                           1,
                           units::one,
                           "Structured coefficient",
                           parameterValidators::unitInterval),
                 parameter({"gain", "k"}, &ParameterModel::mGain, units::one, "Gain"),
                 parameter({"delay"},
                           &ParameterModel::mDelay,
                           units::second,
                           "Delay",
                           [](double value) { return value >= 0.0 && value <= 2.0; }),
                 parameter({"unchecked"},
                           &ParameterModel::mUnchecked,
                           units::one,
                           "Unbounded finite value"),
                 parameter(
                     {"hooked"}, &ParameterModel::mHooked, units::one, "Class-managed setter"),
                 parameter({"count"}, &ParameterModel::mCount, units::one, "Integer setting"),
                 parameter(
                     {"coefficient"}, &ParameterModel::mCoefficient, units::one, "Float setting"),
                 parameter({"mode"},
                           &ParameterModel::mMode,
                           units::one,
                           "Enumeration",
                           [](Mode value) {
                               return value == Mode::FIRST || value == Mode::SECOND;
                           }),
                 parameter(
                     {"deadline"}, &ParameterModel::mDeadline, units::second, "Clock setting"),
                 parameter(
                     {"ticket"}, &ParameterModel::mTicket, units::one, "Exact unsigned setting"),
                 flag({"switch"}, &ParameterModel::mSwitch, "Boolean setting"),
                 parameter({"label"}, &ParameterModel::mLabel, units::defunit, "Text setting"),
                 localState("remembered_time",
                            &ParameterModel::mRememberedTime,
                            "Exact clock",
                            units::second),
                 localState("samples", &ParameterModel::mSamples, "Retained sample history"),
                 localState("flags", &ParameterModel::mFlags, "Retained history bits"),
                 flag({"packed"}, &ParameterModel::mOptions, 5, "Packed Boolean option"),
                 state("solver_quantity", units::V, "Externally managed solver variable")});
            return description;
        }

        void set(std::string_view fieldName,
                 double value,
                 units::unit unitType = units::defunit) override
        {
            if (fieldName == "hooked") {
                const auto converted = units::convert(value, unitType, units::one);
                if (!std::isfinite(converted)) {
                    throw InvalidParameterValue(fieldName);
                }
                setHooked(converted);
                return;
            }
            if (!isSetHandled(ParameterModel::getModelDescription().trySetLocal(
                    *this, fieldName, value, unitType))) {
                CoreObject::set(fieldName, value, unitType);
            }
        }
        void set(std::string_view fieldName, std::string_view value) override
        {
            if (!isSetHandled(
                    ParameterModel::getModelDescription().trySetLocal(*this, fieldName, value))) {
                CoreObject::set(fieldName, value);
            }
        }
        [[nodiscard]] double get(std::string_view fieldName,
                                 units::unit unitType = units::defunit) const override
        {
            if (fieldName == "hooked") {
                return units::convert(mHooked, units::one, unitType);
            }
            const auto value =
                ParameterModel::getModelDescription().tryGetLocal(*this, fieldName, unitType);
            return value ? *value : CoreObject::get(fieldName, unitType);
        }
        void setFlag(std::string_view flagName, bool value) override
        {
            if (!ParameterModel::getModelDescription().trySetFlagLocal(*this, flagName, value)) {
                CoreObject::setFlag(flagName, value);
            }
        }
        [[nodiscard]] bool getFlag(std::string_view flagName) const override
        {
            const auto value =
                ParameterModel::getModelDescription().tryGetFlagLocal(*this, flagName);
            return value ? *value : CoreObject::getFlag(flagName);
        }
        [[nodiscard]] double calculated() const { return (mGain * mCount) + mSamples.back(); }
        [[nodiscard]] std::string getString(std::string_view fieldName) const override
        {
            const auto value =
                ParameterModel::getModelDescription().tryGetStringLocal(*this, fieldName);
            return value ? *value : CoreObject::getString(fieldName);
        }
    };

    class DerivedParameterModel: public ParameterModel {
      public:
        using ParameterModel::set;
        double mOwnGain = 5.0;
        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            static const auto description = ModelDescription::define<DerivedParameterModel>(
                "DerivedParameterModel",
                &ParameterModel::getModelDescription(),
                {parameter({"gain"}, &DerivedParameterModel::mOwnGain, units::one, "Child gain")});
            return description;
        }
        void set(std::string_view fieldName,
                 double value,
                 units::unit unitType = units::defunit) override
        {
            if (!isSetHandled(DerivedParameterModel::getModelDescription().trySetLocal(
                    *this, fieldName, value, unitType))) {
                ParameterModel::set(fieldName, value, unitType);
            }
        }
        [[nodiscard]] double get(std::string_view fieldName,
                                 units::unit unitType = units::defunit) const override
        {
            const auto value = DerivedParameterModel::getModelDescription().tryGetLocal(*this,
                                                                                        fieldName,
                                                                                        unitType);
            return value ? *value : ParameterModel::get(fieldName, unitType);
        }
    };

    class UndescribedParameterModel: public ParameterModel {};

    class InverseFlagModel: public CoreObject {
      public:
        std::bitset<32> mBits;
        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            static const auto description = ModelDescription::define<InverseFlagModel>(
                "InverseFlagModel",
                &CoreObject::getModelDescription(),
                {flag({"direct"}, &InverseFlagModel::mBits, 2, "Direct bit"),
                 inverseFlag({"inverse", "opposite"}, &InverseFlagModel::mBits, 2, "Inverse bit"),
                 inverseFlag({"high_clear"}, &InverseFlagModel::mBits, 31, "High bit clear"),
                 localState("history", &InverseFlagModel::mBits, 5, "Retained bit")});
            return description;
        }
    };
    class ContextualGetterModel: public CoreObject {
      public:
        double mPower = 0.8;
        double mGain = 2.0;
        int mPowerWrites = 0;
        int mOperations = 0;
        std::string mParentText;
        int mTextWrites = 0;
        int mTextOperations = 0;
        using CoreObject::set;
        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            static const auto description = ModelDescription::define<ContextualGetterModel>(
                "ContextualGetterModel",
                &CoreObject::getModelDescription(),
                {parameter({"power"}, &ContextualGetterModel::mPower, units::puMW, "Power"),
                 parameter({"gain"}, &ContextualGetterModel::mGain, units::one, "Parent gain"),
                 command({"operation"}, units::one, "Parent operation"),
                 parameter({"parent_text", "label"},
                           &ContextualGetterModel::mParentText,
                           units::defunit,
                           "Parent-managed text"),
                 command({"text_operation", "overloaded"},
                         units::defunit,
                         "Parent text operation",
                         ModelFieldType::STRING)});
            return description;
        }
        void set(std::string_view fieldName, std::string_view value) override
        {
            if (fieldName == "parent_text") {
                mParentText = "parent:" + std::string(value);
                ++mTextWrites;
                return;
            }
            const auto result =
                ContextualGetterModel::getModelDescription().trySet(*this, fieldName, value);
            if (isSetHandled(result)) {
                return;
            }
            if (result == SetResult::COMMAND) {
                ++mTextOperations;
            } else {
                CoreObject::set(fieldName, value);
            }
        }
        void set(std::string_view fieldName,
                 double value,
                 units::unit unitType = units::defunit) override
        {
            if (fieldName == "power") {
                mPower = units::convert(value, unitType, units::puMW, 200.0);
                ++mPowerWrites;
                return;
            }
            const auto result = ContextualGetterModel::getModelDescription().trySet(*this,
                                                                                    fieldName,
                                                                                    value,
                                                                                    unitType);
            if (isSetHandled(result)) {
                return;
            }
            if (result == SetResult::COMMAND) {
                ++mOperations;
                (void)ContextualGetterModel::getModelDescription().trySetLocal(*this,
                                                                               "gain",
                                                                               value * 2.0);
            } else {
                CoreObject::set(fieldName, value, unitType);
            }
        }
        [[nodiscard]] double get(std::string_view fieldName,
                                 units::unit unitType = units::defunit) const override
        {
            if (fieldName == "power") {
                return units::convert(mPower, units::puMW, unitType, 200.0);
            }
            if (const auto value = ContextualGetterModel::getModelDescription().tryGet(*this,
                                                                                       fieldName,
                                                                                       unitType)) {
                return *value;
            }
            return CoreObject::get(fieldName, unitType);
        }
    };

    class GetterBoundaryModel: public ContextualGetterModel {
      public:
        int mBoundaryOperations = 0;
        int mBoundaryTextOperations = 0;
        using ContextualGetterModel::set;
        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            static const auto description = ModelDescription::define<GetterBoundaryModel>(
                "GetterBoundaryModel",
                &ContextualGetterModel::getModelDescription(),
                {command({"boundary_operation"}, units::one, "Boundary operation"),
                 command({"boundary_text"},
                         units::defunit,
                         "Boundary text operation",
                         ModelFieldType::STRING),
                 indexedCommand({"boundary_input"},
                                units::defunit,
                                "Boundary text input",
                                ModelFieldType::STRING)});
            return description;
        }
        void set(std::string_view fieldName, std::string_view value) override
        {
            const auto result =
                GetterBoundaryModel::getModelDescription().trySet(*this, fieldName, value);
            if (isSetHandled(result)) {
                return;
            }
            if (result == SetResult::COMMAND || result == SetResult::INDEXED_COMMAND) {
                ++mBoundaryTextOperations;
            } else {
                ContextualGetterModel::set(fieldName, value);
            }
        }
        void set(std::string_view fieldName,
                 double value,
                 units::unit unitType = units::defunit) override
        {
            const auto result = GetterBoundaryModel::getModelDescription().trySet(*this,
                                                                                  fieldName,
                                                                                  value,
                                                                                  unitType);
            if (isSetHandled(result)) {
                return;
            }
            if (result == SetResult::COMMAND) {
                ++mBoundaryOperations;
            } else {
                ContextualGetterModel::set(fieldName, value, unitType);
            }
        }
        [[nodiscard]] double get(std::string_view fieldName,
                                 units::unit unitType = units::defunit) const override
        {
            if (const auto value =
                    GetterBoundaryModel::getModelDescription().tryGet(*this, fieldName, unitType)) {
                return *value;
            }
            if (fieldName == "computed") {
                return 10.0 * mPower;
            }
            return ContextualGetterModel::get(fieldName, unitType);
        }
    };

    class DefaultGetterModel: public GetterBoundaryModel {
      public:
        double mDelay = 0.5;
        double mOwnGain = 3.0;
        bool mActive = true;
        double mHistory = 4.0;
        std::string mLabel;
        using GetterBoundaryModel::set;
        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            static const auto description = ModelDescription::define<DefaultGetterModel>(
                "DefaultGetterModel",
                &GetterBoundaryModel::getModelDescription(),
                {parameter({"delay", "t"},
                           &DefaultGetterModel::mDelay,
                           units::second,
                           "Delay",
                           parameterValidators::positive),
                 parameter({"gain", "k"},
                           &DefaultGetterModel::mOwnGain,
                           units::one,
                           "Child gain",
                           parameterValidators::positive),
                 flag({"active"}, &DefaultGetterModel::mActive, "Active"),
                 parameter({"label", "text"},
                           &DefaultGetterModel::mLabel,
                           units::defunit,
                           "Label",
                           [](const std::string& value) { return !value.empty(); }),
                 command({"child_operation"}, units::one, "Unhandled child operation"),
                 indexedCommand({"child_index"}, units::one, "Unhandled indexed child operation"),
                 command({"child_text"},
                         units::defunit,
                         "Unhandled child text operation",
                         ModelFieldType::STRING),
                 indexedCommand({"child_input"},
                                units::defunit,
                                "Unhandled child text input",
                                ModelFieldType::STRING),
                 command({"overloaded"}, units::one, "Numeric child operation"),
                 localState("history", &DefaultGetterModel::mHistory),
                 state("solver_x", units::one)});
            return description;
        }
    };
    class FlagHandlerModel: public CoreObject {
      public:
        bool mMode = false;
        bool mParentActive = true;
        int mChanges = 0;
        int mAlerts = 0;
        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            static const auto description = ModelDescription::define<FlagHandlerModel>(
                "FlagHandlerModel",
                &CoreObject::getModelDescription(),
                {flag({"mode", "tracked"}, &FlagHandlerModel::mMode, "Mode"),
                 flag({"active"}, &FlagHandlerModel::mParentActive, "Parent active"),
                 command(
                     {"inverse_mode"}, units::defunit, "Invert mode", ModelFieldType::BOOLEAN)});
            return description;
        }
        void setFlag(std::string_view flagName, bool value) override
        {
            if (flagName == "mode" || flagName == "tracked" || flagName == "inverse_mode") {
                const bool next = flagName == "inverse_mode" ? !value : value;
                mChanges += mMode != next ? 1 : 0;
                mMode = next;
            } else if (!FlagHandlerModel::getModelDescription().trySetFlag(*this,
                                                                           flagName,
                                                                           value)) {
                CoreObject::setFlag(flagName, value);
            }
        }
        [[nodiscard]] bool getFlag(std::string_view flagName) const override
        {
            if (flagName == "inverse_mode") {
                return !mMode;
            }
            if (const auto value =
                    FlagHandlerModel::getModelDescription().tryGetFlag(*this, flagName)) {
                return *value;
            }
            return CoreObject::getFlag(flagName);
        }
        void alert(CoreObject* /*object*/, int /*code*/) override { ++mAlerts; }
    };

    class DefaultFlagModel: public FlagHandlerModel {
      public:
        bool mActive = false;
        std::bitset<64> mBits;
        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            static const auto description = ModelDescription::define<DefaultFlagModel>(
                "DefaultFlagModel",
                &FlagHandlerModel::getModelDescription(),
                {flag({"active", "child_active"}, &DefaultFlagModel::mActive, "Child active"),
                 flag({"packed", "packed_alias"}, &DefaultFlagModel::mBits, 2, "Packed control"),
                 localState("history_bit", &DefaultFlagModel::mBits, 3, "History bit")});
            return description;
        }
    };
    // NOLINTEND(google-default-arguments)

    template<class Model>
    concept AcceptsObjectValidator = requires {
        parameter({"gain"},
                  &Model::mGain,
                  units::one,
                  "Invalid validator",
                  &Model::objectDependentValidator);
    };
    static_assert(!AcceptsObjectValidator<ParameterModel>);

    ModelFieldEntry&
        entry(ModelFieldSnapshot& snapshot, std::string_view declaringClass, std::string_view name)
    {
        const auto field = std::find_if(snapshot.mFields.begin(),
                                        snapshot.mFields.end(),
                                        [declaringClass, name](const auto& candidate) {
                                            return candidate.mDeclaringClass == declaringClass &&
                                                candidate.mName == name;
                                        });
        if (field == snapshot.mFields.end()) {
            throw std::runtime_error("missing test snapshot field");
        }
        return *field;
    }
}  // namespace

TEST(ModelParameterTests, SharesMetadataWithoutSharingMemberValues)
{
    ParameterModel first;
    ParameterModel second;
    const auto& description = first.getModelDescription();
    EXPECT_EQ(&description, &second.getModelDescription());
    const auto* gain = description.find("gain");
    ASSERT_NE(gain, nullptr);
    EXPECT_EQ(gain, description.find("k"));
    EXPECT_EQ(gain->description(), "Gain");
    EXPECT_EQ(gain->valueType(), ModelFieldType::REAL);
    EXPECT_EQ(gain->unitType(), units::one);
    first.set("gain", 3.0);
    EXPECT_DOUBLE_EQ(std::get<double>(gain->value(first)), 3.0);
    EXPECT_DOUBLE_EQ(std::get<double>(gain->value(second)), 1.0);
}

TEST(ModelParameterTests, ConvertsBeforeValidationAndConvertsGetResults)
{
    ParameterModel model;
    model.set("delay", 1500.0, units::ms);
    EXPECT_NEAR(model.get("delay"), 1.5, 1e-6);
    EXPECT_DOUBLE_EQ(model.get("delay", units::ms), 1500.0);
    model.set("k", 250.0, units::percent);
    EXPECT_NEAR(model.get("gain"), 2.5, 1e-6);
    EXPECT_DOUBLE_EQ(model.get("k", units::percent), 250.0);
    EXPECT_THROW(model.set("delay", 3000.0, units::ms), InvalidParameterValue);
    EXPECT_NEAR(model.get("delay"), 1.5, 1e-6);
}

TEST(ModelParameterTests, DistinguishesControlsSolverStateAndRetainedLocalMemory)
{
    ParameterModel model;
    const auto& description = model.getModelDescription();
    EXPECT_EQ(description.find("gain")->kind(), ModelFieldKind::PARAMETER);
    EXPECT_EQ(description.find("switch")->kind(), ModelFieldKind::FLAG);
    EXPECT_EQ(description.find("remembered_time")->kind(), ModelFieldKind::LOCAL_STATE);
    const auto* solverState = description.find("solver_quantity");
    ASSERT_NE(solverState, nullptr);
    EXPECT_EQ(solverState->kind(), ModelFieldKind::STATE);
    EXPECT_FALSE(solverState->editable());
    EXPECT_FALSE(solverState->readable());
    EXPECT_THROW((void)solverState->value(model), UnrecognizedParameter);
    EXPECT_FALSE(description.find("switch")->hasUnits());
    EXPECT_TRUE(description.find("gain")->hasUnits());
    EXPECT_EQ(std::find(description.numericNames().begin(),
                        description.numericNames().end(),
                        "switch"),
              description.numericNames().end());
    EXPECT_NE(std::find(description.flagNames().begin(), description.flagNames().end(), "switch"),
              description.flagNames().end());
    EXPECT_FALSE(description.trySetFlagLocal(model, "gain", true));
    EXPECT_FALSE(description.tryGetFlagLocal(model, "gain"));
    EXPECT_FALSE(isSetHandled(description.trySetLocal(model, "remembered_time", 2.0)));

    const auto saved = ModelFieldSnapshot::capture(model);
    EXPECT_EQ(std::find_if(saved.mFields.begin(),
                           saved.mFields.end(),
                           [](const auto& item) { return item.mName == "solver_quantity"; }),
              saved.mFields.end());
}

TEST(ModelParameterTests, CapturesOnlyTheDeclaredPackedFlagAndPreservesUnrelatedBits)
{
    ParameterModel model;
    model.setFlag("packed", true);
    EXPECT_TRUE(model.getFlag("packed"));
    const auto saved = ModelFieldSnapshot::capture(model, FieldSnapshotLevel::STATE);
    model.setFlag("packed", false);
    model.mOptions.set(63);
    saved.restore(model);
    EXPECT_TRUE(model.getFlag("packed"));
    EXPECT_TRUE(model.mOptions[63]);
    EXPECT_THROW(flag({"invalid"}, &ParameterModel::mOptions, 64, "Invalid bit"),
                 std::invalid_argument);
}

TEST(ModelParameterTests, RecomputesDerivedValuesFromRestoredParametersFlagsAndHistory)
{
    ParameterModel model;
    model.setFlag("switch", true);
    const auto original = model.calculated();
    const auto saved = ModelFieldSnapshot::capture(model);
    model.set("gain", 4.0);
    model.set("count", 5.0);
    model.mSamples = {8.0, 9.0};
    model.setFlag("switch", false);
    EXPECT_NE(model.calculated(), original);
    EXPECT_EQ(model.getModelDescription().find("calculated"), nullptr);
    saved.restore(model);
    EXPECT_DOUBLE_EQ(model.calculated(), original);
    EXPECT_TRUE(model.getFlag("switch"));
}

TEST(ModelParameterTests, DescribesCoreStatusAsFlagsAndSchedulingAsParametersOrLocalMemory)
{
    CoreObject object;
    const auto& description = object.getModelDescription();
    EXPECT_EQ(description.find("enabled")->kind(), ModelFieldKind::FLAG);
    EXPECT_TRUE(description.find("enabled")->editable());
    EXPECT_EQ(description.find("period")->kind(), ModelFieldKind::PARAMETER);
    EXPECT_EQ(description.find("prevTime")->kind(), ModelFieldKind::LOCAL_STATE);
    EXPECT_EQ(description.find("nextUpdateTime")->kind(), ModelFieldKind::LOCAL_STATE);
    EXPECT_FALSE(description.find("nextUpdateTime")->editable());
    EXPECT_EQ(description.find("extra_bool"), nullptr);
    EXPECT_EQ(description.find("extra_bool2"), nullptr);
    object.set("updatedelay", 250.0, units::ms);
    EXPECT_NEAR(object.get("updatedelay"), 0.25, 1e-6);
    EXPECT_EQ(description.find("updatedelay")->kind(), ModelFieldKind::PARAMETER);
    EXPECT_THROW(object.set("updatedelay", 1.0, units::MW), InvalidParameterValue);
}

TEST(ModelParameterTests, RejectsBadValuesAndUnitsBeforeAssignmentOrCustomSetter)
{
    ParameterModel model;
    for (const double invalid :
         {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(model.set("gain", invalid), InvalidParameterValue);
        EXPECT_THROW(model.set("hooked", invalid), InvalidParameterValue);
    }
    EXPECT_EQ(model.mHookCalls, 0);
    EXPECT_DOUBLE_EQ(model.get("gain"), 1.0);
    EXPECT_THROW(model.set("gain", 2.0, units::second), InvalidParameterValue);
    EXPECT_THROW((void)model.get("gain", units::MW), InvalidParameterValue);
    EXPECT_DOUBLE_EQ(model.get("gain"), 1.0);
    model.set("hooked", 200.0, units::percent);
    EXPECT_EQ(model.mHookCalls, 1);
    EXPECT_NEAR(model.mHooked, 2.0, 1e-6);
    for (const double invalid :
         {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(model.set("unchecked", invalid), InvalidParameterValue);
        EXPECT_THROW(model.set("coefficient", invalid), InvalidParameterValue);
    }
    EXPECT_DOUBLE_EQ(model.get("unchecked"), 0.0);
}

TEST(ModelParameterTests, AppliesNamedRangeValidatorsAfterUnitConversion)
{
    ParameterModel model;
    const auto description =
        ModelDescription::define<ParameterModel>("NamedValidators",
                                                 nullptr,
                                                 {parameter({"positive"},
                                                            &ParameterModel::mGain,
                                                            units::one,
                                                            "Strictly positive gain",
                                                            parameterValidators::positive),
                                                  parameter({"nonnegative"},
                                                            &ParameterModel::mDelay,
                                                            units::second,
                                                            "Nonnegative delay",
                                                            parameterValidators::nonnegative)});

    EXPECT_THROW((void)description.trySetLocal(model, "positive", 0.0), InvalidParameterValue);
    EXPECT_THROW((void)description.trySetLocal(model, "positive", -1.0), InvalidParameterValue);
    EXPECT_THROW((void)description.trySetLocal(model,
                                               "positive",
                                               std::numeric_limits<double>::infinity()),
                 InvalidParameterValue);
    EXPECT_DOUBLE_EQ(model.mGain, 1.0);
    EXPECT_TRUE(isSetHandled(description.trySetLocal(model, "positive", 50.0, units::percent)));
    EXPECT_NEAR(model.mGain, 0.5, 1e-7);

    EXPECT_THROW((void)description.trySetLocal(model, "nonnegative", -1.0, units::ms),
                 InvalidParameterValue);
    EXPECT_DOUBLE_EQ(model.mDelay, 0.5);
    EXPECT_TRUE(isSetHandled(description.trySetLocal(model, "nonnegative", 0.0, units::ms)));
    EXPECT_DOUBLE_EQ(model.mDelay, 0.0);
    EXPECT_THROW((void)description.trySetLocal(model,
                                               "nonnegative",
                                               std::numeric_limits<double>::infinity()),
                 InvalidParameterValue);
}

TEST(ModelParameterTests, PreservesBaseFallbackAndDifferentUnknownValueErrors)
{
    ParameterModel model;
    model.set("name", "renamed");
    EXPECT_EQ(model.getString("name"), "renamed");
    model.set("period", 250.0, units::ms);
    EXPECT_NEAR(model.get("period"), 0.25, 1e-6);
    EXPECT_THROW(model.set("missing", 1.0), UnrecognizedParameter);
    EXPECT_THROW(model.set("gain", "wrong type"), InvalidParameterValue);
    EXPECT_THROW(model.set("label", 1.0), InvalidParameterValue);
    EXPECT_EQ(model.get("missing"), kNullVal);
    EXPECT_FALSE(isSetHandled(model.getModelDescription().trySetLocal(model, "missing", 2.0)));
    EXPECT_FALSE(
        isSetHandled(model.getModelDescription().trySetLocal(model, "remembered_time", 2.0)));
    EXPECT_EQ(model.mRememberedTime, timeZero);
}

TEST(ModelParameterTests, ChecksNumericInputBeforeLookingUpAFieldExceptComments)
{
    ParameterModel model;
    const auto& description = model.getModelDescription();
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW((void)description.trySetLocal(model, "missing", nan), InvalidParameterValue);
    EXPECT_THROW((void)description.trySetLocal(model, "remembered_time", nan),
                 InvalidParameterValue);
    EXPECT_THROW((void)description.trySetLocal(model, "switch", nan), InvalidParameterValue);
    EXPECT_FALSE(model.mSwitch);
    EXPECT_TRUE(isSetHandled(description.trySetLocal(model, "", nan)));
    EXPECT_TRUE(isSetHandled(description.trySetLocal(model, "# ignored", nan)));
    EXPECT_TRUE(isSetHandled(description.trySetLocal(model, "", std::string_view{"ignored"})));
    EXPECT_TRUE(
        isSetHandled(description.trySetLocal(model, "# ignored", std::string_view{"ignored"})));
    EXPECT_NO_THROW(model.set("", nan));
    EXPECT_NO_THROW(model.set("# ignored", nan));
    EXPECT_NO_THROW(model.set("", "ignored"));
    EXPECT_NO_THROW(model.set("# ignored", "ignored"));
}

TEST(ModelParameterTests, HandlesIntegerBooleanAndStringStorageWithoutNarrowing)
{
    ParameterModel model;
    model.set("count", 12.0);
    EXPECT_EQ(model.mCount, 12);
    for (const double invalid :
         {12.5, std::ldexp(1.0, 31), std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(model.set("count", invalid), InvalidParameterValue);
    }
    EXPECT_EQ(model.mCount, 12);
    EXPECT_THROW(model.set("ticket", std::ldexp(1.0, 64)), InvalidParameterValue);
    EXPECT_THROW(model.set("ticket", -1.0), InvalidParameterValue);
    EXPECT_EQ(model.mTicket, std::numeric_limits<std::uint64_t>::max());
    model.setFlag("switch", true);
    EXPECT_TRUE(model.mSwitch);
    EXPECT_TRUE(model.getFlag("switch"));
    EXPECT_TRUE(isSetHandled(model.getModelDescription().trySetLocal(model, "switch", 0.2)));
    EXPECT_TRUE(model.mSwitch);
    EXPECT_DOUBLE_EQ(model.get("switch"), 1.0);
    model.set("switch", 0.0);
    EXPECT_FALSE(model.mSwitch);
    EXPECT_DOUBLE_EQ(model.get("switch"), 0.0);
    model.set("packed", -2.0);
    EXPECT_TRUE(model.getFlag("packed"));
    EXPECT_DOUBLE_EQ(model.get("packed"), 1.0);
    model.set("label", "updated");
    EXPECT_EQ(model.getString("label"), "updated");
    model.set("mode", 1.0);
    EXPECT_EQ(model.mMode, ParameterModel::Mode::SECOND);
    EXPECT_THROW(model.set("mode", 2.0), InvalidParameterValue);
    EXPECT_THROW(model.set("mode", 256.0), InvalidParameterValue);
    EXPECT_THROW(model.set("coefficient", 1e100), InvalidParameterValue);
    EXPECT_EQ(model.mCoefficient, 1.0F);
    model.set("deadline", 2.0);
    EXPECT_EQ(model.mDeadline, CoreTime(2.0));
    EXPECT_THROW(model.set("deadline", std::numeric_limits<double>::infinity()),
                 InvalidParameterValue);
}

TEST(ModelParameterTests, PreservesCustomSetterErrorDetails)
{
    ParameterModel model;
    try {
        model.set("hooked", 11.0);
        FAIL() << "custom setter should reject the value";
    }
    catch (const InvalidParameterValue& error) {
        EXPECT_NE(std::string(error.what()).find("maximum is 10"), std::string::npos);
    }
    EXPECT_DOUBLE_EQ(model.mHooked, 1.0);
    EXPECT_EQ(model.mHookCalls, 0);
}

TEST(ModelParameterTests, RunsSpecialClassHandlingBeforeDefaultMemberDispatch)
{
    ParameterModel model;
    const auto& description = model.getModelDescription();
    const auto* hooked = description.find("hooked");
    ASSERT_NE(hooked, nullptr);
    EXPECT_TRUE(hooked->editable());
    EXPECT_TRUE(hooked->readable());
    EXPECT_EQ(model.mHookCalls, 0);
    EXPECT_DOUBLE_EQ(model.mHooked, 1.0);

    model.set("hooked", 200.0, units::percent);
    EXPECT_EQ(model.mHookCalls, 1);
    EXPECT_NEAR(model.get("hooked"), 2.0, 1e-6);
    EXPECT_DOUBLE_EQ(std::get<double>(hooked->value(model)), model.mHooked);
}

TEST(ModelParameterTests, ResolvesChildOverridesAndParentAliasesThroughExistingSetGet)
{
    DerivedParameterModel model;
    model.set("gain", 4.0);
    model.set("k", 3.0);
    model.set("delay", 0.75);
    EXPECT_DOUBLE_EQ(model.get("gain"), 4.0);
    EXPECT_DOUBLE_EQ(model.get("k"), 3.0);
    EXPECT_DOUBLE_EQ(model.get("delay"), 0.75);
    EXPECT_EQ(model.getModelDescription().find("gain"),
              model.getModelDescription().findLocal("gain"));
    EXPECT_EQ(model.getModelDescription().find("k"),
              model.getModelDescription().parent()->findLocal("k"));
    const auto saved = ModelFieldSnapshot::capture(model);
    model.set("gain", 8.0);
    model.set("k", 9.0);
    saved.restore(model);
    EXPECT_DOUBLE_EQ(model.get("gain"), 4.0);
    EXPECT_DOUBLE_EQ(model.get("k"), 3.0);
}

TEST(ModelParameterTests, SnapshotRestoresParametersTogetherWithExactRuntimeState)
{
    ParameterModel model;
    constexpr std::int64_t exactTime = 9007199254740993LL;
    model.mRememberedTime = CoreTime(std::chrono::nanoseconds(exactTime));
    model.mFlags.set(63);
    model.set("gain", 2.0);
    const auto saved = ModelFieldSnapshot::capture(model);
    model.set("gain", 5.0);
    model.mTicket = 7;
    model.mRememberedTime = timeOneSecond;
    model.mSamples = {9.0, 8.0};
    model.mFlags.reset();
    model.set("label", "changed");
    model.disable();
    saved.restore(model);
    EXPECT_DOUBLE_EQ(model.get("gain"), 2.0);
    EXPECT_EQ(model.mTicket, std::numeric_limits<std::uint64_t>::max());
    EXPECT_EQ(model.mRememberedTime.to_ns().count(), exactTime);
    EXPECT_EQ(model.mSamples, (std::vector<double>{1.0, 2.0}));
    EXPECT_TRUE(model.mFlags.test(63));
    EXPECT_TRUE(model.isEnabled());
    EXPECT_EQ(model.getString("label"), "original");
    saved.restore(model);
    EXPECT_DOUBLE_EQ(model.get("gain"), 2.0);
}

namespace {
    /** A shared base whose settings are cloned by its derived models. */
    class CloneBaseModel: public CoreObject {
      public:
        using CoreObject::CoreObject;
        double mGain = 1.0;
        std::array<double, 2> mCurve{0.0, 1.0};
        std::bitset<32> mOptions;
        double mUndeclared = 0.0;
        double mHistory = 0.0;

        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            static const auto description = ModelDescription::define<CloneBaseModel>(
                "CloneBaseModel",
                &CoreObject::getModelDescription(),
                {parameter({"gain"},
                           &CloneBaseModel::mGain,
                           units::one,
                           "Gain",
                           parameterValidators::positive),
                 parameter({"curve1"}, &CloneBaseModel::mCurve, 1, units::one, "Curve point"),
                 flag({"option"}, &CloneBaseModel::mOptions, 3, "Packed option"),
                 localState("history", &CloneBaseModel::mHistory, "Retained history")});
            return description;
        }
    };

    class CloneDerivedModel final: public CloneBaseModel {
      public:
        using CloneBaseModel::CloneBaseModel;
        CoreTime mDelay = timeZero;
        std::string mLabel;
        bool mSwitch = false;

        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            static const auto description = ModelDescription::define<CloneDerivedModel>(
                "CloneDerivedModel",
                &CloneBaseModel::getModelDescription(),
                {parameter({"delay"}, &CloneDerivedModel::mDelay, units::second, "Delay"),
                 parameter({"label"}, &CloneDerivedModel::mLabel, units::defunit, "Label"),
                 flag({"switch"}, &CloneDerivedModel::mSwitch, "Switch")});
            return description;
        }
        // NOLINTNEXTLINE(google-default-arguments)
        CoreObject* clone(CoreObject* obj = nullptr) const override
        {
            return cloneModel<CloneDerivedModel, CoreObject>(this, obj);
        }
    };
}  // namespace

TEST(ModelParameterTests, ClonesCopyDeclaredSettingsThroughIntermediateClasses)
{
    CloneDerivedModel original("source");
    original.mGain = -std::numeric_limits<double>::infinity();  // copied without validation
    original.mCurve = {5.0, 6.0};
    original.mOptions.set(3);
    original.mOptions.set(4);
    original.mUndeclared = 7.0;
    original.mHistory = 8.0;
    original.mDelay = CoreTime(0.25);
    original.mLabel = "text";
    original.mSwitch = true;

    const std::unique_ptr<CoreObject> copy(original.clone());
    const auto* model = dynamic_cast<const CloneDerivedModel*>(copy.get());
    ASSERT_NE(model, nullptr);
    EXPECT_EQ(model->getName(), "source");
    EXPECT_EQ(model->mGain, original.mGain);
    EXPECT_EQ(model->mDelay, original.mDelay);
    EXPECT_EQ(model->mLabel, "text");
    EXPECT_TRUE(model->mSwitch);
    // Only the declared element and bit are copied from shared storage.
    EXPECT_EQ(model->mCurve, (std::array<double, 2>{0.0, 6.0}));
    EXPECT_TRUE(model->mOptions.test(3));
    EXPECT_FALSE(model->mOptions.test(4));
    // Undeclared members and retained state stay with the class's own clone method.
    EXPECT_EQ(model->mUndeclared, 0.0);
    EXPECT_EQ(model->mHistory, 0.0);
}

TEST(ModelParameterTests, CloneOntoAnotherTypeReturnsThatObject)
{
    CloneDerivedModel original("source");
    original.mGain = 3.0;
    CloneBaseModel target("target");
    EXPECT_EQ(original.clone(&target), &target);
    EXPECT_EQ(target.mGain, 1.0);
}

TEST(ModelParameterTests, StateOnlyRestoreRetainsCurrentConfiguration)
{
    ParameterModel model;
    model.mRememberedTime = 2.0;
    const auto saved = ModelFieldSnapshot::capture(model, FieldSnapshotLevel::STATE);
    model.set("gain", 4.0);
    model.set("label", "keep");
    model.mRememberedTime = 5.0;
    model.mSamples = {6.0, 7.0};
    saved.restore(model);
    EXPECT_DOUBLE_EQ(model.get("gain"), 4.0);
    EXPECT_EQ(model.getString("label"), "keep");
    EXPECT_EQ(model.mRememberedTime, CoreTime(2.0));
    EXPECT_EQ(model.mSamples, (std::vector<double>{1.0, 2.0}));
}

TEST(ModelParameterTests, LocalStateOnlyRestoresInheritedHistoryAndKeepsConfiguration)
{
    DerivedParameterModel model;
    constexpr auto level = FieldSnapshotLevel::LOCAL_STATE;
    constexpr std::int64_t savedNanoseconds = 9007199254740993LL;
    model.mRememberedTime = CoreTime(std::chrono::nanoseconds(savedNanoseconds));
    model.mFlags.set(63);
    model.updateA(CoreTime(2.0));
    const auto saved = ModelFieldSnapshot::capture(model, level);
    EXPECT_EQ(saved.mModelType, "DerivedParameterModel");
    EXPECT_EQ(saved.mLevel, level);

    model.set("gain", 4.0);
    model.setFlag("packed", true);
    model.disable();
    model.mRememberedTime = timeOneSecond;
    model.mSamples = {6.0, 7.0};
    model.mFlags.reset();
    model.updateA(CoreTime(5.0));
    saved.restore(model);

    EXPECT_EQ(model.mRememberedTime.to_ns().count(), savedNanoseconds);
    EXPECT_EQ(model.mSamples, (std::vector<double>{1.0, 2.0}));
    EXPECT_TRUE(model.mFlags.test(63));
    EXPECT_DOUBLE_EQ(model.get("lastupdate"), 2.0);
    EXPECT_DOUBLE_EQ(model.get("gain"), 4.0);
    EXPECT_TRUE(model.getFlag("packed"));
    EXPECT_FALSE(model.isEnabled());

    model.mRememberedTime = timeOneSecond;
    model.mSamples.resize(3);
    model.updateA(CoreTime(6.0));
    EXPECT_THROW(saved.restore(model), FileOperationError);
    EXPECT_EQ(model.mRememberedTime, timeOneSecond);
    EXPECT_DOUBLE_EQ(model.get("lastupdate"), 6.0);
}

TEST(ModelParameterTests, RestoreBypassesValidatorsAndOrdinarySetterSideEffects)
{
    ParameterModel model;
    auto saved = ModelFieldSnapshot::capture(model);
    entry(saved, "ParameterModel", "gain").mValue = std::numeric_limits<double>::quiet_NaN();
    entry(saved, "ParameterModel", "hooked").mValue = std::numeric_limits<double>::infinity();
    model.set("hooked", 3.0);
    saved.restore(model);
    EXPECT_TRUE(std::isnan(model.get("gain")));
    EXPECT_TRUE(std::isinf(model.mHooked));
    EXPECT_EQ(model.mHookCalls, 1);
}

TEST(ModelParameterTests, RejectsMalformedSnapshotsBeforeAnyMemberChanges)
{
    ParameterModel model;
    auto saved = ModelFieldSnapshot::capture(model);
    saved.mFields.back().mValue = std::string("wrong type");
    model.set("gain", 8.0);
    model.mRememberedTime = 3.0;
    EXPECT_THROW(saved.restore(model), FileOperationError);
    EXPECT_DOUBLE_EQ(model.get("gain"), 8.0);
    EXPECT_EQ(model.mRememberedTime, CoreTime(3.0));

    saved = ModelFieldSnapshot::capture(model);
    entry(saved, "ParameterModel", "count").mValue = std::numeric_limits<std::int64_t>::max();
    model.set("gain", 9.0);
    EXPECT_THROW(saved.restore(model), FileOperationError);
    EXPECT_DOUBLE_EQ(model.get("gain"), 9.0);
    EXPECT_EQ(model.mCount, 2);

    saved = ModelFieldSnapshot::capture(model);
    entry(saved, "ParameterModel", "coefficient").mValue = 1e100;
    model.set("gain", 10.0);
    EXPECT_THROW(saved.restore(model), FileOperationError);
    EXPECT_DOUBLE_EQ(model.get("gain"), 10.0);

    saved = ModelFieldSnapshot::capture(model);
    saved.mFields.back().mName = "unknown";
    EXPECT_THROW(saved.restore(model), FileOperationError);
    saved.mFields.pop_back();
    EXPECT_THROW(saved.restore(model), FileOperationError);
}

TEST(ModelParameterTests, RejectsChangedArrayLayoutsAndUnsupportedModelTypes)
{
    ParameterModel model;
    const auto saved = ModelFieldSnapshot::capture(model);
    model.mSamples.resize(3);
    model.set("gain", 8.0);
    EXPECT_THROW(saved.restore(model), FileOperationError);
    EXPECT_DOUBLE_EQ(model.get("gain"), 8.0);
    DerivedParameterModel other;
    EXPECT_THROW(saved.restore(other), FileOperationError);
    UndescribedParameterModel undescribed;
    EXPECT_THROW(ModelFieldSnapshot::capture(undescribed), FileOperationError);
    CoreObject wrongOwner;
    EXPECT_THROW((void)model.getModelDescription().find("gain")->value(wrongOwner),
                 InvalidParameterValue);
}

TEST(ModelParameterTests, RejectsDuplicateAliasesButOwnsDescriptionStrings)
{
    std::string fieldName = "temporary";
    std::string fieldDescription = "Owned description";
    const auto description = ModelDescription::define<ParameterModel>(
        "TemporaryModel",
        nullptr,
        {parameter({fieldName}, &ParameterModel::mGain, units::one, fieldDescription)});
    fieldName.assign(200, 'x');
    fieldDescription.assign(200, 'y');
    ASSERT_NE(description.find("temporary"), nullptr);
    EXPECT_EQ(description.find("temporary")->description(), "Owned description");
    EXPECT_THROW((ModelDescription::define<ParameterModel>(
                     "Invalid",
                     nullptr,
                     {parameter({"gain", "k"}, &ParameterModel::mGain, units::one, "First"),
                      parameter({"k"}, &ParameterModel::mDelay, units::second, "Duplicate")})),
                 std::invalid_argument);
}

TEST(ModelParameterTests, ResolvesParameterBeforeSameNamedStateRegardlessOfDeclarationOrder)
{
    auto description = ModelDescription::define<ParameterModel>(
        "SharedNameModel",
        nullptr,
        {state("gain", units::one),
         parameter({"gain"}, &ParameterModel::mGain, units::one, "Gain")});
    ParameterModel model;
    ASSERT_NE(description.find("gain", ModelFieldKind::STATE), nullptr);
    ASSERT_NE(description.findLocal("gain"), nullptr);
    EXPECT_EQ(description.findLocal("gain")->kind(), ModelFieldKind::PARAMETER);
    EXPECT_TRUE(isSetHandled(description.trySetLocal(model, "gain", 2.5)));
    const auto gain = description.tryGetLocal(model, "gain");
    ASSERT_TRUE(gain.has_value());
    EXPECT_DOUBLE_EQ(gain.value_or(0.0), 2.5);
}

TEST(ModelParameterTests, StructuredParametersConvertValidateAndRestoreAtomically)
{
    ParameterModel model;
    model.set("nested_t", 250.0, units::ms);
    model.set("nested_coefficient", 50.0, units::percent);
    model.set("nested_selector", 1.0);
    EXPECT_NEAR(model.get("nested_delay", units::ms), 250.0, 1e-4);
    EXPECT_DOUBLE_EQ(model.mSettings.coefficients[0], 0.25);
    EXPECT_NEAR(model.mSettings.coefficients[1], 0.5, 1e-6);
    EXPECT_THROW(model.set("nested_selector", 0.5), InvalidParameterValue);
    EXPECT_THROW(model.set("nested_selector", 2.0), InvalidParameterValue);
    EXPECT_THROW(model.set("nested_coefficient", 1.1), InvalidParameterValue);
    EXPECT_THROW(model.set("nested_delay", 1.0, units::MW), InvalidParameterValue);

    const auto saved = ModelFieldSnapshot::capture(model);
    model.set("nested_delay", 1.5);
    model.set("nested_coefficient", 0.2);
    auto damaged = saved;
    entry(damaged, "ParameterModel", "nested_selector").mValue = std::string{"bad type"};
    EXPECT_THROW(damaged.restore(model), FileOperationError);
    EXPECT_DOUBLE_EQ(model.get("nested_delay"), 1.5);
    EXPECT_DOUBLE_EQ(model.get("nested_coefficient"), 0.2);
    saved.restore(model);
    EXPECT_NEAR(model.get("nested_delay"), 0.25, 1e-6);
    EXPECT_NEAR(model.get("nested_coefficient"), 0.5, 1e-6);
    EXPECT_DOUBLE_EQ(model.get("nested_selector"), 1.0);
}

TEST(ModelParameterTests, RejectsOutOfBoundsStructuredCoefficientDeclarations)
{
    EXPECT_THROW((parameter({"bad_index"},
                            &ParameterModel::mSettings,
                            &ParameterModel::Settings::coefficients,
                            2,
                            units::one,
                            "Invalid element")),
                 std::invalid_argument);
}

TEST(ModelParameterTests, DiscoversStringCommandsWithoutInterceptingTheirImplementation)
{
    auto description = ModelDescription::define<ParameterModel>(
        "StringCommandModel",
        nullptr,
        {command({"role"}, units::defunit, "Select model role", ModelFieldType::STRING)});
    ASSERT_EQ(description.stringNames().size(), 1U);
    EXPECT_EQ(description.stringNames().front(), "role");
    EXPECT_TRUE(description.numericNames().empty());
    ParameterModel model;
    EXPECT_FALSE(isSetHandled(description.trySetLocal(model, "role", "under")));
    EXPECT_FALSE(isSetHandled(description.trySetLocal(model, "role", 0.0)));
}

TEST(ModelParameterTests, SetterResultsDistinguishAssignmentsCommandsAndIgnoredNames)
{
    static_assert(static_cast<int>(SetResult::IGNORED) == 10);
    static_assert(std::is_same_v<decltype(ParameterModel{}.getModelDescription().trySetLocal(
                                     std::declval<ParameterModel&>(), "gain", 1.0)),
                                 SetResult>);
    static_assert(std::is_same_v<decltype(ParameterModel{}.getModelDescription().trySetLocal(
                                     std::declval<ParameterModel&>(), "label", "value")),
                                 SetResult>);
    ParameterModel model;
    const auto& description = model.getModelDescription();
    EXPECT_EQ(description.trySetLocal(model, "k", 250.0, units::percent), SetResult::PARAMETER);
    EXPECT_NEAR(model.mGain, 2.5, 1e-6);
    EXPECT_EQ(description.trySetLocal(model, "switch", -2.0), SetResult::FLAG);
    EXPECT_TRUE(model.mSwitch);
    EXPECT_EQ(description.trySetLocal(model, "label", "new label"), SetResult::PARAMETER);
    EXPECT_EQ(model.mLabel, "new label");
    EXPECT_EQ(description.trySetLocal(model, "missing", 1.0), SetResult::NO_MATCH);
    EXPECT_EQ(description.trySetLocal(model, "remembered_time", 1.0), SetResult::NO_MATCH);
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(description.trySetLocal(model, "", nan), SetResult::IGNORED);
    EXPECT_EQ(description.trySetLocal(model, "# comment", nan), SetResult::IGNORED);
    EXPECT_EQ(description.trySetLocal(model, "# comment", "anything"), SetResult::IGNORED);
    EXPECT_THROW((void)description.trySetLocal(model, "missing", nan), InvalidParameterValue);

    const auto commands = ModelDescription::define<ParameterModel>(
        "Commands",
        nullptr,
        {command({"operation"}, units::one, "Class operation"),
         command({"role"}, units::defunit, "Role", ModelFieldType::STRING),
         command({"enabled"}, units::defunit, "Enable object", ModelFieldType::BOOLEAN)});
    EXPECT_EQ(commands.trySetLocal(model, "operation", 2.0), SetResult::COMMAND);
    EXPECT_EQ(commands.trySetLocal(model, "role", "under"), SetResult::COMMAND);
    EXPECT_FALSE(isSetHandled(commands.trySetLocal(model, "operation", 2.0)));
    EXPECT_FALSE(isSetHandled(commands.trySetLocal(model, "role", "under")));
    EXPECT_EQ(commands.trySetLocal(model, "enabled", 0.0), SetResult::FLAG);
    EXPECT_FALSE(model.isEnabled());
    EXPECT_TRUE(isSetHandled(commands.trySetLocal(model, "enabled", 1.0)));
    EXPECT_TRUE(model.isEnabled());
    EXPECT_TRUE(isSetHandled(SetResult::PARAMETER));
    EXPECT_TRUE(isSetHandled(SetResult::FLAG));
    EXPECT_TRUE(isSetHandled(SetResult::IGNORED));
    EXPECT_FALSE(isSetHandled(SetResult::NO_MATCH));
    EXPECT_FALSE(isSetHandled(SetResult::COMMAND));
    EXPECT_FALSE(isSetHandled(SetResult::INDEXED_COMMAND));
}

TEST(ModelParameterTests, IndexedCommandsCheckCompleteSuffixesAndPreserveExactNames)
{
    const auto description = ModelDescription::define<ParameterModel>(
        "IndexedCommands",
        nullptr,
        {indexedCommand({"output", "route"}, units::defunit, "Output route"),
         indexedCommand({"input"}, units::defunit, "Input", ModelFieldType::STRING),
         command({"output"}, units::defunit, "All outputs", ModelFieldType::STRING),
         command({"output2"}, units::one, "Exact override"),
         parameter({"output3"}, &ParameterModel::mGain, units::one, "Exact parameter")});
    ParameterModel model;
    for (const auto* name : {"output0", "output001", "output12", "route4"}) {
        SCOPED_TRACE(name);
        const auto* field = description.findLocal(name);
        ASSERT_NE(field, nullptr);
        EXPECT_EQ(field->kind(), ModelFieldKind::INDEXED_COMMAND);
        EXPECT_TRUE(field->editable());
        EXPECT_EQ(description.find(name, ModelFieldKind::INDEXED_COMMAND), field);
        EXPECT_EQ(description.trySetLocal(model, name, 1.0), SetResult::INDEXED_COMMAND);
        EXPECT_FALSE(isSetHandled(description.trySetLocal(model, name, 1.0)));
    }
    const auto maximumIndex = "output" + std::to_string(std::numeric_limits<index_t>::max());
    EXPECT_EQ(description.trySetLocal(model, maximumIndex, 1.0), SetResult::INDEXED_COMMAND);
    EXPECT_EQ(description.trySetLocal(model, maximumIndex + "0", 1.0), SetResult::NO_MATCH);
    for (const auto* name : {"route", "output-1", "output+1", "output 1", "output1x", "xoutput1"}) {
        SCOPED_TRACE(name);
        EXPECT_EQ(description.findLocal(name), nullptr);
        EXPECT_EQ(description.trySetLocal(model, name, 1.0), SetResult::NO_MATCH);
    }
    EXPECT_EQ(description.trySetLocal(model, "input12", "voltage"), SetResult::INDEXED_COMMAND);
    EXPECT_FALSE(isSetHandled(description.trySetLocal(model, "input12", "voltage")));
    EXPECT_EQ(description.findLocal("output")->kind(), ModelFieldKind::COMMAND);
    EXPECT_EQ(description.trySetLocal(model, "output", "input0"), SetResult::COMMAND);
    EXPECT_EQ(description.find("output2", ModelFieldKind::COMMAND)->name(), "output2");
    EXPECT_EQ(description.trySetLocal(model, "output2", 1.0), SetResult::COMMAND);
    EXPECT_EQ(description.trySetLocal(model, "output3", 2.0), SetResult::PARAMETER);
    EXPECT_DOUBLE_EQ(model.mGain, 2.0);
    EXPECT_THROW((void)description.trySetLocal(model,
                                               "output999999999999999999999",
                                               std::numeric_limits<double>::infinity()),
                 InvalidParameterValue);
}

TEST(ModelParameterTests, RejectsDuplicatePatternsAndRepeatedStateDeclarations)
{
    EXPECT_THROW((ModelDescription::define<ParameterModel>(
                     "DuplicatePatterns",
                     nullptr,
                     {indexedCommand({"output"}, units::one, "First"),
                      indexedCommand({"output"}, units::one, "Duplicate")})),
                 std::invalid_argument);
    EXPECT_THROW((ModelDescription::define<ParameterModel>(
                     "RepeatedState",
                     nullptr,
                     {parameter({"gain"}, &ParameterModel::mGain, units::one, "Gain"),
                      state("gain", units::one),
                      state("gain", units::one)})),
                 std::invalid_argument);
}

TEST(ModelParameterTests, CoreCommandsUseSharedInputChecksAndPreserveSideEffects)
{
    CoreObject object;
    const auto& description = object.getModelDescription();
    object.set("period", 125.0, units::ms);
    EXPECT_NEAR(object.get("period", units::ms), 125.0, 1e-5);
    object.set("rate", 4.0, units::Hz);
    EXPECT_NEAR(object.get("period", units::second), 0.25, 1e-7);
    EXPECT_EQ(description.trySetLocal(object, "rate", 2.0), SetResult::COMMAND);
    EXPECT_NEAR(object.get("period", units::second), 0.25, 1e-7);
    object.set("disabled", 1.0);
    EXPECT_FALSE(object.isEnabled());
    object.set("enabled", 1.0);
    EXPECT_TRUE(object.isEnabled());
    object.set("rename", "restored_object");
    EXPECT_EQ(object.getName(), "restored_object");
    object.set("number", 42.0);
    EXPECT_EQ(object.getUserID(), 42);
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_NO_THROW(object.set("", nan));
    EXPECT_NO_THROW(object.set("# ignored", nan));
    for (const auto* name : {"period", "rate", "number", "missing"}) {
        EXPECT_THROW(object.set(name, nan), InvalidParameterValue);
    }
}

TEST(ModelParameterTests, EnumeratesCategoriesAndAliasesInDeclarationHierarchyOrder)
{
    const auto parent = ModelDescription::define<ParameterModel>(
        "EnumerationParent",
        nullptr,
        {parameter({"shared", "parent_alias"}, &ParameterModel::mGain, units::one, "Parent gain"),
         parameter({"parent_label"}, &ParameterModel::mLabel, units::defunit, "Label"),
         flag({"parent_flag", "pf"}, &ParameterModel::mSwitch, "Flag"),
         command({"parent_operation"}, units::one, "Parent operation"),
         command({"parent_text"}, units::defunit, "Parent text", ModelFieldType::STRING),
         command({"parent_switch"}, units::defunit, "Parent switch", ModelFieldType::BOOLEAN),
         state("solver_x", units::one),
         localState("retained", &ParameterModel::mRememberedTime)});
    const auto child = ModelDescription::define<DerivedParameterModel>(
        "EnumerationChild",
        &parent,
        {parameter(
             {"shared", "child_alias"}, &DerivedParameterModel::mOwnGain, units::one, "Child gain"),
         parameter({"child_label"}, &ParameterModel::mLabel, units::defunit, "Label"),
         flag({"child_flag"}, &ParameterModel::mSwitch, "Flag"),
         command({"child_operation"}, units::one, "Child operation"),
         indexedCommand({"output", "output_"}, units::one, "Output mapping"),
         indexedCommand({"input"}, units::defunit, "Input mapping", ModelFieldType::STRING)});
    const stringVec numeric{"shared",
                            "child_alias",
                            "child_operation",
                            "output",
                            "output_",
                            "shared",
                            "parent_alias",
                            "parent_operation"};
    const stringVec text{"child_label", "input", "parent_label", "parent_text"};
    const stringVec flags{"child_flag", "parent_flag", "pf", "parent_switch"};
    struct ExpectedNames {
        ParamStringType type;
        stringVec names;
        bool local;
    };
    for (const auto& expected : std::array{
             ExpectedNames{
                 .type = ParamStringType::LOCAL_NUM,
                 .names = {"shared", "child_alias", "child_operation", "output", "output_"},
                 .local = true},
             ExpectedNames{.type = ParamStringType::LOCAL_STR,
                           .names = {"child_label", "input"},
                           .local = true},
             ExpectedNames{.type = ParamStringType::LOCAL_FLAGS,
                           .names = {"child_flag"},
                           .local = true},
             ExpectedNames{.type = ParamStringType::NUMERIC, .names = numeric, .local = false},
             ExpectedNames{.type = ParamStringType::STR, .names = text, .local = false},
             ExpectedNames{.type = ParamStringType::FLAGS, .names = flags, .local = false}}) {
        SCOPED_TRACE(static_cast<int>(expected.type));
        stringVec names{"existing"};
        auto wanted = expected.names;
        if (!expected.local) {
            wanted.insert(wanted.begin(), "existing");
        }
        child.getParameterStrings(names, expected.type);
        EXPECT_EQ(names, wanted);
    }
    auto expectedAll = numeric;
    expectedAll.emplace_back("#");
    expectedAll.insert(expectedAll.end(), text.begin(), text.end());
    expectedAll.insert(expectedAll.begin(), "existing");
    stringVec names{"existing"};
    child.getParameterStrings(names);
    EXPECT_EQ(names, expectedAll);
}

TEST(ModelParameterTests, EmptyDeclarationsReplaceLocalsAndStillEnumerateAncestors)
{
    const auto empty = ModelDescription::define<ParameterModel>("EmptyRoot", nullptr, {});
    stringVec names{"existing"};
    empty.getParameterStrings(names, ParamStringType::NUMERIC);
    EXPECT_EQ(names, (stringVec{"existing"}));
    empty.getParameterStrings(names);
    EXPECT_EQ(names, (stringVec{"existing", "#"}));
    for (const auto type :
         {ParamStringType::LOCAL_NUM, ParamStringType::LOCAL_STR, ParamStringType::LOCAL_FLAGS}) {
        names = {"existing"};
        empty.getParameterStrings(names, type);
        EXPECT_TRUE(names.empty());
    }
    const auto parent = ModelDescription::define<ParameterModel>(
        "NonemptyParent",
        &empty,
        {parameter({"gain"}, &ParameterModel::mGain, units::one, "Parent gain")});
    const auto child = ModelDescription::define<DerivedParameterModel>("EmptyChild", &parent, {});
    names = {"existing"};
    child.getParameterStrings(names, ParamStringType::LOCAL_NUM);
    EXPECT_TRUE(names.empty());
    child.getParameterStrings(names, ParamStringType::NUMERIC);
    EXPECT_EQ(names, (stringVec{"gain"}));
}

TEST(ModelParameterTests, InheritedEnumerationUsesTheObjectsMostDerivedDescription)
{
    DerivedParameterModel model;
    const CoreObject& base = model;
    stringVec names{"existing"};
    base.getParameterStrings(names, ParamStringType::LOCAL_NUM);
    EXPECT_EQ(names, (stringVec{"gain"}));
    names.clear();
    model.getParameterStrings(names, ParamStringType::NUMERIC);
    EXPECT_EQ(names.front(), "gain");
    EXPECT_EQ(std::count(names.begin(), names.end(), "gain"), 2);
    EXPECT_NE(std::find(names.begin(), names.end(), "period"), names.end());
    EXPECT_EQ(std::find(names.begin(), names.end(), "remembered_time"), names.end());
    EXPECT_EQ(std::find(names.begin(), names.end(), "switch"), names.end());
    base.getParameterStrings(names, ParamStringType::LOCAL_FLAGS);
    EXPECT_TRUE(names.empty());
    base.getParameterStrings(names, ParamStringType::FLAGS);
    EXPECT_NE(std::find(names.begin(), names.end(), "switch"), names.end());
    EXPECT_NE(std::find(names.begin(), names.end(), "enabled"), names.end());
}

TEST(ModelParameterTests, DefaultNumericGetPreservesUnitsFlagsShadowingAndCustomParents)
{
    DefaultGetterModel model;
    const CoreObject& base = model;
    EXPECT_NEAR(base.get("t", units::ms), 500.0, 1e-4);
    EXPECT_NEAR(base.get("gain", units::percent), 300.0, 1e-5);
    EXPECT_DOUBLE_EQ(base.get("k"), 3.0);
    EXPECT_DOUBLE_EQ(base.get("active"), 1.0);
    model.mActive = false;
    EXPECT_DOUBLE_EQ(base.get("active"), 0.0);
    EXPECT_NEAR(base.get("power", units::MW), 160.0, 1e-5);
    EXPECT_DOUBLE_EQ(base.get("computed"), 8.0);
    EXPECT_DOUBLE_EQ(base.get("history"), kNullVal);
    EXPECT_DOUBLE_EQ(base.get("solver_x"), kNullVal);
    EXPECT_DOUBLE_EQ(base.get("missing"), kNullVal);
    EXPECT_THROW(base.get("delay", units::MW), InvalidParameterValue);

    const auto& boundary = model.GetterBoundaryModel::getModelDescription();
    EXPECT_FALSE(boundary.tryGetLocal(model, "delay"));
    EXPECT_NEAR(boundary.tryGet(model, "delay", units::ms).value_or(0.0), 500.0, 1e-4);
    // Default lookup stops before the parent whose getter supplies the power base.
    EXPECT_FALSE(boundary.tryGet(model, "power", units::MW));
    const auto& parent = model.ContextualGetterModel::getModelDescription();
    EXPECT_DOUBLE_EQ(parent.tryGetLocal(model, "gain").value_or(0.0), 2.0);
    EXPECT_DOUBLE_EQ(parent.tryGet(model, "gain").value_or(0.0), 3.0);
}

TEST(ModelParameterTests, StandaloneGetterTablesKeepLocalLookupAndTypeErrors)
{
    DefaultGetterModel model;
    const auto view = ModelDescription::define<DefaultGetterModel>(
        "StandaloneView",
        nullptr,
        {parameter({"custom_delay"}, &DefaultGetterModel::mDelay, units::second, "Delay")});
    EXPECT_NEAR(view.tryGet(model, "custom_delay", units::ms).value_or(0.0), 500.0, 1e-4);
    EXPECT_FALSE(view.tryGet(model, "gain"));
    CoreObject unrelated;
    EXPECT_THROW((void)view.tryGet(unrelated, "custom_delay"), InvalidParameterValue);
}

TEST(ModelParameterTests, DefaultFlagsPreserveShadowingPackedStorageAndCustomHandlers)
{
    DefaultFlagModel model;
    CoreObject& base = model;
    EXPECT_FALSE(base.getFlag("active"));
    EXPECT_TRUE(model.mParentActive);
    base.setFlag("child_active", true);
    EXPECT_TRUE(base.getFlag("active"));
    base.setFlag("active", false);
    EXPECT_FALSE(base.getFlag("child_active"));
    EXPECT_TRUE(model.mParentActive);
    model.mBits.set(7);
    base.setFlag("packed_alias", true);
    EXPECT_TRUE(base.getFlag("packed"));
    base.setFlag("packed", false);
    EXPECT_FALSE(base.getFlag("packed_alias"));
    EXPECT_TRUE(model.mBits[7]);
    EXPECT_FALSE(model.mBits[3]);
    EXPECT_FALSE(base.getFlag("history_bit"));
    EXPECT_THROW(base.setFlag("history_bit", true), UnrecognizedParameter);
    EXPECT_THROW(base.setFlag("missing", true), UnrecognizedParameter);
    EXPECT_NO_THROW(base.setFlag("", true));
    EXPECT_NO_THROW(base.setFlag("# ignored", true));

    base.setFlag("tracked", true);
    EXPECT_TRUE(base.getFlag("mode"));
    EXPECT_EQ(model.mChanges, 1);
    base.setFlag("mode", true);
    EXPECT_EQ(model.mChanges, 1);
    base.setFlag("inverse_mode", true);
    EXPECT_FALSE(base.getFlag("mode"));
    EXPECT_TRUE(base.getFlag("inverse_mode"));
    EXPECT_EQ(model.mChanges, 2);
    base.setFlag("updates", true);
    EXPECT_TRUE(base.getFlag("updates"));
    EXPECT_EQ(model.mAlerts, 1);
    EXPECT_EQ(model.getModelDescription().trySetLocal(model, "child_active", -2.0),
              SetResult::FLAG);
    EXPECT_TRUE(base.getFlag("active"));
    EXPECT_EQ(model.mChanges, 2);
    EXPECT_EQ(model.mAlerts, 1);
}

TEST(ModelParameterTests, FlagDefaultsRespectDeclaringBoundariesAndStandaloneTables)
{
    DefaultFlagModel model;
    const auto& parent = model.FlagHandlerModel::getModelDescription();
    ASSERT_TRUE(parent.tryGetFlagLocal(model, "active").has_value());
    EXPECT_TRUE(parent.tryGetFlagLocal(model, "active").value_or(false));
    ASSERT_TRUE(parent.tryGetFlag(model, "active").has_value());
    EXPECT_FALSE(parent.tryGetFlag(model, "active").value_or(true));
    EXPECT_FALSE(parent.tryGetFlag(model, "enabled").has_value());
    EXPECT_FALSE(parent.trySetFlag(model, "updates", true));
    EXPECT_FALSE(model.hasUpdates());
    EXPECT_FALSE(parent.trySetFlag(model, "inverse_mode", true));
    EXPECT_FALSE(parent.tryGetFlag(model, "inverse_mode").has_value());

    const auto view = ModelDescription::define<DefaultFlagModel>(
        "FlagView", nullptr, {flag({"view_active"}, &DefaultFlagModel::mActive, "Active")});
    EXPECT_TRUE(view.trySetFlag(model, "view_active", true));
    EXPECT_TRUE(view.tryGetFlag(model, "view_active").value_or(false));
    EXPECT_FALSE(view.tryGetFlag(model, "active").has_value());
    CoreObject unrelated;
    EXPECT_THROW(view.trySetFlag(unrelated, "view_active", true), InvalidParameterValue);
    EXPECT_THROW((void)view.tryGetFlag(unrelated, "view_active"), InvalidParameterValue);
}

TEST(ModelParameterTests, CoreFlagDefaultsRetainTheVirtualEnabledQuery)
{
    class DisabledView: public CoreObject {
      public:
        [[nodiscard]] bool isEnabled() const override { return false; }
    };
    DisabledView model;
    for (const auto* alias : {"enabled", "enable", "status"}) {
        EXPECT_FALSE(model.getFlag(alias));
    }
    EXPECT_TRUE(model.getModelDescription().tryGetFlagLocal(model, "enabled").value_or(false));
}

TEST(ModelParameterTests, DefaultNumericSetRetainsValidatorsUnitsAndParentSideEffects)
{
    DefaultGetterModel model;
    model.set("t", 500.0, units::ms);
    EXPECT_NEAR(model.mDelay, 0.5, 1e-7);
    model.set("k", 250.0, units::percent);
    EXPECT_NEAR(model.mOwnGain, 2.5, 1e-6);
    EXPECT_DOUBLE_EQ(model.mGain, 2.0);
    EXPECT_THROW(model.set("gain", 0.0), InvalidParameterValue);
    EXPECT_THROW(model.set("delay", 1.0, units::MW), InvalidParameterValue);
    EXPECT_NEAR(model.mOwnGain, 2.5, 1e-6);
    EXPECT_NEAR(model.mDelay, 0.5, 1e-7);
    model.set("label", "still available");
    EXPECT_EQ(model.mLabel, "still available");
    EXPECT_THROW(model.set("label", 1.0), InvalidParameterValue);

    const auto& boundary = model.GetterBoundaryModel::getModelDescription();
    EXPECT_EQ(boundary.trySet(model, "power", 50.0, units::MW), SetResult::NO_MATCH);
    EXPECT_EQ(model.mPowerWrites, 0);
    model.set("power", 50.0, units::MW);
    EXPECT_NEAR(model.mPower, 0.25, 1e-7);
    EXPECT_EQ(model.mPowerWrites, 1);
    model.set("operation", 3.0);
    EXPECT_EQ(model.mOperations, 1);
    EXPECT_EQ(model.mBoundaryOperations, 0);
    EXPECT_DOUBLE_EQ(model.mGain, 6.0);
    EXPECT_NEAR(model.mOwnGain, 2.5, 1e-6);
}

TEST(ModelParameterTests, DefaultSetDoesNotExecuteDerivedCommandsAsParentCommands)
{
    DefaultGetterModel model;
    const auto& boundary = model.GetterBoundaryModel::getModelDescription();
    for (const auto* name : {"child_operation", "child_index2"}) {
        EXPECT_EQ(boundary.trySet(model, name, 1.0), SetResult::NO_MATCH);
        EXPECT_THROW(model.set(name, 1.0), UnrecognizedParameter);
    }
    EXPECT_EQ(model.mBoundaryOperations, 0);
    EXPECT_EQ(model.mOperations, 0);
    EXPECT_EQ(boundary.trySet(model, "boundary_operation", 1.0), SetResult::COMMAND);
    model.set("boundary_operation", 1.0);
    EXPECT_EQ(model.mBoundaryOperations, 1);
    EXPECT_THROW(model.set("history", 1.0), UnrecognizedParameter);
    EXPECT_THROW(model.set("missing", 1.0), UnrecognizedParameter);
    DefaultFlagModel flags;
    flags.set("tracked", -2.0);
    EXPECT_TRUE(flags.getFlag("mode"));
    EXPECT_EQ(flags.mChanges, 1);
    flags.set("inverse_mode", 1.0);
    EXPECT_FALSE(flags.getFlag("mode"));
    EXPECT_EQ(flags.mChanges, 2);
}

TEST(ModelParameterTests, DefaultSetChecksInputBeforeDerivedLookupAndSupportsLocalViews)
{
    class LookupGuard: public CoreObject {
      public:
        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            throw std::logic_error("description lookup reached");
        }
    };
    CoreObject object;
    const auto& table = object.getModelDescription();
    LookupGuard guard;
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(table.trySet(guard, "", nan), SetResult::IGNORED);
    EXPECT_EQ(table.trySet(guard, "# ignored", nan), SetResult::IGNORED);
    EXPECT_THROW((void)table.trySet(guard, "missing", nan), InvalidParameterValue);
    EXPECT_THROW((void)table.trySet(guard, "missing", 1.0), std::logic_error);

    DefaultGetterModel model;
    const auto view =
        ModelDescription::define<DefaultGetterModel>("SetterView",
                                                     nullptr,
                                                     {parameter({"view_gain"},
                                                                &DefaultGetterModel::mOwnGain,
                                                                units::one,
                                                                "Gain",
                                                                parameterValidators::positive)});
    EXPECT_EQ(view.trySet(model, "view_gain", 4.0), SetResult::PARAMETER);
    EXPECT_DOUBLE_EQ(model.mOwnGain, 4.0);
    EXPECT_EQ(view.trySet(model, "gain", 2.0), SetResult::NO_MATCH);
    EXPECT_THROW((void)view.trySet(model, "view_gain", 0.0), InvalidParameterValue);
    EXPECT_THROW((void)view.trySet(object, "view_gain", 1.0), InvalidParameterValue);
}

TEST(ModelParameterTests, DefaultStringSetPreservesParentHandlersAliasesAndValidation)
{
    DefaultGetterModel model;
    CoreObject& base = model;
    base.set("text", "child");
    EXPECT_EQ(model.mLabel, "child");
    // Boolean words are also valid contents of a string parameter.
    model.set("label", "true");
    EXPECT_EQ(model.mLabel, "true");
    EXPECT_THROW(model.set("label", ""), InvalidParameterValue);
    EXPECT_EQ(model.mLabel, "true");
    EXPECT_THROW(model.set("gain", "invalid"), InvalidParameterValue);
    EXPECT_DOUBLE_EQ(model.mOwnGain, 3.0);
    model.set("parent_text", "input");
    EXPECT_EQ(model.mParentText, "parent:input");
    EXPECT_EQ(model.mTextWrites, 1);
    const auto& boundary = model.GetterBoundaryModel::getModelDescription();
    EXPECT_EQ(boundary.trySet(model, "parent_text", "raw"), SetResult::NO_MATCH);
    EXPECT_EQ(model.mParentText, "parent:input");
    const auto& parent = model.ContextualGetterModel::getModelDescription();
    EXPECT_EQ(parent.trySet(model, "label", "derived"), SetResult::PARAMETER);
    EXPECT_EQ(model.mLabel, "derived");
    EXPECT_EQ(model.mParentText, "parent:input");
    EXPECT_EQ(parent.trySetLocal(model, "label", "local"), SetResult::PARAMETER);
    EXPECT_EQ(model.mLabel, "derived");
    EXPECT_EQ(model.mParentText, "local");

    model.set("active", "false");
    EXPECT_FALSE(model.mActive);
    model.set("active", "true");
    EXPECT_TRUE(model.mActive);
    model.set("enabled", "false");
    EXPECT_FALSE(model.isEnabled());
    EXPECT_THROW(model.set("id", "renamed"), UnrecognizedParameter);
    model.set("name", "renamed");
    EXPECT_EQ(model.getName(), "renamed");
}

TEST(ModelParameterTests, DefaultStringSetReturnsOnlyDeclaringCommands)
{
    DefaultGetterModel model;
    const auto& boundary = model.GetterBoundaryModel::getModelDescription();
    EXPECT_EQ(boundary.trySet(model, "boundary_text", "value"), SetResult::COMMAND);
    EXPECT_EQ(boundary.trySet(model, "boundary_input3", "value"), SetResult::INDEXED_COMMAND);
    EXPECT_EQ(boundary.trySet(model, "child_text", "value"), SetResult::NO_MATCH);
    EXPECT_EQ(boundary.trySet(model, "child_input3", "value"), SetResult::NO_MATCH);
    EXPECT_THROW(model.set("child_text", "value"), UnrecognizedParameter);
    EXPECT_THROW(model.set("child_input3", "value"), UnrecognizedParameter);
    EXPECT_EQ(model.mTextOperations, 0);
    EXPECT_EQ(model.mBoundaryTextOperations, 0);
    model.set("boundary_text", "value");
    model.set("boundary_input3", "value");
    EXPECT_EQ(model.mBoundaryTextOperations, 2);
    model.set("text_operation", "value");
    // A declared numeric command rejects text before any parent action occurs.
    EXPECT_THROW(model.set("overloaded", "value"), InvalidParameterValue);
    EXPECT_EQ(model.mTextOperations, 1);
    EXPECT_EQ(model.mBoundaryTextOperations, 2);
}

TEST(ModelParameterTests, DefaultStringSetIgnoresBeforeLookupAndSupportsStandaloneViews)
{
    class LookupGuard: public CoreObject {
      public:
        [[nodiscard]] const ModelDescription& getModelDescription() const override
        {
            throw std::logic_error("description lookup reached");
        }
    };
    CoreObject object;
    LookupGuard guard;
    EXPECT_EQ(object.getModelDescription().trySet(guard, "", "value"), SetResult::IGNORED);
    EXPECT_EQ(object.getModelDescription().trySet(guard, "# comment", "value"), SetResult::IGNORED);
    EXPECT_THROW((void)object.getModelDescription().trySet(guard, "missing", "value"),
                 std::logic_error);

    DefaultGetterModel model;
    const auto view = ModelDescription::define<DefaultGetterModel>(
        "TextView",
        nullptr,
        {parameter({"view_label"}, &DefaultGetterModel::mLabel, units::defunit, "Label")});
    EXPECT_EQ(view.trySet(model, "view_label", "value"), SetResult::PARAMETER);
    EXPECT_EQ(model.mLabel, "value");
    EXPECT_EQ(view.trySet(model, "label", "ignored"), SetResult::NO_MATCH);
    EXPECT_THROW((void)view.trySet(object, "view_label", "wrong model"), InvalidParameterValue);
}

TEST(ModelParameterTests, InverseFlagsUseLogicalValuesThroughAllPublicAccessors)
{
    InverseFlagModel model;
    const auto* field = model.getModelDescription().find("inverse");
    ASSERT_NE(field, nullptr);
    EXPECT_EQ(field->kind(), ModelFieldKind::FLAG);
    EXPECT_EQ(field->valueType(), ModelFieldType::BOOLEAN);
    EXPECT_FALSE(field->hasUnits());
    EXPECT_TRUE(std::get<bool>(field->value(model)));
    EXPECT_TRUE(model.getFlag("inverse"));
    EXPECT_DOUBLE_EQ(model.get("opposite"), 1.0);
    model.setFlag("inverse", false);
    EXPECT_TRUE(model.mBits[2]);
    EXPECT_TRUE(model.getFlag("direct"));
    EXPECT_DOUBLE_EQ(model.get("inverse"), 0.0);
    model.set("opposite", -2.0);
    EXPECT_FALSE(model.mBits[2]);
    EXPECT_DOUBLE_EQ(model.get("direct"), 0.0);
    model.set("inverse", "false");
    EXPECT_TRUE(model.mBits[2]);
    model.set("direct", 0.0);
    EXPECT_TRUE(model.getFlag("inverse"));
    EXPECT_THROW(model.set("inverse", std::numeric_limits<double>::infinity()),
                 InvalidParameterValue);
    EXPECT_FALSE(model.mBits[2]);
    EXPECT_THROW(inverseFlag({"outside"}, &InverseFlagModel::mBits, 32, "Invalid"),
                 std::invalid_argument);
}

TEST(ModelParameterTests, InverseFlagSnapshotsRestoreLogicalValuesAndPreserveOtherBits)
{
    for (const auto level : {FieldSnapshotLevel::STATE, FieldSnapshotLevel::PARAMETERS}) {
        for (const bool stored : {false, true}) {
            InverseFlagModel model;
            model.mBits[2] = stored;
            model.mBits[31] = stored;
            model.mBits[5] = true;
            auto saved = ModelFieldSnapshot::capture(model, level);
            EXPECT_EQ(std::get<bool>(entry(saved, "InverseFlagModel", "inverse").mValue), !stored);
            EXPECT_EQ(std::get<bool>(entry(saved, "InverseFlagModel", "high_clear").mValue),
                      !stored);
            model.mBits.flip();
            model.mBits[9] = true;
            saved.restore(model);
            EXPECT_EQ(model.mBits[2], stored);
            EXPECT_EQ(model.mBits[31], stored);
            EXPECT_TRUE(model.mBits[5]);
            EXPECT_TRUE(model.mBits[9]);
            EXPECT_EQ(model.getFlag("inverse"), !stored);
            EXPECT_EQ(model.getFlag("high_clear"), !stored);
        }
    }
}

}  // namespace griddyn
