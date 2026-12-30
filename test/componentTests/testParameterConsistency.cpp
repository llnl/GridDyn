/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/** @file
 * Cross-model regression tests for declared parameters.
 *
 * Every factory-registered model is checked through its ModelDescription, so a new model is
 * covered as soon as it is registered.  The tests verify that clones keep all declared settings
 * and that values supplied with explicit units reach the same stored value as native values.
 */

#include "core/CoreExceptions.h"
#include "core/CoreObject.h"
#include "core/ModelDescription.h"
#include "core/ObjectFactory.hpp"
#include "core/coreDefinitions.hpp"
#include "griddyn/allGridDynObjects.h"
#include "griddyn/blocks/ControlBlock.h"
#include "griddyn/generators/DynamicGenerator.h"
#include "griddyn/links/AcLine.h"
#include "griddyn/links/ThreeWindingTransformer.h"
#include "units/units.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <format>
#include <functional>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <typeinfo>
#include <utility>
#include <vector>

using namespace griddyn;

namespace {
constexpr double testBasePower = 200.0;  // MW, deliberately not the 100 MVA assumed by units
constexpr double testBaseFrequency = 50.0;  // Hz, deliberately not the 60 Hz assumed by units

std::unique_ptr<CoreObject> createModel(const std::string& component, const std::string& type)
{
    return std::unique_ptr<CoreObject>(
        CoreObjectFactory::instance()->createObject(component, type));
}

/** Dynamic type of a model; taking a reference keeps smart pointers out of typeid. */
std::string modelTypeName(const CoreObject& model)
{
    return typeid(model).name();
}

/** Call the visitor once for every distinct model class known to the object factory. */
void forEachModel(const std::function<void(const std::string&, const std::string&)>& visitor)
{
    // These components wrap external files or whole simulations instead of native parameters.
    const std::set<std::string> excluded{"simulation", "fmi", "helics"};
    std::set<std::string> visited;
    const auto factory = CoreObjectFactory::instance();
    for (const auto& component : factory->getFactoryNames()) {
        if (excluded.contains(component)) {
            continue;
        }
        for (const auto& type : factory->getTypeNames(component)) {
            if (type.starts_with("fmi") || type.starts_with("helics")) {
                continue;
            }
            const auto model = createModel(component, type);
            if (model && visited.insert(modelTypeName(*model)).second) {
                visitor(component, type);
            }
        }
    }
}

/** Effective declarations of one kind; derived declarations hide inherited names. */
std::vector<const ModelField*> declaredFields(const CoreObject& model, ModelFieldKind kind)
{
    std::vector<const ModelField*> result;
    std::set<std::string_view> names;
    for (const auto* table = &model.getModelDescription(); table != nullptr;
         table = table->parent()) {
        for (const auto& field : table->fields()) {
            if (field.isState() || field.kind() == ModelFieldKind::LOCAL_STATE) {
                continue;
            }
            if (names.insert(field.name()).second && field.kind() == kind) {
                result.push_back(&field);
            }
        }
    }
    return result;
}

std::optional<double> numericValue(const ModelField& field, const CoreObject& model)
{
    const auto value = field.value(model);
    switch (field.valueType()) {
        case ModelFieldType::REAL:
            return std::get<double>(value);
        case ModelFieldType::INTEGER:
            return static_cast<double>(std::get<std::int64_t>(value));
        case ModelFieldType::UNSIGNED_INTEGER:
            return static_cast<double>(std::get<std::uint64_t>(value));
        case ModelFieldType::TIME:
            return static_cast<double>(std::get<CoreTime>(value));
        default:
            return std::nullopt;
    }
}

bool trySetValue(CoreObject& model,
                 const std::string& name,
                 double value,
                 units::unit unitType = units::defunit)
{
    try {
        model.set(name, value, unitType);
    }
    catch (const std::exception&) {
        return false;
    }
    return true;
}

/** Move a parameter away from its default without violating its validator. */
void changeParameter(CoreObject& model, const ModelField& field)
{
    const auto original = numericValue(field, model);
    if (!original) {
        return;
    }
    const std::string name{field.name()};
    const bool real =
        field.valueType() == ModelFieldType::REAL || field.valueType() == ModelFieldType::TIME;
    const std::vector<double> candidates = real ?
        std::vector<double>{(1.25 * *original) + 0.015625, 0.75 * *original, 0.5, 2.0, -0.5} :
        std::vector<double>{*original + 1.0, *original - 1.0, 0.0, 1.0, 2.0};
    for (const double candidate : candidates) {
        if (std::abs(candidate) < 1e30 && trySetValue(model, name, candidate) &&
            numericValue(field, model) != original) {
            return;
        }
    }
}

struct UnitCase {
    units::unit storage;  //!< Declared parameter unit.
    units::unit supplied;  //!< Unit used by the caller.
    double nativeValue;  //!< Value in the declared unit.
    double suppliedValue;  //!< The same quantity in the supplied unit.
};
}  // namespace

TEST(ParameterConsistencyTests, ClonesKeepDeclaredParameters)
{
    int checkedModels = 0;
    forEachModel([&](const std::string& component, const std::string& type) {
        SCOPED_TRACE(component + "/" + type);
        const auto original = createModel(component, type);
        const auto parameters = declaredFields(*original, ModelFieldKind::PARAMETER);
        for (const auto* field : parameters) {
            changeParameter(*original, *field);
        }
        std::unique_ptr<CoreObject> copy;
        ASSERT_NO_THROW(copy.reset(original->clone()));
        ASSERT_NE(copy, nullptr);
        ASSERT_EQ(modelTypeName(*copy), modelTypeName(*original));
        for (const auto* field : parameters) {
            const auto expected = numericValue(*field, *original);
            if (expected) {
                EXPECT_EQ(numericValue(*field, *copy), expected) << "parameter " << field->name();
            }
        }
        for (const auto* field : declaredFields(*original, ModelFieldKind::FLAG)) {
            EXPECT_EQ(std::get<bool>(field->value(*copy)), std::get<bool>(field->value(*original)))
                << "flag " << field->name();
        }
        ++checkedModels;
    });
    EXPECT_GT(checkedModels, 150);
}

TEST(ParameterConsistencyTests, ExplicitUnitsMatchNativeValues)
{
    const std::vector<UnitCase> cases{
        {units::second, units::ms, 0.05, 50.0},
        {units::puMW, units::MW, 0.25, 50.0},
        {units::puHz, units::Hz, 0.001, 0.05},
        {units::deg, units::rad, 30.0, 30.0 * units::convert(units::deg, units::rad)},
        {units::rad, units::deg, 0.5, 0.5 * units::convert(units::rad, units::deg)},
        {units::MW, units::kW, 2.0, 2000.0},
        {units::Hz,
         units::rad / units::second,
         50.0,
         50.0 * units::convert(units::Hz, units::rad / units::second)}};
    int checkedParameters = 0;
    forEachModel([&](const std::string& component, const std::string& type) {
        SCOPED_TRACE(component + "/" + type);
        const auto prototype = createModel(component, type);
        for (const auto* field : declaredFields(*prototype, ModelFieldKind::PARAMETER)) {
            for (const auto& unitCase : cases) {
                if (field->unitType() != unitCase.storage) {
                    continue;
                }
                for (const auto& alias : field->names()) {
                    const auto native = createModel(component, type);
                    const auto converted = createModel(component, type);
                    for (auto* model : {native.get(), converted.get()}) {
                        (void)trySetValue(*model, "basepower", testBasePower, units::MW);
                        (void)trySetValue(*model, "basefrequency", testBaseFrequency, units::Hz);
                    }
                    if (!trySetValue(*native, alias, unitCase.nativeValue)) {
                        continue;
                    }
                    SCOPED_TRACE(std::format("parameter {}", alias));
                    EXPECT_NO_THROW(
                        converted->set(alias, unitCase.suppliedValue, unitCase.supplied));
                    const auto expected = numericValue(*field, *native);
                    const auto actual = numericValue(*field, *converted);
                    ASSERT_TRUE(expected && actual);
                    EXPECT_NEAR(*actual, *expected, 1e-7 * std::max(1.0, std::abs(*expected)));
                    EXPECT_NEAR(converted->get(alias, unitCase.supplied),
                                native->get(alias, unitCase.supplied),
                                1e-6 * std::abs(unitCase.suppliedValue));
                    if (std::abs(*expected - unitCase.nativeValue) < 1e-9) {
                        EXPECT_NEAR(native->get(alias, unitCase.supplied),
                                    unitCase.suppliedValue,
                                    1e-6 * std::abs(unitCase.suppliedValue));
                    }
                    ++checkedParameters;
                }
            }
        }
    });
    EXPECT_GT(checkedParameters, 200);
}

TEST(ParameterConsistencyTests, TimeConstantsDeclareTimeUnits)
{
    forEachModel([](const std::string& component, const std::string& type) {
        const auto model = createModel(component, type);
        for (const auto kind : {ModelFieldKind::PARAMETER, ModelFieldKind::COMMAND}) {
            for (const auto* field : declaredFields(*model, kind)) {
                std::string description{field->description()};
                std::ranges::transform(description, description.begin(), [](unsigned char letter) {
                    return static_cast<char>(std::tolower(letter));
                });
                if (description.find("time constant") != std::string::npos) {
                    EXPECT_TRUE(field->unitType().has_same_base(units::second.base_units()))
                        << component << "/" << type << " " << field->name();
                }
            }
        }
    });
}

TEST(ParameterConsistencyTests, GovernorGateLimitsUseSystemBase)
{
    const auto governor = createModel("governor", "hygov");
    ASSERT_NE(governor, nullptr);
    governor->set("basepower", testBasePower, units::MW);
    governor->set("pmax", 150.0, units::MW);
    governor->set("gmin", 20.0, units::MW);
    EXPECT_NEAR(governor->get("gmax"), 0.75, 1e-12);
    EXPECT_NEAR(governor->get("pmin"), 0.1, 1e-12);
    EXPECT_NEAR(governor->get("gmax", units::MW), 150.0, 1e-9);
}

TEST(ParameterConsistencyTests, SaturationPointsRejectNonFiniteValues)
{
    for (const std::string type : {"type1", "dc1a", "dc2a"}) {
        SCOPED_TRACE(type);
        const auto exciter = createModel("exciter", type);
        ASSERT_NE(exciter, nullptr);
        for (const std::string name : {"e1", "se1", "e2", "se2"}) {
            EXPECT_THROW(exciter->set(name, std::numeric_limits<double>::quiet_NaN()),
                         InvalidParameterValue);
        }
        exciter->set("e1", 2.5);
        EXPECT_DOUBLE_EQ(exciter->get("e1"), 2.5);
    }
}

TEST(ParameterConsistencyTests, ExcitersRejectInvalidTimeConstantsAtInitialization)
{
    const std::vector<std::pair<std::string, std::vector<std::string>>> cases{
        {"type1", {"ka", "ta", "te", "tf"}},
        {"type2", {"ka", "ta", "te", "tf", "tf2"}},
        {"dc1a", {"ka", "ta", "te", "tf", "tb"}},
        {"dc2a", {"ka", "ta", "te", "tf", "tb"}}};
    for (const auto& [type, names] : cases) {
        for (const auto& name : names) {
            SCOPED_TRACE(std::format("{} {}", type, name));
            const auto model = createModel("exciter", type);
            auto* exciter = dynamic_cast<Exciter*>(model.get());
            ASSERT_NE(exciter, nullptr);
            // Either the setter or the coupled check at initialization must reject zero.
            EXPECT_THROW(
                {
                    exciter->set(name, 0.0);
                    exciter->dynInitializeA(timeZero, 0);
                    IOdata fieldSet(8, 0.0);
                    exciter->dynInitializeB(IOdata(8, 1.0), {1.0}, fieldSet);
                },
                InvalidParameterValue);
        }
    }
}

TEST(ParameterConsistencyTests, ThreeWindingCloneKeepsWindingData)
{
    links::ThreeWindingTransformer original;
    for (index_t winding = 1; winding <= 3; ++winding) {
        original.setWindingImpedance(winding, 0.01 * winding, 0.1 * winding);
        original.setWindingTap(winding, 1.0 + (0.01 * winding), 0.02 * winding);
    }
    const std::unique_ptr<CoreObject> copy(original.clone());
    ASSERT_NE(copy, nullptr);
    for (index_t winding = 0; winding < 3; ++winding) {
        const auto* expected = original.getSubObject("link", winding);
        const auto* actual = copy->getSubObject("link", winding);
        ASSERT_NE(expected, nullptr);
        ASSERT_NE(actual, nullptr);
        EXPECT_NE(actual, expected);
        for (const std::string name : {"r", "x", "tap", "tapangle"}) {
            EXPECT_DOUBLE_EQ(actual->get(name), expected->get(name)) << name << " " << winding;
        }
    }
    EXPECT_DOUBLE_EQ(copy->getSubObject("link", 1)->get("x"), 0.2);
}

TEST(ParameterConsistencyTests, CloningOntoGeneratorReplacesMismatchedControllers)
{
    const auto addModel =
        [](CoreObject& generator, const std::string& component, const std::string& type) {
            auto model = createModel(component, type);
            auto* added = model.get();
            generator.add(model.release());
            return added;
        };
    DynamicGenerator original("original");
    addModel(original, "genmodel", "4");
    addModel(original, "exciter", "type1")->set("ka", 37.0);
    addModel(original, "governor", "tgov1")->set("r", 0.0375);

    DynamicGenerator target("target");
    addModel(target, "genmodel", "4");
    addModel(target, "exciter", "dc1a");
    addModel(target, "governor", "hygov");

    ASSERT_EQ(original.clone(&target), &target);
    ASSERT_EQ(target.getSubObjects().size(), original.getSubObjects().size());
    for (const std::string component : {"genmodel", "exciter", "governor"}) {
        const auto* expected = original.find(component);
        const auto* actual = target.find(component);
        ASSERT_NE(expected, nullptr) << component;
        ASSERT_NE(actual, nullptr) << component;
        EXPECT_NE(actual, expected) << component;
        EXPECT_EQ(modelTypeName(*actual), modelTypeName(*expected)) << component;
    }
    EXPECT_DOUBLE_EQ(target.find("exciter")->get("ka"), 37.0);
    EXPECT_DOUBLE_EQ(target.find("governor")->get("r"), 0.0375);
}

TEST(ParameterConsistencyTests, CloningMatchesSubObjectsByType)
{
    /** Minimal container whose sub-objects have no assigned location. */
    class Container final: public GridComponent {
      public:
        using GridComponent::add;
        using GridComponent::GridComponent;
        void add(CoreObject* obj) override { addSubObject(dynamic_cast<GridComponent*>(obj)); }
    };
    Container original("original");
    original.add(new blocks::ControlBlock(0.25, 0.125, "control"));
    original.add(new GridBlock(3.0, "gain"));
    Container target("target");
    auto* gain = new GridBlock(1.0, "existing");
    target.add(gain);

    ASSERT_EQ(original.clone(&target), &target);
    // The gain block is updated in place and the missing control block is added.
    const auto subObjects = target.getSubObjects();
    ASSERT_EQ(subObjects.size(), 2U);
    EXPECT_EQ(subObjects[0], gain);
    EXPECT_DOUBLE_EQ(gain->get("k"), 3.0);
    EXPECT_EQ(modelTypeName(*subObjects[1]), typeid(blocks::ControlBlock).name());
    EXPECT_DOUBLE_EQ(subObjects[1]->get("t1"), 0.25);

    // A second pass finds every sub-object, so nothing is duplicated.
    original.clone(&target);
    EXPECT_EQ(target.getSubObjects().size(), 2U);
}

TEST(ParameterConsistencyTests, NamedModelsKeepTheirName)
{
    const auto factory = CoreObjectFactory::instance();
    for (const auto& [component, type] :
         std::vector<std::pair<std::string, std::string>>{{"block", "function"},
                                                          {"source", "file"},
                                                          {"link", "basic"}}) {
        SCOPED_TRACE(component + "/" + type);
        std::unique_ptr<CoreObject> named;
        ASSERT_NO_THROW(named.reset(factory->createObject(component, type, "chosen_name")));
        ASSERT_NE(named, nullptr);
        EXPECT_EQ(named->getName(), "chosen_name");
        const std::unique_ptr<CoreObject> copy(named->clone());
        ASSERT_NE(copy, nullptr);
        EXPECT_EQ(copy->getName(), "chosen_name");
    }
}
