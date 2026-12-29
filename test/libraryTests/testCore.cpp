/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../gtestHelper.h"
#include "core/CoreExceptions.h"
#include "core/CoreObjectList.h"
#include "core/CoreProperties.hpp"
#include "core/ModelDescription.h"
#include "core/ObjectFactory.hpp"
#include "core/PropertyBuffer.h"
#include "griddyn/Governor.h"
#include "griddyn/GridComponent.h"
#include "griddyn/OffsetTable.h"
#include "griddyn/exciters/ExciterIEEEtype1.h"
#include "griddyn/genmodels/GenModel4.h"
#include "griddyn/loads/FileLoad.h"
#include "griddyn/loads/SourceLoad.h"
#include "griddyn/loads/ZipLoad.h"
#include <algorithm>
#include <bitset>
#include <cstddef>
#include <cstdint>
#include <future>
#include <gtest/gtest.h>
#include <iostream>
#include <latch>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <type_traits>
#include <typeindex>
#include <variant>

// test case for CoreObject object

using namespace griddyn;

TEST(OffsetTableTests, LoadsAndInvalidatesIndependentSolverModes)
{
    OffsetTable table;
    auto algebraic = cPflowSolverMode;
    algebraic.offsetIndex = 6;
    auto dynamic = cDaeSolverMode;
    dynamic.offsetIndex = 10;
    EXPECT_FALSE(table.isLoaded(dynamic));
    table.setDiffOffset(12, dynamic);
    table.setAlgOffset(5, dynamic);
    table.setVOffset(2, algebraic);
    table.setAOffset(3, algebraic);
    table.setAlgOffset(4, algebraic);
    table.setRootOffset(7, dynamic);
    EXPECT_EQ(table.getDiffOffset(dynamic), 12);
    EXPECT_EQ(table.getVOffset(algebraic), 2);
    EXPECT_EQ(table.getAOffset(algebraic), 3);
    EXPECT_EQ(table.getRootOffset(dynamic), 7);

    table.local().local.algSize = 2;
    table.local().local.diffSize = 3;
    table.local().local.algRoots = 1;
    table.local().local.diffRoots = 2;
    table.local().local.jacSize = 8;
    table.localUpdateAll();
    EXPECT_TRUE(table.isLoaded(dynamic));
    EXPECT_TRUE(table.isLoaded(algebraic));
    EXPECT_EQ(table.getOffsets(dynamic).total.diffSize, 3);
    EXPECT_EQ(table.find(dynamic).offsetIndex, dynamic.offsetIndex);
    auto unmatched = dynamic;
    unmatched.extended_state = true;
    EXPECT_EQ(table.find(unmatched).offsetIndex, kNullLocation);
    unmatched = dynamic;
    unmatched.approx.set(ApproxKey::DECOUPLED);
    EXPECT_EQ(table.find(unmatched).offsetIndex, kNullLocation);
    Lp locations;
    table.getLocations(dynamic, &locations);
    EXPECT_EQ(locations.algOffset, 5);
    EXPECT_EQ(locations.diffOffset, 12);
    EXPECT_EQ(table.maxIndex(dynamic), 15);

    table.stateUnload(true);
    EXPECT_FALSE(table.isStateCountLoaded(dynamic));
    EXPECT_TRUE(table.isStateCountLoaded(algebraic));
    table.local().local.algRoots = 4;
    table.local().local.jacSize = 10;
    table.localUpdateAll(true);
    EXPECT_EQ(table.getOffsets(dynamic).total.algRoots, 4);
    EXPECT_EQ(table.getOffsets(dynamic).total.jacSize, 10);
    EXPECT_EQ(table.getOffsets(algebraic).total.algRoots, 1);
    table.rootUnload(true);
    EXPECT_FALSE(table.isRootCountLoaded(dynamic));
    EXPECT_TRUE(table.isRootCountLoaded(algebraic));
    table.jacobianUnload(true);
    EXPECT_FALSE(table.isJacobianCountLoaded(dynamic));
    EXPECT_TRUE(table.isJacobianCountLoaded(algebraic));
    table.stateUnload(false);
    EXPECT_FALSE(table.isStateCountLoaded(algebraic));
}

namespace {
class ComponentFactoryProbe final: public ObjectFactory {
  public:
    ComponentFactoryProbe(std::string_view typeName, std::string_view defaultObjectName):
        ObjectFactory("coverage_test", typeName), mDefaultObjectName(defaultObjectName)
    {
    }

    CoreObject* makeObject() override { return new CoreObject(mDefaultObjectName); }

    CoreObject* makeObject(std::string_view objectName) override
    {
        return new CoreObject(objectName);
    }

  private:
    std::string mDefaultObjectName;
};
}  // namespace

TEST(CoreTests, GridComponentOperationFlags)
{
    GridComponent component("flags");
    EXPECT_FALSE(component.getFlag("roots"));
    EXPECT_FALSE(component.getFlag("constraints"));
    EXPECT_FALSE(component.getFlag("unknown"));
    EXPECT_TRUE(component.getFlag("enabled"));
    EXPECT_FALSE(component.getFlag("pflow_initialized"));

    component.setFlag("use_bus_frequency", true);
    EXPECT_TRUE(component.getFlag("use_bus_frequency"));
    EXPECT_TRUE(component.checkFlag(USES_BUS_FREQUENCY));
    component.setFlag("use_bus_frequency", false);
    EXPECT_FALSE(component.getFlag("use_bus_frequency"));
    component.setFlag("error", true);
    EXPECT_TRUE(component.getFlag("error"));
    component.setFlag("error", false);
    EXPECT_FALSE(component.getFlag("error"));

    component.setFlag("connected", false);
    EXPECT_FALSE(component.isConnected());
    EXPECT_TRUE(component.getFlag("disconnected"));
    component.setFlag("disconnected", false);
    EXPECT_TRUE(component.isConnected());
    EXPECT_FALSE(component.getFlag("disconnected"));

    component.pFlowInitializeA(0.0, 0);
    component.pFlowInitializeB();
    EXPECT_TRUE(component.getFlag("pflow_initialized"));
    EXPECT_TRUE(component.getFlag("powerflow_initialized"));
    component.setFlag("SAMPLED_ONLY", true);
    EXPECT_TRUE(component.getFlag("sampled_only"));
    EXPECT_TRUE(component.getFlag("no_dynamics"));
    component.setFlag("SAMPLED_ONLY", false);
    EXPECT_FALSE(component.getFlag("sampled_only"));
}

TEST(CoreTests, ComponentPathsRouteParametersAndFlagsWithUnits)
{
    GridComponent parent("parent");
    auto* child = new ZipLoad("child");
    parent.addSubObject(child);
    parent.set("basepower", 200.0, units::MW);
    parent.set("child:p(MW)", 50.0);
    parent.set("child:q", 10.0, units::MW);
    EXPECT_NEAR(child->get("p"), 0.25, 1e-12);
    EXPECT_NEAR(child->get("q"), 0.05, 1e-12);
    EXPECT_NEAR(parent.get("child:p(MW)"), 50.0, 1e-12);
    EXPECT_NEAR(parent.get("child:q", units::MW), 10.0, 1e-12);
    parent.set("child:status", "disabled");
    EXPECT_FALSE(child->isEnabled());
    parent.setFlag("child:connected", false);
    EXPECT_FALSE(child->isConnected());
    parent.setFlag("child:connected", true);
    EXPECT_TRUE(child->isConnected());
    parent.set("child:status", "enabled");
    EXPECT_TRUE(child->isEnabled());
    EXPECT_THROW(parent.set("absent:p", 0.2), UnrecognizedParameter);
    EXPECT_THROW(parent.set("absent:status", "disabled"), UnrecognizedParameter);
    EXPECT_THROW(parent.setFlag("absent:connected", false), UnrecognizedParameter);
    EXPECT_THROW(parent.get("absent:p"), UnrecognizedParameter);
    EXPECT_EQ(parent.get("subobjectcount"), 1.0);
    child->parentSetFlag(SEPARATE_PROCESSING, true, &parent);
    EXPECT_TRUE(child->getFlag("separate_processing"));
    GridComponent other;
    child->parentSetFlag(SEPARATE_PROCESSING, false, &other);
    EXPECT_TRUE(child->getFlag("separate_processing"));
    child->parentSetFlag(SEPARATE_PROCESSING, false, &parent);
    EXPECT_FALSE(child->getFlag("separate_processing"));
}

TEST(CoreTests, CoreObject)
{
    auto* obj1 = new CoreObject();
    auto* obj2 = new CoreObject();

    EXPECT_EQ(obj1->getName().compare("object_" + std::to_string(obj1->getID())), 0);

    // check to make sure the object m_oid counter is working

    EXPECT_GT(obj2->getID(), obj1->getID());
    // check if the name setting is working
    std::string name1 = "test_object";
    obj1->setName(name1);
    EXPECT_EQ(obj1->getName().compare(name1), 0);

    obj1->setName("test_object");
    EXPECT_EQ(obj1->getName().compare("test_object"), 0);

    double ntime = 1;
    obj1->set("nextupdatetime", ntime);
    EXPECT_DOUBLE_EQ(double(obj1->getNextUpdateTime()), ntime);

    // use alternative form for set
    obj2->set("nextupdatetime", 0.1);
    EXPECT_DOUBLE_EQ(double(obj2->getNextUpdateTime()), 0.1);

    EXPECT_TRUE(compareUpdates(obj2, obj1));

    CoreObject* obj3 = nullptr;
    obj3 = obj1->clone(obj3);

    // check the copy constructor
    EXPECT_DOUBLE_EQ(double(obj3->getNextUpdateTime()), ntime);
    EXPECT_EQ(obj3->getName().compare("test_object"), 0);
    EXPECT_TRUE(obj3->isRoot());

    ntime = 3;
    obj1->set("nextupdatetime", ntime);
    obj3 = obj1->clone(obj3);
    EXPECT_DOUBLE_EQ(double(obj3->getNextUpdateTime()), ntime);
    EXPECT_EQ(obj3->getName(), "test_object");
    // check the parameter not found function
    EXPECT_THROW(obj3->set("bob", 0.5), UnrecognizedParameter);
    delete obj1;
    delete obj2;
    delete obj3;
}

TEST(CoreTests, ClonesDescriptionWhileOtherObjectsSetDescriptions)
{
    CoreObject source("description source");
    source.setDescription("original description");
    auto writesStarted = std::latch{2};
    auto writer = std::async(std::launch::async, [&writesStarted] {
        writesStarted.arrive_and_wait();
        for (int iteration = 0; iteration < 256; ++iteration) {
            CoreObject other("description writer");
            other.setDescription("another description");
        }
    });

    writesStarted.arrive_and_wait();
    for (int iteration = 0; iteration < 256; ++iteration) {
        const std::unique_ptr<CoreObject> clone(source.clone());
        EXPECT_EQ(clone->getDescription(), "original description");
    }
    writer.get();
}

TEST(CoreTests, CoreObjectPropertyStoresAndClearsValues)
{
    CoreObject object("property owner");
    CoreObjectProperty<std::string> properties("custom property");
    properties.set(&object, "custom value");
    EXPECT_EQ(properties.query(&object), "custom value");
    properties.clearProperty(&object);
    EXPECT_TRUE(properties.query(&object).empty());
}

TEST(CoreTests, BaseCoreObjectHandlesUnsupportedChildOperations)
{
    CoreObject parent("parent");
    CoreObject child("child");

    EXPECT_THROW(parent.add(&child), ObjectAddFailure);
    EXPECT_THROW(parent.remove(&child), ObjectRemoveFailure);
    EXPECT_NO_THROW(parent.add(nullptr));
    EXPECT_NO_THROW(parent.remove(nullptr));
    EXPECT_EQ(parent.getSubObject("any", 0), nullptr);
    EXPECT_EQ(parent.findByUserID("any", parent.getUserID()), &parent);
    EXPECT_EQ(parent.findByUserID("any", parent.getUserID() + 1), nullptr);
    EXPECT_TRUE(parent.isCloneable());

    const auto originalID = parent.getID();
    parent.makeNewOID();
    EXPECT_GT(parent.getID(), originalID);
}

TEST(CoreTests, CoreObjectListMaintainsNameAndUserIDIndexes)
{
    CoreObjectList objects;
    CoreObject alpha("alpha");
    CoreObject beta("beta");
    alpha.set("id", 7.0);
    beta.set("id", 7.0);

    EXPECT_FALSE(objects.insert(nullptr));
    ASSERT_TRUE(objects.insert(&alpha));
    EXPECT_FALSE(objects.insert(&alpha));

    CoreObject duplicateName("alpha");
    EXPECT_FALSE(objects.insert(&duplicateName));
    ASSERT_TRUE(objects.insert(&beta));
    EXPECT_EQ(objects.size(), 2);
    EXPECT_EQ(objects.find("alpha"), &alpha);
    EXPECT_EQ(objects.find("beta"), &beta);
    auto matches = objects.find(7);
    ASSERT_EQ(matches.size(), 2U);
    EXPECT_NE(std::find(matches.begin(), matches.end(), &alpha), matches.end());
    EXPECT_NE(std::find(matches.begin(), matches.end(), &beta), matches.end());

    alpha.setName("renamed");
    alpha.set("id", 9.0);
    objects.updateObject(&alpha);
    EXPECT_EQ(objects.find("alpha"), nullptr);
    EXPECT_EQ(objects.find("renamed"), &alpha);
    EXPECT_EQ(objects.find(7), (std::vector<CoreObject*>{&beta}));
    EXPECT_EQ(objects.find(9), (std::vector<CoreObject*>{&alpha}));

    CoreObject replacement("beta");
    replacement.set("id", 11.0);
    ASSERT_TRUE(objects.insert(&replacement, true));
    EXPECT_EQ(objects.find("beta"), &replacement);
    EXPECT_TRUE(objects.find(7).empty());
    EXPECT_EQ(objects.find(11), (std::vector<CoreObject*>{&replacement}));
    EXPECT_FALSE(objects.isMember(&beta));
    EXPECT_TRUE(objects.isMember(&replacement));

    EXPECT_FALSE(objects.remove(static_cast<CoreObject*>(nullptr)));
    EXPECT_FALSE(objects.remove("missing"));
    EXPECT_TRUE(objects.remove(&replacement));
    EXPECT_FALSE(objects.remove(&replacement));
    EXPECT_FALSE(objects.remove("beta"));
    EXPECT_TRUE(objects.remove("renamed"));
    EXPECT_EQ(objects.size(), 0);
}

TEST(CoreTests, ComponentFactoryDispatchesAndFallsBackToItsDefault)
{
    ComponentFactory factory("coverage_test");
    ComponentFactoryProbe alpha("alpha", "alpha_default");
    ComponentFactoryProbe beta("beta", "beta_default");
    ComponentFactoryProbe replacementAlpha("alpha", "replacement_default");

    EXPECT_EQ(factory.makeObject(), nullptr);
    EXPECT_EQ(factory.makeObject("unknown"), nullptr);
    EXPECT_FALSE(factory.isValidType("alpha"));

    factory.registerFactory(&alpha);
    factory.registerFactory("beta", &beta);
    EXPECT_TRUE(factory.isValidType("alpha"));
    EXPECT_TRUE(factory.isValidType("beta"));
    EXPECT_FALSE(factory.isValidType("unknown"));
    EXPECT_EQ(factory.getFactory("unknown"), nullptr);
    EXPECT_EQ(factory.getTypeNames(), (stringVec{"alpha", "beta"}));

    std::unique_ptr<CoreObject> namedAlpha(factory.makeObject("alpha"));
    ASSERT_NE(namedAlpha, nullptr);
    EXPECT_EQ(namedAlpha->getName(), "alpha_default");
    std::unique_ptr<CoreObject> explicitlyNamed(factory.makeObject("alpha", "named"));
    ASSERT_NE(explicitlyNamed, nullptr);
    EXPECT_EQ(explicitlyNamed->getName(), "named");

    factory.setDefault("unknown");
    EXPECT_EQ(factory.makeObject(), nullptr);
    factory.setDefault("beta");
    std::unique_ptr<CoreObject> defaultObject(factory.makeObject());
    ASSERT_NE(defaultObject, nullptr);
    EXPECT_EQ(defaultObject->getName(), "beta_default");
    std::unique_ptr<CoreObject> fallbackObject(factory.makeObject("unknown"));
    ASSERT_NE(fallbackObject, nullptr);
    EXPECT_EQ(fallbackObject->getName(), "beta_default");
    std::unique_ptr<CoreObject> fallbackNamed(factory.makeObject("unknown", "fallback_named"));
    ASSERT_NE(fallbackNamed, nullptr);
    EXPECT_EQ(fallbackNamed->getName(), "fallback_named");
    EXPECT_EQ(factory.getFactory(""), &beta);

    factory.registerFactory("alpha", &replacementAlpha);
    std::unique_ptr<CoreObject> replacedObject(factory.makeObject("alpha"));
    ASSERT_NE(replacedObject, nullptr);
    EXPECT_EQ(replacedObject->getName(), "replacement_default");

    factory.setDefault("");
    EXPECT_EQ(factory.makeObject(), nullptr);
    EXPECT_EQ(factory.makeObject("unknown"), nullptr);
    alpha.prepObjects(2, nullptr);
    EXPECT_EQ(alpha.remainingPrepped(), 0);
}

TEST(CoreTests, PropertyBufferAppliesAllPropertyTypesThroughSharedPointers)
{
    PropertyBuffer properties;
    properties.set("name", "buffered object");
    properties.set("nextupdatetime", 0.25);
    properties.set("nextupdatetime", 500.0, units::ms);
    properties.set("id", 17);
    properties.setFlag("enabled", false);
    properties.set("description", "configured before construction");

    auto target = std::make_shared<CoreObject>();
    properties.apply(target);

    EXPECT_EQ(target->getName(), "buffered object");
    EXPECT_NEAR(target->getNextUpdateTime(), 0.5, 1.0e-7);
    EXPECT_EQ(target->getUserID(), 17);
    EXPECT_FALSE(target->isEnabled());
    EXPECT_EQ(target->getDescription(), "configured before construction");
}

TEST(CoreTests, PropertyBufferRemovesAllMatchingEntriesAndCanBeCleared)
{
    PropertyBuffer properties;
    EXPECT_TRUE(properties.empty());
    properties.set("id", 17);
    properties.set("id", 29);
    properties.set("name", "kept");
    properties.remove("id");

    CoreObject target;
    properties.apply(&target);
    EXPECT_EQ(target.getUserID(), 0);
    EXPECT_EQ(target.getName(), "kept");

    properties.clear();
    EXPECT_TRUE(properties.empty());
}

TEST(CoreTests, PropertyBufferAppliesUnitsThroughCoreObjectPointerOverload)
{
    PropertyBuffer properties;
    properties.set("nextupdatetime", 250.0, units::ms);

    CoreObject target;
    properties.apply(&target);

    EXPECT_NEAR(target.getNextUpdateTime(), 0.25, 1.0e-7);
}

// testcase for GenModel Object
TEST(CoreTests, GenModel)
{
    auto* machine = new genmodels::GenModel4();
    const auto machineId = machine->getID();
    EXPECT_EQ(machine->getName().compare("genModel4_" + std::to_string(machineId)), 0);
    std::string temp1 = "gen_model 5";
    machine->setName(temp1);
    EXPECT_EQ(machine->getName().compare(temp1), 0);

    machine->setName("namebbghs");
    EXPECT_EQ(machine->getName().compare("namebbghs"), 0);
    machine->dynInitializeA(timeZero, 0);
    EXPECT_EQ(machine->stateSize(cLocalSolverMode), 6_cnt);
    machine->set("h", 4.5);
    machine->setOffset(0, cLocalSolverMode);
    EXPECT_EQ(machine->findIndex("freq", cLocalSolverMode), static_cast<index_t>(3));
    delete machine;
}

TEST(CoreTests, Exciter)
{
    Exciter* exciter = new exciters::ExciterIEEEtype1();
    std::string temp1 = "exciter 2";
    exciter->setName(temp1);
    EXPECT_EQ(exciter->getName().compare(temp1), 0);
    exciter->dynInitializeA(0.0, 0);
    EXPECT_EQ(exciter->stateSize(cLocalSolverMode), 3_ind);
    exciter->set("tf", 4.5);
    exciter->setOffset(0, cLocalSolverMode);
    EXPECT_EQ(exciter->findIndex("vr", cLocalSolverMode), static_cast<index_t>(1));
    delete exciter;
}

TEST(CoreTests, Governor)
{
    auto* gov = new Governor();
    std::string temp1 = "gov 2";
    gov->set("name", temp1);
    EXPECT_EQ(gov->getName().compare(temp1), 0);
    gov->dynInitializeA(timeZero, 0);
    EXPECT_EQ(gov->stateSize(cLocalSolverMode), 4_cnt);
    gov->set("t1", 4.5);
    gov->setOffset(0, cLocalSolverMode);
    EXPECT_EQ(gov->findIndex("pm", cLocalSolverMode), static_cast<index_t>(0));
    delete gov;
}

TEST(CoreTests, UnitFunctions)
{
    using namespace units;
    // units_t u1;
    // units_t u2;
    double val1;
    double basepower = 100;
    //  double basevoltage = 10;
    // power conversions
    val1 = convert(100.0, MW, kW);
    EXPECT_NEAR(val1, 100000, 100000 * 1e-6);
    val1 = convert(100.0, MW, W);
    EXPECT_NEAR(val1, 100000000, 100000000 * 1e-6);
    val1 = convert(1000000.0, W, MW);
    EXPECT_NEAR(val1, 1, 1e-6);
    val1 = convert(100000.0, kW, MW);
    EXPECT_NEAR(val1, 100, 100 * 1e-6);
    val1 = convert(100000.0, kW, puMW, basepower);
    EXPECT_NEAR(val1, 1, 1e-6);
    // angle conversions
    val1 = convert(10, deg, rad);
    EXPECT_NEAR(val1, 0.17453292, 0.17453292 * 1e-6);
    val1 = convert(0.17453292, rad, deg);
    EXPECT_NEAR(val1, 10, 10 * 1e-6);
    // pu conversions
    val1 = convert(1.0, puOhm, ohm, 0.1, 0.6);
    EXPECT_NEAR(val1, 3.600, 3.600 * 1e-5);
    val1 = convert(1.0, puA, A, 100000.0, 600.0);
    EXPECT_NEAR(val1, 166.6666666, 166.6666666 * 1e-4);
}

TEST(CoreTests, ObjectFactory)
{
    auto cof = CoreObjectFactory::instance();
    CoreObject* obj = cof->createObject("load", "basic");
    auto* load = dynamic_cast<ZipLoad*>(obj);
    EXPECT_NE(load, nullptr);
    delete load;
    auto gsL = dynamic_cast<loads::SourceLoad*>(cof->createObject("load", "sine"));
    EXPECT_NE(gsL, nullptr);
    delete gsL;

    obj = cof->createObject("load");
    load = dynamic_cast<ZipLoad*>(obj);
    EXPECT_NE(load, nullptr);
    delete load;
}

TEST(CoreTests, GridDynTime)
{
    const CoreTime time(34.123141512);

    auto dval = static_cast<double>(time);
    EXPECT_NEAR(dval, 34.123141512, 34.123141512 * 1e-9);

    CoreTime rt2(-2.3);

    auto dval2 = static_cast<double>(rt2);
    EXPECT_NEAR(dval2, -2.3, 2.3e-9);

    CoreTime rt3(-1.0);

    auto dval3 = static_cast<double>(rt3);
    EXPECT_NEAR(dval3, -1.0, 1e-9);
}

TEST(CoreTests, RegisteredModelsRoundTripEveryDeclaredLocalStateField)
{
    auto factory = CoreObjectFactory::instance();
    std::set<std::type_index> tested;
    std::set<std::string> missingDescriptions;
    std::size_t fieldsTested = 0;
    for (const auto& category : factory->getFactoryNames()) {
        for (const auto& type : factory->getTypeNames(category)) {
            auto modelName = category;
            modelName.append("/").append(type);
            SCOPED_TRACE(modelName);
            std::unique_ptr<CoreObject> model(factory->createObject(category, type));
            ASSERT_NE(model, nullptr);
            const auto& description = model->getModelDescription();
            const auto& object = *model;
            if (!tested.insert(typeid(object)).second) {
                continue;
            }
            if (!description.describesExactType(object)) {
                missingDescriptions.insert(modelName);
                continue;
            }

            auto snapshot = ModelFieldSnapshot::capture(object, FieldSnapshotLevel::LOCAL_STATE);
            std::size_t fieldCount = 0;
            for (const auto* table = &description; table != nullptr; table = table->parent()) {
                for (const auto& field : table->fields()) {
                    if (field.kind() == ModelFieldKind::LOCAL_STATE) {
                        ++fieldCount;
                    }
                }
            }
            ASSERT_EQ(snapshot.mFields.size(), fieldCount);
            for (auto& entry : snapshot.mFields) {
                SCOPED_TRACE(entry.mDeclaringClass + "::" + entry.mName);
                const auto* owner = &description;
                while (owner != nullptr && owner->name() != entry.mDeclaringClass) {
                    owner = owner->parent();
                }
                ASSERT_NE(owner, nullptr);
                const auto* field = owner->findLocal(entry.mName);
                ASSERT_NE(field, nullptr);
                ASSERT_EQ(field->kind(), ModelFieldKind::LOCAL_STATE);
                entry.mValue = std::visit(
                    [](const auto& value) -> ModelFieldValue {
                        using Value = std::decay_t<decltype(value)>;
                        if constexpr (std::is_same_v<Value, CoreTime>) {
                            return value == timeOneSecond ? timeZero : timeOneSecond;
                        } else if constexpr (std::is_same_v<Value, bool>) {
                            return !value;
                        } else if constexpr (std::is_arithmetic_v<Value>) {
                            return value == Value{1} ? Value{0} : Value{1};
                        } else if constexpr (std::is_same_v<Value, std::string>) {
                            return value + " changed";
                        } else if constexpr (std::is_same_v<Value, std::bitset<64>>) {
                            return ~value;
                        } else {
                            auto copy = value;
                            for (auto& element : copy) {
                                element = element == 1.0 ? 0.0 : 1.0;
                            }
                            return copy;
                        }
                    },
                    entry.mValue);
                ++fieldsTested;
            }
            model->CoreObject::disable();
            snapshot.restore(*model);
            EXPECT_FALSE(model->isEnabled());
            const auto actual =
                ModelFieldSnapshot::capture(*model, FieldSnapshotLevel::LOCAL_STATE);
            ASSERT_EQ(actual.mFields.size(), snapshot.mFields.size());
            for (std::size_t ii = 0; ii < snapshot.mFields.size(); ++ii) {
                const auto& expected = snapshot.mFields[ii];
                SCOPED_TRACE(expected.mDeclaringClass + "::" + expected.mName);
                EXPECT_EQ(actual.mFields[ii].mDeclaringClass, expected.mDeclaringClass);
                EXPECT_EQ(actual.mFields[ii].mName, expected.mName);
                EXPECT_EQ(actual.mFields[ii].mValue, expected.mValue);
            }
        }
    }
    EXPECT_GT(tested.size(), 80U);
    EXPECT_GT(fieldsTested, 100U);
    RecordProperty("model_types", static_cast<int>(tested.size()));
    RecordProperty("local_state_fields", static_cast<int>(fieldsTested));
    EXPECT_TRUE(missingDescriptions.empty()) << ::testing::PrintToString(missingDescriptions);
}

/** Exercise construction, access, and cloning for factory-registered objects. */
TEST(CoreTests, ObjectProbe)
{
    auto cof = CoreObjectFactory::instance();
    auto componentList = cof->getFactoryNames();
    for (auto& comp : componentList) {
        auto componentFactory = cof->getFactory(comp);
        auto typeList = componentFactory->getTypeNames();
        for (auto& type : typeList) {
            auto* obj = componentFactory->makeObject(type);
            ASSERT_NE(obj, nullptr);
            obj->setName("bob");  // NOLINT
            EXPECT_EQ(obj->getName(), "bob");
            obj->setName(std::string());
            EXPECT_EQ(obj->getName(), "");
            obj->set("", "empty");  // this should not throw an exception
            obj->set("", 0.34, units::defunit);  // this should not throw an exception
            obj->setFlag("", false);  // This should not throw an exception
            obj->set("#unknown", "empty");  // this should not throw an exception
            obj->set("#unknown", 0.34, units::defunit);  // this should not throw an exception
            obj->setFlag("#unknown", false);  // This should not throw an exception

            if (obj->isCloneable()) {
                auto nobj = obj->clone();
                EXPECT_NE(nobj, nullptr);
                if (nobj != nullptr) {
                    auto* sameTypeObj = componentFactory->makeObject(type);
                    ASSERT_NE(sameTypeObj, nullptr);
                    auto* copiedObj = obj->clone(sameTypeObj);
                    EXPECT_NE(copiedObj, nullptr);
                    if (copiedObj != nullptr) {
                        EXPECT_EQ(typeid(*copiedObj), typeid(*obj));
                    }
                    if ((copiedObj != nullptr) && (copiedObj != sameTypeObj)) {
                        delete copiedObj;
                    }
                    delete sameTypeObj;
                    delete nobj;
                } else {
                    std::cout << "unable to clone " << comp << "::" << type << '\n';
                }
            }
            delete obj;
        }
    }
}
