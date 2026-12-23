/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "core/CoreExceptions.h"
#include "core/ModelDescription.h"
#include "griddyn/Generator.h"
#include "griddyn/Relay.h"
#include "griddyn/loads/ZipLoad.h"
#include "optimization/gridDynOpt.h"
#include "optimization/gridOptObjects.h"
#include "optimization/models/gridAreaOpt.h"
#include "optimization/models/gridBusOpt.h"
#include "optimization/models/gridGenOpt.h"
#include "optimization/models/gridLinkOpt.h"
#include "optimization/models/gridLoadOpt.h"
#include "optimization/models/gridRelayOpt.h"
#include "optimization/optObjectFactory.h"
#include "optimization/optimizerInterface.h"
#include <algorithm>
#include <array>
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <typeinfo>
#include <vector>

using namespace griddyn;

TEST(OptimizationDescriptionTests, RegistryCreatesAndAssociatesLoadAndRelayModels)
{
    auto registry = CoreOptObjectFactory::instance();
    EXPECT_TRUE(registry->isValidType("basic"));
    EXPECT_FALSE(registry->isValidType("unregistered"));
    const auto factories = registry->getFactoryNames();
    EXPECT_NE(std::find(factories.begin(), factories.end(), "basic"), factories.end());
    const auto names = registry->getObjNames("basic");
    EXPECT_NE(std::find(names.begin(), names.end(), "load"), names.end());
    EXPECT_NE(std::find(names.begin(), names.end(), "relay"), names.end());
    EXPECT_TRUE(registry->getObjNames("unregistered").empty());
    EXPECT_TRUE(registry->isValidObject("basic", "load"));
    EXPECT_FALSE(registry->isValidObject("basic", "unregistered"));
    EXPECT_FALSE(registry->isValidObject("unregistered", "load"));
    EXPECT_EQ(registry->createObject("unregistered", "load"), nullptr);
    EXPECT_EQ(registry->createObject("basic", "unregistered"), nullptr);
    EXPECT_NE(registry->getFactory("basic")->getFactory("relay"), nullptr);
    EXPECT_EQ(registry->getFactory("basic")->getFactory("unregistered"), nullptr);

    ZipLoad load("source_load");
    load.setUserID(47);
    Relay relay("source_relay");
    relay.setUserID(48);
    std::unique_ptr<GridOptObject> loadModel(registry->createObject("basic", &load));
    std::unique_ptr<GridOptObject> relayModel(registry->createObject("basic", &relay));
    ASSERT_NE(dynamic_cast<GridLoadOpt*>(loadModel.get()), nullptr);
    ASSERT_NE(dynamic_cast<GridRelayOpt*>(relayModel.get()), nullptr);
    EXPECT_EQ(loadModel->sourceObject(), &load);
    EXPECT_EQ(relayModel->sourceObject(), &relay);
    EXPECT_EQ(loadModel->getUserID(), 47);
    EXPECT_EQ(relayModel->getUserID(), 48);
    EXPECT_EQ(relayModel->find("relay"), relayModel.get());
    EXPECT_EQ(relayModel->find("missing"), nullptr);
    EXPECT_EQ(relayModel->findByUserID("relay", 48), relayModel.get());
    EXPECT_EQ(relayModel->findByUserID("relay", 47), nullptr);
    EXPECT_EQ(registry->createObject("unregistered", &load), nullptr);
    std::unique_ptr<GridOptObject> detached(registry->createObject("basic", "load"));
    ASSERT_NE(detached, nullptr);
    EXPECT_EQ(detached->sourceObject(), nullptr);
    detached->add(&load);
    EXPECT_EQ(detached->sourceObject(), &load);
    EXPECT_THROW(detached->add(&relay), UnrecognizedObjectException);
    EXPECT_THROW(relayModel->add(&load), UnrecognizedObjectException);
    for (auto* model : {loadModel.get(), relayModel.get()}) {
        std::unique_ptr<CoreObject> clone(model->clone());
        ASSERT_NE(clone, nullptr);
        const auto* cloned = clone.get();
        EXPECT_EQ(typeid(*cloned), typeid(*model));
        EXPECT_EQ(clone->getName(), model->getName());
        EXPECT_EQ(clone->getUserID(), model->getUserID());
        OptimizationMode mode{};
        for (auto linearity :
             {LinearityMode::LINEAR, LinearityMode::QUADRATIC, LinearityMode::NONLINEAR}) {
            mode.linMode = linearity;
            EXPECT_EQ(model->objSize(mode), 0);
            EXPECT_EQ(model->contObjSize(mode), 0);
            EXPECT_EQ(model->intObjSize(mode), 0);
            EXPECT_EQ(model->constraintSize(mode), 0);
        }
    }
    registry->prepObjects("basic", "load", 0, &load);
    registry->prepObjects("basic", "unregistered", 2, &load);
    registry->prepObjects("unregistered", "load", 2, &load);
}

TEST(OptimizationDescriptionTests, LoadAndRelayClonesRetainNewAndExistingAdapterNames)
{
    ZipLoad load("physical_load");
    Relay relay("physical_relay");
    GridLoadOpt loadModel(&load, "load_adapter");
    GridRelayOpt relayModel(&relay, "relay_adapter");
    GridLoadOpt loadDestination("custom_load_destination");
    GridRelayOpt relayDestination("custom_relay_destination");
    const auto checkName = [](GridOptObject& source, GridOptObject& destination) {
        source.setUserID(42);
        std::unique_ptr<CoreObject> clone(source.clone());
        ASSERT_NE(clone, nullptr);
        EXPECT_EQ(clone->getName(), source.getName());
        EXPECT_EQ(clone->getUserID(), 42);
        const auto destinationName = destination.getName();
        EXPECT_EQ(source.clone(&destination), &destination);
        EXPECT_EQ(destination.getName(), destinationName);
        EXPECT_EQ(destination.getUserID(), 42);
    };
    checkName(loadModel, loadDestination);
    checkName(relayModel, relayDestination);
}

TEST(OptimizationDescriptionTests, OffsetsAdvanceGroupedOrSeparateVariableRanges)
{
    OptimizationOffsets sizes;
    sizes.local.aSize = 1;
    sizes.local.vSize = 2;
    sizes.local.genSize = 3;
    sizes.local.qSize = 4;
    sizes.local.contSize = 5;
    sizes.local.intSize = 6;
    sizes.local.constraintsSize = 7;
    sizes.localLoad(true);
    OptimizationOffsets grouped;
    grouped.contOffset = 10;
    grouped.constraintOffset = 20;
    grouped.total = sizes.total;
    grouped.increment();
    EXPECT_EQ(grouped.contOffset, 31);
    EXPECT_EQ(grouped.constraintOffset, 27);
    grouped.increment(sizes);
    EXPECT_EQ(grouped.contOffset, 52);
    grouped.localIncrement(sizes);
    EXPECT_EQ(grouped.contOffset, 73);

    OptimizationOffsets separate;
    separate.aOffset = 0;
    separate.vOffset = 10;
    separate.gOffset = 20;
    separate.qOffset = 30;
    separate.contOffset = 40;
    separate.intOffset = 50;
    separate.constraintOffset = 60;
    separate.total = sizes.total;
    separate.increment();
    EXPECT_EQ(separate.aOffset, 1);
    EXPECT_EQ(separate.vOffset, 12);
    EXPECT_EQ(separate.gOffset, 23);
    EXPECT_EQ(separate.qOffset, 34);
    EXPECT_EQ(separate.contOffset, 45);
    EXPECT_EQ(separate.intOffset, 56);
    EXPECT_EQ(separate.constraintOffset, 67);

    OptimizationOffsets assigned = sizes;
    OptimizationOffsets base;
    base.contOffset = 100;
    base.constraintOffset = 200;
    assigned.setOffsets(base);
    EXPECT_EQ(assigned.aOffset, 100);
    EXPECT_EQ(assigned.vOffset, 101);
    EXPECT_EQ(assigned.gOffset, 103);
    EXPECT_EQ(assigned.qOffset, 106);
    EXPECT_EQ(assigned.contOffset, 110);
    EXPECT_EQ(assigned.intOffset, 115);
    EXPECT_EQ(assigned.constraintOffset, 200);
    OptimizationOffsetTable table;
    OptimizationMode mode{};
    mode.offsetIndex = 3;
    table.setContOffset(12, mode);
    table.setIntOffset(24, mode);
    EXPECT_EQ(table.getContOffset(mode), 12);
    EXPECT_EQ(table.getIntOffset(mode), 24);
}

TEST(OptimizationDescriptionTests, OptimizerConfigurationAndArrayStatistics)
{
    BasicOptimizer optimizer;
    optimizer.set("rtol", 1e-5);
    optimizer.set("maxiterations", 17.0);
    optimizer.set("index", 3.0);
    EXPECT_DOUBLE_EQ(optimizer.get("tolerance"), 1e-5);
    EXPECT_DOUBLE_EQ(optimizer.get("maxiterations"), 17.0);
    EXPECT_DOUBLE_EQ(optimizer.get("index"), 3.0);
    optimizer.set("mode", "dcopf");
    EXPECT_EQ(optimizer.mode.flowMode, FlowModel::DC);
    optimizer.set("mode", "acopf");
    EXPECT_EQ(optimizer.mode.flowMode, FlowModel::AC);
    optimizer.set("mode", "transport");
    EXPECT_EQ(optimizer.mode.flowMode, FlowModel::TRANSPORT);
    optimizer.set("flags", "dense");
    EXPECT_TRUE(optimizer.getFlag("dense"));
    EXPECT_FALSE(optimizer.getFlag("sparse"));
    optimizer.setFlag("sparse", true);
    EXPECT_TRUE(optimizer.getFlag("sparse"));
    EXPECT_FALSE(optimizer.getFlag("dense"));
    optimizer.set("solver_log", "true");
    EXPECT_TRUE(optimizer.getFlag("directlogging"));
    optimizer.setFlag("constantjacobian", true);
    EXPECT_TRUE(optimizer.constantJacobian);
    optimizer.setFlag("constantjacobian", false);
    EXPECT_FALSE(optimizer.constantJacobian);
    optimizer.setFlag("debug", true);
    optimizer.setFlag("trap", true);
    optimizer.setFlag("error", true);
    ASSERT_EQ(optimizer.allocate(3, 2), 0);
    optimizer.variableType[0] = INTEGER_OBJECTIVE_VARIABLE;
    optimizer.variableType[1] = BINARY_OBJECTIVE_VARIABLE;
    EXPECT_DOUBLE_EQ(optimizer.get("variables"), 3.0);
    EXPECT_DOUBLE_EQ(optimizer.get("integer_variables"), 1.0);
    EXPECT_DOUBLE_EQ(optimizer.get("binary_variables"), 1.0);
    EXPECT_DOUBLE_EQ(optimizer.get("constraints"), 2.0);
    EXPECT_DOUBLE_EQ(optimizer.get("nonzeros"), 0.0);
    for (const auto* counter :
         {"objective_calls", "gradient_calls", "constraint_calls", "jacobian_calls"}) {
        EXPECT_DOUBLE_EQ(optimizer.get(counter), 0.0);
    }
    EXPECT_TRUE(optimizer.getFlag("directlogging"));
}

TEST(OptimizationDescriptionTests, ObjectiveNamesAndCountsFollowOffsets)
{
    GridOptObject object("model");
    OptimizationMode mode;
    mode.offsetIndex = 0;
    auto& layout = object.offsets.getOffsets(mode);
    layout.local.genSize = 2;
    layout.local.qSize = 1;
    layout.local.aSize = 1;
    layout.local.vSize = 1;
    layout.local.contSize = 1;
    layout.local.intSize = 2;
    layout.local.constraintsSize = 3;
    layout.localLoad(true);
    object.setOffset(0, 0, mode);

    EXPECT_EQ(object.objSize(mode), 8_cnt);
    EXPECT_EQ(object.contObjSize(mode), 6_cnt);
    EXPECT_EQ(object.intObjSize(mode), 2_cnt);
    EXPECT_EQ(object.genSize(mode), 2_cnt);
    EXPECT_EQ(object.qSize(mode), 1_cnt);
    EXPECT_EQ(object.vSize(mode), 1_cnt);
    EXPECT_EQ(object.aSize(mode), 1_cnt);
    EXPECT_EQ(object.constraintSize(mode), 3_cnt);

    const auto& constObject = object;
    EXPECT_EQ(constObject.objSize(mode), 8_cnt);
    EXPECT_EQ(constObject.contObjSize(mode), 6_cnt);
    EXPECT_EQ(constObject.intObjSize(mode), 2_cnt);
    EXPECT_EQ(constObject.genSize(mode), 2_cnt);
    EXPECT_EQ(constObject.qSize(mode), 1_cnt);
    EXPECT_EQ(constObject.vSize(mode), 1_cnt);
    EXPECT_EQ(constObject.aSize(mode), 1_cnt);
    EXPECT_EQ(constObject.constraintSize(mode), 3_cnt);

    stringVec names;
    object.getObjectiveNames(names, mode, "");
    EXPECT_EQ(names,
              (stringVec{"model:angle_0",
                         "model:voltage_0",
                         "model:power_0",
                         "model:power_1",
                         "model:reactive_power_0",
                         "model:continuous_0",
                         "model:integer_0",
                         "model:integer_1"}));

    object.getObjectiveNames(names, mode, "area");
    EXPECT_EQ(names,
              (stringVec{"area::model:angle_0",
                         "area::model:voltage_0",
                         "area::model:power_0",
                         "area::model:power_1",
                         "area::model:reactive_power_0",
                         "area::model:continuous_0",
                         "area::model:integer_0",
                         "area::model:integer_1"}));
}

namespace {
class InspectableGenOpt: public GridGenOpt {
  public:
    using GridGenOpt::GridGenOpt;
    [[nodiscard]] const std::vector<double>& coefficients(bool reactive = false) const
    {
        return reactive ? Qcoeff : Pcoeff;
    }
    [[nodiscard]] double forecast() const { return m_forecast; }
    [[nodiscard]] double penalty() const { return m_penaltyCost; }
};
}  // namespace

TEST(OptimizationDescriptionTests, ConcreteTypesShareInheritedInterfaceAndSnapshot)
{
    std::array<std::unique_ptr<GridOptObject>, 7> models{std::make_unique<GridOptObject>(),
                                                         std::make_unique<GridAreaOpt>(),
                                                         std::make_unique<GridBusOpt>(),
                                                         std::make_unique<GridGenOpt>(),
                                                         std::make_unique<GridLinkOpt>(),
                                                         std::make_unique<GridLoadOpt>(),
                                                         std::make_unique<GridRelayOpt>()};
    const std::array<std::string_view, 7> types{"GridOptObject",
                                                "GridAreaOpt",
                                                "GridBusOpt",
                                                "GridGenOpt",
                                                "GridLinkOpt",
                                                "GridLoadOpt",
                                                "GridRelayOpt"};
    for (std::size_t index = 0; index < models.size(); ++index) {
        auto& model = *models[index];
        const auto& description = model.getModelDescription();
        SCOPED_TRACE(types[index]);
        EXPECT_EQ(description.name(), types[index]);
        EXPECT_TRUE(description.describesExactType(model));
        EXPECT_EQ(description.parent()->name(), index == 0 ? "CoreObject" : "GridOptObject");

        model.set("name", "original");
        model.set("status", "out");
        EXPECT_FALSE(model.isEnabled());
        EXPECT_DOUBLE_EQ(model.get("enabled"), 0.0);
        model.set("status", 1.0);
        EXPECT_TRUE(model.getFlag("status"));
        model.setFlag("updates", true);
        EXPECT_DOUBLE_EQ(model.get("updates"), 1.0);
        model.set("period", 2.0, units::second);
        const auto saved = ModelFieldSnapshot::capture(model);
        model.set("period", 4000.0, units::ms);
        model.set("name", "changed");
        model.setFlag("updates", false);
        model.set("enabled", 0.0);
        saved.restore(model);
        // Renaming is a command, not captured parameter storage.
        EXPECT_EQ(model.getName(), "changed");
        EXPECT_NEAR(model.get("period", units::ms), 2000.0, 0.001);
        EXPECT_TRUE(model.isEnabled());
        EXPECT_TRUE(model.getFlag("updates"));

        stringVec names;
        model.getParameterStrings(names, ParamStringType::FLAGS);
        EXPECT_NE(std::find(names.begin(), names.end(), "enabled"), names.end());
        names.clear();
        model.getParameterStrings(names, ParamStringType::STR);
        EXPECT_NE(std::find(names.begin(), names.end(), "status"), names.end());

        const auto nan = std::numeric_limits<double>::quiet_NaN();
        EXPECT_NO_THROW(model.set("", nan));
        EXPECT_NO_THROW(model.set("# comment", nan));
        EXPECT_NO_THROW(model.set("", "ignored"));
        EXPECT_NO_THROW(model.set("# comment", "ignored"));
        EXPECT_THROW(model.set("unknown", nan), InvalidParameterValue);
        EXPECT_THROW(model.set("unknown", 1.0), UnrecognizedParameter);
    }
}

TEST(OptimizationDescriptionTests, GeneratorScalarAliasesAndSnapshotLevels)
{
    GridGenOpt model;
    model.set("heatrate", 3.0);
    model.set("fuel", 5.0);
    EXPECT_DOUBLE_EQ(model.get("fuelcost"), 5.0);
    EXPECT_DOUBLE_EQ(model.get("heatrate"), 3.0);
    const auto saved = ModelFieldSnapshot::capture(model);
    const auto stateOnly = ModelFieldSnapshot::capture(model, FieldSnapshotLevel::STATE);
    model.set("heatrate", 4.0);
    model.set("fuelcost", 7.0);
    stateOnly.restore(model);
    EXPECT_DOUBLE_EQ(model.get("fuel"), 7.0);
    saved.restore(model);
    EXPECT_DOUBLE_EQ(model.get("fuel"), 5.0);
    EXPECT_DOUBLE_EQ(model.get("heatrate"), 3.0);
    EXPECT_THROW(model.set("fuel", std::numeric_limits<double>::infinity()), InvalidParameterValue);
    EXPECT_DOUBLE_EQ(model.get("fuel"), 5.0);

    stringVec names;
    model.getParameterStrings(names, ParamStringType::LOCAL_NUM);
    for (const auto name :
         {"heatrate", "fuel", "fuelcost", "p", "q", "forecast", "pmax", "penalty"}) {
        EXPECT_NE(std::find(names.begin(), names.end(), name), names.end()) << name;
    }
}

TEST(OptimizationDescriptionTests, IndexedCostCoefficientsGrowAtBoundaryAndRejectBadSuffixes)
{
    InspectableGenOpt model;
    model.set("p0", 2.0);
    model.set("p1", 3.0);
    model.set("p4", 5.0);
    model.set("q0", 7.0);
    model.set("q1", 11.0);
    EXPECT_EQ(model.coefficients(), (std::vector<double>{2.0, 3.0, 0.0, 0.0, 5.0}));
    EXPECT_EQ(model.coefficients(true), (std::vector<double>{7.0, 11.0}));
    const auto& description = model.getModelDescription();
    ASSERT_NE(description.find("p1"), nullptr);
    EXPECT_EQ(description.find("p1")->kind(), ModelFieldKind::INDEXED_COMMAND);
    EXPECT_EQ(description.find("pmax")->kind(), ModelFieldKind::COMMAND);
    for (const auto name : {"p", "q", "p-1", "q1x", "p99999999999999999999999999999"}) {
        EXPECT_EQ(description.findLocal(name), nullptr) << name;
        EXPECT_THROW(model.set(name, 1.0), UnrecognizedParameter) << name;
    }
    EXPECT_THROW(model.set("p0", std::numeric_limits<double>::infinity()), InvalidParameterValue);
    EXPECT_DOUBLE_EQ(model.coefficients().front(), 2.0);
}

TEST(OptimizationDescriptionTests, GeneratorCostConversionsAndPhysicalLimitForwarding)
{
    GridDynOptimization simulation;
    simulation.set("basepower", 100.0);
    Generator generator;
    generator.setParent(&simulation);
    generator.set("basepower", 100.0);
    InspectableGenOpt model(&generator);
    const auto linearUnits = units::currency / units::MW / units::hr;
    const auto quadraticUnits = units::currency / units::MW.pow(2) / units::hr;
    model.set("constant", 2.0);
    model.set("linear", 3.0, linearUnits);
    model.set("quad", 4.0, quadraticUnits);
    model.set("constantq", 5.0);
    model.set("linearq", 6.0, linearUnits);
    model.set("quadq", 7.0, quadraticUnits);
    EXPECT_EQ(model.coefficients(), (std::vector<double>{2.0, 300.0, 40000.0}));
    EXPECT_EQ(model.coefficients(true), (std::vector<double>{5.0, 600.0, 70000.0}));
    model.set("forecast", 50.0, units::MW);
    model.set("penalty", 8.0, linearUnits);
    EXPECT_DOUBLE_EQ(model.forecast(), 0.5);
    EXPECT_DOUBLE_EQ(model.penalty(), 800.0);
    InspectableGenOpt imported(&generator);
    imported.loadMatPowerCostCoeff({4.0, 3.0, 2.0}, 0, 2);
    EXPECT_EQ(model.coefficients(), imported.coefficients());
    model.set("linear", 9.0, units::currency / units::puMW / units::hr);
    model.set("quadq", 11.0, units::currency / units::puMW.pow(2) / units::hr);
    EXPECT_DOUBLE_EQ(model.coefficients()[1], 9.0);
    EXPECT_DOUBLE_EQ(model.coefficients(true)[2], 11.0);
    const auto previous = model.coefficients();
    EXPECT_THROW(model.set("linear", 12.0, units::second), InvalidParameterValue);
    EXPECT_EQ(model.coefficients(), previous);
    model.set("pmax", 150.0, units::MW);
    model.set("pmin", 25.0, units::MW);
    EXPECT_DOUBLE_EQ(generator.getPmax(0.0), 1.5);
    EXPECT_DOUBLE_EQ(generator.getPmin(0.0), 0.25);
    EXPECT_EQ(model.sourceObject(), &generator);

    InspectableGenOpt unattached;
    EXPECT_THROW(unattached.set("quadratic", 12.0, units::second), InvalidParameterValue);
    EXPECT_THROW(unattached.set("quadq", 12.0, units::second), InvalidParameterValue);
    EXPECT_TRUE(unattached.coefficients().empty());
    EXPECT_TRUE(unattached.coefficients(true).empty());
    EXPECT_NO_THROW(unattached.set("linear", 3.0));
    EXPECT_DOUBLE_EQ(unattached.coefficients()[1], 3.0);
}

TEST(OptimizationDescriptionTests, NamedCostAliasesPreserveHigherOrderCoefficients)
{
    InspectableGenOpt model;
    model.set("p4", 40.0);
    model.set("q4", 50.0);
    struct Alias {
        std::string_view name;
        std::size_t index;
        bool reactive;
    };
    for (const auto& alias : std::array{Alias{.name = "constantp", .index = 0, .reactive = false},
                                        Alias{.name = "constant", .index = 0, .reactive = false},
                                        Alias{.name = "linearp", .index = 1, .reactive = false},
                                        Alias{.name = "linear", .index = 1, .reactive = false},
                                        Alias{.name = "quadraticp", .index = 2, .reactive = false},
                                        Alias{.name = "quadp", .index = 2, .reactive = false},
                                        Alias{.name = "quadratic", .index = 2, .reactive = false},
                                        Alias{.name = "quad", .index = 2, .reactive = false},
                                        Alias{.name = "constantq", .index = 0, .reactive = true},
                                        Alias{.name = "linearq", .index = 1, .reactive = true},
                                        Alias{.name = "quadraticq", .index = 2, .reactive = true},
                                        Alias{.name = "quadq", .index = 2, .reactive = true}}) {
        SCOPED_TRACE(alias.name);
        model.set(alias.name, 7.0);
        EXPECT_DOUBLE_EQ(model.coefficients(alias.reactive)[alias.index], 7.0);
        EXPECT_DOUBLE_EQ(model.coefficients()[4], 40.0);
        EXPECT_DOUBLE_EQ(model.coefficients(true)[4], 50.0);
    }
}

TEST(OptimizationDescriptionTests, ReservedTolerancesAreExplicitAndUseCommonInputGate)
{
    GridAreaOpt area;
    GridBusOpt bus;
    GridLinkOpt link;
    GridRelayOpt relay;
    for (auto* model : std::array<GridOptObject*, 4>{&area, &bus, &link, &relay}) {
        for (const auto name : {"voltagetolerance", "vtol", "angletolerance", "atol"}) {
            const auto* field = model->getModelDescription().findLocal(name);
            ASSERT_NE(field, nullptr);
            EXPECT_EQ(field->kind(), ModelFieldKind::COMMAND);
            EXPECT_NE(field->description().find("ignored"), std::string_view::npos);
            EXPECT_NO_THROW(model->set(name, 1e-6));
            EXPECT_THROW(model->set(name, std::numeric_limits<double>::infinity()),
                         InvalidParameterValue);
        }
    }
    EXPECT_NO_THROW(relay.set("angleetolerance", 1e-6));
}

TEST(OptimizationDescriptionTests, StatusCommandPreservesBusDisableCascade)
{
    GridBusOpt bus;
    GridLinkOpt link;
    bus.add(&link);
    for (const auto* status : {"off", "out", "disabled", "false"}) {
        bus.enable();
        link.enable();
        bus.set("status", status);
        EXPECT_FALSE(bus.isEnabled()) << status;
        EXPECT_FALSE(link.isEnabled()) << status;
    }
    for (const auto* status : {"on", "in", "enabled", " TRUE "}) {
        bus.disable();
        bus.set("status", status);
        EXPECT_TRUE(bus.isEnabled()) << status;
    }
    bus.remove(&link);
}

TEST(OptimizationDescriptionTests, ConnectionStatusTargetsTheSourceComponent)
{
    Generator source;
    GridGenOpt adapter(&source);
    adapter.set("status", "disconnected");
    EXPECT_FALSE(source.isConnected());
    EXPECT_TRUE(adapter.isEnabled());
    adapter.set("status", "connected");
    EXPECT_TRUE(source.isConnected());
    EXPECT_THROW(adapter.set("status", "invalid"), InvalidParameterValue);
    GridOptObject unbound;
    EXPECT_THROW(unbound.set("status", "connected"), InvalidParameterValue);
}

TEST(OptimizationDescriptionTests, SimulationToleranceUsesSharedParameterStorage)
{
    GridDynOptimization simulation;
    simulation.set("optimtol", 1e-7);
    EXPECT_DOUBLE_EQ(simulation.get("optimtol"), 1e-7);
    EXPECT_DOUBLE_EQ(simulation.get("rtol"), 1e-7);
    simulation.set("tolerance", 2e-7);
    EXPECT_DOUBLE_EQ(simulation.get("optimtol"), 2e-7);
    const auto* field = simulation.getModelDescription().findLocal("optimtol");
    ASSERT_NE(field, nullptr);
    EXPECT_EQ(field->kind(), ModelFieldKind::PARAMETER);
    EXPECT_THROW(simulation.set("optimtol", std::numeric_limits<double>::infinity()),
                 InvalidParameterValue);
    EXPECT_DOUBLE_EQ(simulation.get("optimtol"), 2e-7);
    EXPECT_NO_THROW(simulation.set("# comment", "ignored"));
}

TEST(OptimizationDescriptionTests, NestedAreaAdaptersResolveMembersAndApplyBulkParameters)
{
    GridAreaOpt root("root");
    auto* region = new GridAreaOpt("region");
    region->setUserID(10);
    auto* directBus = new GridBusOpt("direct_bus");
    directBus->setUserID(20);
    auto* nestedBus = new GridBusOpt("nested_bus");
    nestedBus->setUserID(21);
    auto* link = new GridLinkOpt("interface");
    link->setUserID(30);
    auto* relay = new GridRelayOpt("protection");
    relay->setUserID(40);
    auto* generator = new GridGenOpt("generator");
    generator->setUserID(50);
    auto* load = new GridLoadOpt("load");
    load->setUserID(60);
    root.add(static_cast<CoreObject*>(region));
    root.add(static_cast<CoreObject*>(directBus));
    region->add(static_cast<CoreObject*>(nestedBus));
    root.add(static_cast<CoreObject*>(link));
    root.add(static_cast<CoreObject*>(relay));
    nestedBus->add(static_cast<CoreObject*>(generator));
    nestedBus->add(static_cast<CoreObject*>(load));
    directBus->add(static_cast<CoreObject*>(link));
    root.add(relay);
    nestedBus->add(load);

    EXPECT_TRUE(root.isMember(directBus));
    EXPECT_EQ(root.get("areacount"), 1.0);
    EXPECT_EQ(root.get("buscount"), 1.0);
    EXPECT_EQ(root.get("linkcount"), 1.0);
    EXPECT_EQ(root.get("relaycount"), 1.0);
    EXPECT_EQ(root.getSubObject("area", 1), region);
    EXPECT_EQ(root.getSubObject("bus", 1), directBus);
    EXPECT_EQ(root.getSubObject("link", 1), link);
    EXPECT_EQ(root.getSubObject("relay", 1), relay);
    EXPECT_EQ(root.getSubObject("unknown", 1), nullptr);
    EXPECT_EQ(directBus->getSubObject("link", 1), link);
    EXPECT_EQ(nestedBus->getSubObject("generator", 1), generator);
    EXPECT_EQ(nestedBus->getSubObject("load", 1), load);
    EXPECT_EQ(root.find("root"), &root);
    EXPECT_EQ(root.find("generator"), generator);
    EXPECT_EQ(root.find("load"), load);
    EXPECT_EQ(root.find("missing"), nullptr);
    EXPECT_EQ(root.findByUserID("area", 10), region);
    EXPECT_EQ(root.findByUserID("bus", 21), nestedBus);
    EXPECT_EQ(root.findByUserID("link", 30), link);
    EXPECT_EQ(root.findByUserID("relay", 40), relay);
    EXPECT_EQ(root.findByUserID("gen", 50), generator);
    EXPECT_EQ(root.findByUserID("load", 60), load);
    EXPECT_EQ(root.findByUserID("bus", 200), nullptr);

    root.setAll("area", "period", 2.0, units::second);
    root.setAll("bus", "period", 3.0, units::second);
    root.setAll("link", "period", 4.0, units::second);
    root.setAll("relay", "period", 5.0, units::second);
    root.setAll("generator", "period", 6.0, units::second);
    root.setAll("load", "period", 7.0, units::second);
    EXPECT_DOUBLE_EQ(root.get("period", units::second), 2.0);
    EXPECT_DOUBLE_EQ(region->get("period", units::second), 2.0);
    EXPECT_DOUBLE_EQ(directBus->get("period", units::second), 3.0);
    EXPECT_DOUBLE_EQ(link->get("period", units::second), 4.0);
    EXPECT_DOUBLE_EQ(relay->get("period", units::second), 5.0);
    EXPECT_DOUBLE_EQ(generator->get("period", units::second), 6.0);
    EXPECT_DOUBLE_EQ(load->get("period", units::second), 7.0);
    CoreObject unsupported;
    EXPECT_THROW(root.add(&unsupported), UnrecognizedObjectException);
    EXPECT_THROW(nestedBus->add(&unsupported), UnrecognizedObjectException);
}
