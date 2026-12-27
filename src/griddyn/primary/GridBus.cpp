/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// headers
#include "../GridBus.h"

#include "../Generator.h"
#include "../GridArea.h"
#include "../GridDynSimulation.h"
#include "../Link.h"
#include "../loads/ZipLoad.h"
#include "../measurement/ObjectGrabbers.h"
#include "../solvers/SolverInterface.h"
#include "AcBus.h"
#include "DcBus.h"
#include "InfiniteBus.h"
#include "core/CoreExceptions.h"
#include "core/ModelParameter.hpp"
#include "core/ObjectFactoryTemplates.hpp"
#include "gmlc/utilities/stringOps.h"
#include "gmlc/utilities/vectorOps.hpp"
#include "griddyn/griddyn-config.h"
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
#include <print>
#include <queue>
#include <string>
#include <unordered_set>
#include <vector>

namespace griddyn {
std::atomic<count_t> GridBus::busCount(0);
static TypeFactory<GridBus> gBf("bus", std::to_array<std::string_view>({"basic"}));
static ChildTypeFactory<AcBus, GridBus>
    gBfac("bus",
          std::to_array<std::string_view>({"ac", "pq", "pv", "slk", "slack", "afix", "ref"}),
          "ac");
static ChildTypeFactory<DcBus, GridBus> gBfdc("bus",
                                              std::to_array<std::string_view>({"dc", "hvdc"}));
static ChildTypeFactory<infiniteBus, GridBus>
    gIgbc("bus", std::to_array<std::string_view>({"inf", "infinite"}));

using units::convert;
using units::kV;
using units::puHz;
using units::puMW;
using units::puV;
using units::rad;
using units::unit;

const ModelDescription& GridBus::getModelDescription() const
{
    static const auto description = ModelDescription::define<GridBus>(
        "GridBus",
        &GridPrimary::getModelDescription(),
        {stateReference<GridBus>(
             {"angle"},
             units::rad,
             [](const auto& model, const auto& mode) {
                 return model.getOutputLoc(mode, ANGLE_IN_LOCATION);
             },
             "Bus voltage angle"),
         stateReference<GridBus>(
             {"voltage"},
             units::puV,
             [](const auto& model, const auto& mode) {
                 return model.getOutputLoc(mode, VOLTAGE_IN_LOCATION);
             },
             "Bus voltage magnitude"),
         stateReference<GridBus>(
             {"frequency"},
             units::puHz,
             [](const auto& model, const auto& mode) {
                 return model.getOutputLoc(mode, FREQUENCY_IN_LOCATION);
             },
             "Bus frequency"),
         command({"ang"}, units::rad, "Set voltage angle"),
         command({"vol"}, units::puV, "Set voltage"),
         command({"freq", "dadt"}, units::puHz, "Set frequency"),
         command({"basevoltage", "base vol", "vbase", "voltagebase"},
                 units::defunit,
                 "Set basevoltage"),
         command({"p", "gen p"}, units::defunit, "Set p"),
         command({"q", "gen q"}, units::defunit, "Set q"),
         command({"load p", "load q", "shunt g", "g"}, units::defunit, "Set load p"),
         command({"shunt b", "b"}, units::defunit, "Set shunt b"),
         command({"area", "area number"}, units::defunit, "Set area")});
    return description;
}

GridBus::GridBus(const std::string& objName):
    GridPrimary(objName), outputs(3), outLocs(3, kNullLocation)
{
    // default values
    m_outputSize = 3;
    setUserID(++busCount);
    updateName();
    localBaseVoltage = 120.0;
    GridComponent::localBaseVoltage = 120000.0;
}

GridBus::GridBus(double voltageStart, double angleStart, const std::string& objName):
    GridBus(objName)
{
    angle = angleStart;
    voltage = voltageStart;
}

CoreObject* GridBus::clone(CoreObject* obj) const
{
    auto* nobj = cloneBaseFactory<GridBus, GridPrimary>(this, obj, &gBf);
    if (nobj == nullptr) {
        return obj;
    }
    nobj->type = type;
    nobj->dynType = dynType;
    nobj->angle = angle;
    nobj->voltage = voltage;
    nobj->set("basevoltage", localBaseVoltage);  // this is to set all the sub objects as well
    nobj->freq = freq;
    nobj->Vtol = Vtol;
    nobj->Atol = Atol;
    nobj->Network = Network;
    nobj->zone = zone;
    nobj->lowVtime = lowVtime;

    return nobj;
}

bool GridBus::checkCapable()
{
    double remainingCapacity{0.0};
    double excessCapacity{0.0};
    if (!opFlags[POWERFLOW_INITIALIZED]) {
        return true;
    }
    for (auto& load : attachedLoads) {
        if (load->isConnected() && load->isEnabled()) {
            remainingCapacity -= load->getRealPower();
            excessCapacity -= load->getRealPower();
        }
    }
    for (auto& gen : attachedGens) {
        if (gen->isConnected() && gen->isEnabled()) {
            remainingCapacity += gen->getPmax();
            excessCapacity += gen->getPmin();
        }
    }
    for (auto& link : attachedLinks) {
        if (link->isConnected() && link->isEnabled()) {
            remainingCapacity += link->getMaxTransfer();
            excessCapacity -= link->getMaxTransfer();
        }
    }
    double capacityTolerance = 1.0e-8;
    if (auto* simulation = dynamic_cast<GridDynSimulation*>(getRoot()); simulation != nullptr) {
        const auto mode = simulation->getSolverMode("powerflow");
        const auto solver =
            static_cast<const GridDynSimulation*>(simulation)->getSolverInterface(mode);
        const double configuredTolerance =
            solver ? solver->get("tolerance") : simulation->get("tolerance");
        if (std::isfinite(configuredTolerance) && configuredTolerance > 0.0) {
            capacityTolerance = configuredTolerance;
        }
    }
    if ((remainingCapacity >= -capacityTolerance) && (excessCapacity <= capacityTolerance)) {
        return true;
    }
    logging::warning(this, "BUS failed");
    return false;
}

void GridBus::disable()
{
    CoreObject::disable();
    alert(this, STATE_COUNT_CHANGE);
    for (auto& link : attachedLinks) {
        link->disable();
    }
}

void GridBus::add(CoreObject* obj)
{
    auto* loadObject = dynamic_cast<GridLoad*>(obj);
    if (loadObject != nullptr) {
        add(loadObject);
        return;
    }

    auto* gen = dynamic_cast<Generator*>(obj);
    if (gen != nullptr) {
        add(gen);
        return;
    }

    auto* lnk = dynamic_cast<Link*>(obj);
    if (lnk != nullptr) {
        add(lnk);
        return;
    }
    throw(UnrecognizedObjectException(this));
}

/// Insert a component in the bus's typed collection and associate it with the bus.
template<class X>
void addObject(GridBus* bus, X* obj, objVector<X*>& oVector)
{
    const CoreObject* foundObj = bus->find(obj->getName());
    if (foundObj == nullptr) {
        obj->locIndex = static_cast<index_t>(oVector.size());
        oVector.push_back(obj);
        obj->set("basevoltage", bus->localBaseVoltage, kV);
        bus->addSubObject(obj);
        if (bus->checkFlag(POWERFLOW_INITIALIZED)) {
            bus->alert(bus, OBJECT_COUNT_INCREASE);
        }
    } else if (!isSameObject(obj, foundObj)) {
        throw(ObjectAddFailure(bus));
    }
}

// add load
void GridBus::add(GridLoad* loadObject)
{
    addObject(this, loadObject, attachedLoads);
}

// add generator
void GridBus::add(Generator* gen)
{
    addObject(this, gen, attachedGens);
}

void GridBus::replaceLoad(GridLoad* previous, GridLoad* replacement)
{
    if (previous == nullptr || replacement == nullptr ||
        !isValidIndex(previous->locIndex, attachedLoads) ||
        !isSameObject(previous, attachedLoads[previous->locIndex])) {
        throw ObjectAddFailure(this);
    }
    const auto position = previous->locIndex;
    if (previous == replacement) {
        return;
    }
    if (!replacement->isRoot()) {
        throw ObjectAddFailure(this);
    }
    replacement->locIndex = position;
    replacement->set("basevoltage", localBaseVoltage, kV);
    replaceSubObject(replacement, previous);
    attachedLoads[position] = replacement;
}

void GridBus::replaceGenerator(Generator* previous, Generator* replacement)
{
    if (previous == nullptr || replacement == nullptr ||
        !isValidIndex(previous->locIndex, attachedGens) ||
        !isSameObject(previous, attachedGens[previous->locIndex])) {
        throw ObjectAddFailure(this);
    }
    const auto position = previous->locIndex;
    if (previous == replacement) {
        return;
    }
    if (!replacement->isRoot()) {
        throw ObjectAddFailure(this);
    }
    replacement->locIndex = position;
    replacement->set("basevoltage", localBaseVoltage, kV);
    replaceSubObject(replacement, previous);
    attachedGens[position] = replacement;
}

// add link
void GridBus::add(Link* lnk)
{
    for (auto& links : attachedLinks) {
        if (isSameObject(links, lnk)) {
            return;
        }
    }
    attachedLinks.push_back(lnk);
}

void GridBus::remove(CoreObject* obj)
{
    auto* loadObject = dynamic_cast<GridLoad*>(obj);
    if (loadObject != nullptr) {
        remove(loadObject);
        return;
    }

    auto* gen = dynamic_cast<Generator*>(obj);
    if (gen != nullptr) {
        remove(gen);
        return;
    }

    auto* lnk = dynamic_cast<Link*>(obj);
    if (lnk != nullptr) {
        remove(lnk);
        return;
    }

    throw(UnrecognizedObjectException(this));
}

template<class X>
static bool removeObject(X* obj, objVector<X*>& oVector)
{
    if (!isValidIndex(obj->locIndex, oVector)) {
        return false;
    }
    if (isSameObject(obj, oVector[obj->locIndex])) {
        // alert that the states might have changed
        if (obj->checkFlag(HAS_DYN_STATES) || obj->checkFlag(HAS_PFLOW_STATES)) {
            obj->getParent()->alert(obj->getParent(), STATE_COUNT_DECREASE);
        }

        const auto position = obj->locIndex;
        oVector.erase(oVector.begin() + position);
        for (auto index = position; index < static_cast<index_t>(oVector.size()); ++index) {
            oVector[index]->locIndex = index;
        }
        return true;
    }
    return false;
}

// remove load
void GridBus::remove(GridLoad* loadObject)
{
    if (removeObject(loadObject, attachedLoads)) {
        GridComponent::remove(loadObject);
    }
}

// remove generator
void GridBus::remove(Generator* gen)
{
    if (removeObject(gen, attachedGens)) {
        GridComponent::remove(gen);
    }
}

// remove link
void GridBus::remove(Link* lnk)
{
    auto lnkR = std::find_if(attachedLinks.begin(), attachedLinks.end(), [lnk](auto& linkObject) {
        return isSameObject(linkObject, lnk);
    });
    if (lnkR != attachedLinks.end()) {
        attachedLinks.erase(lnkR);
    }
}

// NOLINTNEXTLINE(misc-no-recursion)
void GridBus::alert(CoreObject* obj, int code)
{
    switch (code) {
        case OBJECT_NAME_CHANGE:
        case OBJECT_ID_CHANGE:
            break;
        case POTENTIAL_FAULT_CHANGE:
            if (opFlags[DISCONNECTED]) {
                reconnect();
            }
            [[fallthrough]];
        default:
            GridPrimary::alert(obj, code);
    }
}

void GridBus::followNetwork(int networkID, std::queue<GridBus*>& bstk)
{
    Network = networkID;
    for (auto& link : attachedLinks) {
        link->followNetwork(networkID, bstk);
    }
}

// dynInitializeB states
void GridBus::pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags)
{
    // run the subObjects
    if (Vtol < 0) {
        Vtol = getRoot()->get("voltagetolerance");
    }
    if (Atol < 0) {
        Atol = getRoot()->get("angletolerance");
    }
    for (auto& gen : attachedGens) {
        gen->pFlowInitializeA(time0, flags);
    }
    for (auto& load : attachedLoads) {
        load->pFlowInitializeA(time0, flags);
    }
    if (CHECK_CONTROLFLAG(flags, LOW_VOLTAGE_CHECKING)) {
        opFlags.set(LOW_VOLTAGE_CHECK_FLAG);
    }
}

void GridBus::pFlowObjectInitializeB()
{
    for (auto& gen : attachedGens) {
        gen->pFlowInitializeB();
    }
    for (auto& load : attachedLoads) {
        load->pFlowInitializeB();
    }
    m_dstate_dt.resize(3, 0);
    m_dstate_dt[ANGLE_IN_LOCATION] = systemBaseFrequency * (freq - 1.0);
    m_state = {voltage, angle, freq};
}

void GridBus::preEx(const IOdata& /*inputs*/,
                    const StateData& stateDataValue,
                    const SolverMode& sMode)
{
    auto inputs = getOutputs(noInputs, stateDataValue, sMode);
    GridComponent::preEx(inputs, stateDataValue, sMode);
}
// function to reset the bus type and voltage

// NOLINTNEXTLINE(misc-no-recursion)
void GridBus::reset(ResetLevels level)
{
    if (opFlags[DISCONNECTED]) {
        for (auto& link : attachedLinks) {
            if (link->isConnected()) {
                reconnect();
                break;
            }
        }
    }

    for (auto& gen : attachedGens) {
        if (gen->checkFlag(HAS_POWERFLOW_ADJUSTMENTS)) {
            gen->reset(level);
        }
    }
    for (auto& load : attachedLoads) {
        if (load->checkFlag(HAS_POWERFLOW_ADJUSTMENTS)) {
            load->reset(level);
        }
    }
}

ChangeCode GridBus::powerFlowAdjust(const IOdata& inputs, std::uint32_t flags, CheckLevel level)
{
    auto out = ChangeCode::NO_CHANGE;
    IOdata busInputs = {voltage, angle, freq};
    if (inputs.size() > PFLOW_ITERATION_LOCATION) {
        busInputs.insert(busInputs.end(), inputs.begin() + PFLOW_ITERATION_LOCATION, inputs.end());
    }
    for (auto& gen : attachedGens) {
        if (gen->checkFlag(HAS_POWERFLOW_ADJUSTMENTS)) {
            auto pout = gen->powerFlowAdjust(busInputs, flags, level);
            out = (std::max)(pout, out);
        }
    }
    for (auto& load : attachedLoads) {
        if (load->checkFlag(HAS_POWERFLOW_ADJUSTMENTS)) {
            auto pout = load->powerFlowAdjust(busInputs, flags, level);
            out = (std::max)(pout, out);
        }
    }
    return out;
}

// dynInitializeB states for dynamic solution
void GridBus::dynObjectInitializeA(CoreTime time0, std::uint32_t flags)
{
    opFlags[PRE_EX_REQUESTED] = false;
    opFlags[HAS_CONSTRAINTS] = false;
    offsets.unload(true);
    for (auto& gen : attachedGens) {
        gen->dynInitializeA(time0, flags);
    }
    for (auto& load : attachedLoads) {
        load->dynInitializeA(time0, flags);
    }
    // check for any roots
    // localRoots = 0;
}

// dynInitializeB states for dynamic solution part 2  //final clean up
void GridBus::dynObjectInitializeB(const IOdata& /*inputs*/,
                                   const IOdata& desiredOutput,
                                   IOdata& fieldSet)
{
    if (desiredOutput.size() > VOLTAGE_IN_LOCATION) {
        if (desiredOutput[VOLTAGE_IN_LOCATION] > 0) {
            voltage = desiredOutput[VOLTAGE_IN_LOCATION];
        }
    }
    if (desiredOutput.size() > ANGLE_IN_LOCATION) {
        if (desiredOutput[ANGLE_IN_LOCATION] > -kHalfBigNum) {
            angle = desiredOutput[ANGLE_IN_LOCATION];
        }
    }
    if (desiredOutput.size() > FREQUENCY_IN_LOCATION) {
        if (std::abs(desiredOutput[FREQUENCY_IN_LOCATION] - 1.0) < 0.5) {
            freq = desiredOutput[FREQUENCY_IN_LOCATION];
        }
    }
    updateLocalCache();

    m_state[VOLTAGE_IN_LOCATION] = voltage;
    m_state[ANGLE_IN_LOCATION] = angle;
    m_state[FREQUENCY_IN_LOCATION] = freq;

    // first get the state size for the internal state ordering
    const IOdata inputs{voltage, angle, freq};
    fieldSet = inputs;

    IOdata powerCommands;
    for (auto& gen : attachedGens) {
        gen->dynInitializeB(inputs, noInputs, powerCommands);
    }
    for (auto& load : attachedLoads) {
        load->dynInitializeB(inputs, noInputs, powerCommands);
    }
    // TODO(phlpt): Actually use the pc outputs.
}

void GridBus::generationAdjust(double /*adjustment*/)
{
    // adjust the real power flow
}

void GridBus::timestep(CoreTime time, const IOdata& /*inputs*/, const SolverMode& sMode)
{
    auto inputs = getOutputs(noInputs, emptyStateData, sMode);
    GridComponent::timestep(time, inputs, sMode);
}

void GridBus::setAll(std::string_view objtype,
                     std::string_view param,
                     double val,
                     units::unit unitType)
{
    if ((objtype == "gen") || (objtype == "generator")) {
        for (auto& gen : attachedGens) {
            try {
                gen->set(param, val, unitType);
            }
            catch (const UnrecognizedParameter&) {
                continue;
            }
        }
    } else if (objtype == "load") {
        for (auto& load : attachedLoads) {
            try {
                load->set(param, val, unitType);
            }
            catch (const UnrecognizedParameter&) {
                continue;
            }
        }
    } else if (objtype == "secondary") {
        for (auto& gen : attachedGens) {
            try {
                gen->set(param, val, unitType);
            }
            catch (const UnrecognizedParameter&) {
                continue;
            }
        }
        for (auto& load : attachedLoads) {
            try {
                load->set(param, val, unitType);
            }
            catch (const UnrecognizedParameter&) {
                continue;
            }
        }
    } else {
        GridPrimary::setAll(objtype, param, val, unitType);
    }
}

void GridBus::setFlag(std::string_view flag, bool val)
{
    if (flag == "connected") {
        if (val) {
            if (!isConnected()) {
                reconnect();
            }
        } else if (isConnected()) {
            disconnect();
        }
    } else {
        GridPrimary::setFlag(flag, val);
    }
}

// set properties
void GridBus::set(std::string_view param, std::string_view val)
{
    if (param.empty()) {
    } else {
        GridPrimary::set(param, val);
    }
}

void GridBus::set(std::string_view param, double val, units::unit unitType)
{
    if (isSetHandled(GridBus::getModelDescription().trySet(*this, param, val, unitType))) {
        return;
    }
    if (param == "angle" || param == "ang") {
        angle = convert(val, unitType, rad);
    } else if ((param == "voltage") || (param == "vol")) {
        const double newVoltage = convert(val, unitType, puV, localBaseVoltage * 1000.0);
        // Restoring a fixed voltage can leave downstream buses on the lower branch of the new
        // voltage-power curve, where the initial-condition Newton solve converges toward the
        // zero-voltage solution of constant-impedance loads. Request the fault-reset voltage
        // seeding for restoration from near zero and for any voltage increase.
        if (opFlags[DYN_INITIALIZED] && ((voltage < 0.25) || (newVoltage > voltage))) {
            alert(this, POTENTIAL_FAULT_CHANGE);
        }
        voltage = newVoltage;
    } else if ((param == "freq") || (param == "frequency") || (param == "dadt")) {
        freq = convert(val, unitType, puHz, get("basefrequency", units::Hz));
    } else if ((param == "basevoltage") || (param == "base vol") || (param == "vbase") ||
               (param == "voltagebase")) {
        localBaseVoltage = convert(val, unitType, kV);
        GridComponent::localBaseVoltage = convert(localBaseVoltage, kV, units::V);
        for (auto& gen : attachedGens) {
            gen->set("basevoltage", localBaseVoltage, kV);
        }
        for (auto& load : attachedLoads) {
            load->set("basevoltage", localBaseVoltage, kV);
        }
    } else if ((param == "p") || (param == "gen p")) {
        S.genP = convert(val, unitType, puMW, systemBasePower, localBaseVoltage);
        if (attachedGens.size() == 1) {
            attachedGens[0]->set("p", S.genP);
        } else if (attachedGens.empty()) {
            if (val != 0.0) {
                // not sure this is the wisest thing to do here should be smarter about it
                add(new Generator());
                attachedGens[0]->set("p", S.genP);
            } else {
                return;
            }
        }
    } else if ((param == "q") || (param == "gen q")) {
        S.genQ = convert(val, unitType, puMW, systemBasePower, localBaseVoltage);
        if (attachedGens.size() == 1) {
            attachedGens[0]->set("q", S.genQ);
        } else if (attachedGens.empty()) {
            if (val != 0.0) {
                add(new Generator());
                attachedGens[0]->set("q", S.genQ);
            } else {
                return;
            }
        }
    } else if ((param == "load p") || (param == "load q") || (param == "shunt g") ||
               (param == "g")) {
        if (attachedLoads.empty()) {
            if (val != 0.0) {
                add(new ZipLoad());
            } else {
                return;
            }
        }
        const std::string loadKey{param.back()};
        attachedLoads[0]->set(loadKey, val, unitType);
    } else if ((param == "shunt b") || (param == "b")) {
        if (attachedLoads.empty()) {
            if (val != 0.0) {
                add(new ZipLoad());
            } else {
                return;
            }
        }
        attachedLoads[0]->set("b", -val, unitType);
    } else if ((param == "area") || (param == "area number")) {
        // Here to catch a specific issue while the area controls are being developed
    } else {
        GridPrimary::set(param, val, unitType);
    }
}

void GridBus::setVoltageAngle(double voltageNew, double angleNew)
{
    voltage = voltageNew;
    angle = angleNew;
}

IOdata GridBus::getOutputs(const IOdata& /*inputs*/,
                           const StateData& stateDataValue,
                           const SolverMode& sMode) const
{
    return ((sMode.local) || (stateDataValue.empty())) ? IOdata{voltage, angle, freq} :
                                                         IOdata{getVoltage(stateDataValue, sMode),
                                                                getAngle(stateDataValue, sMode),
                                                                getFreq(stateDataValue, sMode)};
}

static const IOlocs NO_LOCS{kNullLocation, kNullLocation, kNullLocation};

IOlocs GridBus::getOutputLocs(const SolverMode& /*sMode*/) const
{
    return NO_LOCS;
}

index_t GridBus::getOutputLoc(const SolverMode& /*sMode*/, index_t /*num*/) const
{
    return kNullLocation;
}

const IOdata& GridBus::getOutputsRef() const
{
    return outputs;
}

const IOlocs& GridBus::getOutputLocsRef() const
{
    return outLocs;
}

double GridBus::getOutput(const IOdata& /*inputs*/,
                          const StateData& stateDataValue,
                          const SolverMode& sMode,
                          index_t outNum) const
{
    switch (outNum) {
        case VOLTAGE_IN_LOCATION:
            return getVoltage(stateDataValue, sMode);
        case ANGLE_IN_LOCATION:
            return getAngle(stateDataValue, sMode);
        case FREQUENCY_IN_LOCATION:
            return getFreq(stateDataValue, sMode);
        default:
            return kNullVal;
    }
}

double GridBus::getOutput(index_t outNum) const
{
    switch (outNum) {
        case VOLTAGE_IN_LOCATION:
            return getVoltage();
        case ANGLE_IN_LOCATION:
            return getAngle();
        case FREQUENCY_IN_LOCATION:
            return getFreq();
        default:
            return kNullVal;
    }
}

double GridBus::getVoltage(const double /*state*/[], const SolverMode& /*sMode*/) const
{
    return voltage;
}

double GridBus::getAngle(const double /*state*/[], const SolverMode& /*sMode*/) const
{
    return angle;
}

double GridBus::getVoltage(const StateData& /*stateDataValue*/, const SolverMode& /*sMode*/) const
{
    return voltage;
}

double GridBus::getAngle(const StateData& /*stateDataValue*/, const SolverMode& /*sMode*/) const
{
    return angle;
}

bool GridBus::hasInertialAngle() const
{
    return ((!attachedGens.empty()) && (isConnected()));
}

double GridBus::getFreq(const StateData& /*stateDataValue*/, const SolverMode& /*sMode*/) const
{
    return freq;
}

bool GridBus::directPath(GridComponent* target, GridComponent* source)
{
    return !getDirectPath(target, source).empty();
}

std::vector<GridComponent*> GridBus::getDirectPath(GridComponent* target, GridComponent* source)
{
    if (target == nullptr) {
        return {};
    }
    std::vector<GridComponent*> path{(source != nullptr) ? source : this};
    std::unordered_set<const GridBus*> visited;
    auto* current = this;
    const GridComponent* incoming = source;
    while (current != nullptr && current->isEnabled() && current->isConnected() &&
           visited.insert(current).second) {
        if (target == current ||
            std::find(current->attachedGens.begin(), current->attachedGens.end(), target) !=
                current->attachedGens.end() ||
            std::find(current->attachedLoads.begin(), current->attachedLoads.end(), target) !=
                current->attachedLoads.end()) {
            path.push_back(target);
            return path;
        }
        Link* next = nullptr;
        for (auto* link : current->attachedLinks) {
            if (link != incoming && link->isEnabled() && link->isConnected()) {
                if (next != nullptr) {
                    return {};
                }
                next = link;
            }
        }
        if (next == nullptr) {
            return {};
        }
        path.push_back(next);
        incoming = next;
        if (next->getBus(1) == current) {
            current = next->getBus(2);
        } else if (next->getBus(2) == current) {
            current = next->getBus(1);
        } else {
            return {};
        }
    }
    return {};
}

int GridBus::propogatePower(bool /*makeSlack*/)
{
    int unfixedLines = 0;
    Link* unfixedLine = nullptr;
    double pexp = 0;
    double qexp = 0;
    for (auto& lnk : attachedLinks) {
        if (lnk->checkFlag(Link::FIXED_TARGET_POWER)) {
            pexp += lnk->getRealPower(getID());
            qexp += lnk->getReactivePower(getID());
            continue;
        }
        ++unfixedLines;
        unfixedLine = lnk;
    }
    if (unfixedLines > 1) {
        return 0;
    }

    int adjPSecondary = 0;
    int adjQSecondary = 0;
    for (auto& load : attachedLoads) {
        if (load->checkFlag(ADJUSTABLE_P)) {
            ++adjPSecondary;
        } else {
            pexp += load->getRealPower();
        }
        if (load->checkFlag(ADJUSTABLE_Q)) {
            ++adjQSecondary;
        } else {
            qexp += load->getReactivePower();
        }
    }
    for (auto& gen : attachedGens) {
        if (gen->checkFlag(ADJUSTABLE_P)) {
            ++adjPSecondary;
        } else {
            pexp -= gen->getRealPower();
        }
        if (gen->checkFlag(ADJUSTABLE_Q)) {
            ++adjQSecondary;
        } else {
            qexp -= gen->getReactivePower();
        }
    }
    if (unfixedLines == 1) {
        if ((adjPSecondary == 0) && (adjQSecondary == 0)) {
            unfixedLine->fixPower(-pexp, -qexp, getID(), getID());
        }
    } else {
        // no lines so adjust the generators and load
        if ((adjPSecondary == 1) && (adjQSecondary == 1)) {
            int found = 0;
            for (auto& gen : attachedGens) {
                if (gen->checkFlag(ADJUSTABLE_P)) {
                    gen->set("p", pexp);
                    ++found;
                }
                if (gen->checkFlag(ADJUSTABLE_Q)) {
                    gen->set("q", qexp);
                    ++found;
                }
                if (found == 2) {
                    return 1;
                }
            }
            for (auto& load : attachedLoads) {
                if (load->checkFlag(ADJUSTABLE_P)) {
                    load->set("p", -pexp);
                    ++found;
                }
                if (load->checkFlag(ADJUSTABLE_Q)) {
                    load->set("q", -qexp);
                    ++found;
                }
                if (found == 2) {
                    return 1;
                }
            }
        } else {
            // TODO(phlpt): Deal with multiple adjustable controls.
            return 0;
        }
    }
    return 0;
}
// -------------------- Power Flow --------------------

// residual
void GridBus::residual(const IOdata& inputs,
                       const StateData& stateDataValue,
                       double resid[],
                       const SolverMode& sMode)
{
    updateLocalCache(inputs, stateDataValue, sMode);
    if ((opFlags[LOW_VOLTAGE_CHECK_FLAG]) && (outputs[VOLTAGE_IN_LOCATION] < Vtol / 2.0) &&
        (isConnected())) {
        alert(this, INVALID_STATE_ALERT);
        alert(this, VERY_LOW_VOLTAGE_ALERT);
        lowVtime = (!stateDataValue.empty()) ? stateDataValue.time : prevTime;
        return;
    }
    GridComponent::residual(outputs, stateDataValue, resid, sMode);
}

void GridBus::derivative(const IOdata& inputs,
                         const StateData& stateDataValue,
                         double deriv[],
                         const SolverMode& sMode)
{
    updateLocalCache(inputs, stateDataValue, sMode);
    GridComponent::derivative(outputs, stateDataValue, deriv, sMode);
}

// Jacobian
void GridBus::jacobianElements(const IOdata& inputs,
                               const StateData& stateDataValue,
                               MatrixData<double>& matrixDataValue,
                               const IOlocs& /*inputLocs*/,
                               const SolverMode& sMode)
{
    updateLocalCache(inputs, stateDataValue, sMode);
    // import bus values (current theta and voltage)

    // printf("t=%f,id=%d, dpdt=%f, dpdv=%f, dqdt=%f, dqdv=%f\n", time, id, Ptii, Pvii, Qvii, Qtii);

    GridComponent::jacobianElements(outputs, stateDataValue, matrixDataValue, outLocs, sMode);
}

double GridBus::lastError() const
{
    return std::abs(S.sumP()) + std::abs(S.sumQ());
}

/*
Legacy helper candidates kept here for reference while this logic stays disabled.
static inline double dVcheck(double deltaVoltage,
                             double currentVoltage,
                             double deltaRiseFrac = 0.75,
                             double maxRise = 0.2,
                             double currentRiseCheck = 0)
{
    if (currentVoltage - deltaVoltage > currentRiseCheck) {
        deltaVoltage = std::max(deltaVoltage, -maxRise);
    }
    deltaVoltage = std::min(deltaVoltage, deltaRiseFrac * currentVoltage);
    return deltaVoltage;
}

static inline double dAcheck(double deltaTheta, double currA, double maxChange = kPI / 8.0)
{
    static_cast<void>(currA);
    if (std::abs(deltaTheta) > maxChange) {
        deltaTheta = std::copysign(maxChange, deltaTheta);
    }
    return deltaTheta;
}
*/

void GridBus::voltageUpdate(const StateData& /*stateDataValue*/,
                            double /*update*/[],
                            const SolverMode& /*sMode*/,
                            double /*alpha*/)
{
}

void GridBus::algebraicUpdate(const IOdata& inputs,
                              const StateData& stateDataValue,
                              double update[],
                              const SolverMode& sMode,
                              double alpha)
{
    if (algSize(sMode) == offsets.getOffsets(sMode).local.algSize) {
        // no algebraic states in the secondary objects
        return;
    }
    updateLocalCache(inputs, stateDataValue, sMode);
    GridComponent::algebraicUpdate(outputs, stateDataValue, update, sMode, alpha);
}

void GridBus::converge(CoreTime /*time*/,
                       double /*state*/[],
                       double /*dstateDt*/[],
                       const SolverMode& /*sMode*/,
                       ConvergeMode /*mode*/,
                       double /*tol*/)
{
}

double GridBus::computeError(const StateData& stateDataValue, const SolverMode& sMode)
{
    updateLocalCache(noInputs, stateDataValue, sMode);

    const double err = std::abs(S.sumP()) + std::abs(S.sumQ());

    return err;
}

void GridBus::disconnect()
{
    if (!opFlags[DISCONNECTED]) {
        opFlags.set(DISCONNECTED);
        outLocs[VOLTAGE_IN_LOCATION] = kNullLocation;
        outLocs[ANGLE_IN_LOCATION] = kNullLocation;
        outLocs[FREQUENCY_IN_LOCATION] = kNullLocation;
        alert(this, JAC_COUNT_DECREASE);
        logging::debug(this, "disconnecting bus");
        voltage = 0.0;
        angle = 0.0;
        outputs = {voltage, angle, freq};
        S.reset();
        for (auto& lnk : attachedLinks) {
            lnk->disconnect();
        }
    }
}

// NOLINTNEXTLINE(misc-no-recursion)
void GridBus::reconnect(GridBus* mapBus)
{
    if (opFlags[DISCONNECTED]) {
        logging::debug(this, "reconnecting to network");
        opFlags.reset(DISCONNECTED);
        alert(this, JAC_COUNT_INCREASE);
        if (mapBus != nullptr) {
            angle = mapBus->angle;
            voltage = mapBus->voltage;
            freq = mapBus->freq;
        } else {
            reset(ResetLevels::LOW_VOLTAGE_DYN1);
        }
        for (auto& lnk : attachedLinks) {
            lnk->reconnect();
        }
    }
}

// NOLINTNEXTLINE(misc-no-recursion)
void GridBus::reconnect()
{
    reconnect(nullptr);
}

void GridBus::updateFlags(bool dynOnly)
{
    opFlags.reset(PRE_EX_REQUESTED);
    opFlags.reset(HAS_POWERFLOW_ADJUSTMENTS);
    GridComponent::updateFlags(dynOnly);
}

static const IOlocs IN_LOC{0, 1, 2};

#define DEBUG_KEY_BUS 0
// computed power at bus
void GridBus::updateLocalCache(const IOdata& /*inputs*/,
                               const StateData& stateDataValue,
                               const SolverMode& sMode)
{
    if (!S.needsUpdate(stateDataValue)) {
        return;
    }
    S.reset();
    if (!isConnected()) {
        return;
    }
    outputs[VOLTAGE_IN_LOCATION] = getVoltage(stateDataValue, sMode);
    outputs[ANGLE_IN_LOCATION] = getAngle(stateDataValue, sMode);
    outputs[FREQUENCY_IN_LOCATION] = getFreq(stateDataValue, sMode);
#if DEBUG_KEY_BUS > 0
    if (getID() == DEBUG_KEY_BUS) {
        std::println("{} V={}, A={} voltage={}, angle={} ",
                     DEBUG_KEY_BUS,
                     outputs[VOLTAGE_IN_LOCATION],
                     outputs[ANGLE_IN_LOCATION] * 180.0 / kPI,
                     voltage,
                     angle * 180 / kPI);
    }
#endif
    auto cid = getID();
    for (auto& link : attachedLinks) {
        if (link->isEnabled()) {
            link->updateLocalCache(noInputs, stateDataValue, sMode);
            S.linkP += link->getRealPower(cid);
            S.linkQ += link->getReactivePower(cid);
#if DEBUG_KEY_BUS > 0
            if (getID() == DEBUG_KEY_BUS) {
                std::println("{} linkP={}, linkQ={} line {}",
                             DEBUG_KEY_BUS,
                             link->getRealPower(cid),
                             link->getReactivePower(cid),
                             link->getName().c_str());
            }
#endif
        }
    }
    if (isExtended(sMode)) {
        auto offset = offsets.getAlgOffset(sMode);
        S.loadP = stateDataValue.state[offset];
        S.loadQ = isDC(sMode) ? 0.0 : stateDataValue.state[offset + 1];
        return;
    }

    for (auto& load : attachedLoads) {
        if (load->isConnected() && load->isEnabled()) {
            load->updateLocalCache(outputs, stateDataValue, sMode);
            S.loadP += load->getRealPower(outputs, stateDataValue, sMode);
            S.loadQ += load->getReactivePower(outputs, stateDataValue, sMode);
        }
    }

    for (auto& gen : attachedGens) {
        if (gen->isConnected() && gen->isEnabled()) {
            gen->updateLocalCache(outputs, stateDataValue, sMode);
            S.genP += gen->getRealPower(outputs, stateDataValue, sMode);
            S.genQ += gen->getReactivePower(outputs, stateDataValue, sMode);
        }
    }
    S.seqID = stateDataValue.seqID;
}

void busPowers::reset()
{
    linkP = 0.0;
    loadP = 0.0;
    genP = 0.0;

    linkQ = 0.0;
    loadQ = 0.0;
    genQ = 0.0;
    seqID = 0;
}

bool busPowers::needsUpdate(const StateData& stateDataValue) const
{
    const bool empty = stateDataValue.empty();
    const bool zeroSeqID = stateDataValue.seqID == 0;
    const bool differentSeqID = stateDataValue.seqID != seqID;
    return (empty || zeroSeqID || differentSeqID);
}

// computed power at bus
void GridBus::updateLocalCache()
{
    S.reset();
    if (!isEnabled() || !isConnected()) {
        return;
    }

    auto cid = getID();
    for (auto& link : attachedLinks) {
        if (link->isEnabled()) {
            link->updateLocalCache();
            S.linkP += link->getRealPower(cid);
            S.linkQ += link->getReactivePower(cid);
        }
    }
    for (auto& load : attachedLoads) {
        if (load->isConnected() && load->isEnabled()) {
            S.loadP += load->getRealPower(voltage);
            S.loadQ += load->getReactivePower(voltage);
        }
    }
    for (auto& gen : attachedGens) {
        if (gen->isConnected() && gen->isEnabled()) {
            S.genP += gen->getRealPower();
            S.genQ += gen->getReactivePower();
        }
    }

    if (!opFlags[DYN_INITIALIZED]) {
        if ((type == BusType::SLK) || (type == BusType::AFIX)) {
            S.genP = -(S.loadP + S.linkP);
        }
        if ((type == BusType::SLK) || (type == BusType::PV)) {
            // genQ = -(loadQ + linkQ);
        }
    }
    // now adjust the generation values for non PQ buses

    /*else
    {
    if (std::abs(linkP + loadP) > 0.001)
    {
    std::println("Bus {} has spurious generation requirement of {}", name.c_str(), linkP + loadP);
    }
    }*/
}

double GridBus::getGenerationRealNominal() const
{
    if ((type == BusType::SLK) || (type == BusType::AFIX)) {
        double general = 0.0;
        for (auto* gen : attachedGens) {
            general += gen->getRealPower();
        }
        return general;
    }
    return S.genP;
}

double GridBus::getGenerationReactiveNominal() const
{
    if ((type == BusType::SLK) || (type == BusType::PV)) {
        double genreactive = 0.0;
        for (auto* gen : attachedGens) {
            genreactive += gen->getReactivePower();
        }
        return genreactive;
    }
    return S.genQ;
}
double GridBus::getAdjustableCapacityUp(CoreTime /*time*/) const
{
    return 0.0;
}

double GridBus::getAdjustableCapacityDown(CoreTime /*time*/) const
{
    return 0.0;
}

double GridBus::getFreqResp() const
{
    return 0.0;
}

double GridBus::getRegTotal() const
{
    return 0.0;
}

double GridBus::getSched() const
{
    return 0.0;
}
Link* GridBus::findLink(GridBus* bus) const
{
    Link* lnk = nullptr;

    for (auto* attachedLink : attachedLinks) {
        if (isSameObject(attachedLink->getBus(1), bus)) {
            lnk = attachedLink;
            break;
        }
        if (isSameObject(attachedLink->getBus(2), bus)) {
            lnk = attachedLink;
            break;
        }
    }

    return lnk;
}

CoreObject* GridBus::find(std::string_view objName) const
{
    if ((objName == getName()) || (objName == "bus")) {
        return const_cast<GridBus*>(this);
    }
    if (objName == "area") {
        return getParent()->find(objName);
    }
    // finding links by naming the opposite end
    const auto fndEx = objName.find_first_of('!');
    if (fndEx != std::string::npos) {
        if (fndEx == 4) {
            if (objName.starts_with("link")) {
                auto* busObject = getParent()->find(objName.substr(fndEx + 1));
                if (busObject != nullptr) {
                    for (const auto& lnk : attachedLinks) {
                        if (isSameObject(busObject, lnk->getBus(1))) {
                            return lnk;
                        }
                        if (isSameObject(busObject, lnk->getBus(2))) {
                            return lnk;
                        }
                    }
                    return nullptr;
                }
            }
        }
    }
    return GridComponent::find(objName);
}

CoreObject* GridBus::getSubObject(std::string_view typeName, index_t num) const
{
    if (typeName == "link") {
        return getLink(num);
    }
    if (typeName == "load") {
        return getLoad(num);
    }
    if ((typeName == "gen") || (typeName == "generator")) {
        return getGen(num);
    }

    return GridComponent::getSubObject(typeName, num);
}

CoreObject* GridBus::findByUserID(std::string_view typeName, index_t searchID) const
{
    if (typeName == "load") {
        for (const auto& loadObject : attachedLoads) {
            if (loadObject->getUserID() == searchID) {
                return loadObject;
            }
        }
    } else if ((typeName == "gen") || (typeName == "generator")) {
        for (const auto& gen : attachedGens) {
            if (gen->getUserID() == searchID) {
                return gen;
            }
        }
    } else if (typeName == "link") {
        for (const auto& link : attachedLinks) {
            if (link->getUserID() == searchID) {
                return link;
            }
        }
    } else {
        return GridComponent::findByUserID(typeName, searchID);
    }
    // Typed lookups must not fall through to CoreObject::findByUserID(),
    // which matches the object's internal ID without checking typeName.
    return nullptr;
}

Link* GridBus::getLink(index_t index) const
{
    return (isValidIndex(index, attachedLinks)) ? attachedLinks[index] : nullptr;
}

GridLoad* GridBus::getLoad(index_t index) const
{
    return (isValidIndex(index, attachedLoads)) ? attachedLoads[index] : nullptr;
}

Generator* GridBus::getGen(index_t index) const
{
    return (isValidIndex(index, attachedGens)) ? attachedGens[index] : nullptr;
}

void GridBus::mergeBus(GridBus* /*bus*/) {}

void GridBus::unmergeBus(GridBus* /*bus*/) {}

void GridBus::checkMerge() {}

void GridBus::registerVoltageControl(GridComponent* /*obj*/) {}
/** @brief  remove an object from voltage control on a bus*/
void GridBus::removeVoltageControl(GridComponent* /*obj*/) {}

void GridBus::registerPowerControl(GridComponent* /*obj*/) {}

void GridBus::removePowerControl(GridComponent* /*obj*/) {}

double GridBus::get(std::string_view param, unit unitType) const
{
    if (const auto value = GridBus::getModelDescription().tryGet(*this, param, unitType)) {
        return *value;
    }
    double val;
    if (param == "voltage") {
        val = convert(voltage, puV, unitType, localBaseVoltage * 1000.0);
    } else if (param == "angle" || param == "ang") {
        val = convert(angle, rad, unitType);
    } else if (param == "vtol") {
        val = Vtol;
    } else if (param == "atol") {
        val = Atol;
    } else if ((param == "basevoltage") || (param == "vbase")) {
        val = convert(localBaseVoltage, kV, unitType);
    } else if ((param == "general") || (param == "generationreal")) {
        val = convert(getGenerationReal(), puMW, unitType, systemBasePower, localBaseVoltage);
    } else if ((param == "genreactive") || (param == "generationreactive")) {
        val = convert(getGenerationReactive(), puMW, unitType, systemBasePower, localBaseVoltage);
    } else if (param == "loadreal") {
        val = convert(getLoadReal(), puMW, unitType, systemBasePower, localBaseVoltage);
    } else if (param == "loadreactive") {
        val = convert(getLoadReactive(), puMW, unitType, systemBasePower, localBaseVoltage);
    } else if (param == "linkreal") {
        val = convert(getLinkReal(), puMW, unitType, systemBasePower, localBaseVoltage);
    } else if (param == "linkreactive") {
        val = convert(getLinkReactive(), puMW, unitType, systemBasePower, localBaseVoltage);
    } else if (param == "gencount") {
        val = static_cast<double>(attachedGens.size());
    } else if (param == "linkcount") {
        val = static_cast<double>(attachedLinks.size());
    } else if (param == "loadcount") {
        val = static_cast<double>(attachedLoads.size());
    } else if ((param == "p") || (param == "q") || (param == "yp") || (param == "yq") ||
               (param == "ip") || (param == "iq")) {
        val = 0.0;
        for (const auto& loadObject : attachedLoads) {
            val += loadObject->get(param, unitType);
        }
    } else {
        auto fptr = getObjectFunction(this, param);
        if (fptr.first) {
            CoreObject* tobj = const_cast<GridBus*>(this);
            val =
                convert(fptr.first(tobj), fptr.second, unitType, systemBasePower, localBaseVoltage);
        } else {
            val = GridPrimary::get(param, unitType);
        }
    }
    return val;
}

ChangeCode GridBus::rootCheck(const IOdata& /*inputs*/,
                              const StateData& stateDataValue,
                              const SolverMode& sMode,
                              CheckLevel level)
{
    auto inputs = getOutputs(noInputs, stateDataValue, sMode);
    return GridComponent::rootCheck(inputs, stateDataValue, sMode, level);
}

void GridBus::rootTest(const IOdata& /*inputs*/,
                       const StateData& stateDataValue,
                       double roots[],
                       const SolverMode& sMode)
{
    auto inputs = getOutputs(noInputs, stateDataValue, sMode);
    GridComponent::rootTest(inputs, stateDataValue, roots, sMode);
}

void GridBus::rootTrigger(CoreTime time,
                          const IOdata& /*inputs*/,
                          const std::vector<int>& rootMask,
                          const SolverMode& sMode)
{
    size_t rootCount = 0;
    const int rootOffset = offsets.getRootOffset(sMode);

    auto rootsfound = gmlc::utilities::vecFindne(rootMask,
                                                 0,
                                                 rootOffset + rootCount,
                                                 rootOffset + rootSize(sMode));

    if (!rootsfound.empty()) {
        size_t rootFoundIndex = 0;
        auto inputs = getOutputs(noInputs, emptyStateData, cLocalSolverMode);
        auto nextRoot = rootsfound[rootFoundIndex];
        for (auto& gen : attachedGens) {
            if ((gen->checkFlag(HAS_ROOTS)) && (gen->isEnabled())) {
                rootCount += gen->rootSize(sMode);
                if (nextRoot < rootOffset + rootCount) {
                    gen->rootTrigger(time, inputs, rootMask, sMode);
                    do {
                        ++rootFoundIndex;
                        if (rootFoundIndex >= rootsfound.size()) {
                            return;
                        }
                        nextRoot = rootsfound[rootFoundIndex];
                    } while (nextRoot < rootOffset + rootCount);
                }
            }
        }
        for (auto& load : attachedLoads) {
            if ((load->checkFlag(HAS_ROOTS)) && (load->isEnabled())) {
                rootCount += load->rootSize(sMode);
                if (nextRoot < rootOffset + rootCount) {
                    load->rootTrigger(time, inputs, rootMask, sMode);
                    do {
                        ++rootFoundIndex;
                        if (rootFoundIndex >= rootsfound.size()) {
                            return;
                        }
                        nextRoot = rootsfound[rootFoundIndex];
                    } while (nextRoot < rootOffset + rootCount);
                }
            }
        }
    }
}

static const std::vector<stringVec> OUTPUT_NAMES_STR{
    {"voltage", "v", "volt"},
    {"angle", "theta", "ang", "a"},
    {"frequency", "freq", "f", "omega"},
};

const std::vector<stringVec>& GridBus::outputNames() const
{
    return OUTPUT_NAMES_STR;
}

units::unit GridBus::outputUnits(index_t outputNum) const
{
    switch (outputNum) {
        case VOLTAGE_IN_LOCATION:
            return units::puV;
        case ANGLE_IN_LOCATION:
            return units::rad;
        case FREQUENCY_IN_LOCATION:
            return units::puHz;
        default:
            return units::defunit;
    }
}

bool compareBus(GridBus* bus1, GridBus* bus2, bool cmpValues, bool printDiff)
{
    bool cmp = true;

    if (bus1->dynType != bus2->dynType) {
        cmp = false;
        if (printDiff) {
            std::println("dynamic type is different");
        }
    }

    if (std::abs(bus1->localBaseVoltage - bus2->localBaseVoltage) > 0.00001) {
        cmp = false;
        if (printDiff) {
            std::println("base voltage is different b1={} <> b2={}",
                         bus1->localBaseVoltage,
                         bus2->localBaseVoltage);
        }
    }
    if (std::abs(bus1->systemBasePower - bus2->systemBasePower) > 0.00001) {
        cmp = false;
        if (printDiff) {
            std::println("base power is different b1={} <> b2={}",
                         bus1->systemBasePower,
                         bus2->systemBasePower);
        }
    }
    if (cmpValues) {
        bus1->updateLocalCache();
        bus2->updateLocalCache();
        if (std::abs(bus1->getVoltage() - bus2->getVoltage()) > 0.001) {
            cmp = false;
            if (printDiff) {
                std::println("bus voltages are different b1={} <> b2={}",
                             bus1->getVoltage(),
                             bus2->getVoltage());
            }
        }
        if (std::abs(bus1->getAngle() - bus2->getAngle()) > 0.001) {
            cmp = false;
            if (printDiff) {
                std::println("bus angles are different b1={} <> b2={}",
                             bus1->getAngle(),
                             bus2->getAngle());
            }
        }
        auto diff = std::abs(bus1->getLoadReal() - bus2->getLoadReal());
        if ((diff > 0.02) && (diff / std::abs(bus1->getLoadReal()) > 0.01)) {
            cmp = false;
            if (printDiff) {
                std::println("real load is different b1={} <> b2={}",
                             bus1->getLoadReal(),
                             bus2->getLoadReal());
            }
        }
        diff = std::abs(bus1->getLoadReactive() - bus2->getLoadReactive());
        if ((diff > 0.02) && (diff / std::abs(bus1->getLoadReactive()) > 0.01)) {
            cmp = false;
            if (printDiff) {
                std::println("reactive load is different b1={} <> b2={}",
                             bus1->getLoadReactive(),
                             bus2->getLoadReactive());
            }
        }
        diff = std::abs(bus1->getGenerationReal() - bus2->getGenerationReal());
        if ((diff > 0.02) && (diff / std::abs(bus1->getGenerationReal()) > 0.01)) {
            cmp = false;
            if (printDiff) {
                std::println("real generation is different b1={} <> b2={}",
                             bus1->getGenerationReal(),
                             bus2->getGenerationReal());
            }
        }
        diff = std::abs(bus1->getGenerationReactive() - bus2->getGenerationReactive());
        if ((diff > 0.02) && (diff / std::abs(bus1->getGenerationReactive()) > 0.01)) {
            cmp = false;
            if (printDiff) {
                std::println("reactive generation is different b1={} <> b2={}",
                             bus1->getGenerationReactive(),
                             bus2->getGenerationReactive());
            }
        }
        diff = std::abs(bus1->getLinkReal() - bus2->getLinkReal());
        if ((diff > 0.02) && (diff / std::abs(bus1->getLinkReal()) > 0.01)) {
            cmp = false;
            if (printDiff) {
                std::println("real link is different b1={} <> b2={}",
                             bus1->getLinkReal(),
                             bus2->getLinkReal());
            }
        }
        diff = std::abs(bus1->getLinkReactive() - bus2->getLinkReactive());
        if ((diff > 0.02) && (diff / std::abs(bus1->getLinkReactive()) > 0.01)) {
            cmp = false;
            if (printDiff) {
                std::println("reactive link is different b1={} <> b2={}",
                             bus1->getLinkReactive(),
                             bus2->getLinkReactive());
            }
        }
    } else {
        if (bus1->attachedLoads.size() != bus2->attachedLoads.size()) {
            cmp = false;
        }
        if (bus1->attachedGens.size() != bus2->attachedGens.size()) {
            cmp = false;
        }
    }

    if (bus1->attachedLinks.size() != bus2->attachedLinks.size()) {
        cmp = false;
    } else {
        for (auto& bus1Link : bus1->attachedLinks) {
            auto b1id1 = bus1Link->getBus(1)->getID();
            auto b1id2 = bus1Link->getBus(2)->getID();
            for (auto& bus2Link : bus2->attachedLinks) {
                if ((isSameObject(bus2Link->getBus(1), b1id1)) &&
                    (isSameObject(bus2Link->getBus(2), b1id2))) {
                    if (!compareLink(bus1Link, bus2Link, false, printDiff)) {
                        cmp = false;
                    }
                    break;
                }
                if ((isSameObject(bus2Link->getBus(2), b1id1)) &&
                    (isSameObject(bus2Link->getBus(1), b1id2))) {
                    if (!compareLink(bus1Link, bus2Link, false, printDiff)) {
                        cmp = false;
                    }
                    break;
                }
            }
        }
    }
    return cmp;
}

GridBus* getMatchingBus(GridBus* bus, const GridPrimary* src, GridPrimary* sec)
{
    if (bus->isRoot()) {
        return nullptr;
    }
    if (isSameObject(bus->getParent(), src))  // if this is true then things are easy
    {
        return sec->getBus(bus->locIndex);
    }

    auto* par = dynamic_cast<GridPrimary*>(bus->getParent());
    if (par == nullptr) {
        return nullptr;
    }
    std::vector<index_t> lkind = {bus->locIndex};
    while (!isSameObject(par, src)) {
        lkind.push_back(par->locIndex);
        par = dynamic_cast<GridPrimary*>(par->getParent());
        if (par == nullptr) {
            return nullptr;
        }
    }
    // now work our way backwards through the secondary
    par = sec;
    for (auto kk = lkind.size() - 1; kk > 0; --kk) {
        par = static_cast<GridPrimary*>(par->getGridArea(lkind[kk]));
    }
    return par->getBus(lkind[0]);
}

}  // namespace griddyn
