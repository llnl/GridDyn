/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../Generator.h"
#include "../GridBus.h"
#include "GovernorGast2A.h"
#include "GovernorTgov3.h"
#include "GovernorTypes.h"
#include "core/CoreExceptions.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "core/ObjectFactoryTemplates.hpp"
#include "utilities/MatrixDataSparse.hpp"
#include <cmath>
#include <string>
#include <vector>

namespace griddyn {
// Create the component factories for the various governors
static TypeFactory<Governor> gFgov1("governor",
                                    std::to_array<std::string_view>({"simple", "fast"}));
namespace governors {
    static ChildTypeFactory<GovernorIeeeSimple, Governor>
        gFgovsi("governor", std::to_array<std::string_view>({"basic", "ieeesimple"}), "basic");

    static ChildTypeFactory<GovernorReheat, Governor>
        gFgovrh("governor", std::to_array<std::string_view>({"reheat", "ieesgo"}));
    static ChildTypeFactory<GovernorHydro, Governor>
        gFgov2("governor", std::to_array<std::string_view>({"ieeehydro", "hydro"}));
    static ChildTypeFactory<GovernorHygov, Governor>
        gFgovHygov("governor", std::to_array<std::string_view>({"hygov", "pssehygov"}));
    static ChildTypeFactory<GovernorHygovDB, Governor> gFgovHygovDB("governor", "hygovdb");
    static ChildTypeFactory<GovernorHygov4, Governor> gFgovHygov4("governor", "hygov4");
    static ChildTypeFactory<GovernorTG2, Governor> gFgovTG2("governor", "tg2");
    static ChildTypeFactory<GovernorTgov1DB, Governor> gFgovTgov1DB("governor", "tgov1db");
    static ChildTypeFactory<GovernorTgov1N, Governor> gFgovTgov1N("governor", "tgov1n");
    static ChildTypeFactory<GovernorTgov1NDB, Governor> gFgovTgov1NDB("governor", "tgov1ndb");
    static ChildTypeFactory<GovernorTgov3, Governor> gFgovTgov3("governor", "tgov3");
    static ChildTypeFactory<GovernorGast2A, Governor> gFgovGast2a("governor", "gast2a");

    static ChildTypeFactory<GovernorSteamNR, Governor>
        gFgov3("governor", std::to_array<std::string_view>({"ieeesteamnr", "steamnr"}));

    static ChildTypeFactory<GovernorSteamTCSR, Governor>
        gFgov4("governor", std::to_array<std::string_view>({"ieeesteamtcsr", "steamtcsr"}));

    static ChildTypeFactory<GovernorTgov1, Governor>
        gFgov5("governor", std::to_array<std::string_view>({"tgov1"}));

    static ChildTypeFactory<GovernorIeeeG1, Governor>
        gFgov6("governor", std::to_array<std::string_view>({"ieeeg1"}));
    static ChildTypeFactory<GovernorWsieg1, Governor> gFgovWsieg1("governor", "wsieg1");
    static ChildTypeFactory<GovernorWehgov, Governor> gFgovWehgov("governor", "wehgov");
    static ChildTypeFactory<GovernorIeeeG2, Governor>
        gFgovIeeeG2("governor", std::to_array<std::string_view>({"ieeeg2"}));
    static ChildTypeFactory<GovernorIeeeG3, Governor>
        gFgovIeeeG3("governor", std::to_array<std::string_view>({"ieeeg3"}));
    static ChildTypeFactory<GovernorWpidHy, Governor>
        gFgovWpidHy("governor", std::to_array<std::string_view>({"wpidhy"}));
    static ChildTypeFactory<GovernorGgov1, Governor>
        gFgov7("governor", std::to_array<std::string_view>({"ggov1"}));
    static ChildTypeFactory<GovernorGast, Governor>
        gFgov8("governor", std::to_array<std::string_view>({"gast", "pssegast"}));
    static ChildTypeFactory<GovernorGPWSCC, Governor>
        gFgov9("governor", std::to_array<std::string_view>({"gpwscc"}));

}  // namespace governors
using units::convert;
using units::puHz;
using units::puMW;
using units::unit;

Governor::Governor(const std::string& objName):
    GridSubModel(objName), dbb("deadband"), cb(T1, "filter"), delay(T3, "outFilter")
{
    // default values
    cb.set("bias", -1.0);
    dbb.set("k", -K);

    // since they are members vs dynamic we set the blocks to own themselves
    dbb.addOwningReference();
    cb.addOwningReference();
    delay.addOwningReference();
    m_inputSize = 2;
    m_outputSize = 1;
}

const ModelDescription& Governor::getModelDescription() const
{
    static const auto description = ModelDescription::define<Governor>(
        "Governor",
        &GridSubModel::getModelDescription(),
        {parameter({"k", "droop"}, &Governor::K, units::one, "Droop gain"),
         parameter({"t1"}, &Governor::T1, units::second, "Control time constant T1"),
         parameter({"t2"}, &Governor::T2, units::second, "Control time constant T2"),
         parameter({"t3"}, &Governor::T3, units::second, "Throttle time constant T3"),
         parameter({"pmax"}, &Governor::Pmax, units::puMW, "Upper governor limit"),
         parameter({"pmin"}, &Governor::Pmin, units::puMW, "Lower governor limit"),
         parameter({"omegaref", "wref"},
                   &Governor::Wref,
                   units::rad / units::s,
                   "Reference angular frequency"),
         parameter({"deadband", "deadbandhigh"},
                   &Governor::deadbandHigh,
                   units::puHz,
                   "Upper frequency deadband"),
         parameter(
             {"deadbandlow"}, &Governor::deadbandLow, units::puHz, "Lower frequency deadband"),
         localState("initial_setpoint", &Governor::Pset, "Initialized power setpoint"),
         localState("initial_setpoint_overdrive",
                    &Governor::initialSetpointOverdrive,
                    "Retained initial limit adjustment"),
         stateReference<Governor>(
             {"pm"},
             units::puMW,
             [](const auto& model, const auto& mode) { return model.delay.getOutputLoc(mode, 0); },
             "Mechanical power output"),
         stateReference<Governor>(
             {"dbo"},
             units::one,
             [](const auto& model, const auto& mode) { return model.dbb.getOutputLoc(mode, 0); },
             "Deadband block output"),
         stateReference<Governor>(
             {"w"},
             units::one,
             [](const auto& model, const auto& mode) { return model.cb.getOutputLoc(mode, 0); },
             "Filter block output"),
         command({"r"}, units::one, "Droop as the reciprocal of the gain")});
    return description;
}

CoreObject* Governor::clone(CoreObject* obj) const
{
    auto* gov = cloneBase<Governor, GridSubModel>(this, obj);
    if (gov == nullptr) {
        return obj;
    }
    gov->K = K;
    gov->T1 = T1;
    gov->T2 = T2;
    gov->T3 = T3;
    gov->Pmax = Pmax;
    gov->Pmin = Pmin;
    gov->Pset = Pset;
    gov->Wref = Wref;
    gov->deadbandHigh = deadbandHigh;
    gov->deadbandLow = deadbandLow;
    gov->machineBasePower = machineBasePower;
    gov->strictInitialLimitChecking = strictInitialLimitChecking;
    gov->initialSetpointOverdrive = initialSetpointOverdrive;
    cb.clone(&(gov->cb));
    dbb.clone(&(gov->dbb));

    delay.clone(&(gov->delay));
    return gov;
}

// Embedded blocks are stack members, so detach them from the generic subobject list
// before base-class teardown walks that list.
Governor::~Governor()
{
    removeSubObject(&delay);
    removeSubObject(&cb);
    removeSubObject(&dbb);
}

void Governor::dynObjectInitializeA(CoreTime time0, std::uint32_t flags)
{
    setInitialLimitPolicy(flags);
    prevTime = time0;
    if (Wref < 0) {
        Wref = systemBaseFrequency;
    }
    if (!opFlags[IGNORE_THROTTLE]) {
        addSubObject(&delay);  // delay block comes first to set the first state as the output
    }
    if (!opFlags[IGNORE_FILTER]) {
        addSubObject(&cb);
    }
    if (!opFlags[IGNORE_DEADBAND]) {
        addSubObject(&dbb);
    }
    GridSubModel::dynObjectInitializeA(time0, flags);
}

void Governor::setInitialLimitPolicy(std::uint32_t flags)
{
    strictInitialLimitChecking =
        CHECK_CONTROLFLAG(flags, static_cast<std::uint32_t>(STRICT_GOVERNOR_LIMITS));
    initialSetpointOverdrive = 0.0;
}

double Governor::effectivePowerSetpoint(const IOdata& inputs) const
{
    return inputs[govpSetInLocation] + initialSetpointOverdrive;
}

std::string_view Governor::canonicalValveLimitName(std::string_view param)
{
    if (param == "vmax") {
        return "pmax";
    }
    if (param == "vmin") {
        return "pmin";
    }
    return param;
}

bool Governor::adjustInitialUpperLimit(double initialValue, std::string_view limitName)
{
    constexpr double initializationTolerance = 1e-7;
    if (initialValue <= Pmax) {
        return true;
    }
    if (initialValue <= Pmax + initializationTolerance) {
        Pmax = initialValue;
        delay.set("max", Pmax);
        return true;
    }
    if (strictInitialLimitChecking) {
        return false;
    }

    const double originalLimit = Pmax;
    Pmax = initialValue;
    delay.set("max", Pmax);
    logging::warning(this,
                     "{} initial value {} exceeds upper limit {}; adjusting upper limit to {}",
                     std::string{limitName},
                     initialValue,
                     originalLimit,
                     Pmax);
    return true;
}
// initial conditions
static IOdata gKNullVec;

void Governor::dynObjectInitializeB(const IOdata& inputs,
                                    const IOdata& desiredOutput,
                                    IOdata& fieldSet)
{
    if (desiredOutput.empty()) {
        fieldSet[0] = inputs[govOmegaInLocation];
        cb.dynInitializeB(fieldSet, gKNullVec, fieldSet);
        dbb.dynInitializeB(fieldSet, gKNullVec, fieldSet);
        const double omegaPower = fieldSet[0];

        fieldSet[0] = Pset + omegaPower;
        delay.dynInitializeB(fieldSet, gKNullVec, fieldSet);
        fieldSet[0] = Pset + omegaPower;
    } else {
        if (!std::isfinite(desiredOutput[0]) ||
            !adjustInitialUpperLimit(desiredOutput[0], "governor initial output")) {
            throw InvalidParameterValue("governor initial output outside upper limit");
        }
        const double power = desiredOutput[0];
        fieldSet[0] = inputs[govOmegaInLocation];
        cb.dynInitializeB(fieldSet, gKNullVec, fieldSet);
        dbb.dynInitializeB(fieldSet, gKNullVec, fieldSet);
        const double omegaPower = fieldSet[0];

        fieldSet[0] = power;
        delay.dynInitializeB(gKNullVec, fieldSet, fieldSet);
        fieldSet.resize(2);
        fieldSet[1] = Pset = power - omegaPower;
    }
}

// residual
void Governor::residual(const IOdata& inputs,
                        const StateData& stateData,
                        double resid[],
                        const SolverMode& sMode)
{
    cb.blockResidual(inputs[govOmegaInLocation], 0, stateData, resid, sMode);
    dbb.blockResidual(cb.getBlockOutput(stateData, sMode), 0, stateData, resid, sMode);
    delay.blockResidual(dbb.getBlockOutput(stateData, sMode) + effectivePowerSetpoint(inputs),
                        0,
                        stateData,
                        resid,
                        sMode);
}

void Governor::timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*sMode*/)
{
    double out = cb.step(time, inputs[govOmegaInLocation]);

    out = dbb.step(time, out);
    delay.step(time, out + effectivePowerSetpoint(inputs));
}

void Governor::derivative(const IOdata& inputs,
                          const StateData& stateData,
                          double deriv[],
                          const SolverMode& sMode)
{
    IOdata blockInput{inputs[govOmegaInLocation]};  // deadband doesn't have any derivatives
    cb.derivative(blockInput, stateData, deriv, sMode);
    blockInput[0] = dbb.getOutput(blockInput, stateData, sMode) +
        effectivePowerSetpoint(inputs);  // gain from deadband +Pset
    delay.derivative(blockInput, stateData, deriv, sMode);
}

void Governor::jacobianElements(const IOdata& inputs,
                                const StateData& stateData,
                                MatrixData<double>& matrixData,
                                const IOlocs& inputLocs,
                                const SolverMode& sMode)
{
    cb.blockJacobianElements(
        inputs[govOmegaInLocation], 0, stateData, matrixData, inputLocs[govOmegaInLocation], sMode);

    MatrixDataSparse<double> delayJacobian;
    index_t frequencyLoc = cb.getOutputLoc(sMode);
    double output = cb.getOutput(gKNullVec, stateData, sMode);
    dbb.blockJacobianElements(output, 0, stateData, matrixData, frequencyLoc, sMode);

    output = dbb.getOutput(gKNullVec, stateData, sMode);
    frequencyLoc = dbb.getOutputLoc(sMode);
    delay.blockJacobianElements(
        output + effectivePowerSetpoint(inputs), 0, stateData, delayJacobian, 0, sMode);

    if (inputLocs[govpSetInLocation] != kNullLocation) {
        for (index_t pp = 0; pp < delayJacobian.size(); ++pp) {
            const auto element = delayJacobian.element(pp);
            if (element.col == 0) {
                matrixData.assign(element.row, frequencyLoc, element.data);
            } else {
                matrixData.assign(element.row, element.col, element.data);
            }
        }
    } else {
        for (index_t pp = 0; pp < delayJacobian.size(); ++pp) {
            const auto element = delayJacobian.element(pp);
            if (element.col == 0) {
                matrixData.assign(element.row, frequencyLoc, element.data);
                matrixData.assign(element.row, inputLocs[govpSetInLocation], element.data);
            } else {
                matrixData.assign(element.row, element.col, element.data);
            }
        }
    }

    /*
    copyReplicate(MatrixDataSparse *a2, index_t origCol, std::vector<index_t>
    newIndices, std::vector<double> mult)
    auto res = a2->dVec.begin();
          auto term = a2->dVec.end();

          while (res != term)
          {
                  if (std::get<adCol>(*res) == origCol)
                  {
                          for (index_t nn = 0; nn<newIndices.size(); ++nn)
                          {
                                  //dVec.push_back(cLoc(std::get<adRow>(*res),
    newIndices[nn], std::get<adVal>(*res)*mult[nn]));
                                  dVec.emplace_back(std::get<adRow>(*res),
    newIndices[nn], std::get<adVal>(*res)*mult[nn]);
                          }
                  }
                  else
                  {
                          dVec.push_back(*res);
                  }
                  ++res;
          }
          */
}

void Governor::rootTest(const IOdata& /*inputs*/,
                        const StateData& stateData,
                        double roots[],
                        const SolverMode& sMode)
{
    const IOdata blockInput{cb.getOutput(gKNullVec, stateData, sMode)};
    if (dbb.checkFlag(HAS_ROOTS)) {
        dbb.rootTest(blockInput, stateData, roots, sMode);
    }
    // cb should not have roots
    if (delay.checkFlag(HAS_ROOTS)) {
        delay.rootTest(blockInput, stateData, roots, sMode);
    }
}

void Governor::setFlag(std::string_view flag, bool val)
{
    try {
        GridSubModel::setFlag(flag, val);
    }
    catch (const UnrecognizedParameter&) {
        dbb.setFlag(flag, val);
    }
}
// set parameters
void Governor::set(std::string_view param, std::string_view val)
{
    try {
        GridSubModel::set(param, val);
    }
    catch (const UnrecognizedParameter&) {
        dbb.set(param, val);
    }
}

void Governor::set(std::string_view param, double val, units::unit unitType)
{
    if (param.empty() || param.front() == '#') {
        return;
    }
    if (!std::isfinite(val)) {
        throw InvalidParameterValue(param);
    }
    if (param == "r") {
        if (val == 0.0) {
            throw InvalidParameterValue(param);
        }
        (void)Governor::getModelDescription().trySetLocal(*this, "k", 1.0 / val);
        dbb.set("k", -K);
    } else if (param == "pmax") {
        (void)Governor::getModelDescription().trySetLocal(
            *this, param, convert(val, unitType, puMW, systemBasePower));
        delay.set("max", Pmax);
    } else if (param == "pmin") {
        (void)Governor::getModelDescription().trySetLocal(
            *this, param, convert(val, unitType, puMW, systemBasePower));
        delay.set("min", Pmin);
    } else if (param == "deadband") {
        deadbandHigh = convert(val, unitType, puHz, get("basefrequency", units::Hz));
        if (deadbandHigh > 1.0) {
            deadbandHigh = deadbandHigh - 1.0;
        }
        deadbandLow = -deadbandHigh;
        dbb.set("deadband", deadbandHigh);
    } else if (param == "deadbandhigh") {
        deadbandHigh = convert(val, unitType, puHz, get("basefrequency", units::Hz));
        if (deadbandHigh > 1.0) {
            deadbandHigh = deadbandHigh - 1.0;
        }
        dbb.set("deadbandhigh", deadbandHigh);
    } else if (param == "deadbandlow") {
        deadbandLow = -convert(val, unitType, puHz, get("basefrequency", units::Hz));
        if (deadbandLow > 0.95) {
            deadbandLow = deadbandLow - 1.0;
        }
        if (deadbandLow > 0) {
            deadbandLow = -deadbandLow;
        }
        dbb.set("deadbandlow", deadbandLow);
    } else if (isSetHandled(Governor::getModelDescription().trySet(*this, param, val, unitType))) {
        // Synchronize the blocks only after the converted parameter has been accepted.
        if (param == "k" || param == "droop") {
            dbb.set("k", -K);
        } else if (param == "t1") {
            cb.set("t1", T1);
        } else if (param == "t2") {
            cb.set("t2", T2);
        } else if (param == "t3") {
            delay.set("t1", T3);
        }
    } else {
        GridSubModel::set(param, val, unitType);
    }
}

double Governor::get(std::string_view param, units::unit unitType) const
{
    double out = kNullVal;
    if (param == "r") {
        out = 1.0 / K;
    } else if (param == "pmax") {
        out = convert(Pmax, puMW, unitType, systemBasePower);
    } else if (param == "pmin") {
        out = convert(Pmin, puMW, unitType, systemBasePower);
    } else if ((param == "deadband") || (param == "deadbandhigh")) {
        out = convert(deadbandHigh, puHz, unitType, GridSubModel::get("basefrequency", units::Hz));
    } else if (param == "deadbandlow") {
        out = convert(deadbandLow, puHz, unitType, GridSubModel::get("basefrequency", units::Hz));
    } else if (const auto value = Governor::getModelDescription().tryGet(*this, param, unitType)) {
        out = *value;
    } else {
        out = GridSubModel::get(param, unitType);
    }
    return out;
}

static const std::vector<stringVec> INPUT_NAMES_STR{
    {"omega", "frequency", "w", "f"},
    {"pset", "setpoint", "power"},
    {"pelec", "electricalpower", "electricaltorque"},
};

const std::vector<stringVec>& Governor::inputNames() const
{
    return INPUT_NAMES_STR;
}

static const std::vector<stringVec> OUTPUT_NAMES_STR{
    {"pmech", "power", "output", "p"},
};

const std::vector<stringVec>& Governor::outputNames() const
{
    return OUTPUT_NAMES_STR;
}

}  // namespace griddyn
