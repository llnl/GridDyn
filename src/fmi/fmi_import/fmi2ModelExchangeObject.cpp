/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "fmiObjects.h"
#include <memory>
#include <string>
#include <utility>
#include <vector>

Fmi2ModelExchangeObject::Fmi2ModelExchangeObject(
    fmi2Component cmp,
    std::shared_ptr<const FmiInfo> keyInfo,
    std::shared_ptr<const FmiCommonFunctions> comFunc,
    std::shared_ptr<const FmiModelExchangeFunctions> meFunc):
    Fmi2Object(cmp, std::move(keyInfo), std::move(comFunc)),
    ModelExchangeFunctions(std::move(meFunc))
{
    numIndicators = info->getCounts("events");
    numStates = info->getCounts("states");
}

void Fmi2ModelExchangeObject::setMode(FmuMode mode)
{
    if (mode == currentMode) {
        return;
    }
    if (mode == FmuMode::CONTINUOUS_TIME_MODE) {
        if (currentMode == FmuMode::INSTANTIATED_MODE ||
            currentMode == FmuMode::INITIALIZATION_MODE) {
            // Exiting initialization enters Event Mode for Model Exchange.
            Fmi2Object::setMode(FmuMode::EVENT_MODE);
        }
        if (currentMode != FmuMode::EVENT_MODE) {
            throw FmiErrorException();
        }
        const auto eventInfo = finishEventIteration();
        if (eventInfo.terminateSimulation != 0) {
            throw FmiErrorException();
        }
        return;
    }
    if (currentMode == FmuMode::CONTINUOUS_TIME_MODE && mode == FmuMode::EVENT_MODE) {
        auto ret = ModelExchangeFunctions->fmi2EnterEventMode(comp);
        handleNonOKReturnValues(ret);
        currentMode = mode;
        return;
    }
    Fmi2Object::setMode(mode);
}

fmi2EventInfo Fmi2ModelExchangeObject::finishEventIteration()
{
    if (currentMode != FmuMode::EVENT_MODE) {
        throw FmiErrorException();
    }
    fmi2EventInfo result{};
    // The FMU must reach a fixed point of its discrete equations before continuous time resumes.
    for (int iteration = 0; iteration < 1000; ++iteration) {
        fmi2EventInfo update{};
        updateDiscreteStates(&update);
        result.nominalsOfContinuousStatesChanged =
            (result.nominalsOfContinuousStatesChanged != fmi2False ||
             update.nominalsOfContinuousStatesChanged != fmi2False) ?
            fmi2True :
            fmi2False;
        result.valuesOfContinuousStatesChanged =
            (result.valuesOfContinuousStatesChanged != fmi2False ||
             update.valuesOfContinuousStatesChanged != fmi2False) ?
            fmi2True :
            fmi2False;
        result.newDiscreteStatesNeeded = update.newDiscreteStatesNeeded;
        result.terminateSimulation = update.terminateSimulation;
        result.nextEventTimeDefined = update.nextEventTimeDefined;
        result.nextEventTime = update.nextEventTime;
        if (result.terminateSimulation != 0) {
            return result;
        }
        if (result.newDiscreteStatesNeeded == 0) {
            handleNonOKReturnValues(ModelExchangeFunctions->fmi2EnterContinuousTimeMode(comp));
            currentMode = FmuMode::CONTINUOUS_TIME_MODE;
            return result;
        }
    }
    throw FmiErrorException();
}

void Fmi2ModelExchangeObject::updateDiscreteStates(fmi2EventInfo* fmi2eventInfo)
{
    auto ret = ModelExchangeFunctions->fmi2NewDiscreteStates(comp, fmi2eventInfo);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
}
void Fmi2ModelExchangeObject::completedIntegratorStep(fmi2Boolean noSetFMUStatePriorToCurrentPoint,
                                                      fmi2Boolean* enterEventMode,
                                                      fmi2Boolean* terminatesSimulation)
{
    auto ret = ModelExchangeFunctions->fmi2CompletedIntegratorStep(comp,
                                                                   noSetFMUStatePriorToCurrentPoint,
                                                                   enterEventMode,
                                                                   terminatesSimulation);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
}
void Fmi2ModelExchangeObject::setTime(fmi2Real time)
{
    auto ret = ModelExchangeFunctions->fmi2SetTime(comp, time);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
}
void Fmi2ModelExchangeObject::setStates(const fmi2Real states[])
{
    auto ret = ModelExchangeFunctions->fmi2SetContinuousStates(comp, states, numStates);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
}
void Fmi2ModelExchangeObject::getDerivatives(fmi2Real derivatives[]) const
{
    auto ret = ModelExchangeFunctions->fmi2GetDerivatives(comp, derivatives, numStates);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
}
void Fmi2ModelExchangeObject::getEventIndicators(fmi2Real eventIndicators[]) const
{
    auto ret = ModelExchangeFunctions->fmi2GetEventIndicators(comp, eventIndicators, numIndicators);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
}
void Fmi2ModelExchangeObject::getStates(fmi2Real states[]) const
{
    auto ret = ModelExchangeFunctions->fmi2GetContinuousStates(comp, states, numStates);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
}
void Fmi2ModelExchangeObject::getStateNominals(fmi2Real nominalValues[]) const
{
    auto ret =
        ModelExchangeFunctions->fmi2GetNominalsOfContinuousStates(comp, nominalValues, numStates);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
}

std::vector<std::string> Fmi2ModelExchangeObject::getStateNames() const
{
    return info->getVariableNames("state");
}
