/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "fmiObjects.h"
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
/// The co-simulation calls take one derivative order per value reference. Every reference in a
/// call uses the same order, so the vector is built for the request rather than cached.
std::vector<fmi2Integer> derivativeOrders(const FmiVariableSet& vars, int order)
{
    if (order < 1) {
        throw std::invalid_argument("Derivative order must be positive");
    }
    if (vars.getType() != FmiVariableType::REAL) {
        throw std::invalid_argument("Derivatives require real variables");
    }
    return std::vector<fmi2Integer>(vars.getVrCount(), static_cast<fmi2Integer>(order));
}
}  // namespace

Fmi2CoSimObject::Fmi2CoSimObject(fmi2Component cmp,
                                 std::shared_ptr<const FmiInfo> keyInfo,
                                 std::shared_ptr<const FmiCommonFunctions> comFunc,
                                 std::shared_ptr<const FmiCoSimFunctions> csFunc):
    Fmi2Object(cmp, std::move(keyInfo), std::move(comFunc)), CoSimFunctions(std::move(csFunc)),
    stepPending(false)
{
}

void Fmi2CoSimObject::setInputDerivatives(int order, const fmi2Real dIdt[])
{
    if (!CoSimFunctions->fmi2SetRealInputDerivatives) {
        throw std::runtime_error("FMI 2 input derivatives are not available");
    }
    const auto orders = derivativeOrders(activeInputs, order);
    auto ret = CoSimFunctions->fmi2SetRealInputDerivatives(
        comp, activeInputs.getValueReferences(), activeInputs.getVrCount(), orders.data(), dIdt);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
}

void Fmi2CoSimObject::getOutputDerivatives(int order, fmi2Real dOdt[]) const
{
    if (!CoSimFunctions->fmi2GetRealOutputDerivatives) {
        throw std::runtime_error("FMI 2 output derivatives are not available");
    }
    const auto orders = derivativeOrders(activeOutputs, order);
    auto ret = CoSimFunctions->fmi2GetRealOutputDerivatives(
        comp, activeOutputs.getValueReferences(), activeOutputs.getVrCount(), orders.data(), dOdt);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
}

void Fmi2CoSimObject::doStep(fmi2Real currentCommunicationPoint,
                             fmi2Real communicationStepSize,
                             fmi2Boolean noSetFMUStatePriorToCurrentPoint)
{
    if (stepPending) {
        throw std::runtime_error("FMI 2 step is still pending");
    }
    auto ret = CoSimFunctions->fmi2DoStep(comp,
                                          currentCommunicationPoint,
                                          communicationStepSize,
                                          noSetFMUStatePriorToCurrentPoint);
    if (ret != fmi2Status::fmi2OK) {
        if (ret == fmi2Status::fmi2Pending) {
            stepPending = true;
        } else {
            handleNonOKReturnValues(ret);
        }
    } else {
        stepPending = false;
    }
}
void Fmi2CoSimObject::cancelStep()
{
    if (!stepPending || !CoSimFunctions->fmi2CancelStep) {
        throw std::runtime_error("FMI 2 step cancellation is not available");
    }
    auto ret = CoSimFunctions->fmi2CancelStep(comp);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
    if (ret == fmi2Status::fmi2OK || ret == fmi2Status::fmi2Warning) {
        stepPending = false;
    }
}

fmi2Real Fmi2CoSimObject::getLastStepTime() const
{
    if (!CoSimFunctions->fmi2GetRealStatus) {
        throw std::runtime_error("FMI 2 real status is not available");
    }
    fmi2Real lastTime{};
    auto ret =
        CoSimFunctions->fmi2GetRealStatus(comp, fmi2StatusKind::fmi2LastSuccessfulTime, &lastTime);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
    return lastTime;
}

bool Fmi2CoSimObject::isPending()
{
    if (!stepPending) {
        return false;
    }
    if (!CoSimFunctions->fmi2GetStatus) {
        throw std::runtime_error("FMI 2 asynchronous status is not available");
    }

    fmi2Status status{fmi2OK};
    auto ret = CoSimFunctions->fmi2GetStatus(comp, fmi2StatusKind::fmi2DoStepStatus, &status);
    if (ret != fmi2Status::fmi2OK) {
        handleNonOKReturnValues(ret);
    }
    if (status != fmi2Status::fmi2Pending) {
        stepPending = false;
        return false;
    }
    return true;
}

std::string Fmi2CoSimObject::getStatus() const
{
    if (stepPending) {
        if (!CoSimFunctions->fmi2GetStringStatus) {
            throw std::runtime_error("FMI 2 string status is not available");
        }
        fmi2String statusString{nullptr};
        auto ret = CoSimFunctions->fmi2GetStringStatus(comp,
                                                       fmi2StatusKind::fmi2PendingStatus,
                                                       &statusString);
        if (ret != fmi2Status::fmi2OK) {
            handleNonOKReturnValues(ret);
        }
        return statusString != nullptr ? std::string{statusString} : std::string{};
    }
    return "";
}
