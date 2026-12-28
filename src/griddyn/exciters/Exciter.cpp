/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "../Exciter.h"

#include "../Generator.h"
#include "../GridComponentHelperClasses.h"
#include "../GridPrimary.h"
#include "../gridDynDefinitions.hpp"
#include "ExciterAC7B.h"
#include "ExciterAC8B.h"
#include "ExciterDC1A.h"
#include "ExciterDC2A.h"
#include "ExciterESAC1A.h"
#include "ExciterESAC2A.h"
#include "ExciterESAC3A.h"
#include "ExciterESAC5A.h"
#include "ExciterESAC6A.h"
#include "ExciterESAC8B.h"
#include "ExciterESST1A.h"
#include "ExciterESST2A.h"
#include "ExciterESST3A.h"
#include "ExciterESST4B.h"
#include "ExciterESST7B.h"
#include "ExciterEXAC1.h"
#include "ExciterEXAC2.h"
#include "ExciterEXAC3.h"
#include "ExciterEXAC4.h"
#include "ExciterEXDC1.h"
#include "ExciterEXDC4.h"
#include "ExciterEXPIC1.h"
#include "ExciterEXST1.h"
#include "ExciterEXST2.h"
#include "ExciterEXST2A.h"
#include "ExciterEXST3.h"
#include "ExciterIEEET3.h"
#include "ExciterIEEET4.h"
#include "ExciterIEEET5.h"
#include "ExciterIEEEX1.h"
#include "ExciterIEEEX2.h"
#include "ExciterIEEEX3.h"
#include "ExciterIEEEX4.h"
#include "ExciterIEEEtype1.h"
#include "ExciterIEEEtype2.h"
#include "ExciterIEET5A.h"
#include "ExciterIEEX2A.h"
#include "ExciterLegacyVariants.h"
#include "ExciterSCRX.h"
#include "ExciterSEXS.h"
#include "ExciterST5B.h"
#include "ExciterST6B.h"
#include "ExciterST7B.h"
#include "ExciterST7C.h"
#include "ExciterURST5T.h"
#include "core/CoreObject.h"
#include "core/CoreObjectTemplates.hpp"
#include "core/ModelParameter.hpp"
#include "core/ObjectFactoryTemplates.hpp"
#include "core/coreDefinitions.hpp"
#include "solvers/SolverMode.hpp"
#include "units/units.hpp"
#include "utilities/MatrixData.hpp"
#include <algorithm>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn {
namespace exciters {
    namespace {
        // setup the object factories
        static ChildTypeFactory<ExciterDC1A, Exciter> gfeDc1a("exciter", "dc1a");  // NOLINT
        static ChildTypeFactory<ExciterDC2A, Exciter> gfeDc2a("exciter", "dc2a");  // NOLINT
        static ChildTypeFactory<ExciterDC1A, Exciter> gfeEsdc1a("exciter", "esdc1a");  // NOLINT
        static ChildTypeFactory<ExciterDC2A, Exciter> gfeEsdc2a("exciter", "esdc2a");  // NOLINT
        static ChildTypeFactory<ExciterDC2A, Exciter> gfeExdc2("exciter", "exdc2");  // NOLINT
        static ChildTypeFactory<ExciterAC7B, Exciter> gfeAc7b("exciter", "ac7b");  // NOLINT
        static ChildTypeFactory<ExciterAC8B, Exciter> gfeAc8b("exciter", "ac8b");  // NOLINT
        ChildTypeFactory<ExciterESAC8B, Exciter> gFeEsac8b("exciter", "esac8b");
        static ChildTypeFactory<ExciterESST1A, Exciter> gfeEsst1a("exciter", "esst1a");  // NOLINT
        static ChildTypeFactory<ExciterESST2A, Exciter> gfeEsst2a("exciter", "esst2a");  // NOLINT
        static ChildTypeFactory<ExciterESST3A, Exciter> gfeEsst3a("exciter", "esst3a");  // NOLINT
        static ChildTypeFactory<ExciterESST4B, Exciter> gfeEsst4b("exciter", "esst4b");  // NOLINT
        static ChildTypeFactory<ExciterEXPIC1, Exciter> gfeExpic1("exciter", "expic1");  // NOLINT
        static ChildTypeFactory<ExciterEXAC1, Exciter> gfeExac1("exciter", "exac1");  // NOLINT
        static ChildTypeFactory<ExciterEXAC1A, Exciter> gfeExac1a("exciter", "exac1a");  // NOLINT
        static ChildTypeFactory<ExciterIEET1A, Exciter> gfeIeet1a("exciter", "ieet1a");  // NOLINT
        static ChildTypeFactory<ExciterBBSEX1, Exciter> gfeBbsex1("exciter", "bbsex1");  // NOLINT
        static ChildTypeFactory<ExciterESAC1A, Exciter> gfeEsac1a("exciter", "esac1a");  // NOLINT
        static ChildTypeFactory<ExciterESAC2A, Exciter> gfeEsac2a("exciter", "esac2a");  // NOLINT
        static ChildTypeFactory<ExciterESAC5A, Exciter> gfeEsac5a("exciter", "esac5a");  // NOLINT
        static ChildTypeFactory<ExciterESAC6A, Exciter> gfeEsac6a("exciter", "esac6a");  // NOLINT
        static ChildTypeFactory<ExciterEXAC2, Exciter> gfeExac2("exciter", "exac2");  // NOLINT
        static ChildTypeFactory<ExciterEXAC3, Exciter> gfeExac3("exciter", "exac3");  // NOLINT
        static ChildTypeFactory<ExciterESAC3A, Exciter> gfeEsac3a("exciter", "esac3a");  // NOLINT
        static ChildTypeFactory<ExciterEXAC4, Exciter> gfeExac4("exciter", "exac4");  // NOLINT
        static ChildTypeFactory<ExciterEXST1, Exciter> gfeExst1("exciter", "exst1");  // NOLINT
        static ChildTypeFactory<ExciterEXST3, Exciter> gfeExst3("exciter", "exst3");  // NOLINT
        static ChildTypeFactory<ExciterIEEET4, Exciter> gfeIeeet4("exciter", "ieeet4");  // NOLINT
        static ChildTypeFactory<ExciterIEEET5, Exciter> gfeIeeet5("exciter", "ieeet5");  // NOLINT
        static ChildTypeFactory<ExciterIEET5A, Exciter> gfeIeet5a("exciter", "ieet5a");  // NOLINT
        static ChildTypeFactory<ExciterIEEEX3, Exciter> gfeIeeex3("exciter", "ieeex3");  // NOLINT
        static ChildTypeFactory<ExciterEXST2, Exciter> gfeExst2("exciter", "exst2");  // NOLINT
        static ChildTypeFactory<ExciterEXST2A, Exciter> gfeExst2a("exciter", "exst2a");  // NOLINT
        static ChildTypeFactory<ExciterIEEEX4, Exciter> gfeIeeex4("exciter", "ieeex4");  // NOLINT
        static ChildTypeFactory<ExciterEXDC4, Exciter> gfeExdc4("exciter", "exdc4");  // NOLINT
        static ChildTypeFactory<ExciterST5B, Exciter> gfeSt5b("exciter", "st5b");  // NOLINT
        static ChildTypeFactory<ExciterURST5T, Exciter> gfeUrst5t("exciter", "urst5t");  // NOLINT
        static ChildTypeFactory<ExciterEXDC1, Exciter> gfeExdc1("exciter", "exdc1");  // NOLINT
        static ChildTypeFactory<ExciterST5B, Exciter> gfeEsst5b("exciter", "esst5b");  // NOLINT
        static ChildTypeFactory<ExciterST6B, Exciter> gfeSt6b("exciter", "st6b");  // NOLINT
        static ChildTypeFactory<ExciterST6B, Exciter> gfeEsst6b("exciter", "esst6b");  // NOLINT
        static ChildTypeFactory<ExciterST7B, Exciter> gfeSt7b("exciter", "st7b");  // NOLINT
        static ChildTypeFactory<ExciterESST7B, Exciter> gfeEsst7b("exciter", "esst7b");  // NOLINT
        static ChildTypeFactory<ExciterST7C, Exciter> gfeSt7c("exciter", "st7c");  // NOLINT
        static ChildTypeFactory<ExciterIEEEtype1, Exciter> gfeType1("exciter", "type1");  // NOLINT
        ChildTypeFactory<ExciterIEEEtype1, Exciter> gFeIeeet1("exciter", "ieeet1");  // NOLINT
        ChildTypeFactory<ExciterIEEEtype2, Exciter> gFeIeeet2("exciter", "ieeet2");  // NOLINT
        ChildTypeFactory<ExciterIEEET3, Exciter> gFeIeeet3("exciter", "ieeet3");  // NOLINT
        ChildTypeFactory<ExciterIEEEX1, Exciter> gFeIeeex1("exciter", "ieeex1");  // NOLINT
        static ChildTypeFactory<ExciterIEEEX2, Exciter> gfeIeeex2("exciter", "ieeex2");  // NOLINT
        static ChildTypeFactory<ExciterIEEX2A, Exciter> gfeIeex2a("exciter", "ieex2a");  // NOLINT
        static TypeFactory<Exciter> gfeDefault(  // NOLINT
            "exciter",
            stringVec{"basic", "fast"},
            "type1");  // setup type 1 as the default
        static ChildTypeFactory<ExciterIEEEtype2, Exciter> gfeType2("exciter", "type2");  // NOLINT
        static ChildTypeFactory<ExciterSEXS, Exciter> gfeSexs("exciter", "sexs");  // NOLINT
        static ChildTypeFactory<ExciterSCRX, Exciter> gfeScrx("exciter", "scrx");  // NOLINT
    }  // namespace
}  // namespace exciters

Exciter::Exciter(const std::string& objName): GridSubModel(objName)
{
    m_inputSize = 4;
    m_outputSize = 1;
}

const ModelDescription& Exciter::getModelDescription() const
{
    static const auto description = ModelDescription::define<Exciter>(
        "Exciter",
        &GridSubModel::getModelDescription(),
        {parameter({"vref"}, &Exciter::Vref, units::one, "Per-unit voltage reference"),
         parameter({"ka"}, &Exciter::Ka, units::one, "Amplifier gain"),
         parameter({"ta"}, &Exciter::Ta, units::second, "Regulator time constant Ta"),
         parameter(
             {"vrmax", "urmax"}, &Exciter::Vrmax, units::one, "Per-unit regulator upper limit"),
         parameter(
             {"vrmin", "urmin"}, &Exciter::Vrmin, units::one, "Per-unit regulator lower limit"),
         parameter({"vbias"},
                   &Exciter::initialBias,
                   units::one,
                   "Initial bias when no desired field output is supplied"),
         state({"ef"}, units::one, 0, "Per-unit field voltage"),
         localState("operating_bias", &Exciter::vBias, "Retained operating bias", units::one),
         localState("limiter_active",
                    &Exciter::opFlags,
                    OUTSIDE_VOLTAGE_LIMITS,
                    "Regulator is in its limited branch"),
         localState("limiter_high",
                    &Exciter::opFlags,
                    TRIGGER_HIGH,
                    "Retained upper/lower limiter branch")});
    return description;
}

CoreObject* Exciter::clone(CoreObject* obj) const
{
    auto* gdE = cloneBase<Exciter, GridSubModel>(this, obj);
    if (gdE == nullptr) {
        return obj;
    }

    gdE->Ka = Ka;
    gdE->Ta = Ta;
    gdE->Vrmin = Vrmin;
    gdE->Vrmax = Vrmax;
    gdE->Vref = Vref;
    gdE->initialBias = initialBias;
    gdE->vBias = vBias;
    gdE->limitState = limitState;
    gdE->strictInitialLimitChecking = strictInitialLimitChecking;
    return gdE;
}

void Exciter::dynObjectInitializeA(CoreTime /*time0*/, std::uint32_t flags)
{
    setInitialLimitPolicy(flags);
    offsets.local().local.diffSize = 1;
    offsets.local().local.jacSize = 4;
    checkForLimits();
}

void Exciter::setInitialLimitPolicy(std::uint32_t flags)
{
    strictInitialLimitChecking =
        CHECK_CONTROLFLAG(flags, static_cast<std::uint32_t>(STRICT_EXCITER_LIMITS));
    // A new dynamic initialization must select its limiter branch from the
    // new operating point, rather than inherit a branch from a prior run.
    opFlags.reset(OUTSIDE_VOLTAGE_LIMITS);
    opFlags.reset(TRIGGER_HIGH);
}

bool Exciter::adjustInitialUpperLimit(double initialValue,
                                      double& upperLimit,
                                      std::string_view limitName,
                                      double fractionalHeadroom,
                                      double minimumHeadroom)
{
    constexpr double initializationTolerance = 1e-7;
    if (initialValue <= upperLimit) {
        return true;
    }
    if (initialValue <= upperLimit + initializationTolerance) {
        upperLimit = initialValue;
        return true;
    }
    if (strictInitialLimitChecking) {
        return false;
    }

    const double originalLimit = upperLimit;
    const double requiredShift = initialValue - originalLimit;
    upperLimit = initialValue + std::max(fractionalHeadroom * requiredShift, minimumHeadroom);
    logging::warning(this,
                     "{} initial value {} exceeds upper limit {}; adjusting upper limit to {}",
                     std::string{limitName},
                     initialValue,
                     originalLimit,
                     upperLimit);
    return true;
}

void Exciter::checkForLimits()
{
    if ((Vrmin > -21) || (Vrmax < 21)) {
        offsets.local().local.algRoots = 1;
    }
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
void Exciter::dynObjectInitializeB(const IOdata& inputs,
                                   const IOdata& desiredOutput,
                                   IOdata& fieldSet)
{
    auto* stateValues = m_state.data();
    const double voltage = inputs[VOLTAGE_IN_LOCATION];
    if (desiredOutput.empty() || (desiredOutput[0] == kNullVal)) {
        vBias = initialBias;
        stateValues[0] = (Vref + vBias - voltage) / Ka;
        fieldSet[0] = stateValues[0];
    } else {
        stateValues[0] = desiredOutput[0];

        vBias = voltage - Vref + (stateValues[0] / Ka);
        fieldSet[exciterVsetInLocation] = Vref;
    }
}

void Exciter::residual(const IOdata& inputs,
                       const StateData& stateData,
                       double resid[],
                       const SolverMode& solverMode)
{
    if (isAlgebraicOnly(solverMode)) {
        return;
    }
    auto offset = offsets.getDiffOffset(solverMode);
    const auto* exciterState = stateData.state + offset;
    const auto* exciterStateDerivatives = stateData.dstate_dt + offset;
    auto* residualValues = resid + offset;
    if (opFlags[OUTSIDE_VOLTAGE_LIMITS]) {
        residualValues[0] = -exciterStateDerivatives[0];
    } else {
        residualValues[0] =
            (((-exciterState[0]) + (Ka * (Vref + vBias - inputs[VOLTAGE_IN_LOCATION]))) / Ta) -
            exciterStateDerivatives[0];
    }
}

void Exciter::derivative(const IOdata& inputs,
                         const StateData& stateData,
                         double deriv[],
                         const SolverMode& solverMode)
{
    auto locations = offsets.getLocations(stateData, deriv, solverMode, this);
    const auto* exciterState = locations.diffStateLoc;
    auto* derivatives = locations.destDiffLoc;
    if (opFlags[OUTSIDE_VOLTAGE_LIMITS]) {
        derivatives[0] = 0.0;
    } else {
        derivatives[0] =
            ((-exciterState[0]) + (Ka * (Vref + vBias - inputs[VOLTAGE_IN_LOCATION]))) / Ta;
    }
}

void Exciter::jacobianElements(const IOdata& /*inputs*/,
                               const StateData& stateData,
                               MatrixData<double>& matrix,
                               const IOlocs& inputLocs,
                               const SolverMode& solverMode)
{
    if (isAlgebraicOnly(solverMode)) {
        return;
    }
    auto offset = offsets.getDiffOffset(solverMode);

    if (opFlags[OUTSIDE_VOLTAGE_LIMITS]) {
        matrix.assign(offset, offset, -stateData.cj);
    } else {
        matrix.assign(offset, offset, (-1.0 / Ta) - stateData.cj);
        matrix.assignCheckCol(offset, inputLocs[VOLTAGE_IN_LOCATION], -Ka / Ta);
    }
}

void Exciter::rootTest(const IOdata& inputs,
                       const StateData& stateData,
                       double root[],
                       const SolverMode& solverMode)
{
    auto offset = offsets.getDiffOffset(solverMode);
    const auto rootOffset = offsets.getRootOffset(solverMode);
    const double eField = stateData.state[offset];

    if (opFlags[OUTSIDE_VOLTAGE_LIMITS]) {
        root[rootOffset] = Vref + vBias - inputs[VOLTAGE_IN_LOCATION];
    } else {
        root[rootOffset] = std::min(Vrmax - eField, eField - Vrmin) + 0.0001;
        if (eField > Vrmax) {
            opFlags.set(TRIGGER_HIGH);
        }
    }
}

void Exciter::rootTrigger(CoreTime time,
                          const IOdata& inputs,
                          const std::vector<int>& rootMask,
                          const SolverMode& solverMode)
{
    const auto rootOffset = offsets.getRootOffset(solverMode);
    if (rootMask[rootOffset] != 0) {
        if (opFlags[OUTSIDE_VOLTAGE_LIMITS]) {
            logging::normal(this, "root trigger back in bounds");
            alert(this, JAC_COUNT_INCREASE);
            opFlags.reset(OUTSIDE_VOLTAGE_LIMITS);
            opFlags.reset(TRIGGER_HIGH);
        } else {
            opFlags.set(OUTSIDE_VOLTAGE_LIMITS);
            if (opFlags[TRIGGER_HIGH]) {
                logging::normal(this, "root trigger above bounds");
                m_state[limitState] -= 0.0001;
            } else {
                logging::normal(this, "root trigger below bounds");
                m_state[limitState] += 0.0001;
            }
            alert(this, JAC_COUNT_DECREASE);
        }
        const StateData stateData(time, m_state.data());

        derivative(inputs, stateData, m_dstate_dt.data(), cLocalSolverMode);
    }
}

ChangeCode Exciter::rootCheck(const IOdata& inputs,
                              const StateData& /*StateData*/,
                              const SolverMode& /*solverMode*/,
                              CheckLevel /*level*/)
{
    const double eField = m_state[0];
    ChangeCode ret = ChangeCode::NO_CHANGE;
    if (opFlags[OUTSIDE_VOLTAGE_LIMITS]) {
        const double test = Vref + vBias - inputs[VOLTAGE_IN_LOCATION];
        if (opFlags[TRIGGER_HIGH]) {
            if (test < 0) {
                opFlags.reset(OUTSIDE_VOLTAGE_LIMITS);
                opFlags.reset(TRIGGER_HIGH);
                alert(this, JAC_COUNT_INCREASE);
                ret = ChangeCode::JACOBIAN_CHANGE;
            }
        } else {
            if (test > 0) {
                opFlags.reset(OUTSIDE_VOLTAGE_LIMITS);
                alert(this, JAC_COUNT_INCREASE);
                ret = ChangeCode::JACOBIAN_CHANGE;
            }
        }
    } else {
        if (eField > Vrmax + 0.0001) {
            opFlags.set(TRIGGER_HIGH);
            opFlags.set(OUTSIDE_VOLTAGE_LIMITS);
            m_state[0] = Vrmax;
            alert(this, JAC_COUNT_DECREASE);
            ret = ChangeCode::JACOBIAN_CHANGE;
        } else if (eField < Vrmin - 0.0001) {
            opFlags.set(OUTSIDE_VOLTAGE_LIMITS);
            m_state[0] = Vrmin;
            alert(this, JAC_COUNT_DECREASE);
            ret = ChangeCode::JACOBIAN_CHANGE;
        }
    }
    return ret;
}

void Exciter::timestep(CoreTime time, const IOdata& inputs, const SolverMode& /*sMode*/)
{
    const auto diffOffset = offsets.getDiffOffset(cLocalSolverMode);
    derivative(inputs, emptyStateData, m_dstate_dt.data(), cLocalSolverMode);
    const double elapsed = time - prevTime;
    for (index_t index = 0; index < offsets.local().local.diffSize; ++index) {
        m_state[diffOffset + index] += elapsed * m_dstate_dt[diffOffset + index];
    }
    rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
    prevTime = time;
}

const std::vector<stringVec>& Exciter::inputNames() const
{
    static const std::vector<stringVec> inputNamesStr{
        {"voltage", "v", "volt"},
        {"vset", "setpoint", "voltageset"},
        {"pmech", "power", "mechanicalpower"},
        {"omega", "frequency", "w", "f"},
        {"id", "directaxiscurrent"},
        {"iq", "quadratureaxiscurrent"},
        {"vd", "directaxisvoltage"},
        {"vq", "quadratureaxisvoltage"},
        {"pe", "electricalpower"},
        {"te", "electricaltorque"},
        {"xadifd", "fieldcurrent"},
        {"vss", "stabilizersignal"},
        {"vuel", "underexcitationlimiter"},
        {"voel", "overexcitationlimiter"},
    };
    return inputNamesStr;
}

const std::vector<stringVec>& Exciter::outputNames() const
{
    static const std::vector<stringVec> outputNamesStr{
        {"e", "field", "exciter"},
    };
    return outputNamesStr;
}

bool Exciter::supportsLimiterSignal(ExciterLimiterSignal /*signal*/) const
{
    return false;
}

bool Exciter::providesLimiterFeedback(ExciterFeedbackSignal /*signal*/) const
{
    return false;
}

ExciterFeedbackData Exciter::getLimiterFeedback(ExciterFeedbackSignal /*signal*/,
                                                const IOdata& /*inputs*/,
                                                const StateData& /*stateData*/,
                                                const SolverMode& /*mode*/) const
{
    return {};
}

}  // namespace griddyn
