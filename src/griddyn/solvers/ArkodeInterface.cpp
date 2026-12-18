/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "ArkodeInterface.h"

#include "../GridDynSimulation.h"
#include "../simulation/GridDynSimulationFileOps.h"
#include "core/CoreExceptions.h"
#include "gmlc/utilities/stringOps.h"
#include "gmlc/utilities/vectorOps.hpp"
#include <arkode/arkode.h>
#include <arkode/arkode_arkstep.h>

#ifdef GRIDDYN_ENABLE_KLU
#    include <sunlinsol/sunlinsol_klu.h>
#endif

#include <algorithm>
#include <cassert>
#include <cstdio>
#include <format>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <sunlinsol/sunlinsol_dense.h>
#include <vector>

namespace griddyn::solvers {
int arkodeFunc(sunrealtype time, N_Vector state, N_Vector dstateDt, void* userData);
int arkodeJac(sunrealtype time,
              N_Vector state,
              N_Vector dstateDt,
              SUNMatrix J,
              void* userData,
              N_Vector tmp1,
              N_Vector tmp2,
              N_Vector tmp3);

int arkodeRootFunc(sunrealtype time, N_Vector state, sunrealtype* gout, void* userData);

ArkodeInterface::ArkodeInterface(const std::string& objName): SundialsInterface(objName)
{
    mode.dynamic = true;
    mode.differential = true;
    mode.algebraic = false;
    max_iterations = 10000;
}

ArkodeInterface::ArkodeInterface(GridDynSimulation* gds, const SolverMode& sMode):
    SundialsInterface(gds, sMode)
{
    mode.dynamic = true;
    mode.differential = true;
    mode.algebraic = false;
    max_iterations = 10000;
}

ArkodeInterface::~ArkodeInterface()
{
    // clear variables for ARKStep to use
    if (solverMem != nullptr) {
        ARKodeFree(&solverMem);
    }
}

std::unique_ptr<SolverInterface> ArkodeInterface::clone(bool fullCopy) const
{
    std::unique_ptr<SolverInterface> si = std::make_unique<ArkodeInterface>();
    ArkodeInterface::cloneTo(si.get(), fullCopy);
    return si;
}

void ArkodeInterface::cloneTo(SolverInterface* si, bool fullCopy) const
{
    SundialsInterface::cloneTo(si, fullCopy);
    auto ai = dynamic_cast<ArkodeInterface*>(si);
    if (ai == nullptr) {
        return;
    }
    ai->maxStep = maxStep;
    ai->minStep = minStep;
    ai->step = step;
    ai->initialStepSpecified = initialStepSpecified;
    ai->explicitTable = explicitTable;
    ai->useCompensatedSums = useCompensatedSums;
}

void ArkodeInterface::allocate(count_t stateCount, count_t numRoots)
{
    // load the vectors
    if (stateCount == svsize) {
        return;
    }
    flags.reset(INITIALIZED_FLAG);

    a1.setRowLimit(stateCount);
    a1.setColLimit(stateCount);

    // update the rootCount
    rootCount = numRoots;
    rootsfound.resize(numRoots);

    // Allocate the SUNDIALS vectors before creating the ARKStep memory.  The
    // current ARKODE API takes the initial state vector at creation time.
    SundialsInterface::allocate(stateCount, numRoots);

    // Allocate the solver memory.
    if (solverMem != nullptr) {
        ARKodeFree(&(solverMem));
    }
    // The partitioned driver eliminates the algebraic variables with KINSOL
    // inside arkodeFunc, leaving an explicit ODE for ARKStep to integrate.
    solverMem = ARKStepCreate(arkodeFunc, nullptr, ZERO, state, sunctx);
    checkFlag(solverMem, "ARKStepCreate", 0);
    applyArkodeOptions();
}

void ArkodeInterface::applyArkodeOptions()
{
    int retval = ARKStepSetTableNum(solverMem, ARKODE_DIRK_NONE, explicitTable);
    checkFlag(&retval, "ARKStepSetTableNum", 1);

    retval = ARKodeSetUseCompensatedSums(solverMem, useCompensatedSums ? SUNTRUE : SUNFALSE);
    checkFlag(&retval, "ARKodeSetUseCompensatedSums", 1);
}

void ArkodeInterface::setMaxNonZeros(count_t nonZeroCount)
{
    SundialsInterface::setMaxNonZeros(nonZeroCount);
    a1.reserve(nonZeroCount);
    a1.clear();
}

void ArkodeInterface::set(std::string_view param, std::string_view val)
{
    if (trySetProperty(param, val)) {
        return;
    }
    if (param == "arkodetable" || param == "erktable") {
        auto tableName = gmlc::utilities::convertToLowerCase(val);
        if ((tableName == "default") || (tableName == "sofroniou") ||
            (tableName == "sofroniou_spaletta") || (tableName == "sofroniou-spaletta")) {
            explicitTable = ARKODE_SOFRONIOU_SPALETTA_5_3_4;
        } else if ((tableName == "ark436l2sa") || (tableName == "ark436l2sa_erk_6_3_4")) {
            explicitTable = ARKODE_ARK436L2SA_ERK_6_3_4;
        } else if ((tableName == "ark437l2sa") || (tableName == "ark437l2sa_erk_7_3_4")) {
            explicitTable = ARKODE_ARK437L2SA_ERK_7_3_4;
        } else if ((tableName == "ark324l2sa") || (tableName == "ark324l2sa_erk_4_2_3")) {
            explicitTable = ARKODE_ARK324L2SA_ERK_4_2_3;
        } else if ((tableName == "ssp4") || (tableName == "ssp_erk_4_2_3")) {
            explicitTable = ARKODE_SSP_ERK_4_2_3;
        } else if ((tableName == "ssp10") || (tableName == "ssp_erk_10_3_4")) {
            explicitTable = ARKODE_SSP_ERK_10_3_4;
        } else if ((tableName == "ark548l2sa") || (tableName == "ark548l2sa_erk_8_4_5")) {
            explicitTable = ARKODE_ARK548L2SA_ERK_8_4_5;
        } else if ((tableName == "ark548l2sab") || (tableName == "ark548l2sa_b") ||
                   (tableName == "ark548l2sab_erk_8_4_5")) {
            explicitTable = ARKODE_ARK548L2SAb_ERK_8_4_5;
        } else if ((tableName == "cashkarp") || (tableName == "cash_karp")) {
            explicitTable = ARKODE_CASH_KARP_6_4_5;
        } else if ((tableName == "dormandprince") || (tableName == "dormand_prince")) {
            explicitTable = ARKODE_DORMAND_PRINCE_7_4_5;
        } else if ((tableName == "fehlberg") || (tableName == "fehlberg_6_4_5")) {
            explicitTable = ARKODE_FEHLBERG_6_4_5;
        } else {
            throw InvalidParameterValue(val);
        }
        if ((solverMem != nullptr) && !flags[INITIALIZED_FLAG]) {
            applyArkodeOptions();
        }
    } else if ((param == "arkodecompensatedsums") || (param == "compensatedsums")) {
        auto sumsMode = gmlc::utilities::convertToLowerCase(val);
        if ((sumsMode == "on") || (sumsMode == "true") || (sumsMode == "yes")) {
            useCompensatedSums = true;
        } else if ((sumsMode == "off") || (sumsMode == "false") || (sumsMode == "no")) {
            useCompensatedSums = false;
        } else {
            throw InvalidParameterValue(val);
        }
        if ((solverMem != nullptr) && !flags[INITIALIZED_FLAG]) {
            applyArkodeOptions();
        }
    } else {
        SundialsInterface::set(param, val);
    }
}

void ArkodeInterface::set(std::string_view param, double val)
{
    if (const auto* field = trySetProperty(param, val)) {
        if (field->name == "maxiterations") {
            applyIterationLimit();
        }
        return;
    }
    bool checkStepUpdate = false;
    if (param == "step") {
        if ((maxStep < 0) || (maxStep == step)) {
            maxStep = val;
        }
        // The outer partitioned step is an initial/maximal step, not a lower
        // bound.  The solver must be able to reduce its internal step at a
        // discontinuity or during a stiff transient.
        if (!initialStepSpecified) {
            step = (maxStep > 0.0) ? 0.5 * maxStep : val;
        }
        checkStepUpdate = true;
    } else if ((param == "initialstep") || (param == "initstep")) {
        step = val;
        initialStepSpecified = true;
        checkStepUpdate = true;
    } else if (param == "maxstep") {
        maxStep = val;
        if (!initialStepSpecified && maxStep > 0.0) {
            step = 0.5 * maxStep;
        }
        checkStepUpdate = true;
    } else if (param == "minstep") {
        minStep = val;
        checkStepUpdate = true;
    } else {
        SundialsInterface::set(param, val);
    }

    if (checkStepUpdate) {
        if (flags[INITIALIZED_FLAG]) {
            if (maxStep >= 0.0) {
                ARKodeSetMaxStep(solverMem, maxStep);
            }
            if (minStep >= 0.0) {
                ARKodeSetMinStep(solverMem, minStep);
            }
            if (step > 0.0) {
                ARKodeSetInitStep(solverMem, step);
            }
        }
    }
}

void ArkodeInterface::applyIterationLimit()
{
    int retval = ARKodeSetMaxNumSteps(solverMem, max_iterations);
    checkFlag(&retval, "ARKodeSetMaxNumSteps", 1);
}

double ArkodeInterface::get(std::string_view param) const
{
    if (const auto value = tryGetProperty(param)) {
        return *value;
    }
    long int val = -1;
    if ((param == "resevals") || (param == "iterationcount")) {
        ARKodeGetNumRhsEvals(solverMem, 1, &val);
    } else if (param == "iccount") {
        val = icCount;
    } else if (param == "jac calls") {
        ARKodeGetNumJacEvals(solverMem, &val);
    } else {
        return SundialsInterface::get(param);
    }

    return static_cast<double>(val);
}

// output solver stats
void ArkodeInterface::logSolverStats(PrintLevel logLevel, bool /*iconly*/) const
{
    if (!flags[INITIALIZED_FLAG]) {
        return;
    }
    long int nni = 0;
    long int nst, nre, nfi, netf, ncfn, nge;
    sunrealtype tolsfac, hlast, hcur;

    int retval = ARKodeGetNumRhsEvals(solverMem, 0, &nre);
    checkFlag(&retval, "ARKodeGetNumExplicitRhsEvals", 1);
    retval = ARKodeGetNumRhsEvals(solverMem, 1, &nfi);
    checkFlag(&retval, "ARKodeGetNumImplicitRhsEvals", 1);

    retval = ARKodeGetNumNonlinSolvIters(solverMem, &nni);
    checkFlag(&retval, "ARKodeGetNumNonlinSolvIters", 1);
    retval = ARKodeGetNumNonlinSolvConvFails(solverMem, &ncfn);
    checkFlag(&retval, "ARKodeGetNumNonlinSolvConvFails", 1);

    retval = ARKodeGetNumSteps(solverMem, &nst);
    checkFlag(&retval, "ARKodeGetNumSteps", 1);
    retval = ARKodeGetNumErrTestFails(solverMem, &netf);
    checkFlag(&retval, "ARKodeGetNumErrTestFails", 1);

    retval = ARKodeGetNumGEvals(solverMem, &nge);
    checkFlag(&retval, "ARKodeGetNumGEvals", 1);
    ARKodeGetCurrentStep(solverMem, &hcur);

    ARKodeGetLastStep(solverMem, &hlast);
    ARKodeGetTolScaleFactor(solverMem, &tolsfac);

    auto logstr = std::format("Arkode Run Statistics: \n"
                              "Number of steps                    = {}\n"
                              "Number of rhs evaluations (explicit/implicit) = {}/{}\n"
                              "Number of Jacobian evaluations     = {}\n"
                              "Number of nonlinear iterations     = {}\n"
                              "Number of error test failures      = {}\n"
                              "Number of nonlinear conv. failures = {}\n"
                              "Number of root fn. evaluations     = {}\n"
                              "Current step                       = {}\n"
                              "Last step                          = {}\n"
                              "Tolerance scale factor             = {}\n",
                              nst,
                              nre,
                              nfi,
                              jacCallCount,
                              nni,
                              netf,
                              ncfn,
                              nge,
                              hcur,
                              hlast,
                              tolsfac);

    if (m_gds != nullptr) {
        logging::logTo(m_gds, m_gds, logLevel, logstr);
    } else {
        printf("\n%s", logstr.c_str());
    }
}

void ArkodeInterface::logErrorWeights(PrintLevel logLevel) const
{
    N_Vector eweight = NVECTOR_NEW(use_omp, svsize);
    N_Vector ele = NVECTOR_NEW(use_omp, svsize);

    sunrealtype* eldata = NVECTOR_DATA(use_omp, ele);
    sunrealtype* ewdata = NVECTOR_DATA(use_omp, eweight);
    int retval = ARKodeGetErrWeights(solverMem, eweight);
    checkFlag(&retval, "ARKodeGetErrWeights", 1);
    retval = ARKodeGetEstLocalErrors(solverMem, ele);
    checkFlag(&retval, "ARKodeGetEstLocalErrors ", 1);
    std::string logstr = "Error Weight\tEstimated Local Errors\n";
    for (index_t kk = 0; kk < svsize; ++kk) {
        std::format_to(std::back_inserter(logstr), "{}:{}\t{}\n", kk, ewdata[kk], eldata[kk]);
    }

    if (m_gds != nullptr) {
        logging::logTo(m_gds, m_gds, logLevel, logstr);
    } else {
        printf("\n%s", logstr.c_str());
    }
    NVECTOR_DESTROY(use_omp, eweight);
    NVECTOR_DESTROY(use_omp, ele);
}

static const std::map<int, std::string> arkodeRetCodes{
    {ARK_MEM_NULL, "The solver memory argument was NULL"},
    {ARK_ILL_INPUT, "One of the function inputs is illegal"},
    {ARK_NO_MALLOC, "The solver memory was not allocated by a call to CVodeMalloc"},
    {ARK_TOO_MUCH_WORK, "The solver took the maximum internal steps but could not reach tout"},
    {ARK_TOO_MUCH_ACC,
     "The solver could not satisfy the accuracy demanded by the user for some internal step"},
    {ARK_TOO_CLOSE, "t0 and tout are too close and user didn't specify a step size"},
    {ARK_LINIT_FAIL, "The linear solver's initialization function failed"},
    {ARK_LSETUP_FAIL, "The linear solver's setup function failed in an unrecoverable manner"},
    {ARK_LSOLVE_FAIL, "The linear solver's solve function failed in an unrecoverable manner"},
    {ARK_ERR_FAILURE, "The error test occurred too many times"},
    {ARK_MEM_FAIL, "A memory allocation failed"},
    {ARK_CONV_FAILURE, "convergence test failed too many times"},
    {ARK_BAD_T, "The time t is outside the last step taken"},
    {ARK_FIRST_RHSFUNC_ERR,
     "The user - provided derivative function failed recoverably on the first call"},
    {ARK_REPTD_RHSFUNC_ERR,
     "convergence test failed with repeated recoverable errors in the derivative function"},
    {ARK_RTFUNC_FAIL, "The rootfinding function failed in an unrecoverable manner"},
    {ARK_UNREC_RHSFUNC_ERR,
     "The user-provided right hand side function repeatedly returned a recoverable error "
     "flag, but the solver was unable to recover"},
    {ARK_BAD_K, "Bad K"},
    {ARK_BAD_DKY, "Bad DKY"},

};

void ArkodeInterface::initialize(CoreTime time0)
{
    if (!flags[ALLOCATED_FLAG]) {
        throw InvalidSolverOperation(SOLVER_INITIAL_SETUP_ERROR,
                                     "cannot initialize solver before allocating state");
    }
    // dynInitializeB CVode - Sundials

    int retval = ARKodeSetUserData(solverMem, this);
    checkFlag(&retval, "ARKodeSetUserData", 1);

    // guessState an initial condition
    m_gds->guessState(time0, stateData(), derivData(), mode);

    // ARKStepCreate is called during allocation, before GridDyn has populated
    // the initial operating point.  Reinitialize ARKStep here so its internal
    // copy of the solution uses the guessed state rather than the allocation
    // zero vector.
    retval = ARKStepReInit(solverMem, arkodeFunc, nullptr, time0, state);
    checkFlag(&retval, "ARKStepReInit", 1);

    if (rootCount > 0) {
        rootsfound.resize(rootCount);
        retval = ARKodeRootInit(solverMem, rootCount, arkodeRootFunc);
        checkFlag(&retval, "ARKodeRootInit", 1);
    }

    N_VConst(tolerance, abstols);

    retval = ARKodeSVtolerances(solverMem, tolerance / 100, abstols);
    checkFlag(&retval, "ARKodeSVtolerances", 1);

    applyIterationLimit();

    if (maxStep > 0.0) {
        retval = ARKodeSetMaxStep(solverMem, maxStep);
        checkFlag(&retval, "ARKodeSetMaxStep", 1);
    }
    if (minStep > 0.0) {
        retval = ARKodeSetMinStep(solverMem, minStep);
        checkFlag(&retval, "ARKodeSetMinStep", 1);
    }
    if (step > 0.0) {
        retval = ARKodeSetInitStep(solverMem, step);
        checkFlag(&retval, "ARKodeSetInitStep", 1);
    }
    setConstraints();
    solveTime = time0;
    flags.set(INITIALIZED_FLAG);
}

void ArkodeInterface::restoreFromCheckpoint(CoreTime time)
{
    if (!flags[INITIALIZED_FLAG]) {
        throw InvalidSolverOperation(SOLVER_INVALID_STATE_ERROR,
                                     "cannot restore checkpoint before solver initialization");
    }
    resetPerformanceStats();
    int retval = ARKStepReInit(solverMem, arkodeFunc, nullptr, time, state);
    checkFlag(&retval, "ARKStepReInit", 1);
    std::fill(rootsfound.begin(), rootsfound.end(), 0);
    solveTime = time;
}

void ArkodeInterface::sparseReInit(SparseReinitMode sparseReinitMode)
{
    kluReInit(sparseReinitMode);
}

void ArkodeInterface::setRootFinding(count_t numRoots)
{
    if (numRoots != static_cast<count_t>(rootsfound.size())) {
        rootsfound.resize(numRoots);
    }
    rootCount = numRoots;
    int retval = ARKodeRootInit(solverMem, numRoots, arkodeRootFunc);
    checkFlag(&retval, "ARKodeRootInit", 1);
}

void ArkodeInterface::getCurrentData()
{
    /*
int retval = CVodeGetConsistentIC(solverMem, state, deriv);
if (checkFlag(&retval, "CVodeGetConsistentIC", 1))
{
return(retval);
}
*/
}

int ArkodeInterface::solve(CoreTime tStop, CoreTime& tReturn, StepMode stepMode)
{
    // GridDyn can intentionally disable root finding for a diagnostic A/B run.  In that
    // mode rootCount is zero even though the model still reports its available roots.
    if (rootCount > 0) {
        assert(rootCount == m_gds->rootSize(mode));
    }
    ++solverCallCount;
    icCount = 0;
    double tret;
    int retval = ARKodeEvolve(
        solverMem, tStop, state, &tret, (stepMode == StepMode::NORMAL) ? ARK_NORMAL : ARK_ONE_STEP);
    tReturn = tret;
    solveTime = tret;
    checkFlag(&retval, "ARKodeEvolve", 1, false);

    // ARKode's RHS callback writes its argument while evaluating internal
    // stages; that vector is owned by ARKode, not by this interface.  Refresh
    // the derivative at the accepted endpoint before the partitioned driver
    // exposes it to the algebraic solver and model caches.  CVODE performs
    // the equivalent refresh with CVodeGetDky.
    if ((retval == ARK_SUCCESS) || (retval == ARK_TSTOP_RETURN)) {
        int dkyRet = ARKodeGetDky(solverMem, tret, 1, dstate_dt);
        checkFlag(&dkyRet, "ARKodeGetDky", 1);
    }

    if (retval == ARK_ROOT_RETURN) {
        retval = SOLVER_ROOT_FOUND;
    }
    return retval;
}

void ArkodeInterface::getRoots()
{
    int ret = ARKodeGetRootInfo(solverMem, rootsfound.data());
    checkFlag(&ret, "ARKodeGetRootInfo", 1);
}

void ArkodeInterface::loadMaskElements()
{
    std::vector<double> mStates(svsize, 0.0);
    m_gds->getVoltageStates(mStates.data(), mode);
    m_gds->getAngleStates(mStates.data(), mode);
    maskElements = gmlc::utilities::vecFindgt<double, index_t>(mStates, 0.5);
    tempState.resize(svsize);
    double* lstate = NV_DATA_S(state);
    for (auto& v : maskElements) {
        tempState[v] = lstate[v];
    }
}

// CVode C Functions
/// Evaluate the GridDyn right-hand side for the ARKODE integrator.
int arkodeFunc(sunrealtype time, N_Vector state, N_Vector dstateDt, void* userData)
{
    auto sd = reinterpret_cast<ArkodeInterface*>(userData);
    sd->funcCallCount++;
    if (sd->mode.pairedOffsetIndex != kNullLocation) {
        int ret = sd->m_gds->dynAlgebraicSolve(time,
                                               NVECTOR_DATA(sd->use_omp, state),
                                               NVECTOR_DATA(sd->use_omp, dstateDt),
                                               sd->mode);
        if (ret < FUNCTION_EXECUTION_SUCCESS) {
            return ret;
        }
    }
    int ret = sd->m_gds->derivativeFunction(time,
                                            NVECTOR_DATA(sd->use_omp, state),
                                            NVECTOR_DATA(sd->use_omp, dstateDt),
                                            sd->mode);
    if (sd->flags[FILE_CAPTURE_FLAG]) {
        if (!sd->stateFile.empty()) {
            sd->captureDiagnosticState(time,
                                       NVECTOR_DATA(sd->use_omp, state),
                                       NVECTOR_DATA(sd->use_omp, dstateDt),
                                       nullptr);
        }
    }
    return ret;
}

/// Evaluate GridDyn root functions for ARKODE event detection.
int arkodeRootFunc(sunrealtype time, N_Vector state, sunrealtype* gout, void* userData)
{
    auto sd = reinterpret_cast<ArkodeInterface*>(userData);
    sd->m_gds->rootFindingFunction(
        time, NVECTOR_DATA(sd->use_omp, state), sd->derivData(), gout, sd->mode);

    return FUNCTION_EXECUTION_SUCCESS;
}

/// Assemble the GridDyn right-hand-side Jacobian used by ARKODE.
int arkodeJac(sunrealtype time,
              N_Vector state,
              N_Vector dstateDt,
              SUNMatrix J,
              void* userData,
              N_Vector tmp1,
              N_Vector tmp2,
              N_Vector /*tmp3*/)
{
    return sundialsJac(time, 0.0, state, dstateDt, J, userData, tmp1, tmp2);
}

}  // namespace griddyn::solvers
