/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "KinsolInterface.h"

#include "../GridDynSimulation.h"
#include "../simulation/GridDynSimulationFileOps.h"
#include "SundialsMatrixData.h"
// #include "MatrixDataBoost.h"
#include "core/CoreExceptions.h"
#include "utilities/matrixCreation.h"
#include <kinsol/kinsol.h>
#include <kinsol/kinsol_ls.h>
#include <sunlinsol/sunlinsol_dense.h>

#ifdef GRIDDYN_ENABLE_KLU
#    include <sunlinsol/sunlinsol_klu.h>
#endif

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <format>
#include <map>
#include <memory>
#include <print>
#include <string>
#include <vector>

namespace griddyn::solvers {
int kinsolFunc(N_Vector state, N_Vector resid, void* userData);
int kinsolJac(N_Vector state,
              N_Vector resid,
              SUNMatrix j,
              void* userData,
              N_Vector tmp1,
              N_Vector tmp2);

#ifdef GRIDDYN_ENABLE_KLU
static int setupKluWithPivotRetry(SUNLinearSolver solver, SUNMatrix matrix)
{
    const int result = SUNLinSolSetup_KLU(solver, matrix);
    if (result != SUNLS_PACKAGE_FAIL_REC) {
        return result;
    }
    // A controller can switch from an interior equation to a limit without
    // changing sparsity. The old pivots can fail on a nonsingular matrix.
    const int reset = SUNLinSol_KLUReInit(solver, matrix, 0, SUNKLU_REINIT_PARTIAL);
    return reset == SUN_SUCCESS ? SUNLinSolSetup_KLU(solver, matrix) : reset;
}
#endif

// int kinsolAlgFunc (N_Vector u, N_Vector f, void *user_data);
// int kinsolAlgJacDense (long int N, N_Vector u, N_Vector f, DlsMat J, void *user_data,
// N_Vector tmp1, N_Vector tmp2);

KinsolInterface::KinsolInterface(const std::string& objName): SundialsInterface(objName)
{
    tolerance = 1e-8;
    mode.algebraic = true;
    mode.differential = false;
    max_iterations = 50;
}

KinsolInterface::KinsolInterface(GridDynSimulation* gds, const SolverMode& sMode):
    SundialsInterface(gds, sMode)
{
    tolerance = 1e-8;
    mode.algebraic = true;
    mode.differential = false;
    max_iterations = 50;
}

KinsolInterface::~KinsolInterface()
{
    // clear the memory,  the SundialsInterface destructor will clear the rest
    if (flags[INITIALIZED_FLAG]) {
        KINFree(&solverMem);
    }
}

std::unique_ptr<SolverInterface> KinsolInterface::clone(bool fullCopy) const
{
    std::unique_ptr<SolverInterface> si = std::make_unique<KinsolInterface>();
    KinsolInterface::cloneTo(si.get(), fullCopy);
    return si;
}

void KinsolInterface::cloneTo(SolverInterface* si, bool fullCopy) const
{
    SundialsInterface::cloneTo(si, fullCopy);
    auto* ai = dynamic_cast<KinsolInterface*>(si);
    if (ai == nullptr) {
        return;
    }
    ai->max_setup_calls = max_setup_calls;
    ai->max_setup_calls_explicit = max_setup_calls_explicit;
    // The factorization is owned by the source KINSOL instance and is not
    // cloned, so the destination must force a fresh linear setup.
    ai->linearSetupReady = false;
}

void KinsolInterface::allocate(count_t stateCount, count_t /*numRoots*/)
{
    // load the vectors
    if (stateCount == svsize) {
        return;
    }

    if (solverMem != nullptr) {
        KINFree(&(solverMem));
    }
    freeLinearSolver();
    linearSetupReady = false;
    solverMem = KINCreate(sunctx);
    checkFlag(solverMem, "KINCreate", 0);

    SundialsInterface::allocate(stateCount, 0);
}

// output solver stats
void KinsolInterface::logSolverStats(PrintLevel logLevel, bool /*iconly*/) const
{
    if (!flags[INITIALIZED_FLAG]) {
        return;
    }
    long int nni{0};
    long int nfe{0};
    long int nje{0};
    long int nfeD{0};
    int flag = KINGetNumNonlinSolvIters(solverMem, &nni);
    checkFlag(&flag, "KINGetNumNonlinSolvIters", 1);
    flag = KINGetNumFuncEvals(solverMem, &nfe);
    checkFlag(&flag, "KINGetNumFuncEvals", 1);

    flag = KINGetNumJacEvals(solverMem, &nje);
    checkFlag(&flag, "KINGetNumJacEvals", 1);
    flag = KINGetNumLinFuncEvals(solverMem, &nfeD);
    checkFlag(&flag, "KINGetNumLinFuncEvals", 1);

    auto logstr = std::format("Kinsoln Statistics: \n"
                              "Number of nonlinear iterations    = {}\n"
                              "Number of function evaluations    = {}\n"
                              "Number of Jacobian evaluations    = {}\n",
                              nni,
                              nfe,
                              nje);
    if (nfeD > 0) {
        logstr += std::format("Number of Jacobian function calls = {}\n", nfeD);
    }

    if (m_gds != nullptr) {
        logging::logTo(m_gds, m_gds, logLevel, logstr);
    } else {
        std::print("\n{}", logstr);
    }
}

void KinsolInterface::initialize(CoreTime /*t0*/)
{
    if (!flags[ALLOCATED_FLAG]) {
        throw InvalidSolverOperation(SOLVER_INITIAL_SETUP_ERROR,
                                     "cannot initialize solver before allocating state");
    }
    resetPerformanceStats();
    linearSetupReady = false;
    if (flags[DIRECT_LOGGING_FLAG]) {
        if (!(solverLogFile.empty())) {
            if (m_sundialsInfoFile == nullptr) {
                m_sundialsInfoFile = fopen(solverLogFile.c_str(), "w");
            }
        } else {
            if (m_sundialsInfoFile == nullptr) {
                solverLogFile = "kinsol.out";
                m_sundialsInfoFile = fopen("kinsol.out", "w");
            }
        }
    }

    int retval = KINSetUserData(solverMem, this);
    checkFlag(&retval, "KINSetUserData", 1);

    // retval = KINSetFuncNormTol (solverMem, 1.e-9);
    retval = KINSetFuncNormTol(solverMem, tolerance);
    checkFlag(&retval, "KINSetFuncNormTol", 1);

    // retval = KINSetScaledStepTol (solverMem, 1.e-9);
    retval = KINSetScaledStepTol(solverMem, tolerance / 100);
    checkFlag(&retval, "KINSetScaledStepTol", 1);

    // A parameter event can change the algebraic residual and its Jacobian.
    // Let KINSOL perform a fresh setup on the next solve instead of reusing
    // the pre-event nonlinear setup.
    retval = KINSetNoInitSetup(solverMem, SUNFALSE);
    checkFlag(&retval, "KINSetNoInitSetup", 1);

    if (!flags[INITIALIZED_FLAG]) {
        retval = KINInit(solverMem, kinsolFunc, state);

        checkFlag(&retval, "KINInit", 1);

#ifdef GRIDDYN_ENABLE_KLU
        if (flags[DENSE_FLAG]) {
            J = SUNDenseMatrix(svsize, svsize, sunctx);
            checkFlag(J, "SUNDenseMatrix", 0);
            /* Create KLU solver object */
            LS = SUNLinSol_Dense(state, J, sunctx);
            checkFlag(LS, "SUNLinSol_Dense", 0);
        } else {
            /* Create sparse SUNMatrix */
            J = SUNSparseMatrix(svsize, svsize, maxNNZ, CSR_MAT, sunctx);
            checkFlag(J, "SUNSparseMatrix", 0);

            /* Create KLU solver object */
            LS = SUNLinSol_KLU(state, J, sunctx);
            checkFlag(LS, "SUNLinSol_KLU", 0);
            LS->ops->setup = setupKluWithPivotRetry;

            retval = SUNLinSol_KLUSetOrdering(LS, 0);
            checkFlag(&retval, "SUNLinSol_KLUSetOrdering", 1);
            // A singular Newton matrix must be reported to KINSOL. Allowing
            // KLU to continue leaves a partial pivot permutation that can
            // fault during numeric factorization.
            SUNLinSol_KLUGetCommon(LS)->halt_if_singular = 1;
        }
#else
        J = SUNDenseMatrix(svsize, svsize, sunctx);
        checkFlag(J, "SUNSparseMatrix", 0);
        /* Create KLU solver object */
        LS = SUNLinSol_Dense(state, J, sunctx);
        checkFlag(LS, "SUNLinSol_Dense", 0);
#endif

        retval = KINSetLinearSolver(solverMem, LS, J);

        checkFlag(&retval, "KINSetLinearSolver", 1);
    }

    retval = KINSetJacFn(solverMem, kinsolJac);
    checkFlag(&retval, "KINSetJacFn", 1);

    // Exact Newton is useful for standalone algebraic solves, but it is
    // unnecessarily expensive for partitioned integration: KINSOL may take
    // several Newton iterations at one CVODE trial state.  Reuse the
    // Jacobian for a few iterations in that case unless the user explicitly
    // selected a different value.
    if ((mode.pairedOffsetIndex != kNullLocation) && !max_setup_calls_explicit) {
        max_setup_calls = 5;
    }
    retval = KINSetMaxSetupCalls(solverMem, max_setup_calls);
    checkFlag(&retval, "KINSetMaxSetupCalls", 1);

    retval = KINSetMaxSubSetupCalls(solverMem, 2);  // residual calls
    checkFlag(&retval, "KINSetMaxSubSetupCalls", 1);

    applyIterationLimit();

    flags.set(INITIALIZED_FLAG);
}

void KinsolInterface::restoreFromCheckpoint(CoreTime time)
{
    if (!flags[INITIALIZED_FLAG]) {
        throw InvalidSolverOperation(SOLVER_INVALID_STATE_ERROR,
                                     "cannot restore checkpoint before solver initialization");
    }
    resetPerformanceStats();
    linearSetupReady = false;
    partitionedDiagnosticCallCount = 0;
    partitionedDiagnosticJacobianCallCount = 0;
    int retval = KINSetNoInitSetup(solverMem, SUNFALSE);
    checkFlag(&retval, "KINSetNoInitSetup", 1);
    solveTime = time;
}

void KinsolInterface::sparseReInit(SparseReinitMode sparseReinitMode)
{
    linearSetupReady = false;
    if (flags[INITIALIZED_FLAG]) {
        int retval = KINSetNoInitSetup(solverMem, SUNFALSE);
        checkFlag(&retval, "KINSetNoInitSetup", 1);
    }
    kluReInit(sparseReinitMode);
}

void KinsolInterface::kluReInit(SparseReinitMode sparseReinitMode, bool resetJacobian)
{
    // A KLU reinitialization invalidates the factorization retained across
    // partitioned KINSOL solves, including reinitializations triggered from
    // the sparse-Jacobian callback itself.
    linearSetupReady = false;
    SundialsInterface::kluReInit(sparseReinitMode, resetJacobian);
}

void KinsolInterface::pairedModeChanged()
{
    if (flags[INITIALIZED_FLAG] && !max_setup_calls_explicit) {
        max_setup_calls = 5;
        int retval = KINSetMaxSetupCalls(solverMem, max_setup_calls);
        checkFlag(&retval, "KINSetMaxSetupCalls", 1);
    }
}

void KinsolInterface::set(std::string_view param, std::string_view val)
{
    if (trySetProperty(param, val)) {
        return;
    }
    SundialsInterface::set(param, val);
    if (param == "pair" || param == "pairedmode") {
        pairedModeChanged();
    }
}

void KinsolInterface::set(std::string_view param, double val)
{
    if (const auto* field = trySetProperty(param, val)) {
        if (field->name == "maxiterations") {
            applyIterationLimit();
        }
        return;
    }
    if ((param == "maxsetupcalls") || (param == "kinsolmaxsetupcalls")) {
        max_setup_calls = (val < 1.0) ? count_t{1} : static_cast<count_t>(val);
        max_setup_calls_explicit = true;
        if (flags[INITIALIZED_FLAG]) {
            int retval = KINSetMaxSetupCalls(solverMem, max_setup_calls);
            checkFlag(&retval, "KINSetMaxSetupCalls", 1);
        }
    } else {
        SundialsInterface::set(param, val);
        if (param == "pair" || param == "pairedmode") {
            pairedModeChanged();
        }
    }
}

void KinsolInterface::applyIterationLimit()
{
    int retval = KINSetNumMaxIters(solverMem, max_iterations);
    checkFlag(&retval, "KINSetNumMaxIters", 1);
}

double KinsolInterface::get(std::string_view param) const
{
    if (const auto value = tryGetProperty(param)) {
        return *value;
    }
    long int val = -1;
    if (param == "jac calls") {
        KINGetNumJacEvals(solverMem, &val);
    } else if (param == "nliterations") {
        KINGetNumNonlinSolvIters(solverMem, &val);
    } else if ((param == "maxsetupcalls") || (param == "kinsolmaxsetupcalls")) {
        return static_cast<double>(max_setup_calls);
#if MEASURE_TIMINGS > 0
    } else if (param == "kintime") {
        return kinTime;
    } else if (param == "residtime") {
        return residTime;
    } else if (param == "jactime") {
        return jacTime;
    } else if (param == "jac1time") {
        return jac1Time;
    } else if (param == "kin1time") {
        return kinsol1Time;
#endif
    } else {
        return SundialsInterface::get(param);
    }
    return static_cast<double>(val);
}

#define SHOW_MISSING_ELEMENTS 0

// #define KIN_NONE       0
// #define KIN_LINESEARCH 1
// #define KIN_PICARD     2
// #define KIN_FP         3
int KinsolInterface::solve(CoreTime tStop, CoreTime& tReturn, StepMode /*mode*/)
{
    return solveWithStrategy(tStop, tReturn, KIN_NONE);
}

int KinsolInterface::solveWithLineSearch(CoreTime tStop, CoreTime& tReturn)
{
    return solveWithStrategy(tStop, tReturn, KIN_LINESEARCH);
}

int KinsolInterface::solveWithStrategy(CoreTime tStop, CoreTime& tReturn, int strategy)
{
    // check if the multiple data sets are in use and if we should toggle the data to use
    solveTime = tStop;
    const auto jacobianCallsBefore = jacCallCount;
    const bool reusePreviousSetup = (mode.pairedOffsetIndex != kNullLocation) && linearSetupReady;
    std::vector<sunrealtype> partitionedStateBackup;
    if (mode.pairedOffsetIndex != kNullLocation) {
        const auto* stateValues = NVECTOR_DATA(use_omp, state);
        partitionedStateBackup.assign(stateValues, stateValues + svsize);
    }
    int setupFlag = KINSetNoInitSetup(solverMem, reusePreviousSetup ? SUNTRUE : SUNFALSE);
    checkFlag(&setupFlag, "KINSetNoInitSetup", 1);
    const bool performance = (m_gds != nullptr) && m_gds->isFlagSet(PARTITIONED_DIAGNOSTICS_FLAG) &&
        (mode.pairedOffsetIndex != kNullLocation);
    const auto solveStart =
        performance ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
#if MEASURE_TIMINGS > 0
    auto start_t = std::chrono::high_resolution_clock::now();

    int retval = KINSol(solverMem, state, strategy, scale, scale);
    auto stop_t = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed_t = stop_t - start_t;
    kinTime += elapsed_t.count();
    std::println("total solve time {}, {:5.3f}% in resid {:5.3f}%  in Jacobian",
                 kinTime,
                 residTime / kinTime * 100.0,
                 jacTime / kinTime * 100);
#else
    int retval = KINSol(solverMem, state, strategy, scale, scale);
#endif
    if ((retval == KIN_MXNEWT_5X_EXCEEDED) || (retval == KIN_MAXITER_REACHED) ||
        (retval == KIN_STEP_LT_STPTOL) || (retval == KIN_LSETUP_FAIL) ||
        (retval == KIN_LINSOLV_NO_RECOVERY) || (retval == KIN_LSOLVE_FAIL)) {
        // A retained factorization can be a poor Newton model after an ODE
        // trial state crosses a changing algebraic sparsity region.  Retry
        // the same solve from its original state with a fresh setup.  This is
        // a solver-level recovery; component models are evaluated normally.
        if (!partitionedStateBackup.empty()) {
            auto* stateValues = NVECTOR_DATA(use_omp, state);
            std::copy(partitionedStateBackup.begin(), partitionedStateBackup.end(), stateValues);
            linearSetupReady = false;
            // A failed KLU setup may have left a stale numeric/symbolic
            // factorization behind.  Discard it before retrying the same
            // Newton point.
            kluReInit(SparseReinitMode::REFACTOR, false);
            setupFlag = KINSetNoInitSetup(solverMem, SUNFALSE);
            checkFlag(&setupFlag, "KINSetNoInitSetup", 1);
            retval = KINSol(solverMem, state, strategy, scale, scale);
        }
    }
    if (performance) {
        performanceSolveTime +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - solveStart).count();
    }
    if (mode.pairedOffsetIndex != kNullLocation) {
        linearSetupReady =
            (retval >= 0) && (linearSetupReady || (jacCallCount > jacobianCallsBefore));
    } else if (retval < 0) {
        linearSetupReady = false;
    }

#if SHOW_MISSING_ELEMENTS > 0
    if (retval == -11) {
        auto mvec = findMissing(&a1);
        if (mvec.size() > 0) {
            stringVec sL;
            m_gds->getStateName(sL, mode);
            for (auto mv : mvec) {
                std::format("state[{}]{} following state {} is singular\n",
                            mv,
                            sL[mv].c_str(),
                            sL[mv - 1].c_str());
            }
        } else {
            // stringVec sL;
            // m_gds->getStateName(sL, mode);
            // auto mrvec=findRank(&a1);
        }
    } else if (retval < 0) {
        auto mvec = findMissing(&a1);
    }
#endif
    // KINSOL distinguishes a converged initial guess from convergence after
    // iterations. Both are successful solves for GridDyn callers, whose
    // success contract is FUNCTION_EXECUTION_SUCCESS (zero).
    if (retval == KIN_INITIAL_GUESS_OK) {
        retval = FUNCTION_EXECUTION_SUCCESS;
    } else if (retval == KIN_STEP_LT_STPTOL) {
        // A small Newton step alone is not proof of convergence. It also has
        // the same numeric value as GridDyn's SOLVER_ROOT_FOUND status, so it
        // must not escape as a positive solver result.
        retval = SOLVER_CONVERGENCE_ERROR;
    }
    if (retval >= 0) {
        tReturn = solveTime;
    } else if (m_gds != nullptr) {
        tReturn = m_gds->getSimulationTime();
    } else {
        tReturn = solveTime;
    }
    ++solverCallCount;
    if (retval == KIN_REPTD_SYSFUNC_ERR) {
        retval = SOLVER_INVALID_STATE_ERROR;
    }
    return retval;
}

void KinsolInterface::setConstraints()
{
    if (m_gds->hasConstraints()) {
        N_VConst(ZERO, consData);
        m_gds->getConstraints(NVECTOR_DATA(use_omp, consData), mode);
        KINSetConstraints(solverMem, consData);
    }
}

// function not in the class
// KINSOL C functions

/// Evaluate the algebraic residual for the KINSOL nonlinear solver.
int kinsolFunc(N_Vector state, N_Vector resid, void* userData)
{
    auto* sd = static_cast<KinsolInterface*>(userData);
    if (sd->m_gds == nullptr) {
        return FUNCTION_EXECUTION_FAILURE;
    }
    sd->funcCallCount++;
    const bool performance = (sd->m_gds != nullptr) &&
        sd->m_gds->isFlagSet(PARTITIONED_DIAGNOSTICS_FLAG) &&
        (sd->mode.pairedOffsetIndex != kNullLocation);
    const auto residualStart =
        performance ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    const bool partitionedTrace = (sd->m_gds != nullptr) &&
        sd->m_gds->isFlagSet(PARTITIONED_DIAGNOSTICS_FLAG) &&
        (sd->mode.pairedOffsetIndex != kNullLocation) &&
        (++sd->partitionedDiagnosticCallCount <= 8);
    if (partitionedTrace) {
        std::println("KINSOL algebraic residual callback {} at time={} state_size={}",
                     sd->funcCallCount,
                     static_cast<double>(sd->solveTime),
                     sd->size());
        sd->m_gds->partitionedDiagnostic(
            std::format("KINSOL algebraic residual callback {} at time={} state_size={}",
                        sd->funcCallCount,
                        static_cast<double>(sd->solveTime),
                        sd->size()));
    }
#if MEASURE_TIMINGS > 0
    auto start_t = std::chrono::high_resolution_clock::now();

    int ret = sd->m_gds->residualFunction(sd->solveTime,
                                          NVECTOR_DATA(sd->use_omp, state),
                                          nullptr,
                                          NVECTOR_DATA(sd->use_omp, resid),
                                          sd->mode);
    auto stop_t = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed_t = stop_t - start_t;
    sd->residTime += elapsed_t.count();
#else

    int ret = sd->m_gds->residualFunction(sd->solveTime,
                                          NVECTOR_DATA(sd->use_omp, state),
                                          nullptr,
                                          NVECTOR_DATA(sd->use_omp, resid),
                                          sd->mode);
#endif
    if (performance) {
        ++sd->performanceResidualCalls;
        sd->performanceResidualTime +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - residualStart).count();
    }
    if (partitionedTrace) {
        std::println("KINSOL algebraic residual callback {} returned {}", sd->funcCallCount, ret);
        sd->m_gds->partitionedDiagnostic(std::format(
            "KINSOL algebraic residual callback {} returned {}", sd->funcCallCount, ret));
    }
    if (sd->flags[PRINT_RESIDUALS]) {
        long int val = 0;
        KINGetNumNonlinSolvIters(sd->solverMem, &val);
        double* residuals = NVECTOR_DATA(sd->use_omp, resid);
        double* values = NVECTOR_DATA(sd->use_omp, state);
        std::println("Residual for {} at time ={} iteration {}",
                     sd->getName(),
                     static_cast<double>(sd->solveTime),
                     val);
        for (int kk = 0; kk < static_cast<int>(sd->svsize); ++kk) {
            std::println("value[{}] = {}, resid[{}]={}", kk, values[kk], kk, residuals[kk]);
        }
        std::println("---------------------------------");
    }
    if (sd->flags[FILE_CAPTURE_FLAG]) {
        if (!sd->stateFile.empty()) {
            sd->captureDiagnosticState(sd->solveTime,
                                       NVECTOR_DATA(sd->use_omp, state),
                                       nullptr,
                                       NVECTOR_DATA(sd->use_omp, resid));
        }
    }
    return ret;
}

/// Assemble the algebraic Jacobian for the KINSOL nonlinear solve.
int kinsolJac(N_Vector state,
              N_Vector /*f*/,
              SUNMatrix j,
              void* userData,
              N_Vector tmp1,
              N_Vector tmp2)
{
    auto* sd = static_cast<KinsolInterface*>(userData);
    if (sd->m_gds == nullptr) {
        return FUNCTION_EXECUTION_FAILURE;
    }
    const bool partitionedTrace = (sd->m_gds != nullptr) &&
        sd->m_gds->isFlagSet(PARTITIONED_DIAGNOSTICS_FLAG) &&
        (sd->mode.pairedOffsetIndex != kNullLocation) &&
        (++sd->partitionedDiagnosticJacobianCallCount <= 8);
    if (partitionedTrace) {
        std::println("KINSOL algebraic Jacobian callback {} at time={} state_size={}",
                     sd->partitionedDiagnosticJacobianCallCount,
                     static_cast<double>(sd->solveTime),
                     sd->size());
        sd->m_gds->partitionedDiagnostic(
            std::format("KINSOL algebraic Jacobian callback {} at time={} state_size={}",
                        sd->partitionedDiagnosticJacobianCallCount,
                        static_cast<double>(sd->solveTime),
                        sd->size()));
    }
    const int ret = sundialsJac(sd->solveTime, 0, state, nullptr, j, userData, tmp1, tmp2);
    if (partitionedTrace) {
        std::println("KINSOL algebraic Jacobian callback {} returned {}",
                     sd->partitionedDiagnosticJacobianCallCount,
                     ret);
        sd->m_gds->partitionedDiagnostic(
            std::format("KINSOL algebraic Jacobian callback {} returned {}",
                        sd->partitionedDiagnosticJacobianCallCount,
                        ret));
    }
    return ret;
}

}  // namespace griddyn::solvers
