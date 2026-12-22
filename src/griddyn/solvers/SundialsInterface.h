/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "SolverInterface.h"
#include "utilities/MatrixDataSparse.hpp"
// SUNDIALS libraries
#include "griddyn/griddyn-config.h"  // Needed for GRIDDYN_ENABLE_OPENMP_SUNDIALS
#include "nvector/nvector_serial.h"
#include <sundials/sundials_context.h>
#include <sundials/sundials_errors.h>

#ifdef GRIDDYN_ENABLE_OPENMP_SUNDIALS
#    include "nvector/nvector_openmp.h"
#    include <omp.h>
#    define NVECTOR_DESTROY(omp, vec) (omp) ? N_VDestroy_OpenMP(vec) : N_VDestroy_Serial(vec)
#    define NVECTOR_NEW(omp, size)                                                                 \
        (omp) ? N_VNew_OpenMP(size, omp_get_max_threads(), sunctx) : N_VNew_Serial(size, sunctx)
#    define NVECTOR_DATA(omp, vec) (omp) ? NV_DATA_OMP(vec) : NV_DATA_S(vec)

#else
#    define NVECTOR_DESTROY(omp, vec) N_VDestroy_Serial(vec)
#    define NVECTOR_NEW(omp, size) N_VNew_Serial(size, sunctx)
#    define NVECTOR_DATA(omp, vec) NV_DATA_S(vec)
#endif

#include <cstdio>
#include <memory>
#include <string>
#include <sundials/sundials_linearsolver.h>
#include <sundials/sundials_types.h>
#include <sunmatrix/sunmatrix_sparse.h> /* access to sparse SUNMatrix */
#include <vector>

#define ONE SUN_RCONST(1.0)
#define ZERO SUN_RCONST(0.0)

#define MEASURE_TIMINGS 0

namespace griddyn::solvers {
/** Ensure that the SUNDIALS-backed solver types are registered with the
 * GridDyn solver factory before a solver type is looked up by name. */
void ensureSundialsFactories();

/// Return the raw data array for the supplied SUNDIALS vector.
inline double* nvecdata([[maybe_unused]] bool omp, N_Vector data)
{
    return (data != nullptr) ? NVECTOR_DATA(omp, data) : nullptr;
}

void sundialsErrorHandlerFunc(int line,
                              const char* function,
                              const char* file,
                              const char* msg,
                              SUNErrCode errorCode,
                              void* userData,
                              SUNContext sunctx);

#ifdef GRIDDYN_ENABLE_KLU
/** @brief check if the matrix is setup already
 *@param[in] J the matrix to check
 *@return true if the matrix has been loaded already false otherwise
 */
bool isSUNMatrixSetup(SUNMatrix J);

/** @brief convert an array data object to a SUNDIALS matrix
@param[in] md the matrix data to convert
@param[out] J the SUNDIALS matrix to store the data
@param[in] svsize the number of states representing the matrix
*/
void matrixDataToSUNMatrix(MatrixData<double>& md, SUNMatrix J, count_t svsize);

#endif
/** brief abstract base class for SUNDIALS based SolverInterface objects doesn't really do
anything on its own just provides common functionality to SUNDIALS SolverInterface objects
*/
class SundialsInterface: public SolverInterface {
  protected:
    count_t maxNNZ = 0;  //!< the maximum number of non-zeros that might be needed
    bool use_omp = false;  //!< helper variable to handle omp functionality
    N_Vector state = nullptr;  //!< state vector
    N_Vector dstate_dt = nullptr;  //!< dstate_dt information
    N_Vector abstols = nullptr;  //!< tolerance vector
    N_Vector consData = nullptr;  //!< constraint type Vector
    N_Vector scale = nullptr;  //!< scaling vector
    N_Vector types = nullptr;  //!< type data
    void* solverMem = nullptr;  //!< the memory used by a specific solver internally
    FILE* m_sundialsInfoFile = nullptr;  //!< direct file reference for input to the solver itself
    SUNMatrix J = nullptr;  //!< sundials matrix to use
    SUNLinearSolver LS = nullptr;  //!< the link to the linear solver to use
    SUNContext sunctx = nullptr;  //!< SUNDIALS context
    std::vector<sunindextype> sparsePattern;  //!< compressed sparse structure used by KLU

    // Temporary, opt-in performance instrumentation.  It is enabled only for a
    // paired solver when PARTITIONED_DIAGNOSTICS_FLAG is set, so the normal
    // solver path does not pay for the clock reads.
    count_t performanceResidualCalls = 0;  //!< Recorded residual evaluation count.
    count_t performanceJacobianCalls = 0;  //!< Recorded Jacobian evaluation count.
    count_t performanceRhsCalls = 0;  //!< Recorded right-hand-side evaluation count.
    count_t performanceAlgebraicCalls = 0;  //!< Recorded algebraic update count.
    count_t performanceDerivativeCalls = 0;  //!< Recorded derivative evaluation count.
    double performanceSolveTime = 0.0;  //!< Accumulated solver execution time in seconds.
    double performanceResidualTime = 0.0;  //!< Accumulated residual evaluation time in seconds.
    double performanceJacobianTime = 0.0;  //!< Accumulated Jacobian callback time in seconds.
    double performanceModelJacobianTime =
        0.0;  //!< Accumulated model Jacobian evaluation time in seconds.
    double performanceRhsTime = 0.0;  //!< Accumulated right-hand-side evaluation time in seconds.
    double performanceAlgebraicTime = 0.0;  //!< Accumulated algebraic update time in seconds.
    double performanceDerivativeTime = 0.0;  //!< Accumulated derivative evaluation time in seconds.

  public:
    /// Construct the shared SUNDIALS solver interface with the supplied diagnostic name.
    explicit SundialsInterface(const std::string& objName = "sundials");
    /** @brief constructor loading the SolverInterface structure*
@param[in] gds  the GridDynSimulation to link with
@param[in] sMode the SolverMode for the solver
*/
    SundialsInterface(GridDynSimulation* gds, const SolverMode& sMode);
    /** @brief destructor
     */
    virtual ~SundialsInterface();

    virtual std::unique_ptr<SolverInterface> clone(bool fullCopy = false) const override;

    virtual void cloneTo(SolverInterface* destination, bool fullCopy = false) const override;
    virtual double* stateData() noexcept override;
    virtual double* derivData() noexcept override;
    virtual const double* stateData() const noexcept override;
    virtual const double* derivData() const noexcept override;
    virtual double* typeData() noexcept override;
    virtual const double* typeData() const noexcept override;
    virtual void allocate(count_t stateCount, count_t numRoots) override;
    virtual void setMaxNonZeros(count_t nonZeroCount) override;
    [[nodiscard]] const Description& getSolverDescription() const override;

    /** @brief clear temporary partitioned-solver performance counters. */
    void resetPerformanceStats() noexcept;

    /** @brief get the dedicated memory space of the solver
@return a void pointer to the memory location of the solver specific memory
*/
    void* getSolverMem() const { return solverMem; }

    /// Callback that assembles a solver Jacobian with SUNDIALS derivative scaling.
    friend int sundialsJac(sunrealtype time,
                           sunrealtype cj,
                           N_Vector state,
                           N_Vector dstateDt,
                           SUNMatrix J,
                           void* userData,
                           N_Vector tmp1,
                           N_Vector tmp2);

  protected:
    /// Reinitialize sparse KLU storage, optionally clearing the Jacobian structure.
    virtual void kluReInit(SparseReinitMode sparseReinitMode, bool resetJacobian = true);
    /// Register the GridDyn error handler with the SUNDIALS context.
    void registerErrorHandler();
    /// Release the SUNDIALS linear solver and its associated resources.
    void freeLinearSolver();
};

int sundialsJac(sunrealtype time,
                sunrealtype cj,
                N_Vector state,
                N_Vector dstateDt,
                SUNMatrix J,
                void* userData,
                N_Vector tmp1,
                N_Vector tmp2);

}  // namespace griddyn::solvers
