/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "SundialsInterface.h"
#include <memory>
#include <string>

namespace griddyn::solvers {
/** @brief SolverInterface interfacing to the SUNDIALS kinsol solver
 */
class KinsolInterface: public SundialsInterface {
  public:
    /** @brief constructor*/
    explicit KinsolInterface(const std::string& objName = "kinsol");
    /** @brief constructor loading the SolverInterface structure*
@param[in] gds  the GridDynSimulation to link with
@param[in] sMode the SolverMode for the solver
*/
    KinsolInterface(GridDynSimulation* gds, const SolverMode& sMode);
    /** @brief destructor
     */
    virtual ~KinsolInterface();

    virtual std::unique_ptr<SolverInterface> clone(bool fullCopy = false) const override;

    virtual void cloneTo(SolverInterface* si, bool fullCopy = false) const override;
    virtual void allocate(count_t stateCount, count_t numRoots = 0) override;
    virtual void initialize(CoreTime time0) override;
    void restoreFromCheckpoint(CoreTime time) override;
    virtual void sparseReInit(SparseReinitMode sparseReinitMode) override;
    /// Reinitialize KLU and the KINSOL Jacobian as requested.
    virtual void kluReInit(SparseReinitMode sparseReinitMode, bool resetJacobian = true) override;
    int solve(CoreTime tStop, CoreTime& tReturn, StepMode stepMode = StepMode::NORMAL) override;
    /** Solve the same nonlinear equations with a line search on Newton steps. */
    int solveWithLineSearch(CoreTime tStop, CoreTime& tReturn);
    void setConstraints() override;

    void logSolverStats(PrintLevel logLevel, bool iconly = false) const override;
    void logErrorWeights(PrintLevel /*logLevel*/) const override {}
    [[nodiscard]] double get(std::string_view param) const override;
    void set(std::string_view param, double val) override;
    void set(std::string_view param, std::string_view val) override;
    // wrapper functions used by kinsol and ida to call the internal functions
    /// SUNDIALS callback for evaluating the KINSOL residual.
    friend int kinsolFunc(N_Vector state, N_Vector resid, void* userData);
    /// SUNDIALS callback for assembling the KINSOL Jacobian.
    friend int kinsolJac(N_Vector state,
                         N_Vector resid,
                         SUNMatrix J,
                         void* userData,
                         N_Vector tmp1,
                         N_Vector tmp2);

  private:
    int solveWithStrategy(CoreTime tStop, CoreTime& tReturn, int strategy);
    void applyIterationLimit();
    void pairedModeChanged();

    count_t max_setup_calls = 1;  //!< nonlinear iterations between Jacobian setups
    bool max_setup_calls_explicit = false;
    bool linearSetupReady = false;  //!< a previous partitioned solve left a usable factorization
    count_t partitionedDiagnosticCallCount = 0;
    count_t partitionedDiagnosticJacobianCallCount = 0;
#if MEASURE_TIMINGS > 0
    double kinTime = 0;  //!< the total time spent in kinsol
    double residTime = 0;  //!< the total time spent in the residual calls
    double jacTime = 0;  //!< the total time spent in the Jacobian calls
    double jac1Time = 0;  //!< the total time spent in the first Jacobian call
    double kinsol1Time = 0;  //!< the total time spent in kinsol
#endif
};

}  // namespace griddyn::solvers
