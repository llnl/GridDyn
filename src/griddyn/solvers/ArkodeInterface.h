/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "SundialsInterface.h"
#include <arkode/arkode_butcher_erk.h>
#include <memory>
#include <string>
#include <vector>

namespace griddyn::solvers {
/** @brief SolverInterface interfacing to the SUNDIALS arkode solver
 */
class ArkodeInterface: public SundialsInterface {
  public:
    count_t icCount =
        0;  //!< counter for the number of times the initial condition function was called

  private:
    MatrixDataSparse<double> a1;  //!< array structure for holding the Jacobian information

    std::vector<double> tempState;  //!< temporary holding location for a state vector
    double maxStep = -1.0;  //!< the maximum step size to take
    double minStep = -1.0;  //!< the minimum step size to take
    double step = 0.0;  //!< the current step size
    bool initialStepSpecified = false;  //!< whether the user supplied an initial step
    ARKODE_ERKTableID explicitTable = ARKODE_SOFRONIOU_SPALETTA_5_3_4;
    bool useCompensatedSums = true;

    void applyArkodeOptions();

  public:
    /** @brief constructor*/
    explicit ArkodeInterface(const std::string& objName = "arkode");
    /** @brief alternate constructor
@param[in] gds  the GridDynSimulation object to connect to
@param[in] sMode the SolverMode to solve For
*/
    ArkodeInterface(GridDynSimulation* gds, const SolverMode& sMode);
    /** @brief destructor*/
    virtual ~ArkodeInterface();

    virtual std::unique_ptr<SolverInterface> clone(bool fullCopy = false) const override;

    virtual void cloneTo(SolverInterface* si, bool fullCopy = false) const override;
    virtual void allocate(count_t stateCount, count_t numRoots = 0) override;
    virtual void initialize(CoreTime time0) override;
    bool supportsCheckpointRestore() const noexcept override { return true; }
    void restoreFromCheckpoint(CoreTime time) override;
    virtual void setMaxNonZeros(count_t nonZeroCount) override;
    virtual void sparseReInit(SparseReinitMode sparseReinitMode) override;
    virtual void getCurrentData() override;
    virtual int
        solve(CoreTime tStop, CoreTime& tReturn, StepMode stepMode = StepMode::NORMAL) override;
    virtual void getRoots() override;
    virtual void setRootFinding(count_t numRoots) override;

    virtual void logSolverStats(PrintLevel logLevel, bool iconly = false) const override;
    virtual void logErrorWeights(PrintLevel logLevel) const override;
    [[nodiscard]] double get(std::string_view param) const override;
    void set(std::string_view param, double val) override;
    void set(std::string_view param, std::string_view val) override;

    // declare friend some helper functions
    /// SUNDIALS callback for evaluating the ARKODE right-hand side.
    friend int arkodeFunc(sunrealtype time, N_Vector state, N_Vector dstateDt, void* userData);
    /// SUNDIALS callback for assembling the ARKODE Jacobian.
    friend int arkodeJac(sunrealtype time,
                         N_Vector state,
                         N_Vector dstateDt,
                         SUNMatrix J,
                         void* userData,
                         N_Vector tmp1,
                         N_Vector tmp2,
                         N_Vector tmp3);
    /// SUNDIALS callback for evaluating ARKODE root functions.
    friend int arkodeRootFunc(sunrealtype time, N_Vector state, sunrealtype* gout, void* userData);

  protected:
    /// Apply the configured integration iteration limit to ARKODE.
    void applyIterationLimit();

    /** load up masking element if needed*/
    void loadMaskElements();
};

}  // namespace griddyn::solvers
