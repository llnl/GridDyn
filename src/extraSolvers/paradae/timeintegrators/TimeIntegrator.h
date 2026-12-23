/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/def.h"
#include "../equations/Equation.h"
#include "../math/PVector.h"
#include "../math/SMultiVector.h"
#include "../solvers/Newton.h"
#include <list>
#include <string>

namespace griddyn::paradae {

/// Time integration family used by the solver.
enum TiType { RK, BDF };

/// Status of a step attempt and any root event detected during it.
enum RCODE { OK, OK_ROOT, WARN_ROOT, ERRTEST_FAIL, NONLIN_FAIL };

/// Accepted history, trial endpoint, and root-event values for one integration stream.
struct DATA_Struct {
    /// Current accepted time, also stored in the newest history entry.
    Real t;  // t=tprev(0);
    /* Values at previous points. Should not be changed.*/
    /// Times of the accepted points, newest first.
    SMultiVector tprev;
    /// Continuous state values at the accepted points, newest first.
    SMultiVector xprev;
    SVector dxprev,  //!< Latest accepted derivative.
        gprev,  //!< Latest accepted root values.
        sprev;  //!< Latest accepted discrete state.

    /* Attempted dt. Should not be changed unless all the following conditions are met:
   - a root was on the way.
   - we do variable time steps.
   - we are in sequential mode.
*/
    /// Attempted step length. Sequential variable-step integration can shorten it to a root.
    Real used_dt;

    /* Values at the root, when one is found inside ]t,t+used_dt[ */
    /// Time of the detected root within the trial step.
    Real troot;
    /// Continuous state interpolated at the detected root.
    SVector xroot;
    SVector dxroot,  //!< Derivative at the detected root.
        groot,  //!< Root function values at the detected root.
        sroot;  //!< Discrete state at the detected root.

    /* Values calculated at next point. We insure consistency of:
   - tn=t+used_dt
   - xnext=x(tn)
   - dxnext=dx(tn)
   - gnext=g(tn)
   - snext=state(tn)
 */
    /// Trial continuous state at the end of the attempted step.
    SVector xnext;
    SVector dxnext,  //!< Derivative at the trial endpoint.
        gnext,  //!< Root function values at the trial endpoint.
        snext;  //!< Discrete state at the trial endpoint.

    /* Suggested dt
   - for next step, if we had a successful step
   - to redo the step, if the step failed because of the non linear solver or error estimation
 */
    /// Suggested length of the next step or the retry after a failure.
    Real next_dt;

    /// Allocate history and trial storage for the states, roots, and discrete variables.
    DATA_Struct(int size_x, int size_b, int size_g, int size_s);
    /// Accept the trial endpoint and rotate it into history. A root status truncates the history.
    void Rotate(RCODE rc = OK);
    /// Restore the trial values from the latest accepted point and reset the step suggestion.
    void RollBack();
    /// Shorten the trial step to the located root and use the event values as the endpoint.
    void SetNextAtRoot();
};

/// Common step, error-control, and root-handling interface for ParaDAE integrators.
class TimeIntegrator {
  protected:
    /// Number of continuous state variables.
    int size_x;
    /// Number of history points needed by the method.
    int nb_steps;
    /// Integration order.
    int order;
    /// Number of steps tracked by the integrator.
    int nb_steps_done;
    /// Relative error tolerance.
    Real rtol;
    /// Absolute error tolerances for the state components.
    SMultiVector atol;
    /// Limit on the change in step length.
    Real max_rfactor;

    /// Equation being integrated.
    Equation* equation;
    /// View of the discrete state used to evaluate the equations.
    PVector pstate;

    /// Whether the integrator is advancing within XBraid.
    bool do_braid;
    /// Whether the integrator adjusts the step length.
    bool do_varstep;
    /// Whether BDF needs variable-step coefficients without adaptive error control.
    bool do_falsevarstep;
    /// Whether implicit solves use dense Jacobian storage.
    bool dense_mat;

    /// Nonlinear solver used for implicit steps.
    Newton newton;

  public:
    TimeIntegrator()
    {
        do_braid = false;
        do_varstep = false;
        do_falsevarstep = false;
        dense_mat = true;
        nb_steps_done = 0;
    };
    virtual ~TimeIntegrator() {};
    /// Attempt one step using the supplied history and write the trial values and step status.
    virtual RCODE AdvanceStep(DATA_Struct& val, int iter_ref = 0) = 0;
    /// Return the number of continuous state variables.
    inline int GetSizeX() const { return size_x; };
    /// Return the history depth required by the method.
    inline int GetNbSteps() const { return nb_steps; };
    /// Select XBraid step handling.
    inline void SetBraid(bool do_braid_ = true) { do_braid = do_braid_; };
    /// Select dense Jacobian storage for implicit solves when enabled.
    virtual void SetDenseMatrix(bool dense_mat_ = true) { dense_mat = dense_mat_; };
    /// Configure Newton iteration limits, convergence tolerance, and Jacobian update policy.
    void SetNewtonSolverOpt(int max_iter, Real tol_, bool update)
    {
        newton = Newton(max_iter, tol_, update);
    };
    /// Copy the Newton solver configuration from another integrator.
    void CopyNewtonSolverOpt(const TimeIntegrator& ti) { newton = ti.newton; };
    /// Search the trial interval for an active root and evaluate the state at the crossing.
    bool CheckRoots(DATA_Struct& val);
    /// Apply the nonlinear solve, root search, and error-test results to the trial step.
    /// @param[in,out] val Trial data and suggested step length.
    /// @param success_solver Whether the nonlinear solve succeeded.
    /// @param found_root Whether an event was located during the step.
    /// @param success_error_test Whether the local truncation error passed the test.
    /// @return Step status after any rollback or adjustment to the root time.
    RCODE PostStep(DATA_Struct& val, bool success_solver, bool found_root, bool success_error_test);

    /// Return whether XBraid step handling is enabled.
    inline bool DoBraid() const { return do_braid; };
    /// Return writable access to the XBraid step-handling flag.
    inline bool& DoBraid() { return do_braid; };
    /// Check whether BDF uses variable-step coefficients without adaptive error control.
    inline bool DoFalseVarstep() const { return do_falsevarstep; };
    /// Return writable access to the variable-coefficient flag for nonadaptive steps.
    inline bool& DoFalseVarstep() { return do_falsevarstep; };
    /// Return whether the integrator adjusts its step length.
    inline bool DoVarstep() const { return do_varstep; };
    /// Return writable access to the adaptive step flag.
    inline bool& DoVarstep() { return do_varstep; };
    /// Return whether implicit solves use dense Jacobian storage.
    inline bool UseDenseMatrix() const { return dense_mat; };
    /// Return the view of the discrete state for equation evaluation.
    inline PVector GetPState() const { return pstate; };

    /// Return the integration order.
    inline int GetOrder() { return order; };
    /// Return the recorded number of completed steps.
    inline int GetNbStepsDone() { return nb_steps_done; };
    /// Return the equation associated with this integrator.
    inline Equation* GetEq() { return equation; };
    /// Return the method name used in diagnostics.
    virtual std::string GetName() { return "UnknownTI"; };
    /// Display the integration method and its coefficients.
    virtual void show() = 0;
    /// Return the integration method family.
    virtual TiType GetType() = 0;
    /// Set the relative error tolerance.
    inline void SetRTol(Real rtol_) { rtol = rtol_; };
    /// Copy the absolute error tolerances from the supplied vector.
    inline void SetATol(const Vector& atol_) { atol = atol_; };
    /// Set the limit on the change in step length.
    inline void SetMaxRFactor(Real max_rfactor_) { max_rfactor = max_rfactor_; };
    /// Return the limit on the change in step length.
    inline Real GetMaxRFactor() { return max_rfactor; };
};

}  // namespace griddyn::paradae
