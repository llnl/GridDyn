/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/def.h"
#include "../math/IPoly.h"
#include "../math/SVector.h"
#include "../math/Vector.h"
#include "../math/VirtualMatrix.h"
#include <string>

namespace griddyn::paradae {

/// Distinguish ordinary differential equations from differential-algebraic equations.
enum TypeEquation { ODE, DAE };

/// Store event activation, crossing directions, and root-search results for an equation.
class RootManager {
  public:
    /// Indexed event count for roots at prescribed times.
    int n_sroots;  // Number of scheduled roots
    /// Indexed event count for roots given by zero crossings.
    int n_uroots;  // Number of unscheduled roots
    /// Number of enabled zero-crossing roots.
    int n_uactive;  // Number of active unscheduled roots
    /// Number of enabled roots at prescribed times.
    int n_sactive;  // Number of active scheduled roots
                    // If a root is inactive, the code ignores it
    /// Number of discrete state components.
    int n_state;  // Size of the state vector, i.e. number of DOFs in space

    /// Activation mask in scheduled-root order followed by unscheduled-root order.
    SVector is_active;  // Vector of size n_sroots+n_uroots, that says if a root
                        // is active or not.  First n_sroots indices are for
                        // scheduled roots, with the following indices
                        // indicating activity for unscheduled roots

    /// Allowed crossing direction for each unscheduled root, using -1, +1, or 0 for either.
    SVector dir_root;  // Direction of the crossing that would create a discontinuity
                       //   -1: zero is crossed with g decreasing,
                       //    1: zero is crossed with g increasing,
                       //    0: both direction would create a discontinuity

    /// Times of the scheduled roots.
    SVector t_sroot;  // The times of the scheduled discontinuities
    /// Mask of roots detected at the selected event time.
    SVector iroot;  // Mask for which roots were crossed
    /// Time tolerance used to locate roots and group simultaneous events.
    Real tol;  // Root finding tolerance

    RootManager():
        n_sroots(0), n_uroots(0), n_uactive(0), n_sactive(0), n_state(0), is_active(0), dir_root(0),
        t_sroot(0), iroot(0), tol(0) {};
    /// Allocate root metadata for the given scheduled roots, unscheduled roots, and discrete state.
    RootManager(int n_sr, int n_ur, int n_st, Real tol_):
        n_sroots(n_sr), n_uroots(n_ur), n_uactive(0), n_sactive(0), n_state(n_st),
        is_active(n_sr + n_ur), dir_root(n_ur), t_sroot(n_sr), iroot(n_sr + n_ur), tol(tol_) {};
    /// Check whether any scheduled root is active.
    inline bool HasSRoots() const { return n_sactive > 0; };
    /// Check whether any unscheduled root is active.
    inline bool HasURoots() const { return n_uactive > 0; };
    /// Check whether any root is active.
    inline bool HasRoots() const { return (n_sactive > 0) || (n_uactive > 0); };
    /// Count the active scheduled roots.
    inline int GetNSActRoots() const { return n_sactive; };
    /// Count the active unscheduled roots.
    inline int GetNUActRoots() const { return n_uactive; };
    /// Count all active roots.
    inline int GetNActRoots() { return n_sactive + n_uactive; };
    /// Return the number of registered scheduled roots.
    inline int GetNSRoots() const { return n_sroots; };
    /// Return the number of registered unscheduled roots.
    inline int GetNURoots() const { return n_uroots; };
    /// Return the total number of registered roots.
    inline int GetNRoots() { return n_sroots + n_uroots; };
};

/// Model equations, initial conditions, Jacobians, and discrete events used by the integrators.
class Equation {
  protected:
    /// Number of continuous state components.
    int n;
    /// Number of uniform steps requested between the initial and final times.
    int N_unistep;
    /// Count of equation evaluations recorded by the implementation.
    int nb_calls;
    /// Count of root-function evaluations recorded by the implementation.
    int nb_calls_root;
    /// Count of Jacobian evaluations recorded by the implementation.
    int nb_calls_jac;
    Real t0,  //!< Initial integration time.
        Tmax;  //!< Final integration time.
    /// Equation name used in diagnostic output.
    std::string name;
    /// Initial values of the continuous state.
    SVector y0;
    /// Root configuration and results for the current equation.
    RootManager roots;

  public:
    Equation();
    virtual ~Equation() {};
    /// Evaluate the residual at the given time, states, and state derivatives.
    virtual void function(const Real t,
                          const Vector& y,
                          const Vector& dy,
                          const Vector& state,
                          Vector& Fydy) = 0;
    /// Form the implicit Jacobian by adding the derivative partials scaled by cj to the state
    /// partials.
    virtual void jacobian_ypcdy(const Real t,
                                const Vector& y,
                                const Vector& dy,
                                const Vector& state,
                                const Real cj,
                                Matrix& J);
    /// Evaluate the residual Jacobian with respect to the continuous state. Add it when requested.
    virtual void jacobian_y(const Real t,
                            const Vector& y,
                            const Vector& dy,
                            const Vector& state,
                            Matrix& Jy,
                            bool add = false);
    /// Evaluate the residual Jacobian with respect to the time derivatives. Add it when requested.
    virtual void jacobian_dy(const Real t,
                             const Vector& y,
                             const Vector& dy,
                             const Vector& state,
                             Matrix& Jdy,
                             bool add = false);
    /// Evaluate derivatives from the continuous and discrete state when the model permits it.
    virtual void Get_dy_from_y(const Real t, const Vector& y, const Vector& state, Vector& dy) = 0;
    /// Populate the continuous state with initial values at the specified time.
    virtual void init(const Real t, Vector& y) = 0;
    /// Return whether the model uses ordinary differential or differential-algebraic equations.
    virtual TypeEquation GetTypeEq() = 0;
    /// Return the equation name used in diagnostics.
    virtual std::string GetName() { return name; };
    // The root functions, implements g(x)=0
    /// Evaluate the unscheduled root functions at the current state.
    virtual void root_functions(const Real /*t*/,
                                const Vector& /*y*/,
                                const Vector& /*dy*/,
                                const Vector& /*state*/,
                                Vector& /*rv*/) {};
    // Change the state depending on which root is found (should be private?)
    /// Update the discrete state for the roots selected by the crossing mask.
    virtual void root_crossings(const Vector& /*iroot*/, Vector& /*state*/) {};
    /// Apply event-dependent updates to the continuous state and its derivatives at the root time.
    virtual void root_action(const Real /*troot*/,
                             Vector& /*yroot*/,
                             Vector& /*dyroot*/,
                             const Vector& /*iroot*/) {};
    // initialize the state
    /// Populate the initial discrete state at the given time.
    virtual void root_init_state(const Real /*t*/, Vector& /*state*/) {};
    // Check if a root has been crossed. If so, estimate the time t and change the state.
    /// Locate the first active root and update the endpoint time, root values, and discrete state.
    bool CheckAllRoots(IPoly& P, Real tlo, Vector& glo, Real& thi, Vector& ghi, Vector& state);
    // Check if a unscheduled root has been crossed. If so, estimate the time t.
    /// Locate the earliest qualifying zero crossing using interpolation over the trial step.
    bool CheckUnscheduledRoots(IPoly& P,
                               Real tlo,
                               Vector& glo,
                               Real& thi,
                               Vector& ghi,
                               Vector& iroot,
                               Vector& state);
    // Check if a scheduled root has been crossed. If so, find the time t.
    /// Find the earliest active scheduled time in the trial interval and return its index.
    bool CheckScheduledRoots(Real tlo, Real& thi, int& idx);

    /// Approximate the residual's state Jacobian with finite differences.
    void approx_jacobian_y(const Real t,
                           const Vector& y,
                           const Vector& dy,
                           const Vector& state,
                           Matrix& Jy,
                           bool add = false);
    /// Approximate the state Jacobian using the supplied baseline residual.
    void approx_jacobian_y(const Real t,
                           const Vector& y,
                           const Vector& dy,
                           const Vector& Fydy,
                           const Vector& state,
                           Matrix& Jy,
                           bool add = false);
    /// Approximate the residual's derivative Jacobian with finite differences.
    void approx_jacobian_dy(const Real t,
                            const Vector& y,
                            const Vector& dy,
                            const Vector& state,
                            Matrix& Jy,
                            bool add = false);
    /// Approximate the derivative Jacobian using the supplied baseline residual.
    void approx_jacobian_dy(const Real t,
                            const Vector& y,
                            const Vector& dy,
                            const Vector& Fydy,
                            const Vector& state,
                            Matrix& Jy,
                            bool add = false);

    /// Return the number of continuous state components.
    inline int GetM() const { return n; };
    /// Set the initial integration time.
    inline void SetT0(Real t0_) { t0 = t0_; };
    /// Set the final integration time.
    inline void SetTmax(Real Tmax_) { Tmax = Tmax_; };
    /// Set the requested number of uniform steps.
    inline void SetNsteps(int N_unistep_) { N_unistep = N_unistep_; };
    /// Return the initial integration time.
    inline Real GetT0() { return t0; };
    /// Return the final integration time.
    inline Real GetTmax() { return Tmax; };
    /// Return the requested number of uniform steps.
    inline int GetNsteps() { return N_unistep; };
    /// Return the recorded equation evaluation count.
    inline int GetNbFunCalls() { return nb_calls; };
    /// Return the recorded Jacobian evaluation count.
    inline int GetNbJacCalls() { return nb_calls_jac; };
    /// Return the recorded root-function evaluation count.
    inline int GetNbRootCalls() { return nb_calls_root; };
    /// Check whether any event is active.
    inline bool HasEvents() { return roots.HasRoots(); };
    /// Check whether any scheduled event is active.
    inline bool HasSEvents() { return roots.HasSRoots(); };
    /// Check whether any unscheduled event is active.
    inline bool HasUEvents() { return roots.HasURoots(); };
    /// Return the total count of registered roots.
    inline int GetNRoots() { return roots.GetNRoots(); };
    /// Return the count of registered unscheduled roots.
    inline int GetNURoots() { return roots.GetNURoots(); };
    /// Return the count of registered scheduled roots.
    inline int GetNSRoots() { return roots.GetNSRoots(); };
    /// Return the root metadata and most recent crossing mask.
    inline const RootManager& GetRoots() const { return roots; };
    /// Return the size of the discrete state vector.
    virtual int GetNState() { return 0; };
};
}  // namespace griddyn::paradae
