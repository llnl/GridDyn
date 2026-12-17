/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "Equation.h"

namespace griddyn::paradae {

/// Adapt a right-hand-side ODE to the residual and Jacobian interface.
class Equation_ODE: public Equation {
  public:
    // Equation_ODE specific
    /// Evaluate the ODE right-hand side at the supplied time and states.
    virtual void function_ode(const Real t, const Vector& y, const Vector& state, Vector& dy) = 0;
    /// Evaluate the ODE right-hand-side Jacobian with respect to the continuous state.
    virtual void jacobian_ode(const Real t,
                              const Vector& y,
                              const Vector& state,
                              Matrix& Jy,
                              bool add = false);
    /// Approximate the ODE Jacobian with finite differences.
    void approx_jacobian_ode(const Real t,
                             const Vector& y,
                             const Vector& state,
                             Matrix& J,
                             bool add = false);
    /// Approximate the ODE Jacobian using an existing right-hand-side evaluation.
    void approx_jacobian_ode(const Real t,
                             const Vector& y,
                             const Vector& fy,
                             const Vector& state,
                             Matrix& J,
                             bool add = false);

    // Redefinition of inherited virtual methods
    virtual ~Equation_ODE() {};
    /// Form the ODE residual by subtracting the supplied derivative from the right-hand side.
    virtual void function(const Real t,
                          const Vector& y,
                          const Vector& dy,
                          const Vector& state,
                          Vector& Fydy);
    virtual void jacobian_y(const Real t,
                            const Vector& y,
                            const Vector& dy,
                            const Vector& state,
                            Matrix& J,
                            bool add = false);
    /// Write the derivative Jacobian for the residual, which is the negative identity.
    virtual void jacobian_dy(const Real t,
                             const Vector& y,
                             const Vector& dy,
                             const Vector& state,
                             Matrix& J,
                             bool add = false);
    virtual void Get_dy_from_y(const Real t, const Vector& y, const Vector& state, Vector& dy)
    {
        function_ode(t, y, state, dy);
    };
    virtual TypeEquation GetTypeEq() { return ODE; };
};
}  // namespace griddyn::paradae
