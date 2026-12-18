/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "RungeKutta_DIRK.h"
#include <string>
namespace griddyn::paradae {
/*!
Butcher tableau:
\f[\begin{array}{c|cc}
0&&\\
1&\frac{1}{2}&\frac{1}{2}\\\hline
(2)&\frac{1}{2}&\frac{1}{2}
\end{array}
\f]
*/
class ImpTrapezoidal: public RungeKutta_DIRK {
  public:
    /// Construct the integrator for the supplied equation.
    ImpTrapezoidal(Equation* eq);
    virtual std::string GetName() { return "RK_ImpTrap_2"; };
};
}  // namespace griddyn::paradae
