/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "GenModelClassical.h"
#include <string>

namespace griddyn::genmodels {

/// Third-order synchronous generator model.
class GenModel3: public GenModelClassical {
  protected:
    double Xl = 0.0;  //!< [pu] leakage reactance
    double Xdp = 0.35;  //!< [pu] d-axis transient reactance
    double E = 0;  //!< constant Eb' field
    double Xq = 0.85;  //!< [pu] q-axis reactance
    double Tdop = 8.0;  //!< [s]    d-axis time constant

  public:
    /// Construct a generator model with the supplied object name.
    explicit GenModel3(const std::string& objName = "genModel3_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    using GenModelClassical::set;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    // dynamics
    virtual void residual(const IOdata& inputs,
                          const StateData& sD,
                          double resid[],
                          const SolverMode& sMode) override;
    virtual void derivative(const IOdata& inputs,
                            const StateData& sD,
                            double deriv[],
                            const SolverMode& sMode) override;
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& sD,
                                  MatrixData<double>& md,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;
    virtual void algebraicUpdate(const IOdata& inputs,
                                 const StateData& sD,
                                 double update[],
                                 const SolverMode& sMode,
                                 double alpha) override;
    IOdata getMachineControllerSignals(const IOdata& inputs,
                                       const StateData& stateDataValue,
                                       const SolverMode& sMode) const override;
    MachineSignalDerivativeData
        getMachineControllerSignalDerivatives(const IOdata& inputs,
                                              const StateData& stateDataValue,
                                              const IOlocs& inputLocs,
                                              const SolverMode& sMode) const override;
};

}  // namespace griddyn::genmodels
