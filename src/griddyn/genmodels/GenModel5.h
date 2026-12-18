/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "GenModel4.h"
#include <string>

namespace griddyn::genmodels {

/// Fifth-order synchronous generator model.
class GenModel5: public GenModel4 {
  protected:
    /// Q-axis subtransient time (seconds).
    double Tqopp = 0.1;
    /// Armature time constant (seconds).
    double Taa = 0.0;
    /// D-axis subtransient time (seconds).
    double Tdopp = 0.8;
    /// D-axis subtransient reactance.
    double Xdpp = 0.175;
    /// Q-axis subtransient reactance.
    double Xqpp = 0.175;

  public:
    /// Construct a generator model with the supplied object name.
    explicit GenModel5(const std::string& objName = "genModel5_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    using GenModel4::set;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    // dynamics
    virtual void residual(const IOdata& inputs,
                          const StateData& stateData,
                          double resid[],
                          const SolverMode& sMode) override;
    virtual void derivative(const IOdata& inputs,
                            const StateData& stateData,
                            double deriv[],
                            const SolverMode& sMode) override;
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& stateData,
                                  MatrixData<double>& matrixData,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;
    virtual void algebraicUpdate(const IOdata& inputs,
                                 const StateData& stateData,
                                 double update[],
                                 const SolverMode& sMode,
                                 double alpha) override;
    double getFreq(const StateData& stateDataValue,
                   const SolverMode& sMode,
                   index_t* freqOffset = nullptr) const override;
    double getAngle(const StateData& stateDataValue,
                    const SolverMode& sMode,
                    index_t* angleOffset = nullptr) const override;
};

}  // namespace griddyn::genmodels
