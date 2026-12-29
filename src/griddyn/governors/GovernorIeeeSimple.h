/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Governor.h"
#include "../blocks/ControlBlock.h"
#include "../blocks/DeadbandBlock.h"
#include "../blocks/DelayBlock.h"
#include <string>
#include <vector>

namespace griddyn::governors {
/// Simple IEEE turbine governor model.
class GovernorIeeeSimple: public Governor {
  public:
  protected:
    double Pup = kBigNum;  //!< [pu] upper ramp limit
    double Pdown = kBigNum;  //!< [pu] lower ramp limit
  public:
    /// Construct a governor model with the supplied object name.
    explicit GovernorIeeeSimple(const std::string& objName = "govIeeeSimple_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    virtual ~GovernorIeeeSimple();
    const ModelDescription& getModelDescription() const override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;
    /// Enable signed servo rate limits in machine per unit per second.
    void setRampLimits(double lowerRate, double upperRate);
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    using Governor::set;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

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
    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;
    virtual void rootTest(const IOdata& inputs,
                          const StateData& stateData,
                          double roots[],
                          const SolverMode& sMode) override;
    virtual void rootTrigger(CoreTime time,
                             const IOdata& inputs,
                             const std::vector<int>& rootMask,
                             const SolverMode& sMode) override;

  protected:
    /** Return the valve (power) rate before rate and position limits are applied.
     * @param[in] inputs Governor inputs.
     * @param[in] diffState Differential states with the valve state first.
     */
    virtual double valveDemandRate(const IOdata& inputs, const double diffState[]) const;
    /** Recompute any algebraic outputs from the local states after an explicit step. */
    virtual void updateExplicitOutputs() {}

  private:
    bool rampLimitsEnabled = false;

    double powerLimitReleaseRate(const IOdata& inputs, const double diffState[]) const;
};

}  // namespace griddyn::governors
