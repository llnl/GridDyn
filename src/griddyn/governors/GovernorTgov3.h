/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Governor.h"
#include <string>
#include <string_view>
#include <vector>

namespace griddyn::governors {
/** PSS/E TGOV3 steam governor with turbine and intercept-valve dynamics. */
class GovernorTgov3: public Governor {
  public:
    /// Construct a governor model with the supplied object name.
    explicit GovernorTgov3(const std::string& objName = "govTGOV3_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;
    using Governor::set;
    void set(std::string_view param, double value, units::unit unitType = units::defunit) override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;

    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs, const IOdata& desired, IOdata& fields) override;
    void residual(const IOdata& inputs,
                  const StateData& stateData,
                  double resid[],
                  const SolverMode& sMode) override;
    void derivative(const IOdata& inputs,
                    const StateData& stateData,
                    double deriv[],
                    const SolverMode& sMode) override;
    void algebraicUpdate(const IOdata& inputs,
                         const StateData& stateData,
                         double update[],
                         const SolverMode& sMode,
                         double alpha) override;
    void jacobianElements(const IOdata& inputs,
                          const StateData& stateData,
                          MatrixData<double>& matrixData,
                          const IOlocs& inputLocs,
                          const SolverMode& sMode) override;
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;
    void rootTest(const IOdata& inputs,
                  const StateData& stateData,
                  double roots[],
                  const SolverMode& sMode) override;
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& rootMask,
                     const SolverMode& sMode) override;
    ChangeCode rootCheck(const IOdata& inputs,
                         const StateData& stateData,
                         const SolverMode& sMode,
                         CheckLevel level) override;

  private:
    enum StateIndex { valve, bowl, reheater, crossover, speedLag };
    double Uo = 0.1;
    double Uc = -0.2;
    double T4 = 0.4;
    double K1 = 0.2;
    double T5 = 7.0;
    double K2 = 0.5;
    double T6 = 0.6;
    double K3 = 0.3;
    double Ta = 0.1;
    double Tb = 0.9;
    double Tc = 6.0;
    double Prmax = 1.0;
    CoreTime fastValveTime = -1.0;
    double referenceOffset = 0.0;

    [[nodiscard]] double flowMultiplier(CoreTime time) const;
    [[nodiscard]] double requestedValveRate(const IOdata& inputs, const double state[]) const;
    [[nodiscard]] bool valveStopped(double position, double rate) const;
    [[nodiscard]] double mechanicalPower(const double state[], double flow) const;
    bool clampStates(double state[]) const;
};
}  // namespace griddyn::governors
