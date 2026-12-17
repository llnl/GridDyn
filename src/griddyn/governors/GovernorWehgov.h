/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#pragma once
#include "GovernorBlockDynamics.h"
#include <array>
#include <string>

namespace griddyn::governors {
/** Woodward electric hydro governor with PID, distribution valve and hydraulic turbine. */
class GovernorWehgov final: public detail::GovernorBlockDynamics<7> {
  public:
    explicit GovernorWehgov(const std::string& name = "govWehgov_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    using Governor::set;
    void set(std::string_view parameter,
             double value,
             units::unit unitType = units::defunit) override;
    void validateParameters();
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs, const IOdata& desired, IOdata& fields) override;
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override;
    ChangeCode rootCheck(const IOdata& inputs,
                         const StateData& data,
                         const SolverMode& mode,
                         CheckLevel level) override;

  private:
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    void advanceStates(const IOdata& inputs, double states[], double step) const override;
    static constexpr double minimumFlow = 1e-6;
    bool hydraulicClosed = false;
    double feedback = 1.0, rGate = 1.0, rPower = 1.0, tPower = 0.5;
    double kp = 3.0, ki = 0.36, kd = 1.5, td = 0.1, tp = 0.2, tValve = 0.2, tGate = 0.2;
    double opening = 0.1, closing = -0.2, gateMax = 1.0, gateMin = 0.0;
    double damping = 0.0, tWater = 0.2, speedBand = 0.0, pilotMargin = 0.0, integralMargin = 0.05;
    std::array<double, 5> gate{{0.0, 0.25, 0.5, 0.75, 1.0}};
    std::array<double, 5> gateFlow{{0.0, 0.25, 0.5, 0.75, 1.0}};
    std::array<double, 10> flow{{0.0, 0.2, 0.23, 0.4, 0.6, 0.8, 0.87, 0.9, 0.95, 1.0}};
    std::array<double, 10> power{{0.0, 0.0, 0.05, 0.35, 0.66, 0.82, 0.85, 0.86, 0.88, 0.9}};
    detail::GovernorCurve gateCurve, powerCurve;
    double referenceOffset = 0.0;
};
}  // namespace griddyn::governors
