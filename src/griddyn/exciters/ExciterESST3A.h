/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Exciter.h"
#include <string>
#include <vector>

namespace griddyn::exciters {
/** IEEE/PSS/E ESST3A static excitation system.
 *
 * The implementation follows ANDES 2.0.0, including the potential-source
 * phasor calculation, piecewise rectifier regulation, input and feedback
 * limiters, and the two anti-windup regulator lags.
 */
class ExciterESST3A: public Exciter {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Flags tracking the regulator and inner control limits.
    enum ESST3AFlags {
        VR_LIMITED = OBJECT_FLAG5,
        VR_LIMIT_HIGH = OBJECT_FLAG6,
        VM_LIMITED = OBJECT_FLAG7,
        VM_LIMIT_HIGH = OBJECT_FLAG8,
    };

  protected:
    /// Voltage measurement time constant (seconds).
    model_parameter Tr = 0.01;
    /// Upper regulator input limit.
    model_parameter Vimax = 0.8;
    /// Lower regulator input limit.
    model_parameter Vimin = -0.1;
    /// Main regulator gain.
    model_parameter Km = 500.0;
    /// Lead-lag numerator time constant (seconds).
    model_parameter Tc = 3.0;
    /// Lead-lag denominator time constant (seconds).
    model_parameter Tb = 15.0;
    /// Field voltage feedback gain.
    model_parameter Kg = 1.0;
    /// Potential source voltage coefficient.
    model_parameter Kp = 4.0;
    /// Current source coefficient.
    model_parameter Ki = 0.1;
    /// Upper rectifier bridge voltage limit.
    model_parameter Vbmax = 18.0;
    /// Rectifier commutating reactance coefficient.
    model_parameter Kc = 0.1;
    /// Potential source reactance.
    model_parameter Xl = 0.01;
    /// Upper feedback voltage limit.
    model_parameter Vgmax = 4.0;
    /// Potential source phase angle.
    model_parameter ThetaP = 0.0;
    /// Inner regulator time constant (seconds).
    model_parameter Tm = 0.1;
    /// Upper inner regulator output limit.
    model_parameter Vmmax = 1.0;
    /// Lower inner regulator output limit.
    model_parameter Vmmin = 0.1;

  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterESST3A(const std::string& objName = "exciterESST3A_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;

    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;

    using Exciter::set;
    void set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    void residual(const IOdata& inputs,
                  const StateData& stateData,
                  double resid[],
                  const SolverMode& sMode) override;
    void derivative(const IOdata& inputs,
                    const StateData& stateData,
                    double deriv[],
                    const SolverMode& sMode) override;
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
    double rectifierVoltage(const IOdata& inputs) const;
    double leadLagOutput(double voltageMeasurement, double leadLag) const;
    double vrDrive(double voltageMeasurement, double leadLag, double regulatorVoltage) const;
    double vmDrive(double fieldVoltage, double regulatorVoltage, double fieldRegulator) const;
    bool hasDynamicVoltageRegulator() const;
};
}  // namespace griddyn::exciters
