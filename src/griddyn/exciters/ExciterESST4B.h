/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "../Exciter.h"
#include <string>

namespace griddyn::exciters {
/** IEEE/PSS/E ESST4B potential-source controlled-rectifier exciter.
 *
 * The differential states are terminal-voltage measurement, outer PI
 * integral, regulator lag, and inner PI integral.  The algebraic field voltage
 * is \f$E_{fd}=V_B V_M\f$, where \f$V_B\f$ uses the IEEE commutating-reactance
 * curve shared with ESST3A.  The two PI outputs are
 * \f[
 * V_R=\operatorname{lim}(K_{PR}e_R+x_R),\quad
 * V_M=\operatorname{lim}(K_{PM}e_M+x_M),
 * \f]
 * with \f$e_R=V_{ref}+V_{SS}-V_{meas}\f$ and
 * \f$e_M=V_A-K_GE_{fd}\f$. The limiter and anti-windup logic operate on
 * \f$V_R\f$ and \f$V_M\f$; the additive integrator states are not separately
 * clamped because the proportional paths can offset them. ANDES supplies an
 * independent native implementation and the PSS/E DYR field order.
 * A zero TR bypasses the terminal-voltage measurement state, and a zero TA
 * bypasses the regulator-lag state. Both bypasses are structural, so
 * the corresponding differential state is omitted.
 *
 * @note GridDyn currently has no routed UEL/OEL inputs. Their normal inactive
 * values are used; VOTHSG is supplied through the standard VSS input.
 * @see OpenIPSL.Electrical.Controls.PSSE.ES.ESST4B
 */
class ExciterESST4B final: public Exciter {
  protected:
    /// Voltage measurement time constant (seconds).
    model_parameter Tr = 0.01;
    /// Outer regulator proportional gain.
    model_parameter Kpr = 1.0;
    /// Outer regulator integral gain.
    model_parameter Kir = 0.0;
    /// Regulator lag time constant (seconds).
    model_parameter Ta = 0.1;
    /// Inner regulator proportional gain.
    model_parameter Kpm = 1.0;
    /// Inner regulator integral gain.
    model_parameter Kim = 0.0;
    /// Upper inner regulator output limit.
    model_parameter Vmmax = 8.0;
    /// Lower inner regulator output limit.
    model_parameter Vmmin = 0.0;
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
    /// Potential source phase angle.
    model_parameter ThetaP = 0.0;

  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct an excitation model with the supplied object name.
    explicit ExciterESST4B(const std::string& objName = "exciterESST4B_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;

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

  private:
    double rectifierVoltage(const IOdata& inputs) const;
};
}  // namespace griddyn::exciters
