/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Exciter.h"
#include "blocks/LeadLag.h"
#include "utilities/Saturation.h"
#include <string>
#include <vector>

namespace griddyn::exciters {
/** PSS/E EXAC1 alternating-current excitation system.
 *
 * This class implements the EXAC1 record in the PSS/E Model Library and the
 * frozen ANDES 2.0.0 parameter contract.  With the measured voltage
 * @f$v_m@f$, lead-lag state @f$x_L@f$, limited regulator state @f$v_A@f$,
 * exciter voltage @f$v_E@f$, and washout state @f$x_F@f$, the equations are
 * @f[
 * T_R\dot v_m=V_t-v_m,\quad T_B\dot x_L=v_i-x_L,\quad
 * y_L=x_L+\frac{T_C}{T_B}(v_i-x_L),
 * @f]
 * @f[
 * T_A\dot v_A=K_Ay_L-v_A,\quad
 * T_E\dot v_E=v_R-v_{FE},\quad T_F\dot x_F=v_{FE}-x_F,
 * @f]
 * where @f$v_i=V_{ref}-v_m-K_F(v_{FE}-x_F)/T_F@f$,
 * @f$v_{FE}=K_Ev_E+S_E(v_E)+K_DX_{ad}I_{fd}@f$, and
 * @f$E_{fd}=v_EF_{EX}(K_CX_{ad}I_{fd}/v_E)@f$.  The regulator state has an
 * anti-windup limiter @f$[V_{RMIN},V_{RMAX}]@f$.  When @f$T_R=0@f$, the
 * transducer is bypassed: @f$v_m=V_t@f$ and no measured-voltage state is
 * allocated.  When @f$T_B=0@f$, the lead-lag section is bypassed when
 * @f$T_C=0@f$ and no lead-lag state is allocated.  When @f$T_A=0@f$, the
 * regulator output is algebraic and no regulator differential state is
 * allocated.
 *
 * Frozen ANDES constructs the @f$T_R@f$ transducer but subtracts raw terminal
 * voltage from the regulator input.  GridDyn intentionally uses @f$v_m@f$ as
 * required by the published AC1 block diagram; see
 * docs/developer-guide/andes-compatibility.md for the compatibility note and
 * an issue draft.  References: IEEE Std 421.5-2016 and the PSS/E Model
 * Library EXAC1 description.
 */
class ExciterEXAC1: public Exciter {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Flags tracking the regulator anti-windup limiter.
    enum EXACFlags {
        REGULATOR_LIMITED = OBJECT_FLAG5,
        REGULATOR_LIMIT_HIGH = OBJECT_FLAG6,
    };

  protected:
    /// Translate a state index in the full model to its active local index.
    index_t localStateIndex(index_t fullIndex) const;
    /// Voltage measurement time constant (seconds).
    model_parameter Tr = 0.01;
    /// Lead-lag denominator time constant (seconds).
    model_parameter Tb = 1.0;
    /// Lead-lag numerator time constant (seconds).
    model_parameter Tc = 1.0;
    /// Exciter time constant (seconds).
    model_parameter Te = 0.8;
    /// Stabilizing feedback gain.
    model_parameter Kf = 0.1;
    /// Feedback time constant (seconds).
    model_parameter Tf = 1.0;
    /// Rectifier commutating reactance coefficient.
    model_parameter Kc = 0.1;
    /// Exciter demagnetizing coefficient.
    model_parameter Kd = 0.0;
    /// Exciter field feedback gain.
    model_parameter Ke = 1.0;
    /// Exciter voltage at the first saturation point.
    model_parameter E1 = 0.0;
    /// Saturation coefficient at the first voltage point.
    model_parameter Se1 = 0.0;
    /// Exciter voltage at the second saturation point.
    model_parameter E2 = 1.0;
    /// Saturation coefficient at the second voltage point.
    model_parameter Se2 = 0.0;
    /// Exciter saturation curve.
    utilities::Saturation saturation{utilities::Saturation::SaturationType::QUADRATIC};
    /// Lead-lag filter realization.
    blocks::LeadLagKernel leadLag;
    /// Whether a regulator limit transition is pending.
    bool rootTransitionPending = false;
    /// Whether the pending transition activates the limiter.
    bool rootTransitionLimited = false;
    /// Whether the pending transition selects the upper limit.
    bool rootTransitionHigh = false;
    // IDA can return an algebraic limiter root using its pre-return input
    // interpolation, while the state copied back to the model is already on
    // the constrained side.  If that root does not change the limiter branch,
    // hold the root function positive until the solver has advanced beyond the
    // event time so the same root is not reported repeatedly.
    /// Whether rearming the regulator root has been deferred.
    bool rootRearmPending = false;
    /// Solver time of the deferred root rearm.
    CoreTime rootRearmTime = 0.0;

  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterEXAC1(const std::string& objName = "exciterEXAC1_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    bool providesLimiterFeedback(ExciterFeedbackSignal signal) const override;
    ExciterFeedbackData getLimiterFeedback(ExciterFeedbackSignal signal,
                                           const IOdata& inputs,
                                           const StateData& data,
                                           const SolverMode& mode) const override;
    bool supportsLimiterSignal(ExciterLimiterSignal signal) const override
    {
        return signal == ExciterLimiterSignal::UNDER || signal == ExciterLimiterSignal::OVER;
    }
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

  protected:
    /// Evaluate the regulator target at the current state and inputs.
    virtual double regulatorTarget(const IOdata& inputs, const double state[]) const;
    /// Return the active upper regulator limit.
    virtual double regulatorUpperLimit() const;
    /// Return the active lower regulator limit.
    virtual double regulatorLowerLimit() const;
    /// Adjust the upper regulator limit for the initial operating point.
    virtual bool adjustRegulatorInitialUpperLimit(double initialValue);
    /// Determine the regulator state at initialization from the field feedback.
    virtual double initialRegulatorState(double vfe) const;
    /// Determine the initial reference offset from the field feedback.
    virtual double referenceOffset(double vfe) const;
    /// Compute the regulator target sensitivities to regulator state, exciter voltage, and field
    /// current.
    virtual void regulatorTargetDerivatives(const IOdata& inputs,
                                            const double state[],
                                            double& regulatorDerivative,
                                            double& exciterDerivative,
                                            double& fieldCurrentDerivative) const;
    /// Evaluate the external reference signal.
    double referenceInput(const IOdata& inputs) const;
    /// Check whether the model includes an active lead-lag state.
    bool hasLeadLag() const;
    /// Check whether the regulator has a differential state.
    bool hasDynamicRegulator() const;
    /// Evaluate the exciter field feedback voltage.
    double vfe(const IOdata& inputs, const double state[]) const;
    /// Evaluate the rectifier regulation factor.
    double rectifierFactor(const IOdata& inputs, double exciterVoltage) const;
    /// Evaluate the generator field voltage.
    double fieldVoltage(const IOdata& inputs, const double state[]) const;
    /// Evaluate the drive signal supplied to the regulator.
    double regulatorDrive(const IOdata& inputs, const double state[]) const;
    /// Populate the augmented state vector with the specified regulator value.
    void stateWithRegulator(const double state[],
                            double regulatorValue,
                            double augmentedState[]) const;
    /// Solve for the algebraic regulator target.
    double staticRegulatorTarget(const IOdata& inputs, const double state[]) const;
    /// Evaluate the regulator target using the specified regulator value.
    double regulatorTargetValue(const IOdata& inputs,
                                const double state[],
                                double regulatorValue) const;
    /// Determine the active regulator limit.
    int regulatorLimitStatus(const double state[], double regulatorValue) const;
    /// Check whether the anti-windup limiter blocks the regulator derivative.
    bool regulatorDerivativeBlocked(const double state[],
                                    double regulatorValue,
                                    double regulatorDerivative) const;
    /// Update the regulator limit flags and report whether they changed.
    bool updateLimitFlags(const IOdata& inputs, double state[], double regulatorValue);
};
}  // namespace griddyn::exciters
