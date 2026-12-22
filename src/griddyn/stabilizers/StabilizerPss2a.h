/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Stabilizer.h"
#include <array>
#include <string>
#include <vector>

namespace griddyn::stabilizers {
/**
 * @brief PSS/E PSS2A dual-input power-system stabilizer.
 *
 * This follows the OpenIPSL/PSS/E v33 realization, including its fixed M=5,
 * N=1 ramp-tracking filter: two derivative-lag branches are combined, passed
 * through the ramp filter, differenced with the second branch, amplified,
 * lead-lag compensated, and limited at the output.
 *
 * The local MODE subset is 0: zero, 1/2: machine speed deviation,
 * 3: electrical torque, 4: mechanical-power deviation from initialization,
 * and 5: terminal voltage. MODE 2 uses speed as a local frequency proxy;
 * MODE 4 does not subtract electrical power. Nonzero
 * BUSR values and mode 6 require cross-bus signal routing and are rejected.
 */
class StabilizerPss2a: public Stabilizer {
  public:
    /// Flags indicating stabilizer output limiter status.
    enum Pss2aFlags {
        OUTPUT_LIMITED = OBJECT_FLAG5,
        OUTPUT_LIMIT_HIGH = OBJECT_FLAG6,
    };

  protected:
    // Conservative storage for M,N<=8 (M*N<=8) plus six branch states and
    // three lead-lags in the PSS2B extension; actual active layouts are smaller.
    /// Maximum number of states in the ramp-tracking filter.
    static constexpr index_t maximumRampStates = 16;
    /// Maximum number of differential states for this realization.
    static constexpr index_t maxDifferentialStates = 25;
    /// Ramp-tracking filter order parameter M.
    int rampM = 5;
    /// Ramp-tracking filter order parameter N.
    int rampN = 1;
    /// Third lead-lag numerator time constant (seconds).
    double T10 = 0.0;
    /// Third lead-lag denominator time constant (seconds).
    double T11 = 0.0;

    /// Choose the first input signal.
    int mode1 = 1;
    /// Remote bus identifier for the first input.
    int remoteBus1 = 0;
    /// Choose the second input signal.
    int mode2 = 0;
    /// Remote bus identifier for the second input.
    int remoteBus2 = 0;
    /// First washout time constant of input channel 1 (seconds).
    double Tw1 = 10.0;
    /// Second washout time constant of input channel 1 (seconds).
    double Tw2 = 10.0;
    /// Lag time constant of input channel 1 (seconds).
    double T6 = 1e-9;
    /// First washout time constant of input channel 2 (seconds).
    double Tw3 = 10.0;
    /// Second washout time constant of input channel 2 (seconds).
    double Tw4 = 1e-9;
    /// Lag time constant of input channel 2 (seconds).
    double T7 = 10.0;
    /// Gain Ks2 for input channel 2.
    double Ks2 = 0.99;
    /// Gain Ks3 for the ramp-tracking signal combination.
    double Ks3 = 1.0;
    /// Ramp-tracking lead time constant (seconds).
    double T8 = 0.5;
    /// Ramp-tracking lag time constant (seconds).
    double T9 = 0.1;
    /// Overall stabilizer gain.
    double Ks1 = 20.0;
    /// First lead-lag numerator time constant (seconds).
    double T1 = 0.15;
    /// First lead-lag denominator time constant (seconds).
    double T2 = 0.025;
    /// Second lead-lag numerator time constant (seconds).
    double T3 = 0.15;
    /// Second lead-lag denominator time constant (seconds).
    double T4 = 0.025;
    /// Upper stabilizer output limit.
    double Vstmax = 0.1;
    /// Lower stabilizer output limit.
    double Vstmin = -0.1;
    /// Initialized mechanical power reference.
    double initialPmech = 0.0;

    /// Index of the first washout state of channel 1.
    index_t branch1Derivative1State = kNullLocation;
    /// Index of the second washout state of channel 1.
    index_t branch1Derivative2State = kNullLocation;
    /// Index of the lag state of channel 1.
    index_t branch1LagState = kNullLocation;
    /// Index of the first washout state of channel 2.
    index_t branch2Derivative1State = kNullLocation;
    /// Index of the second washout state of channel 2.
    index_t branch2Derivative2State = kNullLocation;
    /// Index of the lag state of channel 2.
    index_t branch2LagState = kNullLocation;
    /// State indices of the ramp-tracking filter stages.
    std::array<index_t, maximumRampStates> rampFilterState{};
    /// Index of the first lead-lag state.
    index_t leadLag1State = kNullLocation;
    /// Index of the second lead-lag state.
    index_t leadLag2State = kNullLocation;
    /// Index of the third lead-lag state.
    index_t leadLag3State = kNullLocation;

  public:
    /// Construct a power system stabilizer with the supplied object name.
    explicit StabilizerPss2a(const std::string& objName = "pssPSS2A_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;

    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    using Stabilizer::set;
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

  protected:
    /// Intermediate signal with its linearized state and input sensitivities.
    struct LinearValue {
        /// Current signal value.
        double value = 0.0;
        /// Partial derivatives with respect to differential states.
        std::array<double, maxDifferentialStates> stateGain{};
        /// Partial derivative with respect to the first input.
        double input1Gain = 0.0;
        /// Partial derivative with respect to the second input.
        double input2Gain = 0.0;
    };

    /// Select a measurement channel and its input sensitivity.
    [[nodiscard]] virtual LinearValue
        selectedInput(const IOdata& inputs, int mode, bool first) const;
    /// Return the number of active ramp-tracking filter states.
    [[nodiscard]] index_t rampStateCount() const;
    /// Evaluate a cascaded washout and lag branch with its sensitivities.
    [[nodiscard]] static LinearValue derivativeBranch(const LinearValue& input,
                                                      const double state[],
                                                      index_t firstState,
                                                      index_t secondState,
                                                      index_t lagState,
                                                      double firstTime,
                                                      double secondTime,
                                                      double lagGain);
    /// Evaluate the ramp-tracking filter and its sensitivities.
    [[nodiscard]] LinearValue rampFilter(const LinearValue& input, const double state[]) const;
    /// Evaluate a lead-lag stage and its sensitivities.
    [[nodiscard]] static LinearValue leadLagOutput(const LinearValue& input,
                                                   const double state[],
                                                   index_t stateIndex,
                                                   double leadTime,
                                                   double lagTime);
    /// Evaluate the unlimited stabilizer output and its sensitivities.
    [[nodiscard]] LinearValue outputExpression(const IOdata& inputs, const double state[]) const;
    /// Evaluate the limited stabilizer output.
    [[nodiscard]] double output(const IOdata& inputs, const double state[]) const;
    /// Determine whether the output is on either limit.
    [[nodiscard]] int outputLimitStatus(const IOdata& inputs, const double state[]) const;
    /// Update output limit flags and report whether they changed.
    bool updateLimitFlags(const IOdata& inputs, const double state[]);
    /// Check whether the measurement mode is supported.
    static bool supportedMode(int mode);
    /// Add the linearized signal contributions to the specified Jacobian row.
    void addLinearInput(MatrixData<double>& matrixData,
                        index_t row,
                        const LinearValue& value,
                        double scale,
                        const IOlocs& inputLocs) const;
};
}  // namespace griddyn::stabilizers
