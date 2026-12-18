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
 * @brief PSS/E IEE2ST dual-input power-system stabilizer.
 *
 * The implementation follows the OpenIPSL IEE2ST block diagram: two input
 * lags, a washout, three lead-lag stages, and the output limiter/voltage gate.
 * A zero input-lag time or a zero lead-lag denominator with a zero numerator
 * is represented as an algebraic bypass, which is required by real PSS/E
 * records.
 *
 * GridDyn supports local MODE values 0, 1, 2, 3, 4, and 5. Modes 1 and 2
 * both use the local rotor-speed/frequency deviation; mode 2 is equivalent to
 * the local bus frequency for a generator-attached stabilizer. Modes 3, 4,
 * and 5 use electrical power, accelerating/mechanical power deviation, and
 * terminal voltage. Nonzero BUSR values and mode 6 require cross-bus signal
 * routing and are rejected rather than silently approximated.
 */
class StabilizerIee2st: public Stabilizer {
  public:
    /// Flags indicating output limiting and voltage gating.
    enum Iee2stFlags {
        OUTPUT_LIMITED = OBJECT_FLAG5,
        OUTPUT_LIMIT_HIGH = OBJECT_FLAG6,
        VOLTAGE_GATED = OBJECT_FLAG7,
    };

  protected:
    /// Choose the first input signal.
    int mode1 = 1;
    /// Remote bus identifier for the first input.
    int remoteBus1 = 0;
    /// Choose the second input signal.
    int mode2 = 0;
    /// Remote bus identifier for the second input.
    int remoteBus2 = 0;
    /// First input channel gain.
    double K1 = 1.0;
    /// Second input channel gain.
    double K2 = 1.0;
    /// First input filter time constant (seconds).
    double T1 = 0.005;
    /// Second input filter time constant (seconds).
    double T2 = 0.005;
    /// Washout numerator time constant (seconds).
    double T3 = 10.0;
    /// Washout denominator time constant (seconds).
    double T4 = 10.0;
    /// First lead-lag numerator time constant (seconds).
    double T5 = 0.16;
    /// First lead-lag denominator time constant (seconds).
    double T6 = 0.02;
    /// Second lead-lag numerator time constant (seconds).
    double T7 = 0.16;
    /// Second lead-lag denominator time constant (seconds).
    double T8 = 0.02;
    /// Third lead-lag numerator time constant (seconds).
    double T9 = 0.16;
    /// Third lead-lag denominator time constant (seconds).
    double T10 = 0.02;
    /// Upper stabilizer output limit.
    double Lsmax = 0.1;
    /// Lower stabilizer output limit.
    double Lsmin = -0.1;
    /// Upper deviation threshold for terminal-voltage gating.
    double Vcu = 999.0;
    /// Lower deviation threshold for terminal-voltage gating.
    double Vcl = -999.0;
    /// Initial terminal voltage used for gating.
    double initialVoltage = 1.0;
    /// Initial mechanical power reference.
    double initialPmech = 0.0;

    /// Index of the first input filter state.
    index_t filter1State = kNullLocation;
    /// Index of the second input filter state.
    index_t filter2State = kNullLocation;
    /// Index of the washout state.
    index_t washoutState = kNullLocation;
    /// Index of the first lead-lag state.
    index_t leadLag1State = kNullLocation;
    /// Index of the second lead-lag state.
    index_t leadLag2State = kNullLocation;
    /// Index of the third lead-lag state.
    index_t leadLag3State = kNullLocation;

  public:
    /// Construct a power system stabilizer with the supplied object name.
    explicit StabilizerIee2st(const std::string& objName = "pssIEE2ST_#");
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

  private:
    struct LinearValue {
        double value = 0.0;
        std::array<double, 6> stateGain{};
        double input1Gain = 0.0;
        double input2Gain = 0.0;
    };

    [[nodiscard]] LinearValue selectedInput(const IOdata& inputs, int mode, bool first) const;
    [[nodiscard]] static LinearValue leadLagOutput(const double state[],
                                                   const LinearValue& input,
                                                   index_t stateIndex,
                                                   double leadTime,
                                                   double lagTime);
    [[nodiscard]] LinearValue outputExpression(const IOdata& inputs, const double state[]) const;
    [[nodiscard]] double output(const IOdata& inputs, const double state[]) const;
    [[nodiscard]] bool voltageEnabled(const IOdata& inputs) const;
    [[nodiscard]] int outputLimitStatus(const IOdata& inputs, const double state[]) const;
    bool updateLimitFlags(const IOdata& inputs, const double state[]);
    static bool supportedMode(int mode);
    void addLinearInput(MatrixData<double>& matrixData,
                        index_t row,
                        const LinearValue& value,
                        double scale,
                        const IOlocs& inputLocs) const;
};
}  // namespace griddyn::stabilizers
