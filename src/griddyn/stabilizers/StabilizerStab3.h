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
 * @brief PSS/E STAB3 power-sensitive stabilizer.
 *
 * STAB3 uses electrical power only.  The input is passed through an optional
 * transducer lag, an optional low-pass lag after subtraction of the
 * initialized electrical power, and a derivative lag.  The output is limited
 * symmetrically to +/- VLIM.
 */
class StabilizerStab3: public Stabilizer {
  public:
    /// Flags indicating the STAB3 output limiter status.
    enum Stab3Flags {
        OUTPUT_LIMITED = OBJECT_FLAG5,
        OUTPUT_LIMIT_HIGH = OBJECT_FLAG6,
    };

  protected:
    /// Power measurement transducer time constant (seconds).
    double Tt = 1.0;
    /// Low-pass filter time constant (seconds).
    double Tx1 = 1.0;
    /// Derivative filter time constant (seconds).
    double Tx2 = 1.0;
    /// Derivative channel gain.
    double Kx = 1.0;
    /// Symmetric stabilizer output limit.
    double Vlim = 5.0;
    /// Electrical power at initialization.
    double initialElectricalPower = 0.0;

    /// Index of the power transducer state.
    index_t transducerState = kNullLocation;
    /// Index of the low-pass filter state.
    index_t lowPassState = kNullLocation;
    /// Index of the derivative filter state.
    index_t derivativeState = kNullLocation;

  public:
    /// Construct a power system stabilizer with the supplied object name.
    explicit StabilizerStab3(const std::string& objName = "pssSTAB3_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;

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

  private:
    struct LinearValue {
        double value = 0.0;
        std::array<double, 3> stateGain{};
        double inputGain = 0.0;
    };

    [[nodiscard]] static LinearValue electricalPowerInput(const IOdata& inputs);
    [[nodiscard]] LinearValue unlimitedOutput(const IOdata& inputs, const double state[]) const;
    [[nodiscard]] double output(const IOdata& inputs, const double state[]) const;
    [[nodiscard]] int outputLimitStatus(const IOdata& inputs, const double state[]) const;
    bool updateLimitFlags(const IOdata& inputs, const double state[]);
};
}  // namespace griddyn::stabilizers
