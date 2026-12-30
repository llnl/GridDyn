/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Exciter.h"
#include "utilities/Saturation.h"
#include <string>
namespace griddyn::exciters {

/** @brief IEEE Type 1 exciter
 */
class ExciterIEEEtype1: public Exciter {
  protected:
    /// Exciter field feedback gain.
    model_parameter Ke = 1.0;  // [pu] self-excited field
    /// Exciter time constant (seconds).
    model_parameter Te = 1.0;  // [s]    exciter time constant
    /// Stabilizing feedback gain.
    model_parameter Kf = 0.03;  // [pu] stabilizer gain
    /// Feedback time constant (seconds).
    model_parameter Tf = 1.0;  // [s]    stabilizer time constant
    /// Voltage measurement time constant (seconds).
    model_parameter Tr = 0.0;  // [s] terminal-voltage transducer time constant
    /// Exciter voltage at the first saturation point.
    model_parameter E1 = 0.0;  // [pu] first saturation voltage
    /// Saturation coefficient at the first voltage point.
    model_parameter Se1 = 0.0;  // [pu] saturation at E1
    /// Exciter voltage at the second saturation point.
    model_parameter E2 = 1.0;  // [pu] second saturation voltage
    /// Saturation coefficient at the second voltage point.
    model_parameter Se2 = 0.0;  // [pu] saturation at E2
    /// Exciter saturation curve.
    utilities::Saturation saturation{utilities::Saturation::SaturationType::CUTOFF_QUADRATIC};
    // Retained for the legacy IEEE Type 2 implementation, which has its own
    // saturation path. IEEET1 and the DC models use the two-point curve above.
    /// Coefficient A of the exponential saturation representation.
    model_parameter Aex = 0.0;
    /// Coefficient B of the exponential saturation representation.
    model_parameter Bex = 0.0;
    // A model with explicit E1/SE1/E2/SE2 values uses the PSS/E/ANDES
    // two-point saturation curve. Otherwise, Aex/Bex retains compatibility
    // with older configurations that supplied an exponential saturation fit.
    /// Whether saturation is specified by two voltage-coefficient points.
    bool hasTwoPointSaturationParameters = false;

  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct an excitation model with the supplied object name.
    explicit ExciterIEEEtype1(const std::string& objName = "exciterIEEEtype1_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;

    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;
    using Exciter::set;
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
    // only called if the genModel is not present
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& stateData,
                                  MatrixData<double>& matrixData,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;

    virtual void rootTest(const IOdata& inputs,
                          const StateData& stateData,
                          double roots[],
                          const SolverMode& sMode) override;
    virtual ChangeCode rootCheck(const IOdata& inputs,
                                 const StateData& sD,
                                 const SolverMode& sMode,
                                 CheckLevel level) override;

  protected:
    /// Adjust the regulator limit to accommodate the initialized operating point.
    virtual bool adjustInitialRegulatorLimit(double initialValue, double terminalVoltage);
    /// Reject gains and time constants the model equations divide by or cannot integrate.
    void validateRegulatorParameters() const;
    /// Configure the exciter saturation curve from the model parameters.
    void configureSaturation();
    /// Evaluate the saturation feedback at the given field voltage.
    double saturationFeedback(double fieldVoltage) const;
    /// Evaluate the derivative of saturation feedback with respect to field voltage.
    double saturationDerivative(double fieldVoltage) const;
    /// Return the active upper regulator limit.
    double regulatorUpperLimit() const;
    /// Evaluate the measured terminal voltage.
    double measuredVoltage(const IOdata& inputs, const double state[]) const;
};

}  // namespace griddyn::exciters
