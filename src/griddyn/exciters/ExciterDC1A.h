/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "ExciterIEEEtype1.h"
#include <string>
#include <vector>
namespace griddyn::exciters {
/** @brief DC1A exciter
 */
class ExciterDC1A: public ExciterIEEEtype1 {
  protected:
    /// Lead-lag numerator time constant (seconds).
    double Tc = 0.0;
    /// Lead-lag denominator time constant (seconds).
    double Tb = 1.0;

  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct an excitation model with the supplied object name.
    explicit ExciterDC1A(const std::string& objName = "exciterDC1A_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;

    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    using ExciterIEEEtype1::set;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    virtual void residual(const IOdata& inputs,
                          const StateData& stateDataValue,
                          double resid[],
                          const SolverMode& sMode) override;
    virtual void derivative(const IOdata& inputs,
                            const StateData& stateDataValue,
                            double deriv[],
                            const SolverMode& sMode) override;
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& stateDataValue,
                                  MatrixData<double>& matrixDataValue,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;

    virtual void rootTest(const IOdata& inputs,
                          const StateData& stateDataValue,
                          double root[],
                          const SolverMode& sMode) override;
    virtual void rootTrigger(CoreTime time,
                             const IOdata& inputs,
                             const std::vector<int>& rootMask,
                             const SolverMode& sMode) override;
    virtual ChangeCode rootCheck(const IOdata& inputs,
                                 const StateData& sD,
                                 const SolverMode& sMode,
                                 CheckLevel level) override;
    // virtual void setTime(CoreTime time){prevTime=time;};
  protected:
    /** Apply the initial regulator-output policy for the DC1A limit convention. */
    bool adjustInitialRegulatorLimit(double initialValue, double terminalVoltage) override;
    /// Compute the regulator upper bound during initialization.
    virtual double initialRegulatorUpperBound(double terminalVoltage) const;
    /// Compute the regulator lower bound during initialization.
    virtual double initialRegulatorLowerBound(double terminalVoltage) const;
    /// Compute the permitted regulator overdrive during initialization.
    virtual double initialRegulatorOverdrive(double originalUpperLimit,
                                             double terminalVoltage) const;

    /** Add the field-equation derivative of the effective regulator output. */
    virtual void fieldRegulatorJacobian(MatrixData<double>& matrixDataValue,
                                        index_t fieldRow,
                                        index_t regulatorCol,
                                        index_t voltageCol) const;

    /** @brief the Jacobian entries for the limiter
@param[in] V the voltage
@param[in] Vloc the location of the voltage
@param[in] refLoc  the location of the reference
@param[in] cj  the differential scale variable
@param[out] matrixDataValue the array structure to store the Jacobian data in
*/
    virtual void limitJacobian(double V,
                               int Vloc,
                               int refLoc,
                               double cj,
                               MatrixData<double>& matrixDataValue);
    /// Evaluate the measured terminal voltage, including the transducer state when present.
    double measuredVoltage(const IOdata& inputs, const double state[]) const;
};
}  // namespace griddyn::exciters
