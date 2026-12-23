/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "ControllerSignals.h"
#include "GridSubModel.h"
#include <string>
#include <vector>

namespace griddyn {
inline constexpr int pssOmegaInLocation =
    0;  //!< Input slot for relative machine speed or frequency.
inline constexpr int pssVoltageInLocation = 1;  //!< Input slot for terminal voltage magnitude.
inline constexpr int pssPmechInLocation = 2;  //!< Input slot for generator mechanical power.
inline constexpr int pssElectricalPowerInLocation =
    3;  //!< Input slot for generator electrical power.
inline constexpr count_t pssInputCount = 4;  //!< Number of standard stabilizer inputs.

/** @brief Base interface for power system stabilizers attached to a generator.
 * @ingroup gd_dynamics
 */
class Stabilizer: public GridSubModel {
  public:
  protected:
    double mp_Tw;  //!< Washout time constant.
    double mp_Teps;  //!< Stabilizer time constant for the epsilon path.
    double mp_Kw;  //!< Gain from speed deviation.
    double mp_Kp;  //!< Gain from mechanical power.
    double mp_Kv;  //!< Gain from terminal voltage.
    double mp_Smax;  //!< Upper limit on the stabilizer output.
    double mp_Smin;  //!< Lower limit on the stabilizer output.

  public:
    /// Construct a stabilizer with the given object name.
    explicit Stabilizer(const std::string& objName = "pss_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;
    virtual ~Stabilizer();
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    virtual void residual(const IOdata& inputs,
                          const StateData& sD,
                          double resid[],
                          const SolverMode& sMode) override;
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& sD,
                                  MatrixData<double>& md,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;

    virtual void derivative(const IOdata& inputs,
                            const StateData& sD,
                            double deriv[],
                            const SolverMode& sMode) override;

    virtual const std::vector<stringVec>& inputNames() const override;
    virtual const std::vector<stringVec>& outputNames() const override;
    /** Electrical quantity used by local power-input modes.
     * Defaults to the existing electrical-torque contract. PSS2B requests
     * terminal electrical power; the host routes its value and derivatives.
     */
    virtual MachineControllerSignal electricalPowerSignal() const
    {
        return MachineControllerSignal::ELECTRICAL_TORQUE;
    }
};

}  // namespace griddyn
