/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "ControllerSignals.h"
#include "GridSubModel.h"
#include "units/units_decl.hpp"
#include <string>
#include <string_view>
#include <vector>
namespace griddyn {
class Generator;
/// Input slot for terminal voltage.
inline constexpr int exciterVoltageInLocation = 0;
inline constexpr int exciterVsetInLocation = 1;  //!< Input slot for the voltage reference.
inline constexpr int exciterPmechInLocation = 2;  //!< Input slot for generator mechanical power.
inline constexpr int exciterOmegaInLocation = 3;  //!< Input slot for rotor speed.
/// First slot in the contiguous range of synchronous-machine feedback signals.
inline constexpr int exciterMachineSignalBase = 4;
/// Input slot for direct-axis stator current.
inline constexpr int exciterIdInLocation =
    exciterMachineSignalBase + static_cast<int>(MachineControllerSignal::ID);
/// Input slot for quadrature-axis stator current.
inline constexpr int exciterIqInLocation =
    exciterMachineSignalBase + static_cast<int>(MachineControllerSignal::IQ);
/// Input slot for direct-axis stator voltage.
inline constexpr int exciterVdInLocation =
    exciterMachineSignalBase + static_cast<int>(MachineControllerSignal::VD);
/// Input slot for quadrature-axis stator voltage.
inline constexpr int exciterVqInLocation =
    exciterMachineSignalBase + static_cast<int>(MachineControllerSignal::VQ);
/// Input slot for generator electrical power.
inline constexpr int exciterElectricalPowerInLocation =
    exciterMachineSignalBase + static_cast<int>(MachineControllerSignal::ELECTRICAL_POWER);
/// Input slot for generator electrical torque.
inline constexpr int exciterElectricalTorqueInLocation =
    exciterMachineSignalBase + static_cast<int>(MachineControllerSignal::ELECTRICAL_TORQUE);
/// Input slot for field current scaled by the direct-axis mutual reactance.
inline constexpr int exciterXadIfdInLocation =
    exciterMachineSignalBase + static_cast<int>(MachineControllerSignal::XADIFD);
/// Input slot for the power system stabilizer signal.
inline constexpr int exciterVssInLocation = exciterMachineSignalBase + machineControllerSignalCount;
/// Input slot for the underexcitation limiter signal.
inline constexpr int exciterVuelInLocation = exciterVssInLocation + 1;
/// Input slot for the overexcitation limiter signal.
inline constexpr int exciterVoelInLocation = exciterVuelInLocation + 1;
/// Total number of slots in the standard exciter input vector.
inline constexpr count_t exciterInputCount = exciterVoelInLocation + 1;

/// External limiter actions that an exciter can accept.
enum class ExciterLimiterSignal { UNDER, OVER };
/// Internal exciter signals that can feed a limiter or stabilizer.
enum class ExciterFeedbackSignal { STABILIZING, FIELD_CURRENT, UEL_FEEDBACK };

/** Internal exciter quantity and derivatives before host signal expansion. */
struct ExciterFeedbackData {
    double value = kNullVal;  //!< Feedback signal value, or kNullVal when unavailable.
    /// Nonzero sensitivities to solver states, indexed by solver location.
    std::vector<MachineSignalDerivative> stateDerivatives;
    /// Sensitivities in standard exciter input order.
    std::array<double, exciterInputCount> inputDerivatives{};
};

/** @brief Base interface and basic implementation for generator excitation models.
 * @ingroup gd_dynamics
 */
class Exciter: public GridSubModel {
  public:
    /// Flags that track the exciter voltage-limit state.
    enum ExciterFlags {
        /// The exciter output is constrained by a voltage limit.
        OUTSIDE_VOLTAGE_LIMITS = OBJECT_FLAG3,
        TRIGGER_HIGH = OBJECT_FLAG4,  //!< The active limit is the upper voltage limit.
    };

  protected:
    // model_parameter Vrmin = -5.1;  //!< [pu] lower voltage limit
    model_parameter Vrmin{-5.1};  //!< [pu] lower voltage limit
    model_parameter Vrmax = 6;  //!< [pu] upper voltage limit
    model_parameter Vref = 1.0;  //!< [pu] reference voltage for voltage regulator
    model_parameter Ka = 10;  //!< [pu] amplifier gain
    model_parameter Ta = 0.004;  //!< [s]    amplifier time constant
    model_parameter initialBias = 0.0;  //!< [pu] initial bias when no field output is supplied
    double vBias = 0.0;  //!< [pu] retained operating bias established during initialization
    int limitState = 0;  //!< indicator of which state has the limits applied
    bool strictInitialLimitChecking = false;  //!< reject initial outputs above upper limits
  public:
    /** @brief constructor*/
    explicit Exciter(const std::string& objName = "exciter_#");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;

    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

    virtual void residual(const IOdata& inputs,
                          const StateData& stateData,
                          double resid[],
                          const SolverMode& SolverMode) override;
    virtual void derivative(const IOdata& inputs,
                            const StateData& stateData,
                            double deriv[],
                            const SolverMode& SolverMode) override;
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& stateData,
                                  MatrixData<double>& matrix,
                                  const IOlocs& inputLocs,
                                  const SolverMode& SolverMode) override;
    // handle the rootfinding functions
    virtual void rootTest(const IOdata& inputs,
                          const StateData& stateData,
                          double root[],
                          const SolverMode& SolverMode) override;
    virtual void rootTrigger(CoreTime time,
                             const IOdata& inputs,
                             const std::vector<int>& rootMask,
                             const SolverMode& SolverMode) override;
    virtual ChangeCode rootCheck(const IOdata& inputs,
                                 const StateData& stateData,
                                 const SolverMode& SolverMode,
                                 CheckLevel level) override;
    /** Advance all differential states with one explicit Euler step, then let rootCheck()
     * engage or release the model's limiter branch on the stepped states. */
    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

    virtual const std::vector<stringVec>& inputNames() const override;
    virtual const std::vector<stringVec>& outputNames() const override;
    /** Whether this exciter implements the named external limiter action. */
    virtual bool supportsLimiterSignal(ExciterLimiterSignal signal) const;
    /// Check whether this exciter can supply the requested internal feedback signal.
    virtual bool providesLimiterFeedback(ExciterFeedbackSignal signal) const;
    /// Evaluate an internal feedback signal and its sensitivities for the current solver mode.
    virtual ExciterFeedbackData getLimiterFeedback(ExciterFeedbackSignal signal,
                                                   const IOdata& inputs,
                                                   const StateData& stateData,
                                                   const SolverMode& mode) const;

  protected:
    /// Keep limiter roots outside the solver's near-zero band at an exactly initialized bound.
    /// Individual models may use a larger margin if their gains amplify terminal-voltage noise.
    static constexpr double limiterRootTolerance = 2e-6;
    /** Configure the initial exciter-limit policy from simulation flags. */
    void setInitialLimitPolicy(std::uint32_t flags);

    /**
     * Check an initialized value against an exciter upper limit.
     *
     * The default policy raises the supplied upper limit above an exceeded
     * initialized value by the larger requested headroom and emits a warning.
     * Callers that omit headroom retain the exact-value adjustment. Strict initialization returns
     * false so the caller can retain its model-specific initialization error.
     */
    bool adjustInitialUpperLimit(double initialValue,
                                 double& upperLimit,
                                 std::string_view limitName,
                                 double fractionalHeadroom = 0.0,
                                 double minimumHeadroom = 0.0);

    /// Allocate a limiter root when a configured voltage bound is within the supported range.
    void checkForLimits();
};

}  // namespace griddyn
