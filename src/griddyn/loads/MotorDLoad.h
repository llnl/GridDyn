/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Load.h"
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace griddyn::loads {

/// Real and reactive power of the single-phase motor.
struct MotorDPower {
    /// Real power.
    double p = 0.0;
    /// Reactive power.
    double q = 0.0;
};

/** WECC single-phase A/C compressor performance model (Motor D core). */
class MotorDLoad: public GridLoad {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct a load model with the supplied object name.
    explicit MotorDLoad(const std::string& objName = "motorD_$");
    CoreObject* clone(CoreObject* obj = nullptr) const override;

    using GridLoad::set;
    void set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    StateSizes localStateSizes(const SolverMode& sMode) const override;
    count_t localJacobianCount(const SolverMode& sMode) const override;

    std::pair<count_t, count_t> LocalRootCount(const SolverMode& sMode) const override;
    void rootTest(const IOdata& inputs,
                  const StateData& stateData,
                  double roots[],
                  const SolverMode& sMode) override;
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& rootMask,
                     const SolverMode& sMode) override;
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;
    /** Sample the protection voltage into the contactor and inverse-time stall latches.
    @details Updates are armed at a half-cycle period by default when contactor protection or
    the inverse-time stall (Tstall < 0) is configured. The contactor uses a continuous play
    operator, so a sampled update never changes the residual at the current point. A completed
    inverse-time stall is held pending and applied through a root so the solver resets.*/
    void updateA(CoreTime time) override;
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
    void outputPartialDerivatives(const IOdata& inputs,
                                  const StateData& stateData,
                                  MatrixData<double>& matrixData,
                                  const SolverMode& sMode) override;

    double getRealPower(const IOdata& inputs,
                        const StateData& stateData,
                        const SolverMode& sMode) const override;
    double getReactivePower(const IOdata& inputs,
                            const StateData& stateData,
                            const SolverMode& sMode) const override;
    double getRealPower(double voltage) const override;
    double getReactivePower(double voltage) const override;
    double getRealPower() const override;
    double getReactivePower() const override;
    void ioPartialDerivatives(const IOdata& inputs,
                              const StateData& stateData,
                              MatrixData<double>& matrixData,
                              const IOlocs& inputLocs,
                              const SolverMode& sMode) override;
    count_t outputDependencyCount(index_t outputNum, const SolverMode& sMode) const override;

    /// Report whether the motor has stalled.
    bool isStalled() const { return hasStalled; }
    /// Report whether the restartable motor fraction is stalled.
    bool isRestartablePartStalled() const { return restartablePartStalled; }
    /// Report whether undervoltage protection has tripped.
    bool isUndervoltageTripped() const { return undervoltageTripped; }
    /// Return the voltage at the stall characteristic breakpoint.
    double stallBreakVoltage() const { return stallBreak; }
    /// Return the held contactor online fraction from the most recent latch update.
    double contactorHeldFraction() const { return contactorFraction; }
    /// Report whether a completed inverse-time stall is waiting for its root to apply it.
    bool isInverseTimeStallPending() const { return inverseStallPending; }

    /** CMPLDW run-state equations, in per unit on the Motor D MVA base. */
    static MotorDPower characteristicPower(double activePowerBase,
                                           double compressorPowerFactor,
                                           double voltage,
                                           double frequencyDeviation,
                                           double stallBreakVoltage,
                                           double stallConductance,
                                           double stallSusceptance);
    /// Compute the inverse-time stall delay in cycles for the supplied voltage.
    static double inverseStallCycles(double voltage);
    /// Compute the remaining online fraction from temperature and trip thresholds.
    static double thermalOnlineFraction(double temperature, double tripStart, double tripComplete);

  protected:
    /// Compute the voltage breakpoint of the stall characteristic.
    void computeStallBreak();
    /// Evaluate motor power at the given voltage and frequency.
    MotorDPower modelPower(double voltage, double frequency) const;
    /// Get the terminal voltage from the supplied solver inputs.
    double voltageInput(const IOdata& inputs,
                        const StateData& stateData,
                        const SolverMode& sMode) const;
    /// Get the motor frequency from the supplied solver inputs.
    double frequencyInput(const IOdata& inputs,
                          const StateData& stateData,
                          const SolverMode& sMode) const;
    /// Evaluate the filtered or instantaneous voltage used for protection.
    double measuredVoltage(const IOdata& inputs,
                           const StateData& stateData,
                           const SolverMode& sMode) const;
    /// Evaluate motor power for the supplied voltage, frequency, and protection state.
    MotorDPower modelPower(double voltage,
                           double frequency,
                           double thermalFractionA,
                           double thermalFractionB,
                           double contactorOnlineFraction) const;
    /// Evaluate the thermally available motor fraction.
    double thermalFraction(double temperature) const;
    /// Compute the thermal heating rate for running or stalled operation.
    double thermalHeating(double voltage, double frequency, bool stalled) const;
    /// Check whether contactor protection is configured.
    bool contactorProtectionEnabled() const;
    /// Check whether thermal protection is configured.
    bool thermalProtectionEnabled() const;
    /// Return the local voltage filter state index.
    index_t voltageStateIndex() const;
    /// Return the local thermal state index for motor fraction A.
    index_t thermalAStateIndex() const;
    /// Return the local thermal state index for motor fraction B.
    index_t thermalBStateIndex() const;
    /// Retrieve the specified local state from the solver data.
    double stateValue(const StateData& stateData, const SolverMode& sMode, index_t index) const;
    /// Retrieve the specified local state from stored model values.
    double memberStateValue(index_t index) const;
    /// Update contactor status using the measured voltage.
    void updateContactor(double voltage);
    /** Evaluate the contactor online fraction at a measured voltage.
    @details Play-operator hysteresis: the held fraction clamped between the reconnect curve
    (Vc2on..Vc1on) and the drop-out curve (Vc2off..Vc1off).*/
    double contactorFractionAt(double voltage) const;
    /// Return the derivative of contactorFractionAt with respect to the measured voltage.
    double contactorFractionDerivative(double voltage) const;
    /// Return the protection voltage from stored model and bus values.
    double storedMeasuredVoltage(double terminalVoltage) const;
    /** Update the inverse-time stall protection using time and voltage.
    @param time the simulation time of the sample
    @param voltage the measured protection voltage in per unit
    @param applyStall apply a completed stall immediately (explicit stepping); otherwise hold it
    pending until rootTrigger applies it.*/
    void updateInverseTimeStall(CoreTime time, double voltage, bool applyStall);
    /// Set the stall flags for a completed inverse-time stall.
    void applyInverseTimeStall();

  private:
    double loadFactor = 0.85;  //!< LFm: load MW / motor MVA rating
    double compPF = 0.97;
    double stallVoltage = 0.65;
    double stallResistance = 0.05;
    double stallReactance = 0.20;
    double stallDelay = 0.033;
    double restartableFraction = 0.0;
    double restartVoltage = 0.85;
    double restartDelay = 0.2;
    double undervoltageFraction = 0.0;
    double tripVoltage1 = 2.0;
    double tripDelay1 = 0.0;
    double tripVoltage2 = 2.0;
    double tripDelay2 = 0.0;
    double contactorVoltageOff1 = 0.0;
    double contactorVoltageOff2 = 0.0;
    double contactorVoltageOn1 = 0.0;
    double contactorVoltageOn2 = 0.0;
    double thermalTimeConstant = 0.0;
    double thermalTripStart = 0.0;
    double thermalTripComplete = 0.0;
    double voltageMeasurementLag = 0.0;
    double motorBaseScale = 1.0;
    double stallBreak = 0.4;
    double gStall = 0.0;
    double bStall = 0.0;

    bool hasStalled = false;
    bool restartablePartStalled = false;
    bool undervoltageTripped = false;
    bool stallTimerActive = false;
    bool restartTimerActive = false;
    bool tripTimerActive1 = false;
    bool tripTimerActive2 = false;
    CoreTime stallStart = timeZero;
    CoreTime restartStart = timeZero;
    CoreTime tripStart1 = timeZero;
    CoreTime tripStart2 = timeZero;
    double contactorFraction = 1.0;
    bool inverseTimeActive = false;
    bool inverseStallPending = false;
    CoreTime inverseTimeStart = timeZero;
    double inverseTimeCycles = 0.0;
    double inverseTimeAccumulation = 0.0;
};

}  // namespace griddyn::loads
