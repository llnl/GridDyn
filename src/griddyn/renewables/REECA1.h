/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once
#include "RenewableComponent.h"
#include <array>
#include <string>
#include <utility>
#include <vector>

namespace griddyn {

/** REECA1/REECB1 electrical control with selectable reactive-control branches. */
class REECA1: public RenewableComponent {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Construct an electrical controller with default REECA1 settings.
    explicit REECA1(const std::string& name = "REECA1_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    using RenewableComponent::set;
    RenewableRole role() const override { return RenewableRole::electricalControl; }
    std::span<const RenewablePort> inputPorts() const override;
    std::span<const RenewablePort> outputPorts() const override;
    /// Use a plant-controller voltage reference in the reactive-control path.
    void usePlantVoltageReference();
    void set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;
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
    void algebraicUpdate(const IOdata& inputs,
                         const StateData& stateData,
                         double update[],
                         const SolverMode& sMode,
                         double alpha) override;
    void jacobianElements(const IOdata& inputs,
                          const StateData& stateData,
                          MatrixData<double>& matrixData,
                          const IOlocs& inputLocs,
                          const SolverMode& sMode) override;
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;
    IOdata getOutputs(const IOdata& inputs,
                      const StateData& stateData,
                      const SolverMode& sMode) const override;
    using RenewableComponent::getOutput;
    double getOutput(const IOdata& inputs,
                     const StateData& stateData,
                     const SolverMode& sMode,
                     index_t outputNum) const override;
    index_t getOutputLoc(const SolverMode& sMode, index_t outputNum) const override;
    void outputPartialDerivatives(const IOdata& inputs,
                                  const StateData& stateData,
                                  MatrixData<double>& matrixData,
                                  const SolverMode& sMode) override;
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
    /// Check whether the voltage-dependent reactive current injection path should be applied.
    virtual bool useVoltageInjection(double voltage) const { return dipMode(voltage); }
    /// Return the increment to the active-power reference from optional feedback inputs.
    virtual double activeReferenceAdjustment(const IOdata&) const { return 0.0; }
    /// Check whether this variant adds a storage state-of-charge equation.
    virtual bool hasStorageSoc() const { return false; }
    /// Check whether this variant supports power-factor control.
    virtual bool supportsPowerFactorControl() const { return false; }
    /// Return the starting state-of-charge fraction for storage variants.
    virtual double initialStorageSoc() const { return 0.0; }
    /// Return the storage time scale used by the state-of-charge equation.
    virtual double storageSocTimeConstant() const { return 1.0; }
    /// Return the state-of-charge derivative for the supplied operating point.
    virtual double storageSocRate(const IOdata&) const { return 0.0; }
    /// Return lower and upper active-current limits given the available current capacity.
    virtual std::pair<double, double>
        activeCurrentBounds(const IOdata&, const double[], double ipCap) const
    {
        return {0.0, ipCap};
    }
    /// Add the sensitivity of the active-reference adjustment to the Jacobian row.
    virtual void activeReferenceJacobian(const IOlocs&, MatrixData<double>&, index_t, double) const
    {
    }
    /// Recompute the routing input count from the optional controller paths.
    void updateInputSize();
    /// Check whether reactive power and voltage are controlled by cascaded loops.
    bool cascadedVoltageControl() const
    {
        return QFLAG != 0 && VFLAG != 0 && !plantVoltageReference;
    }
    /// Count the differential states used by the common electrical controller.
    index_t baseDifferentialStateCount() const
    {
        return reactiveFilterIndex() + (bypassReactiveFilter() ? 0 : 1) +
            (cascadedVoltageControl() ? 1 : 0);
    }
    /// Return the local differential index of the optional state-of-charge state.
    index_t storageSocStateIndex() const { return baseDifferentialStateCount(); }
    /// Return the local differential index of the optional power-factor filter state.
    index_t powerFactorFilterStateIndex() const { return storageSocStateIndex() + 1; }
    /// Return the slot used for electrical power after accounting for optional inputs.
    index_t electricalPowerInputIndex() const
    {
        return 4 + (PFLAG == 1 ? 1 : 0) + (cascadedVoltageControl() ? 1 : 0);
    }

  private:
    double Vdip = 0.8, Vup = 1.2, Trv = 0.02;
    double dbd1 = -0.02, dbd2 = 0.02, Kqv = 1.0;
    double Iqh1 = 999.0, Iql1 = -999.0, Vref0 = 0.0;
    double Tp = 0.02, Tiq = 0.02, Tpord = 0.02, Tpfilt = 0.02;
    double dPmax = 999.0, dPmin = -999.0, PMAX = 999.0, PMIN = 0.0;
    double Imax = 999.0;
    double pfaref = kNullVal;
    double QMax = 999.0, QMin = -999.0;
    double VMAX = 999.0, VMIN = -999.0;
    double Vref1 = 1.0;
    double Kqp = 1.0, Kqi = 0.1, Kvp = 1.0, Kvi = 0.1;
    double Iqfrz = 0.0, Thld = 0.0, Thld2 = 0.0;
    int PFFLAG = 0, VFLAG = 1, QFLAG = 0, PFLAG = 0, PQFLAG = 1;
    std::array<double, 4> Vq{0.2, 0.4, 0.8, 1.0};
    std::array<double, 4> Iq{2.0, 4.0, 8.0, 10.0};
    std::array<double, 4> Vp{0.2, 0.4, 0.8, 1.0};
    std::array<double, 4> Ip{2.0, 4.0, 8.0, 12.0};
    double initialP = 0.0, initialQ = 0.0;
    double initialVref = 1.0;
    double initialPowerFactorAngle = 0.0;
    bool strictInitialLimitChecking = false;
    bool plantVoltageReference = false;
    bool initialPLimitsAdjusted = false;
    bool initialQLimitsAdjusted = false;
    bool voltageDipActive = false;
    bool activeLimitHeld = false;
    bool reactiveInjectionHeld = false;
    CoreTime activeLimitRelease = 0.0;
    CoreTime reactiveInjectionRelease = 0.0;
    double heldActiveLimit = 0.0;
    double heldReactiveOrder = 0.0;
    bool bypassVoltageFilter() const { return Trv == 0.0; }
    bool bypassReactiveFilter() const { return QFLAG == 0 && Tiq == 0.0; }
    index_t algebraicStateCount() const { return reactiveBypassIndex() + bypassReactiveFilter(); }
    index_t reactiveBypassIndex() const { return 2 + bypassVoltageFilter(); }
    index_t powerFilterIndex() const { return bypassVoltageFilter() ? 0 : 1; }
    index_t powerOrderIndex() const { return powerFilterIndex() + 1; }
    index_t reactiveFilterIndex() const { return powerOrderIndex() + 1; }
    index_t reactivePowerIntegratorIndex() const { return reactiveFilterIndex() + 1; }
    bool trackDip() const { return rootCount() > 0; }
    count_t rootCount() const;
    bool voltageDip(double v) const { return v < Vdip || v > Vup; }
    bool dipMode(double v) const { return trackDip() ? voltageDipActive : voltageDip(v); }
    index_t speedInputIndex() const { return cascadedVoltageControl() ? 5 : 4; }
    double measuredVoltage(const IOdata& inputs, const double state[]) const;
    double voltageReference(const IOdata& inputs, const double state[]) const;
    double reactivePowerReference(const IOdata& inputs, const double state[]) const;
    double reactivePowerFeedback(const IOdata& inputs) const;
    double reactiveOrder(const IOdata& inputs, const double state[], double measured) const;
    double reactiveCurrent(const IOdata& inputs, const double state[], double measured) const;
    double dipInjection(double voltage, double measured) const;
    double activeLimit(double measured, double reactive) const;
    std::pair<double, double> activeReferenceLimits() const;
    std::pair<double, double> reactiveReferenceLimits() const;
    double selectedPowerOrder(const double state[]) const;
    void transition(CoreTime time, const IOdata& inputs, bool entering);
    bool releaseHolds(CoreTime time);
    void updateCommands(const IOdata& inputs);
    std::array<double, 4> commands(const IOdata& inputs, const double state[]) const;
    double generatorSpeed(const IOdata& inputs) const;
    std::array<double, 7> rates(const IOdata& inputs, const double state[]) const;
};

}  // namespace griddyn
