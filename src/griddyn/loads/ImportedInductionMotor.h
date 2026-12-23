/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#pragma once
#include "../SignalMath.h"
#include "MotorLoad3.h"
#include "utilities/Saturation.h"
#include <array>

namespace griddyn::loads {
/** Shared transient/subtransient induction-machine equations for imported motors.
 * Power flow solves the rotor equilibrium at the imported real-power demand;
 * dynamics uses the resulting shaft torque. Two timers implement delayed,
 * latched voltage/frequency disconnection without removing solver states.
 */
class ImportedInductionMotor: public MotorLoad3 {
  public:
    enum class Kind { MOTOR1, CIMTR2, CIM5BL };
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    /// Validate and derive the configured circuit before attaching an imported object.
    void validateParameters() { configureCircuit(); }
    using MotorLoad3::set;
    void set(std::string_view name, double value, units::unit unit = units::defunit) override;
    void pFlowObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desired,
                              IOdata& fieldSet) override;
    StateSizes localStateSizes(const SolverMode& mode) const override;
    count_t localJacobianCount(const SolverMode& mode) const override;
    std::pair<count_t, count_t> LocalRootCount(const SolverMode&) const override { return {5, 0}; }
    void ioPartialDerivatives(const IOdata& inputs,
                              const StateData& data,
                              MatrixData<double>& matrix,
                              const IOlocs& locations,
                              const SolverMode& mode) override;
    void residual(const IOdata& inputs,
                  const StateData& data,
                  double residual[],
                  const SolverMode& mode) override;
    void derivative(const IOdata& inputs,
                    const StateData& data,
                    double rates[],
                    const SolverMode& mode) override;
    void jacobianElements(const IOdata& inputs,
                          const StateData& data,
                          MatrixData<double>& matrix,
                          const IOlocs& locations,
                          const SolverMode& mode) override;
    void algebraicUpdate(const IOdata& inputs,
                         const StateData& data,
                         double update[],
                         const SolverMode& mode,
                         double alpha) override;
    void updateCurrents(const IOdata& inputs,
                        const StateData& data,
                        const SolverMode& mode) override;
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& mode) override;
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override;
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& mask,
                     const SolverMode& mode) override;
    ChangeCode rootCheck(const IOdata& inputs,
                         const StateData& data,
                         const SolverMode& mode,
                         CheckLevel level) override;

  protected:
    explicit ImportedInductionMotor(Kind kind, const std::string& name);
    index_t solverIndex(index_t localIndex, const SolverMode& mode) const override;
    double motorOutputFraction() const override { return mTripped ? 0.0 : 1.0; }

  private:
    using Scalar = signal_math::Signal<7, 3, 2>;
    struct Equations {
        std::array<Scalar, 2> currents;
        std::array<Scalar, 7> rates;
        Scalar power;
    };
    Equations equations(const IOdata& inputs,
                        const double currents[],
                        const double states[],
                        bool powerflow) const;
    void configureCircuit();
    void initializeEquilibrium(const IOdata& inputs);
    bool voltagePickup(const IOdata& inputs) const;
    bool frequencyPickup(const IOdata& inputs) const;
    void trip();
    index_t rotorStates() const { return mSubtransientTime > 0.0 ? 5 : 3; }
    Kind mKind;
    double mSynchronous = 2.5;
    double mTransient = 0.2;
    double mSubtransient = 0.15;
    double mTransientTime = 0.65;
    double mSubtransientTime = 0.0;
    double mLeakage = 0.0;
    double mE1 = 1.0;
    double mSe1 = 0.0;
    double mE2 = 1.2;
    double mSe2 = 0.0;
    double mTorqueExponent = 1.0;
    double mTorque = 0.0;
    double mStartingTorque = 0.0;
    double mVoltageLimit = 0.0;
    double mVoltageDelay = 999.0;
    double mFrequencyLimit = 0.0;
    double mFrequencyDelay = 999.0;
    double mPmult = 1.0;
    double mVi = 0.0;
    double mTi = 0.0;
    double mTb = 0.0;
    double mR2 = 0.0;
    double mX2 = 0.0;
    int mMotorType = 1;
    bool mTripped = false;
    bool mVoltagePickup = false;
    bool mFrequencyPickup = false;
    bool mVoltageCommitted = false;
    bool mStarting = false;
    utilities::Saturation mSaturation{
        utilities::Saturation::SaturationType::CUTOFF_SCALED_QUADRATIC};
};
class MotorLoadMOTOR1 final: public ImportedInductionMotor {
  public:
    explicit MotorLoadMOTOR1(const std::string& name = "motor1_pslf_$"):
        ImportedInductionMotor(Kind::MOTOR1, name)
    {
    }
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
};
class MotorLoadCIMTR2 final: public ImportedInductionMotor {
  public:
    explicit MotorLoadCIMTR2(const std::string& name = "cimtr2_$"):
        ImportedInductionMotor(Kind::CIMTR2, name)
    {
    }
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
};
class MotorLoadCIM5BL final: public ImportedInductionMotor {
  public:
    explicit MotorLoadCIM5BL(const std::string& name = "cim5bl_$"):
        ImportedInductionMotor(Kind::CIM5BL, name)
    {
    }
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
};
}  // namespace griddyn::loads
