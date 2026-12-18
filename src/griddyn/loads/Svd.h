/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "RampLoad.h"
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace griddyn::loads {
/** @brief defining the interface for a static var device*/
class Svd: public RampLoad {
  public:
    const ModelDescription& getModelDescription() const override;
    /** flags used for Svd operation*/
    enum SvdFlags {
        CONTINUOUS_FLAG = OBJECT_FLAG6,
        LOCKED_FLAG = OBJECT_FLAG7,
        REACTIVE_CONTROL_FLAG = OBJECT_FLAG8,
        REVERSE_CONTROL_FLAG = OBJECT_FLAG9,
        REVERSE_TOGGLED_FLAG = OBJECT_FLAG10,  // indicator that the reverse flag has been
                                               // toggled so don't try it again
    };

  protected:
    GridBus* controlBus = nullptr;  //!< pointer to the control bus
    model_parameter Qmin = -kBigNum;  //!<[puMVA] the minimum reactive power
    model_parameter Qmax = kBigNum;  //!<[puMVA] the maximum reactive power output
    model_parameter Vmin = 0.8;  //!<[puV] the low voltage threshold
    model_parameter Vmax = 1.2;  //!<[puV] the high voltage threshold

    model_parameter Qlow = 0.0;  //!<[puMVA] the lowest available Q block level
    model_parameter Qhigh = kBigNum;  //!<[puMVA] the maximum reactive power block level
    double acceptedSusceptance = 0.0;  //!< Power-flow value held while voltage is fixed externally
    /// Whether continuous compensation is held at its accepted value.
    bool holdContinuousSusceptance = false;
    int currentStep = 0;  //!< the current step level
    int stepCount = 0;  //!< the total number of steps available
    /// Capacitive blocks, with step count and per-step size.
    std::vector<std::pair<int, double>>
        Cblocks;  // a vector containing the capacitive blocks (count, size[puMW])
    std::vector<int> currentBlockSteps;  //!< active steps by input block order

    // Remember the last discrete move so a bank that steps across its full
    // voltage band does not immediately switch back to the previous setting.
    /// Whether a previous discrete adjustment is available.
    bool hasLastDiscreteAdjustment = false;
    /// Block steps before the last discrete adjustment.
    std::vector<int> lastAdjustmentFromSteps;
    /// Block steps after the last discrete adjustment.
    std::vector<int> lastAdjustmentToSteps;
    /// Voltage before the last discrete adjustment.
    double lastAdjustmentVoltage = 1.0;
    /// Power-flow iteration of the last discrete adjustment.
    int lastAdjustmentIteration = -1;
    /// Whether switching is held to prevent voltage overshoot cycling.
    bool hasOvershootHold = false;
    /// Block steps retained during the overshoot hold.
    std::vector<int> overshootHeldSteps;
    /// Block steps blocked during the overshoot hold.
    std::vector<int> overshootBlockedSteps;
    /// Whether the held voltage is above the allowed band.
    bool overshootHeldOnHighSide = false;
    /// Voltage recorded when the overshoot hold was established.
    double overshootHoldVoltage = 1.0;

    int adjustmentMethod = 0;  //!< RAW ADJM metadata; exact PSS/E switching method is not modeled

    model_parameter participation = 1.0;  //!< a participation factor

    // Optional ANDES switched-shunt representation. Values are stored on the
    // GridDyn system base. Ordinary Svd/PSS/E behavior is unchanged when this
    // bank is not configured.
    /// Whether the ANDES switched-shunt representation is enabled.
    bool andesBankMode = false;
    /// Conductance increments of the ANDES shunt blocks.
    std::vector<double> andesGs;
    /// Susceptance increments of the ANDES shunt blocks.
    std::vector<double> andesBs;
    /// Number of available steps in each ANDES shunt block.
    std::vector<int> andesNs;
    /// ANDES voltage control reference.
    model_parameter andesVref = 1.0;
    /// ANDES voltage control deadband half-width.
    model_parameter andesDv = 0.05;
    /// Minimum ANDES switching interval (seconds).
    model_parameter andesDt = 30.0;
    /// Base conductance of the ANDES shunt.
    model_parameter andesBaseG = 0.0;
    /// Base susceptance of the ANDES shunt.
    model_parameter andesBaseB = 0.0;
    /// Current ANDES bank step index.
    int andesStep = 0;
    /// Time of the last ANDES bank switch.
    CoreTime andesLastSwitchTime = negTime;
    int minIter = 2;  //!< minimum power-flow iteration before switching is enabled
    model_parameter errTol = 0.01;  //!< power-flow error threshold that enables switching

  public:
    /// Construct a load model with the supplied object name.
    Svd(const std::string& objName = "svd_$");
    /// Construct a named load with the supplied real and reactive power.
    Svd(double realPower, double reactivePower, const std::string& objName = "svd_$");
    virtual ~Svd();

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;

    virtual void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;

    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;
    virtual void setLoad(double level, units::unit unitType = units::defunit) override;
    virtual void
        setLoad(double plevel, double qlevel, units::unit unitType = units::defunit) override;
    virtual void setState(CoreTime time,
                          const double state[],
                          const double dstateDt[],
                          const SolverMode& sMode) override;  // for saving the state
    virtual void guessState(CoreTime time,
                            double state[],
                            double dstate_dt[],
                            const SolverMode& sMode) override;  // for initial setting of the state

    virtual void getVariableType(double sdata[], const SolverMode& sMode) override;

    virtual StateSizes localStateSizes(const SolverMode& sMode) const override;
    virtual count_t localJacobianCount(const SolverMode& sMode) const override;

    virtual void updateLocalCache(const IOdata& inputs,
                                  const StateData& stateData,
                                  const SolverMode& sMode) override;

    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;
    /** define which bus the Svd is controlling voltage on if it is not otherwise specified it
     * is assumed to be the parent bus
     */
    virtual void setControlBus(GridBus* cBus);

    /** add a reactive block to the controller
@param[in] steps the number of steps in the block
@param[in] qstep  the size of each step
@param[in] unitType  the units of qstep
*/
    void addBlock(int steps, double qstep, units::unit unitType = units::defunit);

    /** Set the presently selected stepped level without changing the supplied output.
     *
     * RAW BINIT is the actual initial susceptance, while the block list defines
     * the levels available to subsequent control actions.  The reader uses this
     * method after adding all blocks so a first adjustment starts from BINIT.
     */
    void setInitialReactivePower(double level, units::unit unitType = units::defunit);

    /// Proposed discrete voltage control adjustment and its reversible state.
    struct VoltageStep {
        /// Shunt bank to adjust.
        Svd* bank;
        /// Block steps before the proposed change.
        std::vector<int> previous;
        /// Proposed block steps.
        std::vector<int> next;
        /// Candidate block setting for a single-step adjustment.
        std::vector<int> singleStep;
        /// Voltage before the adjustment.
        double voltage;
        /// Susceptance before the adjustment.
        double susceptance;
        /// Predicted voltage interaction with other bank adjustments.
        double predictedInteraction = 0.0;

        /// Apply the proposed block setting.
        void apply() const;
        /// Restore the previous block setting and susceptance.
        void restore() const;
        /// Check whether the solved voltage improved without crossing the band.
        bool improvesVoltage() const;
        /// Compute the deviation of the given voltage from the control band.
        double voltageDeviation(double value) const;
        /// Compute the change in susceptance caused by the candidate step.
        double susceptanceChange() const;
        /// Check whether the supplied voltage crosses the full control band.
        bool crossesBand(double value) const;
        /// Hold the previous setting and block the proposed adjustment.
        void holdPreviousSetting() const;
        /// Hold the new setting after crossing the voltage band.
        void holdAfterCrossing() const;
        /// Reduce the proposed adjustment to one bank step if possible.
        bool reduceToSingleStep();
        /// Estimate the voltage sensitivity from the solved adjustment.
        double measuredSensitivity() const;
    };

    /** Propose one physical step for a local discrete bank. */
    std::optional<VoltageStep>
        proposeVoltageStep(const IOdata& inputs, const SolverMode& mode, double sensitivity);

    /// Continuous bank voltage target and susceptance limits.
    struct ContinuousBank {
        /// Target regulated voltage.
        double voltageTarget;
        /// Minimum susceptance.
        double minimum;
        /// Maximum susceptance.
        double maximum;
    };

    /** Configure the combined voltage response of co-located continuous banks. */
    void configureContinuousBanks(std::vector<ContinuousBank> banks,
                                  units::unit unitType = units::defunit);

    /** Configure an ANDES ShuntSw block bank using system-base admittances. */
    void configureAndesShunt(const std::vector<double>& conductanceSteps,
                             const std::vector<double>& susceptanceSteps,
                             const std::vector<int>& stepCounts,
                             double vref,
                             double voltageDelta,
                             double timeDelay,
                             double initialG,
                             double initialB);

    virtual ChangeCode
        powerFlowAdjust(const IOdata& inputs, std::uint32_t flags, CheckLevel level) override;
    virtual void reset(ResetLevels level = ResetLevels::MINIMAL) override;

    virtual void residual(const IOdata& inputs,
                          const StateData& stateData,
                          double resid[],
                          const SolverMode& sMode) override;

    virtual void derivative(const IOdata& inputs,
                            const StateData& sD,
                            double deriv[],
                            const SolverMode& sMode) override;

    virtual void outputPartialDerivatives(const IOdata& inputs,
                                          const StateData& stateData,
                                          MatrixData<double>& matrixData,
                                          const SolverMode& sMode) override;

    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& stateData,
                                  MatrixData<double>& matrixData,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;

    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

    virtual void rootTest(const IOdata& inputs,
                          const StateData& sD,
                          double roots[],
                          const SolverMode& sMode) override;
    virtual void rootTrigger(CoreTime time,
                             const IOdata& inputs,
                             const std::vector<int>& rootMask,
                             const SolverMode& sMode) override;
    virtual ChangeCode rootCheck(const IOdata& inputs,
                                 const StateData& sD,
                                 const SolverMode& sMode,
                                 CheckLevel level) override;

  protected:
    /// Compute the susceptance level for the specified cumulative step.
    double levelForStep(int step) const;
    /// Compute the susceptance level for the specified steps of each block.
    double levelForBlockSteps(const std::vector<int>& blockSteps) const;
    /// Choose block steps corresponding to a target susceptance.
    std::vector<int> blockStepsForLevel(double level) const;
    /// Find the discrete step closest to the requested level.
    int nearestStep(double level) const;
    /// Determine the appropriate block setting for the measured voltage.
    std::vector<int> voltageControlSteps(double voltage) const;
    /// Determine the appropriate block setting from a supplied active setting.
    std::vector<int> voltageControlSteps(double voltage, const std::vector<int>& activeSteps) const;
    /// Apply the specified block setting and update susceptance.
    void updateBlockSetting(std::vector<int> blockSteps);
    /// Check whether the current power-flow conditions permit adjustment.
    bool powerFlowAdjustmentAllowed(const IOdata& inputs) const;
    /// Check whether the solver mode includes the continuous power-flow state.
    bool hasContinuousPowerFlowState(const SolverMode& sMode) const;
    /// Check whether the bank can regulate voltage in the given solver mode.
    bool canRegulateVoltage(const SolverMode& sMode) const;
    /// Return the voltage regulation target.
    double voltageControlTarget() const;
    /// Clamp a susceptance command to the available limits.
    double boundedSusceptance(double command) const;

    /// Return the maximum available ANDES bank step.
    int andesMaxStep() const;
    /// Select the initial ANDES bank step consistent with the base susceptance.
    int andesInitialStep() const;
    /// Compute the effective conductance or susceptance at a specified ANDES bank step.
    double andesEffectiveValue(const std::vector<double>& blocks, double baseValue, int step) const;
    /// Update the shunt admittance for the active ANDES bank step.
    void updateAndesAdmittance();
    /// Move the ANDES bank step in the supplied direction and report whether it changed.
    bool adjustAndesStep(int direction);

    /** get the setting corresponding to a specific output level
@param[in] level the reactive output level desired [puMW]
@return the step number corresponding to that level (best effort)
*/
    virtual int checkSetting(double level);
    /** change the output setting to correspond to a specific step number
@param step the step number for the update
*/
    virtual void updateSetting(int step);

  private:
    struct ContinuousStage {
        double upper;
        double voltageTarget;
    };
    struct SusceptanceCommand {
        double value;
        bool atLimit;
    };
    std::vector<ContinuousStage> continuousStages;
    SusceptanceCommand continuousCommand(double susceptance, double voltage) const;
};
}  // namespace griddyn::loads
