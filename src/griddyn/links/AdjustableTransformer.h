/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "AcLine.h"
#include <array>
#include <optional>
#include <queue>
#include <string>
#include <vector>

namespace griddyn::links {
/** @brief extends the link class to include adjustments to the tap and tapAngle
*  principally a model for adjustable transformers such as ULTC or regulators or other types of
transformers with adjustments. it implements three types of control in power flow voltage control of
local or remote buses,  local reactive power flow, and local real power flow the real power flow is
the only one that adjusts the angle.  available control include stepped and continuous

*/
class AdjustableTransformer: public AcLine {
  public:
    const ModelDescription& getModelDescription() const override;
    /** @brief  enumeration of the available control types
     */
    enum class ControlMode {
        MANUAL_CONTROL = 0,  //!< no automatic adjustments
        VOLTAGE_CONTROL = 1,  //!< automatic control based on voltage
        MW_CONTROL = 2,  //!< automatic control based on real power flow at a specific terminal
        MVAR_CONTROL = 3  //!< automatic control based on real power flow at a specific terminal
    };
    /** @brief  flags for
     */
    enum AdjustableFlags {
        CONTINUOUS_FLAG = OBJECT_FLAG5,  //!< flag indicating continuous adjustments
        USE_TARGET_MODE = OBJECT_FLAG6,  //!< flag indicating target mode
        AT_LIMIT = OBJECT_FLAG7,  //!< flag indicating the adjustments are at their limit
        NO_PFLOW_ADJUSTMENTS = OBJECT_FLAG8,  //!< flag turning off all automatic adjustments
        USE_LOOKUP_TABLE = OBJECT_FLAG9,  //!< flag indicating use of an impedance lookup table
    };

  protected:
    ControlMode cMode = ControlMode::MANUAL_CONTROL;  //!< control Mode
    model_parameter stepSize =
        0.01;  //!< step size of the adjustment for non-continuous adjustments
    model_parameter maxTapAngle = kPI / 4.0;  //!< maximum tap angle
    model_parameter minTapAngle = -kPI / 4.0;  //!< minimum tap angle
    model_parameter minTap = 0.9;  //!< minimum tap setting
    model_parameter maxTap = 1.1;  //!< maximum tap setting
    model_parameter Vtarget = -kBigNum;  //!< target voltage
    model_parameter Vmax = kBigNum;  //!< maximum voltage before changing the tap
    model_parameter Vmin = 0.0;  //!< minimum voltage before changing the tap

    model_parameter Ptarget = -kBigNum;  //!< the target power flow
    model_parameter Pmin = -kBigNum;  //!< the minimum power level before changing the tap
    model_parameter Pmax = kBigNum;  //!< the maximum power before changing the tap

    model_parameter Qtarget = -kBigNum;  //!< the target reactive power flow
    model_parameter Qmax = kBigNum;  //!< the minimum power level before changing the tap
    model_parameter Qmin = -kBigNum;  //!< the maximum power before changing the tap
    // double Tm;                //!< time constant
    // double Td;                //!< time constant
    double direction = 1;  //!< variable storing whether the directional derivate of the tap
                           //!< changes with respect
    //!< to voltage or power is positive or negative
    model_parameter tapMaxChangeRate = kBigNum;  //!< maximum rate at which the tap can change
    model_parameter sample_rate = 4.0;  //!< [s]the rate at which the measurements are sampled
    GridBus* controlBus = nullptr;  //!< the control bus to monitor voltage

    double tap0 = 0.0;  //!< baseline tap position used for continuous tap settings
    double tapAngle0 = 0.0;  //!< baseline tapAngle position used for continuous tap settings
    model_parameter stepDelay = 30;  //!< step control for adjusting the quantity or the time
                                     //!< constant for continuous system
    model_parameter mp_Tm = 0.05;  //!< time constant for continuous tap settings
    model_parameter dTapdt = 0;  //!< rate of change of the tap
    model_parameter dTapAdt = 0;  //!< rate of change of the tapAngle
    bool directionExplicit = false;  //!< preserve a supplied control-direction override
  private:
    bool holdPowerFlowTap = false;
    bool controlDisabled(std::uint32_t flags) const;
    int controlNum = -1;  //!< the control bus and number setting are not fully determined until
                          //!< initialization so
    //!< this stores information from the startup phase
    std::string controlName;  //!< the control bus and number setting are not fully determined
                              //!< until initialization
    //!< so this stores information from the startup phase
    size_t adjCount = 0;
    size_t oCount = 0;
    double prevAdjust = 0.0;
    double prevValue = 0.0;
    // double baseValue;
  public:
    /// Construct an adjustable transformer with default impedance and controls.
    explicit AdjustableTransformer(const std::string& objName = "adjTX_$");
    /** @brief default constructor
@param[in] resistance  resistance of the link
@param[in] reactance  reactance of the link forwarded to the Link constructor
@param[in] objName Name of the new object.
*/
    AdjustableTransformer(double resistance,
                          double reactance,
                          const std::string& objName = "adjTX_$");
    //!< @brief destructor
    CoreObject* clone(CoreObject* obj = nullptr) const override;

    void set(std::string_view param, std::string_view val) override;
    void set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    double get(std::string_view param, units::unit unitType = units::defunit) const override;
    // adjuster specific functions
    /**@ brief set the control bus to a specified bus pointer
@param[in] cBus  the specified control Bus*/
    void setControlBus(GridBus* cBus);
    /**@ brief set the control bus to a specified bus number
@param[in] busNumber this can be 1 or 2 for already attached buses or the user id of a bus in
which cases the parent of the link is searched for the bus*/
    void setControlBus(index_t busNumber = 2);

    ChangeCode
        powerFlowAdjust(const IOdata& inputs, std::uint32_t flags, CheckLevel level) override;
    /// Candidate discrete voltage-control tap adjustment and its reversible evaluation data.
    struct VoltageStep {
        AdjustableTransformer* transformer;  //!< Transformer whose tap is being adjusted.
        const GridBus* controlledBus;  //!< Bus whose voltage the transformer is regulating.
        double previous;  //!< Original tap value before the candidate adjustment.
        double next;  //!< Candidate tap value to be evaluated.
        double voltage;  //!< Voltage of the controlled bus before the candidate adjustment.

        /// Apply the candidate tap and refresh the associated transformer cache.
        void apply() const;
        /// Restore the original tap and its cached power flows.
        void restore() const;
        /// Return the voltage deviation outside the allowed control band.
        double voltageDeviation(double value) const;
        /// Evaluate the change in terminal P/Q mismatches and restore the original tap.
        std::array<double, 4> terminalMismatchChange() const;
    };
    /** Propose a bounded discrete tap move for an active voltage controller. */
    std::optional<VoltageStep> proposeVoltageStep();
    void reset(ResetLevels level) override;

    void updateLocalCache() override;
    void updateLocalCache(const IOdata& inputs,
                          const StateData& stateData,
                          const SolverMode& sMode) override;

    void jacobianElements(const IOdata& inputs,
                          const StateData& stateData,
                          MatrixData<double>& matrixDataRef,
                          const IOlocs& inputLocs,
                          const SolverMode& sMode) override;
    // for computing all the Jacobian elements at once

    using AcLine::ioPartialDerivatives;
    virtual void ioPartialDerivatives(id_type_t busId,
                                      const StateData& stateData,
                                      MatrixData<double>& matrixDataRef,
                                      const IOlocs& inputLocs,
                                      const SolverMode& sMode) override;
    virtual void outputPartialDerivatives(const IOdata& inputs,
                                          const StateData& stateData,
                                          MatrixData<double>& matrixDataRef,
                                          const SolverMode& sMode) override;
    virtual void outputPartialDerivatives(id_type_t busId,
                                          const StateData& stateData,
                                          MatrixData<double>& matrixDataRef,
                                          const SolverMode& sMode) override;
    virtual count_t outputDependencyCount(index_t num, const SolverMode& sMode) const override;

    void residual(const IOdata& inputs,
                  const StateData& stateData,
                  double resid[],
                  const SolverMode& sMode) override;
    void setState(CoreTime time,
                  const double state[],
                  const double dstateDt[],
                  const SolverMode& sMode) override;
    void guessState(CoreTime time,
                    double state[],
                    double dstateDt[],
                    const SolverMode& sMode) override;
    virtual StateSizes localStateSizes(const SolverMode& sMode) const override;
    virtual count_t localJacobianCount(const SolverMode& sMode) const override;

  protected:
    void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;

  public:
    void rootTest(const IOdata& inputs,
                  const StateData& stateData,
                  double roots[],
                  const SolverMode& sMode) override;
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& rootMask,
                     const SolverMode& sMode) override;
    virtual void followNetwork(int network, std::queue<GridBus*>& stk) override;

  protected:
    /** @brief compute the Jacobian elements based on the MW control
@param[in] stateData the StateData of the current state of the system
@param[out] matrixDataRef the MatrixData object to store the Jacobian information
@param[in] sMode the SolverMode corresponding to the StateData*/
    void MWJac(const StateData& stateData,
               MatrixData<double>& matrixDataRef,
               const SolverMode& sMode);
    /** @brief compute the Jacobian elements based on the MVar control
@param[in] stateData the StateData of the current state of the system
@param[out] matrixDataRef the MatrixData object to store the Jacobian information
@param[in] sMode the SolverMode corresponding to the StateData*/
    void MVarJac(const StateData& stateData,
                 MatrixData<double>& matrixDataRef,
                 const SolverMode& sMode);
    /** @brief compute the partial derivatives of the power flows based on the tap angle
@param[in] busId the id of the calling bus either 1 or 2 or a busID of one of the attached buses
@param[in] stateData the StateData of the current state of the system
@param[out] matrixDataRef the MatrixData object to store the Jacobian information
@param[in] sMode the SolverMode corresponding to the StateData*/
    void tapAnglePartial(index_t busId,
                         const StateData& stateData,
                         MatrixData<double>& matrixDataRef,
                         const SolverMode& sMode);
    /** @brief compute the partial derivatives of the power flows based on the tap setting
@param[in] busId the id of the calling bus either 1 or 2 or a busID of one of the attached buses
@param[in] stateData the StateData of the current state of the system
@param[out] matrixDataRef the MatrixData object to store the Jacobian information
@param[in] sMode the SolverMode corresponding to the StateData*/
    void tapPartial(index_t busId,
                    const StateData& stateData,
                    MatrixData<double>& matrixDataRef,
                    const SolverMode& sMode);
    /** @brief do any stepped adjustments  based on voltage control from the power flow
calculations
@return ChangeCode::NO_CHANGE if nothing was done,  PARAMETER_ADJUSTMENT if the tap changer was
stepped
*/
    ChangeCode voltageControlAdjust();
    /** @brief do any stepped adjustments  based on MW control from the power flow calculations
@return ChangeCode::NO_CHANGE if nothing was done,  PARAMETER_ADJUSTMENT if the tap changer was
stepped
*/
    ChangeCode MWControlAdjust();
    /** @brief do any stepped adjustments  based on MVAR control from the power flow
calculations
@return ChangeCode::NO_CHANGE if nothing was done,  PARAMETER_ADJUSTMENT if the tap changer was
stepped
*/
    ChangeCode MVarControlAdjust();

    /** compute a valid tap ratio*/
    double getValidTapRatio(double testTapValue) const;
};

}  // namespace griddyn::links
