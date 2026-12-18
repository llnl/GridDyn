/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

// headers
#include "../GridBus.h"
#include "BusControls.h"
#include "core/CoreOwningPtr.hpp"
#include "utilities/MatrixDataCompact.hpp"
#include "utilities/MatrixDataTranslate.hpp"
#include <optional>
#include <span>
#include <string>

namespace griddyn {
class GridBlock;
class Generator;

/** @brief AC network node with voltage, angle, and controller balance equations.
 * @details Uses the GridBus power/sign and ownership conventions. PQ solves real/reactive
 * balance for angle/voltage; PV fixes voltage; AFIX fixes angle; SLK fixes both.
 * Fixed variables retain solver slots with identity constraint equations.
 * Dynamic modes independently select the fixed variables. A DC power-flow approximation
 * suppresses the AC voltage variable; it is distinct from a physical DcBus.
 * Optional frequency estimation adds differential block states. Configure topology and
 * estimation before initialization; state arrays must match the assigned SolverMode offsets.
 * @ingroup gd_network
 */
class AcBus: public GridBus {
    friend class BusControls;

  public:
    const ModelDescription& getModelDescription() const override;
    /** @brief flags for the buses*/
    enum BusFlags {
        USE_AUTOGEN = OBJECT_FLAG2,  //!< indicator if the bus is using an autogen
        SLAVE_BUS = OBJECT_FLAG3,  //!< indicator that the bus is a slave Bus
        MASTER_BUS = OBJECT_FLAG4,  //!< indicator that a bus is a master bus
        DIRECTCONNECT = OBJECT_FLAG5,  //!< indicator that a bus is direct connected to another bus
        IDENTICAL_PQ_CONTROL_OBJECTS =
            OBJECT_FLAG6,  //!< indicator that the P and Q control are the same units
        COMPUTE_FREQUENCY =
            OBJECT_FLAG7,  //!< indicator that the bus should compute the frequency value
        IGNORE_ANGLE =
            OBJECT_FLAG8,  //!< indicator that the bus should ignore the angle in update functions
        PREV_LOW_VOLTAGE_ALERT =
            OBJECT_FLAG9,  //!< indicator that the bus has triggered a low voltage alert
    };

  protected:
    /// Active reactive-power limit when the bus has departed from PV operation.
    enum class ReactiveLimit { NONE, LOWER, UPPER };
    count_t oCount = 0;  //!< counter for updates
    BusType prevType = BusType::PQ;  //!< previous type container if the type automatically changes
    ReactiveLimit pvReactiveLimit = ReactiveLimit::NONE;  //!< Reactive-power limit that caused the
                                                          //!< current PV-to-PQ transition, if any.
    DynBusType prevDynType =
        DynBusType::NORMAL;  //!< previous type container if the type automatically changes
    MatrixDataCompact<2, 3> partDeriv;  //!< structure containing the partial derivatives
    model_parameter aTarget = 0.0;  //!< an angle Target(for SLK and afix bus types)
    model_parameter vTarget = 1.0;  //!< a target voltage
    model_parameter participation =
        1.0;  //!< overall participation factor in power regulation for an area
    model_parameter refAngle = 0.0;  //!< reference Angle
    model_parameter Vmin = 0;  //!< [pu]    voltage minimum
    model_parameter Vmax = kBigNum;  //!< [pu]    voltage maximum
    model_parameter tieError = 0.0;  //!< tieLine error
    model_parameter prevPower = 0.0;  //!< previous power level
    model_parameter Tw = 0.1;  //!< time constant for the frequency estimator
    model_parameter frequencyFilterTf = 0.02;  //!< optional lag time constant [s]
    model_parameter frequencyFilterTw = 0.1;  //!< optional washout time constant [s]
    model_parameter frequencyFilterFn = 60.0;  //!< optional nominal frequency [Hz]
    bool frequencyFilterConfigured = false;  //!< use the lag/washout frequency block
    double pFlowInitialVoltage = 1.0;  //!< original bus voltage before PV target initialization
    bool pFlowInitialVoltageCaptured = false;  //!< Whether the initial bus voltage has already been
                                               //!< recorded for power-flow initialization.
    bool ignoreReactivePowerLimits =
        false;  //!< power-flow Q enforcement policy from initialization

    CoreTime lastSetTime = negTime;  //!< time of the last accepted algebraic sample
    double lastAcceptedVoltage = 1.0;  //!< accepted voltage [pu], unaffected by prediction
    double lastAcceptedAngle = 0.0;  //!< accepted angle [rad], unaffected by prediction
    CoreOwningPtr<GridBlock> fblock;  //!< pointer to frequency estimator block

    BusControls busController;  //!< pointer to the eControls object
    // extra blocks and object for remote controlled buses and bus merging
    MatrixDataTranslate<4> of;  //!< Jacobian translation used for bus inputs and remote controls.
    index_t lastSmode =
        kInvalidLocation;  //!< Last solver mode index used to configure the Jacobian translation.

  public:
    /** @brief default constructor*/
    explicit AcBus(const std::string& objName = "bus_$");
    /** @brief alternate constructor to specify voltage and angle
    @param[in] vStart the initial voltage
    @param[in] angleStart the initial angle
    @param[in] objName the object name
    */
    AcBus(double vStart, double angleStart, const std::string& objName = "bus_$");

    virtual ~AcBus();

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    // add components
    using GridBus::add;
    virtual void add(CoreObject* obj) override;
    /** @brief  add a GridBus object for merging buses*/
    virtual void add(AcBus* bus);
    // remove components
    using GridBus::remove;
    virtual void remove(CoreObject* obj) override;

    /// Remove the supplied bus from the merged bus group.
    virtual void remove(AcBus* bus);
    // deal with control alerts
    virtual void alert(CoreObject* obj, int code) override;

    // dynInitializeB
    virtual void setOffsets(const SolverOffsets& newOffsets, const SolverMode& sMode) override;
    virtual void setOffset(index_t offset, const SolverMode& sMode) override;

    virtual StateSizes localStateSizes(const SolverMode& sMode) const override;

    virtual count_t localJacobianCount(const SolverMode& sMode) const override;

    virtual void setRootOffset(index_t roffset, const SolverMode& sMode) override;

  protected:
    virtual void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void pFlowObjectInitializeB() override;

  public:
    virtual ChangeCode powerFlowAdjust(const IOdata& inputs,
                                       std::uint32_t flags,
                                       CheckLevel level) override;  // only applicable in pFlow
    /** @brief  adjust the power levels of the contained adjustable secondary objects
    @param[in] adjustment the amount of the adjustment requested*/
    virtual void generationAdjust(double adjustment) override;
    virtual void pFlowCheck(std::vector<Violation>& violations) override;
    /** Validate and report the solved swing dispatch against controller MW limits. */
    bool checkSwingPowerLimit(double allowancePercent);
    /** MW adjustment in per unit that other generators need to return this swing to its limit. */
    double swingPowerRedispatch(double allowancePercent) const;
    virtual void reset(ResetLevels level = ResetLevels::MINIMAL) override;
    // dynInitializeB dynamics
  protected:
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

  public:
    virtual void disable() override;
    virtual void disconnect() override;
    /** @brief Configure the optional lag/washout frequency estimator before dynamic initialization.
     * @param filterTime positive, finite input-filter time constant [s]
     * @param washoutTime positive, finite derivative-filter time constant [s]
     * @param nominalFrequency positive, finite nominal frequency [Hz]
     * @details Enables frequency estimation and replaces an existing simple derivative estimator.
     * Repeated calls before initialization update the same filter.
     * @throws InvalidParameterValue for invalid parameters or configuration after initialization
     */
    void configureFrequencyFilter(double filterTime,
                                  double washoutTime,
                                  double nominalFrequency = 60.0);
    using GridBus::reconnect;
    virtual void reconnect(GridBus* mapBus) override;
    // parameter set functions
    /** @brief Set compute_frequency (alias use_frequency) or an inherited flag.
     * @details Enabling/disabling the estimator changes its owned subobject and must precede
     * dynamic initialization. Repeating the current setting is a no-op.
     * @throws InvalidParameterValue if an estimator state change is requested after initialization
     */
    virtual void setFlag(std::string_view flag, bool val = true) override;
    /** @brief Query the estimator-enabled flag or an inherited flag. */
    virtual bool getFlag(std::string_view flag) const override;
    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    // parameter get functions
    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;

    // solver functions
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& stateDataValue,
                                  MatrixData<double>& matrixDataValue,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;
    virtual void residual(const IOdata& inputs,
                          const StateData& stateDataValue,
                          double resid[],
                          const SolverMode& sMode) override;
    virtual void derivative(const IOdata& inputs,
                            const StateData& stateDataValue,
                            double deriv[],
                            const SolverMode& sMode) override;
    virtual void algebraicUpdate(const IOdata& inputs,
                                 const StateData& stateDataValue,
                                 double update[],
                                 const SolverMode& sMode,
                                 double alpha) override;
    virtual void voltageUpdate(const StateData& stateDataValue,
                               double update[],
                               const SolverMode& sMode,
                               double alpha) override;
    virtual void guessState(CoreTime time,
                            double state[],
                            double dstateDt[],
                            const SolverMode& sMode) override;

    /** @brief Attempt bounded local recovery of the assigned bus state.
    @details Uses ConvergeMode to select single, repeated, strong, or voltage-only iterations.
    This is a recovery aid, not a substitute for solving the network equations.
    @param[in] time  the time of the corresponding states
    @param[in,out]  state the states of the system at present and shifted to match the updates
    @param[in,out] dstateDt  the derivatives of the state that get updated
    @param[in] sMode the solvemode matching the states
    @param[in] mode  the mode of the convergence
    @param[in] tol  the convergence tolerance
    */
    virtual void converge(CoreTime time,
                          double state[],
                          double dstateDt[],
                          const SolverMode& sMode,
                          ConvergeMode mode = ConvergeMode::HIGH_ERROR_ONLY,
                          double tol = 0.01) override;
    /** @brief  try to shift the local states to something more valid
      called when the current states do not make a consistent condition,  calling converge will
    attempt to move them to a more valid state mode controls how this is done  0- does a single
    iteration loop mode=1 tries to iterate until convergence based on tol mode=2  tries harder
    mode=3 does it with voltage only
    @param[in] sMode the solver mode matching the states
    @param[in] mode  the mode of the convergence
    @param[in] tol  the tolerance to converge to
    */
    virtual void localConverge(const SolverMode& sMode, int mode = 0, double tol = 0.01);
    /** @brief Refresh cached power totals from the stored bus voltage and angle. */
    virtual void updateLocalCache() override;
    virtual void updateLocalCache(const IOdata& inputs,
                                  const StateData& stateDataValue,
                                  const SolverMode& sMode) override;

  protected:
    /** @brief  compute adjustments required for the dynamic update*/
    virtual void computePowerAdjustments();
    /** Redispatch local voltage-controlling generators to meet reactive balance. */
    bool dispatchLocalVoltageControls(double requiredReactivePower,
                                      bool allowUniformFallback = false);
    /** @brief  compute the partial derivatives based on the given state data
    @param[in] stateDataValue  the state Data in question
    @param[in] sMode the solver mode*/
    virtual void computeDerivatives(const StateData& stateDataValue, const SolverMode& sMode);

  public:
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

    virtual void setState(CoreTime time,
                          const double state[],
                          const double dstateDt[],
                          const SolverMode& sMode) override;
    /** @brief a faster function to set the voltage and angle of a bus*
    @param[in] vnew  the new voltage
    @param[in] anew  the new angle
    */
    virtual void setVoltageAngle(double vnew, double anew) override;
    // for identifying which variables are algebraic vs differential
    virtual void getVariableType(double sdata[],
                                 const SolverMode& sMode) override;  // only applicable in DAE
    // mode
    virtual void getTols(double tols[], const SolverMode& sMode) override;
    // dynamic simulation

    /** @brief Propagate the local real/reactive balance to adjustable components or a link.
    @param[in] makeSlack  flag indicating that the bus should be made a slack bus after propagating
    the power
    @return legacy adjustment status; see GridBus::propogatePower()
    */
    virtual int propogatePower(bool makeSlack = false) override;

    /** @brief get the maximum real power generation
     * @return the maximum real power generation
     **/
    virtual double getMaxGenReal() const override;
    /** @brief get the maximum reactive power generation
     * @return the maximum reactive power generation
     **/
    virtual double getMaxGenReactive() const override;

    /** @brief Return upward real-power capacity [pu] from registered controllers.
     * @param time response horizon; maxTime requests unrestricted capacity
     */
    virtual double getAdjustableCapacityUp(CoreTime time = maxTime) const override;
    /** @brief Return downward real-power capacity [pu] from registered controllers.
     * @param time response horizon; maxTime requests unrestricted capacity
     */
    virtual double getAdjustableCapacityDown(CoreTime time = maxTime) const override;
    /** @brief the dPdf partial derivative  (may be deprecated in the future)
     * @return the @f$\frac{\partial P}{\partial f}@f$
     **/
    virtual double getdPdf() const override;

    /** @brief get the tie error (may be deprecated in the future)
     * @return the tie error
     **/
    virtual double getTieError() const override;

    /** @brief Return the frequency-response contribution of the reference generator, if present. */
    virtual double getFreqResp() const override;

    /** @brief get available regulation
     * @return the available regulation
     **/
    virtual double getRegTotal() const override;

    /** @brief get the scheduled power
     * @return the scheduled power
     **/
    virtual double getSched() const override;

    virtual IOdata getOutputs(const IOdata& inputs,
                              const StateData& stateDataValue,
                              const SolverMode& sMode) const override;
    virtual index_t getOutputLoc(const SolverMode& sMode, index_t num) const override;

    virtual IOlocs getOutputLocs(const SolverMode& sMode) const override;
    using GridBus::getAngle;
    using GridBus::getFreq;
    using GridBus::getVoltage;
    /** @brief get the voltage
    * @param[in] state the system state
    @param[in] sMode the corresponding SolverMode to the state
    @return the bus voltage
    **/
    virtual double getVoltage(const double state[], const SolverMode& sMode) const override;
    /** @brief get the angle
    * @param[in] state the system state
    @param[in] sMode the corresponding SolverMode to the state
    @return the bus angle
    **/
    virtual double getAngle(const double state[], const SolverMode& sMode) const override;
    /** @brief get the voltage
    * @param[in] stateDataValue the system state data
    @param[in] sMode the corresponding SolverMode to the state data
    @return the bus voltage
    **/
    virtual double getVoltage(const StateData& stateDataValue,
                              const SolverMode& sMode) const override;
    /** @brief get the angle
    * @param[in] stateDataValue the system state data
    @param[in] sMode the corresponding SolverMode to the state
    @return the bus angle
    **/
    virtual double getAngle(const StateData& stateDataValue,
                            const SolverMode& sMode) const override;
    /** @brief get the bus frequency
    * @param[in] stateDataValue the system state data
    @param[in] sMode the corresponding SolverMode to the state
    @return the bus frequency
    **/
    virtual double getFreq(const StateData& stateDataValue, const SolverMode& sMode) const override;

    virtual ChangeCode rootCheck(const IOdata& inputs,
                                 const StateData& stateDataValue,
                                 const SolverMode& sMode,
                                 CheckLevel level) override;
    /** @brief Return fixed-variable bits: bit 0 for angle, bit 1 for voltage.
     * @details Includes solver restrictions such as differential-only and DC approximation modes.
    @param[in] sMode the corresponding SolverMode to the state
    @return the system mode
    **/
    virtual int getMode(const SolverMode& sMode) const;
    /** @brief Whether the angle slot uses real-power balance instead of a fixed-angle equation.
    @param[in] sMode the corresponding SolverMode to the state
    @return true for a connected bus with an algebraic angle balance equation
    **/
    virtual bool useAngle(const SolverMode& sMode) const;
    /** @brief Whether the voltage slot uses reactive balance instead of a fixed-voltage equation.
    @param[in] sMode the corresponding SolverMode to the state
    @return true for a connected bus with an AC algebraic voltage balance equation
    **/
    virtual bool useVoltage(const SolverMode& sMode) const;

    virtual void updateFlags(bool dynOnly = false) override;

    /** @brief refresh aggregate controller limits after all controls have registered. */
    void updateControlLimits();
    // for registering and removing power control objects

    /** @brief  register an object for voltage control on a bus*/
    void registerVoltageControl(GridComponent* comp) override;
    /** @brief  remove an object from voltage control on a bus*/
    void removeVoltageControl(GridComponent* comp) override;
    /** @brief return the number of active voltage-control objects on this bus*/
    count_t voltageControlCount() const
    {
        return static_cast<count_t>(busController.vControlObjects.size() +
                                    busController.vControlLinks.size());
    }

    /// Return the secondary components registered to regulate this bus voltage.
    std::span<GridSecondary* const> voltageControlObjects() const
    {
        return busController.vControlObjects;
    }
    /** @brief select the stable reference controller for a generator-only indirect group. */
    Generator* indirectVoltageControlReference() const;
    /** @brief  register an object for power control on a bus*/
    void registerPowerControl(GridComponent* comp) override;
    /** @brief  remove an object from power control on a bus*/
    void removePowerControl(GridComponent* comp) override;

    // for dealing with buses merged with zero impedance link
    /** @brief  merge a bus with the calling bus*/
    virtual void mergeBus(GridBus* mbus) override;
    /** @brief  unmerge a bus with the calling bus*/
    virtual void unmergeBus(GridBus* mbus) override;
    /** @brief  check if all the buses that are merged should be*/
    virtual void checkMerge() override;

  protected:
    /** @brief compute the current power-balance error
    @param[in] stateDataValue the StateData from which to compute the error
    @param[in] sMode the SolverMode corresponding to the stateData
    @return the error in the power balance equations
    */
    virtual double computeError(const StateData& stateDataValue, const SolverMode& sMode) override;

  private:
    busPowers uncontrolledPower() const;
    struct SwingPowerViolation {
        double required;
        double limit;
        bool exceedsAllowance(double percent) const;
    };
    std::optional<SwingPowerViolation> swingPowerViolation() const;
    void convergeHighErrorOnly(const StateData& stateDataValue,
                               double state[],
                               const SolverMode& sMode,
                               double& err,
                               double tol);
    bool convergeStrongIteration(const StateData& stateDataValue,
                                 double state[],
                                 const SolverMode& sMode,
                                 ConvergeMode& mode,
                                 double& err,
                                 double& voltageValue,
                                 double& angleValue,
                                 bool useVoltageState,
                                 bool useAngleState,
                                 index_t voltageOffset,
                                 index_t angleOffset,
                                 double currentModeVoltageLimit,
                                 double tol,
                                 int& iteration);
    bool convergeVoltageOnly(const StateData& stateDataValue,
                             double state[],
                             const SolverMode& sMode,
                             ConvergeMode& mode,
                             double& voltageValue,
                             double angleValue,
                             double frequencyValue,
                             bool useVoltageState,
                             index_t voltageOffset,
                             double tol,
                             bool& forceVoltageUp,
                             int& iteration);
    double getAverageAngle() const;
    count_t getDependencyCount(const SolverMode& sMode) const;
    Generator* keyGen = nullptr;
};

}  // namespace griddyn
