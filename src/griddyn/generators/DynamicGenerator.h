/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../ControlSignalRouting.h"
#include "../ControllerSignals.h"
#include "../Generator.h"
#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace griddyn {
class GenModel;
class Exciter;
class Stabilizer;
class Governor;
class IsocController;
class Source;
class VoltageCompensator;
class ExcitationLimiter;
class Shaft5;
/**
@ brief class describing a generator intended for dynamic simulations
 a generator is a power production unit in GridDyn.  the base generator class implements methods set
forth in the GridSecondary class and inherits from that class it has mechanics and interfaces for
handling any and all of 4 different components, namely and exciter, governor, generator model, and a
power system stabilizer. as well as control for the power set point and voltage set point
*/
class DynamicGenerator: public Generator {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Select a generator dynamic model configuration to construct.
    enum class DynModel {
        INVALID,
        SIMPLE,
        DC,
        TRANSIENT,
        DETAILED,
        MODEL_ONLY,
        TYPICAL,
        SUBTRANSIENT,
        RENEWABLE,
        NONE,
    };

    /** @brief enum indicating subModel locations in the subObject structure*/
    enum SubModelLocations {
        GEN_MODEL_LOC = 1,
        EXCITER_LOC = 2,
        GOVERNOR_LOC = 3,
        PSS_LOC = 4,
        PSET_LOC = 5,
        VSET_LOC = 6,
        ISOC_CONTROL_LOC = 7,
        VOLTAGE_COMPENSATOR_LOC = 8,
        OEL_LOC = 9,
        UEL_LOC = 10,
        SHAFT_LOC = 11,
    };

  protected:
    static constexpr std::size_t subModelSlotCount =
        SHAFT_LOC + 1;  //!< Number of slots required for the indexed generator submodels.
    GenModel* genModel = nullptr;  //!< generator model
    Exciter* ext = nullptr;  //!< exciter model
    Governor* gov = nullptr;  //!< governor model
    Stabilizer* pss = nullptr;  //!< power system stabilizer type
    Source* pSetControl = nullptr;  //!< source for throttle control
    Source* vSetControl = nullptr;  //!< source for voltage level control
    IsocController* isoc = nullptr;  //!< pointer to a isochronous controller
    VoltageCompensator* voltageCompensator = nullptr;  //!< optional IEEEVC-style compensator
    ExcitationLimiter* oel = nullptr;  //!< Optional overexcitation limiter.
    ExcitationLimiter* uel = nullptr;  //!< Optional underexcitation limiter.
    Shaft5* shaft = nullptr;  //!< Optional multi-mass shaft model.
    GridSubModel* mechanicalPowerSource = nullptr;  //!< optional non-owning Pmech source
    index_t mechanicalPowerOutput = 0;  //!< selected output on the Pmech source
    std::string mechanicalPowerSourceName;  //!< clone/configuration path for the Pmech source
    bool mechanicalPowerSourceExplicit = false;  //!< use the source instead of the local governor
    // const double *m_stateTemp = nullptr;                       //!< temporary state
    // vector(assumed not writable) const double *m_dstate_dt_Temp = nullptr;                   //!<
    // a temporary deriv vector;

    // std::vector<double> m_state_ind;                              //!< a vector holding the
    // indices to indicate if a variable is a algebraic or differential state count_t SSize = 0;
    // //!< the total number of states
    double m_Eft = 0;  //!< place to store a constant the exciter field
    double m_Pmech = 0;  //!< place to store a constant power output
    /// Indices into the generator's shared controller signal frame.
    enum SignalSource : index_t {
        terminalVoltage,
        terminalAngle,
        controllerOmega,
        isochronousFrequency,
        activePowerCommand,
        mechanicalPower,
        voltageSetpoint,
        fieldVoltage,
        exciterVoltage,
        stabilizerOutput,
        governorElectricalPower,
        overExcitationAction,
        underExcitationAction,
        exciterStabilizingFeedback,
        exciterFieldCurrent,
        exciterUelFeedback,
        shaftRotorAngle,
        shaftRotorSpeed,
        rotorTorque,
        machineSignalBase,
        signalSourceCount = machineSignalBase + machineControllerSignalCount,
    };
    /// Values and solver sensitivities of the signals exchanged between generator submodels.
    struct SignalFrame {
        IOdata values = IOdata(signalSourceCount,
                               kNullVal);  //!< Current signal values indexed by SignalSource.
        IOlocs locations =
            IOlocs(signalSourceCount,
                   kNullLocation);  //!< Direct solver locations for the signal values.
        /// Sparse derivative terms for signals that require chain-rule expansion.
        std::vector<std::vector<ControlSignalDerivative>> derivatives =
            std::vector<std::vector<ControlSignalDerivative>>(signalSourceCount);
    };
    SignalFrame signalFrame;  //!< Reusable shared signal frame for the current evaluation.
    std::array<ControlSignalRouting, subModelSlotCount>
        signalRoutes;  //!< Resolved input routing for each generator submodel slot.
    std::array<ControlSignalInputLocations, subModelSlotCount>
        routeInputLocations;  //!< Cached solver locations and translations for each submodel input
                              //!< vector.
    Stabilizer* boundStabilizer =
        nullptr;  //!< Stabilizer used when the current signal bindings were resolved.
    GridSubModel* boundMechanicalPowerSource =
        nullptr;  //!< Mechanical-power model used when the current signal bindings were resolved.
    double activePowerCommandUnclamped = 0.0;  //!< Active-power request before limits are applied.
    bool mechanicalPowerWasInvalid =
        false;  //!< Whether the previous mechanical-power source evaluation was invalid.
    bool signalRoutesReady =
        false;  //!< Whether the generator's controller signal paths have been resolved.

  public:
    /// Translate a model type name to its dynamic configuration enumeration.
    static DynModel dynModelFromString(const std::string& dynModelType);
    /** @brief default constructor
    @param[in] dynModel Dynamic model configuration.
    @param[in] objName Name of the new object.
    */
    DynamicGenerator(DynModel dynModel, const std::string& objName = "gen_$");
    /// Construct a generator without explicitly selecting a dynamic model configuration.
    explicit DynamicGenerator(const std::string& objName = "gen_$");
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;

    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;

    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;
    virtual void setState(CoreTime time,
                          const double state[],
                          const double dstateDt[],
                          const SolverMode& sMode) override;  // for saving the state
    virtual void guessState(CoreTime time,
                            double state[],
                            double dstateDt[],
                            const SolverMode& sMode) override;  // for initial setting of the state
    virtual void updateLocalCache(const IOdata& inputs,
                                  const StateData& stateDataValue,
                                  const SolverMode& sMode) override;
    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    // virtual double get (const std::string &param, units::unit unitType = units::defunit) const
    // override;
    virtual void setFlag(std::string_view flag, bool val = true) override;

    virtual void add(CoreObject* obj) override;
    /** @brief additional add function specific to subModels
    @param[in] obj submodel to add
    @throw unrecognizedObjectError is object is not valid*/
    virtual void add(GridSubModel* obj) override;
    virtual void remove(CoreObject* obj) override;

    /** Allow structural edits before a full dynamic initialization. */
    void resetSignalRoutesForDynamicInitialization();

    /** Connect this machine's single mechanical-power input to a submodel output.
    The source remains owned and evaluated by its normal parent. */
    void setMechanicalPowerSource(GridSubModel* source, index_t outputIndex = 0);
    /** Store a source path for resolution after the complete object tree is available. */
    void setMechanicalPowerSource(std::string_view sourceName, index_t outputIndex = 0);
    /** Restore the conventional local-governor-output-zero connection. */
    void clearMechanicalPowerSource();
    /// Return the explicit mechanical-power source, or the local governor by default.
    GridSubModel* getMechanicalPowerSource() const;
    /// Return the selected output index on the mechanical-power source.
    index_t getMechanicalPowerOutput() const;
    /// Check whether an external mechanical-power source was explicitly configured.
    bool hasExplicitMechanicalPowerSource() const;

    virtual void algebraicUpdate(const IOdata& inputs,
                                 const StateData& stateDataValue,
                                 double update[],
                                 const SolverMode& sMode,
                                 double alpha) override;
    virtual void residual(const IOdata& inputs,
                          const StateData& stateDataValue,
                          double resid[],
                          const SolverMode& sMode) override;
    virtual IOdata getOutputs(const IOdata& inputs,
                              const StateData& stateDataValue,
                              const SolverMode& sMode) const override;

    virtual void derivative(const IOdata& inputs,
                            const StateData& stateDataValue,
                            double deriv[],
                            const SolverMode& sMode) override;

    virtual void outputPartialDerivatives(const IOdata& inputs,
                                          const StateData& stateDataValue,
                                          MatrixData<double>& matrixDataValue,
                                          const SolverMode& sMode) override;
    virtual void ioPartialDerivatives(const IOdata& inputs,
                                      const StateData& stateDataValue,
                                      MatrixData<double>& matrixDataValue,
                                      const IOlocs& inputLocs,
                                      const SolverMode& sMode) override;
    virtual count_t outputDependencyCount(index_t num, const SolverMode& sMode) const override;

    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& stateDataValue,
                                  MatrixData<double>& matrixDataValue,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;

    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

    virtual void rootTest(const IOdata& inputs,
                          const StateData& stateDataValue,
                          double roots[],
                          const SolverMode& sMode) override;
    virtual void rootTrigger(CoreTime time,
                             const IOdata& inputs,
                             const std::vector<int>& rootMask,
                             const SolverMode& sMode) override;
    virtual ChangeCode rootCheck(const IOdata& inputs,
                                 const StateData& stateDataValue,
                                 const SolverMode& sMode,
                                 CheckLevel level) override;

    using Generator::getReactivePower;
    using Generator::getRealPower;
    virtual double getRealPower(const IOdata& inputs,
                                const StateData& stateDataValue,
                                const SolverMode& sMode) const override;
    virtual double getReactivePower(const IOdata& inputs,
                                    const StateData& stateDataValue,
                                    const SolverMode& sMode) const override;

    virtual CoreObject* find(std::string_view object) const override;
    virtual CoreObject* getSubObject(std::string_view typeName, index_t num) const override;
    virtual double getFreq(const StateData& stateDataValue,
                           const SolverMode& sMode,
                           index_t* freqOffset = nullptr) const override;
    virtual double getAngle(const StateData& stateDataValue,
                            const SolverMode& sMode,
                            index_t* angleOffset = nullptr) const override;

  protected:
    /// Evaluate the current active-power reference from the controller or generator schedule.
    virtual double pSetControlUpdate(const IOdata& inputs,
                                     const StateData& stateDataValue,
                                     const SolverMode& sMode);
    /// Evaluate the voltage reference controller output, defaulting to 1 pu.
    virtual double vSetControlUpdate(const IOdata& inputs,
                                     const StateData& stateDataValue,
                                     const SolverMode& sMode);
    /// Return the active-power control output location, or kNullLocation if unavailable.
    virtual index_t pSetLocation(const SolverMode& sMode);
    /// Return the voltage control output location, or kNullLocation if unavailable.
    virtual index_t vSetLocation(const SolverMode& sMode);

  protected:
    /// Model input vectors cached for one solver evaluation.
    class SubModelInputs {
      public:
        std::vector<IOdata> inputs;  //!< Input vectors indexed by generator submodel slot.
        count_t seqID =
            0;  //!< Sequence identifier of the state evaluation used to build the cache.
        SubModelInputs();
    };
    /// Cached solver indices for internal and external generator model inputs.
    class SubModelInputLocs {
      public:
        IOlocs genModelInputLocsInternal;  //!< Locations of machine model inputs originating within
                                           //!< the generator.
        IOlocs genModelInputLocsExternal;  //!< Locations of machine model inputs originating
                                           //!< outside the generator.
        std::vector<IOlocs> inputLocs;  //!< Location vectors indexed by generator submodel slot.
        count_t seqID = 0;  //!< Sequence identifier of the evaluation used to build the locations.
        SubModelInputLocs();
    };
    SubModelInputs subInputs;  //!< Cached submodel signal values.
    SubModelInputLocs subInputLocs;  //!< Cached input locations for Jacobian assembly.

    /// Populate submodel input vectors using the current host inputs and solver state.
    virtual void generateSubModelInputs(const IOdata& inputs,
                                        const StateData& stateDataValue,
                                        const SolverMode& sMode);
    /// Resolve submodel input locations and optional controller output locations.
    virtual void generateSubModelInputLocs(const IOlocs& inputLocs,
                                           const StateData& stateDataValue,
                                           const SolverMode& sMode,
                                           bool includeControllerLocations = true);

    /// Replace an attached submodel and update its reserved slot.
    GridSubModel* replaceModel(GridSubModel* newObject, GridSubModel* oldObject, index_t newIndex);

    /// Resolve the configured mechanical-power source and selected output.
    void resolveMechanicalPowerSource();

    /// Resolve and validate the controller input routes for the configured submodels.
    void compileSignalRoutes();
    /// Refresh the exciter feedback quantities and their solver sensitivities.
    void updateExciterFeedbackValues(const StateData& data, const SolverMode& mode);
    /// Evaluate the generator rotor torque signal.
    void updateRotorTorque(const StateData& data, const SolverMode& mode);
    /// Evaluate the resolved routes feeding the specified submodel.
    void writeModelInputs(SubModelLocations model,
                          const StateData& stateDataValue,
                          const SolverMode& sMode);

    /// Construct the submodel combination for the selected generator configuration.
    void buildDynModel(DynModel dynModel);
};

}  // namespace griddyn
