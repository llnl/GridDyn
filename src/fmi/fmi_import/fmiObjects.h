/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "fmiImport.h"
#include "fmiNumericCast.h"
#include <exception>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

/** base fmiException*/
class FmiException: public std::exception {
    virtual const char* what() const noexcept override { return "fmi Exception"; }
};

/** fmi exception for when fmiDiscard was returned*/
class FmiDiscardException: public FmiException {
    virtual const char* what() const noexcept override { return "return fmiDiscard"; }
};
/** fmi exception for when fmiWarning was returned*/
class FmiWarningException: public FmiException {
    virtual const char* what() const noexcept override { return "return fmiWarning"; }
};

/** fmi exception for when an error was returned*/
class FmiErrorException: public FmiException {
    virtual const char* what() const noexcept override { return "return fmiError"; }
};

/** fmi exception for when a fatal error was returned*/
class FmiFatalException: public FmiException {
    virtual const char* what() const noexcept override { return "return fmiFatal"; }
};

class Fmi2Object;

/** A saved FMI 2 state. Keeps its originating instance and binary alive until release. */
class Fmi2SavedState {
  public:
    /// Create an empty state that does not refer to any FMU state.
    Fmi2SavedState() = default;
    /// Transfer ownership of a saved state.
    Fmi2SavedState(Fmi2SavedState&&) noexcept = default;
    /// Transfer ownership of a saved state.
    Fmi2SavedState& operator=(Fmi2SavedState&&) noexcept = default;
    Fmi2SavedState(const Fmi2SavedState&) = delete;
    Fmi2SavedState& operator=(const Fmi2SavedState&) = delete;
    /// Return true when the object holds a saved FMU state.
    explicit operator bool() const noexcept { return static_cast<bool>(state); }

  private:
    friend class Fmi2Object;
    /// Owns the FMU state handle; released through the instance that created it.
    std::shared_ptr<void> state;
    /// Component that produced the state, used to reject restores on another instance.
    fmi2Component component{nullptr};
    /// Operating mode of the instance when the state was saved.
    FmuMode mode{FmuMode::INSTANTIATED_MODE};
};

/** base class containing the operation functions for working with an FMU*/
class Fmi2Object {
  public:
    bool exceptionOnDiscard =
        true;  //!< flag indicating that an exception should be thrown when an input is discarded
    bool exceptionOnWarning =
        false;  //!< flag indicating that an exception should be thrown on a fmiWarning
  public:
    /// Wrap an instantiated component and share its metadata and common entry points.
    Fmi2Object(fmi2Component cmp,
               std::shared_ptr<const FmiInfo> keyInfo,
               std::shared_ptr<const FmiCommonFunctions> comFunc);
    /// Release the component once this object and any saved states that refer to it are gone.
    virtual ~Fmi2Object();
    /// Configure the FMU experiment before entering initialization mode.
    /// @param toleranceDefined Whether to pass a relative tolerance to the FMU.
    /// @param tolerance Requested relative tolerance.
    /// @param startTime Simulation start time in seconds.
    /// @param stopTimeDefined Whether the simulation has a specified stop time.
    /// @param stopTime Simulation stop time in seconds.
    void setupExperiment(fmi2Boolean toleranceDefined,
                         fmi2Real tolerance,
                         fmi2Real startTime,
                         fmi2Boolean stopTimeDefined,
                         fmi2Real stopTime);
    /// Request a lifecycle transition using the FMU's common entry points.
    virtual void setMode(FmuMode newMode);
    /// Return the operating mode tracked by this wrapper.
    FmuMode getCurrentMode() const;
    /// Reset the FMU and return it to the instantiated mode.
    void reset();

    /// Read a scalar value by its name in the model description.
    template<typename T>
    T get(const std::string& param) const
    {
        const auto& ref = info->getVariableInformation(param);
        if constexpr (std::is_arithmetic_v<T>) {
            switch (ref.type.value()) {
                case FmiVariableType::REAL:
                    return getScalar<T, fmi2Real>(ref, commonFunctions->fmi2GetReal);
                case FmiVariableType::INTEGER:
                case FmiVariableType::ENUMERATION:
                    return getScalar<T, fmi2Integer>(ref, commonFunctions->fmi2GetInteger);
                case FmiVariableType::BOOLEAN:
                    return getScalar<T, fmi2Boolean>(ref, commonFunctions->fmi2GetBoolean);
                default:
                    break;
            }
        } else if constexpr (std::is_constructible_v<T, fmi2String>) {
            if (ref.type == FmiVariableType::STRING) {
                fmi2String result = nullptr;
                const auto status = commonFunctions->fmi2GetString(comp, &ref.valueRef, 1, &result);
                return T{readableStatus(status) && result != nullptr ? result : ""};
            }
        }
        handleNonOKReturnValues(fmi2Discard);
        return T{};
    }

    /// Read real values into a buffer with one entry per value reference.
    void get(const FmiVariableSet& vrset, fmi2Real[]) const;
    /// Read integer or Boolean values into a buffer with one entry per reference.
    void get(const FmiVariableSet& vrset, fmi2Integer[]) const;
    /// Read FMI string pointers into a buffer with one entry per reference.
    void get(const FmiVariableSet& vrset, fmi2String[]) const;

    /// Write integer or Boolean values in the order of the supplied references.
    void set(const FmiVariableSet& vrset, fmi2Integer[]);

    /// Write real values in the order of the supplied references.
    void set(const FmiVariableSet& vrset, fmi2Real[]);

    /// Write a string value to the named FMI variable.
    void set(const std::string& param, const char* val);
    /// Write a string value to the named FMI variable.
    void set(const std::string& param, const std::string& val);

    /// Write a numeric value to the named FMI variable, converting to its scalar type.
    /// Values that cannot be represented in the variable's type are rejected.
    template<typename T>
        requires std::is_arithmetic_v<T>
    void set(const std::string& param, T val)
    {
        const auto& ref = info->getVariableInformation(param);
        fmi2Status status = fmi2Discard;
        switch (ref.type.value()) {
            case FmiVariableType::REAL: {
                const auto value = fmi_detail::checkedNumericCast<fmi2Real>(val, "FMI 2 Real");
                status = commonFunctions->fmi2SetReal(comp, &ref.valueRef, 1, &value);
            } break;
            case FmiVariableType::INTEGER:
            case FmiVariableType::ENUMERATION: {
                const auto value =
                    fmi_detail::checkedNumericCast<fmi2Integer>(val, "FMI 2 Integer");
                status = commonFunctions->fmi2SetInteger(comp, &ref.valueRef, 1, &value);
            } break;
            case FmiVariableType::BOOLEAN: {
                const auto value = fmi_detail::checkedNumericCast<bool>(val, "FMI 2 Boolean") ?
                    fmi2True :
                    fmi2False;
                status = commonFunctions->fmi2SetBoolean(comp, &ref.valueRef, 1, &value);
            } break;
            default:
                break;
        }
        if (status != fmi2OK) {
            handleNonOKReturnValues(status);
        }
    }

    /// Pass a Boolean value to the FMI Boolean setter for a named reference.
    void setFlag(const std::string& param, bool val);
    /// Capture the current internal state through the FMU's state callback.
    void getFmuState(fmi2FMUstate* fmuState);
    /// Restore the FMU from a previously captured or deserialized state.
    void setFmuState(fmi2FMUstate fmuState);
    /// Release a state handle captured by getFmuState or deserializeState.
    void freeFmuState(fmi2FMUstate* fmuState);
    /// Capture the current state with automatic release and instance ownership checks.
    Fmi2SavedState saveState();
    /// Restore a state captured by this instance, returning the instance to the saved mode.
    /// @throw std::invalid_argument if the state is empty or was captured by another instance.
    void restoreState(const Fmi2SavedState& state);

    /// Return the byte count required to serialize the supplied state.
    size_t serializedStateSize(fmi2FMUstate fmuState);
    /// Encode a state in the supplied buffer, using the size reported by serializedStateSize().
    void serializeState(fmi2FMUstate fmuState, fmi2Byte serializedState[], size_t size);

    /// Write the selected real inputs in active-input order.
    void setInputs(const fmi2Real inputs[]);
    /// Read the current real input values in active-input order.
    void getCurrentInputs(fmi2Real inputs[]);
    /// Read the real output values in active-output order.
    void getOutputs(fmi2Real outputs[]) const;
    /// Read one real output by active-output position, or return -1e48 if out of range.
    fmi2Real getOutput(size_t outNum) const;
    /// Reconstruct an FMU state handle from a serialized byte buffer.
    void deserializeState(const fmi2Byte serializedState[], size_t size, fmi2FMUstate* fmuState);
    /// Evaluate the directional derivative exposed by the FMU.
    /// @param vUnknownRef References to the variables whose directional derivatives are requested.
    /// @param nUnknown Number of unknown variable references.
    /// @param vKnownRef References to the variables spanning the perturbation direction.
    /// @param unknown Number of known variable references.
    /// @param dvKnown Direction components in the order of @p vKnownRef.
    /// @param[out] dvUnknown Result components in the order of @p vUnknownRef.
    void getDirectionalDerivative(const fmi2ValueReference vUnknownRef[],
                                  size_t nUnknown,
                                  const fmi2ValueReference vKnownRef[],
                                  size_t unknown,
                                  const fmi2Real dvKnown[],
                                  fmi2Real dvUnknown[]);

    /// Evaluate the FMI directional derivative for one pair of variables.
    /// @param indexX Zero-based index of the unknown variable.
    /// @param indexY Zero-based index of the known variable.
    /// @param deltaX Direction component passed to the FMU for the known variable.
    /// @return The directional derivative component returned for the unknown variable.
    fmi2Real getPartialDerivative(int indexX, int indexY, double deltaX);
    /// Select real outputs by name in the requested order. Use @c all to select the default
    /// outputs.
    void setOutputVariables(const std::vector<std::string>& outNames);
    /// Select real outputs by zero-based index in the model description's variable list.
    void setOutputVariables(const std::vector<int>& outIndices);
    /// Select real inputs by name in the requested order. Use @c all to select the default inputs.
    void setInputVariables(const std::vector<std::string>& inNames);
    /// Select real inputs by zero-based index in the model description's variable list.
    void setInputVariables(const std::vector<int>& inIndices);

    /// Return a value-reference set for the named variable.
    FmiVariableSet getVariableSet(const std::string& variable) const;
    /// Return a value-reference set for a zero-based variable index.
    FmiVariableSet getVariableSet(int index) const;
    /// Return the shared metadata for this instance.
    const FmiInfo* getFmiInformation() const { return info.get(); }
    /// Return the number of selected real inputs.
    int inputSize() const { return static_cast<int>(activeInputs.getVrCount()); }
    /// Return the number of selected real outputs.
    int outputSize() const { return static_cast<int>(activeOutputs.getVrCount()); }

    /// Return the selected output names in order, or the FMU's output names if none are selected.
    std::vector<std::string> getOutputNames() const;
    /// Return the selected input names in order, or the FMU's input names if none are selected.
    std::vector<std::string> getInputNames() const;

    /// Check whether the named parameter or input matches the requested scalar type.
    bool isParameter(const std::string& param, FmiVariableType type = FmiVariableType::NUMERIC);
    /// Check whether the named variable exists and matches the requested scalar type.
    bool isVariable(const std::string& var, FmiVariableType type = FmiVariableType::NUMERIC);
    /// Return the common FMI entry points used by the instance.
    std::shared_ptr<const FmiCommonFunctions> getFmiCommonFunctions() const
    {
        return commonFunctions;
    }

    /// Return the FMI component handle owned by the wrapper.
    fmi2Component getFmiComponent() const { return comp; }

  protected:
    fmi2Component comp;  //!< Opaque handle for the instantiated FMU component.
    FmuMode currentMode = FmuMode::INSTANTIATED_MODE;  //!< Operating mode tracked by the wrapper.
    /// Shared model description used for names, types, and value references.
    std::shared_ptr<const FmiInfo> info;
    // structures for maintaining the inputs and outputs
    FmiVariableSet activeInputs;  //!< Value references for the selected real inputs.
    /// Model description indices in the same order as the active input references.
    std::vector<int> activeInputIndices;
    FmiVariableSet activeOutputs;  //!< Value references for the selected real outputs.
    /// Model description indices in the same order as the active output references.
    std::vector<int> activeOutputIndices;

    /// Handle an FMI callback status other than OK.
    void handleNonOKReturnValues(fmi2Status retval) const;
    /** set the inputs to all the defined inputs*/
    void setDefaultInputs();
    /** set the outputs to be all defined outputs*/
    void setDefaultOutputs();

  private:
    /// Return true when a status is usable. Pending is an error here; warnings are reported
    /// through handleNonOKReturnValues.
    bool readableStatus(fmi2Status status) const
    {
        if (status == fmi2OK) {
            return true;
        }
        if (status == fmi2Pending) {
            throw FmiErrorException();
        }
        handleNonOKReturnValues(status);
        return status == fmi2Warning;
    }

    /// Read one scalar through a getter, returning a default value when the status is unusable.
    template<class T, class Native, class Getter>
    T getScalar(const VariableInformation& ref, const Getter& getter) const
    {
        Native result{};
        const auto status = getter(comp, &ref.valueRef, 1, &result);
        if (!readableStatus(status)) {
            return T{};
        }
        return fmi_detail::checkedNumericCast<T>(result, "FMI 2 getter result");
    }

    std::shared_ptr<const FmiCommonFunctions> commonFunctions;
    /// Keeps the component alive; its deleter frees the instance when the last owner is released.
    std::shared_ptr<void> componentOwner;
};

/** class containing the information for working with a model exchange object*/
class Fmi2ModelExchangeObject: public Fmi2Object {
  public:
    /// Wrap a Model Exchange component with its metadata and FMI entry points.
    Fmi2ModelExchangeObject(fmi2Component cmp,
                            std::shared_ptr<const FmiInfo> keyInfo,
                            std::shared_ptr<const FmiCommonFunctions> comFunc,
                            std::shared_ptr<const FmiModelExchangeFunctions> meFunc);
    /// Perform one discrete-state update and populate the FMI event information.
    void updateDiscreteStates(fmi2EventInfo* fmi2eventInfo);
    /// Iterate event equations and enter continuous-time mode if the FMU continues.
    fmi2EventInfo finishEventIteration();
    /** call for a completed integrator step
    @param[in] noSetFMUStatePriorToCurrentPoint flag indicating that the state will not be updated
    at a prior time point
    @param[out] enterEventMode output flag indicating that an event was triggered and event Mode
    needs to be entered
    @param[out] terminatesSimulation output flag indicating thaat the simulation was terminated
    @throw an error if the underlying fmi returns an error code
    */
    void completedIntegratorStep(fmi2Boolean noSetFMUStatePriorToCurrentPoint,
                                 fmi2Boolean* enterEventMode,
                                 fmi2Boolean* terminatesSimulation);
    /// Set the independent time for Model Exchange evaluations.
    void setTime(fmi2Real time);
    /// Supply the current continuous state vector to the FMU.
    void setStates(const fmi2Real states[]);
    /// Fill the caller's buffer with the derivatives of the continuous states.
    void getDerivatives(fmi2Real derivatives[]) const;
    /// Fill the caller's buffer with the current zero-crossing indicator values.
    void getEventIndicators(fmi2Real eventIndicators[]) const;
    /** get the current values for the states
    @param[out] states the location to store the state data states must have sufficient space
    allocated for the states
    */
    void getStates(fmi2Real states[]) const;
    /** get the nominal expected values for the states
    @param[out] nominalValues the location to store the state data states must have sufficient space
    allocated for the states
    */
    void getStateNominals(fmi2Real nominalValues[]) const;
    /** set the operating state of the FMU
     */
    virtual void setMode(FmuMode mode) override;
    /** get the number of the states*/
    size_t getNumberOfStates() const { return numStates; }
    /** get the number of indicators*/
    size_t getNumberOfIndicators() const { return numIndicators; }
    /** get a pointer to the model exchange functions from the library
     */
    std::shared_ptr<const FmiModelExchangeFunctions> getModelExchangeFunctions() const
    {
        return ModelExchangeFunctions;
    }
    /** get the names of the states
    @return a vector strings containing the names of the states*/
    std::vector<std::string> getStateNames() const;

  private:
    size_t numStates = 0;  //!< the number of states in the FMU
    size_t numIndicators = 0;  //!< the number of event Indicators in the FMU
    std::shared_ptr<const FmiModelExchangeFunctions>
        ModelExchangeFunctions;  //!< pointer the library model exchange functions
};

/** class containing the Information for working with a FMI coSimulation object*/
class Fmi2CoSimObject: public Fmi2Object {
  public:
    /**constructor*/
    Fmi2CoSimObject(fmi2Component cmp,
                    std::shared_ptr<const FmiInfo> keyInfo,
                    std::shared_ptr<const FmiCommonFunctions> comFunc,
                    std::shared_ptr<const FmiCoSimFunctions> csFunc);
    /** set the input derivatives of particular order
    @param[in] order the derivative order to set
    @param[in] dIdt the input derivatives must be of the size as the number of inputs
    */
    void setInputDerivatives(int order, const fmi2Real dIdt[]);
    /** get the output derivatives of a particular order
    @param[in] order the order of the derivatives to retrieve
    @param[out] dOdt the output derivatives
    */
    void getOutputDerivatives(int order, fmi2Real dOdt[]) const;
    /** advance a time step
    @param[in] currentCommunicationPoint the current communication point
    @param[in] communicationStepSize the size of the communication step
    @param[in] noSetFMUStatePriorToCurrentPoint flag indicating whether setting the FMU state is
    skipped before the current point
    */
    void doStep(fmi2Real currentCommunicationPoint,
                fmi2Real communicationStepSize,
                fmi2Boolean noSetFMUStatePriorToCurrentPoint);
    /** cancel a pending time step*/
    void cancelStep();
    /** get the last completed time step*/
    fmi2Real getLastStepTime() const;
    /** check if the current step is still pending*/
    bool isPending();
    /** get the status string*/
    std::string getStatus() const;

    /// Return the Co-Simulation entry points used by the instance.
    std::shared_ptr<const FmiCoSimFunctions> getCoSimulationFunctions() const
    {
        return CoSimFunctions;
    }

  private:
    std::shared_ptr<const FmiCoSimFunctions> CoSimFunctions;
    bool stepPending;
};
