/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../FMI2/fmi2FunctionTypes.h"
#include "fmiInfo.h"
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

class ReaderElement;

namespace boost {
namespace dll {
    class shared_library;
}
}  // namespace boost

/** class instantiating a logger object that can be transferred easily and updated
 */
class FmiLogger: public std::enable_shared_from_this<FmiLogger> {
  public:
    /// Create a logger that forwards to the default output until a callback is set.
    FmiLogger(): checkCode(validationCode) {}
    /** destructor
    @details this class is used by a shared C library as a pointer and memory reference
    there are cases where despite best intentions it might get used after being deleted
    in which case to prevent the actual callback from being executed a memory sentinel is used
    */
    ~FmiLogger() { checkCode = 0; }
    /// Set the function that receives log messages in place of the default output.
    void setLoggerCallback(std::function<void(std::string_view, std::string_view)> logCallback)
    {
        loggerCallback = std::move(logCallback);
    }
    /// Forward a message to the logger callback, or to the default output if none is set.
    void logMessage(std::string_view logCategory, std::string_view message) const;
    /// Return true while the logger is valid and may be used by a callback.
    bool check() const { return checkCode == validationCode; }

  private:
    std::function<void(std::string_view logCategory, std::string_view)> loggerCallback;

  public:
    /// Value a valid logger holds in checkCode; the destructor resets checkCode to zero.
    static constexpr int validationCode{0x2566'1FA2};
    /// Set to validationCode on construction and cleared on destruction.
    int checkCode{0};
};

/**container class that do not require an fmi2Component*/
class FmiBaseFunctions {
  public:
    /// Query the binary's FMI types-platform identifier.
    std::function<fmi2GetTypesPlatformTYPE> fmi2GetTypesPlatform;
    /// Query the FMI version implemented by the binary.
    std::function<fmi2GetVersionTYPE> fmi2GetVersion;
    /// Create an FMU component for the requested FMI interface.
    std::function<fmi2InstantiateTYPE> fmi2Instantiate;
};

/**container class for functions that are common to all FMU's*/
class FmiCommonFunctions {
  public:
    /// Enable or disable debug logging for selected categories.
    std::function<fmi2SetDebugLoggingTYPE> fmi2SetDebugLogging;

    /* Creation and destruction of FMU instances and setting debug status */

    /// Release a component created by the instantiate callback.
    std::function<fmi2FreeInstanceTYPE> fmi2FreeInstance;

    /* Enter and exit initialization mode, terminate and reset */
    /// Configure the experiment interval and optional tolerance.
    std::function<fmi2SetupExperimentTYPE> fmi2SetupExperiment;
    /// Start initialization so the master can set initial conditions.
    std::function<fmi2EnterInitializationModeTYPE> fmi2EnterInitializationMode;
    /// Complete initialization and enter the interface's next operating mode.
    std::function<fmi2ExitInitializationModeTYPE> fmi2ExitInitializationMode;
    std::function<fmi2TerminateTYPE> fmi2Terminate;  //!< End execution of the component.
    std::function<fmi2ResetTYPE> fmi2Reset;  //!< Return the component to its instantiated state.

    /* Getting and setting variable values */
    std::function<fmi2GetRealTYPE> fmi2GetReal;  //!< Read real values by value reference.
    std::function<fmi2GetIntegerTYPE> fmi2GetInteger;  //!< Read integer values by value reference.
    std::function<fmi2GetBooleanTYPE> fmi2GetBoolean;  //!< Read Boolean values by value reference.
    std::function<fmi2GetStringTYPE> fmi2GetString;  //!< Read string values by value reference.

    std::function<fmi2SetRealTYPE> fmi2SetReal;  //!< Write real values by value reference.
    std::function<fmi2SetIntegerTYPE> fmi2SetInteger;  //!< Write integer values by value reference.
    std::function<fmi2SetBooleanTYPE> fmi2SetBoolean;  //!< Write Boolean values by value reference.
    std::function<fmi2SetStringTYPE> fmi2SetString;  //!< Write string values by value reference.

    /* Getting and setting the internal FMU state */
    /// Capture the internal state in an FMU state handle.
    std::function<fmi2GetFMUstateTYPE> fmi2GetFMUstate;
    /// Restore the component from an FMU state handle.
    std::function<fmi2SetFMUstateTYPE> fmi2SetFMUstate;
    /// Release a previously captured or deserialized state handle.
    std::function<fmi2FreeFMUstateTYPE> fmi2FreeFMUstate;
    /// Query the byte count needed to serialize a state handle.
    std::function<fmi2SerializedFMUstateSizeTYPE> fmi2SerializedFMUstateSize;
    /// Write an FMU state handle to a caller-provided byte buffer.
    std::function<fmi2SerializeFMUstateTYPE> fmi2SerializeFMUstate;
    /// Reconstruct an FMU state handle from a byte buffer.
    std::function<fmi2DeSerializeFMUstateTYPE> fmi2DeSerializeFMUstate;

    /* Getting partial derivatives */
    /// Evaluate sensitivities of unknown variables along a supplied input direction.
    std::function<fmi2GetDirectionalDerivativeTYPE> fmi2GetDirectionalDerivative;
    /// Whether the binary declares support for getting and setting its internal state.
    bool canGetAndSetState{false};
    /// Whether the binary declares support for serializing its internal state.
    bool canSerializeState{false};
    /// Whether the binary declares support for directional derivatives.
    bool providesDirectionalDerivative{false};
    /// Keep the callback table alive for every instance that uses it.
    std::shared_ptr<fmi2CallbackFunctions> callbacks;
    /// Keep the logger shared with the instances alive while they use it.
    std::shared_ptr<FmiLogger> logger;
    /// Keep the extraction directory alive while instances use files from it.
    std::shared_ptr<const std::filesystem::path> extraction;
    /// Keep the shared library loaded while the table is in use.
    std::shared_ptr<boost::dll::shared_library> lib;
};

/**container class for functions that are specific to model exchange*/
class FmiModelExchangeFunctions {
  public:
    /// Move the model from continuous-time integration to event handling.
    std::function<fmi2EnterEventModeTYPE> fmi2EnterEventMode;
    /// Perform a discrete-state update and report whether another iteration is needed.
    std::function<fmi2NewDiscreteStatesTYPE> fmi2NewDiscreteStates;
    /// Resume continuous-time integration after event handling.
    std::function<fmi2EnterContinuousTimeModeTYPE> fmi2EnterContinuousTimeMode;
    /// Notify the model of an accepted integrator step and check for event requests.
    std::function<fmi2CompletedIntegratorStepTYPE> fmi2CompletedIntegratorStep;

    /* Providing independent variables and re-initialization of caching */
    /// Set the time at which the model equations are evaluated.
    std::function<fmi2SetTimeTYPE> fmi2SetTime;
    /// Set the continuous state vector at the current evaluation time.
    std::function<fmi2SetContinuousStatesTYPE> fmi2SetContinuousStates;

    /* Evaluation of the model equations */
    /// Evaluate time derivatives at the current time, states, and inputs.
    std::function<fmi2GetDerivativesTYPE> fmi2GetDerivatives;
    /// Evaluate zero-crossing indicators used by the integrator.
    std::function<fmi2GetEventIndicatorsTYPE> fmi2GetEventIndicators;
    /// Read the current continuous state vector from the model.
    std::function<fmi2GetContinuousStatesTYPE> fmi2GetContinuousStates;
    /// Read the nominal scales for the continuous states.
    std::function<fmi2GetNominalsOfContinuousStatesTYPE> fmi2GetNominalsOfContinuousStates;

    /// Keep the shared library loaded while the table is in use.
    std::shared_ptr<boost::dll::shared_library> lib;
};

/**container class for functions that are specific to coSimuluation*/
class FmiCoSimFunctions {
  public:
    /// Supply derivatives for interpolation of the real input signals.
    std::function<fmi2SetRealInputDerivativesTYPE> fmi2SetRealInputDerivatives;
    /// Read derivatives of real output signals at the communication point.
    std::function<fmi2GetRealOutputDerivativesTYPE> fmi2GetRealOutputDerivatives;

    std::function<fmi2DoStepTYPE> fmi2DoStep;  //!< Advance the FMU over one communication interval.
    /// Cancel an asynchronous communication step that is still pending.
    std::function<fmi2CancelStepTYPE> fmi2CancelStep;

    /* Inquire slave status */
    /// Query a status whose value is an FMI status code.
    std::function<fmi2GetStatusTYPE> fmi2GetStatus;
    /// Query a real-valued status such as the last successful time.
    std::function<fmi2GetRealStatusTYPE> fmi2GetRealStatus;
    /// Query an integer-valued status.
    std::function<fmi2GetIntegerStatusTYPE> fmi2GetIntegerStatus;
    /// Query a Boolean status such as termination.
    std::function<fmi2GetBooleanStatusTYPE> fmi2GetBooleanStatus;
    std::function<fmi2GetStringStatusTYPE> fmi2GetStringStatus;  //!< Query a string-valued status.

    /// Keep the shared library loaded while the table is in use.
    std::shared_ptr<boost::dll::shared_library> lib;
};

// forward declarations NOTE:: may move around later
class Fmi2ModelExchangeObject;
class Fmi2CoSimObject;

/** @brief class for loading an fmu file information
 *@details class extracts an FMU if needed then searches for the xml file and loads the information
 */
class FmiLibrary {
  public:
    FmiLibrary();
    ~FmiLibrary();
    /** construct an fmilibrary object from the fmu path
    @param[in] fmupath the path to the fmu
    */
    explicit FmiLibrary(const std::string& fmupath);
    /** construct an fmilibrary object from the fmu path
    @param[in] fmupath the path to the fmu
    @param[in] extractPath the parent folder in which a unique extraction directory is created
    */
    FmiLibrary(const std::string& fmupath, const std::string& extractPath);
    /** check if the xml file for the fmu has been loaded
    @return true if loaded false if not*/
    bool isXmlLoaded() const { return xmlLoaded; }
    /** check if the shared object file for the fmu has been loaded
    @return true if loaded false if not*/
    bool isSoLoaded(FmuType type = FmuType::UNKNOWN) const;
    /** load the FMU from the fmu path
    @param[in] fmupath the fmu
    @return true if the FMU description was loaded
    */
    bool loadFmu(const std::string& fmupath);
    /** load the FMU from the fmu path
    @param[in] fmupath the fmu
    @param[in] extractPath the parent folder in which a unique extraction directory is created
    @return true if the FMU description was loaded
    */
    bool loadFmu(const std::string& fmupath, const std::string& extractPath);
    /// Return the shared metadata parsed from the model description.
    std::shared_ptr<FmiInfo> getInfo() const { return information; }
    /// Clear the loaded-interface flags and release this loader's direct library handle.
    void close();
    /// Return the model name stored by the loader.
    const std::string& getName() const { return modelName; }
    /// Return the number of created instances or metadata entries for the requested category.
    /// @param countType Use @c meobjects, @c cosimobjects, or a category accepted by
    /// FmiInfo::getCounts.
    /// @return The count, or -1 when the category is unknown.
    int getCounts(const std::string& countType) const;
    /// Load the binary and resolve its FMI entry points if no interface is already loaded.
    /// @param type Interface to request. The default lets the loader choose from the supported
    /// interfaces.
    void loadSharedLibrary(FmuType type = FmuType::UNKNOWN);

    /// Check whether the model description advertises the requested capability.
    bool checkFlag(FmuCapabilityFlags flag) const;
    /// Check whether the model description advertises the requested capability for an interface.
    bool checkFlag(FmuCapabilityFlags flag, FmuType interfaceType) const;

    /// Create a named Model Exchange instance, loading the binary if needed.
    /// @param name Instance name passed to the FMU.
    /// @return The instance, or an empty pointer if the Model Exchange library is unavailable.
    std::unique_ptr<Fmi2ModelExchangeObject> createModelExchangeInstance(const std::string& name);
    /// Create a named Co-Simulation instance, loading the binary if needed.
    /// @param name Instance name passed to the FMU.
    /// @return The instance, or an empty pointer if the Co-Simulation library is unavailable.
    std::unique_ptr<Fmi2CoSimObject> createCoSimulationInstance(const std::string& name);
    /// Return the binary's FMI types-platform identifier, or an empty string before loading.
    std::string getTypes() const;
    /// Return the FMI version reported by the binary, or an empty string before loading.
    std::string getVersion() const;
    /// Remove owned extraction files after the loader and the last instance release them.
    void deleteFMUdirectory(bool deleteDir = true);
    /// Return whether the extraction directory is removed when it is released.
    bool getDeleteFMUDirectory() const { return deleteDirectory; }
    /// Return the code describing the most recent loading error, or zero.
    int getErrorCode() const { return errorCode; }
    /// Return the directory that contains the extracted FMU or the directory given to the loader.
    const std::filesystem::path& getExtractionDirectory() const { return extractDirectory; }
    /// Return a shared handle to the extraction directory that keeps its owner alive.
    std::shared_ptr<const std::filesystem::path> shareExtractionDirectory() const;

    /// Sentinel value for an unknown count.
    static constexpr int invalidCount{-1};
    /// Forward a message to the loader's logger.
    void logMessage(std::string_view message) const;
    /// Return the logger shared with the instances created by this loader.
    std::shared_ptr<FmiLogger> getLogger() const { return logger; }

  private:  // private functions
    bool loadInformation();

    std::filesystem::path findSoPath(FmuType type = FmuType::UNKNOWN);
    void loadBaseFunctions();
    void loadCommonFunctions(FmuType type);
    void loadModelExchangeFunctions();
    void loadCoSimFunctions(FmuType type);

    void makeCallbackFunctions();

  private:  // private Variables
    struct Extraction;
    std::filesystem::path extractDirectory;  //!< the path to the extracted directory
    std::shared_ptr<Extraction> extraction;  //!< the owner of an archive extraction, if any
    std::filesystem::path resourceDir;  //!< the path to the resource Directory

    bool xmlLoaded = false;  //!< flag indicating that the FMU information has been loaded
    bool soMeLoaded =
        false;  //!< flag indicating that the Shared Library has been loaded for modelExchange
    bool soCoSimLoaded =
        false;  //!< flag indicating that the shared library has been loaded for CoSimulation;
    std::string modelName;  //!< the name of the model
    int mecount = 0;  //!< counter for the number of created model exchange objects
    int cosimcount = 0;  //!< counter for the number of created co-simulation objects
    std::shared_ptr<FmiInfo>
        information;  //!< an object containing information derived from the FMU XML file
    int errorCode{0};  //!< code indicating error source
    bool deleteDirectory{
        false};  //!< indicator that on close the extraction directory should be deleted

    std::shared_ptr<boost::dll::shared_library> lib;
    std::shared_ptr<fmi2CallbackFunctions> callbacks;
    FmiBaseFunctions baseFunctions;
    std::shared_ptr<FmiCommonFunctions> commonFunctions;
    std::shared_ptr<FmiModelExchangeFunctions> ModelExchangeFunctions;
    std::shared_ptr<FmiCoSimFunctions> CoSimFunctions;
    std::shared_ptr<FmiLogger> logger;
};

/** logging function to capture log messages
@details converts to a string then calls a component specific logging function
@param[in] compEnv the environment of the logger
@param[in] instanceName the name of the object
@param[in] status the status of the message
@param[in] category the category of the message
@param[in] message the string to add to the log
*/
void loggerFunc(fmi2ComponentEnvironment compEnv,
                fmi2String instanceName,
                fmi2Status status,
                fmi2String category,
                fmi2String message,
                ...) noexcept;
