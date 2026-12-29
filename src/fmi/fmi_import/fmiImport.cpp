/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "fmiImport.h"

#include "fmiObjects.h"
#include "gmlc/utilities/stringOps.h"
#include "utilities/zipUtilities.h"
#include <algorithm>
#include <array>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

#include <boost/dll/shared_library.hpp>

using std::filesystem::create_directories;
using std::filesystem::exists;
using std::filesystem::path;

namespace {
bool validModelIdentifier(std::string_view identifier)
{
    const auto letter = [](char character) {
        return (character >= 'a' && character <= 'z') || (character >= 'A' && character <= 'Z') ||
            character == '_';
    };
    return !identifier.empty() && letter(identifier.front()) &&
        std::all_of(identifier.begin() + 1, identifier.end(), [&](char character) {
            return letter(character) || (character >= '0' && character <= '9');
        });
}

/// Load a symbol the FMI standard requires, failing with the symbol name when it is missing.
template<class Function>
std::function<Function> requiredFunction(const std::shared_ptr<boost::dll::shared_library>& lib,
                                         const char* name)
{
    if (!lib->has(name)) {
        throw std::runtime_error(std::string("Missing required FMI 2 symbol ") + name);
    }
    return lib->get<Function>(name);
}

/// Load a symbol that is optional for this interface. The result is empty if it is absent.
template<class Function>
std::function<Function> optionalFunction(const std::shared_ptr<boost::dll::shared_library>& lib,
                                         const char* name)
{
    if (lib->has(name)) {
        return lib->get<Function>(name);
    }
    return {};
}

/// Convert a directory to a file URL with percent-encoding for characters outside the URL set.
std::string resourceUrl(const path& directory)
{
    if (directory.empty()) {
        return {};
    }
    const auto genericPath = directory.generic_u8string();
#ifdef _WIN32
    std::string url{"file:///"};
#else
    std::string url{"file://"};
#endif
    constexpr char hex[] = "0123456789ABCDEF";
    for (const auto unit : genericPath) {
        const auto byteValue = static_cast<unsigned int>(static_cast<unsigned char>(unit));
        if ((byteValue >= 'a' && byteValue <= 'z') || (byteValue >= 'A' && byteValue <= 'Z') ||
            (byteValue >= '0' && byteValue <= '9') || byteValue == '/' || byteValue == ':' ||
            byteValue == '-' || byteValue == '_' || byteValue == '.' || byteValue == '~') {
            url.push_back(static_cast<char>(byteValue));
        } else {
            url.push_back('%');
            url.push_back(hex[byteValue >> 4U]);
            url.push_back(hex[byteValue & 15U]);
        }
    }
    return url;
}
}  // namespace

/// Owns an archive extraction directory. The directory is removed on release only when requested.
struct FmiLibrary::Extraction {
    std::filesystem::path mDirectory;  //!< the extraction directory created for the archive
    bool mRemoveOnRelease{false};  //!< whether the directory is removed when this owner is released

    ~Extraction()
    {
        if (mRemoveOnRelease) {
            std::error_code error;
            std::filesystem::remove_all(mDirectory, error);
            if (error) {
                static_cast<void>(
                    std::fputs("Unable to clean up FMU extraction directory\n", stderr));
            }
        }
    }
};

FmiLibrary::FmiLibrary(): logger(std::make_shared<FmiLogger>())
{
    information = std::make_shared<FmiInfo>();
}

FmiLibrary::FmiLibrary(const std::string& fmupath): FmiLibrary()
{
    loadFmu(fmupath);
}

FmiLibrary::FmiLibrary(const std::string& fmupath, const std::string& extractPath): FmiLibrary()
{
    loadFmu(fmupath, extractPath);
}

FmiLibrary::~FmiLibrary() = default;

void FmiLibrary::deleteFMUdirectory(bool deleteDir)
{
    deleteDirectory = deleteDir;
    if (extraction) {
        extraction->mRemoveOnRelease = deleteDir;
    }
}

std::shared_ptr<const std::filesystem::path> FmiLibrary::shareExtractionDirectory() const
{
    if (extraction) {
        return {extraction, &extraction->mDirectory};
    }
    return std::make_shared<const std::filesystem::path>(extractDirectory);
}

void FmiLibrary::close()
{
    soMeLoaded = false;
    soCoSimLoaded = false;
    ModelExchangeFunctions.reset();
    CoSimFunctions.reset();
    commonFunctions.reset();
    baseFunctions = FmiBaseFunctions{};
    lib = nullptr;
}

bool FmiLibrary::checkFlag(FmuCapabilityFlags flag) const
{
    return information->checkFlag(flag);
}

bool FmiLibrary::checkFlag(FmuCapabilityFlags flag, FmuType interfaceType) const
{
    return information->checkFlag(flag, interfaceType);
}

bool FmiLibrary::isSoLoaded(FmuType type) const
{
    switch (type) {
        case FmuType::MODEL_EXCHANGE:
            return soMeLoaded;
        case FmuType::COSIMULATION:
            return soCoSimLoaded;
        default:
            return (soMeLoaded || soCoSimLoaded);
    }
}

bool FmiLibrary::loadFmu(const std::string& fmupath)
{
    return loadFmu(fmupath, {});
}

bool FmiLibrary::loadFmu(const std::string& fmupath, const std::string& extractPath)
{
    close();
    extraction.reset();
    extractDirectory.clear();
    resourceDir.clear();
    xmlLoaded = false;
    information = std::make_shared<FmiInfo>();
    errorCode = 0;
    std::error_code error;
    const auto source = std::filesystem::absolute(path(fmupath), error);
    if (!error && std::filesystem::is_directory(source, error)) {
        extractDirectory = source;
        return loadInformation();
    }
    if (error || !std::filesystem::is_regular_file(source, error)) {
        errorCode = FmiInfo::invalidDescription;
        logMessage("FMU archive does not exist: " + fmupath);
        return false;
    }

    const auto reserve = [&](const path& root) -> path {
        for (int suffix = 0; suffix < 1000; ++suffix) {
            auto leaf = source.stem();
            if (suffix != 0) {
                leaf += "." + std::to_string(suffix);
            }
            const auto candidate = root / leaf;
            error.clear();
            if (std::filesystem::create_directory(candidate, error)) {
                return candidate;
            }
            if (error && error != std::errc::file_exists) {
                break;
            }
        }
        return {};
    };
    // Never adopt an existing directory for an archive. It may belong to a
    // different model, an older revision of this archive, or a live instance.
    auto owned = std::make_shared<Extraction>();
    if (extractPath.empty()) {
        owned->mDirectory = reserve(source.parent_path());
        if (owned->mDirectory.empty()) {
            const auto temporary = std::filesystem::temp_directory_path(error);
            if (!error) {
                owned->mDirectory = reserve(temporary);
            }
        }
    } else {
        const auto root = std::filesystem::absolute(path(extractPath), error);
        if (!error) {
            create_directories(root, error);
        }
        if (!error) {
            owned->mDirectory = reserve(root);
        }
    }
    if (owned->mDirectory.empty()) {
        errorCode = FmiInfo::invalidDescription;
        logMessage("Unable to create extraction directory for " + fmupath);
        return false;
    }

    owned->mRemoveOnRelease = true;
    errorCode = utilities::unzip(source.string(), owned->mDirectory.string());
    if (errorCode != 0) {
        return false;
    }
    owned->mRemoveOnRelease = deleteDirectory;
    extractDirectory = owned->mDirectory;
    extraction = std::move(owned);
    return loadInformation();
}

int FmiLibrary::getCounts(const std::string& countType) const
{
    int cnt{-1};
    if (countType == "meobjects") {
        cnt = mecount;
    } else if (countType == "cosimobjects") {
        cnt = cosimcount;
    } else {
        cnt = information->getCounts(countType);
    }

    if (cnt == -1) {
        return -1;
    }
    return cnt;
}

bool FmiLibrary::loadInformation()
{
    const auto xmlfile = extractDirectory / "modelDescription.xml";
    const int res = information->loadFile(xmlfile.string());
    if (res != 0) {
        errorCode = res;
        if (res == FmiInfo::unsupportedVersion) {
            const auto& version = information->getString("fmiVersion");
            logMessage(std::format(
                "Unsupported FMI version '{}': only FMI 2.0 execution is currently supported",
                version));
        } else if (res == FmiInfo::invalidVersion) {
            logMessage("Invalid model description: missing FMI version");
        }
        return false;
    }
    xmlLoaded = true;

    // load the resources directory location if it exists
    if (exists(extractDirectory / "resources")) {
        resourceDir = extractDirectory / "resources";
        if (resourceDir.is_relative()) {
            resourceDir = std::filesystem::absolute(resourceDir);
        }
    } else {
        resourceDir = "";
    }
    return true;
}

std::string FmiLibrary::getTypes() const
{
    if (isSoLoaded()) {
        return {baseFunctions.fmi2GetTypesPlatform()};
    }
    return "";
}

std::string FmiLibrary::getVersion() const
{
    if (isSoLoaded()) {
        return {baseFunctions.fmi2GetVersion()};
    }
    return "";
}

std::unique_ptr<Fmi2ModelExchangeObject>
    FmiLibrary::createModelExchangeInstance(const std::string& name)
{
    if (!isSoLoaded(FmuType::MODEL_EXCHANGE)) {
        loadSharedLibrary(FmuType::MODEL_EXCHANGE);
    }
    if (soMeLoaded) {
        if (!callbacks) {
            makeCallbackFunctions();
        }
        const auto location = resourceUrl(resourceDir);
        auto* comp = baseFunctions.fmi2Instantiate(name.c_str(),
                                                   fmi2ModelExchange,
                                                   information->getString("guid").c_str(),
                                                   location.empty() ? nullptr : location.c_str(),
                                                   callbacks.get(),
                                                   fmi2False,
                                                   fmi2False);
        if (comp == nullptr) {
            return nullptr;
        }
        auto meobj = std::make_unique<Fmi2ModelExchangeObject>(comp,
                                                               information,
                                                               commonFunctions,
                                                               ModelExchangeFunctions);
        ++mecount;
        return meobj;
    }

    return nullptr;
}

std::unique_ptr<Fmi2CoSimObject> FmiLibrary::createCoSimulationInstance(const std::string& name)
{
    if (!isSoLoaded(FmuType::COSIMULATION)) {
        loadSharedLibrary(FmuType::COSIMULATION);
    }
    if (soCoSimLoaded) {
        if (!callbacks) {
            makeCallbackFunctions();
        }
        const auto location = resourceUrl(resourceDir);
        auto* comp = baseFunctions.fmi2Instantiate(name.c_str(),
                                                   fmi2CoSimulation,
                                                   information->getString("guid").c_str(),
                                                   location.empty() ? nullptr : location.c_str(),
                                                   callbacks.get(),
                                                   fmi2False,
                                                   fmi2False);
        if (comp == nullptr) {
            return nullptr;
        }
        auto csobj =
            std::make_unique<Fmi2CoSimObject>(comp, information, commonFunctions, CoSimFunctions);
        ++cosimcount;
        return csobj;
    }
    return nullptr;
}

void FmiLibrary::loadSharedLibrary(FmuType type)
{
    if (!xmlLoaded) {
        return;
    }
    if (isSoLoaded(type)) {
        return;
    }
    close();
    if (type == FmuType::UNKNOWN) {
        type = checkFlag(MODEL_EXCHANGE_CAPABLE) ? FmuType::MODEL_EXCHANGE : FmuType::COSIMULATION;
    }
    auto sopath = findSoPath(type);
    bool loaded = false;
    if (!sopath.empty()) {
        lib = std::make_shared<boost::dll::shared_library>(sopath);
        if (lib->is_loaded()) {
            loaded = true;
        }
    } else {
        logMessage("unable to locate shared file for the requested FMI 2 interface");
    }
    if (loaded) {
        loadBaseFunctions();
        const auto* version = baseFunctions.fmi2GetVersion();
        if (version == nullptr || std::string_view(version) != "2.0") {
            close();
            throw std::runtime_error("FMI 2 binary reports an incompatible version");
        }
        loadCommonFunctions(type);
        commonFunctions->extraction = shareExtractionDirectory();
        // Only load one or the other
        if (checkFlag(MODEL_EXCHANGE_CAPABLE) && type == FmuType::MODEL_EXCHANGE) {
            loadModelExchangeFunctions();
            soMeLoaded = true;
            soCoSimLoaded = false;
        } else if (checkFlag(CO_SIMULATION_CAPABLE) && type == FmuType::COSIMULATION) {
            loadCoSimFunctions(type);
            soCoSimLoaded = true;
            soMeLoaded = false;
        }
    }
}

path FmiLibrary::findSoPath(FmuType type)
{
    path sopath = extractDirectory / "binaries";
    path sopathDebug = sopath;
    std::string identifier;
    switch (type) {
        case FmuType::UNKNOWN:
        default:
            if (checkFlag(MODEL_EXCHANGE_CAPABLE))  // give priority to model Exchange
            {
                identifier = information->getString("meidentifier");
            } else if (checkFlag(CO_SIMULATION_CAPABLE)) {
                identifier = information->getString("cosimidentifier");
            } else {
                return path{};
            }
            break;
        case FmuType::COSIMULATION:
            if (checkFlag(CO_SIMULATION_CAPABLE)) {
                identifier = information->getString("cosimidentifier");
            } else {
                return path{};
            }
            break;
        case FmuType::MODEL_EXCHANGE:
            if (checkFlag(MODEL_EXCHANGE_CAPABLE)) {
                identifier = information->getString("meidentifier");
            } else {
                return path{};
            }
            break;
    }
    if (!validModelIdentifier(identifier)) {
        return {};
    }
    if constexpr (sizeof(void*) == 8) {
#ifdef _WIN32
        sopath /= "win64";
        sopathDebug = sopath / (identifier + "d.dll");
        sopath /= identifier + ".dll";
#else
#    ifdef __APPLE__
        sopath /= "darwin64";
        sopathDebug = sopath / (identifier + "d.dylib");
        sopath /= identifier + ".dylib";
#    else
        sopath /= "linux64";
        sopathDebug = sopath / (identifier + "d.so");
        sopath /= identifier + ".so";
#    endif
#endif

    } else {
#ifdef _WIN32
        sopath /= "win32";
        sopathDebug = sopath / (identifier + "d.dll");
        sopath /= identifier + ".dll";
#else
#    ifdef __APPLE__
        sopath /= "darwin32";
        sopathDebug = sopath / (identifier + "d.dylib");
        sopath /= identifier + ".dylib";
#    else
        sopath /= "linux32";
        sopathDebug = sopath / (identifier + "d.so");
        sopath /= identifier + ".so";
#    endif
#endif
    }

    if (exists(sopath)) {
        return sopath;
    }
    if (exists(sopathDebug)) {
        return sopathDebug;
    }

    return path{};
}

void FmiLibrary::loadBaseFunctions()
{
    baseFunctions.fmi2GetVersion = requiredFunction<fmi2GetVersionTYPE>(lib, "fmi2GetVersion");
    baseFunctions.fmi2GetTypesPlatform =
        requiredFunction<fmi2GetTypesPlatformTYPE>(lib, "fmi2GetTypesPlatform");
    baseFunctions.fmi2Instantiate = requiredFunction<fmi2InstantiateTYPE>(lib, "fmi2Instantiate");
}

void FmiLibrary::loadCommonFunctions(FmuType type)
{
    commonFunctions = std::make_shared<FmiCommonFunctions>();
    commonFunctions->lib = lib;
    commonFunctions->canGetAndSetState = checkFlag(CAN_GET_AND_SET_FMU_STATE, type);
    commonFunctions->canSerializeState = checkFlag(CAN_SERIALIZE_FMU_STATE, type);
    commonFunctions->providesDirectionalDerivative =
        checkFlag(PROVIDES_DIRECTIONAL_DERIVATIVE, type);

    commonFunctions->fmi2SetDebugLogging =
        requiredFunction<fmi2SetDebugLoggingTYPE>(lib, "fmi2SetDebugLogging");

    /* Creation and destruction of FMU instances and setting debug status */
    commonFunctions->fmi2FreeInstance =
        requiredFunction<fmi2FreeInstanceTYPE>(lib, "fmi2FreeInstance");

    /* Enter and exit initialization mode, terminate and reset */
    commonFunctions->fmi2SetupExperiment =
        requiredFunction<fmi2SetupExperimentTYPE>(lib, "fmi2SetupExperiment");
    commonFunctions->fmi2EnterInitializationMode =
        requiredFunction<fmi2EnterInitializationModeTYPE>(lib, "fmi2EnterInitializationMode");
    commonFunctions->fmi2ExitInitializationMode =
        requiredFunction<fmi2ExitInitializationModeTYPE>(lib, "fmi2ExitInitializationMode");
    commonFunctions->fmi2Terminate = requiredFunction<fmi2TerminateTYPE>(lib, "fmi2Terminate");
    commonFunctions->fmi2Reset = requiredFunction<fmi2ResetTYPE>(lib, "fmi2Reset");

    /* Getting and setting variable values */
    commonFunctions->fmi2GetReal = requiredFunction<fmi2GetRealTYPE>(lib, "fmi2GetReal");
    commonFunctions->fmi2GetInteger = requiredFunction<fmi2GetIntegerTYPE>(lib, "fmi2GetInteger");
    commonFunctions->fmi2GetBoolean = requiredFunction<fmi2GetBooleanTYPE>(lib, "fmi2GetBoolean");
    commonFunctions->fmi2GetString = requiredFunction<fmi2GetStringTYPE>(lib, "fmi2GetString");

    commonFunctions->fmi2SetReal = requiredFunction<fmi2SetRealTYPE>(lib, "fmi2SetReal");
    commonFunctions->fmi2SetInteger = requiredFunction<fmi2SetIntegerTYPE>(lib, "fmi2SetInteger");
    commonFunctions->fmi2SetBoolean = requiredFunction<fmi2SetBooleanTYPE>(lib, "fmi2SetBoolean");
    commonFunctions->fmi2SetString = requiredFunction<fmi2SetStringTYPE>(lib, "fmi2SetString");

    /* Getting and setting the internal FMU state */
    if (commonFunctions->canGetAndSetState) {
        commonFunctions->fmi2GetFMUstate =
            requiredFunction<fmi2GetFMUstateTYPE>(lib, "fmi2GetFMUstate");
        commonFunctions->fmi2SetFMUstate =
            requiredFunction<fmi2SetFMUstateTYPE>(lib, "fmi2SetFMUstate");
        commonFunctions->fmi2FreeFMUstate =
            requiredFunction<fmi2FreeFMUstateTYPE>(lib, "fmi2FreeFMUstate");
    }
    if (commonFunctions->canSerializeState) {
        if (!commonFunctions->canGetAndSetState) {
            throw std::runtime_error("FMI 2 state serialization requires state support");
        }
        commonFunctions->fmi2SerializedFMUstateSize =
            requiredFunction<fmi2SerializedFMUstateSizeTYPE>(lib, "fmi2SerializedFMUstateSize");
        commonFunctions->fmi2SerializeFMUstate =
            requiredFunction<fmi2SerializeFMUstateTYPE>(lib, "fmi2SerializeFMUstate");
        commonFunctions->fmi2DeSerializeFMUstate =
            requiredFunction<fmi2DeSerializeFMUstateTYPE>(lib, "fmi2DeSerializeFMUstate");
    }

    /* Getting partial derivatives */
    if (commonFunctions->providesDirectionalDerivative) {
        commonFunctions->fmi2GetDirectionalDerivative =
            requiredFunction<fmi2GetDirectionalDerivativeTYPE>(lib, "fmi2GetDirectionalDerivative");
    }
}

void FmiLibrary::loadModelExchangeFunctions()
{
    ModelExchangeFunctions = std::make_shared<FmiModelExchangeFunctions>();

    ModelExchangeFunctions->lib = lib;
    ModelExchangeFunctions->fmi2EnterEventMode =
        requiredFunction<fmi2EnterEventModeTYPE>(lib, "fmi2EnterEventMode");
    ModelExchangeFunctions->fmi2NewDiscreteStates =
        requiredFunction<fmi2NewDiscreteStatesTYPE>(lib, "fmi2NewDiscreteStates");
    ModelExchangeFunctions->fmi2EnterContinuousTimeMode =
        requiredFunction<fmi2EnterContinuousTimeModeTYPE>(lib, "fmi2EnterContinuousTimeMode");
    ModelExchangeFunctions->fmi2CompletedIntegratorStep =
        requiredFunction<fmi2CompletedIntegratorStepTYPE>(lib, "fmi2CompletedIntegratorStep");

    /* Providing independent variables and re-initialization of caching */
    ModelExchangeFunctions->fmi2SetTime = requiredFunction<fmi2SetTimeTYPE>(lib, "fmi2SetTime");
    ModelExchangeFunctions->fmi2SetContinuousStates =
        requiredFunction<fmi2SetContinuousStatesTYPE>(lib, "fmi2SetContinuousStates");

    /* Evaluation of the model equations */
    ModelExchangeFunctions->fmi2GetDerivatives =
        requiredFunction<fmi2GetDerivativesTYPE>(lib, "fmi2GetDerivatives");
    ModelExchangeFunctions->fmi2GetEventIndicators =
        requiredFunction<fmi2GetEventIndicatorsTYPE>(lib, "fmi2GetEventIndicators");
    ModelExchangeFunctions->fmi2GetContinuousStates =
        requiredFunction<fmi2GetContinuousStatesTYPE>(lib, "fmi2GetContinuousStates");
    ModelExchangeFunctions->fmi2GetNominalsOfContinuousStates =
        requiredFunction<fmi2GetNominalsOfContinuousStatesTYPE>(
            lib, "fmi2GetNominalsOfContinuousStates");
}

void FmiLibrary::loadCoSimFunctions(FmuType type)
{
    const bool asynchronous = checkFlag(CAN_RUN_ASYNCHRONOUSLY, type);
    CoSimFunctions = std::make_shared<FmiCoSimFunctions>();
    CoSimFunctions->lib = lib;
    if (checkFlag(CAN_INTERPOLATE_INPUTS, type)) {
        CoSimFunctions->fmi2SetRealInputDerivatives =
            requiredFunction<fmi2SetRealInputDerivativesTYPE>(lib, "fmi2SetRealInputDerivatives");
    }
    if (information->getMaxOutputDerivativeOrder() > 0) {
        CoSimFunctions->fmi2GetRealOutputDerivatives =
            requiredFunction<fmi2GetRealOutputDerivativesTYPE>(lib, "fmi2GetRealOutputDerivatives");
    }

    CoSimFunctions->fmi2DoStep = requiredFunction<fmi2DoStepTYPE>(lib, "fmi2DoStep");
    CoSimFunctions->fmi2CancelStep = asynchronous ?
        requiredFunction<fmi2CancelStepTYPE>(lib, "fmi2CancelStep") :
        optionalFunction<fmi2CancelStepTYPE>(lib, "fmi2CancelStep");

    /* Inquire slave status */
    CoSimFunctions->fmi2GetStatus = asynchronous ?
        requiredFunction<fmi2GetStatusTYPE>(lib, "fmi2GetStatus") :
        optionalFunction<fmi2GetStatusTYPE>(lib, "fmi2GetStatus");
    CoSimFunctions->fmi2GetRealStatus =
        optionalFunction<fmi2GetRealStatusTYPE>(lib, "fmi2GetRealStatus");
    CoSimFunctions->fmi2GetIntegerStatus =
        optionalFunction<fmi2GetIntegerStatusTYPE>(lib, "fmi2GetIntegerStatus");
    CoSimFunctions->fmi2GetBooleanStatus =
        optionalFunction<fmi2GetBooleanStatusTYPE>(lib, "fmi2GetBooleanStatus");
    CoSimFunctions->fmi2GetStringStatus =
        optionalFunction<fmi2GetStringStatusTYPE>(lib, "fmi2GetStringStatus");
}

void FmiLibrary::makeCallbackFunctions()
{
    // The FMI callback table has const members, so it is built in one aggregate initialization.
    callbacks = std::make_shared<fmi2CallbackFunctions>(
        fmi2CallbackFunctions{.logger = &loggerFunc,
                              .allocateMemory = &calloc,
                              .freeMemory = &free,
                              .stepFinished = nullptr,
                              .componentEnvironment = static_cast<void*>(logger.get())});
    commonFunctions->callbacks = callbacks;
    commonFunctions->logger = logger;
}

void FmiLogger::logMessage(std::string_view logCategory, std::string_view message) const
{
    if (loggerCallback) {
        loggerCallback(logCategory, message);
    } else {
        std::cout << message << '\n';
        std::cout.flush();
    }
}

void FmiLibrary::logMessage(std::string_view message) const
{
    if (logger && logger->check()) {
        logger->logMessage("", message);
    }
}

static constexpr std::size_t cStringBufferSize{1024};

// FMI 2 requires a printf-style variadic callback.
// NOLINTNEXTLINE(modernize-avoid-variadic-functions, cert-dcl50-cpp)
void loggerFunc(fmi2ComponentEnvironment compEnv,
                [[maybe_unused]] fmi2String instanceName,
                [[maybe_unused]] fmi2Status status,
                [[maybe_unused]] fmi2String category,
                fmi2String message,
                ...) noexcept
{
    std::array<char, cStringBufferSize> buffer{};
    va_list arglist;  // NOLINT(hicpp-vararg)
    va_start(arglist, message);
    const int written =
        message == nullptr ? 0 : std::vsnprintf(buffer.data(), buffer.size(), message, arglist);
    va_end(arglist);
    try {
        const std::string text = written < 0 ? "" : buffer.data();
        auto* logger = static_cast<FmiLogger*>(compEnv);
        const auto logMessage = std::format("{}({}):{}",
                                            instanceName == nullptr ? "" : instanceName,
                                            std::to_underlying(status),
                                            text);
        if (logger != nullptr && logger->check()) {
            logger->logMessage(category == nullptr ? "" : category, logMessage);
        } else {
            std::cout << logMessage << '\n';
            std::cout.flush();
        }
    }
    catch (...) {
        static_cast<void>(std::fputs("Failed to forward FMI 2 log message\n", stderr));
    }
}
