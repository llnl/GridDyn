/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "helicsRunner.h"

#include "CLI11/CLI11.hpp"
#include "core/CoreExceptions.h"
#include "griddyn/GridDynSimulation.h"
#include "griddyn/events/EventAdapters.h"
#include "helicsBindings.h"
#include "helicsSupport.h"
#include <algorithm>
#include <cmath>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

namespace griddyn::helicsLib {
struct HelicsQueryState {
    std::mutex mMutex;
    std::weak_ptr<GridDynSimulation> mModel;
};

namespace {
    using Json = nlohmann::json;

    std::string queryError(int code, std::string_view message)
    {
        return Json{{"error", {{"code", code}, {"message", message}}}}.dump(
            -1, ' ', false, Json::error_handler_t::replace);
    }

    std::string queryGridDyn(std::string_view query, HelicsQueryState& state)
    {
        constexpr std::string_view getPrefix = "griddyn/get ";
        if (!query.starts_with("griddyn/")) {
            return {};  // Let HELICS and the Connector answer their own queries.
        }
        if (query == "griddyn/queries") {
            return Json::array({"griddyn/queries", "griddyn/time", "griddyn/get <selector>"})
                .dump();
        }
        if (query != "griddyn/time" && !query.starts_with(getPrefix)) {
            return queryError(400, "expected griddyn/time or griddyn/get <selector>");
        }
        // The HELICS query thread must stay available while GridDyn advances or handles events.
        const std::unique_lock lock(state.mMutex, std::try_to_lock);
        const auto simulation = lock.owns_lock() ? state.mModel.lock() : nullptr;
        if (!simulation) {
            return queryError(503,
                              "GridDyn model is unavailable for a query. Retry at a time grant.");
        }

        try {
            Json response{{"time", static_cast<double>(simulation->getSimulationTime())}};
            if (query.starts_with(getPrefix)) {
                const auto value = simulation->getActionValue(query.substr(getPrefix.size()));
                if (const auto* number = std::get_if<double>(&value);
                    number != nullptr && !std::isfinite(*number)) {
                    return queryError(422, "GridDyn field value is not finite");
                }
                std::visit([&response](const auto& field) { response["value"] = field; }, value);
            }
            return response.dump(-1, ' ', false, Json::error_handler_t::replace);
        }
        catch (const ActionError& error) {
            return queryError(error.kind() == ActionError::Kind::TARGET ? 404 : 400, error.what());
        }
        catch (const std::exception& error) {
            return queryError(500, error.what());
        }
    }
}  // namespace

HelicsRunner::HelicsRunner(): HelicsRunner(std::make_shared<GridDynSimulation>()) {}

HelicsRunner::HelicsRunner(std::shared_ptr<GridDynSimulation> sim): GriddynRunner(std::move(sim)) {}

HelicsRunner::~HelicsRunner() = default;

void HelicsRunner::setHelicsConfig(const std::string& configFile)
{
    if (fed_) {
        throw ExecutionFailure(m_gds.get(), "HELICS is already initialized");
    }
    configFile_ = configFile.empty() ?
        std::string{} :
        std::filesystem::absolute(configFile).lexically_normal().string();
}

void HelicsRunner::setHelicsControlEnabled(bool enabled)
{
    if (fed_) {
        throw ExecutionFailure(m_gds.get(), "HELICS is already initialized");
    }
    helicsControlDisabled_ = !enabled;
}

std::shared_ptr<CLI::App> HelicsRunner::generateBaseCommandLineParser(ReaderInfo& readerInformation)
{
    auto parser = GriddynRunner::generateBaseCommandLineParser(readerInformation);
    parser->add_flag("--helics", "run GridDyn as a HELICS federate");
    parser->add_flag("--no-helics-control",
                     helicsControlDisabled_,
                     "disable GridDyn queries and action commands over HELICS");
    parser
        ->add_option_function<std::string>(
            "--helics-config",
            [this](const std::string& file) { setHelicsConfig(file); },
            "HELICS federate configuration file (JSON or TOML)")
        ->check(CLI::ExistingFile);
    return parser;
}

void HelicsRunner::simInitialize()
{
    if (fed_) {
        throw ExecutionFailure(m_gds.get(), "HELICS is already initialized");
    }
    const auto& configuration = configFile_.empty() ? m_gds->getHelicsConfiguration() : configFile_;
    if (configuration.empty()) {
        throw ExecutionFailure(m_gds.get(),
                               "HELICS requires --helics-config or a model HELICS section");
    }
    m_gds->log(nullptr, PrintLevel::SUMMARY, "Executing through HELICS runner");
    if (!configuration.starts_with('{') && !std::filesystem::is_regular_file(configuration)) {
        throw ExecutionFailure(m_gds.get(),
                               "HELICS configuration file not found: " + configuration);
    }
    const auto info = helics::loadFederateInfo(configuration);
    if (info.configString.empty()) {
        throw ExecutionFailure(m_gds.get(), "expected a HELICS JSON or TOML configuration");
    }
    auto federate = std::make_shared<helics::CombinationFederate>(std::string_view{}, info);
    auto bindings = std::make_shared<HelicsBindings>();
    auto queryState = std::make_shared<HelicsQueryState>();
    try {
        if (!helicsControlDisabled_) {
            federate->setQueryCallback(
                [queryState](std::string_view query) { return queryGridDyn(query, *queryState); });
        }
        federate->enterInitializingMode();
        // HELICS registers Connector-selected potential interfaces during this transition.
        bindings->bind(*federate, *m_gds);
        GriddynRunner::simInitialize();
        if (m_gds->getErrorCode() != 0) {
            throw ExecutionFailure(m_gds.get(), "GridDyn initialization failed");
        }
        bindings->validateCommunicators();
        bindings->publishValues();
        federate->enterExecutingMode();
        {
            const std::scoped_lock lock(queryState->mMutex);
            bindings->applyUpdates(m_gds->getStartTime());
            bindings->sendMessages();
            queryState->mModel = m_gds;
        }
    }
    catch (const std::exception& error) {
        federate->localError(FUNCTION_EXECUTION_FAILURE, error.what());
        federate->disconnect();
        throw;
    }
    fed_ = std::move(federate);
    bindings_ = std::move(bindings);
    queryState_ = std::move(queryState);
}

CoreTime HelicsRunner::Run()
{
    const auto reachedTime = Step(m_gds->getStopTime());
    Finalize();
    return reachedTime;
}

void HelicsRunner::receiveCommands()
{
    constexpr std::string_view actionPrefix = "griddyn ";
    const auto pendingBefore = m_gds->pendingActionCount();
    for (auto command = fed_->getCommand(); !command.first.empty(); command = fed_->getCommand()) {
        if (!helicsControlDisabled_) {
            std::string_view actions = command.first;
            if (actions.starts_with(actionPrefix)) {
                actions.remove_prefix(actionPrefix.size());
            }
            m_gds->addActions(actions, "HELICS federate '" + command.second + "'");
        }
    }
    helicsActionsPending_ = helicsActionsPending_ || m_gds->pendingActionCount() > pendingBefore;
}

void HelicsRunner::runGrantedStep(CoreTime time)
{
    const int status = m_gds->run(time);
    if (status != FUNCTION_EXECUTION_SUCCESS) {
        const auto& error = m_gds->getLastActionError();
        throw std::runtime_error(
            error.empty() ? "GridDyn failed to run with status " + std::to_string(status) : error);
    }
}

CoreTime HelicsRunner::Step(CoreTime time)
{
    if (!bindings_) {
        throw ExecutionFailure(m_gds.get(), "HELICS is not initialized");
    }
    const CoreTime origin = m_gds->getStartTime();
    const auto period = helicsToGdTime(fed_->getTimeProperty(HELICS_PROPERTY_TIME_PERIOD));
    const auto periodNs = period.toCount(time_units::ns);
    const auto offsetNs = periodNs > 0 ?
        helicsToGdTime(fed_->getTimeProperty(HELICS_PROPERTY_TIME_OFFSET)).toCount(time_units::ns) :
        0;

    try {
        while (m_gds->getSimulationTime() < time) {
            const auto modelTime = m_gds->getSimulationTime();
            auto granted = fed_->getCurrentTime();
            if (granted >= helics::cMaxTime) {
                break;
            }
            if (origin + helicsToGdTime(granted) <= modelTime) {
                auto nextTime = std::min(m_gds->getEventTime(), time);
                if (periodNs > 0) {
                    const auto elapsed = helicsToGdTime(granted);
                    const auto elapsedNs = elapsed.toCount(time_units::ns);
                    const auto untilNextPeriod = elapsedNs < offsetNs ?
                        offsetNs - elapsedNs :
                        periodNs - ((elapsedNs - offsetNs) % periodNs);
                    nextTime = origin + elapsed + CoreTime{untilNextPeriod, time_units::ns};
                }
                granted = fed_->requestTime(gdToHelicsTime(nextTime - origin));
            }
            if (granted >= helics::cMaxTime) {
                break;
            }
            const auto grantedTime = origin + helicsToGdTime(granted);
            const std::scoped_lock lock(queryState_->mMutex);
            receiveCommands();
            if (grantedTime <= modelTime) {
                bindings_->applyUpdates(modelTime);
                continue;
            }
            // A HELICS period can round a grid step request up to the next exchange time.
            const auto stepEnd = std::min(grantedTime, time);
            if (stepEnd == grantedTime && bindings_->hasInputs()) {
                auto update = [weak = std::weak_ptr{bindings_}, grantedTime]() {
                    const auto bindings = weak.lock();
                    return bindings ? bindings->applyUpdates(grantedTime) : ChangeCode::NO_CHANGE;
                };
                m_gds->add(std::make_shared<FunctionEventAdapter>(std::move(update), grantedTime));
            }
            runGrantedStep(stepEnd);
            if (helicsActionsPending_ && m_gds->pendingActionCount() == 0) {
                helicsActionsPending_ = false;
                // An action list of assignments or queries can finish without advancing the clock.
                const auto actionTime = m_gds->getSimulationTime();
                if (actionTime >= modelTime && actionTime < stepEnd) {
                    runGrantedStep(stepEnd);
                }
            }
            if (m_gds->getSimulationTime() >= grantedTime) {
                bindings_->publishValues();
                bindings_->sendMessages();
            }
            if (m_gds->getSimulationTime() <= modelTime) {
                break;
            }
        }
    }
    catch (const std::exception& error) {
        const int errorCode = m_gds->getErrorCode();
        fed_->localError(errorCode == 0 ? FUNCTION_EXECUTION_FAILURE : errorCode, error.what());
        throw;
    }
    return m_gds->getSimulationTime();
}

void HelicsRunner::Finalize()
{
    bindings_.reset();
    if (fed_) {
        {
            const std::scoped_lock lock(queryState_->mMutex);
            queryState_->mModel.reset();
        }
        fed_->finalize();
    }
}
}  // namespace griddyn::helicsLib
