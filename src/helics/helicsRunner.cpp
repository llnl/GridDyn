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
#include <exception>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace griddyn::helicsLib {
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

std::shared_ptr<CLI::App> HelicsRunner::generateBaseCommandLineParser(ReaderInfo& readerInformation)
{
    auto parser = GriddynRunner::generateBaseCommandLineParser(readerInformation);
    parser->add_flag("--helics", "run GridDyn as a HELICS federate");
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
    try {
        bindings->bind(*federate, *m_gds);
        federate->enterInitializingMode();
        GriddynRunner::simInitialize();
        if (m_gds->getErrorCode() != 0) {
            throw ExecutionFailure(m_gds.get(), "GridDyn initialization failed");
        }
        bindings->validateCommunicators();
        bindings->publishValues();
        federate->enterExecutingMode();
        bindings->applyUpdates(m_gds->getStartTime());
        bindings->sendMessages();
    }
    catch (const std::exception& error) {
        federate->localError(FUNCTION_EXECUTION_FAILURE, error.what());
        federate->disconnect();
        throw;
    }
    fed_ = std::move(federate);
    bindings_ = std::move(bindings);
}

CoreTime HelicsRunner::Run()
{
    const auto reachedTime = Step(m_gds->getStopTime());
    Finalize();
    return reachedTime;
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
            const int status = m_gds->run(stepEnd);
            if (status != FUNCTION_EXECUTION_SUCCESS) {
                const auto& error = m_gds->getLastActionError();
                throw std::runtime_error(error.empty() ? "GridDyn failed to run with status " +
                                                 std::to_string(status) :
                                                         error);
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
        fed_->finalize();
    }
}
}  // namespace griddyn::helicsLib
