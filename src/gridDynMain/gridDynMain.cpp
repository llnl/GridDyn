/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// headers
#include "core/CoreExceptions.h"
#include "gridDynLoader/libraryLoader.h"
#include "griddyn/GridDynSimulation.h"
#include "griddyn/griddyn-config.h"
#include "runner/gridDynRunner.h"
#include <cstdint>
#include <format>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#ifdef GRIDDYN_ENABLE_HELICS_EXECUTABLE
#    include "helics/helicsRunner.h"
#endif

#ifdef ENABLE_FMI_EXPORT
#    include "fmi_export/fmuBuilder.h"
#endif

namespace {
enum class ExecMode : std::uint8_t {
    NORMAL = 0,
    MPICOUNT = 1,
    HELICS = 2,
    BUILDFMU = 3,
    BUILDGDZ = 5,
};
}

// main
int main(int argc, char* argv[])
{
    try {
        auto simulation = std::make_shared<griddyn::GridDynSimulation>();

        // Store the simulation pointer somewhere so that it can be accessed in other modules.
        griddyn::GridDynSimulation::setInstance(
            simulation.get());  // peer to GridDynSimulation::GetInstance ();

        // TODO(phlpt): Restore a configurable mechanism for loading extra models in gridDynMain.
        // executable. If always loading them when available isn't desired, alternate mechanism is
        // required (command line arg, config file?)
        griddyn::loadLibraries();

        auto executionMode = ExecMode::NORMAL;
        // check for different options
        for (int ii = 1; ii < argc; ++ii) {
            if (strcmp("--mpicount", argv[ii]) == 0) {
                executionMode = ExecMode::MPICOUNT;
                break;
            }
            if (strncmp("--buildgdz", argv[ii], 10) == 0) {
                executionMode = ExecMode::BUILDGDZ;
                break;
            }
#ifdef ENABLE_FMI_EXPORT
            if (strncmp("--buildfmu", argv[ii], 10) == 0) {
                executionMode = ExecMode::BUILDFMU;
                break;
            }
#endif
            if (std::string_view{argv[ii]} == "--helics" ||
                std::string_view{argv[ii]} == "--helics-config" ||
                std::string_view{argv[ii]} == "--no-helics-control" ||
                std::string_view{argv[ii]}.starts_with("--helics-config=")) {
                executionMode = ExecMode::HELICS;

                break;
            }
        }

        switch (executionMode) {
            case ExecMode::NORMAL:
            case ExecMode::HELICS: {
                std::unique_ptr<griddyn::GriddynRunner> runner;
                if (executionMode == ExecMode::HELICS) {
#ifdef GRIDDYN_ENABLE_HELICS_EXECUTABLE
                    runner = std::make_unique<griddyn::helicsLib::HelicsRunner>(simulation);
#else
                    throw griddyn::ExecutionFailure(
                        simulation.get(), "this GridDyn build has HELICS support disabled");
#endif
                } else {
                    runner = std::make_unique<griddyn::GriddynRunner>(simulation);
                }
                auto returnCode = runner->Initialize(argc, argv);
                if (returnCode > 0) {
                    return 0;
                }
                if (returnCode < 0) {
                    return -returnCode;
                }
                simulation = runner->getSim();
                if (executionMode == ExecMode::NORMAL &&
                    !simulation->getHelicsConfiguration().empty()) {
#ifdef GRIDDYN_ENABLE_HELICS_EXECUTABLE
                    runner = std::make_unique<griddyn::helicsLib::HelicsRunner>(simulation);
#else
                    throw griddyn::ExecutionFailure(
                        simulation.get(), "this GridDyn build has HELICS support disabled");
#endif
                }
                runner->simInitialize();
                runner->Run();
            } break;
            case ExecMode::MPICOUNT: {
                auto runner = std::make_unique<griddyn::GriddynRunner>(simulation);
                auto returnCode = runner->Initialize(argc, argv);
                if (returnCode > 0) {
                    return 0;
                }
                if (returnCode < 0) {
                    return -returnCode;
                }
                runner->getSim()->countMpiObjects(true);
            }
                return 0;
            case ExecMode::BUILDFMU:
#ifdef ENABLE_FMI_EXPORT
            {
                simulation->log(nullptr,
                                griddyn::PrintLevel::SUMMARY,
                                std::string("Building FMI through FMI builder"));
                auto builder = std::make_unique<fmi::fmuBuilder>(simulation);
                auto returnCode = builder->Initialize(argc, argv);
                if (returnCode != 0) {
                    return returnCode > 0 ? 0 : -returnCode;
                }
                builder->makeFmu();
            }
#endif
                return 0;
            case ExecMode::BUILDGDZ:
                simulation->log(nullptr,
                                griddyn::PrintLevel::ERROR,
                                std::string("GDZ builder not implemented yet"));
                return (-4);
            default:
                simulation->log(nullptr,
                                griddyn::PrintLevel::ERROR,
                                std::string("unknown execution mode"));
                return (-4);
                break;
        }

        auto processState = simulation->currentProcessState();
        if (processState >= griddyn::GridDynSimulation::GridState::DYNAMIC_COMPLETE) {
            auto stateSize = simulation->getInt("dynstatesize");
            auto jacobianSize = simulation->getInt("dynnonzeros");
            auto summaryMessage = std::format(
                "Simulation Final Dynamic Statesize ={} ({} V, {} angle, {} alg, {} differential), {} non zero elements in the the Jacobian\n",
                stateSize,
                simulation->getInt("vcount"),
                simulation->getInt("account"),
                simulation->getInt("algcount"),
                simulation->getInt("diffcount"),
                jacobianSize);
            simulation->log(nullptr, griddyn::PrintLevel::SUMMARY, summaryMessage);
        } else {
            auto stateSize = simulation->getInt("pflowstatesize");
            auto jacobianSize = simulation->getInt("pflownonzeros");
            auto summaryMessage = std::format(
                "Simulation Final Powerflow Statesize ={} ({} V, {} angle), {} non zero elements in the the Jacobian\n",
                stateSize,
                simulation->getInt("vcount"),
                simulation->getInt("account"),
                jacobianSize);
            simulation->log(nullptr, griddyn::PrintLevel::SUMMARY, summaryMessage);
        }

        return 0;
    }
    catch (const griddyn::CoreObjectException& error) {
        std::cerr << "GridDyn execution failed: " << error.diagnostic() << '\n';
        return -5;
    }
    catch (const std::exception& error) {
        std::cerr << "GridDyn execution failed: " << error.what() << '\n';
        return -5;
    }
}
