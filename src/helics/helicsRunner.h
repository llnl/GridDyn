/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../runner/gridDynRunner.h"
#include <memory>
#include <string>

namespace helics {
class Federate;
}

namespace griddyn {
class ReaderInfo;
namespace helicsLib {
    class HelicsBindings;
    struct HelicsQueryState;

    /** HelicsRunner is the execution object for executing in coordination with the Helics
co-simulation environment it inherits from gridDynRunner and adds some extra features necessary for
executing with helics
*/
    class HelicsRunner: public GriddynRunner {
      private:
        std::shared_ptr<helics::Federate> fed_;
        std::shared_ptr<HelicsBindings> bindings_;
        std::shared_ptr<HelicsQueryState> queryState_;
        std::string configFile_;
        bool helicsControlDisabled_ = false;
        bool helicsActionsPending_ = false;

        void receiveCommands();
        void runGrantedStep(CoreTime time);

      protected:
        /// Build the runner command-line parser with HELICS options.
        std::shared_ptr<CLI::App>
            generateBaseCommandLineParser(ReaderInfo& readerInformation) override;

      public:
        HelicsRunner();
        /// Construct the HELICS runner for the supplied GridDyn simulation.
        explicit HelicsRunner(std::shared_ptr<GridDynSimulation> sim);
        ~HelicsRunner();

        /// Set the HELICS configuration file.
        void setHelicsConfig(const std::string& configFile);
        /// Enable or disable HELICS control.
        void setHelicsControlEnabled(bool enabled);

        void simInitialize() override;
        CoreTime Run() override;
        CoreTime Step(CoreTime time) override;
        /// Finalize the simulation and HELICS federate.
        void Finalize() override;
    };

}  // namespace helicsLib
}  // namespace griddyn
