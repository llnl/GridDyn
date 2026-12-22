/*
 * Copyright (c) 2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "core/coreDefinitions.hpp"
#include <functional>
#include <memory>
#include <vector>

namespace helics {
class CombinationFederate;
}

namespace griddyn {
class CoreObject;
enum class ChangeCode;

namespace helicsLib {
    class HelicsCommEndpoint;

    /// Bind HELICS publications, inputs, and messaging endpoints to GridDyn objects.
    class HelicsBindings {
      public:
        HelicsBindings();
        ~HelicsBindings();

        /// Resolve federate interfaces against the supplied model.
        void bind(helics::CombinationFederate& federate, CoreObject& model);
        /// Validate the configured HELICS communicators.
        void validateCommunicators() const;
        /// Publish the current values from mapped model objects.
        void publishValues() const;
        /// Send queued messages through HELICS.
        void sendMessages() const;
        /// Apply received HELICS updates at the supplied simulation time.
        ChangeCode applyUpdates(CoreTime time) const;
        /// Determine whether the bindings include incoming updates or communicators.
        bool hasInputs() const { return !incomingUpdates.empty() || !communicators.empty(); }

      private:
        std::vector<std::function<void()>> publications;
        std::vector<std::function<void()>> outgoingMessages;
        std::vector<std::function<bool()>> incomingUpdates;
        std::vector<std::unique_ptr<HelicsCommEndpoint>> communicators;
    };
}  // namespace helicsLib
}  // namespace griddyn
