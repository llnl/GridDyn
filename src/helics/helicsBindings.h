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

    class HelicsBindings {
      public:
        HelicsBindings();
        ~HelicsBindings();

        void bind(helics::CombinationFederate& federate, CoreObject& model);
        void validateCommunicators() const;
        void publishValues() const;
        void sendMessages() const;
        ChangeCode applyUpdates(CoreTime time) const;
        bool hasInputs() const { return !incomingUpdates.empty() || !communicators.empty(); }

      private:
        std::vector<std::function<void()>> publications;
        std::vector<std::function<void()>> outgoingMessages;
        std::vector<std::function<bool()>> incomingUpdates;
        std::vector<std::unique_ptr<HelicsCommEndpoint>> communicators;
    };
}  // namespace helicsLib
}  // namespace griddyn
