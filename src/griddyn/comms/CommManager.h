/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>

namespace griddyn {
class Communicator;
class PropertyBuffer;
class CommMessage;

namespace comms {
    /** class for build and maintaining communicators*/
    class CommManager {
      private:
        std::string commName;  //!< The name to use on the commlink
        std::uint64_t commId = 0;  //!< the id to use on the commlink
        std::string commType;  //!< the type of comms to construct
        std::string commDestName;  //!< the default communication destination as a string
        std::uint64_t commDestId = 0;  //!< the default communication destination id

        std::shared_ptr<Communicator> commLink;  //!< communicator link
        std::unique_ptr<PropertyBuffer> commPropBuffer;  //!< a property buffer for the communicator

      public:
        CommManager();
        /// Copy the communication configuration, cloning its communicator and buffered settings.
        CommManager(const CommManager& other);
        /// Transfer communicator ownership and configuration from another manager.
        CommManager(CommManager&& other);
        ~CommManager();

        /// Replace this manager with a copy of another manager's configuration and communicator.
        CommManager& operator=(const CommManager& other);
        /// Transfer another manager's configuration and managed communicator.
        CommManager& operator=(CommManager&& other);

        /// Set a communication name, type, destination, or string property. Return whether handled.
        bool set(std::string_view param, std::string_view val);
        /// Set a communication identifier or numeric property. Return whether handled.
        bool set(std::string_view param, double val);
        /// Set a communicator-specific flag, buffering it until construction if necessary.
        bool setFlag(std::string_view flag, bool val);
        /// Construct the configured communicator and apply any pending properties.
        std::shared_ptr<Communicator> build();
        /// Return the currently managed communicator.
        std::shared_ptr<Communicator> getCommLink() const { return commLink; }

        /// Send the shared message to the configured destination through the built communicator.
        void send(const std::shared_ptr<CommMessage>& message) const;

        /// Return the configured destination name.
        const std::string& destName() const { return commDestName; }
        /// Return the configured communicator name.
        const std::string& getName() const { return commName; }
        /// Store the name to use for the managed communicator.
        void setName(std::string_view name);
        /// Return the configured communicator identifier.
        std::uint64_t id() const { return commId; }
        /// Return the configured destination identifier.
        std::uint64_t destId() const { return commDestId; }
    };
}  // namespace comms
}  // namespace griddyn
