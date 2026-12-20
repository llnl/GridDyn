/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Link.h"  //some special features for links
#include "../Relay.h"
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace griddyn {
class CommMessage;
namespace comms {
    class ControlMessagePayload;
}

/// Transparent hash for control relay string keys.
struct ControlRelayStringHash {
    /// Enable heterogeneous lookup of string keys.
    using is_transparent = void;

    /// Compute the hash of a string view.
    std::size_t operator()(std::string_view value) const noexcept
    {
        return std::hash<std::string_view>{}(value);
    }
};

class GridSimulation;
class FunctionEventAdapter;
class GridGrabber;

enum class ChangeCode;
namespace relays {
    /**helper class for delayed execution of set functions*/
    struct DelayedControlAction {
        std::uint64_t sourceID = 0;  //!< the id of the source
        std::uint64_t actionID = 0;  //!< the id of the action itself
        std::string field;  //!< the field to act upon
        CoreTime triggerTime = timeZero;  //!< the time the delayed action should be triggered
        CoreTime executionTime = timeZero;  //!< the time it was executed
        double val = 0.0;  //!< the value associated with the change
        units::unit unitType = units::defunit;  //!< the units associated with the action
        bool executed = true;  //!< flag indicating the action is executed
        bool cancelled = false;  //!< cancellation remains pending until the queued event runs
        bool measureAction = false;  //!< flag indicating the action is a measurement event
    };

    /** @brief relay with control functionality  i.e. the ability to control an object through a
     * comm channel
     */
    class ControlRelay: public Relay {
      public:
        const ModelDescription& getModelDescription() const override;
        /// Flags controlling control relay operation.
        enum ControlRelayFlags {
            LINK_TYPE_SOURCE = OBJECT_FLAG9,
            LINK_TYPE_SINK = OBJECT_FLAG10,
            NO_MESSAGE_REPLY = OBJECT_FLAG11,
        };

      protected:
        CoreTime actionDelay = timeZero;  //!< the delay between comm signal and action
        CoreTime measureDelay =
            timeZero;  //!< the delay between comm measure request and action measurement extraction
        count_t instructionCounter = 0;  //!< counter for the number of instructions
        std::int16_t m_terminal =
            1;  //!< the terminal of a link device to act upon(if source or sink is a link
        std::int16_t autoName = -1;  //!< variable for autonaming
        std::vector<DelayedControlAction> actions;  //!< queue for delayed control actions
        GridSimulation* rootSim = nullptr;  //!< pointer to the root object
        std::vector<std::unique_ptr<GridGrabber>>
            measurement_points_;  //!< vector of grabbers defining measurement points
        std::unordered_map<std::string,
                           index_t,
                           ControlRelayStringHash,
                           std::equal_to<>>
            pointNames_;  //!< vector of names for the pointlist;
      private:
        std::string m_terminal_key;  //!< string related to the terminal
      public:
        /// Construct a named control relay.
        explicit ControlRelay(const std::string& objName = "controlRelay_$");
        virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
        virtual void set(std::string_view param, std::string_view val) override;

        virtual void
            set(std::string_view param, double val, units::unit unitType = units::defunit) override;

        virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
        virtual void updateObject(CoreObject* obj,
                                  ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;
        /** add a measurement point to the relay
    @param[in] measure a string representing the measurement
    */
        void addMeasurement(std::string_view measure);
        /** retrieve a numbered measurement*/
        double getMeasurement(index_t num) const;
        /** retrieve the value of a named measurement*/
        double getMeasurement(std::string_view pointName) const;
        /** locate a numerical index of a measurement from its name*/
        index_t findMeasurement(std::string_view pointName) const;

      protected:
        virtual void actionTaken(index_t actionNum,
                                 index_t conditionNum,
                                 ChangeCode actionReturn,
                                 CoreTime actionTime) override;

        virtual void receiveMessage(std::uint64_t sourceID,
                                    std::shared_ptr<CommMessage> message) override;
        /// Generate an automatic action name for the supplied action code.
        std::string generateAutoName(int code);
        std::string generateCommName() override;

        /// Execute the action at the supplied index and return the resulting change code.
        ChangeCode executeAction(index_t actionNum);

        /// Find the action index corresponding to the supplied identifier.
        index_t findAction(std::uint64_t actionID);
        /// Return an available action index.
        index_t getFreeAction();

        std::unique_ptr<FunctionEventAdapter>
            generateGetEvent(CoreTime eventTime,
                             std::uint64_t sourceID,
                             comms::ControlMessagePayload* message);
        /// Create a scheduled event for setting a controlled parameter.
        std::unique_ptr<FunctionEventAdapter>
            generateSetEvent(CoreTime eventTime,
                             std::uint64_t sourceID,
                             comms::ControlMessagePayload* message);
    };
}  // namespace relays
}  // namespace griddyn
