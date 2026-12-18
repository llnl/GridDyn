/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "Event.h"
#include <memory>
#include <string>

namespace griddyn {
class GridGrabber;
namespace events {
    /** an event that allows undoing,  it is a grabber and event rolled into one */
    class ReversibleEvent: public Event {
      protected:
        bool canUndo = false;  //!< flag indicating that the event is capable of undoing
        bool hasUndo = false;  //!< flag indicating that the event has an undo value
        bool stringEvent = false;  //!< flag indicating that the event corresponds to a string set
        double undoValue = kNullVal;  //!< the value before the event took place
        std::unique_ptr<GridGrabber> grabber;  //!< a grabber to get the values
        std::string undoString;  //!< the previous value for a string
        std::string newStringValue;  //!< the new value to set for a string
      public:
        /// Construct a reversible event with the supplied name.
        explicit ReversibleEvent(const std::string& eventName);
        /// Construct a reversible event scheduled at the specified time.
        explicit ReversibleEvent(CoreTime time0 = 0.0);
        /// Initialize the event from its parsed definition and target root.
        ReversibleEvent(const EventInfo& gdEI, CoreObject* rootObject);
        virtual void updateEvent(const EventInfo& gdEI, CoreObject* rootObject) override;
        virtual ~ReversibleEvent();
        virtual std::unique_ptr<Event> clone() const override;

        virtual void cloneTo(Event* evnt) const override;

        // virtual void updateEvent(EventInfo &gdEI, CoreObject *rootObject) override;
        virtual ChangeCode trigger() override;
        virtual ChangeCode trigger(CoreTime time) override;

        virtual bool setTarget(CoreObject* gdo, std::string_view var = {}) override;

        /// Update the string value to be applied when the event is triggered.
        virtual void updateStringValue(const std::string& newStr);

        virtual void updateObject(CoreObject* gco,
                                  ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;
        /// Undo the event by restoring its saved original parameter value.
        virtual ChangeCode undo();
        /// Read the current target parameter value.
        virtual double query();
    };
}  // namespace events
}  // namespace griddyn
