/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "Event.h"
#include <memory>
#include <string>
#include <vector>

namespace griddyn::events {
/** single event allowing multiple changes in multiple events at a single time point */
class CompoundEvent: public Event {
  protected:
    stringVec fields;  //!< the vector of fields to modify
    std::vector<double> values;  //!< the vector of values to change to
    std::vector<units::unit> units;  //!< vector of units corresponding to the changes
    std::vector<CoreObject*> targetObjects;  //!< the set of objects to target
  public:
    /// Construct a compound event with a supplied name.
    explicit CompoundEvent(const std::string& eventName);
    /// Construct a compound event scheduled at the specified time.
    explicit CompoundEvent(CoreTime time0 = 0.0);
    /// Initialize grouped parameter changes from an event definition and object root.
    CompoundEvent(const EventInfo& gdEI, CoreObject* rootObject);
    virtual std::unique_ptr<Event> clone() const override;

    virtual void cloneTo(Event* event) const override;

    // virtual void updateEvent(EventInfo &gdEI, CoreObject *rootObject) override;
    virtual ChangeCode trigger() override;
    virtual ChangeCode trigger(CoreTime time) override;

    virtual void setValue(double val, units::unit newUnits = units::defunit) override;
    /// Assign new values to the parameter operations in the compound event.
    virtual void setValue(const std::vector<double>& val);
    virtual std::string to_string() const override;

    virtual bool setTarget(CoreObject* gdo, std::string_view var = {}) override;
    virtual void updateObject(CoreObject* gco,
                              ObjectUpdateMode mode = ObjectUpdateMode::DIRECT) override;
    virtual CoreObject* getObject() const override;
    virtual void getObjects(std::vector<CoreObject*>& objects) const override;
};
}  // namespace griddyn::events
