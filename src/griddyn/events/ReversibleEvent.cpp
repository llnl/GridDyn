/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "ReversibleEvent.h"

#include "../measurement/GridGrabbers.h"
#include <memory>
#include <stdexcept>
#include <string>

namespace griddyn::events {
ReversibleEvent::ReversibleEvent(const std::string& eventName): Event(eventName) {}
ReversibleEvent::ReversibleEvent(CoreTime time0): Event(time0) {}
ReversibleEvent::ReversibleEvent(const EventInfo& gdEI, CoreObject* rootObject):
    Event(gdEI, rootObject)
{
    grabber = createGrabber(field, m_obj);
    grabber->outputUnits = unitType;
    canUndo = grabber->loaded;
}

void ReversibleEvent::updateEvent(const EventInfo& gdEI, CoreObject* rootObject)
{
    Event::updateEvent(gdEI, rootObject);
    hasUndo = false;
    undoValue = kNullVal;
    undoString.clear();
    grabber = createGrabber(field, m_obj);
    grabber->outputUnits = unitType;
    canUndo = grabber->loaded;
}

ReversibleEvent::~ReversibleEvent() = default;

std::unique_ptr<Event> ReversibleEvent::clone() const
{
    std::unique_ptr<Event> upE = std::make_unique<ReversibleEvent>(getName());
    cloneTo(upE.get());
    return upE;
}

void ReversibleEvent::cloneTo(Event* evnt) const
{
    Event::cloneTo(evnt);
    auto* newEvent = dynamic_cast<ReversibleEvent*>(evnt);
    if (newEvent == nullptr) {
        return;
    }
    if (grabber) {
        newEvent->grabber = createGrabber(field, m_obj);
        if (newEvent->grabber) {
            newEvent->grabber->outputUnits = grabber->outputUnits;
        }
    } else {
        newEvent->grabber.reset();
    }
    newEvent->canUndo = canUndo;
    newEvent->hasUndo = hasUndo;
    newEvent->undoValue = undoValue;
    newEvent->stringEvent = stringEvent;
    newEvent->undoString = undoString;
    newEvent->newStringValue = newStringValue;
}

// virtual void updateEvent(EventInfo &gdEI, CoreObject *rootObject) override;
ChangeCode ReversibleEvent::trigger()
{
    if (stringEvent) {
        if (m_obj == nullptr) {
            armed = false;
            return ChangeCode::EXECUTION_FAILURE;
        }
        const auto previousString = m_obj->getString(field);
        try {
            m_obj->set(field, newStringValue);
            hasUndo = previousString != "NA";
            if (hasUndo) {
                undoString = previousString;
            }
            return ChangeCode::PARAMETER_CHANGE;
        }
        catch (const std::invalid_argument&) {
            return ChangeCode::EXECUTION_FAILURE;
        }

    } else {
        const double previousValue = (canUndo && grabber) ? grabber->grabData() : kNullVal;
        const auto result = Event::trigger();
        if (canUndo && result == ChangeCode::PARAMETER_CHANGE) {
            undoValue = previousValue;
            hasUndo = true;
        }
        return result;
    }
}

ChangeCode ReversibleEvent::trigger(CoreTime time)
{
    if (stringEvent) {
        if (time < triggerTime) {
            return ChangeCode::NOT_TRIGGERED;
        }
        if (m_obj == nullptr) {
            armed = false;
            return ChangeCode::EXECUTION_FAILURE;
        }
        const auto previousString = m_obj->getString(field);
        try {
            m_obj->set(field, newStringValue);
            hasUndo = previousString != "NA";
            if (hasUndo) {
                undoString = previousString;
            }
            armed = false;
            return ChangeCode::PARAMETER_CHANGE;
        }
        catch (const std::invalid_argument&) {
            armed = false;
            return ChangeCode::EXECUTION_FAILURE;
        }
    }
    if (time < triggerTime) {
        return ChangeCode::NOT_TRIGGERED;
    }
    const double previousValue = (canUndo && grabber) ? grabber->grabData() : kNullVal;
    const auto result = Event::trigger(time);
    if (canUndo && result == ChangeCode::PARAMETER_CHANGE) {
        undoValue = previousValue;
        hasUndo = true;
    }
    return result;
}

bool ReversibleEvent::setTarget(CoreObject* gdo, std::string_view var)
{
    const auto* previousObject = m_obj;
    const auto previousField = field;
    auto res = Event::setTarget(gdo, var);
    if (m_obj != previousObject || field != previousField) {
        hasUndo = false;
        undoValue = kNullVal;
        undoString.clear();
    }
    if (grabber) {
        grabber->updateObject(m_obj);
        grabber->updateField(field);
        canUndo = grabber->loaded;
    } else {
        grabber = createGrabber(field, m_obj);
        grabber->outputUnits = unitType;
        canUndo = grabber->loaded;
    }
    return res;
}

void ReversibleEvent::updateStringValue(const std::string& newStr)
{
    newStringValue = newStr;
}

void ReversibleEvent::updateObject(CoreObject* gco, ObjectUpdateMode mode)
{
    Event::updateObject(gco, mode);
    if (grabber) {
        grabber->updateObject(gco, mode);
    }
}

ChangeCode ReversibleEvent::undo()
{
    if (hasUndo) {
        if (stringEvent) {
            if (m_obj == nullptr) {
                return ChangeCode::EXECUTION_FAILURE;
            }
            try {
                m_obj->set(field, undoString);
                hasUndo = false;
                return ChangeCode::PARAMETER_CHANGE;
            }
            catch (const std::invalid_argument&) {
                return ChangeCode::EXECUTION_FAILURE;
            }
        }
        setValue(undoValue);
        const auto result = Event::trigger();
        if (result == ChangeCode::PARAMETER_CHANGE) {
            hasUndo = false;
        }
        return result;
    }
    return ChangeCode::NOT_TRIGGERED;
}

double ReversibleEvent::query()
{
    return (grabber) ? (grabber->grabData()) : kNullVal;
}

}  // namespace griddyn::events
