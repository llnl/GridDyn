/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "CompoundEventPlayer.h"

#include "core/ObjectInterpreter.h"
#include <algorithm>
#include <cstdint>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace griddyn::events {
namespace {
    // Advance to the next occurrence at the same phase, even if many periods have elapsed.
    CoreTime nextOccurrence(CoreTime first, CoreTime period, CoreTime time)
    {
        const auto now = std::max(first, time);
        // Unsigned tick subtraction also handles an elapsed interval spanning time zero.
        const auto elapsed = static_cast<std::uint64_t>(now.getBaseTimeCode()) -
            static_cast<std::uint64_t>(first.getBaseTimeCode());
        const auto periodTicks = static_cast<std::uint64_t>(period.getBaseTimeCode());
        CoreTime delay;
        delay.setBaseTimeCode(
            static_cast<CoreTime::baseType>(periodTicks - (elapsed % periodTicks)));
        return now >= maxTime - delay ? maxTime : now + delay;
    }
}  // namespace

CompoundEventPlayer::CompoundEventPlayer() = default;

CompoundEventPlayer::CompoundEventPlayer(const std::string& eventName): CompoundEvent(eventName) {}
CompoundEventPlayer::CompoundEventPlayer(EventInfo& gdEI, CoreObject* rootObject):
    CompoundEvent(gdEI, rootObject), period(gdEI.period)
{
}

void CompoundEventPlayer::updateEvent(const EventInfo& gdEI, CoreObject* rootObject)
{
    Event::updateEvent(gdEI, rootObject);
    period = gdEI.period;
}

std::unique_ptr<Event> CompoundEventPlayer::clone() const
{
    std::unique_ptr<Event> upE = std::make_unique<CompoundEventPlayer>(getName());
    cloneTo(upE.get());
    return upE;
}

void CompoundEventPlayer::cloneTo(Event* event) const
{
    CompoundEvent::cloneTo(event);
    auto* compoundPlayer = dynamic_cast<CompoundEventPlayer*>(event);
    if (compoundPlayer == nullptr) {
        return;
    }
    compoundPlayer->period = period;
    compoundPlayer->ts = ts;
    compoundPlayer->currIndex = currIndex;
    compoundPlayer->cycleStart = cycleStart;
    compoundPlayer->eFile = eFile;
    compoundPlayer->columns = columns;
}

void CompoundEventPlayer::setTime(CoreTime time)
{
    triggerTime = time;
}

void CompoundEventPlayer::setTimeValue(CoreTime time, double val)
{
    triggerTime = time;
    value = val;
}

void CompoundEventPlayer::setTimeValue(const std::vector<CoreTime>& /* times */,
                                       const std::vector<double>& /* vals */)
{
}

void CompoundEventPlayer::updateTrigger(CoreTime time)
{
    const bool repeats = period > timeZero && period < maxTime;
    const auto now = std::max(time, triggerTime);
    if (currIndex == kNullLocation) {
        if (repeats) {
            triggerTime = nextOccurrence(triggerTime, period, now);
            armed = triggerTime < maxTime;
        } else {
            armed = false;
        }
        return;
    }

    ++currIndex;
    if (std::cmp_greater_equal(currIndex, ts.size())) {
        if (!repeats || ts.empty()) {
            armed = false;
            return;
        }
        cycleStart = nextOccurrence(cycleStart, period, now);
        currIndex = 0;
    }
    // Retain the original file times and apply the cycle start to the next sample.
    const auto sampleOffset = ts.time(currIndex) - ts.time(0);
    triggerTime = cycleStart >= maxTime - sampleOffset ? maxTime : cycleStart + sampleOffset;
    armed = triggerTime < maxTime;
}

void CompoundEventPlayer::initialize() {}

std::string CompoundEventPlayer::to_string() const
{
    // @time1[,time2,time3,... |+ period] >[rootobj::obj:]field(units) = val1,[val2,val3,...]
    std::stringstream output;
    auto targetCount = static_cast<index_t>(ts.size());
    if (eFile.empty()) {
        output << '@' << triggerTime;
        if (period > timeZero && period < maxTime) {
            output << '+' << period << '|';
        } else if (targetCount > 0) {
            for (auto nn = currIndex + 1; nn < targetCount; ++nn) {
                output << ", " << ts.time(nn);
            }
            output << "| ";
        } else {
            output << " | ";
        }
        output << fullObjectName(m_obj) << ':' << field;
        if (unitType != units::defunit) {
            output << '(' << units::to_string(unitType) << ')';
        }
        output << " = " << value;
        if (targetCount > 0) {
            for (index_t nn = currIndex + 1; nn < targetCount; ++nn) {
                // output << ", " << ts.data[nn];
            }
        }
    } else {
        output << fullObjectName(m_obj) << ':' << field;
        if (unitType != units::defunit) {
            output << '(' << units::to_string(unitType) << ')';
        }
        output << " = <" << eFile;

        output << '>';
    }
    return output.str();
}

ChangeCode CompoundEventPlayer::trigger()
{
    return Event::trigger();
}

ChangeCode CompoundEventPlayer::trigger(CoreTime time)
{
    if (!armed || (time < triggerTime && triggerTime - time > kSmallTime)) {
        return ChangeCode::NOT_TRIGGERED;
    }
    auto ret = trigger();
    if (armed) {
        updateTrigger(time);
    }
    return ret;
}

bool CompoundEventPlayer::setTarget(CoreObject* gdo, std::string_view var)
{
    if (!var.empty()) {
        field = var;
    }
    m_obj = gdo;

    if (m_obj != nullptr) {
        setName(m_obj->getName());
    }
    armed = checkArmed();
    return armed;
}

void CompoundEventPlayer::loadEventFile(const std::string& fileName)
{
    eFile = fileName;
    ts.loadFile(eFile);

    if (ts.empty()) {
        currIndex = kNullLocation;
        armed = false;
        return;
    }
    currIndex = 0;
    cycleStart = ts.time(0);
    triggerTime = cycleStart;
}
}  // namespace griddyn::events
