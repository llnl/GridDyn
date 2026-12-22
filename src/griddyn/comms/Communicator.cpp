/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#include "Communicator.h"

#include "CommMessage.h"
#include "CommunicationsCore.h"
#include "core/CoreExceptions.h"
#include "core/FactoryTemplates.hpp"
#include "griddyn/griddyn-config.h"
#include <memory>
#include <string>
#include <string_view>
#include <utility>

namespace griddyn {
static ClassFactory<Communicator> gCommFac(std::vector<std::string>{"comm", "simple", "basic"},
                                           "basic");

Communicator::Communicator(): mId(getID())
{
    setName("comm_" + std::to_string(mId));
}
Communicator::Communicator(const std::string& name): HelperObject(name), mId(getID()) {}
Communicator::Communicator(const std::string& name, std::uint64_t commId):
    HelperObject(name), mId(commId)
{
}
Communicator::Communicator(std::uint64_t commId): mId(commId)
{
    setName("comm_" + std::to_string(mId));
}
Communicator::~Communicator()
{
    Communicator::disconnect();
}
std::unique_ptr<Communicator> Communicator::clone() const
{
    auto comm = std::make_unique<Communicator>();
    Communicator::cloneTo(comm.get());
    return comm;
}

void Communicator::cloneTo(Communicator* comm) const
{
    comm->setName(getName());
    comm->autoPingEnabled = autoPingEnabled;
}

void Communicator::transmit(std::uint64_t destID, const std::shared_ptr<CommMessage>& message)
{
    CommunicationsCore::instance()->send(mId, destID, message);
}

void Communicator::transmit(std::string_view destName, const std::shared_ptr<CommMessage>& message)
{
    CommunicationsCore::instance()->send(mId, destName, message);
}

void Communicator::receive(std::uint64_t sourceID,
                           std::uint64_t destID,
                           const std::shared_ptr<CommMessage>& message)
{
    if ((destID == mId) || (destID == 0)) {
        if (autoPingEnabled) {
            if (message->getMessageType() == CommMessage::PING_MESSAGE_TYPE) {
                CommunicationsCore::instance()->send(
                    mId, sourceID, std::make_shared<CommMessage>(CommMessage::REPLY_MESSAGE_TYPE));
            } else if (message->getMessageType() == CommMessage::REPLY_MESSAGE_TYPE) {
                mLastReplyRx = CommunicationsCore::instance()->getTime();
                return;
            }
        }
        if (mRxCallbackMessage) {
            mRxCallbackMessage(sourceID, message);
        } else {
            mMessageQueue.emplace(sourceID, message);
        }
    }
}

void Communicator::receive(std::uint64_t sourceID,
                           std::string_view destName,
                           const std::shared_ptr<CommMessage>& message)
{
    if (destName == getName()) {
        if (autoPingEnabled) {
            if (message->getMessageType() == CommMessage::PING_MESSAGE_TYPE) {
                CommunicationsCore::instance()->send(
                    mId, sourceID, std::make_shared<CommMessage>(CommMessage::REPLY_MESSAGE_TYPE));
            } else if (message->getMessageType() == CommMessage::REPLY_MESSAGE_TYPE) {
                mLastReplyRx = CommunicationsCore::instance()->getTime();
                return;
            }
        }
        if (mRxCallbackMessage) {
            mRxCallbackMessage(sourceID, message);
        } else {
            mMessageQueue.emplace(sourceID, message);
        }
    }
}

bool Communicator::messagesAvailable() const
{
    return !(mMessageQueue.empty());
}
std::shared_ptr<CommMessage> Communicator::getMessage(std::uint64_t& source)
{
    auto msg = mMessageQueue.pop();
    if (!msg) {
        return nullptr;
    }
    source = msg->first;
    return msg->second;
}

// ping functions
void Communicator::ping(std::uint64_t destID)
{
    auto message = std::make_shared<CommMessage>(CommMessage::PING_MESSAGE_TYPE);
    auto ccore = CommunicationsCore::instance();
    mLastPingSend = ccore->getTime();
    ccore->send(mId, destID, message);
}

void Communicator::ping(std::string_view destName)
{
    auto message = std::make_shared<CommMessage>(CommMessage::PING_MESSAGE_TYPE);
    auto ccore = CommunicationsCore::instance();
    mLastPingSend = ccore->getTime();
    ccore->send(mId, destName, message);
}

CoreTime Communicator::getLastPingTime() const
{
    return mLastReplyRx - mLastPingSend;
}

void Communicator::setCommID(std::uint64_t newID)
{
    CommunicationsCore::instance()->updateCommunicatorId(this, newID);
    mId = newID;
}
void Communicator::set(std::string_view param, double val)
{
    if (param == "id") {
        // The upper bound is exclusive because UINT64_MAX rounds up in a double.
        if (val >= 0.0 && val < 0x1p64) {
            setCommID(static_cast<std::uint64_t>(val));
            return;
        }
        throw InvalidParameterValue(param);
    }
    HelperObject::set(param, val);
}

void Communicator::setFlag(std::string_view flag, bool val)
{
    if (flag == "autopingenabled") {
        autoPingEnabled = val;
    } else {
        HelperObject::setFlag(flag, val);
    }
}

void Communicator::initialize()
{
    CommunicationsCore::instance()->registerCommunicator(this);
}
void Communicator::disconnect()
{
    CommunicationsCore::instance()->unregisterCommunicator(this);
}
/// Create the configured communicator type using the supplied name and identifier.
std::unique_ptr<Communicator> makeCommunicator(const std::string& commType,
                                               const std::string& commName,
                                               const std::uint64_t commId)
{
    auto ret = CoreClassFactory<Communicator>::instance()->createObject(commType, commName);

    if (commId != 0) {
        ret->setCommID(commId);
    }

    return ret;
}
}  // namespace griddyn
