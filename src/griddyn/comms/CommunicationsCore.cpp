/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "CommunicationsCore.h"

#include "Communicator.h"
#include "gmlc/containers/mapOps.hpp"
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace griddyn {
std::shared_ptr<CommunicationsCore> CommunicationsCore::instance()
{
    static auto mPInstance = std::shared_ptr<CommunicationsCore>(new CommunicationsCore());
    return mPInstance;
}

void CommunicationsCore::registerCommunicator(Communicator* comm)
{
    const auto commId = comm->getCommID();
    if (commId == 0 || mRemoteIds.contains(commId)) {
        throw std::invalid_argument("communicator id is reserved");
    }
    auto ret = mStringMap.emplace(comm->getName(), comm);
    if (!ret.second) {
        throw(std::invalid_argument("communicator already registered"));
    }
    auto ret2 = mIdMap.emplace(commId, comm);
    if (!ret2.second) {
        // removing the successful mStringMap emplace operation the mStringMap emplace success for
        // exception safety
        auto resName = mStringMap.find(comm->getName());
        if (resName != mStringMap.end()) {
            mStringMap.erase(resName);
        }
        throw(std::invalid_argument("communicator already registered"));
    }
}

void CommunicationsCore::unregisterCommunicator(Communicator* comm)
{
    auto resName = mStringMap.find(comm->getName());
    if ((resName != mStringMap.end()) && (resName->second == comm)) {
        mStringMap.erase(resName);
    }
    auto resId = mIdMap.find(comm->getCommID());
    if ((resId != mIdMap.end()) && (resId->second == comm)) {
        mIdMap.erase(resId);
    }
}

void CommunicationsCore::updateCommunicatorId(Communicator* comm, std::uint64_t newId)
{
    const auto previous = comm->getCommID();
    const auto current = mIdMap.find(previous);
    if (newId == previous || current == mIdMap.end() || current->second != comm) {
        return;
    }
    if (newId == 0 || mRemoteIds.contains(newId) || !mIdMap.emplace(newId, comm).second) {
        throw std::invalid_argument("communicator id is reserved or already registered");
    }
    mIdMap.erase(previous);
}

int CommunicationsCore::send(std::uint64_t source,
                             std::string_view dest,
                             const std::shared_ptr<CommMessage>& message)
{
    auto res = mStringMap.find(dest);
    if (res != mStringMap.end()) {
        res->second->receive(source, dest, message);
        return SEND_SUCCESS;
    }
    return sendExternal(source, dest, message);
}

int CommunicationsCore::send(std::uint64_t source,
                             std::uint64_t dest,
                             const std::shared_ptr<CommMessage>& message)
{
    auto res = mIdMap.find(dest);
    if (res != mIdMap.end()) {
        res->second->receive(source, dest, message);
        return SEND_SUCCESS;
    }
    return sendExternal(source, dest, message);
}

std::uint64_t CommunicationsCore::lookup(std::string_view commName) const
{
    auto res = mStringMap.find(commName);
    return (res != mStringMap.end()) ? res->second->getCommID() : 0;
}
std::string CommunicationsCore::lookup(std::uint64_t did) const
{
    auto res = mIdMap.find(did);
    return (res != mIdMap.end()) ? res->second->getName() : "";
}

void CommunicationsCore::registerTransport(const std::string& communicator, Transport transport)
{
    if (!mTransports.emplace(communicator, std::move(transport)).second) {
        throw std::invalid_argument("communicator '" + communicator + "' already has a transport");
    }
}

void CommunicationsCore::unregisterTransport(const std::string& communicator)
{
    mTransports.erase(communicator);
}

std::uint64_t CommunicationsCore::reserveRemoteId()
{
    // Helper objects allocate IDs from the low end; check explicitly configured IDs as well.
    auto remoteId = std::numeric_limits<std::uint64_t>::max();
    while (mIdMap.contains(remoteId) || mRemoteIds.contains(remoteId)) {
        --remoteId;
    }
    mRemoteIds.insert(remoteId);
    return remoteId;
}

void CommunicationsCore::releaseRemoteId(std::uint64_t remoteId)
{
    mRemoteIds.erase(remoteId);
}

int CommunicationsCore::sendExternal(std::uint64_t source,
                                     Destination dest,
                                     const std::shared_ptr<CommMessage>& message)
{
    const auto sender = mIdMap.find(source);
    if (sender != mIdMap.end() && message) {
        const auto transport = mTransports.find(sender->second->getName());
        if (transport != mTransports.end()) {
            return transport->second(dest, *message);
        }
    }
    return DESTINATION_NOT_FOUND;
}

}  // namespace griddyn
