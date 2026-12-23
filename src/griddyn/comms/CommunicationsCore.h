/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../gridDynDefinitions.hpp"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <variant>

namespace griddyn {
class Communicator;
class CommMessage;

/// Transparent hash for communicator name lookup by string view.
struct CommunicationsCoreStringHash {
    using is_transparent = void;  //!< Enable lookup with equivalent string representations.

    /// Hash a communicator's name.
    std::size_t operator()(std::string_view value) const noexcept
    {
        return std::hash<std::string_view>{}(value);
    }
};

/// Map of registered communicators by name.
typedef std::
    unordered_map<std::string, Communicator*, CommunicationsCoreStringHash, std::equal_to<>>
        commMapString;
/// Map of registered communicators by numeric identifier.
typedef std::unordered_map<std::uint64_t, Communicator*> commMapID;

#define SEND_SUCCESS (0)
#define DESTINATION_NOT_FOUND (-1)
/** communicationCore object represents a very basic communications router for internal use inside
GridDyn
@details it maintains a table and sends messages to the appropriate destination using callbacks
*/
class CommunicationsCore {
  public:
    /// Destination address specified as a communicator ID or name.
    using Destination = std::variant<std::uint64_t, std::string_view>;
    /// Callback for sending a message through a registered external transport.
    using Transport = std::function<int(Destination, const CommMessage&)>;
    /** get an instance of the singleton core */
    static std::shared_ptr<CommunicationsCore> instance();
    virtual ~CommunicationsCore() = default;
    /** register a communicator*/
    virtual void registerCommunicator(Communicator* comm);
    /** unregister a communicator */
    virtual void unregisterCommunicator(Communicator* comm);
    /** send a message to a specified destination
  @param[in] source -the identity of the source of the message
  @param[in] dest the name of the destination
  @param[in] message - the message being sent
  @return SEND_SUCCESS if the message send was successful DESTINATION_NOT_FOUND otherwise
  */
    virtual int send(std::uint64_t source,
                     std::string_view dest,
                     const std::shared_ptr<CommMessage>& message);
    /** send a message to a specified destination
  @param[in] source -the identity of the source of the message
  @param[in] dest the name of the destination
  @param[in] message - the message being sent
  @return SEND_SUCCESS if the message send was successful DESTINATION_NOT_FOUND otherwise
  */
    virtual int
        send(std::uint64_t source, std::uint64_t dest, const std::shared_ptr<CommMessage>& message);
    /// Return the current communications simulation time.
    CoreTime getTime() const { return mTime; }
    /// Update the time used by the communications core.
    void setTime(CoreTime nTime) { mTime = nTime; }
    /** lookup an id by name
  @param[in] commName the name of the communicator
  @return the id associated with the communicator*/
    virtual std::uint64_t lookup(std::string_view commName) const;
    /** lookup an name by id
  @param[in] did the id associated with a communicator
  @return the name of the communicator*/
    virtual std::string lookup(std::uint64_t did) const;

    /** Route unresolved destinations from the named communicator to a transport. */
    void registerTransport(const std::string& communicator, Transport transport);
    /// Remove the route used for unresolved destinations from the named communicator.
    void unregisterTransport(const std::string& communicator);

    /** Reserve a numeric reply address for a remote sender for the life of its transport. */
    std::uint64_t reserveRemoteId();
    /// Release a reply address previously reserved for a remote sender.
    void releaseRemoteId(std::uint64_t remoteId);

  private:
    friend class Communicator;
    void updateCommunicatorId(Communicator* comm, std::uint64_t newId);

    /** private constructor*/
    CommunicationsCore() = default;
    commMapString mStringMap;  //!< map containing the strings
    commMapID mIdMap;  //!< map containing the id
    std::unordered_map<std::string, Transport> mTransports;
    std::unordered_set<std::uint64_t> mRemoteIds;
    CoreTime mTime = timeZero;  //!< current time of the communicator
    int sendExternal(std::uint64_t source,
                     Destination dest,
                     const std::shared_ptr<CommMessage>& message);
};
}  // namespace griddyn
