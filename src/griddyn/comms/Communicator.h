/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "core/HelperObject.h"
#include "core/coreDefinitions.hpp"
#include "gmlc/containers/SimpleQueue.hpp"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>

namespace griddyn {
class CommMessage;

/**
@brief base class for communicator object
*/
class Communicator:
    public griddyn::HelperObject,
    public std::enable_shared_from_this<Communicator> {
  public:
    bool autoPingEnabled = true;  //!< control for automatic ping enable
    Communicator();
    /// Construct a communicator with the supplied name and an assigned identifier.
    explicit Communicator(const std::string& name);
    /// Construct a communicator with an explicit name and identifier.
    Communicator(const std::string& name, std::uint64_t commId);
    /// Construct a communicator with the specified identifier.
    explicit Communicator(std::uint64_t commId);
    virtual ~Communicator();

    /** function to clone the communicator
    @return a unique ptr to a new communicator if one is created
    */
    virtual std::unique_ptr<Communicator> clone() const;
    /** function to clone the communicator to another object
    @param[in] comm an object to copy data to
    */
    virtual void cloneTo(Communicator* comm) const;
    /** transmit a CommMessage somewhere
     * transmits a data block to somewhere Else
     * @param[in] destName the identifier of the receiving location specified as a string
     * @param[in] message  the message to send
     */
    virtual void transmit(std::string_view destName, const std::shared_ptr<CommMessage>& message);
    /** transmit a CommMessage somewhere
     * transmits a data block to somewhere Else
     * @param[in] destID the identifier of the receiving location specified as a id code
     * @param[in] message  the message to send
     */
    virtual void transmit(std::uint64_t destID, const std::shared_ptr<CommMessage>& message);
    /** receive data
     * received a data block and takes the appropriate action
     * @param[in] sourceID the identifier of the transmit location
     * @param[in] destID the identifier of the receiving location
     * @param[in] message  the message to send
     */
    virtual void receive(std::uint64_t sourceID,
                         std::uint64_t destID,
                         const std::shared_ptr<CommMessage>& message);
    /** receive data
     * received a data block and takes the appropriate action
     * @param[in] sourceID the identifier of the transmit location
     * @param[in] destName the identifier of the receiving location specified as a string
     * @param[in] message  the message to send
     */
    virtual void receive(std::uint64_t sourceID,
                         std::string_view destName,
                         const std::shared_ptr<CommMessage>& message);

    // ping functions
    /** transmit a ping message to the specified ID*/
    void ping(std::uint64_t destID);
    /** transmit a ping message to the named destination*/
    void ping(std::string_view destName);
    /** query for the last time a ping response was received*/
    griddyn::CoreTime getLastPingTime() const;

    /** set the identifier for the communicator*/
    void setCommID(std::uint64_t newID);
    /** get the communicator id */
    std::uint64_t getCommID() const { return mId; }
    /// Callback invoked when a message arrives, receiving the sender ID and shared message.
    using rxMessageCallback_t = std::function<void(std::uint64_t, std::shared_ptr<CommMessage>)>;
    /** specify the callback function to use when receiving a message*/
    void registerReceiveCallback(rxMessageCallback_t newAction) { mRxCallbackMessage = newAction; }
    /** return true if message are queued*/
    bool messagesAvailable() const;
    /** get the next message on the queue*/
    std::shared_ptr<CommMessage> getMessage(std::uint64_t& source);

    /** initialize the communicator
    @details setup the actual communication pathways and other component functions*/
    virtual void initialize();
    /** disconnect the communicator from the communications medium*/
    virtual void disconnect();
    using HelperObject::set;
    virtual void set(std::string_view param, double val) override;
    virtual void setFlag(std::string_view flag, bool val) override;

  private:
    std::uint64_t mId;  //!< individual comm id
    rxMessageCallback_t mRxCallbackMessage;  //!< call back action from parent object
    griddyn::CoreTime mLastPingSend = griddyn::timeZero;  //!< the time last ping was sent
    griddyn::CoreTime mLastReplyRx =
        griddyn::timeZero;  //!< the time the last response was received
    gmlc::containers::SimpleQueue<std::pair<std::uint64_t, std::shared_ptr<CommMessage>>>
        mMessageQueue;  //!< the message queue storing source and message
};

std::unique_ptr<Communicator> makeCommunicator(const std::string& commType,
                                               const std::string& commName,
                                               const std::uint64_t commId);
}  // namespace griddyn
