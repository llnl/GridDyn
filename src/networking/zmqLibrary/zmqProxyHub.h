/*
Copyright (C) 2017, Battelle Memorial Institute
All rights reserved.

This software was co-developed by Pacific Northwest National Laboratory, operated by the Battelle
Memorial Institute; the National Renewable Energy Laboratory, operated by the Alliance for
Sustainable Energy, LLC; and the Lawrence Livermore National Laboratory, operated by Lawrence
Livermore National Security, LLC.
*/
/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil;  eval: (c-set-offset 'innamespace 0); -*-
 */
/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "zmqContextManager.h"
#include "zmqSocketDescriptor.h"
#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace zmqlib {
/** class building and managing a zmq proxy
@details the proxy runs in its own thread managed by the proxy class
*/
class ZmqProxyHub {
  public:
    /// Retrieve or create the named ZeroMQ proxy with the specified connections.
    static std::shared_ptr<ZmqProxyHub> getProxy(const std::string& proxyName,
                                                 const std::string& pairType = "pubsub",
                                                 const std::string& contextName = "");

    ~ZmqProxyHub();

    /// Start the proxy message forwarding loop.
    void startProxy();
    /// Stop the proxy message forwarding loop.
    void stopProxy();
    /// Modify the incoming socket connection.
    void modifyIncomingConnection(SocketOperation operation, const std::string& connection);
    /// Modify the outgoing socket connection.
    void modifyOutgoingConnection(SocketOperation operation, const std::string& connection);

    /// Return the proxy name.
    const std::string& getName() const { return name; }
    /// Return the primary incoming endpoint.
    const std::string& getIncomingConnection() const { return incomingPrimaryConnection; }
    /// Return the primary outgoing endpoint.
    const std::string& getOutgoingConnection() const { return outgoingPrimaryConnection; }
    /// Check whether the proxy is running.
    bool isRunning() const { return proxyRunning; }

  private:
    static std::vector<std::shared_ptr<ZmqProxyHub>>
        proxies;  //!< container for pointers to all the available contexts

    std::string name;  //!< the name of the proxy
    std::string outgoingPrimaryConnection;  //!< the primary outgoing connection
    std::string incomingPrimaryConnection;  //!< the primary incoming connection

    std::shared_ptr<ZmqContextManager>
        contextManager;  //!< pointer the context the reactor is using
    std::unique_ptr<zmq::socket_t> controllerSocket;  //!< socket used for control of the proxy
    ZmqSocketDescriptor incoming;  //!< socketDescriptor for the incoming connection
    ZmqSocketDescriptor outgoing;  //!< socketDescriptor for the outgoing connection
    std::thread proxyThread;  //!< the thread id for the proxy loop
    std::atomic<bool> proxyRunning{false};  //!< flag indicating the proxy has been started
    /** private constructor*/
    ZmqProxyHub(const std::string& proxyName,
                const std::string& pairType,
                const std::string& context);
    /** loop for the proxy thread*/
    void proxyLoop();
};

}  // namespace zmqlib
