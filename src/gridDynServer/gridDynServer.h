/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <boost/asio.hpp>

// class for creating a udp socket for data transmission
/// UDP socket used to transmit PMU frames.
class pmu_udp_socket {
  public:
    /// Socket index.
    int index;
    // PMU not allowed to have multiple packets in flight at the same time
    /// Mutex permitting only one outstanding PMU transmission.
    std::mutex sendLock;
    /// UDP socket used for transmission.
    boost::asio::ip::udp::socket socket_;
    /// Construct the UDP socket bound to the supplied endpoint and I/O context.
    pmu_udp_socket(boost::asio::io_context& ios, boost::asio::ip::udp::endpoint ep):
        socket_(ios, ep)
    {
        index = 0;
    }
    /// Release the transmission lock when an asynchronous send completes.
    void data_sent(const boost::system::error_code& error, std::size_t size) { sendLock.unlock(); }
};

// class for establishing a TCP connection

/// Acceptor for incoming TCP connections to the PMU server.
class pmu_tcp_acc {
  public:
    /// TCP acceptor bound to the listening endpoint.
    boost::asio::ip::tcp::acceptor acceptor_;
    /// I/O context servicing the TCP connections.
    boost::asio::io_context& io_context_;
    /// Construct a TCP acceptor using the supplied context and endpoint.
    pmu_tcp_acc(boost::asio::io_context& ios, boost::asio::ip::tcp::endpoint ep):
        io_context_(ios), acceptor_(ios, ep)
    {
    }
};

/// State and socket for a single PMU TCP connection.
class pmu_tcp_session {
  public:
    /// Session index.
    int index;
    /// Connection state of a TCP PMU session.
    enum SessionState { accepting = 0, waiting = 1, sending = 2, halted = 3 };
    /// Current connection state.
    SessionState connectionState;
    /// TCP socket associated with the session.
    boost::asio::ip::tcp::socket socket_;
    // PMU not allowed to have multiple packets in flight at the same time
    /// Mutex permitting only one outstanding PMU transmission per session.
    std::mutex sendLock;

    /// Buffer for received command data.
    std::vector<unsigned char> recvBuffer;
    /// Initialize a TCP session using the supplied I/O context.
    pmu_tcp_session(boost::asio::io_context& ios): socket_(ios)
    {
        index = 0;
        recvBuffer.resize(65536);
        connectionState = accepting;
    }
    /// Release the transmission lock when an asynchronous send completes.
    void data_sent(const boost::system::error_code& error, std::size_t size) { sendLock.unlock(); }
};

// class for creating a virtual PMU server
/// Virtual PMU server supporting TCP or UDP communication.
class gridDynServer {
  public:
    /// IP transport protocol used by the server.
    enum IpProtocol { tcp = 1, udp = 2 };

    /// Server port number.
    int mPort;
    /// Selected IP transport protocol.
    IpProtocol mIpProtocol;

    /// PMU timestamp time base.
    int mTimeBase;

  protected:
    /// Virtual PMU identifier.
    int mVid;
    /// Number of currently connected sockets.
    int mCurrentConnections;  // the current number of connected sockets
    /// Maximum number of transmission sockets.
    int mMaxConnections;  // the maximum number of transmit sockets
                          // timing information

    /// Accumulated timing interval error.
    double mIntervalError;

    // PMU unit itself

    // thread for the send data loop
    /// Thread responsible for the data transmission loop.
    std::thread mSendThread;

    // network connection information
    /// UDP socket used by the server.
    pmu_udp_socket* mUdpSocket;
    /// Acceptor used for incoming TCP connections.
    pmu_tcp_acc* mTcpAcceptor;

    // boost::asio::io_context ioserve;
    /// Remote endpoint for received UDP traffic.
    boost::asio::ip::udp::endpoint mRemoteEndpointUdp;
    /// Remote destination for outgoing UDP frames.
    boost::asio::ip::udp::endpoint mRemoteEndpointUdpSend;
    /// Local UDP endpoint.
    boost::asio::ip::udp::endpoint mLocalEndpointUdp;

    /// Local TCP listening endpoint.
    boost::asio::ip::tcp::endpoint mLocalEndpointTcp;
    /// Mutex protecting the TCP session collection.
    std::mutex mSessionLock;
    /// Collection of currently active TCP sessions.
    std::vector<pmu_tcp_session*> mActiveTcpSessions;

    // command frame buffer
    /// Buffer for received command frames.
    std::vector<unsigned char> mRecvBuffer;

    // frame buffers for send data
    /// PMU data frame transmission buffer.
    std::vector<unsigned char> mDataFrame;
    /// PMU header frame transmission buffer.
    std::vector<unsigned char> mHeader;
    /// PMU configuration frame 1 buffer.
    std::vector<unsigned char> mCfg1;
    /// PMU configuration frame 2 buffer.
    std::vector<unsigned char> mCfg2;

  public:
    gridDynServer();
    ~gridDynServer();

    // threaded loop for transmitting data
    /// Run the threaded PMU data transmission loop.
    virtual void send_data();

    // function for responding to UDP requests
    /// Handle completion of an incoming UDP request.
    virtual void pmu_udp(const boost::system::error_code& error, std::size_t size);
    // function for responding to tcp requests
    /// Handle completion of an incoming TCP request for the supplied session.
    virtual void
        pmu_tcp(pmu_tcp_session* session, const boost::system::error_code& error, std::size_t size);
    // function for accepting TCP connection requests
    /// Handle completion of a TCP connection acceptance.
    virtual void tcp_accept(pmu_tcp_session* session, const boost::system::error_code& error);
    // hook for executing alternate command and control functions
    /// Process additional command and control functions.
    virtual void command_loop() {}

    // function for starting the PMU server
    /// Start the PMU server using the supplied I/O context.
    virtual void start_server(boost::asio::io_context& ios);
    // halt the server
    /// Stop the PMU server.
    virtual void stop_server();
    // initialize the server
    /// Initialize the PMU server.
    virtual void initialize();
    // returns the PMU id
    /// Return the PMU identifier.
    virtual int id() { return 0; }
    // helper function to set various parameters
    /// Set an integer-valued server parameter.
    virtual void set(std::string_view param, int val);
    /// Set a string-valued server parameter.
    virtual void set(std::string_view param, std::string_view val) { return; }
};
