/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "zmqInterface.h"

#include "core/FactoryTemplates.hpp"
#include "core/ObjectFactory.hpp"
#include "zmqCommunicator.h"
#include <string>

namespace griddyn {
/// Register the ZeroMQ networking objects.
void loadZMQLibrary()
{
    static const bool loaded = []() {
        static const ChildClassFactory<zmqInterface::ZmqCommunicator, Communicator>
            zmqCommunicatorFactory(std::vector<std::string>{"zmq"});
        return true;
    }();
    (void)loaded;
}

}  // namespace griddyn
