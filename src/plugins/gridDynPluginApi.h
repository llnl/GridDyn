/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil;  eval: (c-set-offset 'innamespace 0); -*-
 */
/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <string>

/// Interface for GridDyn plug-in registration.
class gridDynPlugInApi {
  public:
    /// Return the plug-in name.
    virtual std::string name() const = 0;
    /// Load all registrations supplied by the plug-in.
    virtual void load() = 0;
    /// Load the specified section of the plug-in.
    virtual void load(const std::string& sectionName) = 0;

    virtual ~gridDynPlugInApi() {}
};
