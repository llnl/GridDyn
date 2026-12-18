/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "def.h"
#include <cstring>
#include <map>
#include <mpi.h>
#include <string>

namespace griddyn::paradae {
class SVector;

/// String-based solver configuration with typed accessors and an MPI communicator.
class MapParam: public std::map<std::string, std::string> {
    MPI_Comm comm;
    int mpi_rank;

  public:
    MapParam() { mpi_rank = 0; };
    /// Construct a parameter map for the given communicator.
    MapParam(MPI_Comm comm_);
    /// Load named parameter values from a configuration file.
    void ReadFile(const std::string& filename);
    /// Convert a parameter to the scalar type, or return the default when the key is absent.
    Real GetRealParam(std::string key, Real default_val = -1.) const;
    /// Read an integer parameter, or return the default when the key is absent.
    int GetIntParam(std::string key, int default_val = -1) const;
    /// Return a string parameter, or the supplied default when the key is absent.
    std::string GetStrParam(std::string key, std::string default_val = "") const;
    /// Read a Boolean parameter, or return the default when the key is absent.
    bool GetBoolParam(std::string key, bool default_val = false) const;
    /// Parse a vector parameter, or return the default when the key is absent.
    SVector GetVectorParam(std::string key, SVector default_val) const;
    /// Return the local rank in the configured communicator.
    int GetMpiRank() const { return mpi_rank; };
};
}  // namespace griddyn::paradae
