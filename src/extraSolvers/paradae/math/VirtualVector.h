/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/def.h"

namespace griddyn::paradae {
class Vector;

/// Interface for vector storage with indexed subvector access.
class VirtualVector {
  public:
    /// Return the number of scalar elements.
    virtual int GetM() const = 0;
    /// Return a pointer to the underlying storage.
    virtual Real* GetData() = 0;
    virtual ~VirtualVector() {};
    /// Copy the supplied vector into the storage starting at the given offset.
    virtual void SetSubVec(int i, const Vector& vec) = 0;
    /// Return the subvector at the given offset and length.
    virtual Vector GetSubVec(int i, int l) const = 0;
};
}  // namespace griddyn::paradae
