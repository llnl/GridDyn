/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "Vector.h"

namespace griddyn::paradae {
/// Non-owning vector view. The caller keeps the underlying data alive.
class PVector: public Vector {
  public:
    PVector(): Vector() {};
    /// Alias the supplied vector's storage.
    PVector(const Vector& v);
    /// Copy a non-owning view of the same storage.
    PVector(const PVector&) = default;
    virtual ~PVector() {};
    /// Rebind this view to the supplied vector's storage.
    PVector& operator=(const Vector& v);
    /// Rebind this view to the storage referenced by another view.
    PVector& operator=(const PVector& v);
    /// Bind this view to a caller-provided contiguous array.
    void Set(int m_, Real* data_);
};
}  // namespace griddyn::paradae
