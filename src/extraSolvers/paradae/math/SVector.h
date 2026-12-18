/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "Vector.h"

namespace griddyn::paradae {
class PVector;

/// Owning vector with resizable contiguous storage.
class SVector: public Vector {
  public:
    SVector(): Vector() {};
    /// Allocate a vector and initialize its elements to the fill value.
    SVector(int m_, Real fill_ = 0);
    /// Copy an owning vector into independent storage.
    SVector(const SVector& v): SVector((Vector)v) {};
    /// Copy elements from a vector into independent storage.
    SVector(const Vector& v);
    virtual ~SVector();
    /// Release the allocated data and reset the vector size.
    void Free();
    /// Set the vector size and fill all elements with the given value.
    void Resize(int m_, Real fill_ = 0);
    /// Append a scalar to the end of the vector.
    void Append(Real alpha);
    /// Compare two vectors element by element.
    bool operator==(const SVector& v) const;
    /// Replace this vector with a copy of the supplied owning vector.
    SVector& operator=(const SVector& v);
    /// Copy a view's elements into this vector's own storage.
    SVector& operator=(const PVector& v);

    /// Construct a vector of random values in the specified interval.
    static SVector Rand(int n, Real a = 0, Real b = 1);
};
}  // namespace griddyn::paradae
