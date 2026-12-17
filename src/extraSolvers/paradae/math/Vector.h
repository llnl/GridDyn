/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/def.h"
#include <cstring>
#include <iostream>
#include <string>

namespace griddyn::paradae {
/// Common operations on contiguous real vector storage.
class Vector {
  protected:
    /// Number of elements accessible through the vector.
    int m;
    /// Pointer to contiguous element storage.
    Real* data;

  public:
    Vector(): m(0), data(nullptr) {};
    virtual ~Vector() {};
    /// Set every entry to the fill value.
    void Fill(Real fill_ = 0);

    /// Read the entry at the zero-based index.
    Real operator()(int i) const;
    /// Return writable access to the entry at the zero-based index.
    Real& operator()(int i);
    /// Add the matching elements of the supplied vector in place.
    Vector& operator+=(const Vector& v);
    /// Subtract the matching elements of the supplied vector in place.
    Vector& operator-=(const Vector& v);
    /// Scale the elements in place.
    Vector& operator*=(Real alpha);
    /// Replace this vector with alpha times x plus beta times its current values.
    Vector& AXPBY(Real alpha, Real beta, const Vector& x);
    /// Copy the source elements into this vector's existing storage.
    void CopyData(const Vector& v);

    /// Return the Euclidean norm.
    Real Norm2() const;
    /// Return the largest absolute element value.
    Real NormInf() const;
    /// Return the number of elements.
    int GetM() const { return m; };
    /// Return the pointer to the underlying element storage.
    Real* GetData() const { return data; };

    /// Write the vector to standard output.
    void dump() const;
    /// Write the vector to the given stream.
    void dump(std::ostream& output) const;
    /// Write the vector to the named file.
    void dump(std::string filename) const;
};

std::ostream& operator<<(std::ostream& output, const Vector& vec);

}  // namespace griddyn::paradae
