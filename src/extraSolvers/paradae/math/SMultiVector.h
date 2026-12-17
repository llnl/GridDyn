/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "SVector.h"

namespace griddyn::paradae {
class PVector;

/// Owning contiguous sequence of equal-length vectors with history rotation operations.
class SMultiVector: public SVector {
    int nx;
    int ns;

  public:
    SMultiVector(): SVector(), nx(1), ns(0) {};
    /// Allocate the specified number of subvectors and fill each element.
    SMultiVector(int ns_, int nx_, Real fill_ = 0);
    /// Copy the shape and elements of another multivector.
    SMultiVector(const SMultiVector& mv);
    /// Copy a vector into a multivector containing a single subvector.
    SMultiVector(const Vector& v);
    virtual ~SMultiVector() {};
    /// Release the elements and reset the subvector count.
    void Free();
    /// Resize storage for the requested number and length of subvectors.
    void Resize(int ns_, int nx_, Real fill_ = 0);
    /// Copy the shape and elements of another multivector.
    SMultiVector& operator=(const SMultiVector& v);
    /// Replace the contents with a single copied subvector.
    SMultiVector& operator=(const Vector& v);
    /// Bind the output as a view of the selected subvector.
    void GetPVector(int i, PVector& v) const;
    /// Copy the selected subvector into the supplied owning vector.
    void GetSVector(int i, SVector& v) const;
    /// Insert a copied subvector at the beginning and grow the sequence.
    void PushFront(const SVector& v);
    /// Append a copied subvector and grow the sequence.
    void PushBack(const SVector& v);
    /// Append a value to a sequence of one-element subvectors.
    void PushBack(Real v);
    /// Convert an integer to the scalar type and append it to a one-element sequence.
    void PushBack(int v) { PushBack(Real(v)); };
    /// Remove the first subvector and copy it into the supplied vector.
    void PopFront(SVector& v);
    /// Remove the last subvector and copy it into the supplied vector.
    void PopBack(SVector& v);
    /// Remove the first subvector.
    void PopFront();
    /// Remove the last subvector.
    void PopBack();
    /// Insert a subvector at the front and discard the last entry, preserving history depth.
    void PushAndPop(const SVector& v);
    /// Insert a scalar at the front of a one-element history and discard the final entry.
    void PushAndPop(Real v);
    /// Convert the integer to the scalar type and insert it into the fixed-length history.
    void PushAndPop(int v) { PushAndPop(Real(v)); };
    /// Return the number of elements in each subvector.
    int GetXSize() const { return nx; };
    /// Return the number of subvectors in the sequence.
    int GetSSize() const { return ns; };
};
}  // namespace griddyn::paradae
