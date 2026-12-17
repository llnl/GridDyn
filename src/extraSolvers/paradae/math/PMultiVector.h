/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "PVector.h"

namespace griddyn::paradae {
class SMultiVector;
class SVector;

/// Non-owning view of a contiguous sequence of equal-length vectors.
class PMultiVector: public PVector {
    int nx;
    int ns;

  public:
    PMultiVector(): PVector(), nx(1), ns(0) {};
    /// View the storage and shape of the supplied owning multivector.
    PMultiVector(const SMultiVector& v);
    /// Interpret contiguous vector storage as the requested number and length of subvectors.
    PMultiVector(const Vector& v, int ns_, int nx_);
    /// Copy the shape and backing pointer of another view.
    PMultiVector(const PMultiVector&) = default;
    virtual ~PMultiVector() {};
    /// Rebind the view to the supplied multivector.
    PMultiVector& operator=(const SMultiVector& v);
    /// Copy the shape and backing pointer of another view into this view.
    PMultiVector& operator=(const PMultiVector& v);
    /// Bind the output view to the selected subvector.
    void GetPVector(int i, PVector& v) const;
    /// Copy the selected subvector into owning storage.
    void GetSVector(int i, SVector& v) const;
    /// Return the number of elements in each subvector.
    int GetXSize() const { return nx; };
    /// Return the number of subvectors in the view.
    int GetSSize() const { return ns; };
};
}  // namespace griddyn::paradae
