/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/def.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

namespace griddyn::paradae {
class Vector;

/// Square matrix interface shared by the time integrators and nonlinear solvers.
class VirtualMatrix {
  private:
    void operator=(const VirtualMatrix& /*mat*/) {};

  protected:
    /// Matrix dimension, or block count per axis for a block matrix.
    int m;
    /// Whether a factorization is available for solves.
    bool isfacto;
    /// Whether the factorization detected rank deficiency.
    bool isrankdef;

  public:
    VirtualMatrix(): m(0), isfacto(false), isrankdef(false) {};
    /// Initialize matrix metadata for the specified dimension.
    VirtualMatrix(int m_): m(m_), isfacto(false), isrankdef(false) {};
    /// Copy the matrix dimensions and factorization status.
    VirtualMatrix(const VirtualMatrix& mat):
        m(mat.m), isfacto(mat.isfacto), isrankdef(mat.isrankdef) {};
    virtual ~VirtualMatrix() {};

    /// Return writable access to the stored matrix dimension.
    inline int& GetM() { return m; };
    /// Return the matrix dimension.
    inline int GetM() const { return m; };
    /// Return writable access to the factorization status.
    inline bool& IsFacto() { return isfacto; };
    /// Check whether the matrix has been factorized.
    inline bool IsFacto() const { return isfacto; };
    /// Return writable access to the rank-deficient flag.
    inline bool& IsRankDeficient() { return isrankdef; };
    /// Check whether the matrix is marked rank deficient.
    inline bool IsRankDeficient() const { return isrankdef; };

    /// Replace this matrix with a copy of a compatible matrix.
    virtual void Clone(const VirtualMatrix& mat) = 0;
    /// Return writable access to an entry at a zero-based row and column.
    virtual Real& operator()(int i, int j) = 0;
    /// Return the value at a zero-based row and column.
    virtual Real operator()(int i, int j) const = 0;
    /// Scale the entries by the supplied multiplier.
    virtual void operator*=(Real alpha) = 0;
    /// Fill the matrix with a scalar value supported by its storage layout.
    virtual void Fill(Real fill_ = 0) = 0;
    /// Copy a scaled submatrix into the destination at the given starting row and column.
    virtual void SetSubMat(int i, int j, const VirtualMatrix& mat, Real multcoeff = 1.0) = 0;

    /// Set this matrix to alpha times the supplied matrix plus beta times the current entries.
    virtual void AXPBY(Real alpha, Real beta, const VirtualMatrix& mat) = 0;
    /// Replace the vector with the matrix-vector product, optionally using the transpose.
    virtual void MatMult(Vector& vec, bool transpose = false) const = 0;
    /// Build the factors needed for subsequent linear solves.
    virtual void Factorize() = 0;
    /// Replace the right-hand-side vector with the solution, optionally using the transpose.
    virtual void Solve(Vector& vec, bool transpose = false) const = 0;
    /// Discard the existing factorization.
    virtual void ClearFacto() = 0;

    /// Write the matrix to standard output.
    void dump() const { this->dump(std::cout); };
    /// Write the matrix to the named file.
    void dump(std::string filename) const;
    /// Write the matrix entries to the supplied stream.
    virtual void dump(std::ostream& output) const = 0;
};

std::ostream& operator<<(std::ostream& output, const VirtualMatrix& mat);

/// Square matrix that can be initialized from indexed entries.
class Matrix: public VirtualMatrix {
  private:
    void operator=(const Matrix& /*mat*/) {};

  public:
    Matrix(): VirtualMatrix() {};
    /// Initialize an indexed matrix of the given dimension.
    Matrix(int m_): VirtualMatrix(m_) {};
    /// Copy matrix metadata from an indexed matrix.
    Matrix(const Matrix& mat): VirtualMatrix(mat) {};
    virtual ~Matrix() {};
    /// Replace the matrix from arrays of zero-based row indices, column indices, and values.
    virtual void SetIJV(int n_, int nnz_, int* ival, int* jval, Real* vval) = 0;
};

}  // namespace griddyn::paradae
