/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "VirtualMatrix.h"

#define HAVE_LAPACK_CONFIG_H
#define LAPACK_COMPLEX_CPP

namespace griddyn::paradae {
/// Integer type used for LAPACK dimensions and pivot indices.
typedef int lapack_int;

/// Square dense matrix with LAPACK factorization and solve support.
class DenseMatrix: public Matrix {
  protected:
    /// Row-major storage for the matrix entries.
    Real* data;
    /// Working copy of the matrix used for factorization.
    Real* f_data;
    /// LAPACK pivot indices for the current factorization.
    lapack_int* f_ipiv;

  private:
    void operator=(const DenseMatrix& /*mat*/) {};

  public:
    DenseMatrix(): Matrix(), data(NULL), f_data(NULL), f_ipiv(NULL) {};
    /// Allocate a square matrix and initialize every entry to the fill value.
    DenseMatrix(int m_, Real fill_ = 0);
    /// Copy the matrix entries and any factorization storage.
    DenseMatrix(const DenseMatrix& mat);
    virtual ~DenseMatrix();

    virtual void Clone(const VirtualMatrix& mat);
    virtual Real& operator()(int i, int j);
    virtual Real operator()(int i, int j) const;
    virtual void operator*=(Real alpha);
    virtual void Fill(Real fill_ = 0);
    virtual void SetSubMat(int i, int j, const VirtualMatrix& mat, Real multcoeff = 1.0);

    virtual void AXPBY(Real alpha, Real beta, const VirtualMatrix& mat);
    virtual void MatMult(Vector& vec, bool transpose = false) const;
    virtual void Factorize();
    virtual void Solve(Vector& vec, bool transpose = false) const;
    virtual void ClearFacto();
    virtual void SetIJV(int m_, int nnz_, int* ival, int* jval, Real* vval);

    virtual void dump(std::ostream& output) const;
};
}  // namespace griddyn::paradae
