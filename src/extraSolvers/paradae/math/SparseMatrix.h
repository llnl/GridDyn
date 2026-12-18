/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../math/VirtualMatrix.h"

namespace griddyn::paradae {
/// Square sparse matrix stored by column, with structural insertion and sparse solves.
class SparseMatrix: public Matrix {
    int nnz;
    int* rowptr;
    int* col;
    Real* data;
    void* numeric;

    Real& InsertVal(int i, int j, Real val);

  private:
    void operator=(const SparseMatrix& /*mat*/) {};

  public:
    SparseMatrix(): Matrix(), nnz(0), rowptr(NULL), col(NULL), data(NULL), numeric(NULL) {};
    /// Allocate a sparse matrix with the specified dimension and entry storage.
    SparseMatrix(int m_, int nnz_ = 0);
    /// Copy a sparse matrix, including its stored structure.
    SparseMatrix(const SparseMatrix& mat);
    virtual ~SparseMatrix();

    virtual void Clone(const VirtualMatrix& mat);
    /// Return writable access to an entry, inserting it if absent and invalidating the factors.
    virtual Real& operator()(int i, int j);
    /// Return the stored entry value, or zero if the entry is absent.
    virtual Real operator()(int i, int j) const;
    virtual void operator*=(Real alpha);
    /// Reset the sparse structure to an empty matrix. The fill value must be zero.
    virtual void Fill(Real fill_ = 0);
    /// Fill all stored entries while retaining their row and column positions.
    virtual void FillKeepingStruct(Real fill_ = 0);
    virtual void SetSubMat(int i, int j, const VirtualMatrix& mat, Real multcoeff = 1.0);

    virtual void AXPBY(Real alpha, Real beta, const VirtualMatrix& mat);
    virtual void MatMult(Vector& vec, bool transpose = false) const;
    virtual void Factorize();
    virtual void Solve(Vector& vec, bool transpose = false) const;
    virtual void ClearFacto();
    virtual void SetIJV(int m_, int nnz_, int* ival, int* jval, Real* vval);

    virtual void dump(std::ostream& output) const;
    /// Return the number of entries stored in the sparse structure.
    int GetNNZ() const { return nnz; };
    /// Return the row index of an entry in storage order.
    int GetRowIndex(int idx_nnz) const;
    /// Return the column index of an entry in storage order.
    int GetColIndex(int idx_nnz) const;
    /// Return the value of an entry in storage order.
    Real GetValue(int idx_nnz) const;
};
}  // namespace griddyn::paradae
