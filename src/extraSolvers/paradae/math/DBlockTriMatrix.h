/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "DenseMatrix.h"
#include "SparseMatrix.h"
#include "VirtualMatrix.h"

namespace griddyn::paradae {
/// Block lower-triangular matrix with independently stored diagonal blocks.
class DBlockTriMatrix: public VirtualMatrix {
  protected:
    /// Square blocks on the diagonal, one per block row.
    Matrix** diag;
    /// Blocks strictly below the diagonal in block row order.
    Matrix** data;
    /// Number of scalar rows and columns in each block.
    int s;
    /// Number of strictly lower-triangular blocks.
    int nb_blocks;
    /// Whether each block uses dense storage.
    bool isdense;

  private:
    void operator=(const DBlockTriMatrix& /*mat*/) {};

  public:
    DBlockTriMatrix(): VirtualMatrix(), diag(NULL), data(NULL) {};
    /// Allocate dense or sparse blocks for the requested block count and dimension.
    DBlockTriMatrix(int m_, int s_, bool isdense_ = true);
    /// Copy the blocks and storage of another lower-triangular matrix.
    DBlockTriMatrix(const DBlockTriMatrix& mat);
    virtual ~DBlockTriMatrix();

    virtual void Clone(const VirtualMatrix& mat);
    virtual Real& operator()(int i, int j);
    virtual Real operator()(int i, int j) const;
    virtual void operator*=(Real alpha);
    virtual void Fill(Real fill_ = 0);
    /// Set a scaled block starting at block-aligned scalar row and column indices.
    virtual void SetSubMat(int i, int j, const VirtualMatrix& mat, Real multcoeff = 1.0);

    virtual void AXPBY(Real alpha, Real beta, const VirtualMatrix& mat);
    virtual void MatMult(Vector& vec, bool transpose = false) const;
    virtual void Factorize();
    virtual void Solve(Vector& vec, bool transpose = false) const;
    virtual void ClearFacto();

    virtual void dump(std::ostream& output) const;
};
}  // namespace griddyn::paradae
