/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../math/SparseMatrix.h"
#include "utilities/MatrixData.hpp"

namespace griddyn::paradae {
/// Adapt a ParaDAE sparse matrix to GridDyn's Jacobian assembly interface.
class paradaeArrayData: public MatrixData<double> {
  private:
    SparseMatrix* J = nullptr;

  public:
    paradaeArrayData() {};
    /// Wrap the supplied sparse matrix for GridDyn matrix operations.
    paradaeArrayData(SparseMatrix* mat);

    void clear();
    void assign(index_t X, index_t Y, double num);
    /// Rebind the adapter to a different sparse matrix.
    void setMatrix(SparseMatrix* mat);
    /// Return the number of entries in sparse storage.
    count_t size() const;
    count_t capacity() const;
    /// Return the row of an entry in sparse storage order.
    index_t rowIndex(index_t N) const;
    /// Return the column of an entry in sparse storage order.
    index_t colIndex(index_t N) const;
    /// Return the value of an entry in sparse storage order.
    double val(index_t N) const;
    double at(index_t rowN, index_t colN) const;
    MatrixElement<double> element(index_t N) const;
};
}  // namespace griddyn::paradae
