/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <utility>

/** @brief enumeration specifying sparse ordering patterns*/
enum class SparseOrdering {
    ROW_ORDERED = 0,
    COLUMN_ORDERED = 1,
};

// default to row major ordering
/** class to reorder row and column into primary and secondary indices
 */
template<class Y, SparseOrdering M>
class KeyOrder {
  public:
    /// Return the primary row index for row-ordered storage.
    static Y primary(Y rowIndex, Y /*colIndex*/) { return rowIndex; }
    /// Return the secondary column index for row-ordered storage.
    static Y secondary(Y /*rowIndex*/, Y colIndex) { return colIndex; }
    /// Return the indices in row-major ordering.
    static std::pair<Y, Y> order(Y row, Y col) { return std::make_pair(row, col); }
};

/// Index ordering for column-major storage.
template<class Y>
class KeyOrder<Y, SparseOrdering::COLUMN_ORDERED> {
  public:
    /// Return the primary column index for column-ordered storage.
    static Y primary(Y /*rowIndex*/, Y colIndex) { return colIndex; }
    /// Return the secondary row index for column-ordered storage.
    static Y secondary(Y rowIndex, Y /*colIndex*/) { return rowIndex; }
    /// Return the indices in column-major ordering.
    static std::pair<Y, Y> order(Y row, Y col) { return std::make_pair(col, row); }
};
