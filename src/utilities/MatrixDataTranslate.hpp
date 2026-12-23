/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "MatrixDataContainer.hpp"
#include <array>

/** @brief class implementation translation for another MatrixData object
 most functions are just simple forwarding to the underlying MatrixData object
except the assign and at operator which basically means the MatrixData can interact with a small
subset of a bigger MatrixData object though rowIndex, colIndex, and val will still return the
original values.  The intent of this class is not to replace the interactions with another it is to
act as a filter in cases where elements need to be added but the row needs a translation,  using it
outside that purpose could lead to issues
*/
template<int CT, class ValueT = double>
class MatrixDataTranslate: public MatrixDataContainer<ValueT> {
  private:
    std::array<index_t, CT> Trow;  //!< the vector of translations
  public:
    /** @brief constructor
     */
    MatrixDataTranslate() { Trow.fill(kNullLocation); }
    /// Construct an index-translating wrapper around the supplied matrix.
    explicit MatrixDataTranslate(MatrixData<ValueT>& input): MatrixDataContainer<ValueT>(input)
    {
        Trow.fill(kNullLocation);
    }
    /// Check whether the row maps to a valid underlying matrix index.
    inline bool isValidRow(index_t row) const
    {
#ifdef UNSIGNED_INDEXING
        return ((row < CT) && (Trow[row] < MatrixData<ValueT>::rowLimit()));
#else
        return ((row < CT) && (row >= 0) && (Trow[row] < MatrixData<ValueT>::rowLimit()));
#endif
    }
    /// Assign a value using the translated matrix indices.
    void assign(index_t row, index_t col, ValueT num) override
    {
        // for this to work the assignment must be from a small number to some other index
        // and we do automatic checking of the translation and if it isn't valid don't do the
        // assignment
        if (isValidRow(row)) {
            MatrixDataContainer<ValueT>::md->assign(Trow[row], col, num);
        }
    };

    ValueT at(index_t rowN, index_t colN) const override
    {
        if (isValidRow(rowN)) {
            return MatrixDataContainer<ValueT>::md->at(Trow[rowN], colN);
        }
        return ValueT(0);
    };

    /** set the translation array
    @param[in] input  the input row to translate
    @param[in] output the rowIndex to that input should be translated to
    */
    void setTranslation(index_t input, index_t output)
    {
        if ((input < CT) && (input >= 0)) {
            Trow[input] = output;
        }
    }
};
