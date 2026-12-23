/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "utilities/MatrixData.hpp"

#include <boost/numeric/ublas/matrix_sparse.hpp>

/** @brief class implementing an expandable sparse matrix based on the boost matrices geared for
 * Jacobian entries*/
template<class type>
class MatrixDataBoost: public MatrixData<type> {
  public:
    boost::numeric::ublas::mapped_matrix<type, boost::numeric::ublas::column_major>
        m;  //!< boost matrix to interface
  public:
    /** @brief constructor
    @param[in] R  number of rows
    @param[in] C  number of columns
    */
    MatrixDataBoost(count_t R, count_t C): MatrixData<type>(R, C), m(R, C) {}
    /**
     * function to clear the data
     */
    void clear() override { m.clear(); }
    /// Insert the supplied value at the specified matrix coordinate.
    void assign(index_t X, index_t Y, const type& num) override
    {
        m(X, Y) += num;
        // printf("insert [%d,%d]=%f\n", X, Y, num);
    }

    /// Return the number of stored nonzero entries.
    count_t size() const override { return static_cast<count_t>(m.nnz()); }
    count_t capacity() const override { return m.nnz_capacity(); }
    /**
     * @brief don't use this function
     */
    MatrixElement<type> element(index_t N) { return MatrixElement<type>(); }
    /**
     * @brief don't use this function
     */
    MatrixElement<type> start() override
    {
        return {MatrixData<type>::rowLim, MatrixData<type>::colLim, type(0)};
    }
    /**
     * @brief don't use this function
     */
    MatrixElement<type> next() override
    {
        return {MatrixData<type>::rowLim, MatrixData<type>::colLim, type(0)};
    }
    type at(index_t rowN, index_t colN) const override { return m(rowN, colN); }
    /// Return an iterator to the first stored entry.
    auto begin() const { return matriIteratorBoost(this, 0); }
    /// Return an iterator to the position after the last stored entry.
    auto end() const { return matriIteratorBoost(this, size()); }

  protected:
    /// Iterator over entries of the Boost-backed matrix.
    class MatrixIteratorBoost {
      public:
        /// Construct an iterator at the supplied entry index.
        explicit MatrixIteratorBoost(const MatrixDataBoost<type>* MatrixData, index_t start = 0)
        {
            if (start == 0) {
                cptr = mDB->m.begin1();
                if (cptr == mDB->m.end1()) {
                    return;
                }
                cptr2 = cptr.begin();
                cptr2end = cptr.end();
                while (cptr2 == cptr2end) {
                    ++cptr;
                    if (cptr == mDB->m.end1()) {
                        return;
                    }
                    cptr2 = cptr.begin();
                    cptr2end = cptr.end();
                }
            } else if (start == mDB->size()) {
                cptr = mDB->m.end1();
            }
        }

        /// Advance the iterator to the next entry.
        MatrixIteratorBoost& operator++() override
        {
            ++cptr2;
            if (cptr2 == cptr2end) {
                ++cptr;
                cptr2 = cptr.begin();
                cptr2end = cptr.end();
                while (cptr2 == cptr2end) {
                    ++cptr;
                    if (cptr == mDB->m.end1()) {
                        return;
                    }
                    cptr2 = cptr.begin();
                    cptr2end = cptr.end();
                }
            }
        }

        /// Return the matrix element at the current iterator position.
        virtual MatrixElement<type> operator*() const override
        {
            return {cptr2.index1(), cptr2.index2(), *cptr2};
        }

      private:
        MatrixDataBoost<type>* mDB = nullptr;
        decltype(mDB->m.begin1()) cptr;
        decltype(cptr->begin()) cptr2;
        decltype(cptr->end()) cptr2end;
    };
};
