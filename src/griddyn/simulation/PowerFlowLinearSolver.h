/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "griddyn/gridDynDefinitions.hpp"
#include "griddyn/griddyn-config.h"
#include "utilities/MatrixDataSparse.hpp"
#include <nvector/nvector_serial.h>
#include <sunlinsol/sunlinsol_dense.h>
#include <sunmatrix/sunmatrix_dense.h>

#ifdef GRIDDYN_ENABLE_KLU
#    include <sunlinsol/sunlinsol_klu.h>
#    include <sunmatrix/sunmatrix_sparse.h>
#endif

#include <algorithm>
#include <cmath>
#include <vector>

namespace griddyn {

/** Owns a power-flow Jacobian factorization and reuses it for successive right-hand sides. */
class PowerFlowLinearSolver {
  public:
    /// Construct a power-flow linear solver for the specified system dimension.
    PowerFlowLinearSolver(index_t size, [[maybe_unused]] bool dense): mDimension(size)
    {
#ifdef GRIDDYN_ENABLE_KLU
        mDense = dense;
#endif
        if (SUNContext_Create(SUN_COMM_NULL, &mContext) == 0) {
            mRhs = N_VNew_Serial(mDimension, mContext);
            mSolution = N_VNew_Serial(mDimension, mContext);
        }
    }

    ~PowerFlowLinearSolver()
    {
        if (mSolver != nullptr) {
            SUNLinSolFree(mSolver);
        }
        if (mMatrix != nullptr) {
            SUNMatDestroy(mMatrix);
        }
        if (mSolution != nullptr) {
            N_VDestroy(mSolution);
        }
        if (mRhs != nullptr) {
            N_VDestroy(mRhs);
        }
        if (mContext != nullptr) {
            SUNContext_Free(&mContext);
        }
    }

    PowerFlowLinearSolver(const PowerFlowLinearSolver&) = delete;
    PowerFlowLinearSolver& operator=(const PowerFlowLinearSolver&) = delete;

    /// Build the numeric factorization from the supplied sparse matrix entries.
    bool factor(MatrixDataSparse<>& entries)
    {
        const bool valid = std::ranges::all_of(entries, [this](const auto& entry) {
            return entry.row < mDimension && entry.col < mDimension && std::isfinite(entry.data);
        });
        mFactored = valid && mRhs != nullptr && mSolution != nullptr && assemble(entries) &&
            SUNLinSolSetup(mSolver, mMatrix) == SUN_SUCCESS;
        return mFactored;
    }

    /// Solve the factored linear system in place, replacing the right-hand side with the solution.
    bool solve(std::vector<double>& values)
    {
        if (!mFactored || values.size() != static_cast<std::size_t>(mDimension)) {
            return false;
        }
        std::copy(values.begin(), values.end(), N_VGetArrayPointer(mRhs));
        if (SUNLinSolSolve(mSolver, mMatrix, mSolution, mRhs, 0.0) != SUN_SUCCESS) {
            return false;
        }
        std::copy_n(N_VGetArrayPointer(mSolution), mDimension, values.begin());
        return std::ranges::all_of(values, [](double value) { return std::isfinite(value); });
    }

  private:
    bool assemble(MatrixDataSparse<>& entries)
    {
#ifdef GRIDDYN_ENABLE_KLU
        if (!mDense) {
            return assembleSparse(entries);
        }
#endif
        if (mMatrix == nullptr) {
            mMatrix = SUNDenseMatrix(mDimension, mDimension, mContext);
            if (mMatrix == nullptr) {
                return false;
            }
            mSolver = SUNLinSol_Dense(mSolution, mMatrix, mContext);
            if (mSolver == nullptr || SUNLinSolInitialize(mSolver) != 0) {
                return false;
            }
        }
        if (mSolver == nullptr || SUNMatZero(mMatrix) != 0) {
            return false;
        }
        for (const auto& entry : entries) {
            SM_ELEMENT_D(mMatrix, entry.row, entry.col) += entry.data;
        }
        return true;
    }

#ifdef GRIDDYN_ENABLE_KLU
    bool assembleSparse(MatrixDataSparse<>& entries)
    {
        entries.sortIndex(SparseOrdering::COLUMN_ORDERED);
        entries.compact();
        if (mMatrix == nullptr) {
            mMatrix = SUNSparseMatrix(mDimension, mDimension, entries.size(), CSC_MAT, mContext);
            if (mMatrix == nullptr) {
                return false;
            }
            mSolver = SUNLinSol_KLU(mSolution, mMatrix, mContext);
            if (mSolver == nullptr || SUNLinSolInitialize(mSolver) != 0) {
                return false;
            }
            SUNLinSol_KLUGetCommon(mSolver)->halt_if_singular = 1;
        } else {
            if (mSolver == nullptr ||
                (entries.size() > SM_NNZ_S(mMatrix) &&
                 SUNSparseMatrix_Reallocate(mMatrix, entries.size()) != 0) ||
                SUNLinSol_KLUReInit(mSolver, mMatrix, entries.size(), SUNKLU_REINIT_PARTIAL) != 0) {
                return false;
            }
        }
        index_t position = 0;
        index_t column = 0;
        SM_INDEXPTRS_S(mMatrix)[0] = 0;
        for (const auto& entry : entries) {
            while (column < entry.col) {
                SM_INDEXPTRS_S(mMatrix)[++column] = position;
            }
            SM_INDEXVALS_S(mMatrix)[position] = entry.row;
            SM_DATA_S(mMatrix)[position++] = entry.data;
        }
        while (column < mDimension) {
            SM_INDEXPTRS_S(mMatrix)[++column] = position;
        }
        return true;
    }

    bool mDense = false;
#endif
    bool mFactored = false;
    index_t mDimension;
    SUNContext mContext = nullptr;
    SUNMatrix mMatrix = nullptr;
    SUNLinearSolver mSolver = nullptr;
    N_Vector mRhs = nullptr;
    N_Vector mSolution = nullptr;
};

}  // namespace griddyn
