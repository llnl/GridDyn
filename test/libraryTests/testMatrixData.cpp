/*
 * LLNS Copyright Start
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * This work was performed under the auspices of the U.S. Department
 * of Energy by Lawrence Livermore National Laboratory in part under
 * Contract W-7405-Eng-48 and in part under Contract DE-AC52-07NA27344.
 * Produced at the Lawrence Livermore National Laboratory.
 * All rights reserved.
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// test case for CoreObject object

#include "../gtestHelper.h"
#include "griddyn/gridDynDefinitions.hpp"
#include "griddyn/solvers/SundialsMatrixData.h"
#include "utilities/MatrixDataCompact.hpp"
#include "utilities/MatrixDataFilter.hpp"
#include "utilities/MatrixDataOrdered.hpp"
#include "utilities/MatrixDataSparse.hpp"
#include "utilities/MatrixDataSparseSM.hpp"
#include "utilities/matrixOps.h"
#include <algorithm>
#include <array>
#include <gtest/gtest.h>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace {
class SundialsMatrixAdapterTests: public ::testing::Test {
  protected:
    SUNContext context = nullptr;
    using Matrix = std::unique_ptr<std::remove_pointer_t<SUNMatrix>, decltype(&SUNMatDestroy)>;

    void SetUp() override { ASSERT_EQ(SUNContext_Create(SUN_COMM_NULL, &context), 0); }
    void TearDown() override { SUNContext_Free(&context); }
};
}  // namespace

TEST_F(SundialsMatrixAdapterTests, SparseRowAndColumnIterationSkipsEmptyMajorIndices)
{
    using namespace griddyn::solvers;
    for (const auto ordering : {CSR_MAT, CSC_MAT}) {
        SCOPED_TRACE(ordering);
        const bool byRow = ordering == CSR_MAT;
        const index_t rows = byRow ? 4 : 3;
        const index_t columns = byRow ? 3 : 4;
        Matrix matrix(SUNSparseMatrix(rows, columns, 5, ordering, context), SUNMatDestroy);
        ASSERT_NE(matrix, nullptr);
        const std::array<sunindextype, 5> pointers{0, 0, 2, 2, 3};
        const std::array<sunindextype, 3> indices{0, 2, 1};
        std::copy(pointers.begin(), pointers.end(), SM_INDEXPTRS_S(matrix.get()));
        std::copy(indices.begin(), indices.end(), SM_INDEXVALS_S(matrix.get()));
        auto adapter = makeSundialsMatrixData(matrix.get());
        ASSERT_NE(adapter, nullptr);
        if (byRow) {
            auto* rowAdapter = dynamic_cast<SundialsMatrixDataSparseRow*>(adapter.get());
            ASSERT_NE(rowAdapter, nullptr);
            rowAdapter->setMatrix(matrix.get());
        } else {
            auto* columnAdapter = dynamic_cast<SundialsMatrixDataSparseColumn*>(adapter.get());
            ASSERT_NE(columnAdapter, nullptr);
            columnAdapter->setMatrix(matrix.get());
        }
        EXPECT_EQ(adapter->rowLimit(), rows);
        EXPECT_EQ(adapter->colLimit(), columns);
        EXPECT_EQ(adapter->size(), 3U);
        EXPECT_EQ(adapter->capacity(), 5U);
        const std::array<index_t, 3> major{1, 1, 3};
        const std::array<index_t, 3> minor{0, 2, 1};
        adapter->clear();
        for (index_t index = 0; index < 3; ++index) {
            const auto row = byRow ? major[index] : minor[index];
            const auto col = byRow ? minor[index] : major[index];
            adapter->assign(row, col, static_cast<double>(index + 1));
            adapter->assign(row, col, 0.5);
        }
        adapter->assign(0, 0, 99.0);
        EXPECT_DOUBLE_EQ(adapter->at(0, 0), 0.0);
        EXPECT_DOUBLE_EQ(adapter->at(rows, columns), 0.0);
        EXPECT_DOUBLE_EQ(adapter->at(-1, 0), 0.0);
        EXPECT_DOUBLE_EQ(adapter->at(0, -1), 0.0);
        adapter->start();
        for (index_t index = 0; index < 3; ++index) {
            const auto row = byRow ? major[index] : minor[index];
            const auto col = byRow ? minor[index] : major[index];
            const double expected = static_cast<double>(index + 1) + 0.5;
            EXPECT_DOUBLE_EQ(adapter->at(row, col), expected);
            const auto element = adapter->element(index);
            ASSERT_TRUE(adapter->moreData());
            const auto next = adapter->next();
            EXPECT_EQ(element.row, row);
            EXPECT_EQ(element.col, col);
            EXPECT_DOUBLE_EQ(element.data, expected);
            EXPECT_EQ(next.row, row);
            EXPECT_EQ(next.col, col);
            EXPECT_DOUBLE_EQ(next.data, expected);
        }
        EXPECT_FALSE(adapter->moreData());
        adapter->clear();
        EXPECT_EQ(adapter->size(), 3U);
        EXPECT_TRUE(std::equal(pointers.begin(), pointers.end(), SM_INDEXPTRS_S(matrix.get())));
        EXPECT_TRUE(std::equal(indices.begin(), indices.end(), SM_INDEXVALS_S(matrix.get())));
        EXPECT_DOUBLE_EQ(adapter->at(1, 1), 0.0);
    }
}

TEST_F(SundialsMatrixAdapterTests, RectangularDenseMatrixUsesColumnMajorStorage)
{
    using namespace griddyn::solvers;
    Matrix matrix(SUNDenseMatrix(2, 3, context), SUNMatDestroy);
    ASSERT_NE(matrix, nullptr);
    auto adapter = makeSundialsMatrixData(matrix.get());
    ASSERT_NE(adapter, nullptr);
    auto* dense = dynamic_cast<SundialsMatrixDataDense*>(adapter.get());
    ASSERT_NE(dense, nullptr);
    dense->setMatrix(matrix.get());
    EXPECT_EQ(adapter->size(), 6U);
    EXPECT_EQ(adapter->capacity(), 6U);
    adapter->clear();
    adapter->assign(1, 2, 4.0);
    adapter->assign(0, 1, 2.0);
    adapter->assign(1, 2, 1.0);
    EXPECT_DOUBLE_EQ(adapter->at(1, 2), 5.0);
    EXPECT_DOUBLE_EQ(adapter->at(0, 1), 2.0);
    adapter->start();
    for (index_t index = 0; index < 6; ++index) {
        const index_t row = index % 2;
        const index_t col = index / 2;
        ASSERT_TRUE(adapter->moreData());
        const auto element = adapter->next();
        EXPECT_EQ(element.row, row);
        EXPECT_EQ(element.col, col);
        EXPECT_DOUBLE_EQ(element.data, adapter->at(row, col));
    }
    EXPECT_FALSE(adapter->moreData());
    adapter->clear();
    EXPECT_DOUBLE_EQ(adapter->at(1, 2), 0.0);
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST(MatrixDataTests, BlockCompute)
{
    BlockCompute<2, SparseOrdering::COLUMN_ORDERED> bc1;
    bc1.setMaxIndex(0, 20);
    std::vector<index_t> colcnt(6, 0);
    for (index_t pp = 0; pp < 20; ++pp) {
        ++colcnt[bc1.blockIndexGen(0, pp)];
    }
    EXPECT_EQ(colcnt[0], 2);
    EXPECT_EQ(colcnt[1], 8);
    EXPECT_EQ(colcnt[2], 8);
    EXPECT_EQ(colcnt[3], 2);

    BlockCompute<2, SparseOrdering::ROW_ORDERED> bc2;
    bc2.setMaxIndex(20, 0);
    std::vector<index_t> colcnt2(6, 0);
    for (index_t pp = 0; pp < 20; ++pp) {
        ++colcnt2[bc2.blockIndexGen(pp, 0)];
    }
    EXPECT_EQ(colcnt2[0], 2);
    EXPECT_EQ(colcnt2[1], 8);
    EXPECT_EQ(colcnt2[2], 8);
    EXPECT_EQ(colcnt2[3], 2);
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST(MatrixDataTests, BlockCompute2)
{
    BlockCompute<3, SparseOrdering::COLUMN_ORDERED> bc1;
    bc1.setMaxIndex(7893, 7893);
    std::vector<index_t> colcnt(10, 0);
    for (index_t pp = 0; pp < 7893; ++pp) {
        ++colcnt[bc1.blockIndexGen(pp, pp)];
    }
    EXPECT_EQ(colcnt[0], 874);
    EXPECT_EQ(colcnt[1], 1024);
    EXPECT_EQ(colcnt[2], 1024);
    EXPECT_EQ(colcnt[3], 1024);
    EXPECT_EQ(colcnt[4], 1024);
    EXPECT_EQ(colcnt[5], 1024);
    EXPECT_EQ(colcnt[6], 1024);
    EXPECT_EQ(colcnt[7], 875);
    EXPECT_EQ(colcnt[8], 0);
}

TEST(MatrixDataTests, Keygen)
{
    auto key1 = KeyCompute<std::uint32_t, SparseOrdering::COLUMN_ORDERED>::keyGen(45, 1);
    EXPECT_EQ(key1, (1 << 16) + 45);
    auto key2 = KeyCompute<std::uint32_t, SparseOrdering::ROW_ORDERED>::keyGen(45, 1);
    EXPECT_EQ(key2, (45 << 16) + 1);

    KeyCompute<std::uint32_t, SparseOrdering::COLUMN_ORDERED> kc1;
    KeyCompute<std::uint32_t, SparseOrdering::ROW_ORDERED> kc2;
    EXPECT_EQ(kc1.row(key1), 45);
    EXPECT_EQ(kc1.col(key1), 1);
    EXPECT_EQ(kc2.row(key2), 45);
    EXPECT_EQ(kc2.col(key2), 1);

    auto key3 = KeyCompute<std::uint64_t, SparseOrdering::COLUMN_ORDERED>::keyGen(45, 1);
    EXPECT_EQ(key3, (static_cast<std::uint64_t>(1) << 32) + 45);
    auto key4 = KeyCompute<std::uint64_t, SparseOrdering::ROW_ORDERED>::keyGen(45, 1);
    EXPECT_EQ(key4, (static_cast<std::uint64_t>(45) << 32) + 1);

    KeyCompute<std::uint64_t, SparseOrdering::COLUMN_ORDERED> kc3;
    KeyCompute<std::uint64_t, SparseOrdering::ROW_ORDERED> kc4;
    EXPECT_EQ(kc3.row(key3), 45);
    EXPECT_EQ(kc3.col(key3), 1);
    EXPECT_EQ(kc4.row(key4), 45);
    EXPECT_EQ(kc4.col(key4), 1);
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST(MatrixDataTests, Matrix1)
{
    MatrixDataSparseSMB<4, std::uint64_t> bigMatrix;
    bigMatrix.setColLimit(1000000);
    bigMatrix.setRowLimit(1000000);
    bigMatrix.reserve(200000);

    // NOLINTNEXTLINE(bugprone-random-generator-seed,cert-msc32-c,cert-msc51-cpp)
    std::default_random_engine generator(12345);
    std::uniform_int_distribution<std::uint32_t> distribution(1, 999998);
    for (size_t pp = 0; pp < 199997; ++pp) {
        auto index1 = distribution(generator);
        auto index2 = distribution(generator);
        bigMatrix.assign(index1, index2, 1.0);
    }
    bigMatrix.assign(0, 0, 3.27);
    bigMatrix.assign(999999, 999999, 6.129);

    bigMatrix.compact();

    bigMatrix.start();

    auto entry = bigMatrix.next();
    EXPECT_EQ(entry.col, 0);
    EXPECT_EQ(entry.row, 0);
    EXPECT_DOUBLE_EQ(entry.data, 3.27);
    auto pcol = entry.col;
    for (index_t pp = 1; pp < bigMatrix.size(); ++pp) {
        entry = bigMatrix.next();
        if (entry.col < pcol) {
            EXPECT_LT(entry.col, pcol);
        }
        pcol = entry.col;
    }
    EXPECT_EQ(entry.col, 999999);
    EXPECT_EQ(entry.row, 999999);
    EXPECT_DOUBLE_EQ(entry.data, 6.129);
}

// NOLINTNEXTLINE(readability-function-cognitive-complexity)
TEST(MatrixDataTests, Matrix2)
{
    MatrixDataSparseSMB<3, std::uint64_t, double, SparseOrdering::ROW_ORDERED> bigMatrix;
    bigMatrix.setColLimit(1000000);
    bigMatrix.setRowLimit(1000000);
    bigMatrix.reserve(200000);

    // NOLINTNEXTLINE(bugprone-random-generator-seed,cert-msc32-c,cert-msc51-cpp)
    std::default_random_engine generator(12345);
    std::uniform_int_distribution<std::uint32_t> distribution(1, 999998);
    for (size_t pp = 0; pp < 199997; ++pp) {
        auto index1 = distribution(generator);
        auto index2 = distribution(generator);
        bigMatrix.assign(index1, index2, 1.0);
    }
    bigMatrix.assign(0, 0, 3.27);
    bigMatrix.assign(999999, 999999, 6.129);

    bigMatrix.compact();

    bigMatrix.start();

    auto entry = bigMatrix.next();
    EXPECT_EQ(entry.col, 0);
    EXPECT_EQ(entry.row, 0);
    EXPECT_DOUBLE_EQ(entry.data, 3.27);
    auto prow = entry.row;
    for (index_t pp = 1; pp < bigMatrix.size(); ++pp) {
        entry = bigMatrix.next();
        if (entry.row < prow) {
            EXPECT_LT(entry.row, prow);
        }
        prow = entry.row;
    }
    EXPECT_EQ(entry.col, 999999);
    EXPECT_EQ(entry.row, 999999);
    EXPECT_DOUBLE_EQ(entry.data, 6.129);
}

TEST(MatrixDataTests, SparseMatrix)
{
    MatrixDataSparse<double> testMatrix;
    testMatrix.reserve(100_cnt);
    EXPECT_GE(testMatrix.capacity(), 100_cnt);
    testMatrix.setColLimit(10);
    testMatrix.setRowLimit(10);
    testMatrix.assign(0, 0, 3.1);
    testMatrix.assign(6, 7, 2.1);
    testMatrix.assign(6, 7, 2.1);
    testMatrix.assign(3, 3, 5.1);

    testMatrix.compact();
    // should have compacted the two 6,7 element
    EXPECT_EQ(testMatrix.size(), 3_ind);

    auto itend = testMatrix.end();
    auto itbegin = testMatrix.begin();
    auto matrixEntry = *itbegin;
    EXPECT_NEAR(matrixEntry.data, 3.1, 1e-12);
    ++itbegin;
    matrixEntry = *itbegin;
    EXPECT_NEAR(matrixEntry.data, 5.1, 1e-12);
    auto it2 = itbegin++;
    matrixEntry = *itbegin;
    EXPECT_NEAR(matrixEntry.data, 4.2, 1e-12);
    EXPECT_NEAR((*it2).data, 5.1, 1e-12);
    ++itbegin;
    EXPECT_EQ(itbegin, itend);
}

namespace {
template<count_t Blocks>
void checkBlockedMatrixLookup()
{
    MatrixDataSparseSMB<Blocks> matrix(1);
    matrix.setRowLimit(16);
    matrix.setColLimit(16);
    matrix.reserve(32);
    EXPECT_GE(matrix.capacity(), 32_cnt);
    for (index_t row : {12, 0, 8, 4}) {
        matrix.assign(row, 2, 2.0 + row);
        matrix.assign(row, 6, 6.0 + row);
    }
    EXPECT_DOUBLE_EQ(matrix.at(8, 2), 10.0);
    EXPECT_DOUBLE_EQ(matrix.at(4, 4), 0.0);
    matrix.assign(8, 2, 1.0);
    matrix.compact();
    EXPECT_EQ(matrix.size(), 8_cnt);
    EXPECT_DOUBLE_EQ(matrix.at(8, 2), 11.0);
    EXPECT_DOUBLE_EQ(matrix.at(0, 0), 0.0);
    EXPECT_DOUBLE_EQ(matrix.at(15, 15), 0.0);
    matrix.start();
    for (index_t index = 0; index < matrix.size(); ++index) {
        ASSERT_TRUE(matrix.moreData());
        const auto entry = matrix.next();
        const auto indexed = matrix.element(index);
        EXPECT_EQ(entry.row, indexed.row);
        EXPECT_EQ(entry.col, indexed.col);
        EXPECT_DOUBLE_EQ(entry.data, indexed.data);
        EXPECT_DOUBLE_EQ(matrix.at(entry.row, entry.col), entry.data);
    }
    EXPECT_FALSE(matrix.moreData());
}
}  // namespace

TEST(MatrixDataTests, BlockedSparseMatrixLookupBeforeAndAfterCompaction)
{
    checkBlockedMatrixLookup<0>();
    checkBlockedMatrixLookup<1>();
    checkBlockedMatrixLookup<2>();
}

TEST(MatrixDataTests, SparseMatrixMultiply)
{
    MatrixDataSparse<double> testMatrix;
    testMatrix.setColLimit(10);
    testMatrix.setRowLimit(10);
    for (int ii = 0; ii < 10; ++ii) {
        testMatrix.assign(ii, ii, static_cast<double>(ii));
    }

    std::vector<double> values(10, 1.0);
    auto res = matrixDataMultiply(testMatrix, values.data());
    EXPECT_EQ(res.size(), 10U);

    int ecount = 0;
    for (int kk = 0; kk < 10; ++kk) {
        if (std::abs(res[kk] - static_cast<double>(kk)) > 0.000000001) {
            ++ecount;
        }
    }
    EXPECT_EQ(ecount, 0);
}

TEST(MatrixDataTests, SparseRowCountsAndVectorProductIncludeTheHighestStoredRow)
{
    MatrixDataSparse<double> matrix;
    matrix.setRowLimit(7);
    matrix.setColLimit(5);
    EXPECT_TRUE(matrix.columnCount().empty());
    EXPECT_TRUE(matrix.vectorMult({}).empty());

    matrix.assign(0, 0, 2.0);
    EXPECT_EQ(matrix.columnCount(), (std::vector<count_t>{1}));
    EXPECT_EQ(matrix.vectorMult({3.0}), (std::vector<double>{6.0}));
    matrix.clear();

    matrix.assign(4, 0, 2.0);
    matrix.assign(1, 4, 3.0);
    matrix.assign(4, 3, -2.0);
    matrix.assign(1, 0, 1.0);
    matrix.assign(4, 0, 1.0);
    const std::vector<double> values{2.0, 3.0, 4.0, 5.0, 6.0};
    const std::vector<double> expected{0.0, 20.0, 0.0, 0.0, -4.0};
    EXPECT_EQ(matrix.columnCount(), (std::vector<count_t>{0, 2, 0, 0, 3}));
    EXPECT_EQ(matrix.vectorMult(values), expected);
    matrix.sortIndex(SparseOrdering::COLUMN_ORDERED);
    EXPECT_EQ(matrix.columnCount(), (std::vector<count_t>{0, 2, 0, 0, 3}));
    EXPECT_EQ(matrix.vectorMult(values), expected);
    matrix.compact();
    EXPECT_EQ(matrix.columnCount(), (std::vector<count_t>{0, 2, 0, 0, 2}));
    EXPECT_EQ(matrix.vectorMult(values), expected);
    EXPECT_DOUBLE_EQ(matrix.at(4, 0), 3.0);
    EXPECT_THROW(matrix.vectorMult({2.0}), std::out_of_range);
}

TEST(MatrixDataTests, SparseMatrixTransforms)
{
    MatrixDataSparse<double> matrix;
    matrix.setRowLimit(6);
    matrix.setColLimit(6);
    matrix.assign(0, 0, 2.0);
    matrix.assign(0, 1, 3.0);
    matrix.assign(1, 2, 4.0);
    matrix.scale(2.0, 1, 1);
    matrix.scale(10.0, 5, 1);
    EXPECT_DOUBLE_EQ(matrix.at(0, 0), 2.0);
    EXPECT_DOUBLE_EQ(matrix.at(0, 1), 6.0);
    EXPECT_DOUBLE_EQ(matrix.at(1, 2), 4.0);

    matrix.scaleRow(0, 0.5);
    matrix.scaleCol(2, -1.0);
    matrix.translateRow(1, 2);
    matrix.translateCol(1, 3);
    EXPECT_DOUBLE_EQ(matrix.at(0, 0), 1.0);
    EXPECT_DOUBLE_EQ(matrix.at(0, 3), 3.0);
    EXPECT_DOUBLE_EQ(matrix.at(2, 2), -4.0);

    matrix.transpose();
    matrix.diagMultiply({2.0, 1.0, 3.0, 1.0, 1.0, 1.0});
    EXPECT_DOUBLE_EQ(matrix.at(0, 0), 2.0);
    EXPECT_DOUBLE_EQ(matrix.at(3, 0), 6.0);
    EXPECT_DOUBLE_EQ(matrix.at(2, 2), -12.0);

    matrix.filter(3);
    EXPECT_EQ(matrix.size(), 2_cnt);
    EXPECT_DOUBLE_EQ(matrix.at(3, 0), 0.0);
    matrix.setColLimit(2);
    matrix.filter();
    EXPECT_EQ(matrix.size(), 1_cnt);
    EXPECT_DOUBLE_EQ(matrix.at(0, 0), 2.0);
}

TEST(MatrixDataTests, SparseMatrixCopiesAndReplicatesColumns)
{
    MatrixDataSparse<double> source;
    source.setRowLimit(4);
    source.setColLimit(4);
    source.assign(0, 0, 2.0);
    source.assign(1, 0, 3.0);
    source.assign(1, 1, 5.0);

    MatrixDataSparse<double> replicated;
    replicated.setRowLimit(4);
    replicated.setColLimit(4);
    replicated.copyReplicate(source, 0, {2, 3}, {0.5, 2.0});
    EXPECT_EQ(replicated.size(), 5_cnt);
    EXPECT_DOUBLE_EQ(replicated.at(0, 2), 1.0);
    EXPECT_DOUBLE_EQ(replicated.at(0, 3), 4.0);
    EXPECT_DOUBLE_EQ(replicated.at(1, 2), 1.5);
    EXPECT_DOUBLE_EQ(replicated.at(1, 3), 6.0);
    EXPECT_DOUBLE_EQ(replicated.at(1, 1), 5.0);

    MatrixDataSparse<double> copied;
    copied.setRowLimit(4);
    copied.setColLimit(4);
    copied.copyTranslateRow(source, 0, 3);
    copied.copyTranslateCol(source, 1, 2);
    EXPECT_EQ(copied.size(), 2_cnt);
    EXPECT_DOUBLE_EQ(copied.at(3, 0), 2.0);
    EXPECT_DOUBLE_EQ(copied.at(1, 2), 5.0);
    copied.merge(source);
    EXPECT_EQ(copied.size(), 5_cnt);
    EXPECT_DOUBLE_EQ(copied.at(1, 0), 3.0);
}

TEST(MatrixDataTests, OrderedMatrixCombinesAndEnumeratesEntries)
{
    MatrixDataOrdered<SparseOrdering::ROW_ORDERED> ordered(3);
    ordered.setRowLimit(3);
    ordered.setColLimit(3);
    ordered.reserve(12);
    EXPECT_GE(ordered.capacity(), 12_cnt);
    ordered.assign(0, 0, 2.0);
    ordered.assign(0, 2, 1.0);
    ordered.assign(0, 0, 3.0);
    ordered.assign(1, 2, 4.0);
    ordered.assign(2, 1, 5.0);

    EXPECT_EQ(ordered.size(), 4_cnt);
    EXPECT_DOUBLE_EQ(ordered.at(0, 0), 5.0);
    EXPECT_DOUBLE_EQ(ordered.at(0, 1), 0.0);
    EXPECT_DOUBLE_EQ(ordered.at(2, 0), 0.0);
    EXPECT_DOUBLE_EQ(ordered.at(2, 1), 5.0);
    EXPECT_EQ(ordered.getSet(0), (std::vector<std::pair<index_t, double>>{{0, 5.0}, {2, 1.0}}));

    ordered.start();
    for (index_t index = 0; index < ordered.size(); ++index) {
        ASSERT_TRUE(ordered.moreData());
        const auto entry = ordered.next();
        const auto expected = ordered.element(index);
        EXPECT_EQ(entry.row, expected.row);
        EXPECT_EQ(entry.col, expected.col);
        EXPECT_DOUBLE_EQ(entry.data, expected.data);
        EXPECT_DOUBLE_EQ(ordered.at(entry.row, entry.col), entry.data);
    }
    EXPECT_FALSE(ordered.moreData());
    ordered.clear();
    EXPECT_EQ(ordered.size(), 0_cnt);
    EXPECT_DOUBLE_EQ(ordered.at(0, 0), 0.0);
}

TEST(MatrixDataTests, CompactMatrixAndRowFilter)
{
    MatrixDataCompact<3, 3> compact;
    EXPECT_EQ(compact.capacity(), 9_cnt);
    compact.assign(0, 1, 2.0);
    compact.assign(0, 1, 3.0);
    EXPECT_DOUBLE_EQ(compact.at(0, 1), 5.0);
    EXPECT_DOUBLE_EQ(compact.at(1, 0), 0.0);
    compact.start();
    for (index_t index = 0; index < compact.size(); ++index) {
        const auto entry = compact.next();
        const auto expected = compact.element(index);
        EXPECT_EQ(entry.row, expected.row);
        EXPECT_EQ(entry.col, expected.col);
        EXPECT_DOUBLE_EQ(entry.data, expected.data);
    }
    compact.clear();
    EXPECT_DOUBLE_EQ(compact.at(0, 1), 0.0);

    MatrixDataSparse<double> sparse;
    sparse.setRowLimit(5);
    sparse.setColLimit(5);
    MatrixDataFilter<double> filtered(sparse);
    filtered.addFilter(3);
    filtered.addFilter(1);
    filtered.addFilter(3);
    std::vector<index_t> additionalRows{4, 2};
    filtered.addFilter(additionalRows);
    filtered.reserve(100);
    EXPECT_GE(filtered.capacity(), 100_cnt);
    for (index_t row = 0; row < 5; ++row) {
        filtered.assign(row, 1, 2.0);
    }
    EXPECT_EQ(filtered.size(), 1_cnt);
    EXPECT_DOUBLE_EQ(filtered.at(0, 1), 2.0);
    EXPECT_DOUBLE_EQ(filtered.at(3, 1), 0.0);
    filtered.compact();
    filtered.start();
    ASSERT_TRUE(filtered.moreData());
    EXPECT_DOUBLE_EQ(filtered.next().data, 2.0);
    EXPECT_FALSE(filtered.moreData());
    filtered.clear();
    EXPECT_EQ(filtered.size(), 0_cnt);
}
