#ifndef __CORE_SOLVER_BLOCK_CHOLESKY_H__
#define __CORE_SOLVER_BLOCK_CHOLESKY_H__

#include <algorithm>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Sparse>

#include "core/types/common.h"
#include "core/base/assert.h"

// 块稀疏 Cholesky（left-looking），块大小固定为 B。
// 因子图里每个变量就是一个 B 维块，按块消元可以把索引开销摊薄到 1/B，
// 块内核用 Eigen 的固定大小矩阵，缓存也友好。
//
// 输入 H 只需要给出下三角（对角块也是下三角），这点和 SparseCholeskySolver 一致。
template <int B>
class BlockCholesky
{
public:
    using Block = Eigen::Matrix<double, B, B>;
    using BlockVector = Eigen::Matrix<double, B, 1>;

    // 符号分析：块排序（AMD）、填充计算、行/列索引。
    void analyze(const core::SparseMatrix &H, int dim)
    {
        GRAPH_ASSERT(dim % B == 0);
        m_num_blocks = dim / B;

        // 块级邻接，只给下三角（Eigen 的 AMDOrdering 内部会算 A + A^T，
        // 直接给对称矩阵反而会让 AMD 退化成恒等置换）；
        // 对角块要显式放进去，否则 AMD 的度算不对。
        std::vector<Eigen::Triplet<double>> trips;
        for (int b = 0; b < m_num_blocks; ++b)
            trips.emplace_back(b, b, 1.0);
        for (int k = 0; k < H.outerSize(); ++k)
        {
            for (core::SparseMatrix::InnerIterator it(H, k); it; ++it)
            {
                const int bi = it.row() / B;
                const int bj = it.col() / B;
                if (bi > bj)
                    trips.emplace_back(bi, bj, 1.0);
                else if (bj > bi)
                    trips.emplace_back(bj, bi, 1.0);
            }
        }
        core::SparseMatrix adjacency(m_num_blocks, m_num_blocks);
        adjacency.setFromTriplets(trips.begin(), trips.end());
        Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, int> permutation;
        Eigen::AMDOrdering<int> ordering;
        ordering(adjacency, permutation);
        m_perm.assign(permutation.indices().data(), permutation.indices().data() + m_num_blocks);

        // 把 H 的结构按块顺序搬过来
        std::vector<int> inverse(m_num_blocks);
        for (int i = 0; i < m_num_blocks; ++i)
            inverse[m_perm[i]] = i;

        m_column_rows.assign(m_num_blocks, {});
        for (int k = 0; k < H.outerSize(); ++k)
        {
            for (core::SparseMatrix::InnerIterator it(H, k); it; ++it)
            {
                const int i = inverse[it.row() / B];
                const int j = inverse[it.col() / B];
                if (i > j)
                    m_column_rows[j].push_back(i);
                else if (j > i)
                    m_column_rows[i].push_back(j);
            }
        }
        for (int j = 0; j < m_num_blocks; ++j)
        {
            auto &rows = m_column_rows[j];
            std::sort(rows.begin(), rows.end());
            rows.erase(std::unique(rows.begin(), rows.end()), rows.end());
        }

        // 符号消元：列 j 的填充 = A(:,j) ∪ ∪_{k in row_cols[j]} col_rows[k]
        m_row_cols.assign(m_num_blocks, {});
        for (int j = 0; j < m_num_blocks; ++j)
        {
            std::vector<int> merged;
            for (int k : m_row_cols[j])
            {
                for (int i : m_column_rows[k])
                {
                    if (i > j)
                        merged.push_back(i);
                }
            }
            auto &rows = m_column_rows[j];
            rows.insert(rows.end(), merged.begin(), merged.end());
            std::sort(rows.begin(), rows.end());
            rows.erase(std::unique(rows.begin(), rows.end()), rows.end());
            for (int i : rows)
                m_row_cols[i].push_back(j);
        }
        for (int i = 0; i < m_num_blocks; ++i)
            std::sort(m_row_cols[i].begin(), m_row_cols[i].end());

        // row_pos[i][t] = row_cols[i][t] 在对应列里的位置
        m_row_pos.assign(m_num_blocks, {});
        for (int i = 0; i < m_num_blocks; ++i)
        {
            m_row_pos[i].resize(m_row_cols[i].size());
            for (size_t t = 0; t < m_row_cols[i].size(); ++t)
            {
                const int k = m_row_cols[i][t];
                const auto it =
                    std::lower_bound(m_column_rows[k].begin(), m_column_rows[k].end(), i);
                m_row_pos[i][t] = static_cast<int>(it - m_column_rows[k].begin());
            }
        }

        m_lower.assign(m_num_blocks, {});
        for (int j = 0; j < m_num_blocks; ++j)
            m_lower[j].assign(m_column_rows[j].size(), Block::Zero());
        m_diagonal.assign(m_num_blocks, Block::Zero());
        m_position.assign(m_num_blocks, -1);
    }

    // 数值分解。
    bool factorize(const core::SparseMatrix &H)
    {
        std::vector<int> inverse(m_num_blocks);
        for (int i = 0; i < m_num_blocks; ++i)
            inverse[m_perm[i]] = i;

        // 按块顺序抽出下三角
        std::vector<std::vector<Block>> lower_values(m_num_blocks);
        for (int j = 0; j < m_num_blocks; ++j)
            lower_values[j].assign(m_column_rows[j].size(), Block::Zero());
        m_diagonal.assign(m_num_blocks, Block::Zero());

        for (int k = 0; k < H.outerSize(); ++k)
        {
            for (core::SparseMatrix::InnerIterator it(H, k); it; ++it)
            {
                const int i = inverse[it.row() / B];
                const int j = inverse[it.col() / B];
                const int r = it.row() % B;
                const int c = it.col() % B;
                if (i == j)
                {
                    // 对角块只存了下三角，补上镜像
                    m_diagonal[j](r, c) = it.value();
                    m_diagonal[j](c, r) = it.value();
                }
                else if (i > j)
                {
                    const auto pos =
                        std::lower_bound(m_column_rows[j].begin(), m_column_rows[j].end(), i);
                    lower_values[j][pos - m_column_rows[j].begin()](r, c) = it.value();
                }
                else
                {
                    // 置换后落到上三角的块，转置进下三角
                    const auto pos =
                        std::lower_bound(m_column_rows[i].begin(), m_column_rows[i].end(), j);
                    lower_values[i][pos - m_column_rows[i].begin()](c, r) = it.value();
                }
            }
        }

        // left-looking 分解
        for (int j = 0; j < m_num_blocks; ++j)
        {
            for (size_t p = 0; p < m_column_rows[j].size(); ++p)
                m_position[m_column_rows[j][p]] = static_cast<int>(p);

            Block diagonal = m_diagonal[j];
            std::vector<Block> column = lower_values[j];
            for (size_t t = 0; t < m_row_cols[j].size(); ++t)
            {
                const int k = m_row_cols[j][t];
                const Block l_jk = m_lower[k][m_row_pos[j][t]];
                diagonal.noalias() -= l_jk * l_jk.transpose();

                const std::vector<int> &rows = m_column_rows[k];
                const int start = static_cast<int>(
                    std::upper_bound(rows.begin(), rows.end(), j) - rows.begin());
                for (size_t u = start; u < rows.size(); ++u)
                {
                    const int i = rows[u];
                    GRAPH_ASSERT(m_position[i] >= 0);
                    column[m_position[i]].noalias() -= m_lower[k][u] * l_jk.transpose();
                }
            }

            const Eigen::LLT<Block> llt(diagonal);
            if (llt.info() != Eigen::Success)
                return false;
            const Block l_diagonal = llt.matrixL();
            m_diagonal[j] = l_diagonal;
            const Block inverse_transpose =
                l_diagonal.transpose().template triangularView<Eigen::Upper>().solve(Block::Identity());
            for (size_t p = 0; p < column.size(); ++p)
                m_lower[j][p].noalias() = column[p] * inverse_transpose;

            for (size_t p = 0; p < m_column_rows[j].size(); ++p)
                m_position[m_column_rows[j][p]] = -1;
        }
        return true;
    }

    core::ErrorVector solve(const core::ErrorVector &b) const
    {
        core::ErrorVector y(m_num_blocks * B);
        for (int i = 0; i < m_num_blocks; ++i)
            y.segment<B>(i * B) = b.segment<B>(m_perm[i] * B);

        // 前代: L y = P b
        for (int j = 0; j < m_num_blocks; ++j)
        {
            const BlockVector yj =
                m_diagonal[j].template triangularView<Eigen::Lower>().solve(y.segment<B>(j * B));
            y.segment<B>(j * B) = yj;
            for (size_t p = 0; p < m_column_rows[j].size(); ++p)
                y.segment<B>(m_column_rows[j][p] * B) -= m_lower[j][p] * yj;
        }

        // 回代: L^T x = y
        core::ErrorVector x = core::ErrorVector::Zero(m_num_blocks * B);
        for (int j = m_num_blocks - 1; j >= 0; --j)
        {
            for (size_t p = 0; p < m_column_rows[j].size(); ++p)
                y.segment<B>(j * B) -=
                    m_lower[j][p].transpose() * x.segment<B>(m_column_rows[j][p] * B);
            x.segment<B>(j * B) =
                m_diagonal[j].transpose().template triangularView<Eigen::Upper>().solve(y.segment<B>(j * B));
        }

        // 逆置换
        core::ErrorVector result(m_num_blocks * B);
        for (int i = 0; i < m_num_blocks; ++i)
            result.segment<B>(m_perm[i] * B) = x.segment<B>(i * B);
        return result;
    }

    int NumBlocks() const { return m_num_blocks; }

    // 因子 L 的非零元素个数（含对角），用于性能分析。
    long FactorNonZeros() const
    {
        long blocks = 0;
        for (const auto &column : m_column_rows)
            blocks += static_cast<long>(column.size());
        return blocks * B * B + static_cast<long>(m_num_blocks) * B;
    }

private:
    int m_num_blocks = 0;
    std::vector<int> m_perm;
    std::vector<std::vector<int>> m_column_rows; // 列 j 的严格下三角行（升序）
    std::vector<std::vector<int>> m_row_cols;    // 行 j 的严格下三角列（升序）
    std::vector<std::vector<int>> m_row_pos;     // row_cols[j][t] 在对应列里的位置
    std::vector<std::vector<Block>> m_lower;     // 列 j 的严格下三角块
    std::vector<Block> m_diagonal;               // 对角块（下三角）
    std::vector<int> m_position;                 // 临时定位数组
};

#endif // __CORE_SOLVER_BLOCK_CHOLESKY_H__
