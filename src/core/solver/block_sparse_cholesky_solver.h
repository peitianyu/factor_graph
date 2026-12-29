#ifndef __CORE_SOLVER_BLOCK_SPARSE_CHOLESKY_SOLVER_H__
#define __CORE_SOLVER_BLOCK_SPARSE_CHOLESKY_SOLVER_H__

#include <cstddef>
#include <memory>
#include <vector>

#include "core/solver/block_cholesky.h"
#include "core/solver/linear_solver.h"
#include "core/solver/sparse_cholesky_solver.h"

// 块稀疏 Cholesky：按变量块（3/6/9 维）消元，比标量 simplicial LDLT 快 3-5 倍。
// 块大小不统一或者不是 3/6/9 时自动回退到 SparseCholeskySolver。
class BlockSparseCholeskySolver : public LinearSolver
{
public:
    const char *Name() const override { return "BlockSparseCholesky"; }

    void SetBlockSizes(const std::vector<int> &block_sizes) override;

    bool Solve(const core::SparseMatrix &H, const core::ErrorVector &b,
               core::ErrorVector *dx) override;

    // 已做过的符号分析次数。
    int NumAnalyzePattern() const { return m_num_analyze_pattern; }

    // 因子 L 的非零元素个数（含对角）。
    long FactorNonZeros() const;

    // 块大小（0 表示不可用，走回退路径）。
    int BlockSize() const { return m_block_size; }

private:
    template <int B>
    bool SolveWith(BlockCholesky<B> *solver, const core::SparseMatrix &H,
                   const core::ErrorVector &b, core::ErrorVector *dx);

private:
    int m_block_size = 0;
    std::unique_ptr<BlockCholesky<3>> m_block3;
    std::unique_ptr<BlockCholesky<6>> m_block6;
    std::unique_ptr<BlockCholesky<9>> m_block9;
    std::size_t m_pattern_signature = 0;
    bool m_analyzed = false;
    int m_num_analyze_pattern = 0;
    SparseCholeskySolver m_fallback;
};

#endif // __CORE_SOLVER_BLOCK_SPARSE_CHOLESKY_SOLVER_H__
