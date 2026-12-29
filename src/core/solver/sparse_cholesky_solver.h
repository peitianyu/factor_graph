#ifndef __CORE_SOLVER_SPARSE_CHOLESKY_SOLVER_H__
#define __CORE_SOLVER_SPARSE_CHOLESKY_SOLVER_H__

#include <cstddef>

#include <Eigen/Sparse>

#include "core/solver/linear_solver.h"

// 稀疏 Cholesky（SimplicialLDLT）实现，默认求解器。
// 默认使用 AMD 近似最小度排序；当 H 的稀疏结构不变时复用符号分析结果，
// 每轮只做数值分解。
class SparseCholeskySolver : public LinearSolver
{
public:
    const char *Name() const override { return "SparseCholesky"; }

    bool Solve(const core::SparseMatrix &H, const core::ErrorVector &b,
               core::ErrorVector *dx) override;

    // 已做过的符号分析次数（便于观察增量效果）。
    int NumAnalyzePattern() const { return m_num_analyze_pattern; }

    // 分解因子 L 的非零元个数（含对角），反映填充量，用于性能分析。
    std::size_t FactorNonZeros() const
    {
        // SimplicialLDLT 把对角放进 vectorD()，m_matrix 里只有严格下三角。
        const auto &factor = m_ldlt.matrixL().nestedExpression();
        return static_cast<std::size_t>(factor.nonZeros()) +
               static_cast<std::size_t>(factor.rows());
    }

private:
    // H 的稀疏结构指纹：行列数、非零数与索引数组。
    static std::size_t PatternSignature(const core::SparseMatrix &H);

private:
    Eigen::SimplicialLDLT<core::SparseMatrix, Eigen::Lower, Eigen::AMDOrdering<int>> m_ldlt;
    std::size_t m_pattern_signature = 0;
    bool m_analyzed = false;
    int m_num_analyze_pattern = 0;
};

#endif // __CORE_SOLVER_SPARSE_CHOLESKY_SOLVER_H__
