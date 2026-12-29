#ifndef __CORE_LINEAR_HESSIAN_STRUCTURE_H__
#define __CORE_LINEAR_HESSIAN_STRUCTURE_H__

#include <vector>

#include "core/types/common.h"

// Hessian 稀疏存储结构：只管理 H 与 b 的稀疏装配缓冲，
// 不关心因子怎么线性化，也不关心怎么求解。
class HessianStructure
{
public:
    using Triplet = core::SparseTriplet;

    // 按总维度重置稀疏矩阵与右端项。
    void Reset(int total_dim);

    // 清空上一轮的装配结果，保留已分配的维度。
    void ClearEntries();

    // 追加一个元素（同一位置多次追加由 Eigen 求和）。
    void AddEntry(int row, int col, double value);

    // 按块追加：把 block 写到 (row_offset, col_offset) 开始的区域。
    void AddBlock(int row_offset, int col_offset, const core::Matrix &block);

    // 向 b 的某一块累加 -contribution。
    void AddToBBlock(int offset, const core::ErrorVector &contribution);

    // 把缓冲的 triplet 装配成稀疏 H。
    void Finalize();

    int TotalDim() const { return m_total_dim; }
    bool Empty() const { return m_triplets.empty(); }

    const core::SparseMatrix &H() const { return m_H; }
    core::SparseMatrix &H() { return m_H; }

    const core::ErrorVector &b() const { return m_b; }
    core::ErrorVector &b() { return m_b; }

    const std::vector<Triplet> &Triplets() const { return m_triplets; }

private:
    int m_total_dim = 0;
    std::vector<Triplet> m_triplets;
    core::SparseMatrix m_H;
    core::ErrorVector m_b;
};

#endif // __CORE_LINEAR_HESSIAN_STRUCTURE_H__
