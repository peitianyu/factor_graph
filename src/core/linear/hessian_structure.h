#ifndef __CORE_LINEAR_HESSIAN_STRUCTURE_H__
#define __CORE_LINEAR_HESSIAN_STRUCTURE_H__

#include <vector>

#include "core/types/common.h"

// Hessian 稀疏存储结构：管理 H 与 b 的稀疏装配缓冲。
// 不关心因子怎么线性化，也不关心怎么求解。
//
// 两件事：
// 1. 结构复用：每轮装配的 (row, col) 序列不变时，不再重建稀疏矩阵，
//    只把数值写进已有的 value 数组（省掉排序与分配）。
// 2. 增量重装配：记录每个因子写入的区间，支持只替换某个因子的贡献。
class HessianStructure
{
public:
    using Triplet = core::SparseTriplet;

    // b 的一个元素：索引与累加值。
    struct BEntry
    {
        int index = 0;
        double value = 0.0;
    };

    // 按总维度重置稀疏矩阵与右端项。
    void Reset(int total_dim);

    // 清空上一轮的装配结果，保留已分配的维度与结构缓存。
    void ClearEntries();

    // 追加一个元素（同一位置多次追加由 Eigen 求和）。
    void AddEntry(int row, int col, double value);

    // 按块追加：把 block 写到 (row_offset, col_offset) 开始的区域。
    void AddBlock(int row_offset, int col_offset, const core::Matrix &block);

    // 追加对角块：只写下三角（求解器只读下三角，上三角是冗余存储）。
    void AddDiagonalBlock(int offset, const core::Matrix &block);

    // 向 b 的某一块累加 -contribution。
    void AddToBBlock(int offset, const core::ErrorVector &contribution);

    // 标记一个因子的贡献区间（装配器在每个因子前后调用）。
    void BeginFactor();
    void EndFactor();

    // 把缓冲的 triplet 装配成稀疏 H；结构没变时直接复用上一次的稀疏结构。
    void Finalize();

    // 增量重装配：用新的贡献替换第 factor_index 个因子之前的贡献。
    // 结构（row/col 序列）不一致时返回 false，调用方需要退回全量装配。
    bool ReplaceFactorEntries(int factor_index, const std::vector<Triplet> &entries,
                              const std::vector<BEntry> &b_entries);

    int TotalDim() const { return m_total_dim; }
    bool Empty() const { return m_triplets.empty(); }
    int NumFactors() const;

    // 上一次 Finalize 是否复用了已有稀疏结构。
    bool StructureReused() const { return m_structure_reused; }

    const core::SparseMatrix &H() const { return m_H; }
    core::SparseMatrix &H() { return m_H; }

    const core::ErrorVector &b() const { return m_b; }
    core::ErrorVector &b() { return m_b; }

    const std::vector<Triplet> &Triplets() const { return m_triplets; }
    const std::vector<BEntry> &BEntries() const { return m_b_entries; }

private:
    // 首次装配或结构变化时重建稀疏结构，并记录写入序号到 value 槽位的映射。
    void RebuildStructure();

private:
    int m_total_dim = 0;
    std::vector<Triplet> m_triplets;
    std::vector<BEntry> m_b_entries;
    core::SparseMatrix m_H;
    core::ErrorVector m_b;

    // 结构缓存：按写入顺序记录的 (row, col) 与对应 value 槽位。
    std::vector<int> m_entry_rows;
    std::vector<int> m_entry_cols;
    std::vector<int> m_slots;
    std::vector<double> m_entry_values;
    std::vector<int> m_b_entry_indices;
    std::vector<double> m_b_entry_values;

    // 每个因子贡献的起始位置（末尾补一个哨兵）。
    struct FactorMark
    {
        int h_begin = 0;
        int b_begin = 0;
    };
    std::vector<FactorMark> m_factor_marks;
    bool m_structure_reused = false;
};

#endif // __CORE_LINEAR_HESSIAN_STRUCTURE_H__
