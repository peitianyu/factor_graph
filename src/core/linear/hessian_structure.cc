#include "core/linear/hessian_structure.h"

#include <algorithm>
#include <numeric>

#include "core/base/assert.h"

void HessianStructure::Reset(int total_dim)
{
    m_total_dim = total_dim;
    m_triplets.clear();
    m_b_entries.clear();
    m_H = core::SparseMatrix(total_dim, total_dim);
    m_b = core::ErrorVector::Zero(total_dim);

    m_entry_rows.clear();
    m_entry_cols.clear();
    m_slots.clear();
    m_entry_values.clear();
    m_b_entry_indices.clear();
    m_b_entry_values.clear();
    m_factor_marks.clear();
    m_structure_reused = false;
}

void HessianStructure::ClearEntries()
{
    GRAPH_ASSERT(m_H.rows() == m_total_dim && m_H.cols() == m_total_dim);
    m_triplets.clear();
    m_b_entries.clear();
    m_b.setZero();
    m_factor_marks.clear();
}

void HessianStructure::AddEntry(int row, int col, double value)
{
    m_triplets.emplace_back(row, col, value);
}

void HessianStructure::AddBlock(int row_offset, int col_offset, const core::Matrix &block)
{
    GRAPH_ASSERT(row_offset >= 0 && col_offset >= 0);
    GRAPH_ASSERT(row_offset + block.rows() <= m_total_dim);
    GRAPH_ASSERT(col_offset + block.cols() <= m_total_dim);

    for (int j = 0; j < block.cols(); ++j)
    {
        for (int i = 0; i < block.rows(); ++i)
            m_triplets.emplace_back(row_offset + i, col_offset + j, block(i, j));
    }
}

void HessianStructure::AddDiagonalBlock(int offset, const core::Matrix &block)
{
    GRAPH_ASSERT(offset >= 0 && offset + block.rows() <= m_total_dim);

    for (int j = 0; j < block.cols(); ++j)
    {
        for (int i = j; i < block.rows(); ++i)
            m_triplets.emplace_back(offset + i, offset + j, block(i, j));
    }
}

void HessianStructure::AddToBBlock(int offset, const core::ErrorVector &contribution)
{
    GRAPH_ASSERT(offset >= 0 && offset + contribution.size() <= m_b.size());
    m_b.segment(offset, contribution.size()) -= contribution;
    for (int i = 0; i < contribution.size(); ++i)
        m_b_entries.push_back(BEntry{offset + i, -contribution[i]});
}

void HessianStructure::BeginFactor()
{
    m_factor_marks.push_back(FactorMark{static_cast<int>(m_triplets.size()),
                                        static_cast<int>(m_b_entries.size())});
}

void HessianStructure::EndFactor()
{
    // 区间由下一个 BeginFactor / Finalize 的哨兵确定，这里只做校验。
    GRAPH_ASSERT(!m_factor_marks.empty());
}

void HessianStructure::Finalize()
{
    GRAPH_ASSERT(!m_triplets.empty());

    // 补齐哨兵，保证每个因子的区间都闭合。
    if (!m_factor_marks.empty())
    {
        const FactorMark &last = m_factor_marks.back();
        if (last.h_begin != static_cast<int>(m_triplets.size()) ||
            last.b_begin != static_cast<int>(m_b_entries.size()))
        {
            m_factor_marks.push_back(FactorMark{static_cast<int>(m_triplets.size()),
                                                static_cast<int>(m_b_entries.size())});
        }
    }

    // 结构没变就直接复用: 只把数值写进已有的 value 数组。
    const int n = static_cast<int>(m_triplets.size());
    bool same_structure = (static_cast<int>(m_slots.size()) == n);
    for (int k = 0; same_structure && k < n; ++k)
    {
        if (m_entry_rows[k] != m_triplets[k].row() || m_entry_cols[k] != m_triplets[k].col())
            same_structure = false;
    }

    if (same_structure)
    {
        double *values = m_H.valuePtr();
        std::fill(values, values + m_H.nonZeros(), 0.0);
        for (int k = 0; k < n; ++k)
        {
            const double value = m_triplets[k].value();
            values[m_slots[k]] += value;
            m_entry_values[k] = value;
        }
        m_b_entry_indices.resize(m_b_entries.size());
        m_b_entry_values.resize(m_b_entries.size());
        for (int k = 0; k < static_cast<int>(m_b_entries.size()); ++k)
        {
            m_b_entry_indices[k] = m_b_entries[k].index;
            m_b_entry_values[k] = m_b_entries[k].value;
        }
        m_structure_reused = true;
        return;
    }

    RebuildStructure();
    m_structure_reused = false;
}

void HessianStructure::RebuildStructure()
{
    const int n = static_cast<int>(m_triplets.size());

    // 按 (col, row) 排序，与 Eigen 内部的存储顺序一致。
    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [this](int a, int b) {
        const Triplet &ta = m_triplets[a];
        const Triplet &tb = m_triplets[b];
        if (ta.col() != tb.col())
            return ta.col() < tb.col();
        return ta.row() < tb.row();
    });

    m_entry_rows.resize(n);
    m_entry_cols.resize(n);
    m_slots.resize(n);
    m_entry_values.resize(n);
    for (int k = 0; k < n; ++k)
    {
        m_entry_rows[k] = m_triplets[k].row();
        m_entry_cols[k] = m_triplets[k].col();
        m_entry_values[k] = m_triplets[k].value();
    }

    // 同一 (row, col) 的多次写入落到同一个槽位，槽位就是它在 H 里的位置。
    int slot = -1;
    int previous_col = -1;
    int previous_row = -1;
    for (int i = 0; i < n; ++i)
    {
        const int k = order[i];
        const Triplet &t = m_triplets[k];
        if (i == 0 || t.col() != previous_col || t.row() != previous_row)
        {
            ++slot;
            previous_col = t.col();
            previous_row = t.row();
        }
        m_slots[k] = slot;
    }

    m_H.setFromTriplets(m_triplets.begin(), m_triplets.end());
    GRAPH_ASSERT(m_H.nonZeros() == slot + 1);

    m_b_entry_indices.resize(m_b_entries.size());
    m_b_entry_values.resize(m_b_entries.size());
    for (int k = 0; k < static_cast<int>(m_b_entries.size()); ++k)
    {
        m_b_entry_indices[k] = m_b_entries[k].index;
        m_b_entry_values[k] = m_b_entries[k].value;
    }
}

int HessianStructure::NumFactors() const
{
    if (m_factor_marks.empty())
        return 0;
    return static_cast<int>(m_factor_marks.size()) - 1;
}

bool HessianStructure::ReplaceFactorEntries(int factor_index, const std::vector<Triplet> &entries,
                                            const std::vector<BEntry> &b_entries)
{
    if (factor_index < 0 || factor_index + 1 >= static_cast<int>(m_factor_marks.size()))
        return false;

    const FactorMark &begin_mark = m_factor_marks[factor_index];
    const FactorMark &end_mark = m_factor_marks[factor_index + 1];
    const int h_begin = begin_mark.h_begin;
    const int h_end = end_mark.h_begin;
    const int b_begin = begin_mark.b_begin;
    const int b_end = end_mark.b_begin;

    if (h_end - h_begin != static_cast<int>(entries.size()))
        return false;
    if (b_end - b_begin != static_cast<int>(b_entries.size()))
        return false;

    // 结构必须与上一次一致，否则槽位映射失效。
    for (int k = 0; k < static_cast<int>(entries.size()); ++k)
    {
        const int index = h_begin + k;
        if (m_entry_rows[index] != entries[k].row() || m_entry_cols[index] != entries[k].col())
            return false;
    }
    for (int k = 0; k < static_cast<int>(b_entries.size()); ++k)
    {
        if (m_b_entry_indices[b_begin + k] != b_entries[k].index)
            return false;
    }

    // 原地加上"新值 - 旧值"。
    double *values = m_H.valuePtr();
    for (int k = 0; k < static_cast<int>(entries.size()); ++k)
    {
        const int index = h_begin + k;
        const double delta = entries[k].value() - m_entry_values[index];
        values[m_slots[index]] += delta;
        m_entry_values[index] = entries[k].value();
    }
    for (int k = 0; k < static_cast<int>(b_entries.size()); ++k)
    {
        const int index = b_begin + k;
        const double delta = b_entries[k].value - m_b_entry_values[index];
        m_b(b_entries[k].index) += delta;
        m_b_entry_values[index] = b_entries[k].value;
    }
    return true;
}
