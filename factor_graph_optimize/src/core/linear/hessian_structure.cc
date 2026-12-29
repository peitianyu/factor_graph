#include "core/linear/hessian_structure.h"

#include "core/utils.h"

void HessianStructure::Reset(int total_dim)
{
    m_total_dim = total_dim;
    m_triplets.clear();
    m_H = core::SparseMatrix(total_dim, total_dim);
    m_b = core::ErrorVector::Zero(total_dim);
}

void HessianStructure::ClearEntries()
{
    GRAPH_ASSERT(m_H.rows() == m_total_dim && m_H.cols() == m_total_dim);
    m_triplets.clear();
    m_b.setZero();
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

void HessianStructure::AddToBBlock(int offset, const core::ErrorVector &contribution)
{
    GRAPH_ASSERT(offset >= 0 && offset + contribution.size() <= m_b.size());
    m_b.segment(offset, contribution.size()) -= contribution;
}

void HessianStructure::Finalize()
{
    GRAPH_ASSERT(!m_triplets.empty());
    m_H.setFromTriplets(m_triplets.begin(), m_triplets.end());
}
