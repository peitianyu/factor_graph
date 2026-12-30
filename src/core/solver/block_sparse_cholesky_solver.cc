#include "core/solver/block_sparse_cholesky_solver.h"

#include "core/solver/pattern_signature.h"
#include "core/base/assert.h"

void BlockSparseCholeskySolver::SetBlockSizes(const std::vector<int> &block_sizes)
{
    if (block_sizes.empty())
    {
        m_block_size = 0;
        return;
    }
    const int size = block_sizes.front();
    for (int value : block_sizes)
    {
        if (value != size)
        {
            m_block_size = 0; // 块大小不统一，回退到标量求解器
            return;
        }
    }
    if (size != 3 && size != 6 && size != 9)
    {
        m_block_size = 0;
        return;
    }
    if (size != m_block_size)
    {
        m_block_size = size;
        m_analyzed = false;
        m_block3.reset();
        m_block6.reset();
        m_block9.reset();
    }
}

template <int B>
bool BlockSparseCholeskySolver::SolveWith(BlockCholesky<B> *solver, const core::SparseMatrix &H,
                                          const core::ErrorVector &b, core::ErrorVector *dx)
{
    const std::size_t signature = PatternSignature(H);
    if (!m_analyzed || signature != m_pattern_signature)
    {
        solver->analyze(H, H.rows());
        m_pattern_signature = signature;
        m_analyzed = true;
        ++m_num_analyze_pattern;
    }
    if (!solver->factorize(H))
        return false;
    *dx = solver->solve(b);
    return true;
}

bool BlockSparseCholeskySolver::Solve(const core::SparseMatrix &H, const core::ErrorVector &b,
                                      core::ErrorVector *dx)
{
    GRAPH_ASSERT(dx != nullptr);

    switch (m_block_size)
    {
    case 3:
        if (!m_block3)
            m_block3.reset(new BlockCholesky<3>());
        return SolveWith(m_block3.get(), H, b, dx);
    case 6:
        if (!m_block6)
            m_block6.reset(new BlockCholesky<6>());
        return SolveWith(m_block6.get(), H, b, dx);
    case 9:
        if (!m_block9)
            m_block9.reset(new BlockCholesky<9>());
        return SolveWith(m_block9.get(), H, b, dx);
    default:
        return m_fallback.Solve(H, b, dx);
    }
}

long BlockSparseCholeskySolver::FactorNonZeros() const
{
    if (m_block_size == 3 && m_block3)
        return m_block3->FactorNonZeros();
    if (m_block_size == 6 && m_block6)
        return m_block6->FactorNonZeros();
    if (m_block_size == 9 && m_block9)
        return m_block9->FactorNonZeros();
    return 0;
}
