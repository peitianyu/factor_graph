#include "core/solver/sparse_cholesky_solver.h"

#include <cstring>

#include "core/base/logging.h"
#include "core/base/assert.h"

namespace
{

// FNV-1a，用于给稀疏结构的索引数组做指纹。
std::size_t HashBytes(std::size_t seed, const void *data, std::size_t size)
{
    const unsigned char *bytes = static_cast<const unsigned char *>(data);
    for (std::size_t i = 0; i < size; ++i)
    {
        seed ^= static_cast<std::size_t>(bytes[i]);
        seed *= static_cast<std::size_t>(1099511628211ULL);
    }
    return seed;
}

} // namespace

std::size_t SparseCholeskySolver::PatternSignature(const core::SparseMatrix &H)
{
    std::size_t signature = static_cast<std::size_t>(1469598103934665603ULL);
    const int rows = H.rows();
    const int cols = H.cols();
    const int nnz = static_cast<int>(H.nonZeros());
    signature = HashBytes(signature, &rows, sizeof(rows));
    signature = HashBytes(signature, &cols, sizeof(cols));
    signature = HashBytes(signature, &nnz, sizeof(nnz));
    if (nnz > 0)
    {
        signature = HashBytes(signature, H.outerIndexPtr(), sizeof(int) * (cols + 1));
        signature = HashBytes(signature, H.innerIndexPtr(), sizeof(int) * nnz);
    }
    return signature;
}

bool SparseCholeskySolver::Solve(const core::SparseMatrix &H, const core::ErrorVector &b,
                                 core::ErrorVector *dx)
{
    GRAPH_ASSERT(dx != nullptr);

    // 结构没变时复用符号分析（AMD 排序与消元树），只做数值分解。
    const std::size_t signature = PatternSignature(H);
    if (!m_analyzed || signature != m_pattern_signature)
    {
        m_ldlt.analyzePattern(H);
        m_pattern_signature = signature;
        m_analyzed = true;
        ++m_num_analyze_pattern;
    }

    m_ldlt.factorize(H);
    if (m_ldlt.info() != Eigen::Success)
    {
        GRAPH_LOG("Linear solver failed.");
        return false;
    }

    *dx = m_ldlt.solve(b);
    return true;
}
