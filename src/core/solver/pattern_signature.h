#ifndef __CORE_SOLVER_PATTERN_SIGNATURE_H__
#define __CORE_SOLVER_PATTERN_SIGNATURE_H__

#include <cstddef>

#include "core/types/common.h"

// H 的稀疏结构指纹：行列数、非零数与索引数组。
// 求解器用它判断能不能复用上一次的符号分析结果。
inline std::size_t PatternSignature(const core::SparseMatrix &H)
{
    std::size_t signature = static_cast<std::size_t>(1469598103934665603ULL);
    const int rows = H.rows();
    const int cols = H.cols();
    const int nnz = static_cast<int>(H.nonZeros());
    const auto mix = [&signature](const void *data, std::size_t size) {
        const unsigned char *bytes = static_cast<const unsigned char *>(data);
        for (std::size_t i = 0; i < size; ++i)
        {
            signature ^= static_cast<std::size_t>(bytes[i]);
            signature *= static_cast<std::size_t>(1099511628211ULL);
        }
    };
    mix(&rows, sizeof(rows));
    mix(&cols, sizeof(cols));
    mix(&nnz, sizeof(nnz));
    if (nnz > 0)
    {
        mix(H.outerIndexPtr(), sizeof(int) * (cols + 1));
        mix(H.innerIndexPtr(), sizeof(int) * nnz);
    }
    return signature;
}

#endif // __CORE_SOLVER_PATTERN_SIGNATURE_H__
