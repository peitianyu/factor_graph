#ifndef __CORE_SOLVER_LINEAR_SOLVER_H__
#define __CORE_SOLVER_LINEAR_SOLVER_H__

#include <vector>

#include "core/types/common.h"

// 线性求解器抽象：只负责解 H * dx = b，
// 不关心因子图、变量索引和优化算法。
class LinearSolver
{
public:
    virtual ~LinearSolver() = default;

    virtual const char *Name() const = 0;

    // 可选：告诉求解器变量的块结构（块稀疏求解器会用到），默认忽略。
    virtual void SetBlockSizes(const std::vector<int> & /*block_sizes*/) {}

    // 求解成功返回 true，并把结果写入 dx。
    virtual bool Solve(const core::SparseMatrix &H, const core::ErrorVector &b,
                       core::ErrorVector *dx) = 0;
};

#endif // __CORE_SOLVER_LINEAR_SOLVER_H__
