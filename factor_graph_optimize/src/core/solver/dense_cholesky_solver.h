#ifndef __CORE_SOLVER_DENSE_CHOLESKY_SOLVER_H__
#define __CORE_SOLVER_DENSE_CHOLESKY_SOLVER_H__

#include "core/solver/linear_solver.h"

// 稠密 Cholesky 实现，小规模问题（变量维度不大）时使用。
class DenseCholeskySolver : public LinearSolver
{
public:
    const char *Name() const override { return "DenseCholesky"; }

    bool Solve(const core::SparseMatrix &H, const core::ErrorVector &b,
               core::ErrorVector *dx) override;
};

#endif // __CORE_SOLVER_DENSE_CHOLESKY_SOLVER_H__
