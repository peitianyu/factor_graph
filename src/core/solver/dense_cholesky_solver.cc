#include "core/solver/dense_cholesky_solver.h"

#include <Eigen/Dense>

#include "core/logging.h"
#include "core/assert.h"

bool DenseCholeskySolver::Solve(const core::SparseMatrix &H, const core::ErrorVector &b,
                                core::ErrorVector *dx)
{
    GRAPH_ASSERT(dx != nullptr);

    const core::Matrix dense_H(H);
    Eigen::LLT<core::Matrix> llt(dense_H);
    *dx = llt.solve(b);

    if (llt.info() != Eigen::Success)
    {
        GRAPH_LOG("Dense linear solver failed.");
        return false;
    }
    return true;
}
