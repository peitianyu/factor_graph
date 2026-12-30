#include "core/factor/jacobian/numerical_jacobian.h"

#include "core/factor/factor.h"
#include "core/base/assert.h"

core::JacobianMatrix NumericalJacobian::Compute(const Factor &factor, int idx) const
{
    GRAPH_ASSERT(idx >= 0 && idx < factor.NumVariables());
    Variable *v = factor.VariableAt(idx);

    const int N = v->Dim();
    const int M = factor.Dim();
    core::JacobianMatrix J = core::JacobianMatrix::Zero(M, N);
    Eigen::VectorXd dx = Eigen::VectorXd::Zero(N);
    const Eigen::VectorXd dy0 = factor.Error();
    constexpr double k = 1.0 / (2.0 * kStepSize);
    for (int i = 0; i < N; ++i)
    {
        dx(i) = kStepSize;
        v->Plus(dx); // right
        const Eigen::VectorXd dy1 = factor.SubtractError(factor.Error(), dy0);
        dx(i) = -2.0 * kStepSize;
        v->Plus(dx); // left
        const Eigen::VectorXd dy2 = factor.SubtractError(factor.Error(), dy0);
        dx(i) = kStepSize;
        v->Plus(dx); // return to original state.
        dx(i) = 0.0;
        J.col(i) << (dy1 - dy2) * k;
    }
    return J;
}
