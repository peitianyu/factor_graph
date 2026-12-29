#include "core/factor/jacobian/auto_diff_jacobian.h"

#include <vector>

#include "core/factor/autodiff_factor.h"
#include "core/factor/factor.h"
#include "core/utils.h"

core::JacobianMatrix AutoDiffJacobian::Compute(const Factor &factor, int idx) const
{
    GRAPH_ASSERT(idx >= 0 && idx < factor.NumVariables());

    // 因子没有提供对偶数残差 -> 回退数值微分。
    const AutoDiffFactor *ad_factor = dynamic_cast<const AutoDiffFactor *>(&factor);
    if (ad_factor == nullptr)
        return m_fallback.Compute(factor, idx);

    const int num_variables = factor.NumVariables();
    const int dim = static_cast<int>(factor.VariableAt(idx)->Dim());

    // 把每个变量的状态 Jet 化：只有第 idx 个变量带导数（单位基），其余导数为 0。
    std::vector<core::JetVector> states(num_variables);
    for (int i = 0; i < num_variables; ++i)
    {
        Variable *var = factor.VariableAt(i);
        Eigen::VectorXd values;
        if (!var->StateValues(&values))
            return m_fallback.Compute(factor, idx); // 流形变量没有标量状态，回退

        const int state_dim = static_cast<int>(var->Dim());
        GRAPH_ASSERT(values.size() == state_dim);
        states[i].resize(state_dim);
        for (int k = 0; k < state_dim; ++k)
        {
            states[i][k].value() = values[k];
            states[i][k].derivatives() = Eigen::VectorXd::Zero(dim);
            if (i == idx)
                states[i][k].derivatives()[k] = 1.0;
        }
    }

    core::JetVector error;
    if (!ad_factor->JetError(states, &error))
        return m_fallback.Compute(factor, idx);

    // 误差第 r 个分量的导数，就是雅可比第 r 行。
    core::JacobianMatrix J(error.size(), dim);
    for (int r = 0; r < error.size(); ++r)
        J.row(r) = error[r].derivatives().transpose();
    return J;
}
