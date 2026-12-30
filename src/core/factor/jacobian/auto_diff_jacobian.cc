#include "core/factor/jacobian/auto_diff_jacobian.h"

#include <vector>

#include "core/factor/autodiff_factor.h"
#include "core/factor/factor.h"
#include "core/base/assert.h"

core::JacobianMatrix AutoDiffJacobian::Compute(const Factor &factor, int idx) const
{
    GRAPH_ASSERT(idx >= 0 && idx < factor.NumVariables());

    // 因子没有提供对偶数残差 -> 回退数值微分。
    const AutoDiffFactor *ad_factor = dynamic_cast<const AutoDiffFactor *>(&factor);
    if (ad_factor == nullptr)
        return m_fallback.Compute(factor, idx);

    const int num_variables = factor.NumVariables();
    const int dim = static_cast<int>(factor.VariableAt(idx)->Dim());

    // 每个变量给一个切空间增量 delta：值为 0，只有被求导的那个变量带单位基导数。
    std::vector<core::JetState> states(num_variables);
    for (int i = 0; i < num_variables; ++i)
    {
        Variable *var = factor.VariableAt(i);
        const int var_dim = static_cast<int>(var->Dim());
        std::vector<core::Jet> delta(var_dim);
        for (int k = 0; k < var_dim; ++k)
        {
            delta[k].value() = 0.0;
            delta[k].derivatives() = Eigen::VectorXd::Zero(dim);
            if (i == idx)
                delta[k].derivatives()[k] = 1.0;
        }
        if (!var->JetStateValues(delta, &states[i]))
            return m_fallback.Compute(factor, idx); // 变量不支持自动微分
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
