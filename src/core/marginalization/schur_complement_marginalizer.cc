#include "core/marginalization/schur_complement_marginalizer.h"

#include <algorithm>

#include <Eigen/Dense>

#include "core/factor/linear_prior_factor.h"
#include "core/graph/factor_graph.h"
#include "core/linear/hessian_structure.h"
#include "core/linear/linear_system_assembler.h"
#include "core/linear/variable_index.h"
#include "core/base/logging.h"
#include "core/base/assert.h"

SchurComplementMarginalizer::SchurComplementMarginalizer(
    std::vector<Variable *> variables_to_marginalize)
    : m_variables_to_marginalize(std::move(variables_to_marginalize))
{
}

bool SchurComplementMarginalizer::Marginalize(FactorGraph *graph)
{
    GRAPH_ASSERT(graph != nullptr);
    m_last_prior = nullptr;

    if (m_variables_to_marginalize.empty())
        return false;

    const auto is_marginalized = [this](const Variable *var) {
        return std::find(m_variables_to_marginalize.begin(), m_variables_to_marginalize.end(),
                         var) != m_variables_to_marginalize.end();
    };

    // 1. 收集与待边缘化变量相连的因子。
    std::vector<Factor *> affected_factors;
    for (Factor *factor : graph->GetFactors())
    {
        bool touches = false;
        for (int i = 0; i < factor->NumVariables() && !touches; ++i)
            touches = is_marginalized(factor->VariableAt(i));
        if (touches)
            affected_factors.push_back(factor);
    }
    if (affected_factors.empty())
        return false;

    // 2. 局部变量顺序：[待边缘化变量..., 保留变量...]，
    //    这样 Schur 补的分块就是 [m | r]。
    std::vector<Variable *> marginalized_vars;
    std::vector<Variable *> retained_vars;
    for (Variable *var : m_variables_to_marginalize)
    {
        if (!var->fixed && graph->HasVariable(var))
            marginalized_vars.push_back(var);
    }
    for (Factor *factor : affected_factors)
    {
        for (int i = 0; i < factor->NumVariables(); ++i)
        {
            Variable *var = factor->VariableAt(i);
            if (var->fixed || is_marginalized(var))
                continue;
            if (std::find(retained_vars.begin(), retained_vars.end(), var) == retained_vars.end())
                retained_vars.push_back(var);
        }
    }
    if (marginalized_vars.empty())
        return false;

    std::vector<Variable *> local_vars = marginalized_vars;
    local_vars.insert(local_vars.end(), retained_vars.begin(), retained_vars.end());

    VariableIndex index;
    index.BuildFromVariables(local_vars);

    // 3. 局部线性化：只有受影响因子参与。
    HessianStructure hessian;
    hessian.Reset(index.TotalDim());
    const LinearSystemAssembler assembler;
    assembler.AssembleFactors(affected_factors, index, &hessian);

    // 待边缘化变量在局部索引的最前面，占据 [0, dim_m)。
    int dim_m = 0;
    for (const Variable *var : marginalized_vars)
        dim_m += static_cast<int>(var->Dim());
    const int dim_total = index.TotalDim();
    const int dim_r = dim_total - dim_m;

    // 装配结果只保证下三角完整，这里把它还原成对称稠密矩阵。
    core::Matrix dense = core::Matrix(hessian.H());
    for (int i = 0; i < dim_total; ++i)
    {
        for (int j = 0; j < i; ++j)
            dense(j, i) = dense(i, j);
    }
    const core::Matrix H_mm = dense.block(0, 0, dim_m, dim_m);
    const core::Matrix H_mr = dense.block(0, dim_m, dim_m, dim_r);
    const core::Matrix H_rr = dense.block(dim_m, dim_m, dim_r, dim_r);
    const core::ErrorVector b_m = hessian.b().head(dim_m);
    const core::ErrorVector b_r = hessian.b().tail(dim_r);

    // 4. Schur 补: H_p = H_rr - H_rm H_mm^-1 H_mr, b_p = b_r - H_rm H_mm^-1 b_m
    core::Matrix H_prior;
    core::ErrorVector b_prior;
    if (dim_r > 0)
    {
        const Eigen::LDLT<core::Matrix> ldlt_mm(H_mm);
        if (ldlt_mm.info() != Eigen::Success)
        {
            GRAPH_LOG("Marginalization failed: H_mm is not decomposable.");
            return false;
        }
        const core::Matrix H_mm_inv_H_mr = ldlt_mm.solve(H_mr);
        const core::ErrorVector H_mm_inv_b_m = ldlt_mm.solve(b_m);

        H_prior = H_rr - H_mr.transpose() * H_mm_inv_H_mr;
        H_prior = 0.5 * (H_prior + H_prior.transpose());
        b_prior = b_r - H_mr.transpose() * H_mm_inv_b_m;
    }

    // 5. 先验因子: sqrt_info^T sqrt_info = H_prior, sqrt_info^T bias = -b_prior。
    Factor *prior = nullptr;
    if (dim_r > 0)
    {
        const Eigen::LLT<core::Matrix> llt(H_prior);
        if (llt.info() != Eigen::Success)
        {
            GRAPH_LOG("Marginalization failed: H_prior is not positive definite.");
            return false;
        }
        const core::Matrix sqrt_info = llt.matrixU();
        const core::ErrorVector bias =
            sqrt_info.transpose().triangularView<Eigen::Lower>().solve(-b_prior);
        prior = new LinearPriorFactor(retained_vars, sqrt_info, bias);
    }

    // 6. 替换图内容：删掉受影响因子与待边缘化变量，加入先验因子。
    for (Factor *factor : affected_factors)
        graph->RemoveFactor(factor);
    for (Variable *var : marginalized_vars)
        graph->RemoveVariable(var);
    if (prior != nullptr)
        graph->AddFactor(prior);

    m_last_prior = prior;
    m_variables_to_marginalize.clear();
    GRAPH_LOG("Marginalized %i variables into a prior over %i variables.", (int)marginalized_vars.size(),
              (int)retained_vars.size());
    return true;
}
