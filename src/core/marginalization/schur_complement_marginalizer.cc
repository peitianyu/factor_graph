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
        core::Matrix sqrt_info;
        core::ErrorVector bias;
        if (!FactorizePrior(H_prior, b_prior, &sqrt_info, &bias))
            return false;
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

bool SchurComplementMarginalizer::FactorizePrior(const core::Matrix &H_prior,
                                                 const core::ErrorVector &b_prior,
                                                 core::Matrix *sqrt_info,
                                                 core::ErrorVector *bias)
{
    // 正定是最常见的情况，LLT 最省事也最稳。
    const Eigen::LLT<core::Matrix> llt(H_prior);
    if (llt.info() == Eigen::Success)
    {
        *sqrt_info = llt.matrixU();
        *bias = sqrt_info->transpose().triangularView<Eigen::Lower>().solve(-b_prior);
        return true;
    }

    // 半正定：保留变量链整体还差一个刚体自由度（局部子图里没有绝对锚定），
    // Schur 补里该方向的信息恒为 0，H_prior 秩亏但并非错。按特征分解因子化，
    // 零特征值的方向保留全零行，等价于该方向不加约束。
    const Eigen::SelfAdjointEigenSolver<core::Matrix> eigen(H_prior);
    if (eigen.info() != Eigen::Success)
    {
        GRAPH_LOG("Marginalization failed: H_prior is not symmetric.");
        return false;
    }

    const core::ErrorVector &values = eigen.eigenvalues();
    const core::Matrix &vectors = eigen.eigenvectors(); // H_prior = vectors * diag(values) * vectors^T
    const double scale = values.maxCoeff();
    const double tolerance = 1e-9 * std::abs(scale);
    if (scale <= 0.0 || tolerance <= 0.0)
    {
        GRAPH_LOG("Marginalization failed: H_prior is zero.");
        return false;
    }

    core::ErrorVector sqrt_values = core::ErrorVector::Zero(values.size());
    core::ErrorVector inv_sqrt_values = core::ErrorVector::Zero(values.size());
    for (int i = 0; i < values.size(); ++i)
    {
        if (values(i) <= tolerance)
            continue; // 零空间方向：sqrt_info 留零行，bias 也不给值
        sqrt_values(i) = std::sqrt(values(i));
        inv_sqrt_values(i) = 1.0 / sqrt_values(i);
    }

    // sqrt_info = diag(sqrt(lambda)) * vectors^T
    *sqrt_info = sqrt_values.asDiagonal() * vectors.transpose();
    // bias = inv_sqrt(diag(lambda)) * vectors^T * (-b_prior)
    // 注意 sqrt_info = sqrt(diag(lambda)) * vectors^T，它的转置里 lambda 直接在左边，
    // 所以这里解出来的 bias 不能再左乘 vectors。
    const core::ErrorVector coefficients = vectors.transpose() * (-b_prior);
    *bias = inv_sqrt_values.asDiagonal() * coefficients;
    return true;
}
