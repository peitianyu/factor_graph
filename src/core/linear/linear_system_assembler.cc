#include "core/linear/linear_system_assembler.h"

#include <vector>

#include "core/base/logging.h"
#include "core/base/assert.h"

void LinearSystemAssembler::Assemble(const FactorGraph &graph, const VariableIndex &index,
                                     HessianStructure *hessian) const
{
    AssembleFactors(graph.GetFactors(), index, hessian);
}

void LinearSystemAssembler::AssembleFactors(const std::vector<Factor *> &factors,
                                            const VariableIndex &index,
                                            HessianStructure *hessian) const
{
    GRAPH_ASSERT(hessian != nullptr);
    hessian->ClearEntries();

    for (Factor *factor : factors)
        LinearizeFactor(*factor, index, hessian); // 结算 H 与 b, 并赋值给稀疏结构

    GRAPH_ASSERT(!hessian->Empty());
    hessian->Finalize(); // 从 triplet 获取 H 矩阵
}

bool LinearSystemAssembler::AssembleIncremental(const FactorGraph &graph,
                                                const std::vector<int> &factor_indices,
                                                const VariableIndex &index,
                                                HessianStructure *hessian) const
{
    GRAPH_ASSERT(hessian != nullptr);

    // 用一个临时结构算单个因子的贡献，再原地替换进 H、b。
    HessianStructure scratch;
    scratch.Reset(hessian->TotalDim());
    for (int factor_index : factor_indices)
    {
        if (factor_index < 0 || factor_index >= graph.NumFactors())
            return false;

        scratch.ClearEntries();
        LinearizeFactor(*graph.FactorAt(factor_index), index, &scratch);
        if (!hessian->ReplaceFactorEntries(factor_index, scratch.Triplets(), scratch.BEntries()))
            return false;
    }
    return true;
}

void LinearSystemAssembler::LinearizeFactor(const Factor &factor, const VariableIndex &index,
                                            HessianStructure *hessian) const
{
    hessian->BeginFactor();
    const int n_rows = factor.Dim();
    const int num_variables = factor.NumVariables();
    std::vector<int> vars_cols(num_variables, -1);
    std::vector<int> vars_dim(num_variables, -1);
    int n_cols = 0;
    for (int i = 0; i < num_variables; ++i)
    {
        Variable *var = factor.VariableAt(i);
        if (!var->fixed)
        {
            const int var_dim = index.Ordering(var).Dim();
            vars_cols[i] = n_cols;
            vars_dim[i] = var_dim;
            n_cols += var_dim;
        }
    }

    if (n_cols == 0)
    {
        GRAPH_LOG("All variables connected to this factor are fixed.");
        hessian->EndFactor();
        return;
    }

    core::Matrix Js(n_rows, n_cols);
    for (int i = 0, start_col = 0; i < num_variables; ++i)
    {
        if (!factor.VariableAt(i)->fixed)
        {
            const Eigen::MatrixXd J = factor.WeightedJacobian(i);
            GRAPH_ASSERT(J.rows() == n_rows);
            Js.block(0, start_col, J.rows(), J.cols()) = J;
            start_col += J.cols();
        }
    }

    // 求解 JtJ 获得整个 H, 之后会对稀疏 H 矩阵进行赋值
    core::Matrix JtJ(Js.cols(), Js.cols());
    JtJ.noalias() = Js.transpose() * Js; // Eigen 默认会解决混淆问题, 确定不会混淆时可用 noalias() 提效

    // Now we need to add the contribution to H. Note that we are only filling the lower triangular part.
    for (int i = 0; i < num_variables; ++i)
    {
        Variable *var_i = factor.VariableAt(i);
        if (var_i->fixed)
            continue;

        const int H_col = index.Ordering(var_i).Idx();
        const int JtJ_col = vars_cols[i];
        for (int j = i; j < num_variables; ++j)
        {
            Variable *var_j = factor.VariableAt(j);
            if (var_j->fixed)
                continue;

            const int H_row = index.Ordering(var_j).Idx();
            const int JtJ_row = vars_cols[j];
            const core::Matrix block = JtJ.block(JtJ_row, JtJ_col, vars_dim[j], vars_dim[i]);
            if (i == j)
            {
                hessian->AddDiagonalBlock(H_col, block); // 对角块只写下三角
            }
            else if (H_row > H_col)
            {
                hessian->AddBlock(H_row, H_col, block);
            }
            else
            {
                // 因子的变量顺序和索引顺序不一致时，块会落到上三角；
                // 求解器只读下三角，这里转置后写到下三角。
                hessian->AddBlock(H_col, H_row, block.transpose());
            }
        }
    }

    // Handle the vector b. Js 已经乘过 sqrt_info, 这里必须用同样加权过的残差,
    // 否则 H = J^T J 与 b = -J^T e 来自不同的目标函数。
    const Eigen::VectorXd Jtb = Js.transpose() * factor.WeightedError();
    for (int i = 0; i < num_variables; ++i)
    {
        Variable *var = factor.VariableAt(i);
        if (!var->fixed)
            hessian->AddToBBlock(index.Ordering(var).Idx(), Jtb.segment(vars_cols[i], vars_dim[i]));
    }

    hessian->EndFactor();
}
