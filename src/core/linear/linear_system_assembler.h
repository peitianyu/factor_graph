#ifndef __CORE_LINEAR_LINEAR_SYSTEM_ASSEMBLER_H__
#define __CORE_LINEAR_LINEAR_SYSTEM_ASSEMBLER_H__

#include "core/graph/factor_graph.h"
#include "core/linear/hessian_structure.h"
#include "core/linear/variable_index.h"

// 线性化与装配：把每个因子的线性化结果写进 H 与 b。
// 只依赖图的领域模型与稀疏结构，不关心求解器和优化算法。
class LinearSystemAssembler
{
public:
    // 清空并按整图重新装配 H 与 b（装配完成后 H 已可用）。
    void Assemble(const FactorGraph &graph, const VariableIndex &index,
                  HessianStructure *hessian) const;

    // 只装配给定因子（边缘化等局部线性化场景使用）。
    void AssembleFactors(const std::vector<Factor *> &factors, const VariableIndex &index,
                         HessianStructure *hessian) const;

    // 增量重装配：只重新线性化 factor_indices 指定的因子，
    // 其余因子在 H、b 中的贡献保持不变。返回 false 表示结构对不上，需要全量装配。
    bool AssembleIncremental(const FactorGraph &graph, const std::vector<int> &factor_indices,
                             const VariableIndex &index, HessianStructure *hessian) const;

    // 单个因子对 H、b 的贡献。
    void LinearizeFactor(const Factor &factor, const VariableIndex &index,
                         HessianStructure *hessian) const;
};

#endif // __CORE_LINEAR_LINEAR_SYSTEM_ASSEMBLER_H__
