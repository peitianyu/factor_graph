#ifndef __CORE_GRAPH_FACTOR_GRAPH_H__
#define __CORE_GRAPH_FACTOR_GRAPH_H__

#include <cstddef>
#include <vector>

#include "core/factor/factor.h"
#include "core/variable/variable.h"

// 因子图领域模型：只管理变量与因子的容器和查询，
// 不承担线性化、装配和求解职责。
// 图拥有变量与因子的所有权，删除操作会释放对应对象。
class FactorGraph
{
public:
    FactorGraph() = default;
    ~FactorGraph()
    {
        for (Factor *f : m_factors) { delete f; }
        for (Variable *v : m_variables) { delete v; }
    }

    void AddFactor(Factor *f);
    void AddVariable(Variable *v);

    // 增量更新：删除因子；删除变量（仍被因子引用时拒绝删除）。
    bool RemoveFactor(Factor *f);
    bool RemoveVariable(Variable *v);

    bool HasFactor(const Factor *f) const;
    bool HasVariable(const Variable *v) const;

    const std::vector<Variable *> &GetVariables() const { return m_variables; }
    std::vector<Variable *> &GetVariables() { return m_variables; }

    std::vector<Factor *> &GetFactors() { return m_factors; }
    const std::vector<Factor *> &GetFactors() const { return m_factors; }

    int NumVariables() const { return static_cast<int>(m_variables.size()); }
    int NumFactors() const { return static_cast<int>(m_factors.size()); }

    Variable *VariableAt(int idx) { return m_variables[idx]; }
    Factor *FactorAt(int idx) { return m_factors[idx]; }

    const Variable *VariableAt(int idx) const { return m_variables[idx]; }
    const Factor *FactorAt(int idx) const { return m_factors[idx]; }

    // 图结构指纹：变量/因子的增删以及变量的固定状态都会改变它，
    // 用于判断缓存下来的变量索引与稀疏结构是否还能复用。
    std::size_t StructureSignature() const;

    // 边缘化（marginalization 模块）在图层面需要的能力已经由
    // RemoveFactor / RemoveVariable / AddFactor 组合提供。

private:
    std::vector<Variable *> m_variables;
    std::vector<Factor *> m_factors;
};

#endif // __CORE_GRAPH_FACTOR_GRAPH_H__
