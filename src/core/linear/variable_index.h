#ifndef __CORE_LINEAR_VARIABLE_INDEX_H__
#define __CORE_LINEAR_VARIABLE_INDEX_H__

#include <map>
#include <vector>

#include "core/graph/factor_graph.h"
#include "core/types/index.h"

// 变量索引：把图里的变量映射到 H / b 中的块位置。
// 只处理自由变量（fixed 变量不占列）。
class VariableIndex
{
public:
    // 依据当前图重建索引。
    void Build(const FactorGraph &graph);

    // 依据显式给出的变量顺序重建索引（边缘化等局部线性化场景使用）。
    void BuildFromVariables(const std::vector<Variable *> &variables);

    int TotalDim() const { return m_total_dim; }

    int NumVariables() const { return static_cast<int>(m_variables.size()); }

    bool Contains(const Variable *var) const;

    // 变量在 H 中的块位置，未索引到会触发断言。
    const core::VariableOrdering &Ordering(const Variable *var) const;

    // 按索引顺序排列的自由变量。
    const std::vector<Variable *> &Variables() const { return m_variables; }

private:
    std::map<const Variable *, core::VariableOrdering> m_lookup;
    std::vector<Variable *> m_variables;
    int m_total_dim = 0;
};

#endif // __CORE_LINEAR_VARIABLE_INDEX_H__
