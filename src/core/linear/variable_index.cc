#include "core/linear/variable_index.h"

#include "core/base/assert.h"

void VariableIndex::Build(const FactorGraph &graph)
{
    BuildFromVariables(graph.GetVariables());
}

void VariableIndex::BuildFromVariables(const std::vector<Variable *> &variables)
{
    m_lookup.clear();
    m_variables.clear();
    m_total_dim = 0;

    for (int i = 0, var_idx = 0, count = variables.size(); i < count; ++i)
    {
        Variable *var = variables[i];
        if (var->fixed)
            continue;
        if (m_lookup.count(var) != 0)
            continue; // 同一个变量只索引一次

        const int v_dim = var->Dim();
        m_lookup[var] = core::VariableOrdering().SetDim(v_dim).SetIdx(var_idx);
        m_variables.push_back(var);
        var_idx += v_dim;
        m_total_dim += v_dim;
    }
}

bool VariableIndex::Contains(const Variable *var) const
{
    return m_lookup.count(var) != 0;
}

const core::VariableOrdering &VariableIndex::Ordering(const Variable *var) const
{
    GRAPH_ASSERT(m_lookup.count(var) != 0);
    return m_lookup.find(var)->second;
}
