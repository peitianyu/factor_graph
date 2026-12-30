#include "core/graph/factor_graph.h"

#include <algorithm>

#include "core/base/logging.h"
#include "core/base/assert.h"

namespace
{

std::size_t HashValue(std::size_t seed, std::size_t value)
{
    seed ^= value + static_cast<std::size_t>(0x9e3779b97f4a7c15ULL) + (seed << 6) + (seed >> 2);
    return seed;
}

} // namespace

void FactorGraph::AddFactor(Factor *f)
{
    GRAPH_ASSERT(f != nullptr);
    m_factors.push_back(f);
}

void FactorGraph::AddVariable(Variable *v)
{
    GRAPH_ASSERT(v != nullptr);
    m_variables.push_back(v);
}

bool FactorGraph::RemoveFactor(Factor *f)
{
    const auto it = std::find(m_factors.begin(), m_factors.end(), f);
    if (it == m_factors.end())
        return false;

    m_factors.erase(it);
    delete f;
    return true;
}

bool FactorGraph::RemoveVariable(Variable *v)
{
    const auto it = std::find(m_variables.begin(), m_variables.end(), v);
    if (it == m_variables.end())
        return false;

    // 变量还被因子引用时不能删除, 否则因子会持有悬空指针。
    for (const Factor *f : m_factors)
    {
        for (int i = 0; i < f->NumVariables(); ++i)
        {
            if (f->VariableAt(i) == v)
            {
                GRAPH_LOG("Variable is still referenced by a factor, remove the factor first.");
                return false;
            }
        }
    }

    m_variables.erase(it);
    delete v;
    return true;
}

bool FactorGraph::HasFactor(const Factor *f) const
{
    return std::find(m_factors.begin(), m_factors.end(), f) != m_factors.end();
}

bool FactorGraph::HasVariable(const Variable *v) const
{
    return std::find(m_variables.begin(), m_variables.end(), v) != m_variables.end();
}

std::size_t FactorGraph::StructureSignature() const
{
    std::size_t signature = 1469598103934665603ULL;
    signature = HashValue(signature, m_variables.size());
    signature = HashValue(signature, m_factors.size());
    for (const Variable *v : m_variables)
        signature = HashValue(signature, reinterpret_cast<std::size_t>(v) ^ (v->fixed ? 1U : 0U));
    for (const Factor *f : m_factors)
        signature = HashValue(signature, reinterpret_cast<std::size_t>(f));
    return signature;
}
