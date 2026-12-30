#include "core/optimizer/state_updater.h"

#include "core/base/assert.h"

void StateUpdater::Apply(const VariableIndex &index, const core::ErrorVector &dx) const
{
    GRAPH_ASSERT(dx.size() == index.TotalDim());

    const std::vector<Variable *> &variables = index.Variables();
    for (int i = 0, count = variables.size(); i < count; ++i)
    {
        Variable *var = variables[i];
        const core::VariableOrdering &ordering = index.Ordering(var);
        var->Plus(dx.segment(ordering.Idx(), ordering.Dim()));
    }
}

void StateUpdater::Revert(const VariableIndex &index, const core::ErrorVector &dx) const
{
    GRAPH_ASSERT(dx.size() == index.TotalDim());

    const std::vector<Variable *> &variables = index.Variables();
    for (int i = 0, count = variables.size(); i < count; ++i)
    {
        Variable *var = variables[i];
        const core::VariableOrdering &ordering = index.Ordering(var);
        var->Plus(-dx.segment(ordering.Idx(), ordering.Dim()));
    }
}
