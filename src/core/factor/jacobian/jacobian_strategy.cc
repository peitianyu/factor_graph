#include "core/factor/jacobian/jacobian_strategy.h"

#include "core/factor/factor.h"
#include "core/base/assert.h"

core::JacobianMatrix JacobianStrategy::ComputeWrt(const Factor &factor, Variable *var) const
{
    for (int i = 0; i < factor.NumVariables(); ++i)
    {
        if (factor.VariableAt(i) == var)
            return Compute(factor, i);
    }
    GRAPH_ASSERT(false);
    return core::JacobianMatrix();
}
