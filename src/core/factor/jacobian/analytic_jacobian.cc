#include "core/factor/jacobian/analytic_jacobian.h"

#include "core/factor/factor.h"
#include "core/base/assert.h"

AnalyticJacobian::AnalyticJacobian(Callback callback)
    : m_callback(std::move(callback))
{
}

core::JacobianMatrix AnalyticJacobian::Compute(const Factor &factor, int idx) const
{
    GRAPH_ASSERT(m_callback != nullptr);
    if (!m_callback)
        return core::JacobianMatrix();
    return m_callback(factor, idx);
}
