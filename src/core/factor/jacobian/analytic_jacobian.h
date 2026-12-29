#ifndef __CORE_FACTOR_ANALYTIC_JACOBIAN_H__
#define __CORE_FACTOR_ANALYTIC_JACOBIAN_H__

#include <functional>

#include "core/factor/jacobian/jacobian_strategy.h"

// 解析微分策略：由因子提供一个回调，直接给出闭式雅可比。
// 因子类可以选择不继承策略，只在构造时注入回调。
class AnalyticJacobian : public JacobianStrategy
{
public:
    using Callback = std::function<core::JacobianMatrix(const Factor &factor, int idx)>;

    explicit AnalyticJacobian(Callback callback);

    core::JacobianMatrix Compute(const Factor &factor, int idx) const override;

private:
    Callback m_callback;
};

#endif // __CORE_FACTOR_ANALYTIC_JACOBIAN_H__
