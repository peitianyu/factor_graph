#ifndef __CORE_FACTOR_AUTO_DIFF_JACOBIAN_H__
#define __CORE_FACTOR_AUTO_DIFF_JACOBIAN_H__

#include "core/factor/jacobian/jacobian_strategy.h"
#include "core/factor/jacobian/numerical_jacobian.h"

// 自动微分策略：把变量状态 Jet 化后调用因子的 JetError，
// 直接从对偶数的导数分量里读出雅可比，没有截断误差，也不需要手推导数。
// 因子没实现 AutoDiffFactor，或者变量是流形变量（没有标量状态）时回退数值微分。
class AutoDiffJacobian : public JacobianStrategy
{
public:
    core::JacobianMatrix Compute(const Factor &factor, int idx) const override;

private:
    NumericalJacobian m_fallback;
};

#endif // __CORE_FACTOR_AUTO_DIFF_JACOBIAN_H__
