#ifndef __CORE_FACTOR_AUTO_DIFF_JACOBIAN_H__
#define __CORE_FACTOR_AUTO_DIFF_JACOBIAN_H__

#include "core/factor/jacobian/jacobian_strategy.h"
#include "core/factor/jacobian/numerical_jacobian.h"

// 自动微分策略：预留接口。
// 后续接入对偶数/模板化标量时，只需替换 Compute 的实现，
// 在此之前回退到数值微分，保证因子图仍然可优化。
class AutoDiffJacobian : public JacobianStrategy
{
public:
    core::JacobianMatrix Compute(const Factor &factor, int idx) const override;

private:
    NumericalJacobian m_fallback;
};

#endif // __CORE_FACTOR_AUTO_DIFF_JACOBIAN_H__
