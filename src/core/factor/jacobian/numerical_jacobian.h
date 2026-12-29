#ifndef __CORE_FACTOR_NUMERICAL_JACOBIAN_H__
#define __CORE_FACTOR_NUMERICAL_JACOBIAN_H__

#include "core/factor/jacobian/jacobian_strategy.h"

// 数值微分策略：中心差分，通过 Variable::Plus 在切空间上扰动。
// 这是默认策略，因子只要给出残差即可工作。
class NumericalJacobian : public JacobianStrategy
{
public:
    core::JacobianMatrix Compute(const Factor &factor, int idx) const override;

private:
    static constexpr double kStepSize = 1e-5;
};

#endif // __CORE_FACTOR_NUMERICAL_JACOBIAN_H__
