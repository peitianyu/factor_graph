#ifndef __CORE_FACTOR_JACOBIAN_STRATEGY_H__
#define __CORE_FACTOR_JACOBIAN_STRATEGY_H__

#include "core/types/common.h"

class Factor;
class Variable;

// 雅可比计算策略：只负责“给定因子与变量，算出 dError/dVariable”。
// 残差模型本身不再关心导数怎么算，因此策略可以自由替换
// （数值微分 / 解析微分 / 自动微分）。
class JacobianStrategy
{
public:
    virtual ~JacobianStrategy() = default;

    // 因子对第 idx 个变量的雅可比，形状为 [factor.Dim(), variable.Dim()]。
    virtual core::JacobianMatrix Compute(const Factor &factor, int idx) const = 0;

    // 便捷入口：直接对给定变量求导。
    virtual core::JacobianMatrix ComputeWrt(const Factor &factor, Variable *var) const;
};

#endif // __CORE_FACTOR_JACOBIAN_STRATEGY_H__
