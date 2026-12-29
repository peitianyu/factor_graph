#ifndef __CORE_FACTOR_AUTODIFF_FACTOR_H__
#define __CORE_FACTOR_AUTODIFF_FACTOR_H__

#include <vector>

#include "core/types/jet_state.h"

// 自动微分能力（混入接口）：因子只写一遍残差，用对偶数标量求值，
// 导数分量里就带着雅可比，由 AutoDiffJacobian 读出来。
// 没实现这个接口的因子会回退到数值微分。
class AutoDiffFactor
{
public:
    virtual ~AutoDiffFactor() = default;

    // states[i] 是第 i 个变量状态的对偶数形式（标量状态或 3d 位姿），
    // 每个分量的 derivatives() 是对该变量的导数。
    virtual bool JetError(const std::vector<core::JetState> &states,
                          core::JetVector *error) const = 0;
};

#endif // __CORE_FACTOR_AUTODIFF_FACTOR_H__
