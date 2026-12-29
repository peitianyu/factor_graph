#ifndef __CORE_OPTIMIZER_GAUSS_NEWTON_ALGORITHM_H__
#define __CORE_OPTIMIZER_GAUSS_NEWTON_ALGORITHM_H__

#include "core/optimizer/optimization_algorithm.h"

// 高斯-牛顿：直接使用 JtJ 与 Jt e 构造的系统。
// 误差必须下降才接受该步，否则由 Optimizer 回退步长重试（阻尼高斯-牛顿）；
// 回退到最小步长仍无法下降时结束优化。
class GaussNewtonAlgorithm : public OptimizationAlgorithm
{
public:
    const char *Name() const override { return "GaussNewton"; }

    bool AcceptStep(double current_error, double new_error) override
    {
        return new_error <= current_error;
    }

    bool ContinueAfterRejection() const override { return false; }
};

#endif // __CORE_OPTIMIZER_GAUSS_NEWTON_ALGORITHM_H__
