#ifndef __CORE_OPTIMIZER_CONVERGENCE_CHECKER_H__
#define __CORE_OPTIMIZER_CONVERGENCE_CHECKER_H__

#include "core/types/config.h"

// 收敛判断：只看误差变化与迭代次数，与算法和求解器无关。
class ConvergenceChecker
{
public:
    explicit ConvergenceChecker(const core::OptimizationOption &option);

    // 返回 false 表示应当结束迭代；*converged 标明是收敛结束还是异常/上限结束。
    bool Check(int iteration, double current_error, double new_error, bool *converged) const;

private:
    core::OptimizationOption m_option;
};

#endif // __CORE_OPTIMIZER_CONVERGENCE_CHECKER_H__
