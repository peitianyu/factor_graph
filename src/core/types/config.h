#ifndef __CORE_TYPES_CONFIG_H__
#define __CORE_TYPES_CONFIG_H__

// 配置项：优化流程的可调参数，只由 optimizer 层消费。
namespace core
{

struct OptimizationOption
{
    int max_iterations = 3000;        // Maximum number of iterations.
    double relative_error_th = 1e-5;  // Maximum relative error decrease.
    double absolute_error_th = 1e-5;  // Maximum absolute error decrease.
    int max_backtrack_trials = 8;     // 单次迭代内允许的步长回退次数。
};

} // namespace core

#endif // __CORE_TYPES_CONFIG_H__
