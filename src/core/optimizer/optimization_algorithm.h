#ifndef __CORE_OPTIMIZER_OPTIMIZATION_ALGORITHM_H__
#define __CORE_OPTIMIZER_OPTIMIZATION_ALGORITHM_H__

class HessianStructure;

// 优化算法策略：决定每一轮如何修正线性系统、以及候选步是否被接受。
// 编排流程（装配 -> 求解 -> 更新 -> 收敛判断）由 Optimizer 负责。
class OptimizationAlgorithm
{
public:
    virtual ~OptimizationAlgorithm() = default;

    virtual const char *Name() const = 0;

    // 线性求解前的准备，例如 LM 在这里给 H 加阻尼。
    virtual void PrepareLinearSystem(HessianStructure * /*hessian*/) {}

    // 评估候选步：返回 false 表示拒绝（Optimizer 会回滚并尝试更小的步长）。
    virtual bool AcceptStep(double /*current_error*/, double /*new_error*/) { return true; }

    // 候选步被拒绝后调整内部状态（例如 LM 加大阻尼）。
    virtual void OnStepRejected() {}

    // 所有回退步长都被拒绝后，是否允许在下一轮用新的线性系统继续尝试。
    // 返回 false 表示当前迭代点已经无法下降，优化应当结束。
    virtual bool ContinueAfterRejection() const { return false; }
};

#endif // __CORE_OPTIMIZER_OPTIMIZATION_ALGORITHM_H__
