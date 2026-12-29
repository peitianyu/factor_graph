#ifndef __CORE_OPTIMIZER_OPTIMIZER_H__
#define __CORE_OPTIMIZER_OPTIMIZER_H__

#include <cstddef>
#include <memory>

#include "core/graph/factor_graph.h"
#include "core/linear/hessian_structure.h"
#include "core/linear/variable_index.h"
#include "core/types/config.h"

class LinearSolver;
class Marginalizer;
class OptimizationAlgorithm;

// 优化编排层：只负责把 索引 -> 装配 -> 求解 -> 更新 -> 收敛判断 串起来，
// 具体用哪种算法、哪个求解器由注入的策略决定。
class Optimizer
{
public:
    explicit Optimizer(const core::OptimizationOption &option = core::OptimizationOption());
    ~Optimizer();

    Optimizer(const Optimizer &) = delete;
    Optimizer &operator=(const Optimizer &) = delete;

    // 算法策略，默认 GaussNewton。
    void SetAlgorithm(std::unique_ptr<OptimizationAlgorithm> algorithm);

    // 线性求解器，默认 SparseCholeskySolver。
    void SetSolver(std::unique_ptr<LinearSolver> solver);

    // 可选的边缘化扩展，不持有所有权；为空时不介入优化流程。
    void SetMarginalizer(Marginalizer *marginalizer);

    const core::OptimizationOption &GetOption() const { return m_option; }
    void SetOption(const core::OptimizationOption &option) { m_option = option; }

    // 返回 true 表示收敛。
    bool Optimize(FactorGraph *graph);

private:
    static double ComputeErrorNormSquared(const FactorGraph &graph);

    // 图结构变化时才重建变量索引与稀疏结构，未变化时复用上一轮的缓存。
    void PrepareIndexAndHessian(const FactorGraph &graph);

private:
    core::OptimizationOption m_option;
    std::unique_ptr<OptimizationAlgorithm> m_algorithm;
    std::unique_ptr<LinearSolver> m_solver;
    Marginalizer *m_marginalizer = nullptr;

    // 跨轮/跨次优化复用的缓存。
    VariableIndex m_index;
    HessianStructure m_hessian;
    std::size_t m_structure_signature = 0;
    bool m_has_index = false;
};

#endif // __CORE_OPTIMIZER_OPTIMIZER_H__
