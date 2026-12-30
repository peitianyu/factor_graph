#include "core/optimizer/optimizer.h"

#include "core/linear/hessian_structure.h"
#include "core/linear/linear_system_assembler.h"
#include "core/linear/variable_index.h"
#include "core/marginalization/marginalizer.h"
#include "core/optimizer/convergence_checker.h"
#include "core/optimizer/gauss_newton_algorithm.h"
#include "core/optimizer/optimization_algorithm.h"
#include "core/optimizer/state_updater.h"
#include "core/solver/block_sparse_cholesky_solver.h"
#include "core/solver/linear_solver.h"
#include "core/solver/sparse_cholesky_solver.h"
#include "core/base/logging.h"
#include "core/base/assert.h"

Optimizer::Optimizer(const core::OptimizationOption &option)
    : m_option(option),
      m_algorithm(new GaussNewtonAlgorithm()),
      m_solver(new BlockSparseCholeskySolver())
{
}

Optimizer::~Optimizer() = default;

void Optimizer::SetAlgorithm(std::unique_ptr<OptimizationAlgorithm> algorithm)
{
    GRAPH_ASSERT(algorithm != nullptr);
    m_algorithm = std::move(algorithm);
}

void Optimizer::SetSolver(std::unique_ptr<LinearSolver> solver)
{
    GRAPH_ASSERT(solver != nullptr);
    m_solver = std::move(solver);
}

void Optimizer::SetMarginalizer(Marginalizer *marginalizer)
{
    m_marginalizer = marginalizer;
}

bool Optimizer::Optimize(FactorGraph *graph)
{
    GRAPH_ASSERT(graph != nullptr);

    GRAPH_LOG("Started optimization with %i factors and %i variables, algorithm %s, solver %s.",
              graph->NumFactors(), graph->NumVariables(), m_algorithm->Name(), m_solver->Name());

    // 没有因子（或者所有变量都固定）时没有可装配的内容，直接返回。
    if (graph->NumFactors() == 0)
        return true;

    // 边缘化属于可选扩展，在图进入线性化流程之前执行一次。
    if (m_marginalizer != nullptr)
        m_marginalizer->Marginalize(graph);

    const LinearSystemAssembler assembler;
    const StateUpdater state_updater;
    const ConvergenceChecker convergence_checker(m_option);

    PrepareIndexAndHessian(*graph); // 建立变量索引与稀疏结构（结构未变时复用缓存）
    const VariableIndex &index = m_index;
    HessianStructure &hessian = m_hessian;

    double current_error = 0.5 * ComputeErrorNormSquared(*graph); // 用于收敛判断
    GRAPH_LOG("Initial error: %f", current_error);

    bool converged = false;
    for (int iter = 0; iter < m_option.max_iterations; ++iter)
    {
        assembler.Assemble(*graph, index, &hessian); // 因子线性化 + 装配稀疏 H、b
        m_algorithm->PrepareLinearSystem(&hessian);

        core::ErrorVector dx;
        if (!m_solver->Solve(hessian.H(), hessian.b(), &dx)) // 线性求解器求 dx
            return false;

        // 步长回溯：候选步不满足接受条件时按比例缩小重试，
        // 避免线性化误差导致的过冲把误差推高。
        bool accepted = false;
        double step_scale = 1.0;
        double new_error = current_error;
        for (int trial = 0; trial < m_option.max_backtrack_trials; ++trial)
        {
            state_updater.Apply(index, step_scale * dx); // 状态更新器更新变量
            new_error = 0.5 * ComputeErrorNormSquared(*graph);

            if (m_algorithm->AcceptStep(current_error, new_error)) // 算法策略决定是否接受该步
            {
                accepted = true;
                break;
            }

            state_updater.Revert(index, step_scale * dx); // 回滚被拒绝的候选步
            m_algorithm->OnStepRejected();
            step_scale *= 0.5;
        }

        if (!accepted)
        {
            GRAPH_LOG("Iteration %i: step rejected at scale %f, error %f.", iter, step_scale,
                      new_error);
            if (m_algorithm->ContinueAfterRejection())
                continue;
            GRAPH_LOG("No further decrease possible, stop.");
            break;
        }

        GRAPH_LOG("Iteration %i: error %f (step scale %f)", iter, new_error, step_scale);

        if (!convergence_checker.Check(iter, current_error, new_error, &converged))
            break;

        current_error = new_error;
    }
    return converged;
}

void Optimizer::PrepareIndexAndHessian(const FactorGraph &graph)
{
    const std::size_t signature = graph.StructureSignature();
    if (m_has_index && signature == m_structure_signature)
        return; // 图结构没变，沿用上一轮的索引与稀疏结构

    m_index.Build(graph);
    m_hessian.Reset(m_index.TotalDim());

    // 把变量的块结构告诉求解器（块稀疏求解器会用到，其它求解器忽略）。
    std::vector<int> block_sizes;
    block_sizes.reserve(m_index.Variables().size());
    for (const Variable *var : m_index.Variables())
        block_sizes.push_back(static_cast<int>(var->Dim()));
    m_solver->SetBlockSizes(block_sizes);
    m_structure_signature = signature;
    m_has_index = true;
    GRAPH_LOG("Rebuilt variable index: %i free variables, total dim %i.", m_index.NumVariables(),
              m_index.TotalDim());
}

double Optimizer::ComputeErrorNormSquared(const FactorGraph &graph)
{
    // 与线性系统保持同一个目标函数：被优化的量是加权后的残差。
    const std::vector<Factor *> &factors = graph.GetFactors();
    double error = 0.0;
    for (Factor *factor : factors)
        error += factor->WeightedError().squaredNorm();
    return error;
}
