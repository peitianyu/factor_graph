#ifndef __TEST_BENCHMARK_H__
#define __TEST_BENCHMARK_H__

#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>

#include "core/linear/hessian_structure.h"
#include "core/linear/linear_system_assembler.h"
#include "core/linear/variable_index.h"
#include "core/optimizer/state_updater.h"
#include "core/solver/sparse_cholesky_solver.h"
#include "g2o_loader.h"

// 单轮各阶段耗时剖析：装配 / 求解 / 状态更新 / 误差评估。
// 用来解释"时间花在哪"，也方便改完之后对比。
class TestBenchmark
{
public:
    void Run()
    {
        std::cout << std::left << std::setw(18) << "dataset" << std::right << std::setw(9)
                  << "assemble" << std::setw(9) << "solve" << std::setw(9) << "update"
                  << std::setw(9) << "error" << std::setw(10) << "total"
                  << std::setw(12) << "nnz(H)" << std::setw(12) << "nnz(L)" << std::endl;

        Bench("killian (2d)", &g2o_loader::Load2d, "../dataset/killian.g2o");
        Bench("torus3d (3d)", &g2o_loader::Load3d, "../dataset/torus3d_guess.g2o");
    }

private:
    using Clock = std::chrono::steady_clock;

    static double Ms(Clock::time_point a, Clock::time_point b)
    {
        return std::chrono::duration<double, std::milli>(b - a).count();
    }

    void Bench(const char *name, bool (*load)(const std::string &, FactorGraph *),
               const std::string &file)
    {
        FactorGraph graph;
        if (!load(file, &graph))
        {
            std::cout << name << ": load failed" << std::endl;
            return;
        }
        graph.GetVariables()[0]->fixed = true;

        VariableIndex index;
        index.Build(graph);
        HessianStructure hessian;
        hessian.Reset(index.TotalDim());
        LinearSystemAssembler assembler;
        StateUpdater updater;
        SparseCholeskySolver solver;

        // 先跑几轮让稀疏结构稳定，再计时。
        double error = 0.0;
        for (int warmup = 0; warmup < kWarmupIterations; ++warmup)
        {
            assembler.Assemble(graph, index, &hessian);
            core::ErrorVector dx;
            solver.Solve(hessian.H(), hessian.b(), &dx);
            updater.Apply(index, dx);
        }

        double t_assemble = 0.0, t_solve = 0.0, t_update = 0.0, t_error = 0.0;
        for (int iter = 0; iter < kTimedIterations; ++iter)
        {
            const auto t0 = Clock::now();
            assembler.Assemble(graph, index, &hessian);
            const auto t1 = Clock::now();

            core::ErrorVector dx;
            solver.Solve(hessian.H(), hessian.b(), &dx);
            const auto t2 = Clock::now();

            updater.Apply(index, dx);
            const auto t3 = Clock::now();

            error = 0.0;
            for (Factor *factor : graph.GetFactors())
                error += 0.5 * factor->WeightedError().squaredNorm();
            const auto t4 = Clock::now();

            t_assemble += Ms(t0, t1);
            t_solve += Ms(t1, t2);
            t_update += Ms(t2, t3);
            t_error += Ms(t3, t4);
        }

        const double n = kTimedIterations;
        std::cout << std::left << std::setw(18) << name << std::right << std::fixed
                  << std::setprecision(2) << std::setw(9) << t_assemble / n << std::setw(9)
                  << t_solve / n << std::setw(9) << t_update / n << std::setw(9) << t_error / n
                  << std::setw(10) << (t_assemble + t_solve + t_update + t_error) / n
                  << std::setw(12) << hessian.H().nonZeros() << std::setw(12)
                  << solver.FactorNonZeros() << std::endl;
        std::cout << std::left << std::setw(18) << "  (error after)" << std::right << std::setw(9)
                  << std::scientific << std::setprecision(3) << error << std::endl;
    }

private:
    static constexpr int kWarmupIterations = 3;
    static constexpr int kTimedIterations = 20;
};

#endif // __TEST_BENCHMARK_H__
