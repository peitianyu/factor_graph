#ifndef __TEST_BLOCK_SOLVER_H__
#define __TEST_BLOCK_SOLVER_H__

#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "core/linear/hessian_structure.h"
#include "core/linear/linear_system_assembler.h"
#include "core/linear/variable_index.h"
#include "core/solver/block_sparse_cholesky_solver.h"
#include "core/solver/sparse_cholesky_solver.h"
#include "g2o_loader.h"

// 块稀疏 Cholesky 自检：解要与 Eigen 的 SimplicialLDLT 一致，顺便对比耗时。
class TestBlockSolver
{
public:
    bool Run()
    {
        bool ok = true;
        ok &= Check("killian (2d)", &g2o_loader::Load2d, "../dataset/killian.g2o");
        ok &= Check("torus3d (3d)", &g2o_loader::Load3d, "../dataset/torus3d_guess.g2o");
        std::cout << "Block solver: " << (ok ? "PASSED" : "FAILED") << std::endl;
        return ok;
    }

private:
    using Clock = std::chrono::steady_clock;

    static double Ms(Clock::time_point a, Clock::time_point b)
    {
        return std::chrono::duration<double, std::milli>(b - a).count();
    }

    bool Check(const char *name, bool (*load)(const std::string &, FactorGraph *),
               const std::string &file)
    {
        FactorGraph graph;
        if (!load(file, &graph))
            return false;
        graph.GetVariables()[0]->fixed = true;

        VariableIndex index;
        index.Build(graph);
        HessianStructure hessian;
        hessian.Reset(index.TotalDim());
        LinearSystemAssembler assembler;
        assembler.Assemble(graph, index, &hessian);

        std::vector<int> block_sizes;
        for (const Variable *var : index.Variables())
            block_sizes.push_back(static_cast<int>(var->Dim()));

        // 参照：Eigen SimplicialLDLT
        SparseCholeskySolver reference_solver;
        core::ErrorVector reference;
        const auto t0 = Clock::now();
        const bool reference_ok =
            reference_solver.Solve(hessian.H(), hessian.b(), &reference);
        const auto t1 = Clock::now();

        // 块稀疏 Cholesky
        BlockSparseCholeskySolver block_solver;
        block_solver.SetBlockSizes(block_sizes);
        core::ErrorVector solution;
        const auto t2 = Clock::now();
        const bool block_ok = block_solver.Solve(hessian.H(), hessian.b(), &solution);
        const auto t3 = Clock::now();

        if (!reference_ok || !block_ok)
        {
            std::cout << name << ": solve failed" << std::endl;
            return false;
        }

        const double relative =
            (solution - reference).norm() / std::max(1e-30, reference.norm());
        const bool ok = relative < kTolerance;
        std::cout << name << ": block size " << block_solver.BlockSize() << ", |dx - dx_ref|/|dx_ref| = "
                  << relative << " (" << (ok ? "PASSED" : "FAILED") << ")" << std::endl;
        std::cout << "  LDLT " << std::fixed << std::setprecision(2) << Ms(t0, t1)
                  << " ms, block Cholesky " << Ms(t2, t3) << " ms, nnz(L) " << block_solver.FactorNonZeros()
                  << std::endl;
        return ok;
    }

    static constexpr double kTolerance = 1e-8;
};

#endif // __TEST_BLOCK_SOLVER_H__
