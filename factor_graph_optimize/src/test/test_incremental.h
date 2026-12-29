#ifndef __TEST_INCREMENTAL_H__
#define __TEST_INCREMENTAL_H__

#include <cmath>
#include <iostream>
#include <vector>

#include <Eigen/Core>

#include "core/linear/hessian_structure.h"
#include "core/linear/linear_system_assembler.h"
#include "core/linear/variable_index.h"
#include "bivariate_factor.h"
#include "variable_type.h"

// 增量重装配自检：
// 1) 结构不变时复用稀疏结构（不再 setFromTriplets）
// 2) 只重新线性化受影响的因子，H、b 应与全量装配完全一致
class TestIncremental
{
public:
    bool Run()
    {
        FactorGraph graph;
        std::vector<Pose2d *> poses = BuildGraph(&graph);

        VariableIndex index;
        index.Build(graph);
        LinearSystemAssembler assembler;

        // 全量装配
        HessianStructure hessian;
        hessian.Reset(index.TotalDim());
        assembler.Assemble(graph, index, &hessian);
        const bool first_full = !hessian.StructureReused();

        // 再来一次：结构没变，应该走复用路径
        assembler.Assemble(graph, index, &hessian);
        const bool reused = hessian.StructureReused();
        std::cout << "Incremental: structure reuse on unchanged graph = " << reused << " ("
                  << (first_full && reused ? "PASSED" : "FAILED") << ")" << std::endl;

        // 扰动 pose 2，只重新线性化与它相连的因子
        poses[2]->Plus(Eigen::Vector3d(0.05, -0.03, 0.02));
        std::vector<int> affected;
        for (int i = 0; i < graph.NumFactors(); ++i)
        {
            Factor *factor = graph.FactorAt(i);
            for (int k = 0; k < factor->NumVariables(); ++k)
            {
                if (factor->VariableAt(k) == poses[2])
                {
                    affected.push_back(i);
                    break;
                }
            }
        }
        const bool incremental_ok = assembler.AssembleIncremental(graph, affected, index, &hessian);

        // 全量装配一份作为参照
        HessianStructure reference;
        reference.Reset(index.TotalDim());
        assembler.Assemble(graph, index, &reference);

        const double h_diff = (core::Matrix(hessian.H()) - core::Matrix(reference.H()))
                                  .cwiseAbs()
                                  .maxCoeff();
        const double b_diff = (hessian.b() - reference.b()).cwiseAbs().maxCoeff();
        const bool ok = incremental_ok && reused && h_diff < kTolerance && b_diff < kTolerance;
        std::cout << "Incremental: re-linearized " << affected.size() << "/" << graph.NumFactors()
                  << " factors, max|dH| = " << h_diff << ", max|db| = " << b_diff << " ("
                  << (ok ? "PASSED" : "FAILED") << ")" << std::endl;
        return ok;
    }

private:
    static constexpr double kTolerance = 1e-12;

    // 6 个位姿围成一圈。
    static std::vector<Pose2d *> BuildGraph(FactorGraph *graph)
    {
        const int n = 6;
        std::vector<Eigen::Vector3d> truth(n);
        for (int i = 0; i < n; ++i)
        {
            const double theta = 2.0 * M_PI * i / n;
            truth[i] = Eigen::Vector3d(4.0 * std::cos(theta), 4.0 * std::sin(theta), theta);
        }

        std::vector<Pose2d *> poses;
        for (int i = 0; i < n; ++i)
        {
            Pose2d *p = new Pose2d(truth[i]);
            graph->AddVariable(p);
            poses.push_back(p);
        }
        poses[0]->fixed = true;

        for (int i = 0; i < n; ++i)
        {
            const int j = (i + 1) % n;
            const Eigen::Vector2d dp(truth[j](0) - truth[i](0), truth[j](1) - truth[i](1));
            const Eigen::Matrix2d Rt =
                Eigen::Rotation2Dd(truth[i](2)).toRotationMatrix().transpose();
            const Eigen::Vector2d local = Rt * dp;
            graph->AddFactor(new Pose2PoseFactor(poses[i], poses[j], local(0), local(1),
                                                 truth[j](2) - truth[i](2),
                                                 Eigen::Matrix3d::Identity()));
        }
        return poses;
    }
};

#endif // __TEST_INCREMENTAL_H__
