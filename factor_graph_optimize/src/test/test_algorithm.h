#ifndef __TEST_ALGORITHM_H__
#define __TEST_ALGORITHM_H__

#include <cmath>
#include <iostream>
#include <vector>

#include <Eigen/Core>

#include "core/optimizer/levenberg_marquardt_algorithm.h"
#include "core/optimizer/optimizer.h"
#include "bivariate_factor.h"
#include "variable_type.h"

// 算法策略自检：同一个带噪位姿图上，GaussNewton 与 LevenbergMarquardt
// 应当收敛到同一个目标函数值。
class TestAlgorithm
{
public:
    bool Run()
    {
        FactorGraph gn_graph;
        FactorGraph lm_graph;
        BuildGraph(&gn_graph);
        BuildGraph(&lm_graph);

        core::OptimizationOption option;
        Optimizer gn(option);
        if (!gn.Optimize(&gn_graph))
        {
            std::cout << "GaussNewton did not converge." << std::endl;
            return false;
        }

        Optimizer lm(option);
        lm.SetAlgorithm(std::unique_ptr<OptimizationAlgorithm>(new LevenbergMarquardtAlgorithm()));
        if (!lm.Optimize(&lm_graph))
        {
            std::cout << "LevenbergMarquardt did not converge." << std::endl;
            return false;
        }

        const double gn_error = TotalError(gn_graph);
        const double lm_error = TotalError(lm_graph);
        const bool ok = std::abs(gn_error - lm_error) < kTolerance * (1.0 + gn_error);
        std::cout << "Algorithm check: GN error = " << gn_error << ", LM error = " << lm_error
                  << " (" << (ok ? "PASSED" : "FAILED") << ")" << std::endl;
        return ok;
    }

private:
    static constexpr double kTolerance = 1e-6;

    static double TotalError(const FactorGraph &graph)
    {
        double error = 0.0;
        for (Factor *factor : graph.GetFactors())
            error += 0.5 * factor->WeightedError().squaredNorm();
        return error;
    }

    // 6 个位姿围成一圈，初值带确定性扰动。
    void BuildGraph(FactorGraph *graph)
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
            Pose2d *p = new Pose2d(truth[i] + Eigen::Vector3d(0.15 * std::sin(2.0 * i),
                                                              0.15 * std::cos(3.0 * i), 0.05));
            graph->AddVariable(p);
            poses.push_back(p);
        }
        poses[0]->fixed = true;

        const Eigen::Matrix3d sqrt_info = Eigen::Matrix3d::Identity();
        for (int i = 0; i < n; ++i)
        {
            const int j = (i + 1) % n;
            const Eigen::Vector2d dp(truth[j](0) - truth[i](0), truth[j](1) - truth[i](1));
            const Eigen::Matrix2d Rt =
                Eigen::Rotation2Dd(truth[i](2)).toRotationMatrix().transpose();
            const Eigen::Vector2d local = Rt * dp;
            const double dyaw = NormalizeAngle(truth[j](2) - truth[i](2));
            graph->AddFactor(new Pose2PoseFactor(poses[i], poses[j], local(0) + 0.02 * std::sin(i),
                                                 local(1) - 0.02 * std::cos(i), dyaw, sqrt_info));
        }
    }

    static double NormalizeAngle(double theta_rad)
    {
        constexpr double kPI = 3.14159265358979323846;
        constexpr double k2PI = 2.0 * kPI;
        return (theta_rad - k2PI * std::floor((theta_rad + kPI) / k2PI));
    }
};

#endif // __TEST_ALGORITHM_H__
