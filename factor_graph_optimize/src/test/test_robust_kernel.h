#ifndef __TEST_ROBUST_KERNEL_H__
#define __TEST_ROBUST_KERNEL_H__

#include <cmath>
#include <iostream>
#include <vector>

#include <Eigen/Core>

#include "core/factor/robust_kernel.h"
#include "core/optimizer/optimizer.h"
#include "bivariate_factor.h"
#include "variable_type.h"

// 鲁棒核自检：位姿图里放一条离群边，
// 不加核时解会被拉偏，加 Huber 核后应该更接近真值。
class TestRobustKernel
{
public:
    bool Run()
    {
        double plain_error = 0.0;
        double huber_error = 0.0;
        if (!Optimize(false, &plain_error) || !Optimize(true, &huber_error))
            return false;

        const bool ok = huber_error < plain_error;
        std::cout << "Robust kernel: max|dp| plain = " << plain_error
                  << ", huber = " << huber_error << " (" << (ok ? "PASSED" : "FAILED") << ")"
                  << std::endl;
        return ok;
    }

private:
    // 6 个位姿围成一圈，其中第 0 条边塞进 1m 的离群误差。
    static bool Optimize(bool use_huber, double *max_position_error)
    {
        const int n = 6;
        std::vector<Eigen::Vector3d> truth(n);
        for (int i = 0; i < n; ++i)
        {
            const double theta = 2.0 * M_PI * i / n;
            truth[i] = Eigen::Vector3d(4.0 * std::cos(theta), 4.0 * std::sin(theta), theta);
        }

        FactorGraph graph;
        std::vector<Pose2d *> poses;
        for (int i = 0; i < n; ++i)
        {
            Pose2d *p = new Pose2d(truth[i] + Eigen::Vector3d(0.05 * std::sin(2.0 * i),
                                                              0.05 * std::cos(3.0 * i), 0.02));
            graph.AddVariable(p);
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
            Pose2PoseFactor *factor = new Pose2PoseFactor(
                poses[i], poses[j], local(0), local(1), truth[j](2) - truth[i](2),
                Eigen::Matrix3d::Identity());
            if (use_huber)
                factor->SetRobustKernel(std::unique_ptr<RobustKernel>(new HuberKernel(kHuberDelta)));
            graph.AddFactor(factor);
        }

        // 额外加一条 0-1 的离群观测（真实值和 0-1 那条边一样，只是测量偏了 1m）。
        const Eigen::Vector2d dp01(truth[1](0) - truth[0](0), truth[1](1) - truth[0](1));
        const Eigen::Matrix2d Rt0 =
            Eigen::Rotation2Dd(truth[0](2)).toRotationMatrix().transpose();
        const Eigen::Vector2d local01 = Rt0 * dp01;
        Pose2PoseFactor *outlier = new Pose2PoseFactor(
            poses[0], poses[1], local01(0) + kOutlierOffset, local01(1),
            truth[1](2) - truth[0](2), Eigen::Matrix3d::Identity());
        if (use_huber)
            outlier->SetRobustKernel(std::unique_ptr<RobustKernel>(new HuberKernel(kHuberDelta)));
        graph.AddFactor(outlier);

        const core::OptimizationOption option;
        Optimizer optimizer(option);
        if (!optimizer.Optimize(&graph))
            return false;

        *max_position_error = 0.0;
        for (int i = 0; i < n; ++i)
        {
            const double error = (poses[i]->Position() - truth[i].head<2>()).norm();
            *max_position_error = std::max(*max_position_error, error);
        }
        return true;
    }

    static constexpr double kOutlierOffset = 1.0;
    static constexpr double kHuberDelta = 0.1; // 残差超过 0.1m 就开始降权
};

#endif // __TEST_ROBUST_KERNEL_H__
