#ifndef __TEST_MARGINALIZATION_H__
#define __TEST_MARGINALIZATION_H__

#include <cmath>
#include <iostream>
#include <map>
#include <vector>

#include <Eigen/Core>

#include "core/marginalization/schur_complement_marginalizer.h"
#include "core/optimizer/optimizer.h"
#include "bivariate_factor.h"
#include "variable_type.h"

// 边缘化自检：在一个已收敛的位姿图上做 Schur 补边缘化，
// 再重新优化，保留变量的解不应发生明显变化。
class TestMarginalization
{
public:
    bool Run()
    {
        FactorGraph graph;
        std::vector<Pose2d *> poses = BuildGraph(&graph);

        core::OptimizationOption option;
        Optimizer optimizer(option);
        if (!optimizer.Optimize(&graph))
        {
            std::cout << "Initial optimization did not converge." << std::endl;
            return false;
        }

        std::vector<int> retained_ids = {1, 3, 5, 7, 8, 9, 10, 11};
        std::map<int, Eigen::Vector3d> before;
        for (int id : retained_ids)
            before[id] = poses[id]->Pose();

        // 边缘化 2/4/6 三个位姿, 保留 1/3/5/7 上的先验。
        std::vector<Variable *> to_marginalize = {poses[2], poses[4], poses[6]};
        SchurComplementMarginalizer marginalizer(to_marginalize);
        if (!marginalizer.Marginalize(&graph))
        {
            std::cout << "Marginalization failed." << std::endl;
            return false;
        }
        for (int id : {2, 4, 6})
            poses[id] = nullptr; // 已被图释放

        Optimizer post_optimizer(option);
        if (!post_optimizer.Optimize(&graph))
        {
            std::cout << "Post-marginalization optimization did not converge." << std::endl;
            return false;
        }

        double max_shift = 0.0;
        for (int id : retained_ids)
        {
            const Eigen::Vector3d after = poses[id]->Pose();
            const Eigen::Vector3d delta = after - before[id];
            const double shift = std::max(delta.head<2>().norm(), std::abs(delta(2)));
            max_shift = std::max(max_shift, shift);
        }

        const bool ok = max_shift < kTolerance;
        std::cout << "Marginalization: max retained-pose shift = " << max_shift << " ("
                  << (ok ? "PASSED" : "FAILED") << ")" << std::endl;
        return ok;
    }

private:
    static constexpr double kTolerance = 1e-3;

    // 12 个位姿围成一圈, 固定第 0 个, 初值带确定性扰动。
    std::vector<Pose2d *> BuildGraph(FactorGraph *graph)
    {
        const int n = 12;
        const double radius = 5.0;
        std::vector<Eigen::Vector3d> truth(n);
        for (int i = 0; i < n; ++i)
        {
            const double theta = 2.0 * M_PI * i / n;
            truth[i] = Eigen::Vector3d(radius * std::cos(theta), radius * std::sin(theta),
                                       theta + M_PI / 2.0);
        }

        std::vector<Pose2d *> poses;
        for (int i = 0; i < n; ++i)
        {
            Pose2d *p = new Pose2d(truth[i] + Eigen::Vector3d(0.08 * std::sin(3.0 * i),
                                                              0.08 * std::cos(2.0 * i), 0.02));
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
            // 确定性测量噪声，让最优解不再恰好是零误差。
            const double noise_x = 0.03 * std::sin(1.7 * i);
            const double noise_y = 0.03 * std::cos(2.3 * i);
            const double noise_yaw = 0.01 * std::sin(0.9 * i);
            graph->AddFactor(new Pose2PoseFactor(poses[i], poses[j], local(0) + noise_x,
                                                 local(1) + noise_y, dyaw + noise_yaw, sqrt_info));
        }
        return poses;
    }

    static double NormalizeAngle(double theta_rad)
    {
        constexpr double kPI = 3.14159265358979323846;
        constexpr double k2PI = 2.0 * kPI;
        return (theta_rad - k2PI * std::floor((theta_rad + kPI) / k2PI));
    }
};

#endif // __TEST_MARGINALIZATION_H__
