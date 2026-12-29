#ifndef __TEST_JACOBIAN_H__
#define __TEST_JACOBIAN_H__

#include <iostream>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "core/factor/jacobian/auto_diff_jacobian.h"
#include "core/factor/jacobian/numerical_jacobian.h"
#include "core/optimizer/optimizer.h"
#include "bivariate_factor.h"
#include "univariate_factor.h"
#include "variable_type.h"

// 解析微分策略与数值微分的一致性自检：
// 解析雅可比写错是静默错误，这里用数值微分作为参照物把它暴露出来。
class TestJacobian
{
public:
    ~TestJacobian()
    {
        for (Variable *v : m_owned)
            delete v;
    }

    bool Run()
    {
        bool ok = true;
        ok &= Check("Pose2PoseFactor", MakePose2Pose());
        ok &= Check("RotVec2RotVecFactor", MakeRotVec2RotVec());
        ok &= Check("GPSFactor", MakeGPS());
        ok &= CheckAutoDiffOptimization();
        ok &= CheckAutoDiffOptimization3d();
        std::cout << (ok ? "Jacobian check PASSED" : "Jacobian check FAILED") << std::endl;
        return ok;
    }

private:
    static constexpr double kTolerance = 1e-5;
    static constexpr double kOptimizationTolerance = 1e-6;

    // 比较每个变量的解析雅可比与数值雅可比，并顺带验证自动微分策略。
    static bool Check(const char *name, Factor *factor)
    {
        const NumericalJacobian numerical;
        const AutoDiffJacobian autodiff;
        bool ok = true;
        for (int i = 0; i < factor->NumVariables(); ++i)
        {
            const Eigen::MatrixXd analytic = factor->Jacobian(i);
            const Eigen::MatrixXd reference = numerical.Compute(*factor, i);
            const double diff = (analytic - reference).cwiseAbs().maxCoeff();
            const Eigen::MatrixXd ad = autodiff.Compute(*factor, i);
            const double ad_diff = (ad - reference).cwiseAbs().maxCoeff();
            std::cout << name << " var " << i << ": max|analytic - numerical| = " << diff
                      << ", max|autodiff - numerical| = " << ad_diff << std::endl;
            if (!(diff < kTolerance) || !(ad_diff < kTolerance))
                ok = false;
        }
        delete factor; // 变量由本测试持有, 因子不负责释放
        return ok;
    }

    template <class V>
    V *Own(V *v)
    {
        m_owned.push_back(v);
        return v;
    }

    // 2D 位姿-位姿因子，带非零旋转与平移。
    Factor *MakePose2Pose()
    {
        Pose2d *a = Own(new Pose2d(0.3, -0.7, 0.4));
        Pose2d *b = Own(new Pose2d(1.9, 0.2, 1.1));
        return new Pose2PoseFactor(a, b, 1.2, 0.5, 0.3, Eigen::Matrix3d::Identity());
    }

    // 3D 位姿-位姿因子，残差非零且旋转分量不可忽略。
    Factor *MakeRotVec2RotVec()
    {
        Pose3D *a = Own(new Pose3D(Eigen::Vector3d(0.4, -1.2, 2.0), Eigen::Vector3d(0.2, -0.3, 0.5)));
        Pose3D *b = Own(new Pose3D(Eigen::Vector3d(1.5, 0.8, 1.2), Eigen::Vector3d(-0.4, 0.6, 0.1)));
        Pose3D measurement(
            Eigen::Vector3d(0.9, 1.7, -0.6),
            Eigen::Quaterniond(Eigen::AngleAxisd(0.7, Eigen::Vector3d(0.3, -0.5, 0.8).normalized())));
        return new RotVec2RotVecFactor(a, b, measurement, Eigen::MatrixXd::Identity(6, 6));
    }

    // 一元的 GPS 因子（解析雅可比为单位阵）。
    Factor *MakeGPS()
    {
        Point2d *p = Own(new Point2d(Eigen::Vector2d(0.9, -0.3)));
        return new GPSFactor(p, Eigen::Vector2d(0.1, 0.2));
    }

    // 端到端：同一张 2d 位姿图，解析策略与自动微分策略应优化到同一个解。
    bool CheckAutoDiffOptimization()
    {
        double analytic_error = 0.0;
        double autodiff_error = 0.0;
        if (!OptimizeCircle(false, &analytic_error) || !OptimizeCircle(true, &autodiff_error))
            return false;

        const bool ok = std::abs(analytic_error - autodiff_error) <
                        kOptimizationTolerance * (1.0 + analytic_error);
        std::cout << "AutoDiff end-to-end: analytic error = " << analytic_error
                  << ", autodiff error = " << autodiff_error << " ("
                  << (ok ? "PASSED" : "FAILED") << ")" << std::endl;
        return ok;
    }

    static bool OptimizeCircle(bool use_autodiff, double *final_error)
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
            Pose2d *p = new Pose2d(truth[i] + Eigen::Vector3d(0.15 * std::sin(2.0 * i),
                                                              0.15 * std::cos(3.0 * i), 0.05));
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
                poses[i], poses[j], local(0) + 0.02 * std::sin(i), local(1) - 0.02 * std::cos(i),
                truth[j](2) - truth[i](2), Eigen::Matrix3d::Identity());
            if (use_autodiff)
                factor->SetJacobianStrategy(
                    std::unique_ptr<JacobianStrategy>(new AutoDiffJacobian()));
            graph.AddFactor(factor);
        }

        const core::OptimizationOption option;
        Optimizer optimizer(option);
        if (!optimizer.Optimize(&graph))
            return false;

        *final_error = 0.0;
        for (Factor *factor : graph.GetFactors())
            *final_error += 0.5 * factor->WeightedError().squaredNorm();
        return true;
    }

    // 端到端 3d：流形变量（Pose3D）上的自动微分与解析策略应得到同一个解。
    bool CheckAutoDiffOptimization3d()
    {
        double analytic_error = 0.0;
        double autodiff_error = 0.0;
        if (!OptimizeCircle3d(false, &analytic_error) ||
            !OptimizeCircle3d(true, &autodiff_error))
            return false;

        const bool ok = std::abs(analytic_error - autodiff_error) <
                        kOptimizationTolerance * (1.0 + analytic_error);
        std::cout << "AutoDiff 3d end-to-end: analytic error = " << analytic_error
                  << ", autodiff error = " << autodiff_error << " ("
                  << (ok ? "PASSED" : "FAILED") << ")" << std::endl;
        return ok;
    }

    static bool OptimizeCircle3d(bool use_autodiff, double *final_error)
    {
        const int n = 6;
        std::vector<Pose3D *> truth;
        std::vector<Pose3D *> poses;
        for (int i = 0; i < n; ++i)
        {
            const double theta = 2.0 * M_PI * i / n;
            const Eigen::Vector3d point(4.0 * std::cos(theta), 4.0 * std::sin(theta), 0.5 * i);
            const Eigen::Matrix3d rotation = so3::Exp(Eigen::Vector3d(0.0, 0.0, theta));
            truth.push_back(new Pose3D(point, RotVec(Eigen::Quaterniond(rotation))));
            poses.push_back(new Pose3D(point + Eigen::Vector3d(0.08 * std::sin(2.0 * i),
                                                               0.08 * std::cos(3.0 * i), 0.05),
                                       RotVec(Eigen::Quaterniond(rotation *
                                                                 so3::Exp(Eigen::Vector3d(0.02, -0.03, 0.02))))));
        }

        FactorGraph graph;
        for (Pose3D *pose : poses)
            graph.AddVariable(pose);
        poses[0]->fixed = true;

        for (int i = 0; i < n; ++i)
        {
            const int j = (i + 1) % n;
            const Eigen::Matrix3d R_i = truth[i]->Rot().ToRotationMatrix();
            const Eigen::Matrix3d R_j = truth[j]->Rot().ToRotationMatrix();
            const Eigen::Vector3d t_ij = R_i.transpose() * (truth[j]->Point() - truth[i]->Point());
            const Eigen::Matrix3d R_ij = R_i.transpose() * R_j;
            const Pose3D measurement(t_ij, RotVec(Eigen::Quaterniond(R_ij)));

            RotVec2RotVecFactor *factor =
                new RotVec2RotVecFactor(poses[i], poses[j], measurement,
                                        Eigen::MatrixXd::Identity(6, 6));
            if (use_autodiff)
                factor->SetJacobianStrategy(
                    std::unique_ptr<JacobianStrategy>(new AutoDiffJacobian()));
            graph.AddFactor(factor);
        }
        for (Pose3D *pose : truth)
            delete pose; // 只用来生成测量

        const core::OptimizationOption option;
        Optimizer optimizer(option);
        if (!optimizer.Optimize(&graph))
            return false;

        *final_error = 0.0;
        for (Factor *factor : graph.GetFactors())
            *final_error += 0.5 * factor->WeightedError().squaredNorm();
        return true;
    }

private:
    std::vector<Variable *> m_owned;
};

#endif // __TEST_JACOBIAN_H__
