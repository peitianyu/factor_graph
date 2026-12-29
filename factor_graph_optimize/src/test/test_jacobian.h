#ifndef __TEST_JACOBIAN_H__
#define __TEST_JACOBIAN_H__

#include <iostream>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "core/factor/jacobian/numerical_jacobian.h"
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
        std::cout << (ok ? "Jacobian check PASSED" : "Jacobian check FAILED") << std::endl;
        return ok;
    }

private:
    static constexpr double kTolerance = 1e-5;

    // 比较每个变量的解析雅可比与数值雅可比。
    static bool Check(const char *name, Factor *factor)
    {
        const NumericalJacobian numerical;
        bool ok = true;
        for (int i = 0; i < factor->NumVariables(); ++i)
        {
            const Eigen::MatrixXd analytic = factor->Jacobian(i);
            const Eigen::MatrixXd reference = numerical.Compute(*factor, i);
            const double diff = (analytic - reference).cwiseAbs().maxCoeff();
            std::cout << name << " var " << i << ": max|analytic - numerical| = " << diff
                      << std::endl;
            if (!(diff < kTolerance))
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

private:
    std::vector<Variable *> m_owned;
};

#endif // __TEST_JACOBIAN_H__
