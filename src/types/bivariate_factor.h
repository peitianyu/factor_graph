#ifndef __BIVARIATE_FACTOR_H__
#define __BIVARIATE_FACTOR_H__

#include"core/factor/factor.h"
#include"core/factor/autodiff_factor.h"
#include"core/factor/jacobian/analytic_jacobian.h"
#include "core/base/assert.h"
#include"so3_utils.h"
#include"variable_type.h"
#include<Eigen/Core>
#include <Eigen/Geometry>
#include<memory>

class Point2PointFactor : public Factor, public AutoDiffFactor
{
public:
    Point2PointFactor(Point2d *p_a, Point2d *p_b, const Eigen::Vector2d &measurement) : m_measurement(measurement)
    {
        AddVariable(p_a);
        AddVariable(p_b);
    }

    virtual int Dim() const { return 2; }
    virtual Eigen::VectorXd Error() const override
    {
        const auto p1 = static_cast<Point2d *>(this->VariableAt(0))->Position();
        const auto p2 = static_cast<Point2d *>(this->VariableAt(1))->Position();
        return ((p2 - p1) - m_measurement);
    }

    virtual Eigen::VectorXd SubtractError(const Eigen::VectorXd &e1, const Eigen::VectorXd &e2) const override
    {
        return (e1 - e2);
    }

    bool JetError(const std::vector<core::JetState> &states,
                  core::JetVector *error) const override
    {
        error->resize(2);
        (*error)[0] = states[1].values[0] - states[0].values[0] - m_measurement.x();
        (*error)[1] = states[1].values[1] - states[0].values[1] - m_measurement.y();
        return true;
    }

private:
    Eigen::Vector2d m_measurement;
};

class Point2PoseFactor : public Factor, public AutoDiffFactor
{
public:
    Point2PoseFactor(Point2d *p_a, Pose2d *p_b, const Eigen::Vector2d &measurement) : m_measurement(measurement)
    {
        AddVariable(p_a);
        AddVariable(p_b);
    }

    virtual int Dim() const { return 2; }
    virtual Eigen::VectorXd Error() const override
    {
        const auto p1 = static_cast<Point2d *>(this->VariableAt(0))->Position();
        const auto p2 = static_cast<Pose2d *>(this->VariableAt(1))->Position();
        return ((p2 - p1) - m_measurement);
    }

    virtual Eigen::VectorXd SubtractError(const Eigen::VectorXd &e1, const Eigen::VectorXd &e2) const override
    {
        return (e1 - e2);
    }

    bool JetError(const std::vector<core::JetState> &states,
                  core::JetVector *error) const override
    {
        error->resize(2);
        (*error)[0] = states[1].values[0] - states[0].values[0] - m_measurement.x();
        (*error)[1] = states[1].values[1] - states[0].values[1] - m_measurement.y();
        return true;
    }

private:
    Eigen::Vector2d m_measurement;
};

class Pose2PoseFactor : public Factor, public AutoDiffFactor
{
public:
    Pose2PoseFactor(Pose2d *v_a, Pose2d *v_b, double x_ab, double y_ab,
                 double yaw_ab_rad, const Eigen::Matrix3d &sqrt_info) : m_pos_ab(x_ab, y_ab), m_yaw_ab_rad(yaw_ab_rad)
    {
        AddVariable(v_a);
        AddVariable(v_b);
        SetSqrtInfo(sqrt_info); // 信息矩阵由 Factor 统一持有
        // 解析微分策略: 位姿图因子是闭式可导的, 比数值微分快一个数量级。
        SetJacobianStrategy(std::unique_ptr<JacobianStrategy>(new AnalyticJacobian(
            [](const Factor &factor, int idx) { return ComputeJacobian(factor, idx); })));
    }

    virtual int Dim() const { return 3; }

    virtual Eigen::VectorXd Error() const override
    {
        GRAPH_ASSERT(this->NumVariables() == 2);
        const Pose2d *v_a = static_cast<Pose2d *>(this->VariableAt(0));
        const Pose2d *v_b = static_cast<Pose2d *>(this->VariableAt(1));
        Eigen::Vector3d r;
        Eigen::Vector2d pos_ab_pred = {v_b->x() - v_a->x(), v_b->y() - v_a->y()};
        r.head<2>() = Eigen::Rotation2Dd(v_a->yaw_rad()).toRotationMatrix().transpose() * pos_ab_pred - m_pos_ab;
        r(2) = NormalizeAngle((v_b->yaw_rad() - v_a->yaw_rad()) - m_yaw_ab_rad);
        return r;
    }

    virtual Eigen::VectorXd SubtractError(const Eigen::VectorXd &e1, const Eigen::VectorXd &e2) const override
    {
        Eigen::Vector3d diff;
        diff << (e1(0) - e2(0)), (e1(1) - e2(1)), NormalizeAngle(e1(2) - e2(2));
        return diff;
    }

    // 自动微分：与 Error() 同一个残差，只是把 double 换成对偶数。
    // 角度的 wrap 在求导点附近不可导，这里省略（雅可比在局部仍然正确）。
    bool JetError(const std::vector<core::JetState> &states,
                  core::JetVector *error) const override
    {
        using std::cos;
        using std::sin;
        const core::Jet &xa = states[0].values[0];
        const core::Jet &ya = states[0].values[1];
        const core::Jet &tha = states[0].values[2];
        const core::Jet &xb = states[1].values[0];
        const core::Jet &yb = states[1].values[1];
        const core::Jet &thb = states[1].values[2];
        const core::Jet dx = xb - xa;
        const core::Jet dy = yb - ya;
        const core::Jet c = cos(tha);
        const core::Jet s = sin(tha);

        error->resize(3);
        (*error)[0] = c * dx + s * dy - m_pos_ab.x();
        (*error)[1] = -s * dx + c * dy - m_pos_ab.y();
        (*error)[2] = thb - tha - m_yaw_ab_rad;
        return true;
    }

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
private:
    // 解析雅可比: 误差在切空间上的导数, 与 Pose2d::Plus 的增量语义一致。
    static Eigen::MatrixXd ComputeJacobian(const Factor &factor, int idx)
    {
        const Pose2d *a = static_cast<const Pose2d *>(factor.VariableAt(0));
        const Pose2d *b = static_cast<const Pose2d *>(factor.VariableAt(1));
        const Eigen::Vector2d d(b->x() - a->x(), b->y() - a->y());
        const Eigen::Matrix2d Rt = Eigen::Rotation2Dd(a->yaw_rad()).toRotationMatrix().transpose();

        Eigen::Matrix3d J = Eigen::Matrix3d::Zero();
        if (idx == 0)
        {
            J.block<2, 2>(0, 0) = -Rt;
            J.block<2, 1>(0, 2) = Rt * Eigen::Vector2d(d.y(), -d.x());
            J(2, 2) = -1.0;
        }
        else
        {
            J.block<2, 2>(0, 0) = Rt;
            J(2, 2) = 1.0;
        }
        return J;
    }

    double NormalizeAngle(double theta_rad) const
    {
        // Normalize the angle to the range [-pi, pi).
        constexpr double kPI = 3.14159265358979323846;
        constexpr double k2PI = 2.0 * kPI;
        return (theta_rad - k2PI * std::floor((theta_rad + kPI) / k2PI));
    }
private:
    Eigen::Vector2d m_pos_ab;
    double m_yaw_ab_rad;
};

class RotVec2RotVecFactor : public Factor, public AutoDiffFactor
{
public:
    RotVec2RotVecFactor(Pose3D *v_a, Pose3D *v_b, Pose3D measurement, const Eigen::MatrixXd &sqrt_info)
        : m_measurement(measurement)
    {
        AddVariable(v_a);
        AddVariable(v_b);
        SetSqrtInfo(sqrt_info); // 信息矩阵由 Factor 统一持有
        SetJacobianStrategy(std::unique_ptr<JacobianStrategy>(new AnalyticJacobian(
            [](const Factor &factor, int idx) { return ComputeJacobian(factor, idx); })));
    }

    virtual int Dim() const { return 6; }

    virtual Eigen::VectorXd Error() const override 
    {
        GRAPH_ASSERT(this->NumVariables() == 2);
        Pose3D *v_a = static_cast<Pose3D *>(this->VariableAt(0));
        Pose3D *v_b = static_cast<Pose3D *>(this->VariableAt(1));
        Eigen::VectorXd ret = Eigen::VectorXd::Zero(6);
        
        Pose3D v_ba = v_a->TransformFrom(*v_b);
        // 旋转残差必须作用在相对位姿 v_ba 上, 而不是绝对位姿 v_a。
        RotVec d_r_v(m_measurement.Rot().ToQuaternion().conjugate()*v_ba.Rot().ToQuaternion());

        ret.head<3>() = v_ba.Point() - m_measurement.Point();
        ret.tail<3>() = d_r_v.Rot();
        
        // std::cout<<ret.transpose()<<std::endl;
        return ret;
    }

    virtual Eigen::VectorXd SubtractError(const Eigen::VectorXd &e1, const Eigen::VectorXd &e2) const override
    {
        Eigen::VectorXd diff = Eigen::VectorXd::Zero(6);
        diff << (e1(0) - e2(0)), (e1(1) - e2(1)), (e1(2) - e2(2)),
            NormalizeAngle(e1(3) - e2(3)), NormalizeAngle(e1(4) - e2(4)), NormalizeAngle(e1(5) - e2(5));
        return diff;
    }

    // 自动微分：与 Error() 同一个残差，位姿状态用对偶数表示。
    bool JetError(const std::vector<core::JetState> &states,
                  core::JetVector *error) const override
    {
        if (states.size() != 2 || !states[0].is_pose || !states[1].is_pose)
            return false;
        const core::JetState &a = states[0];
        const core::JetState &b = states[1];
        const Eigen::Matrix3d R_meas = m_measurement.Rot().ToRotationMatrix();

        // t_ba = R_a^T (p_b - p_a)
        Eigen::Matrix<core::Jet, 3, 1> dp;
        for (int i = 0; i < 3; ++i)
            dp(i) = b.point(i) - a.point(i);
        Eigen::Matrix<core::Jet, 3, 1> t_ba;
        for (int i = 0; i < 3; ++i)
        {
            core::Jet value = 0.0;
            for (int k = 0; k < 3; ++k)
                value += a.rotation(k, i) * dp(k);
            t_ba(i) = value;
        }

        // R_ba = R_a^T R_b
        Eigen::Matrix<core::Jet, 3, 3> R_ba;
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                core::Jet value = 0.0;
                for (int k = 0; k < 3; ++k)
                    value += a.rotation(k, i) * b.rotation(k, j);
                R_ba(i, j) = value;
            }
        }

        // e_rot = Log(R_meas^T * R_ba)
        Eigen::Matrix<core::Jet, 3, 3> delta;
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                core::Jet value = 0.0;
                for (int k = 0; k < 3; ++k)
                    value += R_meas(k, i) * R_ba(k, j);
                delta(i, j) = value;
            }
        }
        const Eigen::Matrix<core::Jet, 3, 1> e_rot = so3::LogT(delta);

        error->resize(6);
        for (int i = 0; i < 3; ++i)
            (*error)(i) = t_ba(i) - m_measurement.Point()(i);
        for (int i = 0; i < 3; ++i)
            (*error)(3 + i) = e_rot(i);
        return true;
    }

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
private:
    // 解析雅可比: Pose3D::Plus 是体坐标系右扰动 (p += R*dx, R *= Exp(dtheta)),
    // 因此这里求的是右扰动下的导数。
    static Eigen::MatrixXd ComputeJacobian(const Factor &factor, int idx)
    {
        const Pose3D *a = static_cast<const Pose3D *>(factor.VariableAt(0));
        const Pose3D *b = static_cast<const Pose3D *>(factor.VariableAt(1));
        const RotVec2RotVecFactor *self = static_cast<const RotVec2RotVecFactor *>(&factor);

        const Eigen::Matrix3d R_a = a->Rot().ToRotationMatrix();
        const Eigen::Matrix3d R_b = b->Rot().ToRotationMatrix();
        const Eigen::Vector3d t_ba = R_a.transpose() * (b->Point() - a->Point());
        const Eigen::Matrix3d R_ba = R_a.transpose() * R_b;
        const Eigen::Matrix3d R_meas = self->m_measurement.Rot().ToRotationMatrix();
        // 与 Error() 保持一致: e_rot = Log(R_meas^T * R_ba)。
        const Eigen::Vector3d e_rot =
            RotVec(Eigen::Quaterniond(R_meas.transpose() * R_ba)).Rot();

        Eigen::Matrix<double, 6, 6> J = Eigen::Matrix<double, 6, 6>::Zero();
        if (idx == 0)
        {
            J.block<3, 3>(0, 0) = -Eigen::Matrix3d::Identity();
            J.block<3, 3>(0, 3) = so3::Skew(t_ba);
            J.block<3, 3>(3, 3) = -so3::LeftJacobianInverse(e_rot) * R_meas.transpose();
        }
        else
        {
            J.block<3, 3>(0, 0) = R_ba;
            J.block<3, 3>(3, 3) = so3::RightJacobianInverse(e_rot);
        }
        return J;
    }

    double NormalizeAngle(double theta_rad) const
    {
        // Normalize the angle to the range [-pi, pi).
        constexpr double kPI = 3.14159265358979323846;
        constexpr double k2PI = 2.0 * kPI;
        return (theta_rad - k2PI * std::floor((theta_rad + kPI) / k2PI));
    }
private:
    Pose3D m_measurement;
};



#endif // __BIVARIATE_FACTOR_H__