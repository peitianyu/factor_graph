#ifndef __VARIABLE_TYPE_H__
#define __VARIABLE_TYPE_H__

#include "core/variable/variable.h"
#include <Eigen/Core>
#include <Eigen/Geometry>

class Point2d : public Variable
{
public:
    Point2d(const Eigen::Vector2d &pos) : m_position(pos) {}

    Eigen::Vector2d Position()const { return m_position; }
    virtual size_t Dim()const override { return 2; }
    virtual void Plus(const Eigen::VectorXd& delta) override
    {
        m_position[0] += delta[0];
        m_position[1] += delta[1];
    }

    virtual Eigen::VectorXd Minus(const Variable &other) const override
    {
        return m_position - static_cast<const Point2d &>(other).m_position;
    }

    virtual Variable *Clone() const override
    {
        Point2d *copy = new Point2d(*this);
        copy->fixed = fixed;
        return copy;
    }

    virtual bool StateValues(Eigen::VectorXd *values) const override
    {
        values->resize(2);
        (*values) << m_position[0], m_position[1];
        return true;
    }

    virtual void Print() const override
    {
        std::cout << m_position.transpose() << std::endl;
    }

private:
  Eigen::Vector2d m_position;
};


class Pose2d : public Variable
{
public:
    Pose2d(double x, double y, double yaw_rad) : m_x(x), m_y(y), m_yaw_rad(yaw_rad)
    {}

    Pose2d(const Eigen::Vector3d& p) : m_x(p(0)), m_y(p(1)), m_yaw_rad(p(2))
    {}

    Eigen::Vector2d Position() const { return Eigen::Vector2d(m_x, m_y); }

    Eigen::Vector3d Pose() const { return Eigen::Vector3d(m_x, m_y, m_yaw_rad); }

    virtual size_t Dim() const override { return 3; }

    virtual void Plus(const Eigen::VectorXd &delta) override
    {
        m_x += delta[0];
        m_y += delta[1];
        m_yaw_rad = NormalizeAngle(m_yaw_rad + delta[2]);
    }

    virtual Eigen::VectorXd Minus(const Variable &other) const override
    {
        const Pose2d &o = static_cast<const Pose2d &>(other);
        Eigen::Vector3d delta;
        delta << (m_x - o.m_x), (m_y - o.m_y), NormalizeAngle(m_yaw_rad - o.m_yaw_rad);
        return delta;
    }

    virtual Variable *Clone() const override
    {
        Pose2d *copy = new Pose2d(*this);
        copy->fixed = fixed;
        return copy;
    }

    virtual bool StateValues(Eigen::VectorXd *values) const override
    {
        values->resize(3);
        (*values) << m_x, m_y, m_yaw_rad;
        return true;
    }

    virtual void Print() const override
    {
        std::cout << m_x << " " << m_y << " " << m_yaw_rad << std::endl;
    }

    double x() const { return m_x; }
    double y() const { return m_y; }
    double yaw_rad() const { return m_yaw_rad; }

private:
    double NormalizeAngle(double theta_rad) const
    {
        // Normalize the angle to the range [-pi, pi).
        constexpr double kPI = 3.14159265358979323846;
        constexpr double k2PI = 2.0 * kPI;
        return (theta_rad - k2PI * std::floor((theta_rad + kPI) / k2PI));
    }
private:
    double m_x, m_y, m_yaw_rad;
};

class Point3d : public Variable
{
public:
    Point3d(const Eigen::Vector3d &pos) : m_position(pos) {}

    Eigen::Vector3d Position()const { return m_position; }
    virtual size_t Dim()const override { return 3; }
    virtual void Plus(const Eigen::VectorXd& delta) override
    {
        m_position[0] += delta[0];
        m_position[1] += delta[1];
        m_position[2] += delta[2];
    }

    virtual Eigen::VectorXd Minus(const Variable &other) const override
    {
        return m_position - static_cast<const Point3d &>(other).m_position;
    }

    virtual Variable *Clone() const override
    {
        Point3d *copy = new Point3d(*this);
        copy->fixed = fixed;
        return copy;
    }

    virtual bool StateValues(Eigen::VectorXd *values) const override
    {
        values->resize(3);
        (*values) << m_position[0], m_position[1], m_position[2];
        return true;
    }

    virtual void Print() const override
    {
        std::cout << m_position.transpose() << std::endl;
    }

private:
  Eigen::Vector3d m_position;
};

// 速度 + IMU 零偏：v(3), bg(3), ba(3)，共 9 维。
class VelocityBias : public Variable
{
public:
    VelocityBias(const Eigen::Vector3d &v, const Eigen::Vector3d &gyro_bias,
                 const Eigen::Vector3d &acc_bias)
        : m_v(v), m_bg(gyro_bias), m_ba(acc_bias)
    {
    }

    virtual size_t Dim() const override { return 9; }

    virtual void Plus(const Eigen::VectorXd &delta) override
    {
        m_v += delta.segment<3>(0);
        m_bg += delta.segment<3>(3);
        m_ba += delta.segment<3>(6);
    }

    virtual Eigen::VectorXd Minus(const Variable &other) const override
    {
        const VelocityBias &o = static_cast<const VelocityBias &>(other);
        Eigen::Matrix<double, 9, 1> delta;
        delta << (m_v - o.m_v), (m_bg - o.m_bg), (m_ba - o.m_ba);
        return delta;
    }

    virtual Variable *Clone() const override
    {
        VelocityBias *copy = new VelocityBias(*this);
        copy->fixed = fixed;
        return copy;
    }

    virtual bool StateValues(Eigen::VectorXd *values) const override
    {
        values->resize(9);
        (*values) << m_v, m_bg, m_ba;
        return true;
    }

    virtual void Print() const override
    {
        std::cout << "v " << m_v.transpose() << " bg " << m_bg.transpose() << " ba "
                  << m_ba.transpose() << std::endl;
    }

    const Eigen::Vector3d &Velocity() const { return m_v; }
    const Eigen::Vector3d &GyroBias() const { return m_bg; }
    const Eigen::Vector3d &AccBias() const { return m_ba; }

private:
    Eigen::Vector3d m_v, m_bg, m_ba;
};

class RotVec
{
public:
    RotVec(const Eigen::Vector3d &r_v)
        : m_r_v(r_v)
    {
    }

    RotVec(const Eigen::Quaterniond &in_q)
    {
        Eigen::Quaterniond q = in_q.normalized();
        if (q.w() < 0)
            q = Eigen::Quaterniond(-q.w(), -q.x(), -q.y(), -q.z());
        Eigen::Vector3d r_v(q.x(), q.y(), q.z());
        double norm = r_v.norm();
        if (norm < 1e-7)
        {
            m_r_v = 2 * r_v;
        }
        else
        {
            double th = 2 * atan2(norm, q.w());
            m_r_v = r_v / norm * th;
        }
    }

    Eigen::Vector3d Rot() const { return m_r_v; }

    double Norm() const { return m_r_v.norm(); }

    RotVec Inverted() const { return RotVec(m_r_v * (-1.0)); }

    Eigen::Quaterniond ToQuaternion() const
    {
        double v = m_r_v.norm();
        if (v < 1e-6)
            return Eigen::Quaterniond(1, 0, 0, 0);

        double cs = cos(v / 2);
        double ss = sin(v / 2) / v;
        return Eigen::Quaterniond(cs, ss * m_r_v(0), ss * m_r_v(1), ss * m_r_v(2));
    }

    Eigen::Matrix3d ToRotationMatrix() const { return ToQuaternion().toRotationMatrix(); }

private:
    Eigen::Vector3d m_r_v;
};

class Pose3D : public Variable
{
public:
    Pose3D(const Eigen::Vector3d &point, const Eigen::Vector3d &rot)
        : m_point(point), m_rot(rot)
    {
    }

    Pose3D(const Eigen::Vector3d &point, const RotVec &rot)
        : m_point(point), m_rot(rot)
    {
    }

    Eigen::Vector3d Point() const { return m_point; }
    RotVec Rot() const { return m_rot; }
    virtual size_t Dim() const override { return 6; }
    virtual void Print() const override { std::cout << m_point.transpose() << std::endl
                                                    << m_rot.Rot().transpose() << std::endl; }
    virtual void Plus(const Eigen::VectorXd &delta) override
    {
        Pose3D pose = TransformAdd(Pose3D(delta.head<3>(), delta.tail<3>()));
        m_point = pose.Point();
        m_rot = pose.Rot();
    }

    // Plus 是体坐标系右扰动: p' = p + R*dx, R' = R*Exp(dtheta)。
    virtual Eigen::VectorXd Minus(const Variable &other) const override
    {
        const Pose3D &o = static_cast<const Pose3D &>(other);
        Eigen::Matrix<double, 6, 1> delta;
        delta.head<3>() = o.m_rot.ToRotationMatrix().transpose() * (m_point - o.m_point);
        delta.tail<3>() =
            RotVec(o.m_rot.ToQuaternion().conjugate() * m_rot.ToQuaternion()).Rot();
        return delta;
    }

    // 自动微分：按 Plus 的语义把状态写成对偶数 (p + R*δp, R*Exp(δθ))。
    virtual bool JetStateValues(const std::vector<core::Jet> &delta,
                                core::JetState *state) const override
    {
        if (delta.size() != 6)
            return false;
        const Eigen::Matrix3d R = m_rot.ToRotationMatrix();

        state->is_pose = true;
        for (int i = 0; i < 3; ++i)
        {
            core::Jet value = m_point(i);
            for (int j = 0; j < 3; ++j)
                value += R(i, j) * delta[j];
            state->point(i) = value;
        }

        Eigen::Matrix<core::Jet, 3, 1> dtheta;
        for (int i = 0; i < 3; ++i)
            dtheta(i) = delta[3 + i];
        const Eigen::Matrix<core::Jet, 3, 3> dR = so3::ExpT(dtheta);
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                core::Jet value = 0.0;
                for (int k = 0; k < 3; ++k)
                    value += R(i, k) * dR(k, j);
                state->rotation(i, j) = value;
            }
        }
        return true;
    }

    virtual Variable *Clone() const override
    {
        Pose3D *copy = new Pose3D(*this);
        copy->fixed = fixed;
        return copy;
    }

    Pose3D TransformAdd(const Pose3D &pose)
    {
        RotVec rv(pose.Rot());
        Eigen::Vector3d transition = m_rot.ToRotationMatrix() * pose.Point() + m_point;
        RotVec r_v(m_rot.ToQuaternion() * rv.ToQuaternion());
        return Pose3D(transition, r_v);
    }

    // 相对位姿: self^-1 * pose，即 pose 在 self 坐标系下的表示。
    Pose3D TransformFrom(const Pose3D &pose)
    {
        RotVec rv(m_rot);
        Eigen::Vector3d transition = rv.ToRotationMatrix().transpose() * (pose.Point() - m_point);
        RotVec r_v(rv.ToQuaternion().conjugate() * pose.Rot().ToQuaternion());
        return Pose3D(transition, r_v);
    }

private:
    Eigen::Vector3d m_point;
    RotVec m_rot;
};

#endif // __VARIABLE_TYPE_H__