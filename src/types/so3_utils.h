#ifndef __SO3_UTILS_H__
#define __SO3_UTILS_H__

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "core/types/jet.h"

// SO(3) 上的雅可比工具，供解析微分策略使用。
namespace so3
{

// 反对称矩阵 [v]_x。
inline Eigen::Matrix3d Skew(const Eigen::Vector3d &v)
{
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(),
        v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return m;
}

// 指数映射 Exp(phi)：旋转向量 -> 旋转矩阵。
inline Eigen::Matrix3d Exp(const Eigen::Vector3d &phi)
{
    const double theta = phi.norm();
    if (theta < 1e-8)
        return Eigen::Matrix3d::Identity() + Skew(phi);
    return Eigen::AngleAxisd(theta, phi / theta).toRotationMatrix();
}

// 右雅可比 J_r(phi)：Exp(phi + d) ~ Exp(phi) * Exp(J_r(phi) d)。
inline Eigen::Matrix3d RightJacobian(const Eigen::Vector3d &phi)
{
    const double theta = phi.norm();
    const Eigen::Matrix3d K = Skew(phi);
    if (theta < 1e-5)
        return Eigen::Matrix3d::Identity() - 0.5 * K + (1.0 / 6.0) * K * K;
    return Eigen::Matrix3d::Identity() - (1.0 - std::cos(theta)) / (theta * theta) * K +
           (theta - std::sin(theta)) / (theta * theta * theta) * K * K;
}

// 左雅可比逆：Log(Exp(delta) * Exp(phi)) = phi + J_l(phi)^-1 * delta。
inline Eigen::Matrix3d LeftJacobianInverse(const Eigen::Vector3d &phi)
{
    const double theta = phi.norm();
    const Eigen::Matrix3d K = Skew(phi);
    if (theta < 1e-5)
        return Eigen::Matrix3d::Identity() - 0.5 * K + (1.0 / 12.0) * K * K;

    const double coefficient =
        (1.0 / (theta * theta)) - (1.0 + std::cos(theta)) / (2.0 * theta * std::sin(theta));
    return Eigen::Matrix3d::Identity() - 0.5 * K + coefficient * K * K;
}

// 右雅可比逆：Log(Exp(phi) * Exp(delta)) = phi + J_r(phi)^-1 * delta。
inline Eigen::Matrix3d RightJacobianInverse(const Eigen::Vector3d &phi)
{
    return LeftJacobianInverse(-phi);
}

// --- 标量类型可替换的版本（double 与对偶数都能用，用于自动微分） ---

inline double ValueOf(double v) { return v; }
inline double ValueOf(const core::Jet &v) { return v.value(); }

template <typename T>
Eigen::Matrix<T, 3, 3> SkewT(const Eigen::Matrix<T, 3, 1> &v)
{
    Eigen::Matrix<T, 3, 3> m;
    m(0, 0) = 0.0;
    m(0, 1) = -v(2);
    m(0, 2) = v(1);
    m(1, 0) = v(2);
    m(1, 1) = 0.0;
    m(1, 2) = -v(0);
    m(2, 0) = -v(1);
    m(2, 1) = v(0);
    m(2, 2) = 0.0;
    return m;
}

// 指数映射 Exp(phi)（Rodrigues），小角度时用级数避免 0/0。
template <typename T>
Eigen::Matrix<T, 3, 3> ExpT(const Eigen::Matrix<T, 3, 1> &phi)
{
    using std::cos;
    using std::sin;
    using std::sqrt;

    const T theta2 = phi.dot(phi);
    const bool small = ValueOf(theta2) < 1e-12;
    const T theta = sqrt(theta2);
    // 三元运算符的两个分支类型不同（表达式模板），需要先转成 T。
    const T a = small ? static_cast<T>(1.0 - theta2 / 6.0) : static_cast<T>(sin(theta) / theta);
    const T b =
        small ? static_cast<T>(0.5 - theta2 / 24.0) : static_cast<T>((1.0 - cos(theta)) / theta2);

    const Eigen::Matrix<T, 3, 3> K = SkewT(phi);
    return Eigen::Matrix<T, 3, 3>::Identity() + a * K + b * K * K;
}

// 对数映射 Log(R)，返回旋转向量；用 atan2 而不是 acos 以避免 θ→0 的奇点。
template <typename T>
Eigen::Matrix<T, 3, 1> LogT(const Eigen::Matrix<T, 3, 3> &R)
{
    using std::atan2;
    using std::sqrt;

    Eigen::Matrix<T, 3, 1> w;
    w(0) = R(2, 1) - R(1, 2);
    w(1) = R(0, 2) - R(2, 0);
    w(2) = R(1, 0) - R(0, 1);

    const T sin_theta = sqrt(w.dot(w)) / 2.0;
    const T cos_theta = (R(0, 0) + R(1, 1) + R(2, 2) - 1.0) / 2.0;
    const T theta = atan2(sin_theta, cos_theta);
    const bool small = ValueOf(sin_theta) < 1e-8;
    const T scale = small ? static_cast<T>(0.5 * (1.0 + theta * theta / 6.0))
                          : static_cast<T>(theta / (2.0 * sin_theta));
    return w * scale;
}

} // namespace so3

#endif // __SO3_UTILS_H__
