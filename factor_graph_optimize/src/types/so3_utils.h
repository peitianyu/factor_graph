#ifndef __SO3_UTILS_H__
#define __SO3_UTILS_H__

#include <cmath>

#include <Eigen/Core>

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

} // namespace so3

#endif // __SO3_UTILS_H__
