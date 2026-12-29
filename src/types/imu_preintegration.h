#ifndef __IMU_PREINTEGRATION_H__
#define __IMU_PREINTEGRATION_H__

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "so3_utils.h"

// 一帧 IMU 测量（已经转换到机体坐标系）。
struct ImuMeasurement
{
    double dt = 0.0;
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero(); // 角速度 [rad/s]
    Eigen::Vector3d acc = Eigen::Vector3d::Zero();  // 比力 [m/s^2]
};

// 噪声标准差（每步），协方差传播用。
struct ImuNoise
{
    double gyro_sigma = 1e-3;
    double acc_sigma = 1e-2;
};

// IMU 预积分：把 [t_i, t_j] 之间的 IMU 测量压缩成与初值无关的相对运动量
// (ΔR, Δv, Δp)，并顺带传播协方差。参考 Forster 的 on-manifold preintegration。
class ImuPreintegration
{
public:
    explicit ImuPreintegration(const Eigen::Vector3d &gyro_bias = Eigen::Vector3d::Zero(),
                               const Eigen::Vector3d &acc_bias = Eigen::Vector3d::Zero(),
                               const ImuNoise &noise = ImuNoise())
        : m_gyro_bias(gyro_bias), m_acc_bias(acc_bias), m_noise(noise)
    {
    }

    void Reset(const Eigen::Vector3d &gyro_bias, const Eigen::Vector3d &acc_bias)
    {
        m_gyro_bias = gyro_bias;
        m_acc_bias = acc_bias;
        m_delta_r.setIdentity();
        m_delta_v.setZero();
        m_delta_p.setZero();
        m_covariance.setZero();
        m_jacobian_r_bg.setZero();
        m_jacobian_v_bg.setZero();
        m_jacobian_v_ba.setZero();
        m_jacobian_p_bg.setZero();
        m_jacobian_p_ba.setZero();
        m_total_time = 0.0;
    }

    // 逐帧积分（欧拉积分，与测试里生成轨迹的离散化一致）。
    void Integrate(const ImuMeasurement &meas)
    {
        const double dt = meas.dt;
        const Eigen::Vector3d omega = meas.gyro - m_gyro_bias;
        const Eigen::Vector3d acc = meas.acc - m_acc_bias;
        const Eigen::Matrix3d R = m_delta_r;

        // 状态传播
        m_delta_p += m_delta_v * dt + 0.5 * R * acc * dt * dt;
        m_delta_v += R * acc * dt;
        const Eigen::Matrix3d dR = so3::Exp(omega * dt);
        m_delta_r = R * dR;
        m_total_time += dt;

        // 偏置雅可比传播（一阶）: 记录预积分量对零偏的导数。
        const Eigen::Matrix3d J_r = so3::RightJacobian(omega * dt);
        m_jacobian_p_bg += m_jacobian_v_bg * dt - 0.5 * R * so3::Skew(acc) * m_jacobian_r_bg * dt * dt;
        m_jacobian_p_ba += m_jacobian_v_ba * dt - 0.5 * R * dt * dt;
        m_jacobian_v_bg += -R * so3::Skew(acc) * m_jacobian_r_bg * dt;
        m_jacobian_v_ba += -R * dt;
        m_jacobian_r_bg = dR.transpose() * m_jacobian_r_bg - J_r * dt;

        // 协方差传播: δ = [δφ, δv, δp], 噪声 = [n_g, n_a]
        Eigen::Matrix<double, 9, 9> A = Eigen::Matrix<double, 9, 9>::Identity();
        A.block<3, 3>(0, 0) = dR.transpose();
        A.block<3, 3>(3, 0) = -R * so3::Skew(acc) * dt;
        A.block<3, 3>(6, 0) = -0.5 * R * so3::Skew(acc) * dt * dt;
        A.block<3, 3>(6, 3) = Eigen::Matrix3d::Identity() * dt;

        Eigen::Matrix<double, 9, 6> B = Eigen::Matrix<double, 9, 6>::Zero();
        B.block<3, 3>(0, 0) = J_r * dt;
        B.block<3, 3>(3, 3) = R * dt;
        B.block<3, 3>(6, 3) = 0.5 * R * dt * dt;

        Eigen::Matrix<double, 6, 6> Q = Eigen::Matrix<double, 6, 6>::Zero();
        Q.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * (m_noise.gyro_sigma * m_noise.gyro_sigma);
        Q.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * (m_noise.acc_sigma * m_noise.acc_sigma);

        m_covariance = A * m_covariance * A.transpose() + B * Q * B.transpose();
    }

    const Eigen::Matrix3d &DeltaR() const { return m_delta_r; }
    const Eigen::Vector3d &DeltaV() const { return m_delta_v; }
    const Eigen::Vector3d &DeltaP() const { return m_delta_p; }
    const Eigen::Matrix<double, 9, 9> &Covariance() const { return m_covariance; }
    double TotalTime() const { return m_total_time; }
    const Eigen::Vector3d &GyroBias() const { return m_gyro_bias; }
    const Eigen::Vector3d &AccBias() const { return m_acc_bias; }

    // 一阶偏置修正用的雅可比（相对积分时使用的零偏）。
    const Eigen::Matrix3d &JacobianR_bg() const { return m_jacobian_r_bg; }
    const Eigen::Matrix3d &JacobianV_bg() const { return m_jacobian_v_bg; }
    const Eigen::Matrix3d &JacobianV_ba() const { return m_jacobian_v_ba; }
    const Eigen::Matrix3d &JacobianP_bg() const { return m_jacobian_p_bg; }
    const Eigen::Matrix3d &JacobianP_ba() const { return m_jacobian_p_ba; }

    // 按当前零偏做一阶修正后的预积分量。
    Eigen::Matrix3d DeltaR(const Eigen::Vector3d &gyro_bias) const
    {
        return m_delta_r * so3::Exp(m_jacobian_r_bg * (gyro_bias - m_gyro_bias));
    }
    Eigen::Vector3d DeltaV(const Eigen::Vector3d &gyro_bias,
                           const Eigen::Vector3d &acc_bias) const
    {
        return m_delta_v + m_jacobian_v_bg * (gyro_bias - m_gyro_bias) +
               m_jacobian_v_ba * (acc_bias - m_acc_bias);
    }
    Eigen::Vector3d DeltaP(const Eigen::Vector3d &gyro_bias,
                           const Eigen::Vector3d &acc_bias) const
    {
        return m_delta_p + m_jacobian_p_bg * (gyro_bias - m_gyro_bias) +
               m_jacobian_p_ba * (acc_bias - m_acc_bias);
    }

    // 残差加权用的平方根信息矩阵: sqrt_info^T * sqrt_info = Covariance^-1。
    // 协方差退化（比如还没有任何测量）时退回单位阵。
    Eigen::MatrixXd SqrtInformation() const
    {
        const Eigen::LLT<Eigen::Matrix<double, 9, 9>> llt(m_covariance);
        if (llt.info() != Eigen::Success)
            return Eigen::MatrixXd::Identity(9, 9);
        return llt.matrixL().solve(Eigen::Matrix<double, 9, 9>::Identity());
    }

private:
    Eigen::Vector3d m_gyro_bias;
    Eigen::Vector3d m_acc_bias;
    ImuNoise m_noise;
    Eigen::Matrix3d m_delta_r = Eigen::Matrix3d::Identity();
    Eigen::Vector3d m_delta_v = Eigen::Vector3d::Zero();
    Eigen::Vector3d m_delta_p = Eigen::Vector3d::Zero();
    Eigen::Matrix<double, 9, 9> m_covariance = Eigen::Matrix<double, 9, 9>::Zero();
    double m_total_time = 0.0;

    // 预积分量对零偏的一阶雅可比。
    Eigen::Matrix3d m_jacobian_r_bg = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d m_jacobian_v_bg = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d m_jacobian_v_ba = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d m_jacobian_p_bg = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d m_jacobian_p_ba = Eigen::Matrix3d::Zero();
};

#endif // __IMU_PREINTEGRATION_H__
