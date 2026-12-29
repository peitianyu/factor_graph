#ifndef __IMU_FACTOR_H__
#define __IMU_FACTOR_H__

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "core/factor/factor.h"
#include "imu_preintegration.h"
#include "variable_type.h"

// IMU 预积分因子：连接 (位姿 i, 速度偏置 i) 与 (位姿 j, 速度偏置 j)。
// 残差 9 维 = [预积分位置残差, 预积分速度残差, 预积分旋转残差]，
// 信息矩阵来自预积分协方差。雅可比先用数值微分。
class ImuFactor : public Factor
{
public:
    ImuFactor(Pose3D *pose_i, VelocityBias *state_i, Pose3D *pose_j, VelocityBias *state_j,
              const ImuPreintegration &preintegration, const Eigen::Vector3d &gravity)
        : m_preintegration(preintegration), m_gravity(gravity)
    {
        AddVariable(pose_i);
        AddVariable(state_i);
        AddVariable(pose_j);
        AddVariable(state_j);
        SetSqrtInfo(preintegration.SqrtInformation());
    }

    virtual int Dim() const override { return 9; }

    virtual Eigen::VectorXd Error() const override
    {
        const Pose3D *pose_i = static_cast<const Pose3D *>(VariableAt(0));
        const VelocityBias *state_i = static_cast<const VelocityBias *>(VariableAt(1));
        const Pose3D *pose_j = static_cast<const Pose3D *>(VariableAt(2));
        const VelocityBias *state_j = static_cast<const VelocityBias *>(VariableAt(3));

        const Eigen::Matrix3d R_i = pose_i->Rot().ToRotationMatrix();
        const Eigen::Matrix3d R_j = pose_j->Rot().ToRotationMatrix();
        const double dt = m_preintegration.TotalTime();

        // 用 i 时刻的零偏对预积分量做一阶修正，零偏因此也进入残差。
        const Eigen::Vector3d &gyro_bias = state_i->GyroBias();
        const Eigen::Vector3d &acc_bias = state_i->AccBias();
        const Eigen::Matrix3d delta_r = m_preintegration.DeltaR(gyro_bias);
        const Eigen::Vector3d delta_v = m_preintegration.DeltaV(gyro_bias, acc_bias);
        const Eigen::Vector3d delta_p = m_preintegration.DeltaP(gyro_bias, acc_bias);

        Eigen::Matrix<double, 9, 1> error;
        // 位置残差：把世界系位移搬到 i 机体坐标系，扣掉重力项后与 Δp 比较。
        error.segment<3>(0) = R_i.transpose() *
                                  (pose_j->Point() - pose_i->Point() - state_i->Velocity() * dt -
                                   0.5 * m_gravity * dt * dt) -
                              delta_p;
        // 速度残差
        error.segment<3>(3) =
            R_i.transpose() * (state_j->Velocity() - state_i->Velocity() - m_gravity * dt) -
            delta_v;
        // 旋转残差：Log(ΔR^T * R_i^T * R_j)
        const Eigen::Matrix3d delta = delta_r.transpose() * R_i.transpose() * R_j;
        error.segment<3>(6) = RotVec(Eigen::Quaterniond(delta)).Rot();
        return error;
    }

    virtual Eigen::VectorXd SubtractError(const Eigen::VectorXd &e1,
                                          const Eigen::VectorXd &e2) const override
    {
        return e1 - e2;
    }

    const ImuPreintegration &Preintegration() const { return m_preintegration; }

private:
    ImuPreintegration m_preintegration;
    Eigen::Vector3d m_gravity;
};

// 偏置随机游走因子：约束相邻两帧的零偏变化，让 bias_j 也被约束住。
// 残差 6 维 = [bg_j - bg_i, ba_j - ba_i]。
class BiasRandomWalkFactor : public Factor
{
public:
    BiasRandomWalkFactor(VelocityBias *state_i, VelocityBias *state_j,
                         const Eigen::MatrixXd &sqrt_info)
    {
        AddVariable(state_i);
        AddVariable(state_j);
        SetSqrtInfo(sqrt_info);
    }

    virtual int Dim() const override { return 6; }

    virtual Eigen::VectorXd Error() const override
    {
        const VelocityBias *state_i = static_cast<const VelocityBias *>(VariableAt(0));
        const VelocityBias *state_j = static_cast<const VelocityBias *>(VariableAt(1));
        Eigen::Matrix<double, 6, 1> error;
        error << (state_j->GyroBias() - state_i->GyroBias()),
            (state_j->AccBias() - state_i->AccBias());
        return error;
    }

    virtual Eigen::VectorXd SubtractError(const Eigen::VectorXd &e1,
                                          const Eigen::VectorXd &e2) const override
    {
        return e1 - e2;
    }
};

#endif // __IMU_FACTOR_H__
