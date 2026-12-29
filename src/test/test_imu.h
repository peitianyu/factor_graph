#ifndef __TEST_IMU_H__
#define __TEST_IMU_H__

#include <cmath>
#include <iostream>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "core/optimizer/optimizer.h"
#include "imu_factor.h"
#include "imu_preintegration.h"
#include "variable_type.h"

// IMU 预积分自检：
// 1) 用真值状态算残差，应接近 0（预积分与轨迹离散化一致）
// 2) 扰动中间状态后优化，应回到真值
class TestImu
{
public:
    bool Run()
    {
        bool ok = true;
        ok &= CheckResidualAtTruth();
        ok &= CheckOptimizationRecoversTruth();
        std::cout << (ok ? "IMU preintegration check PASSED" : "IMU preintegration check FAILED")
                  << std::endl;
        return ok;
    }

private:
    static constexpr double kTolerance = 1e-6;
    static constexpr double kBiasWalkSigma = 1e-3;

    struct ImuState
    {
        Eigen::Vector3d p = Eigen::Vector3d::Zero();
        Eigen::Vector3d v = Eigen::Vector3d::Zero();
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    };

    static Eigen::Vector3d Gravity() { return Eigen::Vector3d(0.0, 0.0, -9.81); }

    // 按"分段恒定角速度 + 比力"生成真值轨迹与 IMU 测量。
    static std::vector<ImuState> GenerateTrajectory(int steps, double dt,
                                                    std::vector<ImuMeasurement> *measurements)
    {
        const Eigen::Vector3d omega(0.1, -0.2, 0.3);
        const Eigen::Vector3d acc(0.5, 0.1, 9.8);

        std::vector<ImuState> states(steps + 1);
        states[0].p = Eigen::Vector3d(1.0, 2.0, 3.0);
        states[0].v = Eigen::Vector3d(0.5, -0.2, 0.1);
        states[0].R = so3::Exp(Eigen::Vector3d(0.1, -0.2, 0.3));

        for (int k = 0; k < steps; ++k)
        {
            ImuMeasurement measurement;
            measurement.dt = dt;
            measurement.gyro = omega;
            measurement.acc = acc;
            measurements->push_back(measurement);

            const ImuState &current = states[k];
            ImuState &next = states[k + 1];
            next.p = current.p + current.v * dt + 0.5 * (current.R * acc + Gravity()) * dt * dt;
            next.v = current.v + (current.R * acc + Gravity()) * dt;
            next.R = current.R * so3::Exp(omega * dt);
        }
        return states;
    }

    // 噪声取大一点，让 9 维残差的信息矩阵尺度不至于太悬殊。
    static ImuNoise Noise()
    {
        ImuNoise noise;
        noise.gyro_sigma = 0.01;
        noise.acc_sigma = 0.1;
        return noise;
    }

    static ImuPreintegration Preintegrate(const std::vector<ImuMeasurement> &measurements,
                                          int begin, int end)
    {
        ImuPreintegration preintegration(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Noise());
        for (int k = begin; k < end; ++k)
            preintegration.Integrate(measurements[k]);
        return preintegration;
    }

    static Pose3D MakePose(const ImuState &state)
    {
        return Pose3D(state.p, RotVec(Eigen::Quaterniond(state.R)));
    }

    // 1) 真值状态下残差应为 0。
    bool CheckResidualAtTruth()
    {
        std::vector<ImuMeasurement> measurements;
        const std::vector<ImuState> states = GenerateTrajectory(10, 0.05, &measurements);

        const ImuPreintegration preintegration = Preintegrate(measurements, 0, 10);
        Pose3D pose_i = MakePose(states.front());
        Pose3D pose_j = MakePose(states.back());
        VelocityBias state_i(states.front().v, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        VelocityBias state_j(states.back().v, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

        ImuFactor factor(&pose_i, &state_i, &pose_j, &state_j, preintegration, Gravity());
        const double residual = factor.Error().cwiseAbs().maxCoeff();
        const bool ok = residual < kTolerance;
        std::cout << "IMU residual at ground truth: max|e| = " << residual << " ("
                  << (ok ? "PASSED" : "FAILED") << ")" << std::endl;
        return ok;
    }

    // 2) 固定首尾状态，把中间状态扰动后优化，应回到真值。
    bool CheckOptimizationRecoversTruth()
    {
        const double dt = 0.05;
        std::vector<ImuMeasurement> measurements;
        const std::vector<ImuState> truth = GenerateTrajectory(2, dt, &measurements);

        FactorGraph graph;
        std::vector<Pose3D *> poses;
        std::vector<VelocityBias *> states;
        for (int k = 0; k < 3; ++k)
        {
            // 中间状态加扰动，首尾保持真值并固定。
            Eigen::Vector3d p = truth[k].p;
            Eigen::Vector3d v = truth[k].v;
            Eigen::Matrix3d R = truth[k].R;
            if (k == 1)
            {
                p += Eigen::Vector3d(0.05, -0.04, 0.03);
                v += Eigen::Vector3d(0.02, -0.03, 0.01);
                R = R * so3::Exp(Eigen::Vector3d(0.03, -0.02, 0.04));
            }
            Pose3D *pose = new Pose3D(p, RotVec(Eigen::Quaterniond(R)));
            VelocityBias *state = new VelocityBias(v, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
            if (k != 1)
            {
                pose->fixed = true;
                state->fixed = true;
            }
            graph.AddVariable(pose);
            graph.AddVariable(state);
            poses.push_back(pose);
            states.push_back(state);
        }

        // 第 k 帧测量连接状态 k 与 k+1。
        graph.AddFactor(new ImuFactor(poses[0], states[0], poses[1], states[1],
                                      Preintegrate(measurements, 0, 1), Gravity()));
        graph.AddFactor(new ImuFactor(poses[1], states[1], poses[2], states[2],
                                      Preintegrate(measurements, 1, 2), Gravity()));
        // 零偏随机游走: 让 bias_j 也被约束（IMU 因子只用到 bias_i）。
        const Eigen::MatrixXd bias_sqrt_info =
            Eigen::MatrixXd::Identity(6, 6) * (1.0 / kBiasWalkSigma);
        graph.AddFactor(new BiasRandomWalkFactor(states[0], states[1], bias_sqrt_info));
        graph.AddFactor(new BiasRandomWalkFactor(states[1], states[2], bias_sqrt_info));

        const core::OptimizationOption option;
        Optimizer optimizer(option);
        if (!optimizer.Optimize(&graph))
        {
            std::cout << "IMU optimization did not converge." << std::endl;
            return false;
        }

        const double position_error =
            (poses[1]->Point() - truth[1].p).cwiseAbs().maxCoeff();
        const double velocity_error =
            (states[1]->Velocity() - truth[1].v).cwiseAbs().maxCoeff();
        const double rotation_error =
            RotVec(Eigen::Quaterniond(truth[1].R.transpose() *
                                      poses[1]->Rot().ToRotationMatrix()))
                .Rot()
                .cwiseAbs()
                .maxCoeff();

        const double worst = std::max(position_error, std::max(velocity_error, rotation_error));
        const bool ok = worst < kTolerance;
        std::cout << "IMU optimization recovers truth: |dp| = " << position_error
                  << ", |dv| = " << velocity_error << ", |dR| = " << rotation_error << " ("
                  << (ok ? "PASSED" : "FAILED") << ")" << std::endl;
        return ok;
    }
};

#endif // __TEST_IMU_H__
