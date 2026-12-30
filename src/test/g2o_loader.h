#ifndef __G2O_LOADER_H__
#define __G2O_LOADER_H__

#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "core/graph/factor_graph.h"
#include "core/base/logging.h"
#include "core/base/assert.h"
#include "bivariate_factor.h"
#include "variable_type.h"

// g2o 位姿图加载，测试与 benchmark 共用。
// 信息矩阵必须是正定的，否则 sqrt_info 会变成无意义的数并污染整个优化，
// 这里直接报错返回而不是静默继续。
namespace g2o_loader
{

inline double NormalizeAngle(double theta_rad)
{
    constexpr double kPI = 3.14159265358979323846;
    constexpr double k2PI = 2.0 * kPI;
    return (theta_rad - k2PI * std::floor((theta_rad + kPI) / k2PI));
}

// 2d 位姿图: VERTEX_SE2 / EDGE_SE2（信息矩阵按 g2o 标准顺序 i11 i12 i13 i22 i23 i33）。
inline bool Load2d(const std::string &filename, FactorGraph *graph)
{
    std::ifstream file(filename);
    if (!file.is_open())
    {
        GRAPH_LOG("Failed to open file: %s", filename.c_str());
        return false;
    }

    std::string line;
    std::map<int, Pose2d *> id_to_pose;
    while (std::getline(file, line))
    {
        std::stringstream ss(line);
        std::string data_type;
        ss >> data_type;
        if (data_type == "VERTEX_SE2")
        {
            int id;
            double x, y, th;
            ss >> id >> x >> y >> th;
            Pose2d *p = new Pose2d(x, y, NormalizeAngle(th));
            graph->AddVariable(p);
            id_to_pose[id] = p;
        }
        else if (data_type == "EDGE_SE2")
        {
            int id_a, id_b;
            double dx, dy, d_yaw, i11, i12, i13, i22, i23, i33;
            ss >> id_a >> id_b >> dx >> dy >> d_yaw >> i11 >> i12 >> i13 >> i22 >> i23 >> i33;
            const Eigen::Matrix3d info_mtrx = (Eigen::Matrix3d() << i11, i12, i13,
                                                              i12, i22, i23,
                                                              i13, i23, i33)
                                                 .finished();
            GRAPH_ASSERT(id_to_pose.count(id_a) != 0);
            GRAPH_ASSERT(id_to_pose.count(id_b) != 0);
            const Eigen::LLT<Eigen::Matrix3d> info_llt(info_mtrx);
            if (info_llt.info() != Eigen::Success)
            {
                GRAPH_LOG("Edge %i-%i has a non positive definite information matrix.", id_a,
                          id_b);
                return false;
            }
            graph->AddFactor(new Pose2PoseFactor(id_to_pose[id_a], id_to_pose[id_b], dx, dy,
                                                 d_yaw, info_llt.matrixL()));
        }
        else
        {
            GRAPH_LOG("Unhandled type: %s", data_type.c_str());
            return false;
        }
    }
    return true;
}

// 3d 位姿图: VERTEX_SE3:QUAT / EDGE_SE3:QUAT（四元数顺序 x y z w）。
inline bool Load3d(const std::string &filename, FactorGraph *graph)
{
    std::ifstream file(filename);
    if (!file.is_open())
    {
        GRAPH_LOG("Failed to open file: %s", filename.c_str());
        return false;
    }

    std::string line;
    std::map<int, Pose3D *> id_to_pose;
    while (std::getline(file, line))
    {
        std::stringstream ss(line);
        std::string data_type;
        ss >> data_type;
        if (data_type == "VERTEX_SE3:QUAT")
        {
            int id;
            Eigen::Vector3d point;
            double q_x, q_y, q_z, q_w;
            ss >> id >> point(0) >> point(1) >> point(2) >> q_x >> q_y >> q_z >> q_w;
            Pose3D *p = new Pose3D(point, Eigen::Quaterniond(q_w, q_x, q_y, q_z));
            graph->AddVariable(p);
            id_to_pose[id] = p;
        }
        else if (data_type == "EDGE_SE3:QUAT")
        {
            int id_a, id_b;
            Eigen::Vector3d point = Eigen::Vector3d::Zero();
            double q_x, q_y, q_z, q_w;
            double i11, i12, i13, i14, i15, i16, i22, i23, i24, i25, i26;
            double i33, i34, i35, i36, i44, i45, i46, i55, i56, i66;
            ss >> id_a >> id_b >> point(0) >> point(1) >> point(2) >> q_x >> q_y >> q_z >> q_w >>
                i11 >> i12 >> i13 >> i14 >> i15 >> i16 >> i22 >> i23 >> i24 >> i25 >> i26 >> i33 >>
                i34 >> i35 >> i36 >> i44 >> i45 >> i46 >> i55 >> i56 >> i66;
            const Pose3D measurement(point, Eigen::Quaterniond(q_w, q_x, q_y, q_z));

            Eigen::Matrix<double, 6, 6> info_mtrx = Eigen::Matrix<double, 6, 6>::Zero();
            info_mtrx << i11, i12, i13, i14, i15, i16,
                         i12, i22, i23, i24, i25, i26,
                         i13, i23, i33, i34, i35, i36,
                         i14, i24, i34, i44, i45, i46,
                         i15, i25, i35, i45, i55, i56,
                         i16, i26, i36, i46, i56, i66;
            GRAPH_ASSERT(id_to_pose.count(id_a) != 0);
            GRAPH_ASSERT(id_to_pose.count(id_b) != 0);
            const Eigen::LLT<Eigen::Matrix<double, 6, 6>> info_llt(info_mtrx);
            if (info_llt.info() != Eigen::Success)
            {
                GRAPH_LOG("Edge %i-%i has a non positive definite information matrix.", id_a,
                          id_b);
                return false;
            }
            graph->AddFactor(new RotVec2RotVecFactor(id_to_pose[id_a], id_to_pose[id_b],
                                                     measurement, info_llt.matrixL()));
        }
        else
        {
            GRAPH_LOG("Unhandled type: %s", data_type.c_str());
            return false;
        }
    }
    return true;
}

} // namespace g2o_loader

#endif // __G2O_LOADER_H__
