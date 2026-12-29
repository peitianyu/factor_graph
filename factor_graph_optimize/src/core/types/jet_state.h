#ifndef __CORE_TYPES_JET_STATE_H__
#define __CORE_TYPES_JET_STATE_H__

#include <vector>

#include "core/types/jet.h"

namespace core
{

// 变量状态的对偶数形式。
// - 标量状态（Point2d / Pose2d / Point3d / VelocityBias）：用 values
// - 3D 位姿（Pose3D）：用 point + rotation（旋转矩阵也带导数）
struct JetState
{
    bool is_pose = false;
    std::vector<Jet> values;
    Eigen::Matrix<Jet, 3, 1> point;
    Eigen::Matrix<Jet, 3, 3> rotation;
};

} // namespace core

#endif // __CORE_TYPES_JET_STATE_H__
