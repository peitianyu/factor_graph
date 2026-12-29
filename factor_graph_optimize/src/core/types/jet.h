#ifndef __CORE_TYPES_JET_H__
#define __CORE_TYPES_JET_H__

#include <Eigen/Core>
#include <unsupported/Eigen/AutoDiff>

// 对偶数标量：value() 是残差值，derivatives() 是对切空间增量的导数。
// 自动微分策略用它把"残差计算"直接变成"残差 + 雅可比"。
namespace core
{

using Jet = Eigen::AutoDiffScalar<Eigen::VectorXd>;
using JetVector = Eigen::Matrix<Jet, Eigen::Dynamic, 1>;

} // namespace core

#endif // __CORE_TYPES_JET_H__
