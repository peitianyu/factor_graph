#ifndef __CORE_TYPES_COMMON_H__
#define __CORE_TYPES_COMMON_H__

#include <Eigen/Core>
#include <Eigen/Sparse>

// 公共基础类型别名：核心模块之间只通过这里的类型交换数据，
// 不各自重复定义标量/向量/矩阵/矩阵块类型。
namespace core
{

using Scalar = double;

// 残差向量（因子误差、增量 dx 等一维量）。
using ErrorVector = Eigen::VectorXd;

// 稠密矩阵（雅可比、信息矩阵等）。
using Matrix = Eigen::MatrixXd;

// 雅可比矩阵（对某一变量的导数）。
using JacobianMatrix = Eigen::MatrixXd;

// 信息矩阵 / 鲁棒核加权矩阵。
using InformationMatrix = Eigen::MatrixXd;

// 稀疏 Hessian 与右端项。
using SparseMatrix = Eigen::SparseMatrix<Scalar>;
using SparseTriplet = Eigen::Triplet<Scalar>;

} // namespace core

#endif // __CORE_TYPES_COMMON_H__
