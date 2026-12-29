#ifndef __CORE_VARIABLE_VARIABLE_H__
#define __CORE_VARIABLE_VARIABLE_H__

#include <Eigen/Core>
#include <iostream>

// 变量抽象：只表达“变量是什么”“变量如何被增量更新”（流形上的 Plus）
// 以及切空间上的差（Minus）与状态拷贝（Clone，供边缘化等需要参考点的场景使用）。
class Variable
{
public:
    virtual ~Variable()
    {
        // std::cerr<<"Never delete Variable"<<std::endl;
    }

    // 变量的切空间维度。
    virtual size_t Dim() const = 0;

    // 在局部切空间上叠加增量 delta。
    virtual void Plus(const Eigen::VectorXd &delta) = 0;

    // 返回 delta 使得 other.Plus(delta) == *this。
    virtual Eigen::VectorXd Minus(const Variable &other) const = 0;

    // 深拷贝当前状态（固定标记一并复制）。
    virtual Variable *Clone() const = 0;

    // 把当前状态写成 Dim() 个标量（自动微分策略用它构造对偶数）。
    // 只有"状态就是切空间向量"的变量（Point2d / Pose2d / Point3d）才实现；
    // 流形变量（Pose3D）返回 false，自动微分策略会回退到数值微分。
    virtual bool StateValues(Eigen::VectorXd *values) const
    {
        (void)values;
        return false;
    }

    virtual void Print() const = 0;

    // 固定变量不参与线性系统，也不会被状态更新器修改。
    bool fixed = false;
};

#endif // __CORE_VARIABLE_VARIABLE_H__
