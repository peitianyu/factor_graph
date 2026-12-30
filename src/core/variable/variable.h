#ifndef __CORE_VARIABLE_VARIABLE_H__
#define __CORE_VARIABLE_VARIABLE_H__

#include <vector>

#include <Eigen/Core>
#include <iostream>

#include "core/types/jet_state.h"
#include "core/base/assert.h"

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
    // 流形变量（Pose3D）返回 false。
    virtual bool StateValues(Eigen::VectorXd *values) const
    {
        (void)values;
        return false;
    }

    // 自动微分：把当前状态写成对偶数形式，delta 是切空间增量（值为 0、导数已设好）。
    // 默认实现用 StateValues + 加法，适用于"状态 == 切空间向量"的变量；
    // 流形变量（Pose3D）需要重写，用 Plus 的语义构造（p + R*δp, R*Exp(δθ)）。
    virtual bool JetStateValues(const std::vector<core::Jet> &delta,
                                core::JetState *state) const
    {
        Eigen::VectorXd values;
        if (!StateValues(&values))
            return false;
        GRAPH_ASSERT(values.size() == static_cast<int>(delta.size()));
        state->is_pose = false;
        state->values.resize(values.size());
        for (int k = 0; k < values.size(); ++k)
            state->values[k] = values[k] + delta[k];
        return true;
    }

    virtual void Print() const = 0;

    // 固定变量不参与线性系统，也不会被状态更新器修改。
    bool fixed = false;
};

#endif // __CORE_VARIABLE_VARIABLE_H__
