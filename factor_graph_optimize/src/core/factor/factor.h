#ifndef __CORE_FACTOR_FACTOR_H__
#define __CORE_FACTOR_FACTOR_H__

#include <memory>
#include <vector>

#include "core/types/common.h"
#include "core/variable/variable.h"

class JacobianStrategy;

// 因子模型：只表达“误差模型 + 变量依赖 + 信息矩阵/鲁棒核”。
// 雅可比如何计算由 JacobianStrategy 决定，因子不关心优化算法。
class Factor
{
public:
    Factor();

    virtual ~Factor();

    // --- 变量依赖（支持任意元数因子） ---
    int NumVariables() const;

    void AddVariable(Variable *v);

    Variable *VariableAt(int idx) const;

    // --- 残差模型 ---
    // Dimensionality of the error.
    virtual int Dim() const = 0;

    virtual Eigen::VectorXd Error() const = 0;

    // Returns e1 - e2.
    virtual Eigen::VectorXd SubtractError(const Eigen::VectorXd &e1, const Eigen::VectorXd &e2) const = 0;

    // --- 信息矩阵 / 鲁棒核 ---
    void SetSqrtInfo(const Eigen::MatrixXd &sqrt_info);
    bool HasSqrtInfo() const;
    Eigen::VectorXd WeightedError() const;
    Eigen::MatrixXd WeightedJacobian(int idx) const;

    // --- 雅可比计算策略 ---
    void SetJacobianStrategy(std::unique_ptr<JacobianStrategy> strategy);
    const JacobianStrategy &GetJacobianStrategy() const;

    // Jacobian wrt to the variable at idx, computed by the current strategy.
    // 因子也可以直接重写它（例如解析表达式已知的线性先验因子）。
    virtual Eigen::MatrixXd Jacobian(int idx) const;

protected:
    std::vector<Variable *> m_variables;

private:
    std::unique_ptr<JacobianStrategy> m_jacobian_strategy;
    Eigen::MatrixXd m_sqrt_info;
    bool m_sqrt_info_set = false;
};

#endif // __CORE_FACTOR_FACTOR_H__
