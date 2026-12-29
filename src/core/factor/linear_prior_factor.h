#ifndef __CORE_FACTOR_LINEAR_PRIOR_FACTOR_H__
#define __CORE_FACTOR_LINEAR_PRIOR_FACTOR_H__

#include <vector>

#include "core/factor/factor.h"

// 线性先验因子：在参考点 x0 处把一组变量约束到二次型
//   E = 0.5 * || sqrt_info * (x ⊖ x0) + bias ||^2
// 该因子不引入测量模型，只承载边缘化后剩下的信息，
// 因此只依赖变量索引与 sqrt_info，不关心具体变量类型。
class LinearPriorFactor : public Factor
{
public:
    // variables 顺序即块顺序；sqrt_info 的行数 = 各变量切空间维度之和。
    // bias 让误差在参考点处不为零，用来复现被边缘化变量贡献的一次项。
    LinearPriorFactor(const std::vector<Variable *> &variables, const core::Matrix &sqrt_info,
                      const core::ErrorVector &bias);
    ~LinearPriorFactor() override;

    LinearPriorFactor(const LinearPriorFactor &) = delete;
    LinearPriorFactor &operator=(const LinearPriorFactor &) = delete;

    int Dim() const override { return static_cast<int>(m_sqrt_info.rows()); }

    Eigen::VectorXd Error() const override;

    Eigen::VectorXd SubtractError(const Eigen::VectorXd &e1,
                                  const Eigen::VectorXd &e2) const override
    {
        return e1 - e2;
    }

    // 解析雅可比：sqrt_info 中对应变量块的列。
    Eigen::MatrixXd Jacobian(int idx) const override;

private:
    std::vector<Variable *> m_reference; // 参考点（构造时深拷贝）
    std::vector<int> m_offsets;          // 各变量在拼接向量中的偏移
    core::Matrix m_sqrt_info;
    core::ErrorVector m_bias;
};

#endif // __CORE_FACTOR_LINEAR_PRIOR_FACTOR_H__
