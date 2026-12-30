#ifndef __CORE_MARGINALIZATION_SCHUR_COMPLEMENT_MARGINALIZER_H__
#define __CORE_MARGINALIZATION_SCHUR_COMPLEMENT_MARGINALIZER_H__

#include <vector>

#include "core/factor/factor.h"
#include "core/marginalization/marginalizer.h"
#include "core/variable/variable.h"

// Schur 补边缘化：把待边缘化变量从图里消掉，
// 并把它们携带的信息折算成一个作用于相邻保留变量的线性先验因子。
// 依赖 graph 与 linear，不改变核心优化流程。
class SchurComplementMarginalizer : public Marginalizer
{
public:
    explicit SchurComplementMarginalizer(std::vector<Variable *> variables_to_marginalize);

    const char *Name() const override { return "SchurComplement"; }

    // 返回 true 表示图结构发生了变化。
    bool Marginalize(FactorGraph *graph) override;

    // 最近一次边缘化后新增的先验因子（没有则为 nullptr）。
    Factor *LastPriorFactor() const { return m_last_prior; }

private:
    // 把 Schur 补出来的二次型 (H_prior, b_prior) 分解成先验因子的
    //   sqrt_info^T sqrt_info = H_prior, sqrt_info^T bias = -b_prior。
    // H_prior 正定走 LLT；半正定（保留变量整体还缺一个刚体自由度）走特征分解，
    // 零特征值对应的方向留下全零行，不再当成失败。
    static bool FactorizePrior(const core::Matrix &H_prior, const core::ErrorVector &b_prior,
                               core::Matrix *sqrt_info, core::ErrorVector *bias);

    std::vector<Variable *> m_variables_to_marginalize;
    Factor *m_last_prior = nullptr;
};

#endif // __CORE_MARGINALIZATION_SCHUR_COMPLEMENT_MARGINALIZER_H__
