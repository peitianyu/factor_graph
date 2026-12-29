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
    std::vector<Variable *> m_variables_to_marginalize;
    Factor *m_last_prior = nullptr;
};

#endif // __CORE_MARGINALIZATION_SCHUR_COMPLEMENT_MARGINALIZER_H__
