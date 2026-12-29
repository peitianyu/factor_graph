#include "core/factor/jacobian/auto_diff_jacobian.h"

#include "core/utils.h"

core::JacobianMatrix AutoDiffJacobian::Compute(const Factor &factor, int idx) const
{
    // 自动微分需要因子残差能以对偶数标量求值，而 Factor::Error() 目前返回定型的
    // double 向量；接入模板化残差后在这里替换实现，此前回退到数值微分。
    static bool warned = false;
    if (!warned)
    {
        GRAPH_LOG("AutoDiffJacobian falls back to numerical jacobian until residuals are templated.");
        warned = true;
    }
    return m_fallback.Compute(factor, idx);
}
