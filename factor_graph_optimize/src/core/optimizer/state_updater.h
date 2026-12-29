#ifndef __CORE_OPTIMIZER_STATE_UPDATER_H__
#define __CORE_OPTIMIZER_STATE_UPDATER_H__

#include "core/linear/variable_index.h"
#include "core/types/common.h"

// 状态更新器：把线性求解得到的 dx 应用到变量上（以及回滚被拒绝的步）。
// 只依赖变量索引与变量自身的 Plus 语义，不关心算法和稀疏结构。
class StateUpdater
{
public:
    void Apply(const VariableIndex &index, const core::ErrorVector &dx) const;

    // 回滚一次已应用的增量（LM 等需要试步的算法使用）。
    void Revert(const VariableIndex &index, const core::ErrorVector &dx) const;
};

#endif // __CORE_OPTIMIZER_STATE_UPDATER_H__
