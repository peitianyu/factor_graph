#ifndef __CORE_TYPES_INDEX_H__
#define __CORE_TYPES_INDEX_H__

// 维度与索引相关的公共类型。
namespace core
{

// 变量在图中的位置描述：所在块偏移 m_idx 与块大小 m_dim。
struct VariableOrdering
{
public:
    inline VariableOrdering &SetDim(int val)
    {
        m_dim = val;
        return *this;
    }
    inline VariableOrdering &SetIdx(int val)
    {
        m_idx = val;
        return *this;
    }
    inline int Dim() const { return m_dim; }
    inline int Idx() const { return m_idx; }

private:
    int m_dim = 0;
    int m_idx = 0; // The index of this variable in the H matrix.
};

} // namespace core

#endif // __CORE_TYPES_INDEX_H__
