#ifndef __CORE_MARGINALIZATION_MARGINALIZER_H__
#define __CORE_MARGINALIZATION_MARGINALIZER_H__

class FactorGraph;

// 边缘化扩展：依赖 graph 与 linear，由 optimizer 可选调用。
// 作为独立模块存在，不污染核心优化流程。
class Marginalizer
{
public:
    virtual ~Marginalizer() = default;

    virtual const char *Name() const = 0;

    // 对图做一次边缘化：删除被边缘化的变量，并用先验因子替换其观测。
    // 返回 true 表示图结构发生了变化。
    virtual bool Marginalize(FactorGraph *graph) = 0;
};

#endif // __CORE_MARGINALIZATION_MARGINALIZER_H__
