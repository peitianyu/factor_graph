#ifndef __CORE_FACTOR_ROBUST_KERNEL_H__
#define __CORE_FACTOR_ROBUST_KERNEL_H__

#include <cmath>

// 鲁棒核（M-estimator）：对残差做降权，抑制离群观测。
// 约定：给定残差平方和 s = ||e||^2，返回权重 w = ρ'(s)；
// 因子用 sqrt(w) 同时缩放误差与雅可比（IRLS 近似）。
class RobustKernel
{
public:
    virtual ~RobustKernel() = default;

    virtual const char *Name() const = 0;

    virtual double Weight(double squared_norm) const = 0;
};

// Huber：残差小的时候退化成二次，大了以后改成线性增长。
class HuberKernel : public RobustKernel
{
public:
    explicit HuberKernel(double delta = 1.0) : m_delta(delta) {}

    const char *Name() const override { return "Huber"; }

    double Weight(double squared_norm) const override
    {
        if (squared_norm <= m_delta * m_delta)
            return 1.0;
        return m_delta / std::sqrt(squared_norm);
    }

private:
    double m_delta;
};

// Cauchy：残差越大权重衰减越快。
class CauchyKernel : public RobustKernel
{
public:
    explicit CauchyKernel(double delta = 1.0) : m_delta(delta) {}

    const char *Name() const override { return "Cauchy"; }

    double Weight(double squared_norm) const override
    {
        return 1.0 / (1.0 + squared_norm / (m_delta * m_delta));
    }

private:
    double m_delta;
};

#endif // __CORE_FACTOR_ROBUST_KERNEL_H__
