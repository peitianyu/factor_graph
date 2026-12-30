#include "core/factor/factor.h"

#include "core/factor/jacobian/jacobian_strategy.h"
#include "core/factor/robust_kernel.h"
#include "core/factor/jacobian/numerical_jacobian.h"
#include "core/base/assert.h"

Factor::Factor()
    : m_jacobian_strategy(new NumericalJacobian())
{
}

Factor::~Factor() = default;

int Factor::NumVariables() const
{
    return static_cast<int>(m_variables.size());
}

void Factor::AddVariable(Variable *v)
{
    GRAPH_ASSERT(v != nullptr);
    m_variables.push_back(v);
}

Variable *Factor::VariableAt(int idx) const
{
    GRAPH_ASSERT(idx >= 0 && idx < NumVariables());
    return m_variables[idx];
}

void Factor::SetSqrtInfo(const Eigen::MatrixXd &sqrt_info)
{
    m_sqrt_info = sqrt_info;
    m_sqrt_info_set = true;
}

bool Factor::HasSqrtInfo() const
{
    return m_sqrt_info_set;
}

void Factor::SetRobustKernel(std::unique_ptr<RobustKernel> kernel)
{
    GRAPH_ASSERT(kernel != nullptr);
    m_robust_kernel = std::move(kernel);
}

double Factor::RobustWeight() const
{
    if (m_robust_kernel == nullptr)
        return 1.0;
    // 权重按"只乘过 sqrt_info"的残差算，避免重复加权。
    Eigen::VectorXd error = Error();
    if (m_sqrt_info_set)
        error = m_sqrt_info * error;
    return m_robust_kernel->Weight(error.squaredNorm());
}

Eigen::VectorXd Factor::WeightedError() const
{
    Eigen::VectorXd error = Error();

    if (m_sqrt_info_set)
    {
        GRAPH_ASSERT(m_sqrt_info.cols() == error.size());
        error = m_sqrt_info * error;
    }

    const double weight = RobustWeight();
    if (weight != 1.0)
        error *= std::sqrt(weight);

    return error;
}

Eigen::MatrixXd Factor::WeightedJacobian(int idx) const
{
    Eigen::MatrixXd jacobian = Jacobian(idx);

    if (m_sqrt_info_set)
    {
        GRAPH_ASSERT(m_sqrt_info.cols() == jacobian.rows());
        jacobian = m_sqrt_info * jacobian;
    }

    const double weight = RobustWeight();
    if (weight != 1.0)
        jacobian *= std::sqrt(weight);

    return jacobian;
}

void Factor::SetJacobianStrategy(std::unique_ptr<JacobianStrategy> strategy)
{
    GRAPH_ASSERT(strategy != nullptr);
    m_jacobian_strategy = std::move(strategy);
}

const JacobianStrategy &Factor::GetJacobianStrategy() const
{
    return *m_jacobian_strategy;
}

Eigen::MatrixXd Factor::Jacobian(int idx) const
{
    GRAPH_ASSERT(idx >= 0 && idx < NumVariables());
    return m_jacobian_strategy->Compute(*this, idx);
}
