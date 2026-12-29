#include "core/factor/factor.h"

#include "core/factor/jacobian/jacobian_strategy.h"
#include "core/factor/jacobian/numerical_jacobian.h"
#include "core/utils.h"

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

Eigen::VectorXd Factor::WeightedError() const
{
    Eigen::VectorXd error = Error();

    if (m_sqrt_info_set)
    {
        GRAPH_ASSERT(m_sqrt_info.cols() == error.size());
        error = m_sqrt_info * error;
    }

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
