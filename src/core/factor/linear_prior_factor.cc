#include "core/factor/linear_prior_factor.h"

#include "core/base/assert.h"

LinearPriorFactor::LinearPriorFactor(const std::vector<Variable *> &variables,
                                     const core::Matrix &sqrt_info,
                                     const core::ErrorVector &bias)
    : m_sqrt_info(sqrt_info), m_bias(bias)
{
    int offset = 0;
    for (Variable *var : variables)
    {
        GRAPH_ASSERT(var != nullptr);
        AddVariable(var);
        m_reference.push_back(var->Clone());
        m_offsets.push_back(offset);
        offset += static_cast<int>(var->Dim());
    }

    GRAPH_ASSERT(m_sqrt_info.rows() == offset);
    GRAPH_ASSERT(m_sqrt_info.cols() == offset);
    GRAPH_ASSERT(m_bias.size() == offset);
}

LinearPriorFactor::~LinearPriorFactor()
{
    for (Variable *reference : m_reference)
        delete reference;
}

Eigen::VectorXd LinearPriorFactor::Error() const
{
    const int total_dim = Dim();
    core::ErrorVector delta = core::ErrorVector::Zero(total_dim);
    for (int i = 0; i < NumVariables(); ++i)
    {
        const core::ErrorVector diff = VariableAt(i)->Minus(*m_reference[i]);
        GRAPH_ASSERT(static_cast<std::size_t>(diff.size()) == m_reference[i]->Dim());
        delta.segment(m_offsets[i], diff.size()) = diff;
    }
    return m_sqrt_info * delta + m_bias;
}

Eigen::MatrixXd LinearPriorFactor::Jacobian(int idx) const
{
    GRAPH_ASSERT(idx >= 0 && idx < NumVariables());
    const int dim = static_cast<int>(VariableAt(idx)->Dim());
    return m_sqrt_info.middleCols(m_offsets[idx], dim);
}
