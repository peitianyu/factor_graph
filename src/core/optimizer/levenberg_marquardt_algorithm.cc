#include "core/optimizer/levenberg_marquardt_algorithm.h"

#include "core/linear/hessian_structure.h"
#include "core/base/assert.h"

LevenbergMarquardtAlgorithm::LevenbergMarquardtAlgorithm(double initial_lambda,
                                                         double lambda_increase,
                                                         double lambda_decrease)
    : m_lambda(initial_lambda),
      m_lambda_increase(lambda_increase),
      m_lambda_decrease(lambda_decrease)
{
}

void LevenbergMarquardtAlgorithm::PrepareLinearSystem(HessianStructure *hessian)
{
    GRAPH_ASSERT(hessian != nullptr);

    const int n = hessian->TotalDim();
    core::SparseMatrix identity(n, n);
    identity.setIdentity();
    hessian->H() += m_lambda * identity;
}

bool LevenbergMarquardtAlgorithm::AcceptStep(double current_error, double new_error)
{
    if (new_error < current_error)
    {
        m_lambda *= m_lambda_decrease;
        return true;
    }

    return false;
}

void LevenbergMarquardtAlgorithm::OnStepRejected()
{
    m_lambda *= m_lambda_increase;
}
