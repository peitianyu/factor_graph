#include "core/optimizer/convergence_checker.h"

#include <cmath>

#include "core/base/logging.h"

ConvergenceChecker::ConvergenceChecker(const core::OptimizationOption &option)
    : m_option(option)
{
}

bool ConvergenceChecker::Check(int iteration, double current_error, double new_error,
                               bool *converged) const
{
    if (!std::isfinite(new_error))
        return false;

    if (iteration + 1 >= m_option.max_iterations)
    {
        GRAPH_LOG("Max iterations reached.");
        return false;
    }

    // 误差上升不是收敛，只有下降量足够小才算收敛。
    if (new_error > current_error)
    {
        GRAPH_LOG("Error increased, stop without converging.");
        return false;
    }

    const double error_decrease = current_error - new_error;
    const double relative_decrease = (current_error > 0.0) ? (error_decrease / current_error) : 0.0;
    if ((error_decrease <= m_option.absolute_error_th) ||
        (relative_decrease <= m_option.relative_error_th))
    {
        GRAPH_LOG("Converged.");
        *converged = true;
        return false;
    }

    return true;
}
