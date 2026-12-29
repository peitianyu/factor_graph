#ifndef __CORE_OPTIMIZER_LEVENBERG_MARQUARDT_ALGORITHM_H__
#define __CORE_OPTIMIZER_LEVENBERG_MARQUARDT_ALGORITHM_H__

#include "core/optimizer/optimization_algorithm.h"

// 列文伯格-马夸尔特：给 H 加阻尼，误差下降才接受该步，否则加大阻尼重试。
class LevenbergMarquardtAlgorithm : public OptimizationAlgorithm
{
public:
    explicit LevenbergMarquardtAlgorithm(double initial_lambda = 1e-3,
                                         double lambda_increase = 10.0,
                                         double lambda_decrease = 0.1);

    const char *Name() const override { return "LevenbergMarquardt"; }

    void PrepareLinearSystem(HessianStructure *hessian) override;

    bool AcceptStep(double current_error, double new_error) override;

    // 拒绝后加大阻尼，下一轮用更强的阻尼重新求解。
    void OnStepRejected() override;

    bool ContinueAfterRejection() const override { return true; }

    double Lambda() const { return m_lambda; }

private:
    double m_lambda;
    double m_lambda_increase;
    double m_lambda_decrease;
};

#endif // __CORE_OPTIMIZER_LEVENBERG_MARQUARDT_ALGORITHM_H__
