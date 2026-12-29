#ifndef __UNIVARIATE_FACTOR_H__
#define __UNIVARIATE_FACTOR_H__

#include"core/factor/factor.h"
#include"core/factor/autodiff_factor.h"
#include"core/factor/jacobian/analytic_jacobian.h"
#include"variable_type.h"
#include<Eigen/Core>
#include<memory>

class PriorFactor : public Factor, public AutoDiffFactor
{
public:
    PriorFactor(Point2d *p, const Eigen::Vector2d &measurement) : m_measurement(measurement)
    {
        AddVariable(p);
    }

    virtual int Dim()const { return 2; }

    virtual Eigen::VectorXd Error()const override
    {
        return (static_cast<Point2d*>(this->VariableAt(0))->Position() - m_measurement);
    }

    virtual Eigen::VectorXd SubtractError(const Eigen::VectorXd& e1, const Eigen::VectorXd& e2)const override
    {
        return (e1 - e2);
    }

    // 自动微分：残差是线性的，对偶数版本只是把减法换成对偶数减法。
    bool JetError(const std::vector<core::JetState>& states,
                  core::JetVector* error) const override
    {
        error->resize(2);
        (*error)[0] = states[0].values[0] - m_measurement.x();
        (*error)[1] = states[0].values[1] - m_measurement.y();
        return true;
    }
private:
    Eigen::Vector2d m_measurement;
};

class GPSFactor : public Factor, public AutoDiffFactor
{
public:
    GPSFactor(Point2d *p, const Eigen::Vector2d &measurement) : m_measurement(measurement)
    {
        AddVariable(p);
        // 误差对位置是线性的, 雅可比恒为单位阵, 这里演示如何注入解析微分策略。
        SetJacobianStrategy(std::unique_ptr<JacobianStrategy>(new AnalyticJacobian(
            [](const Factor &factor, int idx) {
                return core::JacobianMatrix::Identity(factor.Dim(),
                                                      factor.VariableAt(idx)->Dim());
            })));
    }

    virtual int Dim()const { return 2; }

    virtual Eigen::VectorXd Error()const override
    {
        return (static_cast<Point2d*>(this->VariableAt(0))->Position() - m_measurement);
    }

    virtual Eigen::VectorXd SubtractError(const Eigen::VectorXd& e1, const Eigen::VectorXd& e2)const override
    {
        return (e1 - e2);
    }

    bool JetError(const std::vector<core::JetState>& states,
                  core::JetVector* error) const override
    {
        error->resize(2);
        (*error)[0] = states[0].values[0] - m_measurement.x();
        (*error)[1] = states[0].values[1] - m_measurement.y();
        return true;
    }

private:
    Eigen::Vector2d m_measurement;
};



#endif // __UNIVARIATE_FACTOR_H__