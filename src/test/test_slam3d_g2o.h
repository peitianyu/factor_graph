#ifndef __TEST_SLAM3D_G2O_H__
#define __TEST_SLAM3D_G2O_H__

#include <iostream>
#include <Eigen/Core>
#include<fstream>

#include"univariate_factor.h"
#include"bivariate_factor.h"
#include"variable_type.h"
#include"core/optimizer/optimizer.h"
#include "core/base/logging.h"
#include"g2o_loader.h"

class TestSlam3dG2o
{
public:
    void Run()
    {
        if (!g2o_loader::Load3d("../dataset/torus3d_guess.g2o", &m_graph))
        // if (!g2o_loader::Load3d("../dataset/test3d.g2o", &m_graph))
            std::cerr<<"Cant load g2o file"<<std::endl;

        // Fix the first variable.
        m_graph.GetVariables()[0]->fixed = true;

        Optimize();
    }
private:
    void Optimize()
    {
        DumpPoses("../log/original3d.txt", m_graph);
        core::OptimizationOption option;
        Optimizer optimizer(option);
        optimizer.Optimize(&m_graph);
        DumpPoses("../log/optimized3d.txt", m_graph);
    }

    void DumpPoses(const std::string &filename, const FactorGraph &graph)
    {
        std::ofstream file(filename);
        if (!file.is_open())
        {
            GRAPH_LOG("Failed to open file: %s", filename.c_str());
            return;
        }

        const std::vector<Variable *> &variables = graph.GetVariables();
        for (int i = 0, count = variables.size(); i < count; ++i)
        {
            Pose3D *p = static_cast<Pose3D *>(variables[i]);
            file << i << " " << p->Point()(0) << " " << p->Point()(1) << " " << p->Point()(2)
                 << " " << p->Rot().Rot()(0) << " " << p->Rot().Rot()(1) << " " << p->Rot().Rot()(2) << std::endl;
        }
    }

    Eigen::Vector3d Quaternion2Angle(const Eigen::Quaterniond &in_q)
    {
        Eigen::Vector3d out_angle;
        Eigen::Quaterniond q = in_q.normalized();
        if (q.w() < 0)
            q = Eigen::Quaterniond(-q.w(), -q.x(), -q.y(), -q.z());
        double x = q.x();
        double y = q.y();
        double z = q.z();
        double norm_im = sqrt(x * x + y * y + z * z);
        if (norm_im < 1e-7)
        {
            out_angle(0) = 2 * x;
            out_angle(1) = 2 * y;
            out_angle(2) = 2 * z;
        }
        else
        {
            double th = 2 * atan2(norm_im, q.w());
            out_angle(0) = x / norm_im * th;
            out_angle(1) = y / norm_im * th;
            out_angle(2) = z / norm_im * th;
        }

        return out_angle;
    }

private:
    FactorGraph m_graph;
};

#endif // __TEST_SLAM3D_G2O_H__