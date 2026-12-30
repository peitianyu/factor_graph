#ifndef __TEST_SLAM_G2O_H__
#define __TEST_SLAM_G2O_H__

#include <iostream>
#include <Eigen/Core>
#include<fstream>

#include"univariate_factor.h"
#include"bivariate_factor.h"
#include"variable_type.h"
#include"core/optimizer/optimizer.h"
#include "core/base/logging.h"
#include"g2o_loader.h"

class TestSlamG2o
{
public:
    void Run()
    {
        if (!g2o_loader::Load2d("../dataset/killian.g2o", &m_graph))
            std::cerr<<"Cant load g2o file"<<std::endl;

        // Fix the first variable.
        m_graph.GetVariables()[0]->fixed = true;

        Optimize();
    }
private:
    void Optimize()
    {
        DumpPoses("../log/original.txt", m_graph);
        core::OptimizationOption option;
        Optimizer optimizer(option);
        optimizer.Optimize(&m_graph);
        DumpPoses("../log/optimized.txt", m_graph);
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
            Pose2d *p = static_cast<Pose2d *>(variables[i]);
            file << i << " " << p->x() << " " << p->y() << " " << p->yaw_rad() << std::endl;
        }
    }

private:
    FactorGraph m_graph;
};

#endif // __TEST_SLAM_G2O_H__