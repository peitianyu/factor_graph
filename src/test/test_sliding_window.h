#ifndef __TEST_SLIDING_WINDOW_H__
#define __TEST_SLIDING_WINDOW_H__

#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "core/marginalization/schur_complement_marginalizer.h"
#include "core/optimizer/optimizer.h"
#include "bivariate_factor.h"
#include "g2o_loader.h"
#include "variable_type.h"

// 滑动窗口 + 边缘化 demo：
// 逐帧加入位姿，窗口满了就边缘化最老的位姿（Schur 补 + 先验因子），
// 每一步都做一次局部优化，最后与全量优化结果对比。
class TestSlidingWindow
{
public:
    bool Run()
    {
        std::vector<Vertex> vertices;
        std::vector<Edge> edges;
        if (!Load("../dataset/killian.g2o", &vertices, &edges))
            return false;

        const int window_size = 30;

        // 1) 小规模：前 100 帧。检验边缘化机制本身——信息有没有被正确折算进先验，
        //    这一步滑动窗口应该和全量优化几乎完全一致。
        std::vector<Vertex> small_vertices(vertices.begin(), vertices.begin() + kSmallPoses);
        std::vector<Edge> small_edges;
        for (const Edge &e : edges)
        {
            if (e.a < kSmallPoses && e.b < kSmallPoses)
                small_edges.push_back(e);
        }
        int small_variables = 0;
        const double small_mean =
            Compare(small_vertices, small_edges, window_size, &small_variables);
        const bool small_ok = small_mean < kSmallTolerance;
        std::cout << "Sliding window (first " << kSmallPoses
                  << " poses): mean |dp| vs full batch = " << small_mean << " m ("
                  << (small_ok ? "PASSED" : "FAILED") << ")" << std::endl;

        // 2) 全量 1941 帧：图规模保持有界，但 1910 次边缘化的线性化误差会累积。
        int max_graph_variables = 0;
        const double mean_shift = Compare(vertices, edges, window_size, &max_graph_variables);
        const bool bounded = max_graph_variables <= window_size + 3;
        std::cout << "Sliding window (all poses): max variables in graph = " << max_graph_variables
                  << " (window " << window_size << "), mean |dp| vs full batch = " << mean_shift
                  << " m (" << (bounded ? "PASSED" : "FAILED") << ")" << std::endl;

        const bool ok = small_ok && bounded;
        std::cout << "Sliding window: " << (ok ? "PASSED" : "FAILED") << std::endl;
        return ok;
    }

private:
    struct Vertex
    {
        int id = 0;
        Eigen::Vector3d pose = Eigen::Vector3d::Zero();
    };

    struct Edge
    {
        int a = 0;
        int b = 0;
        double dx = 0.0;
        double dy = 0.0;
        double dtheta = 0.0;
        Eigen::Matrix3d sqrt_info = Eigen::Matrix3d::Identity();
    };

    static constexpr int kSmallPoses = 100;
    static constexpr double kSmallTolerance = 1e-2; // 小规模时与全量优化的平均位置差

    // 跑一遍滑动窗口，返回与全量优化的平均位置差。
    // max_variables 非空时顺带返回图里出现过的最大变量数。
    double Compare(const std::vector<Vertex> &vertices, const std::vector<Edge> &edges,
                   int window_size, int *max_variables)
    {
        const std::vector<Eigen::Vector3d> batch = FullBatch(vertices, edges);

        std::vector<Eigen::Vector3d> estimate;
        int local_max_variables = 0;
        int marginalizations = 0;
        if (!SlidingWindow(vertices, edges, window_size, &estimate, &local_max_variables,
                           &marginalizations))
            return 1e9;
        if (max_variables != nullptr)
            *max_variables = local_max_variables;

        double sum_shift = 0.0;
        for (size_t i = 0; i < estimate.size(); ++i)
            sum_shift += (estimate[i].head<2>() - batch[i].head<2>()).norm();
        return sum_shift / static_cast<double>(estimate.size());
    }

    static bool Load(const std::string &filename, std::vector<Vertex> *vertices,
                     std::vector<Edge> *edges)
    {
        std::ifstream file(filename);
        if (!file.is_open())
        {
            std::cout << "cannot open " << filename << std::endl;
            return false;
        }
        std::string line;
        while (std::getline(file, line))
        {
            std::stringstream ss(line);
            std::string type;
            ss >> type;
            if (type == "VERTEX_SE2")
            {
                Vertex v;
                ss >> v.id >> v.pose(0) >> v.pose(1) >> v.pose(2);
                vertices->push_back(v);
            }
            else if (type == "EDGE_SE2")
            {
                Edge e;
                double i11, i12, i13, i22, i23, i33;
                ss >> e.a >> e.b >> e.dx >> e.dy >> e.dtheta >> i11 >> i12 >> i13 >> i22 >> i23 >>
                    i33;
                const Eigen::Matrix3d info =
                    (Eigen::Matrix3d() << i11, i12, i13, i12, i22, i23, i13, i23, i33).finished();
                const Eigen::LLT<Eigen::Matrix3d> llt(info);
                if (llt.info() != Eigen::Success)
                    return false;
                e.sqrt_info = llt.matrixL();
                edges->push_back(e);
            }
        }
        return true;
    }

    // 用一条边的测量把 b 位姿从 a 位姿推出来。
    static Eigen::Vector3d Predict(const Eigen::Vector3d &a, const Edge &e, bool a_is_first)
    {
        if (a_is_first) // 测量是 a -> b
        {
            const double c = std::cos(a(2)), s = std::sin(a(2));
            return Eigen::Vector3d(a(0) + c * e.dx - s * e.dy, a(1) + s * e.dx + c * e.dy,
                                   g2o_loader::NormalizeAngle(a(2) + e.dtheta));
        }
        // 测量是 b -> a，反推 b
        const double c = std::cos(a(2)), s = std::sin(a(2));
        return Eigen::Vector3d(a(0) - (c * e.dx - s * e.dy), a(1) - (s * e.dx + c * e.dy),
                               g2o_loader::NormalizeAngle(a(2) - e.dtheta));
    }

    static std::vector<Eigen::Vector3d> FullBatch(const std::vector<Vertex> &vertices,
                                                  const std::vector<Edge> &edges)
    {
        FactorGraph graph;
        std::map<int, Pose2d *> poses;
        for (const Vertex &v : vertices)
        {
            Pose2d *p = new Pose2d(v.pose(0), v.pose(1), v.pose(2));
            graph.AddVariable(p);
            poses[v.id] = p;
        }
        poses[vertices.front().id]->fixed = true;
        for (const Edge &e : edges)
            graph.AddFactor(
                new Pose2PoseFactor(poses[e.a], poses[e.b], e.dx, e.dy, e.dtheta, e.sqrt_info));

        const core::OptimizationOption option;
        Optimizer optimizer(option);
        optimizer.Optimize(&graph);

        std::vector<Eigen::Vector3d> result;
        for (const Vertex &v : vertices)
            result.push_back(poses[v.id]->Pose());
        return result;
    }

    bool SlidingWindow(const std::vector<Vertex> &vertices, const std::vector<Edge> &edges,
                       int window_size, std::vector<Eigen::Vector3d> *estimate,
                       int *max_variables, int *marginalizations)
    {
        // 按位姿顺序处理；边在两端都加入后才加进图。
        std::map<int, Pose2d *> poses;
        std::map<int, std::vector<const Edge *>> edges_of;
        for (const Edge &e : edges)
        {
            edges_of[e.a].push_back(&e);
            edges_of[e.b].push_back(&e);
        }

        FactorGraph graph;
        std::vector<int> window; // 窗口内的自由位姿（按加入顺序）
        std::map<int, Eigen::Vector3d> latest;
        estimate->clear();

        const core::OptimizationOption option;
        Optimizer optimizer(option);

        for (size_t k = 0; k < vertices.size(); ++k)
        {
            const Vertex &v = vertices[k];
            Eigen::Vector3d init = v.pose;
            if (k > 0)
            {
                // 用与已加入位姿相连的边外推初值（模拟在线）。
                for (const Edge *e : edges_of[v.id])
                {
                    const int other = (e->a == v.id) ? e->b : e->a;
                    if (poses.count(other) == 0)
                        continue;
                    init = Predict(latest[other], *e, other == e->a);
                    break;
                }
            }

            Pose2d *pose = new Pose2d(init(0), init(1), init(2));
            if (k == 0)
                pose->fixed = true; // 第一帧固定作为锚点
            graph.AddVariable(pose);
            poses[v.id] = pose;
            latest[v.id] = init;
            if (k > 0)
                window.push_back(v.id);

            // 加入所有两端都在图里的边
            for (const Edge *e : edges_of[v.id])
            {
                const int other = (e->a == v.id) ? e->b : e->a;
                if (poses.count(other) == 0 || other == v.id)
                    continue;
                graph.AddFactor(new Pose2PoseFactor(poses[e->a], poses[e->b], e->dx, e->dy,
                                                    e->dtheta, e->sqrt_info));
            }

            // 先把窗口内的状态优化到收敛，再在收敛点做边缘化，
            // 否则线性化误差会随着每次边缘化累积。
            optimizer.Optimize(&graph);

            // 窗口超限：边缘化最老的自由位姿
            while (static_cast<int>(window.size()) > window_size)
            {
                const int oldest = window.front();
                window.erase(window.begin());
                Pose2d *victim = poses[oldest];
                SchurComplementMarginalizer marginalizer({victim});
                if (!marginalizer.Marginalize(&graph))
                    return false;
                poses.erase(oldest);
                ++(*marginalizations);
            }

            *max_variables = std::max(*max_variables, graph.NumVariables());
            for (const auto &entry : poses)
                latest[entry.first] = entry.second->Pose();
        }

        for (const Vertex &v : vertices)
            estimate->push_back(latest[v.id]);
        return true;
    }
};

#endif // __TEST_SLIDING_WINDOW_H__
