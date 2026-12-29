#ifndef __TEST_SLAM2D_H__
#define __TEST_SLAM2D_H__

#include "test_algorithm.h"
#include "test_benchmark.h"
#include "test_block_solver.h"
#include "test_imu.h"
#include "test_incremental.h"
#include "test_robust_kernel.h"
#include "test_sliding_window.h"
#include "test_jacobian.h"
#include "test_marginalization.h"
#include "test_point2point.h"
#include "test_point2pose.h"
#include "test_slam3d_g2o.h"
#include "test_slam_g2o.h"

#include <iostream>
#include <string>
#include <chrono>



class Test
{
public:
    // name 为空时运行全部用例。
    int Run(const std::string &name = "")
    {
        bool all = name.empty();
        bool ok = true;

        if (all || name == "jacobian")
        {
            TestJacobian test_jacobian;
            ok &= test_jacobian.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "algorithm")
        {
            TestAlgorithm test_algorithm;
            ok &= test_algorithm.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "imu")
        {
            TestImu test_imu;
            ok &= test_imu.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "incremental")
        {
            TestIncremental test_incremental;
            ok &= test_incremental.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "robust")
        {
            TestRobustKernel test_robust_kernel;
            ok &= test_robust_kernel.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "window")
        {
            TestSlidingWindow test_sliding_window;
            ok &= test_sliding_window.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "marginalization")
        {
            TestMarginalization test_marginalization;
            ok &= test_marginalization.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "block")
        {
            TestBlockSolver test_block_solver;
            ok &= test_block_solver.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "bench")
        {
            TestBenchmark test_benchmark;
            test_benchmark.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "p2p")
        {
            TestPoint2PointSlam test_point2point;
            test_point2point.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "p2pose")
        {
            TestPoint2PoseSlam test_point2pose;
            test_point2pose.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "slam2d")
        {
            TestSlamG2o test_slam_g2o;
            test_slam_g2o.Run();
            std::cout << "------------------------------------" << std::endl;
        }
        if (all || name == "slam3d")
        {
            TestSlam3dG2o test_slam3d_g2o;
            test_slam3d_g2o.Run();
            std::cout << "------------------------------------" << std::endl;
        }

        return ok ? 0 : 1;
    }
};

#endif // __TEST_SLAM2D_H__
