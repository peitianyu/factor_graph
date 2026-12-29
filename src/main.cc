#include"test_slam2d.h"

// 用法: ./g2o_slam2d [jacobian|p2p|p2pose|slam2d|slam3d]，不带参数则全部运行。
int main(int argc, char **argv)
{
    Test test;
    return test.Run(argc > 1 ? argv[1] : "");
}
