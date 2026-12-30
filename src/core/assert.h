#ifndef CORE_ASSERT_H
#define CORE_ASSERT_H

#include <cstdio>
#include <cstdlib>

// 只用于内部不变量；输入校验应该返回错误，不要用断言。
#ifdef GRAPH_ENABLE_ASSERT
#define GRAPH_ASSERT(expr) \
    do { \
        if (!(expr)) { \
            fprintf(stderr, "Assertion failed: %s at %s:%i (%s)\n", #expr, __FILE__, __LINE__, __func__); \
            std::abort(); \
        } \
    } while (0)
#else
#define GRAPH_ASSERT(expr) ((void)0)
#endif

#endif // CORE_ASSERT_H
