// 轻量单元测试公共设施：不依赖第三方测试框架，兼容 C++17 / MSVC。
#pragma once

#include <cmath>
#include <cstdio>

namespace muftest {

inline int& failureCount()
{
    static int count = 0;
    return count;
}

inline int& checkCount()
{
    static int count = 0;
    return count;
}

inline void reportFailure(const char* file, int line, const char* expr)
{
    ++failureCount();
    std::printf("[FAIL] %s(%d): %s\n", file, line, expr);
}

inline void beginSection(const char* name)
{
    std::printf("== %s ==\n", name);
    std::fflush(stdout);
}

inline int finish(const char* suiteName)
{
    std::printf("---- %s: %d checks, %d failures ----\n", suiteName, checkCount(), failureCount());
    return failureCount() == 0 ? 0 : 1;
}

} // namespace muftest

#define TEST_CHECK(expr)                                    \
    do {                                                    \
        ++muftest::checkCount();                            \
        if (!(expr)) {                                      \
            muftest::reportFailure(__FILE__, __LINE__, #expr); \
        }                                                   \
    } while (0)

#define TEST_CHECK_NEAR(a, b, eps)                                                     \
    do {                                                                               \
        ++muftest::checkCount();                                                       \
        const double testLhs = static_cast<double>(a);                                 \
        const double testRhs = static_cast<double>(b);                                 \
        if (std::fabs(testLhs - testRhs) > (eps)) {                                    \
            ++muftest::failureCount();                                                 \
            std::printf("[FAIL] %s(%d): |%s - %s| = |%g - %g| > %g\n", __FILE__, __LINE__, \
                        #a, #b, testLhs, testRhs, static_cast<double>(eps));           \
        }                                                                              \
    } while (0)
