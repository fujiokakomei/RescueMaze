#pragma once

// PC で動かす小さなテストの仕組み（PlatformIO も gtest も使わない）

#include <cmath>
#include <cstdio>
#include <vector>

namespace testing
{

struct TestCase
{
    const char *name;
    void (*fn)();
};

inline std::vector<TestCase> &registry()
{
    static std::vector<TestCase> tests;
    return tests;
}

inline int &failures()
{
    static int count = 0;
    return count;
}

struct Registrar
{
    Registrar(const char *name, void (*fn)()) { registry().push_back({name, fn}); }
};

inline int runAll()
{
    int failedTests = 0;
    for (const TestCase &t : registry())
    {
        const int before = failures();
        t.fn();
        const bool ok = failures() == before;
        std::printf("[%s] %s\n", ok ? " OK " : "FAIL", t.name);
        failedTests += ok ? 0 : 1;
    }
    std::printf("\n%d / %d tests passed\n", static_cast<int>(registry().size()) - failedTests,
                static_cast<int>(registry().size()));
    return failedTests == 0 ? 0 : 1;
}

} // namespace testing

#define TEST(name)                                                   \
    static void name();                                              \
    static testing::Registrar name##_registrar(#name, name);         \
    static void name()

#define CHECK(cond)                                                                       \
    do                                                                                    \
    {                                                                                     \
        if (!(cond))                                                                      \
        {                                                                                 \
            std::printf("    %s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #cond);       \
            testing::failures()++;                                                        \
        }                                                                                 \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                                          \
    do                                                                                                 \
    {                                                                                                  \
        const double _a = (a);                                                                         \
        const double _b = (b);                                                                         \
        if (!(std::fabs(_a - _b) <= (tol)))                                                            \
        {                                                                                              \
            std::printf("    %s:%d: CHECK_NEAR(%s, %s) failed: %.3f vs %.3f (tol %.3f)\n", __FILE__,     \
                        __LINE__, #a, #b, _a, _b, static_cast<double>(tol));                          \
            testing::failures()++;                                                                     \
        }                                                                                              \
    } while (0)
