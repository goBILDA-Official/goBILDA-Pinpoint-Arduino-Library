// Minimal test helpers. A test program returns report() from main(), which is 0 only if every check passed.
#pragma once
#include <cmath>
#include <cstdio>

inline int failedChecks = 0;

// Fails if the condition is false
#define CHECK(condition) \
    do{ \
        if(!(condition)){ \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
            failedChecks++; \
        } \
    }while(0)

// Fails if the two numbers differ by more than 0.001, or if either is NaN
#define CHECK_NEAR(actual, expected) \
    do{ \
        const double a_ = (actual), e_ = (expected); \
        if(!(std::fabs(a_ - e_) <= 1e-3)){ \
            std::printf("FAIL %s:%d: %s is %g, expected %g\n", __FILE__, __LINE__, #actual, a_, e_); \
            failedChecks++; \
        } \
    }while(0)

inline int report()
{
    if(failedChecks)
        std::printf("FAILED (%d)\n", failedChecks);
    else
        std::printf("PASSED\n");
    return failedChecks ? 1 : 0;
}
