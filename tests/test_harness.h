#ifndef EM3D_TEST_HARNESS_H
#define EM3D_TEST_HARNESS_H
#include <stdio.h>
#include <math.h>
static int g_pass = 0, g_fail = 0;
#define CHECK(name, cond) do { \
    if (cond) { g_pass++; printf("  [PASS] %s\n", name); } \
    else { g_fail++; printf("  [FAIL] %s (line %d)\n", name, __LINE__); } \
} while (0)
#define TEST_SUMMARY(suite) do { \
    printf("[%s] %d passed, %d failed\n", suite, g_pass, g_fail); \
    return g_fail == 0 ? 0 : 1; \
} while (0)
#endif
