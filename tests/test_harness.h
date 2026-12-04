#ifndef EM3D_TEST_HARNESS_H
#define EM3D_TEST_HARNESS_H
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
static int g_pass = 0, g_fail = 0;
#define CHECK(name, cond) do { \
    if (cond) { g_pass++; printf("  [PASS] %s\n", name); } \
    else { g_fail++; printf("  [FAIL] %s (line %d)\n", name, __LINE__); } \
} while (0)
#define TEST_SUMMARY(suite) do { \
    printf("[%s] %d passed, %d failed\n", suite, g_pass, g_fail); \
    return g_fail == 0 ? 0 : 1; \
} while (0)
/* 生成临时文件路径: 优先 TMPDIR / TEMP / TMP 环境变量, 否则当前目录。
   测试不再依赖预先存在的 build/ 目录, 可在任意工作目录运行。 */
static inline const char *test_tmp_path(char *buf, size_t cap, const char *name) {
    const char *d = getenv("TMPDIR");
    if (!d || !*d) d = getenv("TEMP");
    if (!d || !*d) d = getenv("TMP");
#ifdef _WIN32
    if (!d || !*d) d = ".";
#else
    if (!d || !*d) d = "/tmp";
#endif
    size_t n = strlen(d);
    const char *sep = (n > 0 && (d[n - 1] == '/' || d[n - 1] == '\\')) ? "" : "/";
    snprintf(buf, cap, "%s%s%s", d, sep, name);
    return buf;
}
#endif
