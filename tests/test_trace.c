/* test_trace.c — 算法级 trace: 差量/快照回放、条件断点、逐步对拍、Release 宏、JSON */
#include "test_harness.h"
#include "em3d/trace.h"
#include <stdint.h>
#include <stdlib.h>
#include <math.h>

static void fill_step(Em3dTrace *t, float *a, int n, int nsteps) {
    em3d_trace_watch(t, "a", a, EM3D_TV_F32, n);
    for (int s = 0; s < nsteps; s++) {
        a[s % n] += 1.0f;
        em3d_trace_scalar(t, "s", (double)s);
        em3d_trace_step(t, (s % 3 == 0) ? "loop.body" : "loop.tail", s / 3, s);
    }
}

int main(void) {
    /* 无活动 trace 时 STEP 是空操作 */
    EM3D_STEP("nope", 0, 0);
    CHECK("inactive step is a no-op", em3d_trace_active() == NULL);

    float a[8] = {0};
    Em3dTrace *t = em3d_trace_open("toy", "{\"n\":8}", 7);
    CHECK("open", t && em3d_trace_nsteps(t) == 0);
    em3d_trace_begin(t);
    fill_step(t, a, 8, 70);   /* 覆盖第 0 与第 64 步的全量快照 */
    em3d_trace_begin(NULL);
    CHECK("70 steps recorded", em3d_trace_nsteps(t) == 70);
    CHECK("not degraded", em3d_trace_degraded(t) == 0);
    CHECK("algo id", !strcmp(em3d_trace_algo(t), "toy"));
    CHECK("seed", em3d_trace_seed(t) == 7);
    CHECK("anchor 0", !strcmp(em3d_trace_anchor(t, 0), "loop.body"));

    /* 逐步回放: 与现场再跑一遍一致 */
    float b[8] = {0};
    int ok_all = 1;
    for (long k = 0; k < 70; k++) {
        b[k % 8] += 1.0f;
        double out[8];
        int n = em3d_trace_get(t, k, em3d_trace_var_find(t, "a"), out, 8);
        if (n != 8) { ok_all = 0; break; }
        for (int i = 0; i < 8; i++) if (fabs(out[i] - b[i]) > 1e-12) ok_all = 0;
        double sv;
        if (em3d_trace_get(t, k, em3d_trace_var_find(t, "s"), &sv, 1) != 1 || fabs(sv - k) > 1e-12) ok_all = 0;
        (void)k;
    }
    CHECK("snapshot+delta replay matches 70 steps", ok_all);
    CHECK("hash nonzero", em3d_trace_hash(t) != 0);

    /* 条件断点 */
    CHECK("eval iter == 0 at step 0", em3d_trace_eval(t, 0, "iter == 0") == 1);
    CHECK("eval s == 10", em3d_trace_eval(t, 10, "s == 10") == 1);
    CHECK("eval abs(a[2]) > 0 at late step", em3d_trace_eval(t, 20, "abs(a[2]) > 0") == 1);
    CHECK("eval bad syntax", em3d_trace_eval(t, 0, "%%%") == -1);
    /* 找第一处 a[0] == 5 */
    long hit = -1;
    for (long k = 0; k < 70; k++) if (em3d_trace_eval(t, k, "a[0] == 5") == 1) { hit = k; break; }
    CHECK("condition a[0]==5 first at step 32 (0,8,16,24,32)", hit == 32);

    /* 对拍: 相同输入一致; 改一步即分叉 */
    float c[8] = {0};
    Em3dTrace *t2 = em3d_trace_open("toy", "{\"n\":8}", 7);
    em3d_trace_begin(t2);
    fill_step(t2, c, 8, 70);
    em3d_trace_begin(NULL);
    int var = 0, elem = 0;
    CHECK("identical traces diverge = -1", em3d_trace_diff(t, t2, 0, 0, &var, &elem) == -1);
    uint64_t h1 = em3d_trace_hash(t), h2 = em3d_trace_hash(t2);
    CHECK("same hash", h1 == h2);

    float d[8] = {0};
    Em3dTrace *t3 = em3d_trace_open("toy", "{\"n\":8}", 7);
    em3d_trace_begin(t3);
    em3d_trace_watch(t3, "a", d, EM3D_TV_F32, 8);
    for (int s = 0; s < 70; s++) {
        d[s % 8] += (s == 17) ? 2.0f : 1.0f;   /* 第 17 步写错 */
        em3d_trace_scalar(t3, "s", (double)s);
        em3d_trace_step(t3, (s % 3 == 0) ? "loop.body" : "loop.tail", s / 3, s);
    }
    em3d_trace_begin(NULL);
    long div = em3d_trace_diff(t, t3, 0, 0, &var, &elem);
    CHECK("first diverge is step 17", div == 17);
    CHECK("diverge var is a", var >= 0 && !strcmp(em3d_trace_var_name(t, var), "a"));
    CHECK("diverge elem is 17%8=1", elem == 1);
    em3d_trace_free(t3);

    /* 过滤器 */
    float e[4] = {0};
    Em3dTrace *tf = em3d_trace_open("f", "{}", 1);
    em3d_trace_set_filter(tf, "keep.");
    em3d_trace_begin(tf);
    em3d_trace_watch(tf, "e", e, EM3D_TV_F32, 4);
    e[0] = 1; em3d_trace_step(tf, "drop.x", 0, 0);
    e[1] = 2; em3d_trace_step(tf, "keep.y", 0, 1);
    em3d_trace_begin(NULL);
    CHECK("filter keeps only matching anchors", em3d_trace_nsteps(tf) == 1 && !strcmp(em3d_trace_anchor(tf, 0), "keep.y"));
    em3d_trace_free(tf);

    /* 内存上限降级: 只记每轮迭代第一步 */
    float f[2] = {0};
    Em3dTrace *td = em3d_trace_open("d", "{}", 1);
    em3d_trace_set_limit(td, 200);   /* 很小, 很快超过 */
    em3d_trace_begin(td);
    em3d_trace_watch(td, "f", f, EM3D_TV_F32, 2);
    for (int it = 0; it < 20; it++)
        for (int j = 0; j < 5; j++) { f[0] += 1; em3d_trace_step(td, "x", it, j); }
    em3d_trace_begin(NULL);
    CHECK("degraded flag", em3d_trace_degraded(td) == 1);
    CHECK("degraded records fewer than 100 steps", em3d_trace_nsteps(td) < 100);
    em3d_trace_free(td);

    /* JSON 写出 */
    char path[256];
    test_tmp_path(path, sizeof path, "em3d_trace_test.json");
    CHECK("save json", em3d_trace_save_json(t, path) == 0);
    FILE *fp = fopen(path, "rb");
    CHECK("json exists", fp != NULL);
    if (fp) {
        char buf[64] = {0};
        fread(buf, 1, 20, fp);
        fclose(fp);
        CHECK("json starts with format tag", !strncmp(buf, "{\"format\":\"em3d-tr", 18));
        remove(path);
    }

    /* 宏在有 trace 时记下 WATCH/STEP */
    float z[2] = {3, 4};
    Em3dTrace *tm = em3d_trace_open("m", "{}", 1);
    em3d_trace_begin(tm);
    EM3D_WATCH("z", z, EM3D_TV_F32, 2);
    EM3D_SCALAR("q", 9);
    EM3D_STEP("m.s", 1, 2);
    em3d_trace_begin(NULL);
    CHECK("macro recorded one step", em3d_trace_nsteps(tm) == 1);
    double qv;
    CHECK("macro scalar", em3d_trace_get(tm, 0, em3d_trace_var_find(tm, "q"), &qv, 1) == 1 && qv == 9);
    em3d_trace_free(tm);

    em3d_trace_free(t);
    em3d_trace_free(t2);
    TEST_SUMMARY("test_trace");
}
