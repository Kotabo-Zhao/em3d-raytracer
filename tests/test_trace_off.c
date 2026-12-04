/* test_trace_off.c — 以 -DEM3D_TRACE=0 编译, 宏必须展开为空 */
#include "test_harness.h"
#include "em3d/trace.h"

int main(void) {
    float a[4] = {1, 2, 3, 4};
    Em3dTrace *t = em3d_trace_open("off", "{}", 1);
    em3d_trace_begin(t);
    EM3D_WATCH("a", a, EM3D_TV_F32, 4);
    EM3D_SCALAR("x", 1);
    EM3D_STEP("should.be.empty", 0, 0);
    a[0] = 99;
    EM3D_STEP("still.empty", 1, 1);
    em3d_trace_begin(NULL);
    CHECK("EM3D_TRACE=0 records no steps", em3d_trace_nsteps(t) == 0);
    /* 显式 API 在 TRACE=0 时仍然可用 (只是宏为空) */
    em3d_trace_begin(t);
    em3d_trace_watch(t, "a", a, EM3D_TV_F32, 4);
    em3d_trace_step(t, "manual", 0, 0);
    em3d_trace_begin(NULL);
    CHECK("explicit API still works when macros are empty", em3d_trace_nsteps(t) == 1);
    em3d_trace_free(t);
    TEST_SUMMARY("test_trace_off");
}
