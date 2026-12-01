/* 物理自检: 自由空间 / 介质墙 / 金属墙 */
#include <stdio.h>
#include <math.h>
#include "engine.h"
#include "map.h"

static int fails = 0;
static void chk(const char *name, int ok, const char *detail) {
    printf("[%s] %-34s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) fails++;
}

static RtConfig base_cfg(void) {
    RtConfig c;
    memset(&c, 0, sizeof(c));
    c.tx = v2(20.0, 100.0);
    c.freq_ghz = 2.4;
    c.tx_dbm = 30.0;
    c.nrays = 6000;
    c.max_ref = 3;
    c.max_trans = 2;
    c.pol = 0;
    c.coherent = 0;
    c.spread3d = 1;
    c.capture = 1.0;
    c.thresh_db = -70.0;
    return c;
}

int main(void) {
    char buf[256];
    World wd;
    world_init(&wd, 200, 200);

    /* --- 1. 自由空间: PL 应等于 FSPL --- */
    RtConfig c = base_cfg();
    Sim *s = sim_create(&wd, &c);
    sim_set_rx_route(s, v2(30, 100), v2(190, 100), 40);
    sim_run(s, NULL);
    RxSet *rx = sim_rx(s);
    double worst = 0, maxerr = 0;
    int nhit = 0;
    for (int i = 0; i < rx->n; i++) {
        if (rx->pl[i] != rx->pl[i]) continue;
        nhit++;
        double e = fabs(rx->pl[i] - sim_fspl(s, rx->dist[i]));
        if (e > maxerr) maxerr = e;
        worst += e;
    }
    snprintf(buf, sizeof buf, "命中 %d/%d, 最大误差 %.3f dB, 平均 %.3f dB",
             nhit, rx->n, maxerr, nhit ? worst / nhit : 0.0);
    chk("自由空间 = Friis", nhit == rx->n && maxerr < 0.6, buf);
    sim_destroy(s);

    /* --- 2. 混凝土墙: 附加损耗应为正且量级合理 --- */
    world_init(&wd, 200, 200);
    wd.wall = (Wall *)malloc(4 * sizeof(Wall));
    wd.nwall = 1;
    wd.wall[0].a = v2(100, 0); wd.wall[0].b = v2(100, 200); wd.wall[0].mat = MAT_CONCRETE;
    c = base_cfg();
    s = sim_create(&wd, &c);
    sim_set_rx_route(s, v2(150, 100), v2(190, 100), 10);
    sim_run(s, NULL);
    rx = sim_rx(s);
    double excess = 0; int n2 = 0;
    for (int i = 0; i < rx->n; i++) {
        if (rx->pl[i] != rx->pl[i]) continue;
        excess += rx->pl[i] - sim_fspl(s, rx->dist[i]); n2++;
    }
    excess = n2 ? excess / n2 : 0;
    snprintf(buf, sizeof buf, "穿透附加损耗 %.2f dB (期望 3~25 dB)", excess);
    chk("混凝土墙穿透损耗", n2 == rx->n && excess > 3.0 && excess < 25.0, buf);
    sim_destroy(s);

    /* --- 3. 金属墙: 透射应几乎为零 --- */
    wd.wall[0].mat = MAT_METAL;
    c = base_cfg();
    c.max_ref = 2; c.max_trans = 2;
    s = sim_create(&wd, &c);
    sim_set_rx_route(s, v2(150, 100), v2(190, 100), 10);
    sim_run(s, NULL);
    rx = sim_rx(s);
    double mx = 0; int n3 = 0;
    for (int i = 0; i < rx->n; i++) {
        if (rx->pl[i] != rx->pl[i]) continue;
        double e = rx->pl[i] - sim_fspl(s, rx->dist[i]);
        if (e > mx) mx = e;
        n3++;
    }
    snprintf(buf, sizeof buf, "最大附加损耗 %.1f dB, 命中 %d/%d", mx, n3, rx->n);
    /* 无限大金属板后方: 无绕射模型时应完全遮蔽(无命中)或损耗极大 */
    chk("金属墙遮蔽", n3 == 0 || mx > 40.0, buf);
    sim_destroy(s);
    free(wd.wall);

    /* --- 4. 玻璃 vs 混凝土: 玻璃损耗应更小 --- */
    double loss[2];
    for (int k = 0; k < 2; k++) {
        world_init(&wd, 200, 200);
        wd.wall = (Wall *)malloc(sizeof(Wall));
        wd.nwall = 1;
        wd.wall[0].a = v2(100, 0); wd.wall[0].b = v2(100, 200);
        wd.wall[0].mat = k ? MAT_CONCRETE : MAT_GLASS;
        c = base_cfg();
        s = sim_create(&wd, &c);
        sim_set_rx_route(s, v2(160, 100), v2(160, 100), 2);
        sim_run(s, NULL);
        rx = sim_rx(s);
        loss[k] = rx->pl[0] - sim_fspl(s, rx->dist[0]);
        sim_destroy(s);
        free(wd.wall);
    }
    snprintf(buf, sizeof buf, "玻璃 %.2f dB < 混凝土 %.2f dB", loss[0], loss[1]);
    chk("材料排序 玻璃<混凝土", loss[0] < loss[1] && loss[0] >= 0, buf);

    /* --- 5. 随机地图可复现 --- */
    World a, b;
    world_init(&a, 200, 200); world_init(&b, 200, 200);
    world_generate(&a, MAP_GRID, 42, 0.8);
    world_generate(&b, MAP_GRID, 42, 0.8);
    int same = (a.nwall == b.nwall && a.nbld == b.nbld);
    if (same) for (int i = 0; i < a.nwall; i++)
        if (a.wall[i].a.x != b.wall[i].a.x || a.wall[i].mat != b.wall[i].mat) { same = 0; break; }
    snprintf(buf, sizeof buf, "墙 %d, 建筑 %d", a.nwall, a.nbld);
    chk("同种子地图可复现", same && a.nwall > 20, buf);
    world_generate(&b, MAP_GRID, 43, 0.8);
    chk("异种子地图不同", a.nwall != b.nwall || a.nbld != b.nbld, "");
    world_free(&a); world_free(&b);

    /* --- 6. 三种场景都能生成有效几何 --- */
    for (int m = 0; m < 3; m++) {
        World w; world_init(&w, 200, 200);
        world_generate(&w, (MapMode)m, 7, 0.7);
        snprintf(buf, sizeof buf, "墙=%d 建筑=%d", w.nwall, w.nbld);
        chk(m == 0 ? "场景: 城市街区" : m == 1 ? "场景: 随机建筑" : "场景: 室内户型",
            w.nwall > 10, buf);
        world_free(&w);
    }

    /* --- 7. 2D 柱面模型: 自由空间路径损耗指数应接近 1 --- */
    world_init(&wd, 200, 200);
    c = base_cfg();
    c.spread3d = 0;
    s = sim_create(&wd, &c);
    sim_set_rx_route(s, v2(30, 100), v2(190, 100), 60);
    sim_run(s, NULL);
    snprintf(buf, sizeof buf, "n = %.3f (期望 ≈1.0)", sim_stats(s)->fit_n);
    chk("2D 柱面扩展 n≈1", fabs(sim_stats(s)->fit_n - 1.0) < 0.05, buf);
    sim_destroy(s);

    /* --- 8. 网格热图模式 + 相干叠加 --- */
    world_init(&wd, 200, 200);
    world_generate(&wd, MAP_GRID, 7, 0.8);
    c = base_cfg();
    c.nrays = 4000;
    c.coherent = 1;
    s = sim_create(&wd, &c);
    sim_set_rx_grid(s, 80);
    sim_run(s, NULL);
    const RtStats *st = sim_stats(s);
    snprintf(buf, sizeof buf, "覆盖率 %.1f%%, 平均PL %.1f dB, n=%.2f, %.0f ms",
             st->coverage * 100, st->pl_mean, st->fit_n, st->elapsed_ms);
    chk("网格热图 + 相干叠加", st->coverage > 0.5 && st->pl_mean > st->fspl_mean, buf);
    sim_destroy(s);
    world_free(&wd);

    /* --- 9. 密集随机场景性能 --- */
    world_init(&wd, 200, 200);
    world_generate(&wd, MAP_RANDOM, 99, 1.0);
    c = base_cfg();
    c.nrays = 8000;
    c.max_ref = 4; c.max_trans = 3;
    s = sim_create(&wd, &c);
    sim_set_rx_grid(s, 120);
    sim_run(s, NULL);
    st = sim_stats(s);
    snprintf(buf, sizeof buf, "%d 墙, 覆盖率 %.1f%%, %.0f ms", wd.nwall, st->coverage * 100, st->elapsed_ms);
    chk("密集场景 8000 射线 < 8s", st->elapsed_ms < 8000 && st->coverage > 0.3, buf);
    sim_destroy(s);
    world_free(&wd);

    printf("\n%s (%d 项失败)\n", fails ? "存在失败" : "全部通过", fails);
    return fails ? 1 : 0;
}