/* 3D 射线追踪引擎物理自检。依赖 tests/stub_scene.c 提供的自足桩场景。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "rt3.h"

static int fails = 0;
static void chk(const char *name, int ok, const char *detail) {
    printf("[%s] %-32s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) fails++;
}

static Rt3Cfg base_cfg(void) {
    Rt3Cfg c;
    memset(&c, 0, sizeof(c));
    c.tx        = v3(20.0f, 100.0f, 1.5f);
    c.freq_ghz  = 2.4f;
    c.tx_dbm    = 30.0f;
    c.tx_gain   = 0.0f;
    c.rx_gain   = 0.0f;
    c.nrays     = 6000;
    c.max_ref   = 3;
    c.max_trans = 2;
    c.pol       = 0;
    c.coherent  = 0;
    c.capture   = 1.0f;
    c.thresh_db = -70.0f;
    c.rx_h      = 1.5f;
    return c;
}

/* ---- 手工向桩场景追加三角形 (无 BVH, 暴力求交) ---- */
static void push_tri(Scene *s, V3 a, V3 b, V3 c, int mat) {
    if (s->ntri + 1 > s->tcap) {
        int nc = s->tcap ? s->tcap * 2 : 64;
        while (nc < s->ntri + 1) nc *= 2;
        s->tri = (Tri *)realloc(s->tri, (size_t)nc * sizeof(Tri));
        s->tcap = nc;
    }
    Tri *t = &s->tri[s->ntri++];
    t->p[0] = a.x; t->p[1] = a.y; t->p[2] = a.z;
    t->p[3] = b.x; t->p[4] = b.y; t->p[5] = b.z;
    t->p[6] = c.x; t->p[7] = c.y; t->p[8] = c.z;
    V3 n = nm(cr(sb(b, a), sb(c, a)));
    t->n[0] = n.x; t->n[1] = n.y; t->n[2] = n.z;
    t->mat = mat; t->bld = -1;
}

/* x = 常数处的无限大(世界尺度)介质板 */
static void wall_x(Scene *s, float x, int mat) {
    float sz = s->size;
    push_tri(s, v3(x, 0, 0), v3(x, sz, 0), v3(x, sz, sz), mat);
    push_tri(s, v3(x, 0, 0), v3(x, sz, sz), v3(x, 0, sz), mat);
}

/* 选取距世界中心最近的空旷点放置 Tx (避免落在建筑内或世界角落) */
static V3 find_free(const Scene *s, float h) {
    V3 best = v3(s->size * 0.5f, s->size * 0.5f, h);
    float bd = 1e30f;
    for (int j = 0; j < 80; j++)
        for (int i = 0; i < 80; i++) {
            V3 p = v3(((float)i + 0.5f) * s->size / 80.0f, ((float)j + 0.5f) * s->size / 80.0f, h);
            if (scene_inside(s, p)) continue;
            float dx = p.x - s->size * 0.5f, dy = p.y - s->size * 0.5f;
            float d = dx * dx + dy * dy;
            if (d < bd) { bd = d; best = p; }
        }
    return best;
}

static int is_nan(float x) { return !(x == x); }

int main(void) {
    char buf[256];
    Scene sc;

    /* --- 1. 自由空间: PL == FSPL, 且全部命中 --- */
    scene_init(&sc, 200.0f);
    Rt3Cfg c = base_cfg();
    Rt3 *r = rt3_create(&sc, &c);
    rt3_rx_route(r, v3(30, 100, 1.5f), v3(190, 100, 1.5f), 40);
    rt3_run(r, NULL);
    Rx3 *rx = rt3_rx(r);
    double maxerr = 0, sumerr = 0, prxerr = 0;
    int nhit = 0;
    for (int i = 0; i < rx->n; i++) {
        if (is_nan(rx->pl[i])) continue;
        nhit++;
        double e = fabs(rx->pl[i] - rt3_fspl(r, rx->dist[i]));
        if (e > maxerr) maxerr = e;
        sumerr += e;
        double pe = fabs(rx->prx[i] - (c.tx_dbm + c.tx_gain + c.rx_gain - rx->pl[i]));
        if (pe > prxerr) prxerr = pe;
    }
    snprintf(buf, sizeof buf, "命中 %d/%d, 最大误差 %.4f dB, 平均 %.4f dB",
             nhit, rx->n, maxerr, nhit ? sumerr / nhit : 0.0);
    chk("自由空间 = Friis", nhit == rx->n && maxerr < 0.05, buf);
    snprintf(buf, sizeof buf, "Prx = Pt+Gt+Gr-PL, 最大偏差 %.4f dB", prxerr);
    chk("接收功率换算一致", prxerr < 0.01, buf);

    /* --- 2. 自由空间拟合指数 n ≈ 2 --- */
    const Rt3Stats *st = rt3_stats(r);
    snprintf(buf, sizeof buf, "n = %.4f, PL0 = %.2f dB, sigma = %.4f dB",
             st->fit_n, st->fit_pl0, st->fit_sigma);
    chk("球面扩展拟合 n≈2", fabs(st->fit_n - 2.0f) < 0.02 && st->fit_sigma < 0.05f, buf);
    double fs_theory = 20.0 * log10(4.0 * PI3 / (C0 / (2.4e9)));
    snprintf(buf, sizeof buf, "PL0 = %.3f dB (理论 %.3f dB)", st->fit_pl0, fs_theory);
    chk("拟合截距 = 20log10(4pi/lambda)", fabs(st->fit_pl0 - fs_theory) < 0.05, buf);
    rt3_destroy(r);
    scene_free(&sc);

    /* --- 3. 混凝土板正入射: 附加损耗 ≈ 13.39 dB (与 2D 一致) --- */
    scene_init(&sc, 200.0f);
    wall_x(&sc, 100.0f, M_CONCRETE);
    c = base_cfg();
    c.tx = v3(50.0f, 100.0f, 1.5f);
    r = rt3_create(&sc, &c);
    rt3_rx_route(r, v3(150, 100, 1.5f), v3(190, 100, 1.5f), 10);
    rt3_run(r, NULL);
    rx = rt3_rx(r);
    double exc = 0; int n2 = 0;
    for (int i = 0; i < rx->n; i++) {
        if (is_nan(rx->pl[i])) continue;
        exc += rx->pl[i] - rt3_fspl(r, rx->dist[i]); n2++;
    }
    exc = n2 ? exc / n2 : 0.0;
    snprintf(buf, sizeof buf, "穿透附加损耗 %.3f dB (2D 参考 13.39 dB), 命中 %d/%d",
             exc, n2, rx->n);
    chk("混凝土板穿透损耗≈13dB", n2 == rx->n && fabs(exc - 13.39) < 0.5, buf);
    rt3_destroy(r);
    scene_free(&sc);

    /* --- 4. 玻璃 < 混凝土 --- */
    double loss[2];
    for (int k = 0; k < 2; k++) {
        scene_init(&sc, 200.0f);
        wall_x(&sc, 100.0f, k ? M_CONCRETE : M_GLASS);
        c = base_cfg();
        c.tx = v3(50.0f, 100.0f, 1.5f);
        r = rt3_create(&sc, &c);
        rt3_rx_route(r, v3(160, 100, 1.5f), v3(160, 100, 1.5f), 2);
        rt3_run(r, NULL);
        rx = rt3_rx(r);
        loss[k] = is_nan(rx->pl[0]) ? 1e9 : rx->pl[0] - rt3_fspl(r, rx->dist[0]);
        rt3_destroy(r);
        scene_free(&sc);
    }
    snprintf(buf, sizeof buf, "玻璃 %.3f dB < 混凝土 %.3f dB", loss[0], loss[1]);
    chk("材料排序 玻璃<混凝土", loss[0] < loss[1] && loss[0] >= 0.0 && loss[0] < 5.0, buf);

    /* --- 5. 金属板后方完全遮蔽 --- */
    scene_init(&sc, 200.0f);
    wall_x(&sc, 100.0f, M_METAL);
    c = base_cfg();
    c.tx = v3(50.0f, 100.0f, 1.5f);
    c.max_ref = 2; c.max_trans = 2;
    r = rt3_create(&sc, &c);
    rt3_rx_route(r, v3(150, 100, 1.5f), v3(190, 100, 1.5f), 10);
    rt3_run(r, NULL);
    rx = rt3_rx(r);
    double mx = 0; int n3 = 0;
    for (int i = 0; i < rx->n; i++) {
        if (is_nan(rx->pl[i])) continue;
        double e = rx->pl[i] - rt3_fspl(r, rx->dist[i]);
        if (e > mx) mx = e;
        n3++;
    }
    snprintf(buf, sizeof buf, "命中 %d/%d, 最大附加损耗 %.1f dB", n3, rx->n, mx);
    chk("金属板遮蔽", n3 == 0 || mx > 40.0, buf);
    rt3_destroy(r);
    scene_free(&sc);

    /* --- 6. TM 极化可运行且与 TE 不同 --- */
    double poloss[2];
    for (int k = 0; k < 2; k++) {
        scene_init(&sc, 200.0f);
        wall_x(&sc, 100.0f, M_CONCRETE);
        c = base_cfg();
        c.tx = v3(50.0f, 100.0f, 1.5f);
        c.pol = k;
        r = rt3_create(&sc, &c);
        rt3_rx_route(r, v3(160, 100, 1.5f), v3(160, 100, 1.5f), 2);
        rt3_run(r, NULL);
        rx = rt3_rx(r);
        poloss[k] = is_nan(rx->pl[0]) ? 1e9 : rx->pl[0] - rt3_fspl(r, rx->dist[0]);
        rt3_destroy(r);
        scene_free(&sc);
    }
    snprintf(buf, sizeof buf, "TE %.3f dB / TM %.3f dB (正入射应相同)", poloss[0], poloss[1]);
    chk("TE/TM 正入射一致", fabs(poloss[0] - poloss[1]) < 0.05, buf);

    /* --- 7. 网格热图模式 (城市场景) --- */
    scene_init(&sc, 200.0f);
    scene_generate(&sc, SC_CITY, 7u, 0.8f);
    c = base_cfg();
    c.tx = find_free(&sc, 1.5f);
    c.nrays = 6000;
    r = rt3_create(&sc, &c);
    rt3_rx_grid(r, 60, 1.5f);
    rt3_run(r, NULL);
    st = rt3_stats(r);
    snprintf(buf, sizeof buf, "%d 三角形, 覆盖率 %.1f%%, 平均PL %.1f dB (FS %.1f), n=%.2f, %.0f ms",
             sc.ntri, st->coverage * 100, st->pl_mean, st->fspl_mean, st->fit_n, st->elapsed_ms);
    chk("网格热图模式", st->coverage > 0.5 && st->pl_mean > st->fspl_mean, buf);

    /* --- 8. 可视化缓冲不变量 --- */
    Viz3 *vz = rt3_viz(r);
    int vok = (vz->nseg > 0 && vz->nseg <= vz->cap && vz->nseg == vz->nfill);
    int bad = 0;
    for (int i = 0; i < vz->nseg; i++) {
        if (vz->seg[i].depth > c.max_ref + c.max_trans) bad++;
        if (vz->seg[i].db > 0.01f) bad++;
    }
    snprintf(buf, sizeof buf, "nseg=%d/%d, nfill=%d, 非法段 %d",
             (int)vz->nseg, vz->cap, vz->nfill, bad);
    chk("可视化缓冲发布一致", vok && bad == 0, buf);
    rt3_destroy(r);

    /* --- 9. 相干叠加模式 --- */
    c = base_cfg();
    c.tx = find_free(&sc, 1.5f);
    c.nrays = 4000;
    c.coherent = 1;
    r = rt3_create(&sc, &c);
    rt3_rx_grid(r, 50, 1.5f);
    rt3_run(r, NULL);
    st = rt3_stats(r);
    snprintf(buf, sizeof buf, "覆盖率 %.1f%%, 平均PL %.1f dB, PL范围 %.1f~%.1f, %.0f ms",
             st->coverage * 100, st->pl_mean, st->pl_min, st->pl_max, st->elapsed_ms);
    chk("相干叠加模式", st->coverage > 0.3 && st->pl_mean > st->fspl_mean - 3.0f, buf);
    rt3_destroy(r);

    /* --- 10. 同配置两次运行结果一致 --- */
    float *snap = NULL; int sn = 0;
    for (int k = 0; k < 2; k++) {
        c = base_cfg();
        c.tx = find_free(&sc, 1.5f);
        c.nrays = 3000;
        r = rt3_create(&sc, &c);
        rt3_rx_grid(r, 40, 1.5f);
        rt3_run(r, NULL);
        rx = rt3_rx(r);
        if (k == 0) {
            sn = rx->n;
            snap = (float *)malloc((size_t)sn * sizeof(float));
            memcpy(snap, rx->pl, (size_t)sn * sizeof(float));
        } else {
            int same = (sn == rx->n);
            if (same)
                for (int i = 0; i < sn; i++) {
                    int a = is_nan(snap[i]), b = is_nan(rx->pl[i]);
                    if (a != b || (!a && snap[i] != rx->pl[i])) { same = 0; break; }
                }
            snprintf(buf, sizeof buf, "%d 点逐位比较", sn);
            chk("同配置可复现", same, buf);
        }
        rt3_destroy(r);
    }
    free(snap);
    scene_free(&sc);

    /* --- 11. 取消标志 --- */
    scene_init(&sc, 200.0f);
    scene_generate(&sc, SC_RANDOM, 99u, 1.0f);
    c = base_cfg();
    c.tx = find_free(&sc, 1.5f);
    r = rt3_create(&sc, &c);
    rt3_rx_grid(r, 40, 1.5f);
    volatile LONG cancel = 1;
    rt3_run(r, &cancel);
    st = rt3_stats(r);
    snprintf(buf, sizeof buf, "nodes=%lld, %.1f ms", st->nodes, st->elapsed_ms);
    chk("取消标志立即生效", st->nodes < 2000, buf);
    rt3_destroy(r);

    /* --- 12. 密集场景性能 --- */
    c = base_cfg();
    c.tx = find_free(&sc, 1.5f);
    c.nrays = 8000;
    c.max_ref = 4; c.max_trans = 3;
    r = rt3_create(&sc, &c);
    rt3_rx_grid(r, 100, 1.5f);
    rt3_run(r, NULL);
    st = rt3_stats(r);
    snprintf(buf, sizeof buf, "%d 射线 x %d 接收点, %d 三角形, 覆盖率 %.1f%%, %.0f ms, nodes=%lld",
             c.nrays, rt3_rx(r)->n, sc.ntri, st->coverage * 100, st->elapsed_ms, st->nodes);
    chk("密集场景 8000 射线 < 8s", st->elapsed_ms < 8000.0f && st->coverage > 0.3, buf);
    printf("       性能: %s\n", buf);
    rt3_destroy(r);
    scene_free(&sc);

    /* --- 13. 自由空间网格: 稀疏射线数下仍无覆盖空洞 --- */
    scene_init(&sc, 200.0f);
    c = base_cfg();
    c.tx = v3(100.0f, 100.0f, 1.5f);
    c.nrays = 2000;
    r = rt3_create(&sc, &c);
    rt3_rx_grid(r, 40, 1.5f);
    rt3_run(r, NULL);
    rx = rt3_rx(r);
    maxerr = 0; nhit = 0;
    for (int i = 0; i < rx->n; i++) {
        if (is_nan(rx->pl[i])) continue;
        nhit++;
        double e = fabs(rx->pl[i] - rt3_fspl(r, rx->dist[i]));
        if (e > maxerr) maxerr = e;
    }
    snprintf(buf, sizeof buf, "2000 射线 x %d 点, 命中 %d, 最大误差 %.4f dB",
             rx->n, nhit, maxerr);
    chk("自由空间网格无空洞", nhit == rx->n && maxerr < 0.05, buf);
    rt3_destroy(r);
    scene_free(&sc);

    /* --- 14. 接口边界: 采样数/网格分辨率钳制, 空场景 --- */
    scene_init(&sc, 200.0f);
    c = base_cfg();
    r = rt3_create(&sc, &c);
    rt3_rx_route(r, v3(30, 100, 1.5f), v3(190, 100, 1.5f), 0);
    int ok1 = rt3_rx(r)->n == 2;
    rt3_rx_grid(r, 1, 1.5f);
    int ok2 = rt3_rx(r)->n == 64;
    rt3_rx_grid(r, 1000, 1.5f);
    int ok3 = rt3_rx(r)->n == 220 * 220;
    rt3_rx_route(r, v3(30, 100, 1.5f), v3(190, 100, 1.5f), 20);
    rt3_run(r, NULL);
    int ok4 = rt3_stats(r)->nvalid == 20;
    snprintf(buf, sizeof buf, "route(0)->2, grid(1)->64, grid(1000)->48400, 重设接收点后可运行");
    chk("接口边界与接收点重设", ok1 && ok2 && ok3 && ok4, buf);
    rt3_destroy(r);
    scene_free(&sc);

    printf("\n%s (%d 项失败)\n", fails ? "存在失败" : "全部通过", fails);
    return fails ? 1 : 0;
}