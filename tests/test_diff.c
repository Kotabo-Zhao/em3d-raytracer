/* 单刃绕射 (ITU-R P.526) 自检。依赖真实 src3/scene.c (BVH + 暴力回退)。

   构建:
   gcc -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -Isrc3 -DUNICODE -D_UNICODE \
       tests/test_diff.c src3/scene.c src3/rt3.c src3/channel.c \
       -o test_diff.exe -lgdi32 -luser32 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "rt3.h"
#include "scene.h"
#include "channel.h"

void rt3_set_threads(int n);

static int fails = 0;
static void chk(const char *name, int ok, const char *detail) {
    printf("[%s] %-34s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) fails++;
}
static int is_nan(float x) { return !(x == x); }

static Rt3Cfg base_cfg(void) {
    Rt3Cfg c;
    memset(&c, 0, sizeof c);
    c.tx        = v3(50.0f, 100.0f, 10.0f);
    c.freq_ghz  = 2.4f;
    c.tx_dbm    = 30.0f;
    c.nrays     = 4000;
    c.max_ref   = 3;
    c.max_trans = 2;
    c.pol       = 0;
    c.coherent  = 0;
    c.capture   = 1.0f;
    c.thresh_db = -70.0f;
    c.rx_h      = 1.5f;
    c.diffraction = 0;
    return c;
}

/* ---- 手工搭建场景 (填 tri[]/bld[], bvh_root=-1 => scene_hit 暴力回退) ---- */
static void push_tri(Scene *s, V3 a, V3 b, V3 c, int mat, int bld) {
    if (s->ntri + 1 > s->tcap) {
        int nc = s->tcap ? s->tcap * 2 : 64;
        while (nc < s->ntri + 1) nc *= 2;
        s->tri = (Tri *)realloc(s->tri, (size_t)nc * sizeof(Tri));
        s->tcap = nc;
    }
    Tri *t = &s->tri[s->ntri++];
    t->p[0]=a.x; t->p[1]=a.y; t->p[2]=a.z;
    t->p[3]=b.x; t->p[4]=b.y; t->p[5]=b.z;
    t->p[6]=c.x; t->p[7]=c.y; t->p[8]=c.z;
    V3 n = nm(cr(sb(b,a), sb(c,a)));
    t->n[0]=n.x; t->n[1]=n.y; t->n[2]=n.z;
    t->mat=mat; t->bld=bld;
}
static int push_bld(Scene *s, float x0, float y0, float x1, float y1, float h, int mat) {
    if (s->nbld + 1 > s->bcap) {
        int nc = s->bcap ? s->bcap * 2 : 16;
        while (nc < s->nbld + 1) nc *= 2;
        s->bld = (Bld3 *)realloc(s->bld, (size_t)nc * sizeof(Bld3));
        s->bcap = nc;
    }
    int id = s->nbld++;
    Bld3 *b = &s->bld[id];
    b->x0=x0; b->y0=y0; b->x1=x1; b->y1=y1; b->h=h; b->mat=mat; b->kind=0;
    if (h > s->max_h) s->max_h = h;
    return id;
}
/* 实心盒: 4 侧面 + 顶面 */
static void add_box(Scene *s, float x0, float y0, float x1, float y1, float h, int mat) {
    int id = push_bld(s, x0, y0, x1, y1, h, mat);
    push_tri(s, v3(x0,y0,0), v3(x1,y0,0), v3(x1,y0,h), mat, id);
    push_tri(s, v3(x0,y0,0), v3(x1,y0,h), v3(x0,y0,h), mat, id);
    push_tri(s, v3(x1,y0,0), v3(x1,y1,0), v3(x1,y1,h), mat, id);
    push_tri(s, v3(x1,y0,0), v3(x1,y1,h), v3(x1,y0,h), mat, id);
    push_tri(s, v3(x1,y1,0), v3(x0,y1,0), v3(x0,y1,h), mat, id);
    push_tri(s, v3(x1,y1,0), v3(x0,y1,h), v3(x1,y1,h), mat, id);
    push_tri(s, v3(x0,y1,0), v3(x0,y0,0), v3(x0,y0,h), mat, id);
    push_tri(s, v3(x0,y1,0), v3(x0,y0,h), v3(x0,y1,h), mat, id);
    push_tri(s, v3(x0,y0,h), v3(x1,y0,h), v3(x1,y1,h), mat, id);
    push_tri(s, v3(x0,y0,h), v3(x1,y1,h), v3(x0,y1,h), mat, id);
}
/* 零厚度屏: 注册薄 footprint (供绕射边提取), 但只放 x 处单 quad 作遮挡 */
static void add_screen(Scene *s, float x, float y0, float y1, float h, int mat) {
    int id = push_bld(s, x, y0, x + 0.3f, y1, h, mat);
    push_tri(s, v3(x,y0,0), v3(x,y1,0), v3(x,y1,h), mat, id);
    push_tri(s, v3(x,y0,0), v3(x,y1,h), v3(x,y0,h), mat, id);
}

/* ---- 独立解析模型 (double, 与实现逐式核对) ---- */
static double clearance_h(V3 tx, V3 rx, V3 E) {
    V3 l = sb(rx, tx);
    double L2 = dt(l, l);
    double proj = dt(sb(E, tx), l) / L2;
    V3 P = ad(tx, ml(l, (float)proj));
    return (double)E.z - P.z;
}
static double model_amp_db(double d1, double d2, double h, double lambda) {
    double L = d1 + d2;
    double v = h * sqrt(2.0 * L / (lambda * d1 * d2));
    double J = 0.0;
    if (v > -0.78) { double vv = v - 0.1; J = 6.9 + 20.0 * log10(sqrt(vv*vv + 1.0) + vv); }
    double fspl = 20.0 * log10(4.0 * PI3 * L / lambda);
    return -(fspl + J);
}
static double model_v(double d1, double d2, double h, double lambda) {
    return h * sqrt(2.0 * (d1 + d2) / (lambda * d1 * d2));
}
static double fspl_db(double d, double lambda) { return 20.0 * log10(4.0 * PI3 * d / lambda); }

/* 找最强绕射径 */
static const PathRec *strongest_diff(const PathList *pl) {
    const PathRec *best = NULL;
    for (int i = 0; i < pl->n; i++)
        if (pl->p[i].ndiff == 1 && (!best || pl->p[i].amp_db > best->amp_db))
            best = &pl->p[i];
    return best;
}
static int count_diff(const PathList *pl) {
    int n = 0;
    for (int i = 0; i < pl->n; i++) if (pl->p[i].ndiff == 1) n++;
    return n;
}

static double now_ms(void) {
    LARGE_INTEGER t, f;
    QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&t);
    return (double)t.QuadPart * 1000.0 / (double)f.QuadPart;
}

int main(void) {
    char buf[400];
    Scene sc;
    PathList pl;
    double lambda = C0 / 2.4e9;

    /* ================= 1. 单刃绕射解析核对 =================
       零厚度屏 x=100, 顶高 30。Tx(50,100,10), Rx(150,100,1.5)。
       费马点 E=(100,100,30) (对称), 手算 v/J/FSPL 与实现核对。 */
    scene_init(&sc, 200.0f);
    add_screen(&sc, 100.0f, 0.0f, 200.0f, 30.0f, M_METAL);
    Rt3Cfg c = base_cfg();
    c.max_ref = 0; c.max_trans = 0; c.nrays = 2000; c.diffraction = 1;
    V3 tx = c.tx, rx = v3(150, 100, 1.5f), E = v3(100, 100, 30);
    double d1 = ln(sb(E, tx)), d2 = ln(sb(rx, E));
    double h = clearance_h(tx, rx, E);
    double v = model_v(d1, d2, h, lambda);
    double amp_exp = model_amp_db(d1, d2, h, lambda);
    memset(&pl, 0, sizeof pl);
    rt3_probe(&sc, &c, rx, &pl);
    const PathRec *pd = strongest_diff(&pl);
    double err = pd ? fabs((double)pd->amp_db - amp_exp) : 999.0;
    snprintf(buf, sizeof buf,
             "v=%.4f J=%.3f dB, 实现 %.4f dB vs 解析 %.4f dB (误差 %.5f), n=%d",
             v, amp_exp + fspl_db(d1+d2, lambda), pd ? (double)pd->amp_db : 0.0,
             amp_exp, err, pl.n);
    chk("单刃绕射 = 解析 P.526", pd && err < 0.05, buf);

    /* 径字段: len/tau/ndiff/nref/ntrans/aoa/phase */
    int fields_ok = 0;
    if (pd) {
        double L = d1 + d2;
        V3 aoa = nm(sb(rx, E));
        double az_exp = atan2(aoa.y, aoa.x), el_exp = asin(aoa.z);
        fields_ok = pd->ndiff == 1 && pd->nref == 0 && pd->ntrans == 0 &&
                    fabs((double)pd->len_m - L) < 0.02 &&
                    fabs((double)pd->tau_ns - L / C0 * 1e9) < 0.05 &&
                    fabs((double)pd->aoa_az - az_exp) < 1e-3 &&
                    fabs((double)pd->aoa_el - el_exp) < 1e-3 &&
                    fabs((double)pd->phase_rad) <= PI3 + 1e-4;
    }
    snprintf(buf, sizeof buf, "len=%.3f m tau=%.3f ns ndiff=%d nref=%d ntrans=%d aoa=(%.3f,%.3f)",
             pd ? (double)pd->len_m : 0.0, pd ? (double)pd->tau_ns : 0.0,
             pd ? pd->ndiff : -1, pd ? pd->nref : -1, pd ? pd->ntrans : -1,
             pd ? (double)pd->aoa_az : 0.0, pd ? (double)pd->aoa_el : 0.0);
    chk("绕射径字段正确", fields_ok, buf);
    pathlist_free(&pl);
    scene_free(&sc);

    /* ================= 2. v <= -0.78 时 J = 0 =================
       高屏 A(x=100,y[80,105],h30) 遮挡 LOS; 偏移矮楼 B(x[100,140],y[110,150],h5)
       的屋顶边 E≈(100,110,5) 在 LOS 下方 => v<<-0.78 => 无附加损耗。 */
    scene_init(&sc, 200.0f);
    add_box(&sc, 100.0f, 80.0f, 100.3f, 105.0f, 30.0f, M_METAL);   /* A: 遮挡 */
    add_box(&sc, 100.0f, 110.0f, 140.0f, 150.0f, 5.0f, M_CONCRETE); /* B: 矮楼 */
    c = base_cfg();
    c.tx = v3(50, 100, 10); c.max_ref = 0; c.max_trans = 0;
    c.nrays = 2000; c.diffraction = 1;
    rx = v3(150, 100, 10);
    E = v3(100, 110, 5);
    d1 = ln(sb(E, c.tx)); d2 = ln(sb(rx, E));
    h = clearance_h(c.tx, rx, E);
    v = model_v(d1, d2, h, lambda);
    memset(&pl, 0, sizeof pl);
    rt3_probe(&sc, &c, rx, &pl);
    pd = strongest_diff(&pl);
    /* J=0 => amp_db == -FSPL(len_m) */
    double j0_err = pd ? fabs((double)pd->amp_db + fspl_db((double)pd->len_m, lambda)) : 999.0;
    snprintf(buf, sizeof buf, "v=%.4f (<= -0.78), 附加损耗 %.5f dB (应 0), amp=%.3f dB, n=%d",
             v, j0_err, pd ? (double)pd->amp_db : 0.0, pl.n);
    chk("v<=-0.78 => J=0", pd && v <= -0.78 && j0_err < 0.05, buf);
    pathlist_free(&pl);
    scene_free(&sc);

    /* ================= 3. 遮挡死区被填补 (真实城市) ================= */
    scene_init(&sc, 200.0f);
    scene_generate(&sc, SC_CITY, 20261130u, 0.78f);
    c = base_cfg();
    c.tx = v3(32, 100, 12); c.nrays = 40000; c.diffraction = 0;
    V3 rxp = v3(169, 11, 1.5f);
    memset(&pl, 0, sizeof pl);
    rt3_probe(&sc, &c, rxp, &pl);
    int n_off = pl.n;
    pathlist_free(&pl);

    c.diffraction = 1;
    double t0 = now_ms();
    rt3_probe(&sc, &c, rxp, &pl);
    int n_on = pl.n, nd_on = count_diff(&pl);
    float total_on = pl.total_dbm;
    /* 自由空间参考 */
    Rt3 *rr = rt3_create(&sc, &c);
    double dLOS = ln(sb(rxp, c.tx));
    double fspl_los = fspl_db(dLOS, lambda);
    rt3_destroy(rr);
    double fs_prx = (double)c.tx_dbm - fspl_los;
    snprintf(buf, sizeof buf, "关闭 %d 径 -> 开启 %d 径 (绕射 %d), 总 %.2f dBm (自由空间 %.2f, 低 %.1f dB)",
             n_off, n_on, nd_on, (double)total_on, fs_prx, fs_prx - (double)total_on);
    chk("死区填补: 0 径 -> >0 径",
        n_off == 0 && n_on > 0 && nd_on > 0 && !is_nan(total_on) &&
        (double)total_on < fs_prx - 10.0 && (double)total_on > fs_prx - 80.0, buf);

    /* probe 与 rt3_run 单点功率一致 (死区仅绕射, 绝对口径) */
    rt3_set_threads(4);
    rr = rt3_create(&sc, &c);
    rt3_rx_route(rr, rxp, rxp, 2);
    rt3_run(rr, NULL);
    float prx_run = rt3_rx(rr)->prx[0];
    rt3_destroy(rr);
    snprintf(buf, sizeof buf, "probe %.4f dBm vs rt3_run %.4f dBm (偏差 %.5f)",
             (double)total_on, (double)prx_run, fabs((double)total_on - (double)prx_run));
    chk("死区 probe = rt3_run", !is_nan(prx_run) && fabs((double)total_on - (double)prx_run) < 0.02, buf);

    /* probe 开销: 关闭 vs 开启 (nrays=4000, 各 3 次取均值以隔离绕射成本) */
    c.nrays = 4000;
    double probe_off_ms = 0, probe_on_ms2 = 0;
    for (int rep = 0; rep < 3; rep++) {
        c.diffraction = 0;
        t0 = now_ms();
        rt3_probe(&sc, &c, rxp, &pl);
        probe_off_ms += now_ms() - t0;
        pathlist_free(&pl);
        c.diffraction = 1;
        t0 = now_ms();
        rt3_probe(&sc, &c, rxp, &pl);
        probe_on_ms2 += now_ms() - t0;
        pathlist_free(&pl);
    }
    probe_off_ms /= 3.0; probe_on_ms2 /= 3.0;
    snprintf(buf, sizeof buf, "probe 关闭 %.1f ms -> 开启 %.1f ms (绕射开销 +%.1f ms)",
             probe_off_ms, probe_on_ms2, probe_on_ms2 - probe_off_ms);
    chk("probe 绕射开销可控", probe_on_ms2 - probe_off_ms < 100.0, buf);
    scene_free(&sc);

    /* ================= 4. 无遮挡 (LOS) 不产生绕射径 ================= */
    scene_init(&sc, 200.0f);
    scene_generate(&sc, SC_CITY, 20261130u, 0.78f);
    c = base_cfg();
    c.tx = v3(32, 100, 12); c.nrays = 8000; c.diffraction = 1;
    /* 选一个 LOS 畅通的接收点: 沿 Tx 正前方近处 */
    V3 rx_los = v3(40, 100, 12);
    V3 ld = nm(sb(rx_los, c.tx));
    float lt; int lti; V3 ln_;
    int blocked = scene_hit(&sc, c.tx, ld, ln(sb(rx_los, c.tx)) - 1e-3f, -1, &lt, &lti, &ln_);
    memset(&pl, 0, sizeof pl);
    rt3_probe(&sc, &c, rx_los, &pl);
    int nd_los = count_diff(&pl);
    snprintf(buf, sizeof buf, "LOS 遮挡=%d, 总径 %d, 绕射径 %d (应 0)", blocked, pl.n, nd_los);
    chk("LOS 场景无绕射径", !blocked && nd_los == 0, buf);
    pathlist_free(&pl);
    scene_free(&sc);

    /* ================= 5. 确定性: 开启绕射 T=1/4/8 逐位相同 ================= */
    scene_init(&sc, 200.0f);
    scene_generate(&sc, SC_CITY, 20261130u, 0.78f);
    c = base_cfg();
    c.tx = v3(32, 100, 12); c.nrays = 3000; c.diffraction = 1;
    const int tl[] = { 1, 4, 8 };
    float *base_pl = NULL, *base_prx = NULL; int base_n = 0, det_ok = 1;
    int nray_diff = 0;
    for (int i = 0; i < 3; i++) {
        rt3_set_threads(tl[i]);
        Rt3 *r = rt3_create(&sc, &c);
        rt3_rx_grid(r, 40, 1.5f);          /* 1600 点 <= 4096 => 绕射启用 */
        rt3_run(r, NULL);
        Rx3 *rxs = rt3_rx(r);
        if (i == 0) {
            base_n = rxs->n;
            base_pl = (float *)malloc((size_t)base_n * sizeof(float));
            base_prx = (float *)malloc((size_t)base_n * sizeof(float));
            memcpy(base_pl, rxs->pl, (size_t)base_n * sizeof(float));
            memcpy(base_prx, rxs->prx, (size_t)base_n * sizeof(float));
            for (int k = 0; k < base_n; k++) if (!is_nan(rxs->pl[k])) nray_diff++;
        } else {
            if (rxs->n != base_n ||
                memcmp(base_pl, rxs->pl, (size_t)base_n * sizeof(float)) ||
                memcmp(base_prx, rxs->prx, (size_t)base_n * sizeof(float)))
                det_ok = 0;
        }
        rt3_destroy(r);
    }
    snprintf(buf, sizeof buf, "T=1/4/8, %d 点 pl/prx 逐位比较, 有效点 %d", base_n, nray_diff);
    chk("绕射确定性 T 无关", det_ok && nray_diff > 0, buf);
    free(base_pl); free(base_prx);

    /* route 模式开销: 关闭 vs 开启 */
    rt3_set_threads(4);
    c.diffraction = 0;
    Rt3 *r = rt3_create(&sc, &c);
    rt3_rx_route(r, v3(20, 20, 1.5f), v3(180, 180, 1.5f), 400);
    rt3_run(r, NULL);
    float route_off = rt3_stats(r)->elapsed_ms;
    rt3_destroy(r);
    c.diffraction = 1;
    r = rt3_create(&sc, &c);
    rt3_rx_route(r, v3(20, 20, 1.5f), v3(180, 180, 1.5f), 400);
    rt3_run(r, NULL);
    float route_on = rt3_stats(r)->elapsed_ms;
    int route_valid = rt3_stats(r)->nvalid;
    rt3_destroy(r);
    snprintf(buf, sizeof buf, "route 400 点: 关闭 %.0f ms -> 开启 %.0f ms (+%.0f ms), 有效 %d",
             route_off, route_on, route_on - route_off, route_valid);
    chk("route 绕射开销可控", route_on - route_off < 2000.0f, buf);
    rt3_set_threads(0);
    scene_free(&sc);

    printf("\n%s (%d 项失败)\n", fails ? "存在失败" : "全部通过", fails);
    return fails ? 1 : 0;
}