/* 信道探针与多径分析自检。
   依赖 tests/stub_scene.c 提供的自足桩场景 (暴力求交, 无 BVH)。

   构建:
   gcc -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -Isrc3 -DUNICODE -D_UNICODE \
       tests/test_channel.c tests/stub_scene.c src3/rt3.c src3/channel.c \
       -o test_channel.exe -lgdi32 -luser32 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <complex.h>
#include "rt3.h"
#include "channel.h"

static int fails = 0;
static void chk(const char *name, int ok, const char *detail) {
    printf("[%s] %-34s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) fails++;
}

static int is_nan(float x) { return !(x == x); }

static Rt3Cfg base_cfg(void) {
    Rt3Cfg c;
    memset(&c, 0, sizeof c);
    c.tx        = v3(20.0f, 100.0f, 1.5f);
    c.freq_ghz  = 2.4f;
    c.tx_dbm    = 30.0f;
    c.tx_gain   = 0.0f;
    c.rx_gain   = 0.0f;
    c.nrays     = 40000;
    c.max_ref   = 3;
    c.max_trans = 2;
    c.pol       = 0;
    c.coherent  = 0;
    c.capture   = 1.0f;
    c.thresh_db = -70.0f;
    c.rx_h      = 1.5f;
    return c;
}

/* ---- 手工向桩场景追加三角形 ---- */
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

/* x = 常数处的世界尺度介质板 (与 test_rt3 同构) */
static void wall_x(Scene *s, float x, int mat) {
    float sz = s->size;
    push_tri(s, v3(x, 0, 0), v3(x, sz, 0), v3(x, sz, sz), mat);
    push_tri(s, v3(x, 0, 0), v3(x, sz, sz), v3(x, 0, sz), mat);
}

static V3 find_free(const Scene *s, float h) {
    V3 best = v3(s->size * 0.5f, s->size * 0.5f, h);
    float bd = 1e30f;
    for (int j = 0; j < 80; j++)
        for (int i = 0; i < 80; i++) {
            V3 p = v3(((float)i + 0.5f) * s->size / 80.0f,
                      ((float)j + 0.5f) * s->size / 80.0f, h);
            if (scene_inside(s, p)) continue;
            float dx = p.x - s->size * 0.5f, dy = p.y - s->size * 0.5f;
            float d = dx * dx + dy * dy;
            if (d < bd) { bd = d; best = p; }
        }
    return best;
}

/* ---- 手工 PathList (解析核对用) ---- */
static PathList mk_list(int n) {
    PathList pl;
    memset(&pl, 0, sizeof pl);
    pl.p = (PathRec *)calloc((size_t)n, sizeof(PathRec));
    pl.n = pl.cap = n;
    return pl;
}

/* p: 线性功率(相对 1W); tau: 绝对时延 ns; az: 方位角(度) */
static void set_path(PathList *pl, int i, double p, double tau, double az) {
    PathRec *q = &pl->p[i];
    q->amp_db  = (float)(10.0 * log10(p));
    q->tau_ns  = (float)tau;
    q->len_m   = (float)(tau * 1e-9 * C0);
    q->aoa_az  = (float)(az * PI3 / 180.0);
    q->aoa_el  = 0.0f;
    q->phase_rad = 0.0f;
}

/* 按 rt3_probe 的口径补上链路预算 */
static void seal_list(PathList *pl, double tx_dbm) {
    double s = 0.0;
    for (int i = 0; i < pl->n; i++) s += pow(10.0, (double)pl->p[i].amp_db / 10.0);
    pl->total_dbm = (float)(tx_dbm + 10.0 * log10(s));
}

static double lin(float dbm) { return pow(10.0, (double)dbm / 10.0); }

/* 找 nref/ntrans 匹配的径 */
static const PathRec *find_path(const PathList *pl, int nref, int ntrans) {
    for (int i = 0; i < pl->n; i++)
        if (pl->p[i].nref == nref && pl->p[i].ntrans == ntrans) return &pl->p[i];
    return NULL;
}

int main(void) {
    char buf[320];
    Scene sc;
    PathList pl;
    ChanStats cs;

    /* ================= 1. 自由空间: 只得 1 径 ================= */
    scene_init(&sc, 200.0f);
    Rt3Cfg c = base_cfg();
    V3 rxp = v3(120.0f, 100.0f, 1.5f);
    Rt3 *r = rt3_create(&sc, &c);
    float fspl = rt3_fspl(r, 100.0f);
    rt3_destroy(r);

    memset(&pl, 0, sizeof pl);
    rt3_probe(&sc, &c, rxp, &pl);
    double tau_exp = 100.0 / C0 * 1e9;
    int ok1 = pl.n == 1 && pl.p &&
              fabs((double)pl.p[0].tau_ns - tau_exp) < 0.1 &&
              fabs((double)pl.p[0].amp_db + fspl) < 0.01 &&
              pl.p[0].nref == 0 && pl.p[0].ntrans == 0;
    snprintf(buf, sizeof buf, "n=%d, tau=%.4f ns (理论 %.4f), PL=%.4f dB (Friis %.4f)",
             pl.n, pl.n ? (double)pl.p[0].tau_ns : 0.0, tau_exp,
             pl.n ? -(double)pl.p[0].amp_db : 0.0, (double)fspl);
    chk("自由空间单径 = Friis", ok1, buf);

    /* ================= 2. 单径统计量 ================= */
    chan_stats(&pl, &cs);
    snprintf(buf, sizeof buf, "RMS=%.4f ns, 平均附加=%.4f, K=%.1f dB, Bc=%g MHz, 角扩展=%.3f°",
             (double)cs.rms_delay_ns, (double)cs.mean_excess_ns, (double)cs.k_factor_db,
             (double)cs.coh_bw_mhz, (double)cs.ang_spread_deg);
    chk("单径 RMS=0 / K 极大 / Bc=inf",
        cs.npath == 1 && cs.rms_delay_ns == 0.0f && cs.mean_excess_ns == 0.0f &&
        cs.max_excess_ns == 0.0f && cs.k_factor_db > 90.0f &&
        isinf(cs.coh_bw_mhz) && cs.ang_spread_deg < 1e-3f, buf);

    /* ================= 3. probe 总功率 == rt3_run 单点 prx ================= */
    r = rt3_create(&sc, &c);
    rt3_rx_route(r, rxp, rxp, 2);
    rt3_run(r, NULL);
    float prx_engine = rt3_rx(r)->prx[0];
    rt3_destroy(r);
    snprintf(buf, sizeof buf, "probe %.4f dBm vs rt3_run %.4f dBm (偏差 %.5f dB)",
             (double)pl.total_dbm, (double)prx_engine,
             fabs((double)pl.total_dbm - (double)prx_engine));
    chk("probe 与 rt3_run 功率一致",
        fabs((double)pl.total_dbm - (double)prx_engine) < 0.01, buf);
    double tot_lin = 0.0;
    for (int i = 0; i < pl.n; i++) tot_lin += lin(pl.p[i].amp_db);
    snprintf(buf, sizeof buf, "Σ10^(amp/10)=%.6e, total=%.4f dBm, 30+10log10(Σ)=%.4f",
             tot_lin, (double)pl.total_dbm, 30.0 + 10.0 * log10(tot_lin));
    chk("total_dbm = Pt+Gt+Gr+10log10(Σ)",
        fabs((double)pl.total_dbm - (30.0 + 10.0 * log10(tot_lin))) < 0.001, buf);
    pathlist_free(&pl);
    scene_free(&sc);

    /* ================= 4~7. 两径干涉: 金属反射面 =================
       Tx(50,100,10), Rx(150,100,10), 反射面 y=60 (单三角形, 避免对角线分裂)。
       镜像 Tx'=(50,20,10) => L_refl = sqrt(100^2+80^2) = 128.0625 m。 */
    scene_init(&sc, 200.0f);
    push_tri(&sc, v3(0, 60, 0), v3(400, 60, 0), v3(0, 60, 400), M_METAL);
    c = base_cfg();
    c.tx = v3(50.0f, 100.0f, 10.0f);
    c.nrays = 60000;
    c.max_ref = 1; c.max_trans = 0;
    V3 rx2 = v3(150.0f, 100.0f, 10.0f);
    rt3_probe(&sc, &c, rx2, &pl);

    const PathRec *pd = find_path(&pl, 0, 0);
    const PathRec *pr = find_path(&pl, 1, 0);
    double Ld = 100.0, Lr = sqrt(100.0 * 100.0 + 80.0 * 80.0);
    snprintf(buf, sizeof buf, "n=%d (直射 %s / 反射 %s), 三角形 %d",
             pl.n, pd ? "有" : "无", pr ? "有" : "无", sc.ntri);
    chk("两径: 直射 + 一次反射", pl.n == 2 && pd && pr, buf);

    double dtau_exp = (Lr - Ld) / C0 * 1e9;
    double dtau = (pd && pr) ? (double)pr->tau_ns - (double)pd->tau_ns : 0.0;
    snprintf(buf, sizeof buf, "Δtau=%.4f ns (解析 %.4f), L=%.4f/%.4f m (理论 %.4f/%.4f)",
             dtau, dtau_exp, pd ? (double)pd->len_m : 0.0, pr ? (double)pr->len_m : 0.0, Ld, Lr);
    chk("两径时延差 = 路径差/c",
        pd && pr && fabs(dtau - dtau_exp) < 0.08 &&
        fabs((double)pd->len_m - Ld) < 0.03 && fabs((double)pr->len_m - Lr) < 0.03, buf);

    /* 反射径幅度解析核对: Fresnel TE (double complex 独立实现)。
       反射改变了射线格点朝向, 接收管内只有约 3 条射线, 权重和存在离散涨落
       (W0 标定只能消除直射格点的涨落)。加大 capture 让管内射线数增多即可
       平均掉涨落 —— 故此处用 capture=3 做幅度核对, 几何核对仍用 capture=1。 */
    double lam = C0 / 2.4e9;
    double omega = 2.0 * PI3 * 2.4e9;
    double complex ec = 1.0 - I * (1.0e7 / (omega * EP0));   /* 金属 */
    double cos_i = 80.0 / Lr;                               /* 面法线 ±y */
    double sin2 = 1.0 - cos_i * cos_i;
    double complex q = csqrt(ec - sin2);
    double complex gam = (cos_i - q) / (cos_i + q);
    double g2 = cabs(gam) * cabs(gam);
    double sf_k = (lam / (4.0 * PI3)) * (lam / (4.0 * PI3));
    double refl_exp = 10.0 * log10(g2 * sf_k / (Lr * Lr));

    Rt3Cfg cw = c;
    cw.nrays = 120000; cw.capture = 3.0f;
    PathList pw;
    memset(&pw, 0, sizeof pw);
    rt3_probe(&sc, &cw, rx2, &pw);
    const PathRec *pw_r = find_path(&pw, 1, 0);
    snprintf(buf, sizeof buf, "反射径 %.4f dB (解析 %.4f, |Γ|²=%.5f), 直射 %.4f dB",
             pw_r ? (double)pw_r->amp_db : 0.0, refl_exp, g2,
             pd ? (double)pd->amp_db : 0.0);
    chk("反射径幅度 = Fresnel×球面扩展",
        pw.n == 2 && pw_r && fabs((double)pw_r->amp_db - refl_exp) < 0.15, buf);
    pathlist_free(&pw);

    /* 两径场景下 probe 与 rt3_run 的单点接收功率必须一致 */
    r = rt3_create(&sc, &c);
    rt3_rx_route(r, rx2, rx2, 2);
    rt3_run(r, NULL);
    float prx2 = rt3_rx(r)->prx[0];
    rt3_destroy(r);
    snprintf(buf, sizeof buf, "probe %.5f dBm vs rt3_run %.5f dBm (偏差 %.6f dB)",
             (double)pl.total_dbm, (double)prx2,
             fabs((double)pl.total_dbm - (double)prx2));
    chk("两径场景 probe = rt3_run",
        fabs((double)pl.total_dbm - (double)prx2) < 0.005, buf);

    /* 到达角: 直射 +x (0°), 反射末段方向 (50,40,0) => 38.66° */
    double az_exp = atan2(40.0, 50.0) * 180.0 / PI3;
    double azd = pd ? (double)pd->aoa_az * 180.0 / PI3 : 999.0;
    double azr = pr ? (double)pr->aoa_az * 180.0 / PI3 : 999.0;
    snprintf(buf, sizeof buf, "AoA 直射 %.3f° / 反射 %.3f° (理论 %.3f°), el=%.3f°/%.3f°",
             azd, azr, az_exp, pd ? (double)pd->aoa_el * 180.0 / PI3 : 999.0,
             pr ? (double)pr->aoa_el * 180.0 / PI3 : 999.0);
    chk("到达角 = 末段方向",
        pd && pr && fabs(azd) < 0.5 && fabs(azr - az_exp) < 0.5 &&
        fabs((double)pd->aoa_el) < 0.01 && fabs((double)pr->aoa_el) < 0.01, buf);

    /* 相位归一化到 [-pi,pi] */
    int ph_ok = 1;
    for (int i = 0; i < pl.n; i++)
        if (!(fabs((double)pl.p[i].phase_rad) <= PI3 + 1e-4)) ph_ok = 0;
    snprintf(buf, sizeof buf, "相位 %.4f / %.4f rad, 均在 [-pi,pi]",
             pd ? (double)pd->phase_rad : 0.0, pr ? (double)pr->phase_rad : 0.0);
    chk("相位归一 [-pi,pi]", ph_ok, buf);

    /* ================= 8. CIR 分箱功率守恒 (真实两径) ================= */
    float tau_b[128], pdb_b[128];
    int nb = chan_cir_bins(&pl, 10.0f, tau_b, pdb_b, 128);
    double sbin = 0.0;
    int nempty = 0;
    for (int j = 0; j < nb; j++) {
        if (is_nan(pdb_b[j])) { nempty++; continue; }
        sbin += lin(pdb_b[j]);
    }
    double stot = lin(pl.total_dbm);
    snprintf(buf, sizeof buf, "%d 箱 (空箱 %d), Σ=%.6e vs 总 %.6e, 相对误差 %.2e",
             nb, nempty, sbin, stot, fabs(sbin - stot) / stot);
    chk("CIR 分箱线性功率守恒",
        nb > 0 && nempty > 0 && fabs(sbin - stot) / stot < 1e-5, buf);
    pathlist_free(&pl);
    scene_free(&sc);

    /* ================= 9. 透射径计数 ================= */
    scene_init(&sc, 200.0f);
    wall_x(&sc, 100.0f, M_CONCRETE);
    c = base_cfg();
    c.tx = v3(50.0f, 100.0f, 1.5f);
    c.nrays = 20000;
    c.max_ref = 0; c.max_trans = 1;
    rt3_probe(&sc, &c, v3(150.0f, 100.0f, 1.5f), &pl);
    const PathRec *pt = find_path(&pl, 0, 1);
    r = rt3_create(&sc, &c);
    float fspl100 = rt3_fspl(r, 100.0f);
    rt3_destroy(r);
    double exc = pt ? -(double)pt->amp_db - (double)fspl100 : 0.0;
    snprintf(buf, sizeof buf, "n=%d, ntrans=1 径 %s, 穿透附加损耗 %.3f dB (参考 13.39)",
             pl.n, pt ? "有" : "无", exc);
    chk("透射径 ntrans 计数与损耗",
        pl.n == 1 && pt && pt->nref == 0 && fabs(exc - 13.39) < 0.5, buf);
    pathlist_free(&pl);
    scene_free(&sc);

    /* ================= 10. 密集场景: probe 与 rt3_run 单点一致 ================= */
    scene_init(&sc, 200.0f);
    scene_generate(&sc, SC_CITY, 7u, 0.8f);
    c = base_cfg();
    c.tx = find_free(&sc, 1.5f);
    c.nrays = 4000;
    V3 rx3 = v3(150.0f, 150.0f, 1.5f);
    rt3_probe(&sc, &c, rx3, &pl);
    r = rt3_create(&sc, &c);
    rt3_rx_route(r, rx3, rx3, 2);
    rt3_run(r, NULL);
    float prx3 = rt3_rx(r)->prx[0];
    rt3_destroy(r);
    chan_stats(&pl, &cs);
    snprintf(buf, sizeof buf, "%d 径, probe %.4f dBm vs rt3_run %.4f dBm, RMS %.2f ns, K %.2f dB",
             pl.n, (double)pl.total_dbm, (double)prx3,
             (double)cs.rms_delay_ns, (double)cs.k_factor_db);
    chk("密集场景 probe = rt3_run",
        pl.n > 1 && !is_nan(prx3) && fabs((double)pl.total_dbm - (double)prx3) < 0.02, buf);
    snprintf(buf, sizeof buf, "npath=%d, 最强 %.2f dBm <= 总 %.2f dBm, 最大附加 %.2f ns",
             cs.npath, (double)cs.strongest_dbm, (double)cs.total_dbm,
             (double)cs.max_excess_ns);
    chk("密集场景统计量自洽",
        cs.npath == pl.n && cs.strongest_dbm <= cs.total_dbm + 1e-3f &&
        cs.rms_delay_ns >= 0.0f && cs.max_excess_ns >= cs.mean_excess_ns, buf);
    pathlist_free(&pl);
    scene_free(&sc);

    /* ================= 11. RMS 时延扩展: 3 径手算 =================
       p = [1, 0.5, 0.25], 附加时延 e = [0, 100, 300] ns
       Σp=1.75, 平均 = 125/1.75 = 71.428571
       Σp e²/Σp = 27500/1.75 = 15714.285714
       var = 10612.244898 => RMS = 103.015751 ns
       K = 10log10(1/0.75) = 1.249387 dB, Bc = 1/(5σ) = 1.941450 MHz */
    PathList m3 = mk_list(3);
    set_path(&m3, 0, 1.00, 500.0, 0.0);
    set_path(&m3, 1, 0.50, 600.0, 0.0);
    set_path(&m3, 2, 0.25, 800.0, 0.0);
    seal_list(&m3, 30.0);
    chan_stats(&m3, &cs);
    double rms_exp = sqrt(27500.0 / 1.75 - (125.0 / 1.75) * (125.0 / 1.75));
    snprintf(buf, sizeof buf, "平均 %.5f (71.42857), RMS %.5f (%.5f), 最大 %.1f",
             (double)cs.mean_excess_ns, (double)cs.rms_delay_ns, rms_exp,
             (double)cs.max_excess_ns);
    chk("RMS 时延扩展 3 径手算",
        fabs((double)cs.mean_excess_ns - 125.0 / 1.75) < 0.002 &&
        fabs((double)cs.rms_delay_ns - rms_exp) < 0.002 &&
        fabs((double)cs.max_excess_ns - 300.0) < 0.001, buf);

    snprintf(buf, sizeof buf, "K=%.5f dB (1.24939), Bc=%.5f MHz (1.94145), 最强 %.3f dBm (30)",
             (double)cs.k_factor_db, (double)cs.coh_bw_mhz, (double)cs.strongest_dbm);
    chk("K 因子 / 相干带宽 / 最强径手算",
        fabs((double)cs.k_factor_db - 10.0 * log10(1.0 / 0.75)) < 0.002 &&
        fabs((double)cs.coh_bw_mhz - 1.0 / (5.0 * rms_exp * 1e-9) / 1e6) < 0.002 &&
        fabs((double)cs.strongest_dbm - 30.0) < 0.002 &&
        fabs((double)cs.total_dbm - (double)m3.total_dbm) < 0.002, buf);

    /* ================= 12. RMS 时延扩展: 2 径等功率 ================= */
    PathList m2 = mk_list(2);
    set_path(&m2, 0, 1.0, 0.0, 0.0);
    set_path(&m2, 1, 1.0, 200.0, 0.0);
    seal_list(&m2, 30.0);
    chan_stats(&m2, &cs);
    snprintf(buf, sizeof buf, "平均 %.4f (100), RMS %.4f (100), K %.4f dB (0), Bc %.4f MHz (2)",
             (double)cs.mean_excess_ns, (double)cs.rms_delay_ns,
             (double)cs.k_factor_db, (double)cs.coh_bw_mhz);
    chk("两径等功率 RMS = Δ/2",
        fabs((double)cs.mean_excess_ns - 100.0) < 0.002 &&
        fabs((double)cs.rms_delay_ns - 100.0) < 0.002 &&
        fabs((double)cs.k_factor_db) < 0.002 &&
        fabs((double)cs.coh_bw_mhz - 2.0) < 0.002, buf);
    pathlist_free(&m2);

    /* ================= 13. 角度扩展: 0° / 90° 等功率 => 45° ================= */
    PathList a2 = mk_list(2);
    set_path(&a2, 0, 1.0, 0.0, 0.0);
    set_path(&a2, 1, 1.0, 0.0, 90.0);
    seal_list(&a2, 30.0);
    chan_stats(&a2, &cs);
    snprintf(buf, sizeof buf, "角扩展 %.5f° (圆统计手算 45°), RMS 时延 %.4f ns",
             (double)cs.ang_spread_deg, (double)cs.rms_delay_ns);
    chk("角度扩展 0/90 => 45°",
        fabs((double)cs.ang_spread_deg - 45.0) < 0.01 && cs.rms_delay_ns == 0.0f, buf);
    pathlist_free(&a2);

    /* ================= 14. 角度扩展跨 0° 环绕: 350° / 10° => 10° ================= */
    PathList a3 = mk_list(2);
    set_path(&a3, 0, 1.0, 0.0, 350.0);
    set_path(&a3, 1, 1.0, 0.0, 10.0);
    seal_list(&a3, 30.0);
    chan_stats(&a3, &cs);
    snprintf(buf, sizeof buf, "角扩展 %.5f° (手算 10°, 线性方差会给 170°)",
             (double)cs.ang_spread_deg);
    chk("角度扩展环绕 350/10 => 10°",
        fabs((double)cs.ang_spread_deg - 10.0) < 0.01, buf);
    pathlist_free(&a3);

    /* ================= 15. CIR 分箱: 手算 3 径 + 空箱 NAN ================= */
    int nb3 = chan_cir_bins(&m3, 50.0f, tau_b, pdb_b, 128);
    double s3 = 0.0;
    int nfill = 0, nempty3 = 0, center_ok = 1;
    for (int j = 0; j < nb3; j++) {
        if (fabs((double)tau_b[j] - (500.0 + (j + 0.5) * 50.0)) > 1e-3) center_ok = 0;
        if (is_nan(pdb_b[j])) { nempty3++; continue; }
        nfill++;
        s3 += lin(pdb_b[j]);
    }
    double s3exp = lin(m3.total_dbm);
    snprintf(buf, sizeof buf, "%d 箱 (非空 %d / 空 %d), Σ=%.6e vs %.6e, 箱中心 %s",
             nb3, nfill, nempty3, s3, s3exp, center_ok ? "正确" : "错误");
    chk("CIR 分箱守恒 + 空箱 NAN",
        nb3 == 7 && nfill == 3 && nempty3 == 4 && center_ok &&
        fabs(s3 - s3exp) / s3exp < 1e-6, buf);

    /* ================= 16. maxbin 截断仍守恒 (末箱吸收) ================= */
    int nb2 = chan_cir_bins(&m3, 50.0f, tau_b, pdb_b, 2);
    double s2 = 0.0;
    for (int j = 0; j < nb2; j++) if (!is_nan(pdb_b[j])) s2 += lin(pdb_b[j]);
    snprintf(buf, sizeof buf, "maxbin=2 -> %d 箱, Σ=%.6e vs %.6e", nb2, s2, s3exp);
    chk("CIR 箱数截断功率守恒",
        nb2 == 2 && fabs(s2 - s3exp) / s3exp < 1e-6, buf);

    /* ================= 17. PAS 分箱: 落箱位置 + 守恒 =================
       取箱中心角 (15/105/355), 避开边界上 float 往返舍入的歧义 */
    set_path(&m3, 0, 1.00, 500.0, 15.0);
    set_path(&m3, 1, 0.50, 600.0, 105.0);
    set_path(&m3, 2, 0.25, 800.0, 355.0);
    seal_list(&m3, 30.0);
    float ang_b[64], pas_b[64];
    int np = chan_pas_bins(&m3, ang_b, pas_b, 36);
    double sp = 0.0;
    int hit_ok = 1, pempty = 0;
    for (int j = 0; j < np; j++) {
        if (is_nan(pas_b[j])) {
            pempty++;
            if (j == 1 || j == 10 || j == 35) hit_ok = 0;
            continue;
        }
        sp += lin(pas_b[j]);
        if (!(j == 1 || j == 10 || j == 35)) hit_ok = 0;
        if (fabs((double)ang_b[j] - (j + 0.5) * 10.0) > 1e-3) hit_ok = 0;
    }
    snprintf(buf, sizeof buf, "%d 箱 (空 %d), 落箱 1/10/35 %s, Σ=%.6e vs %.6e",
             np, pempty, hit_ok ? "正确" : "错误", sp, s3exp);
    chk("PAS 分箱落箱与守恒",
        np == 36 && pempty == 33 && hit_ok && fabs(sp - s3exp) / s3exp < 1e-6, buf);
    pathlist_free(&m3);

    /* ================= 18. 空输入 / NULL 不崩溃 ================= */
    PathList empty;
    memset(&empty, 0, sizeof empty);
    chan_stats(NULL, &cs);
    int e1 = cs.npath == 0 && is_nan(cs.total_dbm) && cs.rms_delay_ns == 0.0f;
    chan_stats(&empty, &cs);
    int e2 = cs.npath == 0 && is_nan(cs.total_dbm);
    chan_stats(NULL, NULL);
    int e3 = chan_cir_bins(NULL, 0.0f, tau_b, pdb_b, 128) == 0;
    int e4 = chan_cir_bins(&empty, 0.0f, tau_b, pdb_b, 128) == 0;
    int e5 = chan_cir_bins(&empty, 0.0f, NULL, NULL, 0) == 0;
    int e6 = chan_pas_bins(NULL, ang_b, pas_b, 36) == 0;
    int e7 = chan_pas_bins(&empty, ang_b, pas_b, 36) == 0;
    int e8 = chan_pas_bins(&empty, NULL, NULL, -1) == 0;
    pathlist_free(NULL);
    pathlist_free(&empty);
    int e9 = empty.p == NULL && empty.n == 0 && empty.cap == 0;
    rt3_probe(NULL, NULL, v3(0, 0, 0), &empty);
    int e10 = empty.p == NULL && empty.n == 0;
    rt3_probe(&sc, &c, v3(0, 0, 0), NULL);
    snprintf(buf, sizeof buf, "chan_stats/cir/pas 的 NULL 与空表全部安全返回, free 清零");
    chk("空输入 / NULL 不崩溃",
        e1 && e2 && e3 && e4 && e5 && e6 && e7 && e8 && e9 && e10, buf);

    /* ================= 19. 重复 probe 同一 out: 结果一致且无残留 ================= */
    scene_init(&sc, 200.0f);
    c = base_cfg();
    c.nrays = 8000;
    V3 rx4 = v3(120.0f, 100.0f, 1.5f);
    PathList rep;
    memset(&rep, 0, sizeof rep);
    rt3_probe(&sc, &c, rx4, &rep);
    int n_a = rep.n; float t_a = rep.total_dbm, a_a = rep.p ? rep.p[0].amp_db : 0.0f;
    rt3_probe(&sc, &c, rx4, &rep);
    int same = (rep.n == n_a && rep.total_dbm == t_a && rep.p && rep.p[0].amp_db == a_a);
    snprintf(buf, sizeof buf, "两次 probe: n=%d/%d, total=%.5f/%.5f dBm",
             n_a, rep.n, (double)t_a, (double)rep.total_dbm);
    chk("重复 probe 可复现且无泄漏", same && rep.n == 1, buf);
    pathlist_free(&rep);
    snprintf(buf, sizeof buf, "free 后 p=%p n=%d cap=%d", (void *)rep.p, rep.n, rep.cap);
    chk("pathlist_free 释放并清零",
        rep.p == NULL && rep.n == 0 && rep.cap == 0, buf);
    scene_free(&sc);

    printf("\n%s (%d 项失败)\n", fails ? "存在失败" : "全部通过", fails);
    return fails ? 1 : 0;
}