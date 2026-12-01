/* 多发射机干扰与 SINR 分析自检。空场景用于解析核对, 金属墙用于无信号点。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "interf.h"

static int fails = 0;
static void chk(const char *name, int ok, const char *detail)
{
    printf("[%s] %-34s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) fails++;
}

static int is_nan(float x) { return !(x == x); }

/* ---- 自建接收点几何 (interf 只读 pt/n) ---- */
static void rx_set(Rx3 *rx, int n)
{
    memset(rx, 0, sizeof *rx);
    rx->pt = (V3 *)malloc((size_t)n * sizeof(V3));
    rx->n = n;
}

static void rx_fill_line(Rx3 *rx, V3 a, V3 b)
{
    for (int i = 0; i < rx->n; i++)
        rx->pt[i] = lerp3(a, b, rx->n > 1 ? (float)i / (float)(rx->n - 1) : 0.0f);
}

static void push_tri(Scene *s, V3 a, V3 b, V3 c, int mat)
{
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

static void wall_x(Scene *s, float x, int mat)
{
    float sz = s->size;
    push_tri(s, v3(x, 0, 0), v3(x, sz, 0), v3(x, sz, sz), mat);
    push_tri(s, v3(x, 0, 0), v3(x, sz, sz), v3(x, 0, sz), mat);
}

static float fspl_dbm(float pt, float gt, float d, double lambda)
{
    return pt + gt - (float)(20.0 * log10(4.0 * PI3 * (double)d / lambda));
}

int main(void)
{
    char buf[256];
    Scene sc;
    InterfCfg cfg;
    InterfResult out;
    TxSite sites[4];
    Rx3 rx;

    /* --- 1. 噪声底公式手算 --- */
    memset(&cfg, 0, sizeof cfg);
    cfg.bw_mhz = 20.0f;
    cfg.noise_fig_db = 7.0f;
    cfg.sinr_thresh_db = 0.0f;
    float nz = interf_noise_dbm(&cfg);
    double nz_ref = -174.0 + 10.0 * log10(20.0e6) + 7.0;
    snprintf(buf, sizeof buf, "bw=20MHz NF=7dB: %.4f dBm (手算 %.4f)",
             nz, nz_ref);
    chk("噪声底公式", fabs((double)nz - nz_ref) < 0.01, buf);
    InterfCfg bad = cfg;
    bad.bw_mhz = 0.0f;
    int nan_ok = is_nan(interf_noise_dbm(&bad));
    bad.bw_mhz = -5.0f;
    nan_ok = nan_ok && is_nan(interf_noise_dbm(&bad));
    bad.bw_mhz = NAN;
    nan_ok = nan_ok && is_nan(interf_noise_dbm(&bad)) && is_nan(interf_noise_dbm(NULL));
    snprintf(buf, sizeof buf, "bw=0/-5/NAN/NULL 均返回 NAN");
    chk("噪声底非法带宽", nan_ok, buf);

    /* --- 2. 单 site 自由空间: SINR == SNR, 且与解析 Prx 一致 --- */
    scene_init(&sc, 200.0f);
    memset(sites, 0, sizeof sites);
    sites[0].pos = v3(100.0f, 100.0f, 10.0f);
    sites[0].freq_ghz = 2.4f;
    sites[0].tx_dbm = 30.0f;
    sites[0].tx_gain = 0.0f;
    sites[0].id = 7;
    rx_set(&rx, 12);
    rx_fill_line(&rx, v3(20.0f, 100.0f, 1.5f), v3(180.0f, 100.0f, 1.5f));

    memset(&out, 0, sizeof out);
    int rc = interf_compute(&sc, sites, 1, &rx, &cfg, &out);
    double lambda = C0 / (2.4e9);
    double emax_prx = 0.0, emax_snr = 0.0;
    int nok = 0, srv_ok = 1;
    for (int i = 0; i < rx.n; i++) {
        V3 p = rx.pt[i];
        double d = sqrt((p.x - sites[0].pos.x) * (p.x - sites[0].pos.x) +
                        (p.y - sites[0].pos.y) * (p.y - sites[0].pos.y) +
                        (p.z - sites[0].pos.z) * (p.z - sites[0].pos.z));
        float ref = fspl_dbm(sites[0].tx_dbm, sites[0].tx_gain, (float)d, lambda);
        if (is_nan(out.prx_best_dbm[i]) || is_nan(out.sinr_db[i])) continue;
        nok++;
        double e1 = fabs((double)out.prx_best_dbm[i] - ref);
        double e2 = fabs((double)out.sinr_db[i] - ((double)out.prx_best_dbm[i] - (double)out.noise_dbm));
        if (e1 > emax_prx) emax_prx = e1;
        if (e2 > emax_snr) emax_snr = e2;
        if (out.server[i] != 0) srv_ok = 0;
    }
    snprintf(buf, sizeof buf, "rc=%d, 命中 %d/%d, Prx 最大偏差 %.4f dB",
             rc, nok, rx.n, emax_prx);
    chk("单 site 自由空间 Prx", rc == 0 && nok == rx.n && emax_prx < 0.05, buf);
    snprintf(buf, sizeof buf, "SINR-noise 最大偏差 %.5f dB (单 site 干扰为 0)",
             emax_snr);
    chk("单 site SINR == SNR", emax_snr < 0.005 && srv_ok, buf);
    snprintf(buf, sizeof buf, "noise=%.4f dBm, sinr_mean=%.3f dB, nvalid=%d",
             out.noise_dbm, out.sinr_mean, out.nvalid);
    chk("结果字段完整", out.n == rx.n && out.nvalid == rx.n && isfinite(out.sinr_mean), buf);
    interf_free(&out);
    free(rx.pt);

    /* --- 3. 双 site 等距等功率: SINR ≈ 0 dB --- */
    sites[0].pos = v3(40.0f, 100.0f, 10.0f);
    sites[1].pos = v3(160.0f, 100.0f, 10.0f);
    sites[1].freq_ghz = 2.4f;
    sites[1].tx_dbm = 30.0f;
    sites[1].tx_gain = 0.0f;
    sites[1].id = 8;
    rx_set(&rx, 1);
    rx.pt[0] = v3(100.0f, 100.0f, 1.5f);
    memset(&out, 0, sizeof out);
    rc = interf_compute(&sc, sites, 2, &rx, &cfg, &out);
    if (rc != 0) {
        chk("双 site 等距等功率 0dB", 0, "compute failed");
        chk("等功率 server 合法", 0, "compute failed");
        free(rx.pt);
        scene_free(&sc);
        printf("\n%s (%d 项失败)\n", "存在失败", fails);
        return 1;
    }
    snprintf(buf, sizeof buf, "rc=%d, SINR=%.4f dB (期望 0)", rc, out.sinr_db[0]);
    chk("双 site 等距等功率 0dB", fabs((double)out.sinr_db[0]) < 0.2, buf);
    int srv_any = (out.server[0] == 0 || out.server[0] == 1);
    snprintf(buf, sizeof buf, "server=%d (两站等功率, 任一皆可)", out.server[0]);
    chk("等功率 server 合法", srv_any, buf);
    interf_free(&out);

    /* --- 4. 双 site 功率差 20 dB: SINR ≈ 20 dB --- */
    sites[1].tx_dbm = 10.0f;
    memset(&out, 0, sizeof out);
    rc = interf_compute(&sc, sites, 2, &rx, &cfg, &out);
    snprintf(buf, sizeof buf, "rc=%d, SINR=%.4f dB (期望 20), server=%d",
             rc, out.sinr_db[0], out.server[0]);
    chk("双 site 功率差 20dB", rc == 0 && fabs((double)out.sinr_db[0] - 20.0) < 0.3 &&
        out.server[0] == 0, buf);
    chk("prx_best = 强站功率",
        !is_nan(out.prx_best_dbm[0]) && out.prx_best_dbm[0] > -100.0f, buf);
    interf_free(&out);
    free(rx.pt);
    scene_free(&sc);

    /* --- 5. se = log2(1+SINR) 逐点 + 百分位单调 + 覆盖门限 --- */
    scene_init(&sc, 200.0f);
    scene_generate(&sc, SC_CITY, 11u, 0.8f);
    sites[0].pos = v3(40.0f, 40.0f, 12.0f);
    sites[1].pos = v3(160.0f, 160.0f, 18.0f);
    sites[1].tx_dbm = 24.0f;
    rx_set(&rx, 9);
    for (int j = 0; j < 3; j++)
        for (int i = 0; i < 3; i++)
            rx.pt[j * 3 + i] = v3(40.0f + 60.0f * (float)i, 40.0f + 60.0f * (float)j, 1.5f);

    memset(&out, 0, sizeof out);
    rc = interf_compute(&sc, sites, 2, &rx, &cfg, &out);
    double se_max = 0.0;
    int se_ok = 1, cov_manual = 0, srv_ok2 = 1;
    for (int i = 0; i < rx.n; i++) {
        if (is_nan(out.sinr_db[i])) { se_ok = se_ok && is_nan(out.se[i]); continue; }
        double ref_se = log2(1.0 + pow(10.0, (double)out.sinr_db[i] / 10.0));
        double e = fabs((double)out.se[i] - ref_se);
        if (e > se_max) se_max = e;
        if (out.sinr_db[i] >= cfg.sinr_thresh_db) cov_manual++;
        if (out.server[i] < 0 || out.server[i] > 1) srv_ok2 = 0;
    }
    snprintf(buf, sizeof buf, "rc=%d, |se-log2(1+sinr)| 最大 %.6f", rc, se_max);
    chk("se = log2(1+SINR)", rc == 0 && se_ok && se_max < 1e-4 && srv_ok2, buf);
    snprintf(buf, sizeof buf, "coverage=%.3f, 手算 %d/%d", out.coverage,
             cov_manual, rx.n);
    chk("coverage 门限判据",
        fabs((double)out.coverage - (double)cov_manual / (double)rx.n) < 1e-6, buf);
    snprintf(buf, sizeof buf, "p5=%.2f <= p50=%.2f <= p95=%.2f dB",
             out.sinr_p5, out.sinr_p50, out.sinr_p95);
    chk("百分位单调", out.sinr_p5 <= out.sinr_p50 && out.sinr_p50 <= out.sinr_p95, buf);
    /* 线性域均值应不低于 dB 域简单平均 */
    double db_avg = 0.0;
    int nv = 0;
    for (int i = 0; i < rx.n; i++)
        if (!is_nan(out.sinr_db[i])) { db_avg += out.sinr_db[i]; nv++; }
    db_avg = nv ? db_avg / nv : 0.0;
    snprintf(buf, sizeof buf, "线性均 %.3f dB >= dB 均 %.3f dB",
             out.sinr_mean, db_avg);
    chk("sinr_mean 线性域平均", out.sinr_mean >= db_avg - 1e-4, buf);
    /* 门限上下移动应使 coverage 到 0 / 1 */
    float c0 = out.coverage;
    InterfCfg hi = cfg, lo = cfg;
    hi.sinr_thresh_db = 1000.0f;
    lo.sinr_thresh_db = -1000.0f;
    InterfResult o2;
    memset(&o2, 0, sizeof o2);
    interf_compute(&sc, sites, 2, &rx, &hi, &o2);
    float cov_hi = o2.coverage;
    interf_free(&o2);
    memset(&o2, 0, sizeof o2);
    interf_compute(&sc, sites, 2, &rx, &lo, &o2);
    float cov_lo = o2.coverage;
    interf_free(&o2);
    snprintf(buf, sizeof buf, "门限 +1000 -> %.2f, -1000 -> %.2f, 默认 %.2f",
             cov_hi, cov_lo, c0);
    chk("coverage 门限边界", cov_hi == 0.0f && cov_lo == 1.0f, buf);
    interf_free(&out);
    free(rx.pt);
    scene_free(&sc);

    /* --- 6. 接收点几何逐点复现: 与手工 rt3 结果一致 --- */
    scene_init(&sc, 200.0f);
    scene_generate(&sc, SC_RANDOM, 5u, 1.0f);
    sites[0].pos = v3(60.0f, 60.0f, 20.0f);
    rx_set(&rx, 6);
    rx.pt[0] = v3(30.0f, 25.0f, 1.5f);
    rx.pt[1] = v3(90.0f, 30.0f, 1.5f);
    rx.pt[2] = v3(150.0f, 70.0f, 1.5f);
    rx.pt[3] = v3(20.0f, 150.0f, 1.5f);
    rx.pt[4] = v3(110.0f, 175.0f, 1.5f);
    rx.pt[5] = v3(175.0f, 20.0f, 1.5f);

    memset(&out, 0, sizeof out);
    rc = interf_compute(&sc, sites, 1, &rx, &cfg, &out);

    Rt3Cfg mc;
    memset(&mc, 0, sizeof mc);
    mc.tx = sites[0].pos;
    mc.freq_ghz = sites[0].freq_ghz;
    mc.tx_dbm = sites[0].tx_dbm;
    mc.tx_gain = sites[0].tx_gain;
    mc.rx_gain = 0.0f;
    mc.nrays = 6000;
    mc.max_ref = 3;
    mc.max_trans = 2;
    mc.pol = 0;
    mc.coherent = 0;
    mc.capture = 1.0f;
    mc.thresh_db = -70.0f;
    mc.rx_h = rx.pt[0].z;
    mc.diffraction = 1;
    Rt3 *m = rt3_create(&sc, &mc);
    rt3_rx_route(m, v3(0, 0, 0), v3(0, 0, 0), rx.n);
    memcpy(rt3_rx(m)->pt, rx.pt, (size_t)rx.n * sizeof(V3));
    rt3_run(m, NULL);
    Rx3 *mr = rt3_rx(m);
    int geo_ok = 1, cmp = 0;
    double geo_max = 0.0;
    for (int i = 0; i < rx.n; i++) {
        int a = is_nan(mr->prx[i]), b = is_nan(out.prx_best_dbm[i]);
        if (a != b) { geo_ok = 0; break; }
        if (a) continue;
        cmp++;
        double e = fabs((double)mr->prx[i] - (double)out.prx_best_dbm[i]);
        if (e > geo_max) geo_max = e;
        if (e > 1e-4) geo_ok = 0;
    }
    snprintf(buf, sizeof buf, "rc=%d, 6 点比对 %d, 最大偏差 %.6f dB",
             rc, cmp, geo_max);
    chk("任意点集几何逐点复现", rc == 0 && geo_ok, buf);
    rt3_destroy(m);
    interf_free(&out);
    free(rx.pt);
    scene_free(&sc);

    /* --- 7. 无信号点: server=-1, 统计只算有效点 --- */
    scene_init(&sc, 200.0f);
    wall_x(&sc, 100.0f, M_METAL);
    sites[0].pos = v3(50.0f, 100.0f, 1.5f);
    sites[0].tx_dbm = 30.0f;
    rx_set(&rx, 4);
    rx.pt[0] = v3(60.0f, 100.0f, 1.5f);   /* 有信号 */
    rx.pt[1] = v3(80.0f, 100.0f, 1.5f);   /* 有信号 */
    rx.pt[2] = v3(150.0f, 100.0f, 1.5f);  /* 金属墙后 */
    rx.pt[3] = v3(170.0f, 100.0f, 1.5f);  /* 金属墙后 */
    memset(&out, 0, sizeof out);
    rc = interf_compute(&sc, sites, 1, &rx, &cfg, &out);
    int ns_ok = is_nan(out.sinr_db[2]) && is_nan(out.se[2]) &&
                out.server[2] == -1 && is_nan(out.prx_best_dbm[2]) &&
                is_nan(out.sinr_db[3]) && out.server[3] == -1;
    int val_ok = !is_nan(out.sinr_db[0]) && !is_nan(out.sinr_db[1]);
    snprintf(buf, sizeof buf, "rc=%d, nvalid=%d, blocked(sinr=%g server=%d)",
             rc, out.nvalid, (double)out.sinr_db[2], out.server[2]);
    chk("无信号点 server=-1", rc == 0 && ns_ok && val_ok, buf);
    snprintf(buf, sizeof buf, "nvalid=%d (2 有效), coverage=%.3f (分母 n=4)",
             out.nvalid, out.coverage);
    chk("无信号点不计入统计", out.nvalid == 2 &&
        fabs((double)out.coverage - 0.5) < 1e-6, buf);
    /* 均值只由有效点决定: 与仅 2 点单独计算的均值一致 */
    {
        Rx3 r2;
        rx_set(&r2, 2);
        r2.pt[0] = rx.pt[0];
        r2.pt[1] = rx.pt[1];
        InterfResult o3;
        memset(&o3, 0, sizeof o3);
        interf_compute(&sc, sites, 1, &r2, &cfg, &o3);
        snprintf(buf, sizeof buf, "4 点均值 %.3f vs 2 点均值 %.3f dB",
                 out.sinr_mean, o3.sinr_mean);
        chk("均值仅含有效点", fabs((double)out.sinr_mean - (double)o3.sinr_mean) < 1e-3, buf);
        interf_free(&o3);
        free(r2.pt);
    }
    interf_free(&out);
    free(rx.pt);
    scene_free(&sc);

    /* --- 8. 非法输入不崩溃 --- */
    scene_init(&sc, 200.0f);
    sites[0].pos = v3(50.0f, 50.0f, 10.0f);
    sites[0].freq_ghz = 2.4f;
    sites[0].tx_dbm = 30.0f;
    rx_set(&rx, 2);
    rx.pt[0] = v3(60.0f, 60.0f, 1.5f);
    rx.pt[1] = v3(70.0f, 60.0f, 1.5f);
    memset(&out, 0, sizeof out);
    int b1 = interf_compute(NULL, sites, 1, &rx, &cfg, &out) != 0;
    int b2 = interf_compute(&sc, NULL, 1, &rx, &cfg, &out) != 0;
    int b3 = interf_compute(&sc, sites, 1, NULL, &cfg, &out) != 0;
    int b4 = interf_compute(&sc, sites, 1, &rx, NULL, &out) != 0;
    int b5 = interf_compute(&sc, sites, 1, &rx, &cfg, NULL) != 0;
    int b6 = interf_compute(&sc, sites, 0, &rx, &cfg, &out) != 0;
    int b7 = interf_compute(&sc, sites, -3, &rx, &cfg, &out) != 0;
    Rx3 empty;
    rx_set(&empty, 0);
    int b8 = interf_compute(&sc, sites, 1, &empty, &cfg, &out) != 0;
    free(empty.pt);
    int allbad = b1 && b2 && b3 && b4 && b5 && b6 && b7 && b8;
    snprintf(buf, sizeof buf, "NULL x5 / n=0 / n=-3 / rx->n=0 均被拒");
    chk("非法输入返回非 0", allbad, buf);
    int cleared = (!out.sinr_db && !out.se && !out.server && !out.prx_best_dbm && out.n == 0);
    chk("失败后 out 保持清零", cleared, buf);
    interf_free(&out);      /* 空结构体释放也应安全 */
    interf_free(&out);

    /* --- 9. interf_free 重复调用 + 正常结果可释放 --- */
    memset(&out, 0, sizeof out);
    int rc9 = interf_compute(&sc, sites, 1, &rx, &cfg, &out);
    int have = (out.sinr_db && out.se && out.server && out.prx_best_dbm && out.n == 2);
    interf_free(&out);
    int zeroed = (!out.sinr_db && !out.se && !out.server && !out.prx_best_dbm &&
                  out.n == 0 && out.nvalid == 0);
    interf_free(&out);
    interf_free(&out);
    interf_free(NULL);
    snprintf(buf, sizeof buf, "rc=%d, 分配 %d, 释放后清零 %d", rc9, have, zeroed);
    chk("interf_free 重复安全", rc9 == 0 && have && zeroed, buf);

    free(rx.pt);
    scene_free(&sc);

    printf("\n%s (%d 项失败)\n", fails ? "存在失败" : "全部通过", fails);
    return fails ? 1 : 0;
}
