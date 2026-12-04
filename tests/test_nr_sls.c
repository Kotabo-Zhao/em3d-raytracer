/* test_nr_sls.c — P6 系统级: 拓扑 / wrap-around / 天线 / EESM / 撒点与关联 / 几何 SINR 趋势 / 调度器 / OLLA / 网规闭环 */
#include "test_harness.h"
#include "em3d/nr_sls.h"
#include "em3d/nr_phy.h"

static double hypot2(double x, double y) { return sqrt(x * x + y * y); }

static void test_topology(void) {
    double xy[2 * 19], sh[7][2];
    const double D = 500.0;
    int n7 = nr_sls_sites(1, D, xy, 19), n19 = nr_sls_sites(2, D, xy, 19);
    CHECK("sites: 1 ring -> 7, 2 rings -> 19, centre site at origin", n7 == 7 && n19 == 19 && xy[0] == 0.0 && xy[1] == 0.0);
    double dmin = 1e30; int n_nb = 0;
    for (int i = 0; i < 19; i++)
        for (int j = i + 1; j < 19; j++) {
            double d = hypot2(xy[2 * i] - xy[2 * j], xy[2 * i + 1] - xy[2 * j + 1]);
            if (d < dmin) dmin = d;
            if (i == 0 && fabs(d - D) < 1e-6) n_nb++;
        }
    CHECK("sites: minimum spacing = ISD, centre has 6 neighbours at ISD", fabs(dmin - D) < 1e-6 && n_nb == 6);
    CHECK("sites: capacity overflow reported", nr_sls_sites(2, D, xy, 10) < 0);
    int ok = nr_sls_wrap_shifts(2, D, sh) == 7 && sh[0][0] == 0.0 && sh[0][1] == 0.0;
    for (int k = 1; k < 7; k++) ok &= fabs(hypot2(sh[k][0], sh[k][1]) - D * sqrt(19.0)) < 1e-6;
    CHECK("wrap: 19-site cluster shifts have |s| = ISD·√19 (6 rotations + identity)", ok);
    /* 每个平移副本的站点都落在晶格上且不与原簇重合: 原簇 + 6 个副本恰好铺满 (无重复点) */
    double all[2 * 19 * 7]; int na = 0, dup = 0, on_lat = 1;
    for (int k = 0; k < 7; k++)
        for (int i = 0; i < 19; i++) {
            double x = xy[2 * i] + sh[k][0], y = xy[2 * i + 1] + sh[k][1];
            double r = y / (D * 0.5 * sqrt(3.0)), q = x / D - 0.5 * r;
            on_lat &= fabs(r - round(r)) < 1e-6 && fabs(q - round(q)) < 1e-6;
            for (int j = 0; j < na; j++) dup += fabs(all[2 * j] - x) < 1e-6 && fabs(all[2 * j + 1] - y) < 1e-6;
            all[2 * na] = x; all[2 * na + 1] = y; na++;
        }
    CHECK("wrap: shifted copies land on the site lattice and tile without overlap (133 distinct sites)", on_lat && dup == 0 && na == 133);
    ok = nr_sls_wrap_shifts(1, D, sh) == 7;
    for (int k = 1; k < 7; k++) ok &= fabs(hypot2(sh[k][0], sh[k][1]) - D * sqrt(7.0)) < 1e-6;
    CHECK("wrap: 7-site shifts |s| = ISD·√7; unsupported ring count -> -1", ok && nr_sls_wrap_shifts(3, D, sh) < 0);
}

static void test_antenna(void) {
    NrSlsCfg c; nr_sls_default(&c);
    const double g0 = nr_sls_antenna_db(&c, 90.0 + c.tilt_deg, 0.0);
    CHECK("antenna: boresight at the tilt angle = G_max", fabs(g0 - c.g_max_dbi) < 1e-12);
    CHECK("antenna: -3 dB at ±HPBW_h/2 and ±HPBW_v/2 (12·(1/2)² = 3)",
          fabs(nr_sls_antenna_db(&c, 90.0 + c.tilt_deg, 35.0) - (g0 - 3.0)) < 1e-9 &&
          fabs(nr_sls_antenna_db(&c, 90.0 + c.tilt_deg + 5.0, 0.0) - (g0 - 3.0)) < 1e-9 &&
          fabs(nr_sls_antenna_db(&c, 90.0 + c.tilt_deg, -35.0) - (g0 - 3.0)) < 1e-9);
    CHECK("antenna: back lobe floor = G_max - A_m, vertical side-lobe floor = G_max - SLA_v",
          fabs(nr_sls_antenna_db(&c, 90.0 + c.tilt_deg, 180.0) - (g0 - c.am_db)) < 1e-9 &&
          fabs(nr_sls_antenna_db(&c, 0.0, 0.0) - (g0 - c.sla_v_db)) < 1e-9 &&
          fabs(nr_sls_antenna_db(&c, 0.0, 180.0) - (g0 - c.am_db)) < 1e-9);
    CHECK("antenna: azimuth wraps (190° == -170°)", fabs(nr_sls_antenna_db(&c, 100, 190) - nr_sls_antenna_db(&c, 100, -170)) < 1e-12);
}

static void test_eesm(void) {
    const double flat[4] = { 7.0, 7.0, 7.0, 7.0 }, sel[4] = { 0.0, 10.0, 15.0, 20.0 };
    CHECK("eesm: flat channel -> effective SINR = per-subband SINR", fabs(nr_sls_eesm_db(flat, 4, 3.0) - 7.0) < 1e-9);
    double mean = 0, mn = 1e30;
    for (int i = 0; i < 4; i++) { double g = pow(10.0, sel[i] / 10.0); mean += g / 4; if (g < mn) mn = g; }
    double e1 = nr_sls_eesm_db(sel, 4, 1.0), e5 = nr_sls_eesm_db(sel, 4, 5.0), e30 = nr_sls_eesm_db(sel, 4, 30.0), e1e6 = nr_sls_eesm_db(sel, 4, 1e6);
    CHECK("eesm: min <= SINR_eff <= arithmetic mean, increasing in beta", e1 >= 10 * log10(mn) - 1e-9 && e1 < e5 && e5 < e30 && e30 <= 10 * log10(mean) + 1e-9);
    CHECK("eesm: beta -> inf tends to the arithmetic mean (0.01 dB)", fabs(e1e6 - 10 * log10(mean)) < 0.01);
    const double big[2] = { 60.0, 61.0 };
    CHECK("eesm: no underflow at 60 dB (log-sum-exp)", isfinite(nr_sls_eesm_db(big, 2, 1.0)) && nr_sls_eesm_db(big, 2, 1.0) > 59.9);
    CHECK("eesm: beta grows with modulation order (QPSK < 16QAM < 64QAM)", nr_sls_eesm_beta(5) < nr_sls_eesm_beta(12) && nr_sls_eesm_beta(12) < nr_sls_eesm_beta(25));
    const double v[5] = { 5, 1, 4, 2, 3 }, eq[3] = { 2, 2, 2 }, one[3] = { 3, 0, 0 };
    CHECK("percentile / jain: median 3, p0 1, p100 5, p25 2; jain 1 for equal, 1/n for one-hot",
          nr_sls_percentile(v, 5, 0.5) == 3 && nr_sls_percentile(v, 5, 0) == 1 && nr_sls_percentile(v, 5, 1) == 5 &&
          nr_sls_percentile(v, 5, 0.25) == 2 && fabs(nr_sls_jain(eq, 3) - 1) < 1e-12 && fabs(nr_sls_jain(one, 3) - 1.0 / 3) < 1e-12);
}

static double mean_sinr(const NrSlsResult *r, int inner) {
    double s = 0; int n = 0;
    for (int u = 0; u < r->n_ue; u++)
        if ((r->ue_site[u] < 7) == inner) { s += r->geo_sinr_db[u]; n++; }
    return n ? s / n : NAN;
}

static void test_drop(void) {
    NrSlsCfg c; nr_sls_default(&c);
    NrSlsResult r, r2;
    int rc = nr_sls_drop(&c, &r);
    CHECK("drop: 19 sites x 3 sectors x 10 UEs = 570 UEs", rc == 0 && r.n_site == 19 && r.n_cell == 57 && r.n_ue == 570);
    if (rc) return;
    int ok_d = 1, ok_srv = 1, ok_sinr = 1, n_in = 0;
    const double N = -174.0 + 10 * log10(52 * 12 * 30e3) + c.nf_db;
    for (int u = 0; u < r.n_ue; u++) {
        n_in += r.ue_indoor[u];
        for (int s = 0; s < r.n_site; s++) {
            double d = r.d2d_m[(size_t)u * r.n_site + s];
            ok_d &= d >= c.min_d2d_m - 1e-9 && d <= 2.6 * c.isd_m;   /* wrap 后不超过 19 站簇的 Voronoi 半径 ≈ ISD·√19/√3 */
        }
        int b = 0; double tot = pow(10, N / 10);
        for (int k = 0; k < r.n_cell; k++) {
            if (r.gain_db[(size_t)u * r.n_cell + k] > r.gain_db[(size_t)u * r.n_cell + b]) b = k;
            tot += pow(10, (c.p_tx_dbm + r.gain_db[(size_t)u * r.n_cell + k]) / 10);
        }
        ok_srv &= b == r.serving[u] && fabs(r.rsrp_dbm[u] - (c.p_tx_dbm + r.gain_db[(size_t)u * r.n_cell + b])) < 1e-9;
        double s = pow(10, r.rsrp_dbm[u] / 10);
        ok_sinr &= fabs(r.geo_sinr_db[u] - 10 * log10(s / (tot - s))) < 1e-6;
    }
    CHECK("drop: wrapped 2D distance in [min_d2d, 2.6·ISD] for every UE-site pair", ok_d);
    CHECK("drop: serving cell = max-RSRP cell over all 57 cells", ok_srv);
    CHECK("drop: geometry SINR = S / (sum of other cells + thermal noise)", ok_sinr);
    CHECK("drop: indoor fraction 0.8 ± 0.06", fabs(n_in / 570.0 - 0.8) < 0.06);
    printf("    UMa 3.5 GHz ISD 500 wrap: geometry SINR p5 %.2f / p50 %.2f / p95 %.2f dB\n", r.sinr_p5, r.sinr_p50, r.sinr_p95);
    CHECK("drop: geometry SINR CDF in the public UMa calibration range (p5 in [-6, 0], p50 in [2, 9] dB)",
          r.sinr_p5 > -6 && r.sinr_p5 < 0 && r.sinr_p50 > 2 && r.sinr_p50 < 9);
    nr_sls_drop(&c, &r2);
    CHECK("drop: same seed -> identical drop", r2.n_ue == r.n_ue && !memcmp(r.geo_sinr_db, r2.geo_sinr_db, sizeof(double) * r.n_ue));
    nr_sls_free(&r2);
    c.seed++;
    nr_sls_drop(&c, &r2);
    CHECK("drop: different seed -> different drop", memcmp(r.geo_sinr_db, r2.geo_sinr_db, sizeof(double) * r.n_ue) != 0);
    nr_sls_free(&r2);
    nr_sls_free(&r);
    /* wrap-around 让外圈站点与中心统计等价; 不 wrap 时外圈少一半干扰, SINR 偏高 */
    nr_sls_default(&c); c.ue_per_cell = 30;
    double dw = 0, dn = 0;
    for (int s = 0; s < 2; s++) {
        c.seed = 100 + s; c.wrap = 1; nr_sls_drop(&c, &r); dw += (mean_sinr(&r, 0) - mean_sinr(&r, 1)) / 2; nr_sls_free(&r);
        c.wrap = 0; nr_sls_drop(&c, &r); dn += (mean_sinr(&r, 0) - mean_sinr(&r, 1)) / 2; nr_sls_free(&r);
    }
    printf("    outer-ring minus inner-7 mean geometry SINR: wrap %.2f dB, no wrap %.2f dB\n", dw, dn);
    CHECK("wrap: outer ring statistically equal to inner sites (|Δ| < 0.6 dB); without wrap outer ring > +0.8 dB above that", fabs(dw) < 0.6 && dn > dw + 0.8);
    nr_sls_default(&c);
    NrSlsResult a, b;
    nr_sls_drop(&c, &a); c.isd_m = 1732; nr_sls_drop(&c, &b);
    CHECK("drop: ISD 1732 m (coverage-limited with 80% indoor) lowers the 5% geometry SINR", b.sinr_p5 < a.sinr_p5 - 1.0);
    nr_sls_free(&a); nr_sls_free(&b);
    nr_sls_default(&c); c.n_rings = 3;
    CHECK("drop: invalid config (3 rings) rejected", nr_sls_drop(&c, &r) != 0);
}

static void small_cfg(NrSlsCfg *c) {
    nr_sls_default(c);
    c->n_rings = 1; c->ue_per_cell = 6; c->n_tti = 200;
}

static void test_sched(void) {
    NrSlsCfg c; small_cfg(&c);
    NrSlsResult r[3];
    int ok = 1;
    for (int s = 0; s < 3; s++) { c.sched = s; ok &= nr_sls_run(&c, &r[s]) == 0; }
    CHECK("run: RR / PF / Max-C/I all complete on 7 sites x 6 UEs/cell x 200 TTIs", ok);
    if (!ok) return;
    for (int s = 0; s < 3; s++)
        printf("    %s: cell %.1f Mbps (%.2f b/s/Hz), 5%% %.2f Mbps, Jain %.2f, BLER %.3f, MCS %.1f\n", s == 0 ? "RR   " : s == 1 ? "PF   " : "MaxCI",
               r[s].cell_thr_mbps, r[s].se_cell, r[s].thr_p5_mbps, r[s].jain, r[s].bler_avg, r[s].mcs_avg);
    CHECK("sched: PF beats RR in both mean cell and 5% edge throughput (multi-user + frequency diversity)",
          r[1].cell_thr_mbps > r[0].cell_thr_mbps && r[1].thr_p5_mbps > r[0].thr_p5_mbps);
    CHECK("sched: Max-C/I has the highest cell throughput and starves the edge (5% < 0.1 x PF)",
          r[2].cell_thr_mbps > r[1].cell_thr_mbps && r[2].thr_p5_mbps < 0.1 * r[1].thr_p5_mbps && r[2].jain < r[1].jain);
    int all_rr = 1;
    for (int u = 0; u < r[0].n_ue; u++) all_rr &= r[0].sched_frac[u] > 0.99;
    CHECK("sched: RR with 13 subbands >= 6 UEs schedules every UE every TTI", all_rr);
    double tbs_max = 0;
    { /* 满带 MCS 28 的单 TTI 比特数给出每小区吞吐上限 */
        int qm; double rt;
        nr_mcs_lookup(0, 28, &qm, &rt);
        tbs_max = nr_tbs(52, 12, 12, 0, qm, rt, 1) / 0.5e-3 / 1e6;
    }
    CHECK("sched: every cell throughput <= full-band MCS 28 peak", r[2].cell_thr_mbps < tbs_max && r[1].cell_thr_mbps < tbs_max);
    CHECK("olla: average BLER with OLLA within [0.05, 0.16] around the 10% target for PF",
          r[1].bler_avg > 0.05 && r[1].bler_avg < 0.16);
    NrSlsResult rr;
    c.sched = 1;
    nr_sls_run(&c, &rr);
    CHECK("run: deterministic (same seed -> same per-UE throughput)", !memcmp(rr.thr_mbps, r[1].thr_mbps, sizeof(double) * rr.n_ue));
    nr_sls_free(&rr);
    for (int s = 0; s < 3; s++) nr_sls_free(&r[s]);
    small_cfg(&c); c.olla = 0; c.cqi_delay = 8; c.speed_kmh = 60;
    NrSlsResult no, yes;
    nr_sls_run(&c, &no); c.olla = 1; nr_sls_run(&c, &yes);
    printf("    60 km/h, CQI delay 8 TTI: BLER %.3f without OLLA -> %.3f with OLLA\n", no.bler_avg, yes.bler_avg);
    CHECK("olla: stale CQI at 60 km/h overshoots BLER; OLLA pulls it back towards 10%", no.bler_avg > 0.15 && fabs(yes.bler_avg - 0.1) < fabs(no.bler_avg - 0.1));
    nr_sls_free(&no); nr_sls_free(&yes);
    small_cfg(&c); c.n_sb = 0;
    CHECK("run: invalid subband count rejected", nr_sls_run(&c, &rr) != 0);
}

static void test_planning(void) {
    NrSlsCfg c; nr_sls_default(&c);
    double out[3 * 16], best = -1;
    int n = nr_sls_tilt_sweep(&c, 0, 20, 2, 2, out, 16, &best);
    printf("    tilt sweep (5%% geometry SINR):");
    for (int i = 0; i < n; i++) printf(" %.0f°:%.1f", out[3 * i], out[3 * i + 1]);
    printf(" -> best %.0f°\n", best);
    CHECK("planning: tilt sweep 0..20° gives 11 points with an interior optimum (4°..16°)", n == 11 && best >= 4 && best <= 16);
    CHECK("planning: 0° and 20° both worse than the optimum by > 1 dB (overshoot vs. over-tilt)",
          out[1] < out[3 * (int)(best / 2) + 1] - 1 && out[3 * 10 + 1] < out[3 * (int)(best / 2) + 1] - 1);
    NrSlsResult r;
    c.tilt_deg = best;
    nr_sls_drop(&c, &r);
    CHECK("planning: re-running at the chosen tilt reproduces the swept value (closed loop)", fabs(r.sinr_p5 - out[3 * (int)(best / 2) + 1]) < 1e-12);
    nr_sls_free(&r);
    small_cfg(&c);
    double o2[9], b2 = -1;
    CHECK("planning: throughput objective sweep runs (3 points)", nr_sls_tilt_sweep(&c, 6, 14, 4, 0, o2, 3, &b2) == 3 && b2 >= 6 && b2 <= 14);
}

int main(void) {
    printf("== test_nr_sls ==\n");
    test_topology();
    test_antenna();
    test_eesm();
    test_drop();
    test_sched();
    test_planning();
    TEST_SUMMARY("test_nr_sls");
}
