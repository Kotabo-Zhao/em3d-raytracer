/* nr_sls.c — 系统级仿真 (多小区下行), 见 include/em3d/nr_sls.h */
#include "em3d/nr_sls.h"
#include "em3d/nr_rx.h"
#include "em3d/nr_phy.h"
#include "em3d/math3.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SLS_PI 3.14159265358979323846
#define SLS_NMCS 29

static double r2d(double r) { return r * (180.0 / SLS_PI); }
static double wrap180(double a) { a = fmod(a + 180.0, 360.0); if (a < 0) a += 360.0; return a - 180.0; }

void nr_sls_default(NrSlsCfg *c) {
    memset(c, 0, sizeof(*c));
    c->n_rings = 2; c->wrap = 1; c->scenario = C38_UMA; c->ue_per_cell = 10;
    c->isd_m = 500.0; c->fc_ghz = 3.5; c->h_bs = 25.0; c->h_ut = 1.5; c->min_d2d_m = 35.0;
    c->indoor_frac = 0.8; c->shadow = 1;
    c->n_prb = 52; c->scs_khz = 30; c->p_tx_dbm = 46.0;
    c->g_max_dbi = 17.0; c->hpbw_h_deg = 70.0; c->hpbw_v_deg = 10.0; c->am_db = 25.0; c->sla_v_db = 20.0;
    c->tilt_deg = 12.0; c->nf_db = 9.0;
    c->sched = NR_SCHED_PF; c->n_tti = 400; c->n_sb = 13; c->pf_tc = 100.0;
    c->speed_kmh = 3.0; c->tdl_model = C38_TDL_C; c->ds_ns = 300.0;
    c->cqi_delay = 2; c->olla = 1; c->bler_target = 0.1; c->bler_slope_db = 0.6; c->fast_fading = 1;
    c->seed = 20261204ULL;
}

/* ---------------- 构件 ---------------- */
int nr_sls_sites(int R, double D, double *xy, int cap) {
    int n = 0;
    for (int ring = 0; ring <= R; ring++)
        for (int q = -R; q <= R; q++)
            for (int r = -R; r <= R; r++) {
                int s = -q - r, k = abs(q) > abs(r) ? abs(q) : abs(r);
                if (abs(s) > k) k = abs(s);
                if (k != ring) continue;
                if (n >= cap) return -1;
                xy[2 * n] = D * (q + 0.5 * r);
                xy[2 * n + 1] = D * (0.5 * sqrt(3.0) * r);
                n++;
            }
    return n;
}

int nr_sls_wrap_shifts(int R, double D, double sh[7][2]) {
    double bx, by;
    if (R == 1) { bx = 2.5 * D; by = 0.5 * sqrt(3.0) * D; }        /* 晶格矢量 (2,1): |s| = D√7 */
    else if (R == 2) { bx = 4.0 * D; by = sqrt(3.0) * D; }         /* (3,2): |s| = D√19 */
    else return -1;
    sh[0][0] = sh[0][1] = 0.0;
    for (int k = 0; k < 6; k++) {
        double a = k * SLS_PI / 3.0;
        sh[k + 1][0] = bx * cos(a) - by * sin(a);
        sh[k + 1][1] = bx * sin(a) + by * cos(a);
    }
    return 7;
}

double nr_sls_antenna_db(const NrSlsCfg *c, double th, double ph) {
    double ah = -fmin(12.0 * pow(wrap180(ph) / c->hpbw_h_deg, 2.0), c->am_db);
    double av = -fmin(12.0 * pow((th - 90.0 - c->tilt_deg) / c->hpbw_v_deg, 2.0), c->sla_v_db);
    return c->g_max_dbi - fmin(-(ah + av), c->am_db);
}

double nr_sls_eesm_db(const double *s_db, int n, double beta) {
    if (n <= 0 || !(beta > 0)) return NAN;
    double m = INFINITY;
    for (int i = 0; i < n; i++) { double g = pow(10.0, s_db[i] / 10.0); if (g < m) m = g; }
    double acc = 0.0;
    for (int i = 0; i < n; i++) acc += exp(-(pow(10.0, s_db[i] / 10.0) - m) / beta);
    double eff = m - beta * log(acc / n);
    return 10.0 * log10(fmax(eff, 1e-30));
}

double nr_sls_eesm_beta(int mcs) {
    /* 量级取自 EESM 文献 (QPSK ~1.5-2.5, 16QAM ~5-9, 64QAM ~18-33), 未用本仓库链路级标定 */
    if (mcs < 0) mcs = 0;
    if (mcs > 28) mcs = 28;
    if (mcs <= 9) return 1.6 + 0.8 * mcs / 9.0;
    if (mcs <= 16) return 5.5 + 3.5 * (mcs - 10) / 6.0;
    return 18.0 + 15.0 * (mcs - 17) / 11.0;
}

static int cmp_d(const void *a, const void *b) {
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

double nr_sls_percentile(const double *v, int n, double p) {
    if (n <= 0) return NAN;
    double *t = (double *)malloc(sizeof(double) * (size_t)n);
    if (!t) return NAN;
    memcpy(t, v, sizeof(double) * (size_t)n);
    qsort(t, (size_t)n, sizeof(double), cmp_d);
    double pos = fmin(fmax(p, 0.0), 1.0) * (n - 1);
    int i = (int)floor(pos);
    double f = pos - i, r = (i + 1 < n) ? t[i] + f * (t[i + 1] - t[i]) : t[i];
    free(t);
    return r;
}

double nr_sls_jain(const double *v, int n) {
    double s = 0, s2 = 0;
    for (int i = 0; i < n; i++) { s += v[i]; s2 += v[i] * v[i]; }
    return s2 > 0 ? s * s / (n * s2) : 1.0;
}

void nr_sls_free(NrSlsResult *r) {
    if (!r) return;
    free(r->site_xy); free(r->ue_xy); free(r->ue_site); free(r->ue_indoor); free(r->serving);
    free(r->rsrp_dbm); free(r->geo_sinr_db); free(r->gain_db); free(r->d2d_m); free(r->los); free(r->sf_db);
    free(r->o2i_db); free(r->thr_mbps); free(r->mean_mcs); free(r->bler); free(r->sched_frac);
    memset(r, 0, sizeof(*r));
}

static int cfg_ok(const NrSlsCfg *c) {
    return c && (c->n_rings == 1 || c->n_rings == 2) && c->ue_per_cell >= 1 && c->ue_per_cell <= 200 &&
           c->isd_m > 2.0 * c->min_d2d_m && c->min_d2d_m >= 0 && c->fc_ghz > 0 && c->h_bs > c->h_ut && c->h_ut > 0 &&
           c->scenario >= 0 && c->scenario < C38_SCEN_COUNT && c->indoor_frac >= 0 && c->indoor_frac <= 1 &&
           c->n_prb >= 1 && c->n_prb <= 275 && (c->scs_khz == 15 || c->scs_khz == 30 || c->scs_khz == 60 || c->scs_khz == 120) &&
           c->hpbw_h_deg > 0 && c->hpbw_v_deg > 0 && c->am_db > 0 && c->sla_v_db > 0;
}

static double noise_dbm(const NrSlsCfg *c) {
    return -174.0 + 10.0 * log10((double)c->n_prb * 12.0 * c->scs_khz * 1e3) + c->nf_db;
}

int nr_sls_drop(const NrSlsCfg *c, NrSlsResult *r) {
    if (!r) return -1;
    memset(r, 0, sizeof(*r));
    if (!cfg_ok(c)) return -1;
    const double D = c->isd_m;
    double sh[7][2];
    const int n_sh = c->wrap ? nr_sls_wrap_shifts(c->n_rings, D, sh) : 1;
    if (!c->wrap) sh[0][0] = sh[0][1] = 0.0;
    const int ns = c->n_rings == 1 ? 7 : 19, nc = 3 * ns, nu = nc * c->ue_per_cell;
    r->n_site = ns; r->n_cell = nc; r->n_ue = nu;
    r->site_xy = (double *)malloc(sizeof(double) * 2 * ns);
    r->ue_xy = (double *)malloc(sizeof(double) * 2 * nu);
    r->ue_site = (int *)malloc(sizeof(int) * nu);
    r->ue_indoor = (int *)malloc(sizeof(int) * nu);
    r->serving = (int *)malloc(sizeof(int) * nu);
    r->rsrp_dbm = (double *)malloc(sizeof(double) * nu);
    r->geo_sinr_db = (double *)malloc(sizeof(double) * nu);
    r->gain_db = (double *)malloc(sizeof(double) * (size_t)nu * nc);
    r->d2d_m = (double *)malloc(sizeof(double) * (size_t)nu * ns);
    r->los = (int *)malloc(sizeof(int) * (size_t)nu * ns);
    r->sf_db = (double *)malloc(sizeof(double) * (size_t)nu * ns);
    r->o2i_db = (double *)malloc(sizeof(double) * nu);
    if (!r->site_xy || !r->ue_xy || !r->ue_site || !r->ue_indoor || !r->serving || !r->rsrp_dbm || !r->geo_sinr_db ||
        !r->gain_db || !r->d2d_m || !r->los || !r->sf_db || !r->o2i_db) { nr_sls_free(r); return -1; }
    nr_sls_sites(c->n_rings, D, r->site_xy, ns);

    C38Link lk;
    c38_link_default((C38Scenario)c->scenario, c->fc_ghz, &lk);
    lk.h_bs = c->h_bs; lk.h_ut = c->h_ut;
    Em3dRng g = { c->seed ^ 0x5157A11ULL };
    const double N_dbm = noise_dbm(c), half = 0.5 * D, s3 = 0.5 * sqrt(3.0);
    double z0, z1;
    for (int u = 0; u < nu; u++) {
        const int s = u / (3 * c->ue_per_cell);
        double x, y;
        for (;;) {   /* 站点六边形 (到 3 个邻站方向的投影 ≤ D/2) 内均匀撒点, 拒绝过近 */
            x = (2.0 * em3d_rng_u01(&g) - 1.0) * D / sqrt(3.0);
            y = (2.0 * em3d_rng_u01(&g) - 1.0) * D / sqrt(3.0);
            if (fabs(x) > half || fabs(0.5 * x + s3 * y) > half || fabs(-0.5 * x + s3 * y) > half) continue;
            if (x * x + y * y < c->min_d2d_m * c->min_d2d_m) continue;
            break;
        }
        r->ue_site[u] = s;
        r->ue_xy[2 * u] = r->site_xy[2 * s] + x;
        r->ue_xy[2 * u + 1] = r->site_xy[2 * s + 1] + y;
        const int indoor = em3d_rng_u01(&g) < c->indoor_frac;
        double d_in = 0.0, o2i = 0.0;
        if (indoor) {
            d_in = 25.0 * fmin(em3d_rng_u01(&g), em3d_rng_u01(&g));
            double sig = 0.0;
            o2i = c38_o2i_loss_db(0, c->fc_ghz, d_in, &sig);
            em3d_rng_gauss2(&g, &z0, &z1);
            o2i += sig * z0;
        }
        r->ue_indoor[u] = indoor; r->o2i_db[u] = o2i;
        double best = -INFINITY; int bc = 0;
        for (int t = 0; t < ns; t++) {
            double dx = 0, dy = 0, dm = INFINITY;
            for (int k = 0; k < n_sh; k++) {   /* wrap-around: 最近的平移副本 */
                double ex = r->ue_xy[2 * u] - (r->site_xy[2 * t] + sh[k][0]);
                double ey = r->ue_xy[2 * u + 1] - (r->site_xy[2 * t + 1] + sh[k][1]);
                double d = ex * ex + ey * ey;
                if (d < dm) { dm = d; dx = ex; dy = ey; }
            }
            const double d2d = fmax(sqrt(dm), 10.0), d_out = fmax(d2d - d_in, 1.0);
            const double pl_los = c38_los_prob((C38Scenario)c->scenario, d_out, c->h_ut);
            const int los = em3d_rng_u01(&g) < pl_los;
            em3d_rng_gauss2(&g, &z0, &z1);
            const double sf = c->shadow ? c38_shadow_std_db((C38Scenario)c->scenario, los) * z0 : 0.0;
            const double pl = c38_pathloss_db((C38Scenario)c->scenario, &lk, d2d, los);
            const size_t ix = (size_t)u * ns + t;
            r->d2d_m[ix] = d2d; r->los[ix] = los; r->sf_db[ix] = sf;
            const double th = 90.0 + r2d(atan2(c->h_bs - c->h_ut, d2d)), az = r2d(atan2(dy, dx));
            for (int k = 0; k < 3; k++) {
                const int cell = 3 * t + k;
                const double gdb = nr_sls_antenna_db(c, th, az - (30.0 + 120.0 * k)) - pl - sf - o2i;
                r->gain_db[(size_t)u * nc + cell] = gdb;
                if (gdb > best) { best = gdb; bc = cell; }
            }
        }
        r->serving[u] = bc;
        r->rsrp_dbm[u] = c->p_tx_dbm + best;
        double i_mw = pow(10.0, N_dbm / 10.0);
        for (int cell = 0; cell < nc; cell++)
            if (cell != bc) i_mw += pow(10.0, (c->p_tx_dbm + r->gain_db[(size_t)u * nc + cell]) / 10.0);
        r->geo_sinr_db[u] = r->rsrp_dbm[u] - 10.0 * log10(i_mw);
    }
    r->sinr_p5 = nr_sls_percentile(r->geo_sinr_db, nu, 0.05);
    r->sinr_p50 = nr_sls_percentile(r->geo_sinr_db, nu, 0.50);
    r->sinr_p95 = nr_sls_percentile(r->geo_sinr_db, nu, 0.95);
    return 0;
}

/* 按 EESM 选 MCS: 有效 SINR(β_m) - offset ≥ thr10[m] 的最大 m */
static int pick_mcs(const double *est_db, int n, double offset, const double *thr) {
    for (int m = SLS_NMCS - 1; m > 0; m--)
        if (nr_sls_eesm_db(est_db, n, nr_sls_eesm_beta(m)) - offset >= thr[m]) return m;
    return 0;
}

int nr_sls_run(const NrSlsCfg *c, NrSlsResult *r) {
    if (nr_sls_drop(c, r)) return -1;
    if (c->n_tti < 1 || c->n_sb < 1 || c->n_sb > c->n_prb || c->n_sb > 64 || !(c->pf_tc >= 1) || c->cqi_delay < 0 ||
        c->cqi_delay > 16 || !(c->bler_target > 0 && c->bler_target < 1) || !(c->bler_slope_db > 0) || c->sched < 0 || c->sched > 2 ||
        c->tdl_model < 0 || c->tdl_model > 4 || !(c->ds_ns > 0) || c->speed_kmh < 0) { nr_sls_free(r); return -1; }
    const int nu = r->n_ue, nc = r->n_cell, nsb = c->n_sb, hist = c->cqi_delay + 1;
    r->thr_mbps = (double *)calloc((size_t)nu, sizeof(double));
    r->mean_mcs = (double *)calloc((size_t)nu, sizeof(double));
    r->bler = (double *)calloc((size_t)nu, sizeof(double));
    r->sched_frac = (double *)calloc((size_t)nu, sizeof(double));
    C38TdlFading *fd = c->fast_fading ? (C38TdlFading *)malloc(sizeof(C38TdlFading) * (size_t)nu) : NULL;
    double *sinr = (double *)malloc(sizeof(double) * (size_t)hist * nu * nsb);    /* 环形 [hist][nu][nsb] dB */
    double *ravg = (double *)malloc(sizeof(double) * nu);
    long *ntx = (long *)calloc((size_t)nu, sizeof(long)), *nnack = (long *)calloc((size_t)nu, sizeof(long));
    double *bits = (double *)calloc((size_t)nu, sizeof(double)), *mcs_sum = (double *)calloc((size_t)nu, sizeof(double));
    NrOlla *ol = (NrOlla *)malloc(sizeof(NrOlla) * nu);
    int *owner = (int *)malloc(sizeof(int) * nsb), *ues = (int *)malloc(sizeof(int) * nu), *cell_n = (int *)calloc((size_t)nc, sizeof(int));
    int *cell_ue = (int *)malloc(sizeof(int) * nu), *cell_off = (int *)malloc(sizeof(int) * (nc + 1));
    float hre[64], him[64];
    int rc = -1;
    if (!r->thr_mbps || !r->mean_mcs || !r->bler || !r->sched_frac || (c->fast_fading && !fd) || !sinr || !ravg || !ntx ||
        !nnack || !bits || !mcs_sum || !ol || !owner || !ues || !cell_n || !cell_ue || !cell_off) goto done;

    for (int u = 0; u < nu; u++) cell_n[r->serving[u]]++;
    cell_off[0] = 0;
    for (int k = 0; k < nc; k++) cell_off[k + 1] = cell_off[k] + cell_n[k];
    memset(cell_n, 0, sizeof(int) * nc);
    for (int u = 0; u < nu; u++) { int k = r->serving[u]; cell_ue[cell_off[k] + cell_n[k]++] = u; }

    const double T = 1e-3 * 15.0 / c->scs_khz, fd_hz = c->speed_kmh / 3.6 * c->fc_ghz * 1e9 / 299792458.0;
    const double sb_hz = (double)c->n_prb / nsb * 12.0 * c->scs_khz * 1e3;
    const double *thr = nr_olla_default_thr();
    for (int u = 0; u < nu; u++) {
        ravg[u] = 1.0;
        nr_olla_init(&ol[u], c->bler_target, 0.5);
        if (fd && c38_tdl_fading_init(&fd[u], (C38TdlModel)c->tdl_model, c->ds_ns, NAN, fd_hz, 16, 0.0,
                                      c->seed + 0x9E3779B97F4A7C15ULL * (uint64_t)(u + 1)) != 0) goto done;
    }
    int sb_prb[64];
    for (int k = 0; k < nsb; k++) sb_prb[k] = c->n_prb / nsb + (k == nsb - 1 ? c->n_prb % nsb : 0);
    Em3dRng g = { c->seed ^ 0x7710ULL };
    for (int t = 0; t < c->n_tti; t++) {
        double *now = sinr + (size_t)(t % hist) * nu * nsb;
        for (int u = 0; u < nu; u++) {
            if (fd) c38_tdl_fading_cfr(&fd[u], t * T, nsb, sb_hz, hre, him);
            for (int k = 0; k < nsb; k++) {
                double h2 = fd ? (double)hre[k] * hre[k] + (double)him[k] * him[k] : 1.0;
                now[(size_t)u * nsb + k] = r->geo_sinr_db[u] + 10.0 * log10(fmax(h2, 1e-12));
            }
        }
        const double *est = sinr + (size_t)((t >= c->cqi_delay ? t - c->cqi_delay : 0) % hist) * nu * nsb;
        for (int cell = 0; cell < nc; cell++) {
            const int n_in = cell_off[cell + 1] - cell_off[cell];
            const int *list = cell_ue + cell_off[cell];
            if (n_in == 0) continue;
            for (int k = 0; k < nsb; k++) {
                int best = list[(t * nsb + k) % n_in];
                if (c->sched != NR_SCHED_RR) {
                    double bm = -INFINITY;
                    for (int i = 0; i < n_in; i++) {
                        const int u = list[i];
                        const double e = est[(size_t)u * nsb + k];
                        const double m = c->sched == NR_SCHED_PF ? log2(1.0 + pow(10.0, e / 10.0)) / ravg[u] : e;
                        if (m > bm) { bm = m; best = u; }
                    }
                }
                owner[k] = best;
            }
            for (int i = 0; i < n_in; i++) {
                const int u = list[i];
                double e_db[64], a_db[64];
                int n = 0, prb = 0;
                for (int k = 0; k < nsb; k++)
                    if (owner[k] == u) { e_db[n] = est[(size_t)u * nsb + k]; a_db[n] = now[(size_t)u * nsb + k]; prb += sb_prb[k]; n++; }
                double got = 0.0;
                if (n > 0) {
                    const int m = pick_mcs(e_db, n, c->olla ? ol[u].offset_db : 0.0, thr);
                    const double eff = nr_sls_eesm_db(a_db, n, nr_sls_eesm_beta(m));
                    const double bl = 1.0 / (1.0 + exp((eff - thr[m]) / c->bler_slope_db + log(9.0)));
                    const int ack = em3d_rng_u01(&g) >= bl;
                    int qm = 2; double rate = 0.1;
                    nr_mcs_lookup(0, m, &qm, &rate);   /* 0 = 38.214 表 5.1.3.1-1 (64QAM) */
                    if (ack) got = nr_tbs(prb, 12, 12, 0, qm, rate, 1);
                    if (c->olla) nr_olla_update(&ol[u], ack);
                    ntx[u]++; nnack[u] += !ack; mcs_sum[u] += m;
                }
                bits[u] += got;
                ravg[u] = (1.0 - 1.0 / c->pf_tc) * ravg[u] + got / c->pf_tc;
            }
        }
    }
    {
        const double dur = c->n_tti * T, bw = (double)c->n_prb * 12.0 * c->scs_khz * 1e3;
        double tot = 0, mtot = 0; long tx = 0, nk = 0;
        for (int u = 0; u < nu; u++) {
            r->thr_mbps[u] = bits[u] / dur / 1e6;
            r->mean_mcs[u] = ntx[u] ? mcs_sum[u] / ntx[u] : NAN;
            r->bler[u] = ntx[u] ? (double)nnack[u] / ntx[u] : NAN;
            r->sched_frac[u] = (double)ntx[u] / c->n_tti;
            tot += r->thr_mbps[u]; mtot += mcs_sum[u]; tx += ntx[u]; nk += nnack[u];
        }
        r->cell_thr_mbps = tot / nc;
        r->thr_p5_mbps = nr_sls_percentile(r->thr_mbps, nu, 0.05);
        r->thr_p50_mbps = nr_sls_percentile(r->thr_mbps, nu, 0.50);
        r->se_cell = r->cell_thr_mbps * 1e6 / bw;
        r->se_edge = r->thr_p5_mbps * 1e6 / bw;
        r->jain = nr_sls_jain(r->thr_mbps, nu);
        r->bler_avg = tx ? (double)nk / tx : NAN;
        r->mcs_avg = tx ? mtot / tx : NAN;
    }
    rc = 0;
done:
    free(fd); free(sinr); free(ravg); free(ntx); free(nnack); free(bits); free(mcs_sum); free(ol);
    free(owner); free(ues); free(cell_n); free(cell_ue); free(cell_off);
    if (rc) nr_sls_free(r);
    return rc;
}

int nr_sls_tilt_sweep(const NrSlsCfg *c, double t0, double t1, double dt, int obj, double *out, int cap, double *best) {
    if (!c || !(dt > 0) || t1 < t0 || obj < 0 || obj > 2) return -1;
    int n = 0;
    double bv = -INFINITY;
    for (double t = t0; t <= t1 + 1e-9 && n < cap; t += dt) {
        NrSlsCfg x = *c;
        x.tilt_deg = t;
        NrSlsResult r;
        if ((obj == 2 ? nr_sls_drop(&x, &r) : nr_sls_run(&x, &r)) != 0) return -1;
        double e = obj == 2 ? r.sinr_p5 : r.thr_p5_mbps, m = obj == 2 ? r.sinr_p50 : r.cell_thr_mbps;
        out[3 * n] = t; out[3 * n + 1] = e; out[3 * n + 2] = m;
        double v = obj == 1 ? m : e;
        if (v > bv) { bv = v; if (best) *best = t; }
        nr_sls_free(&r);
        n++;
    }
    return n;
}
