/* interf.c — 多小区同频干扰与 SINR 覆盖分析 (重构版: 可配置射线参数 + 无 Hack 接收点 API) */
#include "em3d/interf.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

float interf_noise_dbm(const InterfCfg *cfg) {
    if (!cfg || !isfinite(cfg->bw_mhz) || cfg->bw_mhz <= 0.0f || !isfinite(cfg->noise_fig_db))
        return NAN;
    return (float)(-174.0 + 10.0 * log10((double)cfg->bw_mhz * 1e6) + (double)cfg->noise_fig_db);
}

static int cmp_float(const void *a, const void *b) {
    float fa = *(const float *)a, fb = *(const float *)b;
    return (fa > fb) - (fa < fb);
}

int interf_compute(const Scene *sc, const TxSite *sites, int nsites,
                   const Rx3 *rx, const InterfCfg *cfg, InterfResult *out) {
    if (!sc || !sites || nsites <= 0 || !rx || rx->n <= 0 || !cfg || !out) return -1;
    memset(out, 0, sizeof(*out));
    float noise_dbm = interf_noise_dbm(cfg);
    if (!isfinite(noise_dbm)) return -1;

    int n = rx->n;
    double *p_max = (double *)calloc((size_t)n, sizeof(double));
    double *p_sum = (double *)calloc((size_t)n, sizeof(double));
    int    *srv   = (int *)malloc((size_t)n * sizeof(int));
    if (!p_max || !p_sum || !srv) {
        free(p_max); free(p_sum); free(srv);
        return -1;
    }
    for (int i = 0; i < n; i++) srv[i] = -1;

    int nrays     = cfg->nrays > 0 ? cfg->nrays : 6000;
    int max_ref   = cfg->max_ref > 0 ? cfg->max_ref : 3;
    int max_trans = cfg->max_trans > 0 ? cfg->max_trans : 2;
    int diff_on   = cfg->diffraction >= 0 ? cfg->diffraction : 1;

    for (int s = 0; s < nsites; s++) {
        Rt3Cfg rc;
        memset(&rc, 0, sizeof(rc));
        rc.tx = sites[s].pos;
        rc.freq_ghz = sites[s].freq_ghz > 0.0f ? sites[s].freq_ghz : 3.5f;
        rc.tx_dbm = sites[s].tx_dbm;
        rc.tx_gain = sites[s].tx_gain;
        rc.rx_gain = 0.0f;
        rc.nrays = nrays;
        rc.max_ref = max_ref;
        rc.max_trans = max_trans;
        rc.pol = 0;
        rc.coherent = 0;
        rc.capture = 1.0f;
        rc.thresh_db = -60.0f;
        rc.rx_h = rx->pt[0].z;
        rc.diffraction = diff_on;

        Rt3 *rt = rt3_create(sc, &rc);
        if (!rt) continue;
        rt3_rx_points(rt, rx->pt, n);
        rt3_run(rt, NULL);
        const Rx3 *rr = rt3_rx(rt);
        for (int i = 0; i < n; i++) {
            if (!isfinite(rr->prx[i])) continue;
            double pmw = pow(10.0, (double)rr->prx[i] / 10.0);
            p_sum[i] += pmw;
            if (pmw > p_max[i]) {
                p_max[i] = pmw;
                srv[i] = s;
            }
        }
        rt3_destroy(rt);
    }

    out->sinr_db      = (float *)malloc((size_t)n * sizeof(float));
    out->se           = (float *)malloc((size_t)n * sizeof(float));
    out->server       = srv;
    out->prx_best_dbm = (float *)malloc((size_t)n * sizeof(float));
    float *valid_sinr = (float *)malloc((size_t)n * sizeof(float));
    if (!out->sinr_db || !out->se || !out->prx_best_dbm || !valid_sinr) {
        free(p_max); free(p_sum); free(valid_sinr);
        interf_free(out);
        return -1;
    }

    out->n = n;
    out->noise_dbm = noise_dbm;
    double n_mw = pow(10.0, (double)noise_dbm / 10.0);
    double sinr_lin_sum = 0.0, se_sum = 0.0;
    int nvalid = 0, ncov = 0;

    for (int i = 0; i < n; i++) {
        if (srv[i] < 0 || p_max[i] <= 0.0) {
            out->sinr_db[i] = NAN;
            out->se[i] = NAN;
            out->prx_best_dbm[i] = NAN;
            continue;
        }
        double interf_mw = p_sum[i] - p_max[i];
        if (interf_mw < 0.0) interf_mw = 0.0;
        double sinr_lin = p_max[i] / (interf_mw + n_mw);
        float sdb = (float)(10.0 * log10(sinr_lin));
        float se  = (float)log2(1.0 + sinr_lin);
        out->sinr_db[i] = sdb;
        out->se[i] = se;
        out->prx_best_dbm[i] = (float)(10.0 * log10(p_max[i]));
        valid_sinr[nvalid++] = sdb;
        sinr_lin_sum += sinr_lin;
        se_sum += se;
        if (sdb >= cfg->sinr_thresh_db) ncov++;
    }

    out->nvalid = nvalid;
    out->coverage = n > 0 ? (float)ncov / (float)n : 0.0f;
    if (nvalid > 0) {
        qsort(valid_sinr, (size_t)nvalid, sizeof(float), cmp_float);
        out->sinr_mean = (float)(10.0 * log10(sinr_lin_sum / (double)nvalid));
        out->se_mean   = (float)(se_sum / (double)nvalid);
        out->sinr_p5   = valid_sinr[(int)(0.05 * (nvalid - 1))];
        out->sinr_p50  = valid_sinr[(int)(0.50 * (nvalid - 1))];
        out->sinr_p95  = valid_sinr[(int)(0.95 * (nvalid - 1))];
    } else {
        out->sinr_mean = out->se_mean = out->sinr_p5 = out->sinr_p50 = out->sinr_p95 = NAN;
    }

    free(p_max); free(p_sum); free(valid_sinr);
    return 0;
}

void interf_free(InterfResult *r) {
    if (!r) return;
    free(r->sinr_db);
    free(r->se);
    free(r->server);
    free(r->prx_best_dbm);
    memset(r, 0, sizeof(*r));
}
