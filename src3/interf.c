/* 多发射机同频干扰与 SINR 合成。
   每个 site 独立做一次射线追踪, 得到该 site 在全部接收点上的接收功率,
   再逐点在功率域合成: SINR = P_best / (Σ_{i≠best} P_i + N)。

   注意 rt3 只有 route (线段采样) / grid (规则网格) 两种接收点设置方式, 无法
   直接喂入任意点集。rt3_rx() 返回的 Rx3 是 rt3.h 中的公开结构, 因此先用
   route 分配容量, 再把 pt 逐点覆盖为传入 rx 的几何 —— 这样每个 site 的接收
   点与调用方给出的点集逐点一致 (rt3_run 的 dist/AABB 均从 pt 重算)。 */
#include "interf.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define IF_NRAYS      6000
#define IF_MAX_REF    3
#define IF_MAX_TRANS  2
#define IF_THRESH_DB  (-70.0f)

float interf_noise_dbm(const InterfCfg *cfg)
{
    if (!cfg) return NAN;
    double bw = (double)cfg->bw_mhz;
    if (!isfinite(bw) || !(bw > 0.0)) return NAN;
    if (!isfinite((double)cfg->noise_fig_db)) return NAN;
    return (float)(-174.0 + 10.0 * log10(bw * 1e6) + (double)cfg->noise_fig_db);
}

/* 百分位: 线性插值 (等价 Excel PERCENTILE.INC / numpy 默认), a 已升序。 */
static float pct_lin(const float *a, int n, double p)
{
    if (n <= 0) return NAN;
    if (n == 1) return a[0];
    double x = p * 0.01 * (double)(n - 1);
    int i = (int)floor(x);
    if (i >= n - 1) return a[n - 1];
    double f = x - (double)i;
    return (float)((double)a[i] + ((double)a[i + 1] - (double)a[i]) * f);
}

static int cmp_f32(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

/* 单 site 一次完整追踪, 结果写入 dst[n]。失败返回 0, 内部自清理。 */
static int run_site(const Scene *sc, const TxSite *site, const Rx3 *rx, int n, float *dst)
{
    Rt3Cfg c;
    memset(&c, 0, sizeof c);
    c.tx         = site->pos;
    c.freq_ghz   = site->freq_ghz;
    c.tx_dbm     = site->tx_dbm;
    c.tx_gain    = site->tx_gain;
    c.rx_gain    = 0.0f;
    c.nrays      = IF_NRAYS;
    c.max_ref    = IF_MAX_REF;
    c.max_trans  = IF_MAX_TRANS;
    c.pol        = 0;
    c.coherent   = 0;
    c.capture    = 1.0f;
    c.thresh_db  = IF_THRESH_DB;
    c.rx_h       = rx->pt[0].z;
    c.diffraction = 1;

    Rt3 *r = rt3_create(sc, &c);
    if (!r) return 0;

    /* route 钳制 nsample >= 2, 单点情形先按 2 分配再把 n 改回来 */
    rt3_rx_route(r, v3(0, 0, 0), v3(0, 0, 0), n < 2 ? 2 : n);
    Rx3 *g = rt3_rx(r);
    if (!g || g->n < 1 || !g->pt) { rt3_destroy(r); return 0; }
    g->n = n;
    memcpy(g->pt, rx->pt, (size_t)n * sizeof(V3));

    rt3_run(r, NULL);
    Rx3 *res = rt3_rx(r);
    if (!res || !res->prx) { rt3_destroy(r); return 0; }
    memcpy(dst, res->prx, (size_t)n * sizeof(float));
    rt3_destroy(r);
    return 1;
}

int interf_compute(const Scene *sc, const TxSite *sites, int nsites,
                   const Rx3 *rx, const InterfCfg *cfg, InterfResult *out)
{
    if (!sc || !sites || !rx || !cfg || !out) return 1;
    if (nsites <= 0 || rx->n <= 0 || !rx->pt) return 1;

    float noise = interf_noise_dbm(cfg);
    if (!isfinite(noise)) return 2;
    for (int s = 0; s < nsites; s++)
        if (!isfinite((double)sites[s].freq_ghz) || !(sites[s].freq_ghz > 0.0f)) return 3;

    int n = rx->n;
    size_t total = (size_t)nsites * (size_t)n;
    float *all = NULL, *valid = NULL;
    int ok = 0;
    double se_sum = 0.0, sinr_sum = 0.0;
    int nvalid = 0, cov = 0;

    out->sinr_db      = (float *)malloc((size_t)n * sizeof(float));
    out->se           = (float *)malloc((size_t)n * sizeof(float));
    out->server       = (int *)malloc((size_t)n * sizeof(int));
    out->prx_best_dbm = (float *)malloc((size_t)n * sizeof(float));
    all   = (float *)malloc(total * sizeof(float));
    valid = (float *)malloc((size_t)n * sizeof(float));
    if (!out->sinr_db || !out->se || !out->server || !out->prx_best_dbm || !all || !valid)
        goto done;

    for (int s = 0; s < nsites; s++)
        if (!run_site(sc, &sites[s], rx, n, all + (size_t)s * (size_t)n))
            goto done;

    {
        double nlin = pow(10.0, (double)noise / 10.0);   /* mW, 与 prx 同口径 */
        for (int k = 0; k < n; k++) {
            double sum = 0.0, best = -1.0;
            int bi = -1;
            for (int s = 0; s < nsites; s++) {
                float p = all[(size_t)s * (size_t)n + k];
                if (!isfinite(p)) continue;
                double lin = pow(10.0, (double)p / 10.0);
                sum += lin;
                if (lin > best) { best = lin; bi = s; }
            }
            if (bi < 0) {
                out->sinr_db[k]      = NAN;
                out->se[k]           = NAN;
                out->server[k]       = -1;
                out->prx_best_dbm[k] = NAN;
                continue;
            }
            double inter = sum - best;      /* 其余 site 的线性功率和 */
            if (inter < 0.0) inter = 0.0;
            double sinr = best / (inter + nlin);
            out->sinr_db[k]      = (float)(10.0 * log10(sinr));
            out->se[k]           = (float)log2(1.0 + sinr);
            out->server[k]       = bi;
            out->prx_best_dbm[k] = all[(size_t)bi * (size_t)n + k];
            sinr_sum += sinr;
            se_sum   += (double)out->se[k];
            valid[nvalid++] = out->sinr_db[k];
        }
    }

    out->n         = n;
    out->noise_dbm = noise;
    out->nvalid    = nvalid;
    for (int k = 0; k < n; k++)
        if (out->sinr_db[k] >= cfg->sinr_thresh_db) cov++;   /* NAN 比较恒假 */
    out->coverage = (float)((double)cov / (double)n);

    if (nvalid > 0) {
        qsort(valid, (size_t)nvalid, sizeof(float), cmp_f32);
        out->sinr_mean = (float)(10.0 * log10(sinr_sum / (double)nvalid));
        out->se_mean   = (float)(se_sum / (double)nvalid);
        out->sinr_p5   = pct_lin(valid, nvalid, 5.0);
        out->sinr_p50  = pct_lin(valid, nvalid, 50.0);
        out->sinr_p95  = pct_lin(valid, nvalid, 95.0);
    } else {
        out->sinr_mean = NAN;
        out->se_mean   = NAN;
        out->sinr_p5   = NAN;
        out->sinr_p50  = NAN;
        out->sinr_p95  = NAN;
    }
    ok = 1;

done:
    free(all);
    free(valid);
    if (!ok) {
        free(out->sinr_db); free(out->se); free(out->server); free(out->prx_best_dbm);
        memset(out, 0, sizeof *out);
        return 4;
    }
    return 0;
}

void interf_free(InterfResult *r)
{
    if (!r) return;
    free(r->sinr_db);
    free(r->se);
    free(r->server);
    free(r->prx_best_dbm);
    memset(r, 0, sizeof *r);
}
