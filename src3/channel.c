/* 多径信道统计: CIR / RMS 时延扩展 / K 因子 / 角度扩展 / 相干带宽。
   纯函数, 不分配内存, 不依赖 GL, 空输入一律安全返回。

   功率口径: PathRec.amp_db 是相对 1W 的径功率 (不含天线增益与发射功率),
   PathList.total_dbm 是含链路预算的总功率。二者之差即 dBm 偏置 ref, 所有
   dBm 输出 (strongest / CIR / PAS) 统一加 ref, 因此分箱功率的线性和恒等于
   total_dbm 对应的线性总功率。

   约定 (与 rt3 的 NAN = 无信号一致):
   - 空箱功率 = NAN;
   - 只有一条径时 K 因子 = 99 dB (哨兵大值, 避免 inf 污染 UI);
   - RMS 时延扩展为 0 时相干带宽 = INFINITY;
   - 无有效径时 npath=0, 各 dBm/带宽字段 = NAN, 时延与角度扩展 = 0。 */
#include "channel.h"
#include <math.h>
#include <string.h>

#define K_SINGLE_DB 99.0f

static int path_ok(const PathRec *q) {
    return isfinite(q->amp_db) && isfinite(q->tau_ns);
}

static double path_power(const PathRec *q) {
    return pow(10.0, (double)q->amp_db / 10.0);
}

static double sum_power(const PathList *pl) {
    double s = 0.0;
    for (int i = 0; i < pl->n; i++)
        if (path_ok(&pl->p[i])) s += path_power(&pl->p[i]);
    return s;
}

/* dBm 偏置: 由 PathList 给出的总功率反推链路预算 (增益 + 发射功率) */
static double dbm_ref(const PathList *pl, double sum) {
    if (!(sum > 0.0)) return 0.0;
    double t = (double)pl->total_dbm;
    if (!isfinite(t)) return 0.0;
    return t - 10.0 * log10(sum);
}

/* 首径时延 = 最小绝对时延 */
static double first_tau(const PathList *pl, int *nv) {
    double t0 = 1e300;
    int n = 0;
    for (int i = 0; i < pl->n; i++) {
        if (!path_ok(&pl->p[i])) continue;
        n++;
        if ((double)pl->p[i].tau_ns < t0) t0 = (double)pl->p[i].tau_ns;
    }
    *nv = n;
    return n ? t0 : 0.0;
}

/* 环绕到 [-pi, pi) */
static double wrap_pi(double a) {
    double r = fmod(a + PI3, 2.0 * PI3);
    if (r < 0.0) r += 2.0 * PI3;
    return r - PI3;
}

void chan_stats(const PathList *pl, ChanStats *out) {
    if (!out) return;
    memset(out, 0, sizeof *out);
    out->total_dbm     = NAN;
    out->strongest_dbm = NAN;
    out->k_factor_db   = NAN;
    out->coh_bw_mhz    = NAN;
    if (!pl || !pl->p || pl->n <= 0) return;

    int nv = 0;
    double t0 = first_tau(pl, &nv);
    if (!nv) return;

    double sp = 0.0, se = 0.0, se2 = 0.0, emax = 0.0, pmax = 0.0;
    double sx = 0.0, sy = 0.0;
    for (int i = 0; i < pl->n; i++) {
        const PathRec *q = &pl->p[i];
        if (!path_ok(q)) continue;
        double p = path_power(q);
        double e = (double)q->tau_ns - t0;
        sp  += p;
        se  += p * e;
        se2 += p * e * e;
        if (e > emax) emax = e;
        if (p > pmax) pmax = p;
        double a = isfinite(q->aoa_az) ? (double)q->aoa_az : 0.0;
        sx += p * cos(a);
        sy += p * sin(a);
    }
    if (!(sp > 0.0)) return;

    double mean = se / sp;
    double var  = se2 / sp - mean * mean;
    if (var < 0.0) var = 0.0;
    double rms = sqrt(var);

    out->npath          = nv;
    out->mean_excess_ns = (float)mean;
    out->rms_delay_ns   = (float)rms;
    out->max_excess_ns  = (float)emax;

    double ref = dbm_ref(pl, sp);
    out->total_dbm     = (float)(10.0 * log10(sp) + ref);
    out->strongest_dbm = (float)(10.0 * log10(pmax) + ref);

    double rest = sp - pmax;
    out->k_factor_db = (nv == 1 || !(rest > 0.0))
                     ? K_SINGLE_DB : (float)(10.0 * log10(pmax / rest));

    /* 方位角是循环量: 先用功率加权单位向量合成求平均方位, 再把偏差环绕到
       [-pi,pi) 后求功率加权 RMS (等价于圆统计的 RMS 角扩展)。 */
    double mu = atan2(sy, sx), sa = 0.0;
    for (int i = 0; i < pl->n; i++) {
        const PathRec *q = &pl->p[i];
        if (!path_ok(q)) continue;
        double a = isfinite(q->aoa_az) ? (double)q->aoa_az : 0.0;
        double dv = wrap_pi(a - mu);
        sa += path_power(q) * dv * dv;
    }
    out->ang_spread_deg = (float)(sqrt(sa / sp) * (180.0 / PI3));

    /* 相干带宽 ≈ 1/(5*sigma_tau), sigma_tau 用秒, 结果转 MHz */
    out->coh_bw_mhz = rms > 0.0 ? (float)(1.0 / (5.0 * rms * 1e-9) / 1e6) : INFINITY;
}

int chan_cir_bins(const PathList *pl, float bin_ns, float *tau, float *pdb, int maxbin) {
    if (!pl || !pl->p || pl->n <= 0 || !tau || !pdb || maxbin <= 0) return 0;
    int nv = 0;
    double t0 = first_tau(pl, &nv);
    if (!nv) return 0;

    double emax = 0.0;
    for (int i = 0; i < pl->n; i++) {
        if (!path_ok(&pl->p[i])) continue;
        double e = (double)pl->p[i].tau_ns - t0;
        if (e > emax) emax = e;
    }
    double bw = (double)bin_ns;
    if (!(bw > 0.0)) {
        bw = emax / 32.0;
        if (bw < 1.0) bw = 1.0;
    }
    int nb = (int)(emax / bw) + 1;
    if (nb < 1) nb = 1;
    if (nb > maxbin) nb = maxbin;

    double sp = sum_power(pl);
    if (!(sp > 0.0)) return 0;
    double ref = dbm_ref(pl, sp);

    for (int j = 0; j < nb; j++) {
        double s = 0.0;
        for (int i = 0; i < pl->n; i++) {
            const PathRec *q = &pl->p[i];
            if (!path_ok(q)) continue;
            double e = (double)q->tau_ns - t0;
            int b = (int)(e / bw);
            if (b < 0) b = 0;
            if (b >= nb) b = nb - 1;   /* 箱数被 maxbin 截断时并入末箱, 功率守恒 */
            if (b == j) s += path_power(q);
        }
        tau[j] = (float)(t0 + ((double)j + 0.5) * bw);
        pdb[j] = s > 0.0 ? (float)(10.0 * log10(s) + ref) : NAN;
    }
    return nb;
}

int chan_pas_bins(const PathList *pl, float *ang, float *pdb, int maxbin) {
    if (!pl || !pl->p || pl->n <= 0 || !ang || !pdb || maxbin <= 0) return 0;
    int nv = 0;
    first_tau(pl, &nv);
    if (!nv) return 0;
    double sp = sum_power(pl);
    if (!(sp > 0.0)) return 0;

    int nb = maxbin > 360 ? 360 : maxbin;
    double ref = dbm_ref(pl, sp);
    double w = 360.0 / (double)nb;

    for (int j = 0; j < nb; j++) {
        double s = 0.0;
        for (int i = 0; i < pl->n; i++) {
            const PathRec *q = &pl->p[i];
            if (!path_ok(q)) continue;
            double a = isfinite(q->aoa_az) ? (double)q->aoa_az * (180.0 / PI3) : 0.0;
            a = fmod(a, 360.0);
            if (a < 0.0) a += 360.0;
            int b = (int)(a / w);
            if (b < 0) b = 0;
            if (b >= nb) b = nb - 1;
            if (b == j) s += path_power(q);
        }
        ang[j] = (float)(((double)j + 0.5) * w);
        pdb[j] = s > 0.0 ? (float)(10.0 * log10(s) + ref) : NAN;
    }
    return nb;
}