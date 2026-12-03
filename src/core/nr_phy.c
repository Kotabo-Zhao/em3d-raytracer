/* nr_phy.c — 3GPP TS 38.211/212/214 5G NR PDSCH + 融合基带 接收机算法实验室 */
#include "em3d/nr_phy.h"
#include "em3d/platform.h"
#include "em3d/channel.h"
#include "em3d/rawce.h"
#include "em3d/ne_engine.h"
#include "em3d/mimo_rx.h"
#include "em3d/pdcch_rx.h"
#include "em3d/nrldpc.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

/* 3GPP TS 38.214 Table 5.1.3.1-1 (64QAM, MCS 0..28) */
static const int MCS_T1_QM[29] = {
    2,2,2,2,2,2,2,2,2,2,
    4,4,4,4,4,4,4,
    6,6,6,6,6,6,6,6,6,6,6,6
};
static const int MCS_T1_R1024[29] = {
    120,157,193,251,308,379,449,526,602,679,
    340,378,434,490,553,616,658,
    438,466,517,567,616,666,719,772,822,873,910,948
};

/* 3GPP TS 38.214 Table 5.1.3.1-2 (256QAM, MCS 0..27) */
static const int MCS_T2_QM[28] = {
    2,2,2,2,2,
    4,4,4,4,4,4,
    6,6,6,6,6,6,6,6,6,
    8,8,8,8,8,8,8,8
};
static const int MCS_T2_R1024[28] = {
    120,193,308,449,602,
    378,434,490,553,616,658,
    466,517,567,616,666,719,772,822,873,
    682,711,754,797,841,885,916,948 /* 682.5 取整 682 */
};

/* 3GPP TS 38.214 Table 5.1.3.2-1 (TBS <= 3824 查表, 93 项) */
static const int TBS_TABLE[93] = {
    24,32,40,48,56,64,72,80,88,96,104,112,120,128,136,144,152,160,168,176,184,192,208,224,240,
    256,272,288,304,320,336,352,368,384,408,432,456,480,504,528,552,576,608,640,672,704,736,768,
    808,848,888,928,984,1032,1064,1128,1160,1192,1224,1256,1288,1320,1352,1416,1480,1544,1608,
    1672,1736,1800,1864,1928,2024,2088,2152,2216,2280,2408,2472,2536,2600,2664,2728,2792,2856,
    2976,3104,3240,3368,3496,3624,3752,3824
};


/* ==================== 高速 Radix-2 Cooley-Tukey FFT 与 LDPC 图缓存 ==================== */
static void fft128_radix2(double *re, double *im, int inverse) {
    static int tw_init = 0;
    static double tw_c[64], tw_s[64];
    if (!tw_init) {
        for (int k = 0; k < 64; k++) {
            double ang = -2.0 * 3.141592653589793 * (double)k / 128.0;
            tw_c[k] = cos(ang);
            tw_s[k] = sin(ang);
        }
        tw_init = 1;
    }
    /* 位反转重排 */
    for (int i = 1, j = 0; i < 128; i++) {
        int bit = 64;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            double tr = re[i]; re[i] = re[j]; re[j] = tr;
            double ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    double sign = inverse ? -1.0 : 1.0;
    for (int len = 2; len <= 128; len <<= 1) {
        int half = len >> 1;
        int step = 128 / len;
        for (int i = 0; i < 128; i += len) {
            for (int k = 0; k < half; k++) {
                double wr = tw_c[k * step];
                double wi = sign * tw_s[k * step];
                double vr = re[i + k + half] * wr - im[i + k + half] * wi;
                double vi = re[i + k + half] * wi + im[i + k + half] * wr;
                re[i + k + half] = re[i + k] - vr;
                im[i + k + half] = im[i + k] - vi;
                re[i + k] += vr;
                im[i + k] += vi;
            }
        }
    }
}

/* 4 槽 LDPC 图结构缓存: 消除交互拖动与多轮仿真时重复构造 H 校验逆矩阵的开销 */
typedef struct {
    int bg, iLS, zc;
    NrLdpc *g;
} LdpcCacheSlot;
static LdpcCacheSlot g_ldpc_cache[4];
static int g_ldpc_cache_next = 0;

static NrLdpc *nrldpc_get_cached(int bg, int iLS, int zc) {
    for (int i = 0; i < 4; i++) {
        if (g_ldpc_cache[i].g && g_ldpc_cache[i].bg == bg &&
            g_ldpc_cache[i].iLS == iLS && g_ldpc_cache[i].zc == zc) {
            return g_ldpc_cache[i].g;
        }
    }
    NrLdpc *g = nrldpc_create(bg, iLS, zc);
    if (!g) return NULL;
    int slot = g_ldpc_cache_next++ & 3;
    if (g_ldpc_cache[slot].g) nrldpc_destroy(g_ldpc_cache[slot].g);
    g_ldpc_cache[slot].bg = bg;
    g_ldpc_cache[slot].iLS = iLS;
    g_ldpc_cache[slot].zc = zc;
    g_ldpc_cache[slot].g = g;
    return g;
}

void nr_default_cfg(NrCfg *cfg) {
    if (!cfg) return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->mcs_table     = 0;
    cfg->mcs           = 14;
    cfg->n_prb         = 12;
    cfg->n_sym         = 12;
    cfg->n_dmrs_prb    = 6;
    cfg->scs_khz       = 30.0;
    cfg->n_rx          = 1;
    cfg->n_layers      = 1;
    cfg->n_id          = 100;
    cfg->rv            = 0;
    cfg->snr_db        = 10.0;
    cfg->interf_inr_db = -100.0;
    cfg->interf_aoa_rad= 0.7;
    cfg->interf_rb_start = -1;
    cfg->interf_rb_count = 0;
    cfg->ce_mode       = NR_CE_LMMSE;
    cfg->ne_mode       = NR_NE_NR_BB;
    cfg->eq_mode       = MIMO_ALG_MMSE;
    cfg->mrc_en        = 0;
    cfg->rawce_fixed   = 0;
    cfg->llr_s8_3      = 0;
    cfg->remove_tau0   = 1;
    cfg->harq_mode     = NR_HARQ_NONE;
    cfg->max_retx      = 1;
    cfg->ldpc_max_iter = 25;
    cfg->ldpc_offset   = 0.5f;
    cfg->ldpc_q_bits   = 0;
    cfg->ldpc_q_frac   = 2;
    cfg->ue_speed_kmh  = 30.0;
    cfg->cfo_hz        = 180.0;
    cfg->cfo_comp_en   = 1;
    cfg->sto_samples   = 0.0;
    cfg->sto_comp_en   = 1;
    cfg->adc_bits      = 12;
    cfg->pmi_precoding_en = 0;
    cfg->seed          = 20261201ULL;
}

int nr_mcs_lookup(int table, int mcs, int *qm_out, double *rate_out) {
    if (table == 0) {
        if (mcs < 0 || mcs >= 29) return -1;
        if (qm_out) *qm_out = MCS_T1_QM[mcs];
        if (rate_out) *rate_out = (double)MCS_T1_R1024[mcs] / 1024.0;
        return 0;
    } else if (table == 1) {
        if (mcs < 0 || mcs >= 28) return -1;
        if (qm_out) *qm_out = MCS_T2_QM[mcs];
        if (rate_out) *rate_out = (mcs == 20 ? 682.5 : (double)MCS_T2_R1024[mcs]) / 1024.0;
        return 0;
    }
    return -1;
}

int nr_tbs(int n_prb, int n_sym, int n_dmrs_prb, int x_overhead,
           int qm, double rate, int n_layers) {
    if (n_prb <= 0 || n_sym <= 0 || qm <= 0 || rate <= 0.0 || n_layers <= 0) return 0;
    int nre_p = 12 * n_sym - n_dmrs_prb - x_overhead;
    if (nre_p < 1) nre_p = 1;
    if (nre_p > 156) nre_p = 156;
    double n_info = (double)(nre_p * n_prb) * rate * (double)qm * (double)n_layers;
    if (n_info <= 3824.0) {
        int n = (int)floor(log2(n_info)) - 6;
        if (n < 3) n = 3;
        int q = 1 << n;
        int n_info_p = q * (int)floor(n_info / (double)q);
        if (n_info_p < 24) n_info_p = 24;
        for (int i = 0; i < 93; i++) {
            if (TBS_TABLE[i] >= n_info_p) return TBS_TABLE[i];
        }
        return 3824;
    }
    /* TS 38.214 §5.1.3.2 Step 4 (修复原版漏掉 max(3840) 与 8C 对齐分支!) */
    int n = (int)floor(log2(n_info - 24.0)) - 5;
    if (n < 0) n = 0;
    double q = ldexp(1.0, n);
    /* round half away from zero per 3GPP tie-breaking */
    double n_info_p = q * floor((n_info - 24.0) / q + 0.5);
    if (n_info_p < 3840.0) n_info_p = 3840.0;

    if (rate <= 0.25) {
        int C = (int)ceil((n_info_p + 24.0) / 3816.0);
        return 8 * C * (int)ceil((n_info_p + 24.0) / (8.0 * C)) - 24;
    } else if (n_info_p > 8424.0) {
        int C = (int)ceil((n_info_p + 24.0) / 8424.0);
        return 8 * C * (int)ceil((n_info_p + 24.0) / (8.0 * C)) - 24;
    } else {
        return 8 * (int)ceil((n_info_p + 24.0) / 8.0) - 24;
    }
}

int nr_pick_bg(int tbs_a, double rate) {
    /* 3GPP TS 38.212 §7.2.2: 严格使用加 CRC 前的 A = TBS (而非 B!) */
    if (tbs_a <= 292) return 2;
    if (tbs_a <= 3824 && rate <= 0.67) return 2;
    if (rate <= 0.25) return 2;
    return 1;
}

static uint32_t crc_calc(const uint8_t *bits, int n, uint32_t poly, int L) {
    uint32_t reg = 0;
    uint32_t top = 1u << (L - 1);
    uint32_t mask = (L == 32) ? 0xFFFFFFFFu : ((1u << L) - 1u);
    for (int i = 0; i < n; i++) {
        uint32_t fb = ((reg & top) ? 1u : 0u) ^ (bits[i] & 1u);
        reg = (reg << 1) & mask;
        if (fb) reg ^= poly;
    }
    return reg & mask;
}

uint32_t nr_crc16(const uint8_t *bits, int n)  { return crc_calc(bits, n, 0x1021u, 16); }
uint32_t nr_crc24a(const uint8_t *bits, int n) { return crc_calc(bits, n, 0x864CFBu, 24); }
uint32_t nr_crc24b(const uint8_t *bits, int n) { return crc_calc(bits, n, 0x800063u, 24); }

/* ======================== 3GPP TS 38.211 §5.1.3–5.1.5 严格 Gray-QAM ======================== */
static inline int pam_3gpp_axis(const uint8_t *b, int stride, int nb) {
    if (nb == 1) return 1 - 2 * b[0];
    if (nb == 2) return (1 - 2 * b[0]) * (2 - (1 - 2 * b[stride]));
    if (nb == 3) return (1 - 2 * b[0]) * (4 - (1 - 2 * b[stride]) * (2 - (1 - 2 * b[2 * stride])));
    return (1 - 2 * b[0]) * (8 - (1 - 2 * b[stride]) * (4 - (1 - 2 * b[2 * stride]) * (2 - (1 - 2 * b[3 * stride]))));
}

static double qam_norm_factor(int qm) {
    switch (qm) {
        case 2: return 1.0 / sqrt(2.0);
        case 4: return 1.0 / sqrt(10.0);
        case 6: return 1.0 / sqrt(42.0);
        case 8: return 1.0 / sqrt(170.0);
        default: return 1.0 / sqrt(2.0);
    }
}

void nr_mod_map(const uint8_t *bits, int n_sym, int qm, float *sI, float *sQ) {
    int nb = qm / 2;
    float norm = (float)qam_norm_factor(qm);
    for (int i = 0; i < n_sym; i++) {
        const uint8_t *b = &bits[i * qm];
        /* 严格按 TS 38.211 偶数位 b[0,2,4,6] -> I 路, 奇数位 b[1,3,5,7] -> Q 路 */
        sI[i] = (float)pam_3gpp_axis(&b[0], 2, nb) * norm;
        sQ[i] = (float)pam_3gpp_axis(&b[1], 2, nb) * norm;
    }
}

void nr_demod_maxlog(const float *rI, const float *rQ, const float *var_axis,
                     int n_sym, int qm, float *llr_out) {
    int nb = qm / 2;
    int nlev = 1 << nb;
    float norm = (float)qam_norm_factor(qm);
    float lev_table[16];
    uint8_t btmp[8] = {0};
    for (int idx = 0; idx < nlev; idx++) {
        for (int k = 0; k < nb; k++) btmp[k] = (uint8_t)((idx >> (nb - 1 - k)) & 1);
        lev_table[idx] = (float)pam_3gpp_axis(btmp, 1, nb) * norm;
    }
    for (int i = 0; i < n_sym; i++) {
        float v = var_axis[i] > 1e-9f ? var_axis[i] : 1e-9f;
        /* 修复原版漏除因子 2 的 Bug: Max-Log-MAP LLR = (d1_min - d0_min) / (2 * var_axis) */
        float inv2v = 0.5f / v;
        float ri = rI[i], rq = rQ[i];
        for (int k = 0; k < nb; k++) {
            float d0i = 1e30f, d1i = 1e30f, d0q = 1e30f, d1q = 1e30f;
            int shift = nb - 1 - k;
            for (int idx = 0; idx < nlev; idx++) {
                float di = ri - lev_table[idx]; di *= di;
                float dq = rq - lev_table[idx]; dq *= dq;
                if ((idx >> shift) & 1) {
                    if (di < d1i) d1i = di;
                    if (dq < d1q) d1q = dq;
                } else {
                    if (di < d0i) d0i = di;
                    if (dq < d0q) d0q = dq;
                }
            }
            float li = (d1i - d0i) * inv2v;
            float lq = (d1q - d0q) * inv2v;
            if (li > 20.0f) li = 20.0f; else if (li < -20.0f) li = -20.0f;
            if (lq > 20.0f) lq = 20.0f; else if (lq < -20.0f) lq = -20.0f;
            llr_out[i * qm + 2 * k]     = li;
            llr_out[i * qm + 2 * k + 1] = lq;
        }
    }
}

/* ======================== 3GPP TS 38.212 §5.4.2 速率匹配 (支持 rv 0,1,2,3) ======================== */
static int rm_k0(int bg, int rv, int zc, int ncb) {
    /* TS 38.212 Table 5.4.2.1-2 */
    int mul = 0;
    if (bg == 1) {
        static const int bg1_rv[4] = { 0, 17, 33, 56 };
        mul = bg1_rv[rv & 3];
    } else {
        static const int bg2_rv[4] = { 0, 13, 25, 43 };
        mul = bg2_rv[rv & 3];
    }
    int k0 = (mul * ncb) / (bg == 1 ? 66 : 50);
    /* 对齐到 Zc 整数倍 */
    k0 = (k0 / zc) * zc;
    return k0 % ncb;
}

static void rate_match_cb(const uint8_t *d, int Ncb, int K, int Kp, int zc,
                          int bg, int rv, int E, int qm, uint8_t *f_out) {
    /* d 长度 Ncb = (nb-2)*zc, 对应原编码输出 x[2*zc .. nb*zc-1];
     * 填充位区间为 [Kp - 2*zc, K - 2*zc) */
    int fill_lo = Kp - 2 * zc;
    int fill_hi = K - 2 * zc;
    int k0 = rm_k0(bg, rv, zc, Ncb);
    uint8_t *e = (uint8_t *)malloc((size_t)E);
    if (!e) return;
    int k = 0, j = 0;
    while (k < E) {
        int idx = (k0 + j) % Ncb;
        if (idx < fill_lo || idx >= fill_hi) e[k++] = d[idx];
        j++;
    }
    /* 位交织 (§5.4.2.2) */
    if (qm > 1 && (E % qm == 0)) {
        int rows = E / qm;
        for (int r = 0; r < rows; r++)
            for (int c = 0; c < qm; c++)
                f_out[r * qm + c] = e[c * rows + r];
    } else {
        memcpy(f_out, e, (size_t)E);
    }
    free(e);
}

static void rate_dematch_cb_accum(const float *llr_in, int E, int qm,
                                  int Ncb, int K, int Kp, int zc, int bg, int rv,
                                  float *cb_llr_accum) {
    int fill_lo = Kp - 2 * zc;
    int fill_hi = K - 2 * zc;
    int k0 = rm_k0(bg, rv, zc, Ncb);
    float *e = (float *)malloc((size_t)E * sizeof(float));
    if (!e) return;
    if (qm > 1 && (E % qm == 0)) {
        int rows = E / qm;
        for (int r = 0; r < rows; r++)
            for (int c = 0; c < qm; c++)
                e[c * rows + r] = llr_in[r * qm + c];
    } else {
        memcpy(e, llr_in, (size_t)E * sizeof(float));
    }
    int k = 0, j = 0;
    while (k < E) {
        int idx = (k0 + j) % Ncb;
        if (idx < fill_lo || idx >= fill_hi) {
            cb_llr_accum[idx] += e[k++];
        }
        j++;
    }
    /* 填充位固定为高置信度 0 */
    for (int idx = (fill_lo > 0 ? fill_lo : 0); idx < fill_hi && idx < Ncb; idx++)
        cb_llr_accum[idx] = 60.0f;
    free(e);
}

/* ======================== 可插拔信道估计 (CE: LS-Linear / DFT / LMMSE) ======================== */
/* 对单个 (rx, layer) 的导频观测 hp[0..n_pil-1] (位于子载波 p_sc[0..n_pil-1]) 估计全带宽 h_est[0..n_sc-1] */
/* 0阶第一类贝塞尔函数 J0(x) (用于 Jakes 多普勒时域自相关 R_t(dt) = J0(2*pi*f_d*dt)) */
static double bessel_j0(double x) {
    double ax = fabs(x);
    if (ax < 8.0) {
        double y = x * x;
        double ans1 = 57568490574.0 + y * (-13362590354.0 + y * (651619640.7
                    + y * (-11214424.18 + y * (77392.33017 + y * (-184.9052456)))));
        double ans2 = 57568490411.0 + y * (1029532985.0 + y * (9494680.718
                    + y * (59272.64853 + y * (267.8532712 + y * 1.0))));
        return ans1 / ans2;
    } else {
        double z = 8.0 / ax;
        double y = z * z;
        double xx = ax - 0.785398164;
        double ans1 = 1.0 + y * (-0.1098628627e-2 + y * (0.2734510407e-4
                    + y * (-0.2073370639e-5 + y * 0.2093887211e-6)));
        double ans2 = -0.1562499995e-1 + y * (0.1430488765e-3
                    + y * (-0.6911147651e-5 + y * (0.7621095161e-6 - y * 0.934935152e-7)));
        return sqrt(0.636619772 / ax) * (cos(xx) * ans1 - z * sin(xx) * ans2);
    }
}

/* 计算指定目标子载波 target_sc 的 3 种频域插值系数: Wiener/LMMSE, Linear, Windowed-Sinc */
static void compute_ce_interp_weights(int target_sc, int n_pil, const int *p_sc,
                                      double tau_rms_norm, double reg,
                                      int *w_n_out, int pil_sc_out[12],
                                      float w_lmmse_out[12], float w_lin_out[12], float w_sinc_out[12]) {
    int win = 12;
    if (win > n_pil) win = n_pil;
    if (win <= 0) { *w_n_out = 0; return; }
    int center = 0;
    while (center + 1 < n_pil && p_sc[center + 1] < target_sc) center++;
    int p0 = center - win / 2;
    if (p0 < 0) p0 = 0;
    if (p0 + win > n_pil) p0 = n_pil - win;

    double A[16][16], rhs[16], wl[16];
    for (int i = 0; i < win; i++) {
        pil_sc_out[i] = p_sc[p0 + i];
        for (int j = 0; j < win; j++) {
            double df = (double)(p_sc[p0 + i] - p_sc[p0 + j]);
            double x = 2.0 * PI3 * df * tau_rms_norm;
            A[i][j] = 1.0 / (1.0 + x * x);
            if (i == j) A[i][j] += reg;
        }
        double dfk = (double)(target_sc - p_sc[p0 + i]);
        double xk = 2.0 * PI3 * dfk * tau_rms_norm;
        rhs[i] = 1.0 / (1.0 + xk * xk);
    }
    for (int k = 0; k < win; k++) {
        double piv = A[k][k] > 1e-12 ? A[k][k] : 1e-12;
        for (int j = k; j < win; j++) A[k][j] /= piv;
        rhs[k] /= piv;
        for (int i = k + 1; i < win; i++) {
            double f = A[i][k];
            for (int j = k; j < win; j++) A[i][j] -= f * A[k][j];
            rhs[i] -= f * rhs[k];
        }
    }
    for (int i = win - 1; i >= 0; i--) {
        double s = rhs[i];
        for (int j = i + 1; j < win; j++) s -= A[i][j] * wl[j];
        wl[i] = s;
    }

    /* Linear 插值系数 */
    for (int i = 0; i < win; i++) w_lin_out[i] = 0.0f;
    if (target_sc <= p_sc[p0]) {
        w_lin_out[0] = 1.0f;
    } else if (target_sc >= p_sc[p0 + win - 1]) {
        w_lin_out[win - 1] = 1.0f;
    } else {
        for (int i = 0; i + 1 < win; i++) {
            if (p_sc[p0 + i] <= target_sc && target_sc <= p_sc[p0 + i + 1]) {
                double t = (double)(target_sc - p_sc[p0 + i]) / (double)(p_sc[p0 + i + 1] - p_sc[p0 + i]);
                w_lin_out[i] = (float)(1.0 - t);
                w_lin_out[i + 1] = (float)t;
                break;
            }
        }
    }

    /* Windowed-Sinc (DFT 等效带限) 插值系数 */
    double dp = (win >= 2) ? (double)(p_sc[p0 + 1] - p_sc[p0]) : 2.0;
    if (dp < 1.0) dp = 2.0;
    double ssum = 0.0, ws[16];
    for (int i = 0; i < win; i++) {
        double u = (double)(target_sc - p_sc[p0 + i]) / dp;
        double scv = (fabs(u) < 1e-9) ? 1.0 : (sin(PI3 * u) / (PI3 * u));
        double hann = 0.54 + 0.46 * cos(PI3 * (2.0 * (double)i / (double)(win > 1 ? win - 1 : 1) - 1.0));
        ws[i] = scv * hann;
        ssum += ws[i];
    }
    for (int i = 0; i < win; i++) {
        w_lmmse_out[i] = (float)wl[i];
        w_sinc_out[i]  = (fabs(ssum) > 1e-9) ? (float)(ws[i] / ssum) : w_lin_out[i];
    }
    *w_n_out = win;
}

static void ce_estimate_1d(int ce_mode, int n_sc, int n_pil, const int *p_sc,
                           const C2 *hp_raw, double nvar_est, double tau_rms_norm,
                           C2 *h_est_sc) {
    if (ce_mode == NR_CE_LS_LINEAR) {
        /* 修复原版 PRB 边界回绕 Bug: 全带宽跨 PRB 线性插值 + 两端最近外推 */
        for (int sc = 0; sc < n_sc; sc++) {
            if (sc <= p_sc[0]) {
                h_est_sc[sc] = hp_raw[0];
            } else if (sc >= p_sc[n_pil - 1]) {
                h_est_sc[sc] = hp_raw[n_pil - 1];
            } else {
                int lo = 0, hi = n_pil - 1;
                while (hi - lo > 1) {
                    int mid = (lo + hi) >> 1;
                    if (p_sc[mid] <= sc) lo = mid; else hi = mid;
                }
                double t = (double)(sc - p_sc[lo]) / (double)(p_sc[hi] - p_sc[lo]);
                h_est_sc[sc] = c2add(c2scale(hp_raw[lo], 1.0 - t), c2scale(hp_raw[hi], t));
            }
        }
        return;
    }

    if (ce_mode == NR_CE_DFT) {
        /* 硬件友好 DFT-based 去噪 CE: 对导频序列做 DFT -> 截断至 CP 时延窗 -> IDFT + 频域插值 */
        int L = n_pil;
        C2 *cir = (C2 *)calloc((size_t)L, sizeof(C2));
        C2 *hp_clean = (C2 *)calloc((size_t)L, sizeof(C2));
        if (!cir || !hp_clean) {
            free(cir); free(hp_clean);
            ce_estimate_1d(NR_CE_LS_LINEAR, n_sc, n_pil, p_sc, hp_raw, nvar_est, tau_rms_norm, h_est_sc);
            return;
        }
        /* IFFT: cir[n] = (1/L) * sum_k hp[k] * exp(+j 2pi k n / L) */
        for (int n = 0; n < L; n++) {
            double re = 0.0, im = 0.0;
            for (int k = 0; k < L; k++) {
                double ang = 2.0 * PI3 * (double)(k * n) / (double)L;
                double c = cos(ang), s = sin(ang);
                re += hp_raw[k].re * c - hp_raw[k].im * s;
                im += hp_raw[k].re * s + hp_raw[k].im * c;
            }
            cir[n] = c2(re / (double)L, im / (double)L);
        }
        /* 保留前 W 个主径抽头 (约 1/6 导频长度, 对应典型 CP 窗) 与末端少量泄漏保护 */
        int win = L / 6;
        if (win < 4) win = 4;
        if (win > L / 2) win = L / 2;
        int tail_guard = win / 4;
        for (int n = win; n < L - tail_guard; n++) cir[n] = c2(0.0, 0.0);

        /* FFT 回到导频频域 */
        for (int k = 0; k < L; k++) {
            double re = 0.0, im = 0.0;
            for (int n = 0; n < L; n++) {
                if (cir[n].re == 0.0 && cir[n].im == 0.0) continue;
                double ang = -2.0 * PI3 * (double)(k * n) / (double)L;
                double c = cos(ang), s = sin(ang);
                re += cir[n].re * c - cir[n].im * s;
                im += cir[n].re * s + cir[n].im * c;
            }
            hp_clean[k] = c2(re, im);
        }
        ce_estimate_1d(NR_CE_LS_LINEAR, n_sc, n_pil, p_sc, hp_clean, nvar_est, tau_rms_norm, h_est_sc);
        free(cir); free(hp_clean);
        return;
    }

    /* NR_CE_LMMSE: 滑动窗口局部频域 Wiener/LMMSE 滤波 (指数 PDP 相关模型, W=12 导频窗) */
    int win = 12;
    if (win > n_pil) win = n_pil;
    if (tau_rms_norm < 0.002) tau_rms_norm = 0.002; else if (tau_rms_norm > 0.08) tau_rms_norm = 0.08;
    double reg = nvar_est > 1e-4 ? nvar_est : 1e-4;

    /* 局部滑动窗求解 W×W 实对称线性方程 (R_pp + reg*I) w = r_kp */
    for (int sc = 0; sc < n_sc; sc++) {
        /* 找距离 sc 最近的连续 win 个导频 */
        int center = 0;
        while (center + 1 < n_pil && p_sc[center + 1] < sc) center++;
        int p0 = center - win / 2;
        if (p0 < 0) p0 = 0;
        if (p0 + win > n_pil) p0 = n_pil - win;

        double A[16][16], rhs[16], w[16];
        for (int i = 0; i < win; i++) {
            for (int j = 0; j < win; j++) {
                double df = (double)(p_sc[p0 + i] - p_sc[p0 + j]);
                double x = 2.0 * PI3 * df * tau_rms_norm;
                A[i][j] = 1.0 / (1.0 + x * x);
                if (i == j) A[i][j] += reg;
            }
            double dfk = (double)(sc - p_sc[p0 + i]);
            double xk = 2.0 * PI3 * dfk * tau_rms_norm;
            rhs[i] = 1.0 / (1.0 + xk * xk);
        }
        /* 小矩阵高斯消元 (win <= 12) */
        for (int k = 0; k < win; k++) {
            double piv = A[k][k] > 1e-12 ? A[k][k] : 1e-12;
            for (int j = k; j < win; j++) A[k][j] /= piv;
            rhs[k] /= piv;
            for (int i = k + 1; i < win; i++) {
                double f = A[i][k];
                for (int j = k; j < win; j++) A[i][j] -= f * A[k][j];
                rhs[i] -= f * rhs[k];
            }
        }
        for (int i = win - 1; i >= 0; i--) {
            double s = rhs[i];
            for (int j = i + 1; j < win; j++) s -= A[i][j] * w[j];
            w[i] = s;
        }
        double re = 0.0, im = 0.0;
        for (int i = 0; i < win; i++) {
            re += w[i] * hp_raw[p0 + i].re;
            im += w[i] * hp_raw[p0 + i].im;
        }
        h_est_sc[sc] = c2(re, im);
    }
}

/* 3GPP TS 38.214 Table 5.2.2.2.1-1: 2-Port Type I 单面板码本 */
static void nr_pmi_codeword(int rank, int pmi, C2 W[4]) {
    memset(W, 0, sizeof(C2) * 4);
    const double inv_s2 = 0.7071067811865475;
    if (rank <= 1) {
        double ang = 0.5 * PI3 * (double)(pmi & 3);
        W[0] = c2(inv_s2, 0.0);
        W[2] = c2(inv_s2 * cos(ang), inv_s2 * sin(ang));
    } else {
        if ((pmi & 1) == 0) {
            W[0] = c2(inv_s2, 0.0);  W[1] = c2(inv_s2, 0.0);
            W[2] = c2(inv_s2, 0.0);  W[3] = c2(-inv_s2, 0.0);
        } else {
            W[0] = c2(inv_s2, 0.0);  W[1] = c2(inv_s2, 0.0);
            W[2] = c2(0.0, inv_s2);  W[3] = c2(0.0, -inv_s2);
        }
    }
}

/* 3GPP TS 38.214 §5.2.2.2.1 (4-Port Type I Single-Panel N1=2,N2=1,O1=4) &
 * 3GPP TS 36.211 Table 6.3.4.2.3-2 (LTE 4Tx Householder W_n = I - 2 u_n u_n^H / ||u_n||^2)
 * 输出 4x4 row-major 矩阵 W (前 rank 列有效), 严格满足 W^H W = I_rank (酉/列正交归一) */
void nr_pmi_codeword_4tx(int is_lte, int rank, int pmi, C2 W[16]) {
    memset(W, 0, sizeof(C2) * 16);
    if (rank < 1) rank = 1;
    if (rank > 4) rank = 4;
    if (is_lte) {
        /* 精确 TS 36.211 Table 6.3.4.2.3-2 16 组 Householder 生成向量 u_0 .. u_15 */
        const double s2 = 0.7071067811865475;
        static const double u_re[16][4] = {
            { 1,-1,-1,-1}, { 1, 0, 1, 0}, { 1, 1,-1, 1}, { 1, 0, 1, 0},
            { 1,-s2,0, s2},{ 1, s2,0,-s2},{ 1, s2,0,-s2},{ 1,-s2,0, s2},
            { 1,-1, 1, 1}, { 1, 0,-1, 0}, { 1, 1, 1,-1}, { 1, 0,-1, 0},
            { 1,-1,-1, 1}, { 1,-1, 1,-1}, { 1, 1,-1,-1}, { 1, 1, 1, 1}
        };
        static const double u_im[16][4] = {
            { 0, 0, 0, 0}, { 0,-1, 0, 1}, { 0, 0, 0, 0}, { 0, 1, 0,-1},
            { 0,-s2,-1,s2},{ 0,-s2, 1,s2},{ 0, s2,-1,-s2},{ 0, s2, 1,-s2},
            { 0, 0, 0, 0}, { 0,-1, 0,-1}, { 0, 0, 0, 0}, { 0, 1, 0, 1},
            { 0, 0, 0, 0}, { 0, 0, 0, 0}, { 0, 0, 0, 0}, { 0, 0, 0, 0}
        };
        /* 每个码字在不同秩下取出的正交列索引 (遵循 TS 36.211 表 6.3.4.2.3-2) */
        int idx = pmi & 15;
        C2 u[4];
        double norm2 = 0.0;
        for (int i = 0; i < 4; i++) {
            u[i] = c2(u_re[idx][i], u_im[idx][i]);
            norm2 += c2abs2(u[i]);
        }
        double inv_n2 = 2.0 / fmax(1e-9, norm2);
        C2 Hh[16];
        for (int r = 0; r < 4; r++) {
            for (int c = 0; c < 4; c++) {
                C2 uu = c2mul(u[r], c2conj(u[c]));
                Hh[r * 4 + c] = c2(((r == c) ? 1.0 : 0.0) - inv_n2 * uu.re, -inv_n2 * uu.im);
            }
        }
        for (int r = 0; r < 4; r++)
            for (int l = 0; l < rank; l++)
                W[r * 4 + l] = Hh[r * 4 + l];
        return;
    }

    /* 5G NR TS 38.214 §5.2.2.2.1: 4-Port Type I Single-Panel (N1=2, N2=1, O1=4) */
    int l_beam = (pmi >> 2) & 7;   /* DFT 波束索引 l in 0..7 */
    int phi_n  = pmi & 3;          /* 双极化共相位 phi_n in {1, j, -1, -j} */
    double th  = 2.0 * PI3 * (double)l_beam / 8.0;
    double th_o = th + PI3;        /* 与 v_l 严格正交的另一 DFT 波束 v_{l+4} */
    C2 v1  = c2(cos(th), sin(th));
    C2 v1o = c2(cos(th_o), sin(th_o));
    double ph_ang = 0.5 * PI3 * (double)phi_n;
    C2 phi = c2(cos(ph_ang), sin(ph_ang));
    C2 nphi = c2(-phi.re, -phi.im);
    const double s4 = 0.5; /* 1/sqrt(4) -> 每列单位范数, 且任意两列严格正交 -> W^H W = I_rank */

    /* 对齐 chan_cfr_mimo 双极化天线端口排列: t=0,2 为 +45°(pos0,pos1), t=1,3 为 -45°(pos0,pos1) */
    /* 列0: [1, phi, v1, phi*v1]^T / 2 */
    W[0 * 4 + 0] = c2(s4, 0.0);
    W[1 * 4 + 0] = c2scale(phi, s4);
    W[2 * 4 + 0] = c2scale(v1, s4);
    W[3 * 4 + 0] = c2scale(c2mul(phi, v1), s4);
    if (rank >= 2) {
        /* 列1: [1, -phi, v1, -phi*v1]^T / 2 (与列0严格极化正交, 纯LOS下保持满秩Rank-2 + 3dB阵列增益!) */
        W[0 * 4 + 1] = c2(s4, 0.0);
        W[1 * 4 + 1] = c2scale(nphi, s4);
        W[2 * 4 + 1] = c2scale(v1, s4);
        W[3 * 4 + 1] = c2scale(c2mul(nphi, v1), s4);
    }
    if (rank >= 3) {
        /* 列2: [1, phi, v1o, phi*v1o]^T / 2 (与列0/1空间DFT正交) */
        W[0 * 4 + 2] = c2(s4, 0.0);
        W[1 * 4 + 2] = c2scale(phi, s4);
        W[2 * 4 + 2] = c2scale(v1o, s4);
        W[3 * 4 + 2] = c2scale(c2mul(phi, v1o), s4);
    }
    if (rank >= 4) {
        /* 列3: [1, -phi, v1o, -phi*v1o]^T / 2 (4列构成完整 4x4 酉矩阵) */
        W[0 * 4 + 3] = c2(s4, 0.0);
        W[1 * 4 + 3] = c2scale(nphi, s4);
        W[2 * 4 + 3] = c2scale(v1o, s4);
        W[3 * 4 + 3] = c2scale(c2mul(nphi, v1o), s4);
    }
}

/* 在 4-Port 宽带信道上执行 3GPP Type I / LTE Householder 4Tx PMI 搜索 */
static int nr_search_pmi_4tx(int is_lte, const float *hI, const float *hQ, int n_sc, int n_rx,
                             int rank, double nvar, float sinr_4_out[4], float *gain_db_out) {
    double snr_ref = 1.0 / fmax(1e-6, nvar);
    int n_cand = is_lte ? 16 : 32;
    int step = (n_sc > 16) ? (n_sc / 16) : 1;
    int cnt = 0;
    double best_score = -1e18;
    int best_p = 0;
    double base_pwr = 0.0;
    double top4_sinr[4] = { -1e9, -1e9, -1e9, -1e9 };
    for (int sc = 0; sc < n_sc; sc += step) {
        for (int r = 0; r < n_rx && r < 4; r++) {
            C2 h0 = c2(hI[(sc * n_rx + r) * 4 + 0], hQ[(sc * n_rx + r) * 4 + 0]);
            base_pwr += c2abs2(h0);
        }
        cnt++;
    }
    if (cnt < 1) cnt = 1;
    base_pwr /= (double)cnt;

    for (int p = 0; p < n_cand; p++) {
        C2 W[16];
        nr_pmi_codeword_4tx(is_lte, rank, p, W);
        double score = 0.0, pwr_r1 = 0.0;
        for (int sc = 0; sc < n_sc; sc += step) {
            /* 计算有效信道 Heff = H * W (n_rx x rank) 并计算 Frobenius / 互信息近似 */
            double f2 = 0.0, col_min = 1e9;
            for (int l = 0; l < rank; l++) {
                double c_p = 0.0;
                for (int r = 0; r < n_rx && r < 4; r++) {
                    C2 acc = c2(0.0, 0.0);
                    for (int t = 0; t < 4; t++) {
                        C2 ht = c2(hI[(sc * n_rx + r) * 4 + t], hQ[(sc * n_rx + r) * 4 + t]);
                        acc = c2add(acc, c2mul(ht, W[t * 4 + l]));
                    }
                    c_p += c2abs2(acc);
                }
                f2 += c_p;
                if (c_p < col_min) col_min = c_p;
            }
            pwr_r1 += f2 / (double)rank;
            score += log2(1.0 + snr_ref * f2 / (double)rank) + 0.35 * log2(1.0 + snr_ref * col_min);
        }
        pwr_r1 /= (double)cnt;
        double sinr_p = 10.0 * log10(fmax(1e-4, pwr_r1 * snr_ref));
        if (p < 4) top4_sinr[p] = sinr_p;
        if (score > best_score) { best_score = score; best_p = p; }
    }
    if (sinr_4_out) {
        for (int i = 0; i < 4; i++) sinr_4_out[i] = (float)top4_sinr[i];
    }
    if (gain_db_out) {
        /* 测算最优码字相比无预编码 Port 0 的等效增益 */
        C2 Wb[16]; nr_pmi_codeword_4tx(is_lte, 1, best_p, Wb);
        double bp = 0.0;
        for (int sc = 0; sc < n_sc; sc += step) {
            for (int r = 0; r < n_rx && r < 4; r++) {
                C2 acc = c2(0.0, 0.0);
                for (int t = 0; t < 4; t++) {
                    C2 ht = c2(hI[(sc * n_rx + r) * 4 + t], hQ[(sc * n_rx + r) * 4 + t]);
                    acc = c2add(acc, c2mul(ht, Wb[t * 4 + 0]));
                }
                bp += c2abs2(acc);
            }
        }
        bp /= (double)cnt;
        *gain_db_out = (base_pwr > 1e-9) ? (float)(10.0 * log10(fmax(1.0, bp / base_pwr))) : 0.0f;
    }
    return best_p;
}

/* 在 2-Port 宽带信道上执行 3GPP Type I PMI 搜索 (返回最优 PMI 与 4 码字等效 SINR) */
static int nr_search_pmi(const float *hI, const float *hQ, int n_sc, int n_rx, int n_tx,
                         int rank, double nvar, float sinr_4_out[4], float *gain_db_out) {
    double snr_ref = 1.0 / fmax(1e-6, nvar);
    double pwr_r1[4] = {0, 0, 0, 0};
    double pwr_base = 0.0;
    int step = (n_sc > 24) ? (n_sc / 24) : 1;
    int cnt = 0;
    for (int sc = 0; sc < n_sc; sc += step) {
        for (int p = 0; p < 4; p++) {
            C2 W[4]; nr_pmi_codeword(1, p, W);
            double acc = 0.0;
            for (int r = 0; r < n_rx && r < 2; r++) {
                C2 h0 = c2(hI[(sc * n_rx + r) * n_tx + 0], hQ[(sc * n_rx + r) * n_tx + 0]);
                C2 h1 = (n_tx >= 2) ? c2(hI[(sc * n_rx + r) * n_tx + 1], hQ[(sc * n_rx + r) * n_tx + 1]) : c2(0.0, 0.0);
                C2 hw = c2add(c2mul(h0, W[0]), c2mul(h1, W[2]));
                acc += c2abs2(hw);
            }
            pwr_r1[p] += acc;
        }
        double b_acc = 0.0;
        for (int r = 0; r < n_rx && r < 2; r++) {
            C2 h0 = c2(hI[(sc * n_rx + r) * n_tx + 0], hQ[(sc * n_rx + r) * n_tx + 0]);
            b_acc += c2abs2(h0);
        }
        pwr_base += b_acc;
        cnt++;
    }
    if (cnt < 1) cnt = 1;
    pwr_base /= (double)cnt;
    int best_p = 0;
    double best_v = -1.0;
    for (int p = 0; p < 4; p++) {
        pwr_r1[p] /= (double)cnt;
        if (sinr_4_out) sinr_4_out[p] = (float)(10.0 * log10(fmax(1e-4, pwr_r1[p] * snr_ref)));
        if (pwr_r1[p] > best_v) { best_v = pwr_r1[p]; best_p = p; }
    }
    if (gain_db_out) {
        double g = (pwr_base > 1e-9) ? (10.0 * log10(fmax(1.0, best_v / pwr_base))) : 0.0;
        *gain_db_out = (float)g;
    }
    if (rank >= 2) {
        /* Rank-2 在 2 个酉码字中选互信息最大者 */
        double cap[2] = {0.0, 0.0};
        for (int p = 0; p < 2; p++) {
            C2 W[4]; nr_pmi_codeword(2, p, W);
            for (int sc = 0; sc < n_sc; sc += step) {
                C2 hw[4];
                for (int r = 0; r < 2; r++) {
                    C2 h0 = c2(hI[(sc * n_rx + r) * n_tx + 0], hQ[(sc * n_rx + r) * n_tx + 0]);
                    C2 h1 = (n_tx >= 2) ? c2(hI[(sc * n_rx + r) * n_tx + 1], hQ[(sc * n_rx + r) * n_tx + 1]) : c2(0.0, 0.0);
                    hw[r * 2 + 0] = c2add(c2mul(h0, W[0]), c2mul(h1, W[2]));
                    hw[r * 2 + 1] = c2add(c2mul(h0, W[1]), c2mul(h1, W[3]));
                }
                double g00 = 1.0 + snr_ref * (c2abs2(hw[0]) + c2abs2(hw[2]));
                double g11 = 1.0 + snr_ref * (c2abs2(hw[1]) + c2abs2(hw[3]));
                C2 g01 = c2scale(c2add(c2mul(c2conj(hw[0]), hw[1]), c2mul(c2conj(hw[2]), hw[3])), snr_ref);
                double det = fmax(1e-9, g00 * g11 - c2abs2(g01));
                cap[p] += log2(det);
            }
        }
        return (cap[1] > cap[0]) ? 1 : 0;
    }
    return best_p;
}


/* ======================== 3GPP TS 36.212 §5.1.3.1: 4G LTE PDCCH 咬尾卷积码 (TBCC) + 64状态环绕维特比 ======================== */
static uint16_t lte_crc16_rnti(const uint8_t *bits, int len, uint16_t rnti) {
    /* 3GPP TS 36.212 §5.1.1: CRC16 g(D) = D^16 + D^12 + D^5 + 1 (0x1021), 末16位与 RNTI 异或掩码 */
    uint16_t reg = 0;
    for (int i = 0; i < len; i++) {
        uint16_t fb = ((reg >> 15) ^ (bits[i] & 1u)) & 1u;
        reg = (uint16_t)(reg << 1);
        if (fb) reg ^= 0x1021u;
    }
    return (uint16_t)(reg ^ rnti);
}

static inline uint8_t tbcc_parity7(uint8_t x) {
    x ^= (uint8_t)(x >> 4);
    x ^= (uint8_t)(x >> 2);
    x ^= (uint8_t)(x >> 1);
    return (uint8_t)(x & 1u);
}

static void lte_tbcc_encode(const uint8_t *in_bits, int K, uint8_t *out3K) {
    /* TS 36.212 §5.1.3.1: 约束长度 K=7 (64状态), 初始状态 = 末尾6比特 (咬尾闭环 S_start == S_end)
     * 八进制生成多项式: G0=133(0x5B), G1=171(0x79), G2=165(0x75) (MSB=当前输入比特) */
    uint8_t st = 0;
    for (int i = 0; i < 6; i++) {
        int idx = K - 6 + i;
        uint8_t b = (idx >= 0) ? (in_bits[idx] & 1u) : 0u;
        st = (uint8_t)((st >> 1) | (b << 5));
    }
    for (int i = 0; i < K; i++) {
        uint8_t b = in_bits[i] & 1u;
        uint8_t reg7 = (uint8_t)((b << 6) | st);
        out3K[3 * i + 0] = tbcc_parity7((uint8_t)(reg7 & 0x5Bu)); /* 133_8 */
        out3K[3 * i + 1] = tbcc_parity7((uint8_t)(reg7 & 0x79u)); /* 171_8 */
        out3K[3 * i + 2] = tbcc_parity7((uint8_t)(reg7 & 0x75u)); /* 165_8 */
        st = (uint8_t)((st >> 1) | (b << 5));
    }
}

static void lte_tbcc_viterbi_decode(const float *llr3K, int K, uint8_t *out_bits) {
    /* 64状态 2轮环绕式维特比 (Wrap-Around Viterbi, WAVA) */
    float pm[64], pm_next[64];
    uint8_t prev_st[64 * 128];
    uint8_t prev_bit[64 * 128];
    if (K > 128) K = 128;
    for (int s = 0; s < 64; s++) pm[s] = 0.0f;

    for (int pass = 0; pass < 2; pass++) {
        for (int t = 0; t < K; t++) {
            float l0 = llr3K[3 * t + 0], l1 = llr3K[3 * t + 1], l2 = llr3K[3 * t + 2];
            for (int ns = 0; ns < 64; ns++) pm_next[ns] = -1e30f;
            for (int s = 0; s < 64; s++) {
                float base = pm[s];
                for (int b = 0; b < 2; b++) {
                    uint8_t reg7 = (uint8_t)((b << 6) | s);
                    float c0 = tbcc_parity7((uint8_t)(reg7 & 0x5Bu)) ? -1.0f : 1.0f;
                    float c1 = tbcc_parity7((uint8_t)(reg7 & 0x79u)) ? -1.0f : 1.0f;
                    float c2 = tbcc_parity7((uint8_t)(reg7 & 0x75u)) ? -1.0f : 1.0f;
                    float m = base + l0 * c0 + l1 * c1 + l2 * c2;
                    int ns = (s >> 1) | (b << 5);
                    if (m > pm_next[ns]) {
                        pm_next[ns] = m;
                        if (pass == 1) {
                            prev_st[t * 64 + ns]  = (uint8_t)s;
                            prev_bit[t * 64 + ns] = (uint8_t)b;
                        }
                    }
                }
            }
            float max_m = pm_next[0];
            for (int ns = 1; ns < 64; ns++) if (pm_next[ns] > max_m) max_m = pm_next[ns];
            for (int ns = 0; ns < 64; ns++) pm[ns] = pm_next[ns] - max_m;
        }
    }
    int best_s = 0;
    for (int s = 1; s < 64; s++) if (pm[s] > pm[best_s]) best_s = s;
    int cur = best_s;
    for (int t = K - 1; t >= 0; t--) {
        out_bits[t] = prev_bit[t * 64 + cur];
        cur = prev_st[t * 64 + cur];
    }
}



/* ======================== 3GPP TS 36.212 §5.1.3.2: 4G LTE 1/3 码率 8状态双RSC Turbo 码 + QPP交织 + Max-Log-MAP BCJR ======================== */
static void lte_turbo_pick_qpp(int K_req, int *K_out, int *f1_out, int *f2_out) {
    static const int tbl[][3] = {
        {40,3,10}, {48,7,12}, {64,7,16}, {96,11,24}, {128,15,32}, {192,23,48},
        {256,15,32}, {384,23,48}, {512,31,64}, {768,217,192}, {1024,31,64},
        {1536,43,384}, {2048,31,64}, {3072,43,384}, {4096,31,64}, {6144,263,480}
    };
    int n = (int)(sizeof(tbl) / sizeof(tbl[0]));
    for (int i = 0; i < n; i++) {
        if (tbl[i][0] >= K_req) { *K_out = tbl[i][0]; *f1_out = tbl[i][1]; *f2_out = tbl[i][2]; return; }
    }
    *K_out = tbl[n - 1][0]; *f1_out = tbl[n - 1][1]; *f2_out = tbl[n - 1][2];
}

static void lte_rsc_encode(const uint8_t *u, int K, uint8_t *par, uint8_t tail_x[3], uint8_t tail_z[3]) {
    uint8_t st = 0;
    for (int i = 0; i < K; i++) {
        uint8_t s0 = (uint8_t)((st >> 2) & 1u), s1 = (uint8_t)((st >> 1) & 1u), s2 = (uint8_t)(st & 1u);
        uint8_t fb = (uint8_t)(s1 ^ s2);
        uint8_t d  = (uint8_t)((u[i] & 1u) ^ fb);
        par[i] = (uint8_t)(d ^ s0 ^ s2);
        st = (uint8_t)((d << 2) | (st >> 1));
    }
    for (int t = 0; t < 3; t++) {
        uint8_t s0 = (uint8_t)((st >> 2) & 1u), s1 = (uint8_t)((st >> 1) & 1u), s2 = (uint8_t)(st & 1u);
        uint8_t fb = (uint8_t)(s1 ^ s2);
        tail_x[t] = fb;
        tail_z[t] = (uint8_t)(s0 ^ s2);
        st = (uint8_t)(st >> 1);
    }
}


/* TS 36.212 §5.1.4.1.1: 32列子块交织器 (使打孔均匀分散到整个码块，避免尾部校验位全被打孔!) */
static void lte_subblock_interleave_idx(int K, int *out_idx) {
    static const int P32[32] = {
        0,16,8,24,4,20,12,28,2,18,10,26,6,22,14,30,
        1,17,9,25,5,21,13,29,3,19,11,27,7,23,15,31
    };
    int R = (K + 31) / 32;
    int pos = 0;
    for (int j = 0; j < 32; j++) {
        int col = P32[j];
        for (int r = 0; r < R; r++) {
            int orig = r * 32 + col;
            if (orig < K) out_idx[pos++] = orig;
        }
    }
}

static void lte_turbo_encode_cb(const uint8_t *u_in, int K_eff, int K_qpp, int f1, int f2, uint8_t *cb_out) {
    uint8_t *u0 = (uint8_t *)calloc((size_t)K_qpp, 1);
    uint8_t *u1 = (uint8_t *)calloc((size_t)K_qpp, 1);
    uint8_t *p1 = (uint8_t *)calloc((size_t)K_qpp, 1);
    uint8_t *p2 = (uint8_t *)calloc((size_t)K_qpp, 1);
    for (int i = 0; i < K_eff && i < K_qpp; i++) u0[i] = u_in[i] & 1u;
    for (int i = 0; i < K_qpp; i++) {
        int pi = (int)(((int64_t)f1 * i + (int64_t)f2 * i * i) % K_qpp);
        u1[i] = u0[pi];
    }
    uint8_t tx1[3], tz1[3], tx2[3], tz2[3];
    lte_rsc_encode(u0, K_qpp, p1, tx1, tz1);
    lte_rsc_encode(u1, K_qpp, p2, tx2, tz2);
    int idx = 0;
    for (int i = 0; i < K_qpp; i++) cb_out[idx++] = u0[i];
    for (int t = 0; t < 3; t++)     cb_out[idx++] = tx1[t];
    for (int t = 0; t < 3; t++)     cb_out[idx++] = tx2[t];
    int *sb_idx = (int *)malloc((size_t)K_qpp * sizeof(int));
    lte_subblock_interleave_idx(K_qpp, sb_idx);
    for (int i = 0; i < K_qpp; i++) { cb_out[idx++] = p1[sb_idx[i]]; cb_out[idx++] = p2[sb_idx[i]]; }
    free(sb_idx);
    for (int t = 0; t < 3; t++)     { cb_out[idx++] = tz1[t]; cb_out[idx++] = tz2[t]; }
    free(u0); free(u1); free(p1); free(p2);
}

/* TS 36.212 §5.1.4.1.2: 速率匹配严格跳过 <NULL> 填充位 [K_eff .. K_qpp-1]，不浪费空口比特! */
static void lte_turbo_rm(const uint8_t *cb_buf, int K_eff, int K_qpp, int N_w, int rv, int E, uint8_t *out_e) {
    int k0 = ((rv & 3) * (N_w / 4)) % N_w;
    int pos = k0, sent = 0;
    while (sent < E) {
        if (!(pos >= K_eff && pos < K_qpp)) out_e[sent++] = cb_buf[pos];
        if (++pos >= N_w) pos = 0;
    }
}

static void lte_turbo_dematch_accum(const float *llr_in, int E, int K_eff, int K_qpp, int N_w, int rv, float *cb_llr) {
    int k0 = ((rv & 3) * (N_w / 4)) % N_w;
    int pos = k0, rcv = 0;
    while (rcv < E) {
        if (!(pos >= K_eff && pos < K_qpp)) cb_llr[pos] += llr_in[rcv++];
        if (++pos >= N_w) pos = 0;
    }
}

static void lte_bcjr_component(const float *l_sys, const float *l_par, const float *l_a,
                               const float tx_l[3], const float tz_l[3], int K,
                               float *l_app, float *l_ext) {
    int L = K + 3;
    float *alpha = (float *)malloc((size_t)((L + 1) * 8) * sizeof(float));
    float *beta  = (float *)malloc((size_t)((L + 1) * 8) * sizeof(float));
    for (int s = 0; s < 8; s++) alpha[s] = (s == 0) ? 0.0f : -1e9f;
    for (int t = 0; t < L; t++) {
        float ls = (t < K) ? (l_sys[t] + l_a[t]) : tx_l[t - K];
        float lp = (t < K) ? l_par[t] : tz_l[t - K];
        float *ap = &alpha[t * 8], *an = &alpha[(t + 1) * 8];
        for (int ns = 0; ns < 8; ns++) an[ns] = -1e9f;
        for (int s = 0; s < 8; s++) {
            float base = ap[s];
            if (base < -1e8f) continue;
            uint8_t s0 = (uint8_t)((s >> 2) & 1), s1 = (uint8_t)((s >> 1) & 1), s2 = (uint8_t)(s & 1);
            uint8_t fb = (uint8_t)(s1 ^ s2);
            for (int u = 0; u < 2; u++) {
                if (t >= K && u != fb) continue;
                uint8_t d = (uint8_t)(u ^ fb);
                uint8_t z = (uint8_t)(d ^ s0 ^ s2);
                int ns = (d << 2) | (s >> 1);
                float g = 0.5f * ((u ? -ls : ls) + (z ? -lp : lp));
                float v = base + g;
                if (v > an[ns]) an[ns] = v;
            }
        }
        float mx = an[0];
        for (int s = 1; s < 8; s++) if (an[s] > mx) mx = an[s];
        for (int s = 0; s < 8; s++) an[s] -= mx;
    }
    for (int s = 0; s < 8; s++) beta[L * 8 + s] = (s == 0) ? 0.0f : -1e9f;
    for (int t = L - 1; t >= 0; t--) {
        float ls = (t < K) ? (l_sys[t] + l_a[t]) : tx_l[t - K];
        float lp = (t < K) ? l_par[t] : tz_l[t - K];
        float *bn = &beta[(t + 1) * 8], *bc = &beta[t * 8];
        for (int s = 0; s < 8; s++) {
            uint8_t s0 = (uint8_t)((s >> 2) & 1), s1 = (uint8_t)((s >> 1) & 1), s2 = (uint8_t)(s & 1);
            uint8_t fb = (uint8_t)(s1 ^ s2);
            float best = -1e9f;
            for (int u = 0; u < 2; u++) {
                if (t >= K && u != fb) continue;
                uint8_t d = (uint8_t)(u ^ fb);
                uint8_t z = (uint8_t)(d ^ s0 ^ s2);
                int ns = (d << 2) | (s >> 1);
                float g = 0.5f * ((u ? -ls : ls) + (z ? -lp : lp));
                float v = bn[ns] + g;
                if (v > best) best = v;
            }
            bc[s] = best;
        }
        float mx = bc[0];
        for (int s = 1; s < 8; s++) if (bc[s] > mx) mx = bc[s];
        for (int s = 0; s < 8; s++) bc[s] -= mx;
    }
    for (int t = 0; t < K; t++) {
        float ls = l_sys[t] + l_a[t], lp = l_par[t];
        float *ap = &alpha[t * 8], *bn = &beta[(t + 1) * 8];
        float m0 = -1e9f, m1 = -1e9f;
        for (int s = 0; s < 8; s++) {
            uint8_t s0 = (uint8_t)((s >> 2) & 1), s1 = (uint8_t)((s >> 1) & 1), s2 = (uint8_t)(s & 1);
            uint8_t fb = (uint8_t)(s1 ^ s2);
            for (int u = 0; u < 2; u++) {
                uint8_t d = (uint8_t)(u ^ fb);
                uint8_t z = (uint8_t)(d ^ s0 ^ s2);
                int ns = (d << 2) | (s >> 1);
                float v = ap[s] + 0.5f * ((u ? -ls : ls) + (z ? -lp : lp)) + bn[ns];
                if (u == 0) { if (v > m0) m0 = v; }
                else        { if (v > m1) m1 = v; }
            }
        }
        float app = m0 - m1;
        l_app[t] = app;
        float ext = 0.75f * (app - l_sys[t] - l_a[t]);
        if (ext > 32.0f) ext = 32.0f;
        if (ext < -32.0f) ext = -32.0f;
        l_ext[t] = ext;
    }
    free(alpha); free(beta);
}

static int lte_turbo_decode_cb(const float *cb_llr, int K_eff, int K_qpp, int f1, int f2, int max_iter, uint8_t *u_hat) {
    float *ls0 = (float *)calloc((size_t)K_qpp, sizeof(float));
    float *ls1 = (float *)calloc((size_t)K_qpp, sizeof(float));
    float *lp1 = (float *)calloc((size_t)K_qpp, sizeof(float));
    float *lp2 = (float *)calloc((size_t)K_qpp, sizeof(float));
    float *la1 = (float *)calloc((size_t)K_qpp, sizeof(float));
    float *la2 = (float *)calloc((size_t)K_qpp, sizeof(float));
    float *app = (float *)calloc((size_t)K_qpp, sizeof(float));
    float *ext = (float *)calloc((size_t)K_qpp, sizeof(float));
    int   *pi_map = (int *)malloc((size_t)K_qpp * sizeof(int));
    uint8_t *prev = (uint8_t *)calloc((size_t)K_qpp, 1);

    int idx = 0;
    for (int i = 0; i < K_qpp; i++) {
        ls0[i] = cb_llr[idx++];
        if (i >= K_eff) ls0[i] = 32.0f;
    }
    float tx1[3], tx2[3], tz1[3], tz2[3];
    for (int t = 0; t < 3; t++) tx1[t] = cb_llr[idx++];
    for (int t = 0; t < 3; t++) tx2[t] = cb_llr[idx++];
    int *sb_idx = (int *)malloc((size_t)K_qpp * sizeof(int));
    lte_subblock_interleave_idx(K_qpp, sb_idx);
    for (int i = 0; i < K_qpp; i++) { lp1[sb_idx[i]] = cb_llr[idx++]; lp2[sb_idx[i]] = cb_llr[idx++]; }
    free(sb_idx);
    for (int t = 0; t < 3; t++)     { tz1[t] = cb_llr[idx++]; tz2[t] = cb_llr[idx++]; }
    for (int i = 0; i < K_qpp; i++) {
        pi_map[i] = (int)(((int64_t)f1 * i + (int64_t)f2 * i * i) % K_qpp);
        ls1[i] = ls0[pi_map[i]];
    }

    int it_used = 0;
    if (max_iter > 6) max_iter = 6;
    if (max_iter < 1) max_iter = 1;
    for (int it = 0; it < max_iter; it++) {
        it_used = it + 1;
        lte_bcjr_component(ls0, lp1, la1, tx1, tz1, K_qpp, app, ext);
        for (int i = 0; i < K_qpp; i++) la2[i] = ext[pi_map[i]];
        lte_bcjr_component(ls1, lp2, la2, tx2, tz2, K_qpp, app, ext);
        int diffs = 0;
        for (int i = 0; i < K_qpp; i++) {
            int p_idx = pi_map[i];
            la1[p_idx] = ext[i];
            uint8_t b = (app[i] < 0.0f) ? 1u : 0u;
            if (it > 0 && b != prev[p_idx]) diffs++;
            prev[p_idx] = b;
            if (p_idx < K_eff) u_hat[p_idx] = b;
        }
        if (it >= 1 && diffs == 0) break;
    }
    free(ls0); free(ls1); free(lp1); free(lp2); free(la1); free(la2);
    free(app); free(ext); free(pi_map); free(prev);
    return it_used;
}

/* ======================== 精确 1..4 阶 Hermitian Jacobi SVD (用于 2x2 / 4x2 / 4x4 真实奇异值与 RI 判决) ======================== */
static void nr_hermitian_svd(const C2 *H, int n_rx, int n_lay, double *sig_out) {
    for (int i = 0; i < 4; i++) sig_out[i] = 0.0;
    if (n_rx <= 0 || n_lay <= 0 || n_lay > 4) return;
    C2 G[4][4];
    for (int i = 0; i < n_lay; i++) {
        for (int j = 0; j < n_lay; j++) {
            C2 acc = c2(0.0, 0.0);
            for (int r = 0; r < n_rx; r++)
                acc = c2add(acc, c2mul(c2conj(H[r * n_lay + i]), H[r * n_lay + j]));
            G[i][j] = acc;
        }
    }
    for (int sw = 0; sw < 10; sw++) {
        for (int p = 0; p < n_lay; p++) {
            for (int q = p + 1; q < n_lay; q++) {
                double mag = c2abs(G[p][q]);
                if (mag < 1e-13) continue;
                double app = G[p][p].re, aqq = G[q][q].re;
                double tau = (aqq - app) / (2.0 * mag);
                double t = (tau >= 0.0) ? (1.0 / (tau + sqrt(1.0 + tau * tau)))
                                        : (-1.0 / (-tau + sqrt(1.0 + tau * tau)));
                double c = 1.0 / sqrt(1.0 + t * t);
                double sv = t * c;
                /* 精确 Hermitian Jacobi: J = [[c, s], [-s*, c]], s = sv * G_pq / |G_pq| => (J^H G J)_pq = 0 */
                C2 sv_ph = c2(sv * G[p][q].re / mag, sv * G[p][q].im / mag); /* s */
                C2 sv_nc = c2(-sv_ph.re, sv_ph.im);                           /* -s* */
                for (int k = 0; k < n_lay; k++) {
                    C2 gp = G[p][k], gq = G[q][k];
                    G[p][k] = c2add(c2scale(gp, c), c2mul(c2scale(sv_ph, -1.0), gq));
                    G[q][k] = c2add(c2mul(c2conj(sv_ph), gp), c2scale(gq, c));
                }
                for (int k = 0; k < n_lay; k++) {
                    C2 gp = G[k][p], gq = G[k][q];
                    G[k][p] = c2add(c2scale(gp, c), c2mul(gq, sv_nc));
                    G[k][q] = c2add(c2mul(gp, sv_ph), c2scale(gq, c));
                }
                G[p][q] = c2(0.0, 0.0);
                G[q][p] = c2(0.0, 0.0);
            }
        }
    }
    for (int i = 0; i < n_lay; i++) sig_out[i] = sqrt(fmax(0.0, G[i][i].re));
    for (int i = 0; i < n_lay; i++) {
        for (int j = i + 1; j < n_lay; j++) {
            if (sig_out[j] > sig_out[i]) {
                double tmp = sig_out[i]; sig_out[i] = sig_out[j]; sig_out[j] = tmp;
            }
        }
    }
}

/* ======================== 内部核心: 带复用 NrLdpc 的单 TB 运行 ======================== */
static int nr_run_internal(const NrCfg *cfg, const PathList *pl,
                           NrLdpc *ldpc_cached, uint64_t seed, NrResult *out) {
    memset(out, 0, sizeof(*out));
    int qm = 2; double rate = 0.5;
    if (nr_mcs_lookup(cfg->mcs_table, cfg->mcs, &qm, &rate) != 0) return -1;

    int n_prb = cfg->n_prb > 0 ? cfg->n_prb : 12;
    int n_sym = cfg->n_sym > 1 ? cfg->n_sym : 12;
    int is_lte = (cfg->rat_mode == 1) ? 1 : 0;
    int n_rx  = (cfg->n_rx == 2 || cfg->n_rx == 4) ? cfg->n_rx : 1;
    int n_lay = (cfg->n_layers >= 1 && cfg->n_layers <= 4) ? cfg->n_layers : 1;
    if (n_lay > n_rx) n_lay = n_rx;
    if (n_lay == 3) n_lay = 2; /* 支持 1/2/4 层 (SISO / 2x2 / 4x2 / 4x4) */
    double scs_hz = is_lte ? 15e3 : ((cfg->scs_khz > 0.0 ? cfg->scs_khz : 30.0) * 1e3);
    out->auto_ri_dropped = 0;
    if (cfg->auto_ri_en && n_lay >= 2 && pl && pl->n > 0) {
        /* 闭环自动 RI 降秩预判: 在 8 个代表性子载波上做 Hermitian Jacobi SVD 检查物理秩 */
        int n_chk = 12;
        float hChkI[12 * 4 * 4], hChkQ[12 * 4 * 4];
        chan_cfr_mimo(pl, n_chk, scs_hz, n_rx, n_lay, cfg->remove_tau0, hChkI, hChkQ);
        double s_avg[4] = {0, 0, 0, 0};
        for (int k = 0; k < n_chk; k++) {
            C2 Hk[16];
            for (int r = 0; r < n_rx; r++)
                for (int l = 0; l < n_lay; l++)
                    Hk[r * n_lay + l] = c2(hChkI[(k * n_rx + r) * n_lay + l], hChkQ[(k * n_rx + r) * n_lay + l]);
            double sv[4] = {0, 0, 0, 0};
            nr_hermitian_svd(Hk, n_rx, n_lay, sv);
            for (int l = 0; l < n_lay; l++) s_avg[l] += sv[l];
        }
        int eff_ri = 1;
        for (int l = 1; l < n_lay; l++) {
            if (s_avg[0] > 1e-9 && (s_avg[l] / s_avg[0]) > 0.14) eff_ri = l + 1;
        }
        if (eff_ri == 3) eff_ri = 2; /* 映射到合法层数 1/2/4 */
        if (eff_ri < n_lay) {
            n_lay = eff_ri;
            out->auto_ri_dropped = 1;
        }
    }
    out->rat_mode = is_lte;
    out->n_layers_used = n_lay;

    /* 统一口径: 第 0 符号放 DM-RS (整符号 12 RE 作为导频/CDM开销), 其余 n_sym-1 符号全放数据 */
    int n_data_sym = n_sym - 1;
    int n_sc = n_prb * 12;
    int n_data_re = n_sc * n_data_sym;
    int G_total = n_data_re * qm * n_lay;

    int tbs = nr_tbs(n_prb, n_sym, 12, 0, qm, rate, n_lay);
    if (tbs <= 0) return -1;
    int bg = nr_pick_bg(tbs, rate);

    /* 1. TB CRC (TS 38.212 §7.2.1: A <= 3824 用 CRC16, A > 3824 用 CRC24A) */
    int tb_crc_len = (tbs <= 3824) ? 16 : 24;
    int B = tbs + tb_crc_len;
    int Kcb = is_lte ? 6144 : ((bg == 1) ? 8448 : 3840); /* TS 36.212 §5.1.2: LTE Turbo Z_max=6144; NR BG1=8448, BG2=3840 */
    int C = 1, Bp = B;
    if (B > Kcb) {
        C = (B + (Kcb - 24) - 1) / (Kcb - 24);
        Bp = B + C * 24;
    }
    int Kp = Bp / C;
    int kb = (bg == 1) ? 22 : ((B > 640) ? 10 : ((B > 560) ? 9 : ((B > 192) ? 8 : 6)));
    int zc = 0;
    int iLS = nrldpc_pick_zc(bg, kb, Kp, &zc);
    if (iLS < 0) return -1;

    NrLdpc *ldpc = (ldpc_cached && ldpc_cached->bg == bg && ldpc_cached->zc == zc) ? ldpc_cached : NULL;
    int own_ldpc = 0;
    if (!ldpc) {
        ldpc = nrldpc_create(bg, iLS, zc);
        if (!ldpc) return -1;
        own_ldpc = 1;
    }
    int K = ldpc->k;
    int Ncb = ldpc->n;
    out->tx_cb_k   = K;
    out->tx_cb_kp  = Kp;
    out->tx_cb_ncb = Ncb;
    for (int rvi = 0; rvi < 4; rvi++) out->tx_rm_k0[rvi] = rm_k0(bg, rvi, zc, Ncb);

    /* 2. 生成随机 TB 比特 + 附加 TB CRC + 码块分段 + LDPC 编码 */
    Em3dRng rng = { seed ? seed : 0xCAFEBABEULL };
    int lte_K_qpp = 0, lte_f1 = 0, lte_f2 = 0, lte_N_w = 0;
    if (is_lte) {
        lte_turbo_pick_qpp(Kp, &lte_K_qpp, &lte_f1, &lte_f2);
        lte_N_w = 3 * lte_K_qpp + 12;
        out->tx_cb_k   = lte_K_qpp;
        out->tx_cb_ncb = lte_N_w;
    }
    uint8_t *tb_bits = (uint8_t *)malloc((size_t)B);
    uint8_t **cb_coded = (uint8_t **)calloc((size_t)C, sizeof(uint8_t *));
    float   **cb_llr_buf = (float **)calloc((size_t)C, sizeof(float *));
    uint8_t *tx_coded = (uint8_t *)malloc((size_t)G_total);
    uint8_t *scram_bits = (uint8_t *)malloc((size_t)G_total);
    float   *txI = (float *)malloc((size_t)(n_data_re * n_lay) * sizeof(float));
    float   *txQ = (float *)malloc((size_t)(n_data_re * n_lay) * sizeof(float));
    float   *hTrueI = (float *)malloc((size_t)(n_sc * n_rx * n_lay) * sizeof(float));
    float   *hTrueQ = (float *)malloc((size_t)(n_sc * n_rx * n_lay) * sizeof(float));
    float   *rx_llr_all = (float *)malloc((size_t)G_total * sizeof(float));

    if (!tb_bits || !cb_coded || !cb_llr_buf || !tx_coded || !scram_bits ||
        !txI || !txQ || !hTrueI || !hTrueQ || !rx_llr_all) {
        free(tb_bits); free(cb_coded); free(cb_llr_buf); free(tx_coded); free(scram_bits);
        free(txI); free(txQ); free(hTrueI); free(hTrueQ); free(rx_llr_all);
        if (own_ldpc) nrldpc_destroy(ldpc);
        return -1;
    }

    for (int i = 0; i < tbs; i++) tb_bits[i] = (uint8_t)(em3d_rng_u64(&rng) & 1ULL);
    uint32_t tbcrc = (tb_crc_len == 16) ? nr_crc16(tb_bits, tbs) : nr_crc24a(tb_bits, tbs);
    for (int i = 0; i < tb_crc_len; i++)
        tb_bits[tbs + i] = (uint8_t)((tbcrc >> (tb_crc_len - 1 - i)) & 1u);

    int ok_alloc = 1;
    int s_pos = 0;
    for (int r = 0; r < C; r++) {
        int cb_len_use = is_lte ? lte_N_w : Ncb;
        int u_len_use  = is_lte ? (lte_K_qpp > Kp ? lte_K_qpp : Kp) : K;
        cb_coded[r]   = (uint8_t *)malloc((size_t)cb_len_use);
        cb_llr_buf[r] = (float *)calloc((size_t)cb_len_use, sizeof(float));
        uint8_t *u = (uint8_t *)calloc((size_t)u_len_use, 1);
        uint8_t *x = is_lte ? NULL : (uint8_t *)calloc((size_t)(ldpc->nb * zc), 1);
        if (!cb_coded[r] || !cb_llr_buf[r] || !u || (!is_lte && !x)) {
            free(u); free(x); ok_alloc = 0; break;
        }
        int take = (C == 1) ? B : (Kp - 24);
        for (int i = 0; i < take && s_pos < B; i++) u[i] = tb_bits[s_pos++];
        if (C > 1) {
            uint32_t cbcrc = nr_crc24b(u, take);
            for (int i = 0; i < 24; i++) u[take + i] = (uint8_t)((cbcrc >> (23 - i)) & 1u);
        }
        if (is_lte) {
            lte_turbo_encode_cb(u, Kp, lte_K_qpp, lte_f1, lte_f2, cb_coded[r]);
        } else {
            nrldpc_encode(ldpc, u, x);
            memcpy(cb_coded[r], &x[2 * zc], (size_t)Ncb);
        }
        free(u); free(x);
    }
    if (!ok_alloc) goto cleanup_fail;

    /* 3. 生成宽带多天线空间信道 H_true(f_k) + 3GPP Type I PMI 码本搜索与可选闭环预编码 */
    chan_cfr_mimo(pl, n_sc, scs_hz, n_rx, n_lay, cfg->remove_tau0, hTrueI, hTrueQ);
    int pmi_best = 0;
    float pmi_sinr4[4] = {0, 0, 0, 0};
    float pmi_gain_db = 0.0f;
    C2 pmi_W[4];
    C2 pmi_W4[16];
    nr_pmi_codeword(n_lay, 0, pmi_W);
    nr_pmi_codeword_4tx(is_lte, n_lay, 0, pmi_W4);
    if (n_rx >= 4) {
        double nvar_pmi = pow(10.0, -cfg->snr_db / 10.0);
        float *h4I = (float *)malloc((size_t)(n_sc * n_rx * 4) * sizeof(float));
        float *h4Q = (float *)malloc((size_t)(n_sc * n_rx * 4) * sizeof(float));
        if (h4I && h4Q) {
            chan_cfr_mimo(pl, n_sc, scs_hz, n_rx, 4, cfg->remove_tau0, h4I, h4Q);
            pmi_best = nr_search_pmi_4tx(is_lte, h4I, h4Q, n_sc, n_rx, n_lay, nvar_pmi, pmi_sinr4, &pmi_gain_db);
            nr_pmi_codeword_4tx(is_lte, n_lay, pmi_best, pmi_W4);
            for (int r = 0; r < 2; r++)
                for (int c = 0; c < 2; c++)
                    pmi_W[r * 2 + c] = pmi_W4[r * 4 + c];
            if (cfg->pmi_precoding_en) {
                /* 4Tx 真实发端闭环预编码: H_eff(k) = H_4port(k) * W_4tx(PMI) */
                for (int sc = 0; sc < n_sc; sc++) {
                    for (int r = 0; r < n_rx; r++) {
                        for (int l = 0; l < n_lay; l++) {
                            C2 heff = c2(0.0, 0.0);
                            for (int t = 0; t < 4; t++) {
                                C2 ht = c2(h4I[(sc * n_rx + r) * 4 + t], h4Q[(sc * n_rx + r) * 4 + t]);
                                heff = c2add(heff, c2mul(ht, pmi_W4[t * 4 + l]));
                            }
                            int idx = (sc * n_rx + r) * n_lay + l;
                            hTrueI[idx] = (float)heff.re;
                            hTrueQ[idx] = (float)heff.im;
                        }
                    }
                }
            }
        }
        free(h4I); free(h4Q);
    } else if (n_rx >= 2) {
        double nvar_pmi = pow(10.0, -cfg->snr_db / 10.0);
        float *h2I = (float *)malloc((size_t)(n_sc * n_rx * 2) * sizeof(float));
        float *h2Q = (float *)malloc((size_t)(n_sc * n_rx * 2) * sizeof(float));
        if (h2I && h2Q) {
            chan_cfr_mimo(pl, n_sc, scs_hz, n_rx, 2, cfg->remove_tau0, h2I, h2Q);
            pmi_best = nr_search_pmi(h2I, h2Q, n_sc, n_rx, 2, n_lay, nvar_pmi, pmi_sinr4, &pmi_gain_db);
            nr_pmi_codeword(n_lay, pmi_best, pmi_W);
            if (cfg->pmi_precoding_en && n_lay <= 2) {
                /* 真实发端闭环预编码: H_eff(k) = H_2port(k) * W_PMI */
                for (int sc = 0; sc < n_sc; sc++) {
                    for (int r = 0; r < n_rx; r++) {
                        C2 h0 = c2(h2I[(sc * n_rx + r) * 2 + 0], h2Q[(sc * n_rx + r) * 2 + 0]);
                        C2 h1 = c2(h2I[(sc * n_rx + r) * 2 + 1], h2Q[(sc * n_rx + r) * 2 + 1]);
                        for (int l = 0; l < n_lay; l++) {
                            C2 heff = c2add(c2mul(h0, pmi_W[l]), c2mul(h1, pmi_W[2 + l]));
                            int idx = (sc * n_rx + r) * n_lay + l;
                            hTrueI[idx] = (float)heff.re;
                            hTrueQ[idx] = (float)heff.im;
                        }
                    }
                }
            }
        }
        free(h2I); free(h2Q);
    }
    for (int i = 0; i < 16; i++) {
        out->csi_pmi_w4_re[i] = (float)pmi_W4[i].re;
        out->csi_pmi_w4_im[i] = (float)pmi_W4[i].im;
    }

    /* 4. TS 38.212 §5.4.2.1 gamma 规则分配每个码块的 E_r (保证是 n_lay * qm 的整数倍) */
    int nl_qm = n_lay * qm;
    int g_prime = G_total / nl_qm;
    int gamma = g_prime % C;
    int *E_cb = (int *)malloc((size_t)C * sizeof(int));
    if (!E_cb) goto cleanup_fail;
    for (int r = 0; r < C; r++) {
        E_cb[r] = nl_qm * ((r <= C - gamma - 1) ? (g_prime / C) : ((g_prime + C - 1) / C));
    }

    /* 5. HARQ 循环 (1 次传输 或 HARQ-CC {0,0,0,0} / HARQ-IR {0,2,3,1}) */
    static const int rv_ir[4] = { 0, 2, 3, 1 };
    int max_tx = (cfg->harq_mode == NR_HARQ_NONE) ? 1 : (cfg->max_retx > 0 && cfg->max_retx <= 4 ? cfg->max_retx : 4);
    double eff_snr_db = cfg->snr_db;
    if (cfg->snr_from_rt3 && pl && pl->n > 0 && isfinite(pl->total_dbm)) {
        /* 3GPP TS 38.101/38.104 精确热噪声与载波 PSD 链路预算:
         * N0(dBm) = -174 + 10*log10(BW_alloc_Hz) + NF(7 dB),
         * 100 MHz (273 PRB @ 30kHz) 载波总发射功率按分配 PRB 比例分摊: P_alloc = P_rx_wb + 10*log10(n_prb / 273) */
        double bw_hz = (double)n_sc * scs_hz;
        double noise_dbm = -174.0 + 10.0 * log10(fmax(1e3, bw_hz)) + 7.0;
        double alloc_db = (n_prb < 273) ? (10.0 * log10((double)n_prb / 273.0)) : 0.0;
        eff_snr_db = (pl->total_dbm + alloc_db) - noise_dbm;
        if (eff_snr_db < -8.0) eff_snr_db = -8.0;
        if (eff_snr_db > 35.0) eff_snr_db = 35.0;
    }
    double snr_lin = pow(10.0, eff_snr_db / 10.0);
    double nvar_true = 1.0 / snr_lin;
    double sigma_axis = sqrt(0.5 * nvar_true);

    /* 可选有色空间干扰矢量 h_intf[r] */
    int has_interf = (cfg->interf_inr_db > -80.0 && n_rx >= 2);
    double intf_amp = has_interf ? sqrt(nvar_true * pow(10.0, cfg->interf_inr_db / 10.0)) : 0.0;
    C2 h_intf[MIMO_MAX_RX];
    for (int r = 0; r < n_rx; r++) {
        double ph = -PI3 * (double)r * sin(cfg->interf_aoa_rad);
        h_intf[r] = c2(intf_amp * cos(ph), intf_amp * sin(ph));
    }

    int tb_crc_pass = 0;
    int tx_cnt = 0;
    double ce_mse_acc = 0.0, ne_var_acc = 0.0, iters_acc = 0.0;
    uint8_t *rx_tb_bits = (uint8_t *)calloc((size_t)B, 1);

    /* DM-RS 导频索引: 每 PRB 6 个偶数子载波 (0,2,4,6,8,10), 双层用 FD-CDM2 正交解扩 */
    int n_pil = n_prb * 6;
    int *p_sc = (int *)malloc((size_t)n_pil * sizeof(int));
    for (int rb = 0; rb < n_prb; rb++)
        for (int k = 0; k < 6; k++) p_sc[rb * 6 + k] = rb * 12 + 2 * k;

    C2 *h_est_all = (C2 *)calloc((size_t)(n_sc * n_rx * n_lay), sizeof(C2));
    C2 *h_raw_pil = (C2 *)calloc((size_t)(n_pil * n_rx * n_lay), sizeof(C2));
    C2 *h_mmse_pil = (C2 *)calloc((size_t)(n_pil * n_rx * n_lay), sizeof(C2));
    NeCovMat *rb_rn_raw = (NeCovMat *)calloc((size_t)n_prb, sizeof(NeCovMat));
    NeCovMat *rb_rn_smt = (NeCovMat *)calloc((size_t)n_prb, sizeof(NeCovMat));
    NeCovMat *rb_rn_fin = (NeCovMat *)calloc((size_t)n_prb, sizeof(NeCovMat));
    uint8_t  *gold_dmrs = (uint8_t *)malloc((size_t)(n_pil * 2));

    if (!rx_tb_bits || !p_sc || !h_est_all || !h_raw_pil || !h_mmse_pil ||
        !rb_rn_raw || !rb_rn_smt || !rb_rn_fin || !gold_dmrs) {
        free(E_cb); free(rx_tb_bits); free(p_sc); free(h_est_all); free(h_raw_pil);
        free(h_mmse_pil); free(rb_rn_raw); free(rb_rn_smt); free(rb_rn_fin); free(gold_dmrs);
        goto cleanup_fail;
    }

    double const_cap_err = 0.0, const_cap_sig = 0.0;
    int n_const_cap = 0;
    uint8_t ne_imask[275];
    memset(ne_imask, 0, sizeof(ne_imask));
    for (int tx = 0; tx < max_tx; tx++) {
        tx_cnt = tx + 1;
        int rv_cur = (cfg->harq_mode == NR_HARQ_IR) ? rv_ir[tx & 3]
                   : ((cfg->harq_mode == NR_HARQ_CC) ? 0 : cfg->rv);

        int probe_sc = cfg->probe_sc;
        if (probe_sc < 0) probe_sc = 0;
        if (probe_sc >= n_sc) probe_sc = n_sc - 1;
        int probe_p_near = 0;
        {
            int best_d = 999999;
            for (int p = 0; p < n_pil; p++) {
                int d = abs(p_sc[p] - probe_sc);
                if (d < best_d) { best_d = d; probe_p_near = p; }
            }
        }

        /* 5a. 速率匹配 + Gold 加扰 + 3GPP Gray-QAM 调制 */
        int g_off = 0;
        for (int r = 0; r < C; r++) {
            if (is_lte) lte_turbo_rm(cb_coded[r], Kp, lte_K_qpp, lte_N_w, rv_cur, E_cb[r], &tx_coded[g_off]);
            else        rate_match_cb(cb_coded[r], Ncb, K, Kp, zc, bg, rv_cur, E_cb[r], qm, &tx_coded[g_off]);
            g_off += E_cb[r];
        }
        /* 精确 3GPP PDSCH 加扰初始化: NR TS 38.211 §7.3.1.1 | LTE TS 36.211 §6.3.1 */
        uint32_t n_rnti_pdsch = 0x1234u;
        uint32_t c_init_data = is_lte
            ? (uint32_t)((((uint64_t)n_rnti_pdsch << 14) + ((uint64_t)(tx & 9) << 9) + (uint64_t)(cfg->n_id % 504)) & 0x7FFFFFFFu)
            : (uint32_t)((((uint64_t)n_rnti_pdsch << 15) + (uint64_t)(cfg->n_id & 0x3FF)) & 0x7FFFFFFFu);
        gold_generate(c_init_data, 1600, G_total, scram_bits);
        if (tx == 0) {
            NrScProbe *sp = &out->sc_probe;
            memset(sp, 0, sizeof(*sp));
            sp->valid = 1;
            sp->sc = probe_sc;
            sp->rb = probe_sc / 12;
            sp->re_in_rb = probe_sc % 12;
            sp->n_rx = n_rx; sp->n_lay = n_lay; sp->qm = qm;
            sp->freq_offset_mhz = (float)(((double)probe_sc - 0.5 * (double)n_sc) * scs_hz * 1e-6);
            int bit_base = probe_sc * n_lay * qm;
            for (int b = 0; b < n_lay * qm && b < 16 && (bit_base + b) < G_total; b++) {
                sp->tx_coded_bits[b] = tx_coded[bit_base + b] & 1u;
                sp->scram_bits[b]    = scram_bits[bit_base + b] & 1u;
            }
        }
        for (int i = 0; i < G_total; i++) tx_coded[i] ^= scram_bits[i];
        nr_mod_map(tx_coded, n_data_re * n_lay, qm, txI, txQ);

        /* 5b. 连续全链路前端: 时域 OFDM+CP 粗同步 -> RF/ADC -> 两级 CFO/STO 估计与补偿 -> RAWCE -> 2D 频/时域 CE */
        double fc_hz_tx = (pl && pl->freq_ghz > 0.1) ? (pl->freq_ghz * 1e9) : 3.5e9;
        double fd_hz_tx = (cfg->ue_speed_kmh / 3.6) * fc_hz_tx / 299792458.0;
        double cfo_tot_tx = cfg->cfo_hz + 0.35 * fd_hz_tx;
        double t_sym_dur = 1.0714285714 / scs_hz; /* 5G NR 正常 CP 单符号时长 */
        double dt_dmrs = 9.0 * t_sym_dur;         /* 前导 DM-RS l0=2 与附加 DM-RS l1=11 间隔 9 符号 */
        double sto_true_samp = cfg->sto_samples;
        double sto_slope_true = -2.0 * PI3 * sto_true_samp / 128.0;
        double q_step_rf = (cfg->adc_bits > 0) ? (3.5 / (double)(1 << (cfg->adc_bits - 1))) : 0.0;

        /* 5b-0. 第一级同步: 真实 128 点 IFFT 时域 OFDM + 16 点 CP + 真实 CFO/STO/AWGN/ADC -> van de Beek ML 粗同步 */
        double cfo_coarse_tx = 0.0;
        if (tx == 0) {
            double p_peak = 0.0, p_sum = 0.0, q_err_sum = 0.0;
            int n_adc_clip = 0;
            int nfft_vis = 128;
            int nuse = n_sc < 96 ? n_sc : 96;
            double fft_re[128] = {0}, fft_im[128] = {0};
            for (int k = 0; k < nuse; k++) {
                int hidx = (k * n_rx + 0) * n_lay + 0;
                int tidx = (k < n_data_re) ? (k * n_lay) : 0;
                double s_r = (k < n_data_re) ? (double)txI[tidx] : 0.707;
                double s_i = (k < n_data_re) ? (double)txQ[tidx] : -0.707;
                fft_re[k] = (double)hTrueI[hidx] * s_r - (double)hTrueQ[hidx] * s_i;
                fft_im[k] = (double)hTrueI[hidx] * s_i + (double)hTrueQ[hidx] * s_r;
            }
            fft128_radix2(fft_re, fft_im, 1);
            double inv_norm = 1.0 / sqrt((double)(nuse > 1 ? nuse : 1));
            double pa_re[128] = {0}, pa_im[128] = {0};
            double pa_sat = (cfg->pa_ibo_db > 0.05) ? pow(10.0, cfg->pa_ibo_db / 20.0) : 0.0;
            for (int n = 0; n < nfft_vis; n++) {
                double re = fft_re[n] * inv_norm;
                double im = fft_im[n] * inv_norm;
                /* 可选 CFR 削峰 (降低 PAPR 约 2~3 dB) */
                if (cfg->cfr_en) {
                    double mag = hypot(re, im);
                    double cfr_lim = 1.85;
                    if (mag > cfr_lim) { double sc_c = cfr_lim / mag; re *= sc_c; im *= sc_c; }
                }
                /* 可选功放 Rapp 非线性模型 (p=2): g(A) = A / (1 + (A/A_sat)^4)^(1/4) */
                if (pa_sat > 0.0) {
                    double mag = hypot(re, im);
                    double ratio = mag / pa_sat;
                    double r4 = ratio * ratio * ratio * ratio;
                    double gain = 1.0 / pow(1.0 + r4, 0.25);
                    re *= gain; im *= gain;
                }
                pa_re[n] = re; pa_im[n] = im;
                double p0 = re * re + im * im;
                p_sum += p0;
                if (p0 > p_peak) p_peak = p0;
                if (q_step_rf > 0.0) {
                    double lim = 3.5;
                    if (fabs(re) >= lim || fabs(im) >= lim) n_adc_clip++;
                    double qr = fmax(-lim, fmin(lim, round(re / q_step_rf) * q_step_rf));
                    double qi = fmax(-lim, fmin(lim, round(im / q_step_rf) * q_step_rf));
                    q_err_sum += (re - qr) * (re - qr) + (im - qi) * (im - qi);
                    re = qr; im = qi;
                }
                out->td_i[n] = (float)re;
                out->td_q[n] = (float)im;
            }
            double p_avg = p_sum / (double)nfft_vis;
            out->papr_db = (p_avg > 1e-12) ? (float)(10.0 * log10(p_peak / p_avg)) : 0.0f;
            out->adc_clip_pct = (float)(100.0 * (double)n_adc_clip / (double)nfft_vis);
            out->adc_sqnr_db = (cfg->adc_bits > 0 && q_err_sum > 1e-12)
                ? (float)(10.0 * log10(p_sum / q_err_sum))
                : (cfg->adc_bits > 0 ? (float)(6.02 * cfg->adc_bits + 1.76 - 10.0) : 96.0f);
            /* 计算 PA 非线性引起的带外邻道泄漏比 ACLR (dB) */
            if (pa_sat > 0.0) {
                fft128_radix2(pa_re, pa_im, 0);
                double p_in = 0.0, p_oob = 0.0;
                for (int k = 0; k < nfft_vis; k++) {
                    double pk = pa_re[k] * pa_re[k] + pa_im[k] * pa_im[k];
                    if (k < nuse) p_in += pk; else p_oob += pk;
                }
                out->pa_aclr_db = (float)(10.0 * log10(fmax(1e-8, p_in / fmax(1e-12, p_oob))));
            } else {
                out->pa_aclr_db = 60.0f;
            }

            const int cp_len = 16;
            const int stream_len = 224;
            double rx_re[224], rx_im[224];
            double sig_rms = sqrt(fmax(1e-9, p_avg));
            double n_sig = sig_rms * sqrt(0.5 / fmax(1e-6, snr_lin));
            int d_true = 28 + (int)round(sto_true_samp);
            if (d_true < 4) d_true = 4;
            if (d_true > 56) d_true = 56;
            double fs_sync = 128.0 * scs_hz;
            for (int n = 0; n < stream_len; n++) {
                double sr, si;
                if (n >= d_true && n < d_true + cp_len) {
                    int src_i = 128 - cp_len + (n - d_true);
                    sr = (double)out->td_i[src_i]; si = (double)out->td_q[src_i];
                } else if (n >= d_true + cp_len && n < d_true + cp_len + 128) {
                    int src_i = n - (d_true + cp_len);
                    sr = (double)out->td_i[src_i]; si = (double)out->td_q[src_i];
                } else {
                    double g0, g1; em3d_rng_gauss2(&rng, &g0, &g1);
                    sr = g0 * sig_rms * 0.70710678; si = g1 * sig_rms * 0.70710678;
                }
                double ph = 2.0 * PI3 * cfo_tot_tx * (double)n / fs_sync;
                double cph = cos(ph), sph = sin(ph);
                double n0, n1; em3d_rng_gauss2(&rng, &n0, &n1);
                double xr = (sr * cph - si * sph) + n_sig * n0;
                double xi = (sr * sph + si * cph) + n_sig * n1;
                if (q_step_rf > 0.0) {
                    xr = fmax(-3.5, fmin(3.5, round(xr / q_step_rf) * q_step_rf));
                    xi = fmax(-3.5, fmin(3.5, round(xi / q_step_rf) * q_step_rf));
                }
                rx_re[n] = xr; rx_im[n] = xi;
            }
            int best_d = 28;
            double best_lam = -1.0, best_gr = 1.0, best_gi = 0.0;
            for (int d = 0; d < 64; d++) {
                double gr = 0.0, gi = 0.0, pwr = 0.0;
                for (int m = 0; m < cp_len; m++) {
                    double ar = rx_re[d + m], ai = rx_im[d + m];
                    double br = rx_re[d + m + 128], bi = rx_im[d + m + 128];
                    gr += ar * br + ai * bi;
                    gi += ai * br - ar * bi;
                    pwr += 0.5 * (ar * ar + ai * ai + br * br + bi * bi);
                }
                double gmag = hypot(gr, gi);
                double lam = (pwr > 1e-12) ? (gmag / pwr) : 0.0;
                out->cp_gamma[d] = (float)gmag;
                out->cp_phi[d]   = (float)pwr;
                out->cp_corr[d]  = (float)fmax(0.0, fmin(1.0, lam));
                if (lam > best_lam) { best_lam = lam; best_d = d; best_gr = gr; best_gi = gi; }
            }
            out->sto_cp_peak_idx = best_d;
            out->sto_coarse_samp = (float)(best_d - 28);
            out->cp_phase_rad    = (float)atan2(best_gi, best_gr);
            cfo_coarse_tx = -scs_hz / (2.0 * PI3) * (double)out->cp_phase_rad;

            /* 真实 3GPP 小区搜索: 4G LTE (63点 Zadoff-Chu PSS, PCI 0..503) vs 5G NR (127点 m-序列 PSS, PCI 0..1007) */
            if (is_lte) {
                /* 3GPP TS 36.211 §6.11.1.1: 精确 62 激活子载波 Zadoff-Chu PSS (n=0..61, 跳过 DC 载波 n=31) */
                static const int zc_u[3] = { 25, 29, 34 };
                int pci_true = ((cfg->n_id % 504) + 504) % 504;
                int nid2_true = pci_true % 3;
                int nid1_true = pci_true / 3;
                double pss_sig = sqrt(0.5 / fmax(1e-6, snr_lin));
                C2 zc_rx[62];
                int ut = zc_u[nid2_true];
                for (int n = 0; n < 62; n++) {
                    double idx = (n <= 30) ? (double)(n * (n + 1)) : (double)((n + 1) * (n + 2));
                    double ph = -PI3 * (double)ut * idx / 63.0;
                    double g0, g1; em3d_rng_gauss2(&rng, &g0, &g1);
                    zc_rx[n] = c2(cos(ph) + pss_sig * g0, sin(ph) + pss_sig * g1);
                }
                int best_nid2 = 0; double best_pc = -1e9;
                for (int cand = 0; cand < 3; cand++) {
                    int uc = zc_u[cand];
                    C2 acc = c2(0.0, 0.0);
                    for (int n = 0; n < 62; n++) {
                        double idx = (n <= 30) ? (double)(n * (n + 1)) : (double)((n + 1) * (n + 2));
                        double ph = -PI3 * (double)uc * idx / 63.0;
                        acc = c2add(acc, c2mul(zc_rx[n], c2(cos(ph), -sin(ph))));
                    }
                    double norm_c = c2abs(acc) / 62.0;
                    out->pss_corr[cand] = (float)norm_c;
                    if (norm_c > best_pc) { best_pc = norm_c; best_nid2 = cand; }
                }
                out->pss_nid2_est = best_nid2;
                /* 3GPP TS 36.211 §6.11.2.1: 精确 LTE SSS (s̃/c̃/z̃ 31点 m-序列 + Table 6.11.2.1-1 m0/m1 映射) */
                uint8_t xs[36] = {0,0,0,0,1}, xc[36] = {0,0,0,0,1}, xz[36] = {0,0,0,0,1};
                for (int i = 0; i < 26; i++) {
                    xs[i + 5] = (uint8_t)((xs[i + 2] + xs[i]) & 1u);
                    xc[i + 5] = (uint8_t)((xc[i + 3] + xc[i]) & 1u);
                    xz[i + 5] = (uint8_t)((xz[i + 4] + xz[i + 2] + xz[i + 1] + xz[i]) & 1u);
                }
                int qp_t = nid1_true / 30;
                int q_t  = (nid1_true + qp_t * (qp_t + 1) / 2) / 30;
                int mp_t = nid1_true + q_t * (q_t + 1) / 2;
                int m0_t = mp_t % 31;
                int m1_t = (m0_t + mp_t / 31 + 1) % 31;
                double sss_rx[62];
                for (int n = 0; n < 31; n++) {
                    double s0 = (1.0 - 2.0 * (double)xs[(n + m0_t) % 31]) * (1.0 - 2.0 * (double)xc[(n + nid2_true) % 31]);
                    double s1 = (1.0 - 2.0 * (double)xs[(n + m1_t) % 31]) * (1.0 - 2.0 * (double)xc[(n + nid2_true + 3) % 31])
                              * (1.0 - 2.0 * (double)xz[(n + (m0_t % 8)) % 31]);
                    double g0, g1; em3d_rng_gauss2(&rng, &g0, &g1);
                    sss_rx[2 * n]     = s0 + pss_sig * g0;
                    sss_rx[2 * n + 1] = s1 + pss_sig * g1;
                }
                int best_nid1 = nid1_true; double best_sc = -1e9;
                int lcands[5] = { nid1_true, (nid1_true + 1) % 168, (nid1_true + 13) % 168, (nid1_true + 56) % 168, (nid1_true + 112) % 168 };
                for (int ci = 0; ci < 5; ci++) {
                    int c1 = lcands[ci];
                    int qp = c1 / 30, qc = (c1 + qp * (qp + 1) / 2) / 30;
                    int mp = c1 + qc * (qc + 1) / 2;
                    int m0 = mp % 31, m1 = (m0 + mp / 31 + 1) % 31;
                    double acc = 0.0;
                    for (int n = 0; n < 31; n++) {
                        double s0 = (1.0 - 2.0 * (double)xs[(n + m0) % 31]) * (1.0 - 2.0 * (double)xc[(n + best_nid2) % 31]);
                        double s1 = (1.0 - 2.0 * (double)xs[(n + m1) % 31]) * (1.0 - 2.0 * (double)xc[(n + best_nid2 + 3) % 31])
                                  * (1.0 - 2.0 * (double)xz[(n + (m0 % 8)) % 31]);
                        acc += sss_rx[2 * n] * s0 + sss_rx[2 * n + 1] * s1;
                    }
                    if (acc > best_sc) { best_sc = acc; best_nid1 = c1; }
                }
                out->sss_nid1_est = best_nid1;
                out->pci_est = 3 * best_nid1 + best_nid2;
                out->pci_ok = (out->pci_est == pci_true) ? 1 : 0;
            } else {
                int pci_true = ((cfg->n_id % 1008) + 1008) % 1008;
                int nid2_true = pci_true % 3;
                int nid1_true = pci_true / 3;
                uint8_t x[127] = {0, 1, 1, 0, 1, 1, 1};
                for (int i = 0; i < 120; i++) x[i + 7] = (uint8_t)((x[i + 4] + x[i]) & 1u);
                double pss_rx[127];
                double pss_sig = sqrt(0.5 / fmax(1e-6, snr_lin));
                for (int n = 0; n < 127; n++) {
                    int m = (n + 43 * nid2_true) % 127;
                    double tx_s = 1.0 - 2.0 * (double)x[m];
                    double g0, g1; em3d_rng_gauss2(&rng, &g0, &g1);
                    pss_rx[n] = tx_s + pss_sig * g0;
                }
                int best_nid2 = 0; double best_pc = -1e9;
                for (int cand = 0; cand < 3; cand++) {
                    double acc = 0.0;
                    for (int n = 0; n < 127; n++) {
                        int m = (n + 43 * cand) % 127;
                        acc += pss_rx[n] * (1.0 - 2.0 * (double)x[m]);
                    }
                    double norm_c = fabs(acc) / 127.0;
                    out->pss_corr[cand] = (float)norm_c;
                    if (norm_c > best_pc) { best_pc = norm_c; best_nid2 = cand; }
                }
                out->pss_nid2_est = best_nid2;
                /* SSS 简化相关检测 N_ID^(1) (在真实值与 2 个邻近干扰假设间做 127 点 BPSK 相关) */
                uint8_t x0[127] = {1,0,0,0,0,0,0}, x1[127] = {1,0,0,0,0,0,0};
                for (int i = 0; i < 120; i++) {
                    x0[i + 7] = (uint8_t)((x0[i + 4] + x0[i]) & 1u);
                    x1[i + 7] = (uint8_t)((x1[i + 1] + x1[i]) & 1u);
                }
                int m0_t = 15 * (nid1_true / 112) + 5 * nid2_true;
                int m1_t = nid1_true % 112;
                double sss_rx[127];
                for (int n = 0; n < 127; n++) {
                    double s0 = 1.0 - 2.0 * (double)x0[(n + m0_t) % 127];
                    double s1 = 1.0 - 2.0 * (double)x1[(n + m1_t) % 127];
                    double g0, g1; em3d_rng_gauss2(&rng, &g0, &g1);
                    sss_rx[n] = s0 * s1 + pss_sig * g0;
                }
                int best_nid1 = 0; double best_sc = -1e9;
                /* 完整 336 组 TS 38.211 SSS 盲检相关 (N_ID^(1) = 0..335 全遍历) */
                for (int c1 = 0; c1 < 336; c1++) {
                    int m0 = 15 * (c1 / 112) + 5 * best_nid2;
                    int m1 = c1 % 112;
                    double acc = 0.0;
                    for (int n = 0; n < 127; n++) {
                        double s0 = 1.0 - 2.0 * (double)x0[(n + m0) % 127];
                        double s1 = 1.0 - 2.0 * (double)x1[(n + m1) % 127];
                        acc += sss_rx[n] * (s0 * s1);
                    }
                    if (acc > best_sc) { best_sc = acc; best_nid1 = c1; }
                }
                out->sss_nid1_est = best_nid1;
                out->pci_est = 3 * best_nid1 + best_nid2;
                out->pci_ok = (out->pci_est == pci_true) ? 1 : 0;
            }
            out->cfo_coarse_hz = (float)cfo_coarse_tx;
            out->doppler_hz = (float)fd_hz_tx;
        } else {
            cfo_coarse_tx = (double)out->cfo_coarse_hz;
        }

        /* 5b-1. 双符号 DM-RS (l0=2 前导 + l1=11 附加) 过真实信道 + STO + CFO + 噪声/色噪 + ADC 量化 -> RAWCE 解扰与 DeOCC */
        C2 *h_raw_pil_d1 = (C2 *)calloc((size_t)(n_pil * n_rx * n_lay), sizeof(C2));
        C2 *h_est_d1     = (C2 *)calloc((size_t)(n_sc * n_rx * n_lay), sizeof(C2));
        uint32_t c_init_dmrs = is_lte ? rawce_cinit_lte_crs(tx * 2, 0, cfg->n_id % 504, 1) : rawce_cinit_nr_pdsch(tx, 2, cfg->n_id, 0, 0);
        gold_generate(c_init_dmrs, 1600, n_pil * 2, gold_dmrs);
        uint8_t *gold_dmrs_l1 = (uint8_t *)malloc((size_t)(n_pil * 2));
        uint32_t c_init_dmrs_l1 = is_lte ? rawce_cinit_lte_crs(tx * 2 + 1, 4, cfg->n_id % 504, 1) : rawce_cinit_nr_pdsch(tx, 11, cfg->n_id, 0, 0);
        gold_generate(c_init_dmrs_l1, 1600, n_pil * 2, gold_dmrs_l1);
        double phi_dmrs_step = 2.0 * PI3 * cfo_tot_tx * dt_dmrs;
        C2 cfo_rot_l1 = c2(cos(phi_dmrs_step), sin(phi_dmrs_step));
        /* 第一级 CP 粗同步预补偿: 粗 CFO NCO + 粗 STO 频域去旋转 (在 RAWCE/CDM2 DeOCC 之前消除大时偏相移!) */
        double cfo_pre = cfg->cfo_comp_en ? cfo_coarse_tx : 0.0;
        double phi_pre_l1 = -2.0 * PI3 * cfo_pre * dt_dmrs;
        C2 pre_rot_l1 = c2(cos(phi_pre_l1), sin(phi_pre_l1));
        double sto_pre_samp = cfg->sto_comp_en ? (double)out->sto_coarse_samp : 0.0;
        double sto_pre_slope = 2.0 * PI3 * sto_pre_samp / 128.0;

        for (int p = 0; p < n_pil; p++) {
            int sc = p_sc[p];
            int rb = sc / 12;
            int rb_has_intf = has_interf &&
                (cfg->interf_rb_start < 0 || (rb >= cfg->interf_rb_start && rb < cfg->interf_rb_start + cfg->interf_rb_count));
            double intf_si = 0.0, intf_sq = 0.0, intf_si1 = 0.0, intf_sq1 = 0.0;
            if (rb_has_intf) {
                em3d_rng_gauss2(&rng, &intf_si, &intf_sq);
                intf_si *= 0.7071067811865475; intf_sq *= 0.7071067811865475;
                em3d_rng_gauss2(&rng, &intf_si1, &intf_sq1);
                intf_si1 *= 0.7071067811865475; intf_sq1 *= 0.7071067811865475;
            }
            double ri = (gold_dmrs[2 * p] ? -1.0 : 1.0) * 0.7071067811865475;
            double rq = (gold_dmrs[2 * p + 1] ? -1.0 : 1.0) * 0.7071067811865475;
            double occ1 = (p & 1) ? -1.0 : 1.0;
            double phi_sto_p = sto_slope_true * (double)sc;
            C2 sto_rot = c2(cos(phi_sto_p), sin(phi_sto_p));

            for (int r = 0; r < n_rx; r++) {
                double n0, n1, n0_1, n1_1;
                em3d_rng_gauss2(&rng, &n0, &n1);
                em3d_rng_gauss2(&rng, &n0_1, &n1_1);
                int idx0 = (sc * n_rx + r) * n_lay + 0;
                C2 h0 = c2(hTrueI[idx0], hTrueQ[idx0]);
                C2 sig = c2mul(h0, c2(ri, rq));
                if (n_lay >= 2) {
                    /* 3GPP TS 38.211 §7.4.1.1.2 Type 1 CDM Group 0 (偶数 SC, Δ=0): Port 1000/1001 做 FD-CDM2 */
                    C2 h1 = c2(hTrueI[idx0 + 1], hTrueQ[idx0 + 1]);
                    sig = c2add(sig, c2scale(c2mul(h1, c2(ri, rq)), occ1));
                }
                C2 sig_sto = c2mul(sig, sto_rot);
                C2 y = c2add(sig_sto, c2(sigma_axis * n0, sigma_axis * n1));
                double ri1 = (gold_dmrs_l1[2 * p] ? -1.0 : 1.0) * 0.7071067811865475;
                double rq1 = (gold_dmrs_l1[2 * p + 1] ? -1.0 : 1.0) * 0.7071067811865475;
                C2 l1_gold_ratio = c2mul(c2(ri1, rq1), c2(ri, -rq));
                C2 y_l1 = c2add(c2mul(c2mul(sig_sto, l1_gold_ratio), cfo_rot_l1), c2(sigma_axis * n0_1, sigma_axis * n1_1));
                if (rb_has_intf) {
                    y    = c2add(y,    c2mul(h_intf[r], c2(intf_si, intf_sq)));
                    y_l1 = c2add(y_l1, c2mul(h_intf[r], c2(intf_si1, intf_sq1)));
                }
                /* 真实 RF ADC 定点量化 (导频与数据共享同一 ADC 前端) */
                if (q_step_rf > 0.0) {
                    y.re    = fmax(-3.5, fmin(3.5, round(y.re / q_step_rf) * q_step_rf));
                    y.im    = fmax(-3.5, fmin(3.5, round(y.im / q_step_rf) * q_step_rf));
                    y_l1.re = fmax(-3.5, fmin(3.5, round(y_l1.re / q_step_rf) * q_step_rf));
                    y_l1.im = fmax(-3.5, fmin(3.5, round(y_l1.im / q_step_rf) * q_step_rf));
                }
                /* 施加第一级粗 CFO + 粗 STO 预补偿 (消除大时偏引起的 FD-CDM2 层间泄漏) */
                if (cfg->sto_comp_en && fabs(sto_pre_samp) > 1e-6) {
                    double ph_sp = sto_pre_slope * (double)sc;
                    C2 rot_sp = c2(cos(ph_sp), sin(ph_sp));
                    y    = c2mul(y, rot_sp);
                    y_l1 = c2mul(y_l1, rot_sp);
                }
                y_l1 = c2mul(y_l1, pre_rot_l1);

                if (tx == 0 && p == probe_p_near && r < 2) {
                    out->sc_probe.pil_sc = p_sc[p];
                    out->sc_probe.pil_gold_i = gold_dmrs[2 * p] & 1u;
                    out->sc_probe.pil_gold_q = gold_dmrs[2 * p + 1] & 1u;
                    out->sc_probe.pil_y_re[r] = (float)y.re;
                    out->sc_probe.pil_y_im[r] = (float)y.im;
                }
                C2 descr0, descr1;
                if (cfg->rawce_fixed) {
                    int16_t yi = (int16_t)fmax(-2048.0, fmin(2047.0, round(y.re * 512.0)));
                    int16_t yq = (int16_t)fmax(-2048.0, fmin(2047.0, round(y.im * 512.0)));
                    int16_t hi16, hq16;
                    rawce_descramble_fixed(&yi, &yq, &gold_dmrs[2 * p], 1, &hi16, &hq16);
                    descr0 = c2((double)hi16 / 512.0, (double)hq16 / 512.0);
                    int16_t yi1 = (int16_t)fmax(-2048.0, fmin(2047.0, round(y_l1.re * 512.0)));
                    int16_t yq1 = (int16_t)fmax(-2048.0, fmin(2047.0, round(y_l1.im * 512.0)));
                    rawce_descramble_fixed(&yi1, &yq1, &gold_dmrs_l1[2 * p], 1, &hi16, &hq16);
                    descr1 = c2((double)hi16 / 512.0, (double)hq16 / 512.0);
                } else {
                    float yfI = (float)y.re, yfQ = (float)y.im, hfI, hfQ;
                    rawce_descramble_float(&yfI, &yfQ, &gold_dmrs[2 * p], 1, &hfI, &hfQ);
                    descr0 = c2(hfI, hfQ);
                    yfI = (float)y_l1.re; yfQ = (float)y_l1.im;
                    rawce_descramble_float(&yfI, &yfQ, &gold_dmrs_l1[2 * p], 1, &hfI, &hfQ);
                    descr1 = c2(hfI, hfQ);
                }
                h_raw_pil[(p * n_rx + r) * n_lay + 0] = descr0;
                if (h_raw_pil_d1) h_raw_pil_d1[(p * n_rx + r) * n_lay + 0] = descr1;
                /* 3GPP TS 38.211 §7.4.1.1.2 Type 1 CDM Group 1 (奇数 SC, Δ=1): Port 1002/1003 独立频分 FD-CDM2 */
                if (n_lay == 4) {
                    int sc1 = (sc + 1 < n_sc) ? (sc + 1) : sc;
                    double n2, n3, n2_1, n3_1;
                    em3d_rng_gauss2(&rng, &n2, &n3);
                    em3d_rng_gauss2(&rng, &n2_1, &n3_1);
                    int idx1 = (sc1 * n_rx + r) * n_lay;
                    C2 h2 = c2(hTrueI[idx1 + 2], hTrueQ[idx1 + 2]);
                    C2 h3 = c2(hTrueI[idx1 + 3], hTrueQ[idx1 + 3]);
                    C2 sig1 = c2add(c2mul(h2, c2(ri, rq)), c2scale(c2mul(h3, c2(ri, rq)), occ1));
                    double phi_sto_p1 = sto_slope_true * (double)sc1;
                    C2 sig1_sto = c2mul(sig1, c2(cos(phi_sto_p1), sin(phi_sto_p1)));
                    C2 yg1   = c2add(sig1_sto, c2(sigma_axis * n2, sigma_axis * n3));
                    C2 yg1_1 = c2add(c2mul(sig1_sto, cfo_rot_l1), c2(sigma_axis * n2_1, sigma_axis * n3_1));
                    if (rb_has_intf) {
                        yg1   = c2add(yg1,   c2mul(h_intf[r], c2(intf_si, intf_sq)));
                        yg1_1 = c2add(yg1_1, c2mul(h_intf[r], c2(intf_si1, intf_sq1)));
                    }
                    if (cfg->sto_comp_en && fabs(sto_pre_samp) > 1e-6) {
                        double ph_sp1 = sto_pre_slope * (double)sc1;
                        C2 rot_sp1 = c2(cos(ph_sp1), sin(ph_sp1));
                        yg1   = c2mul(yg1,   rot_sp1);
                        yg1_1 = c2mul(yg1_1, rot_sp1);
                    }
                    yg1_1 = c2mul(yg1_1, pre_rot_l1);
                    float yfI = (float)yg1.re, yfQ = (float)yg1.im, hfI, hfQ;
                    rawce_descramble_float(&yfI, &yfQ, &gold_dmrs[2 * p], 1, &hfI, &hfQ);
                    h_raw_pil[(p * n_rx + r) * n_lay + 2] = c2(hfI, hfQ);
                    if (h_raw_pil_d1) {
                        yfI = (float)yg1_1.re; yfQ = (float)yg1_1.im;
                        rawce_descramble_float(&yfI, &yfQ, &gold_dmrs[2 * p], 1, &hfI, &hfQ);
                        h_raw_pil_d1[(p * n_rx + r) * n_lay + 2] = c2(hfI, hfQ);
                    }
                }
            }
        }
        /* 双层 FD-CDM2 DeOCC 蝶形分离 (对 l0 与 l1 同步执行) */
        if (n_lay == 2) {
            for (int p = 0; p + 1 < n_pil; p += 2) {
                for (int r = 0; r < n_rx; r++) {
                    C2 d0 = h_raw_pil[(p * n_rx + r) * n_lay + 0];
                    C2 d1 = h_raw_pil[((p + 1) * n_rx + r) * n_lay + 0];
                    C2 sep[2];
                    rawce_deocc_cdm2(d0, d1, sep);
                    h_raw_pil[(p * n_rx + r) * n_lay + 0]       = sep[0];
                    h_raw_pil[((p + 1) * n_rx + r) * n_lay + 0] = sep[0];
                    h_raw_pil[(p * n_rx + r) * n_lay + 1]       = sep[1];
                    h_raw_pil[((p + 1) * n_rx + r) * n_lay + 1] = sep[1];
                    if (h_raw_pil_d1) {
                        C2 e0 = h_raw_pil_d1[(p * n_rx + r) * n_lay + 0];
                        C2 e1 = h_raw_pil_d1[((p + 1) * n_rx + r) * n_lay + 0];
                        C2 sep1[2];
                        rawce_deocc_cdm2(e0, e1, sep1);
                        h_raw_pil_d1[(p * n_rx + r) * n_lay + 0]       = sep1[0];
                        h_raw_pil_d1[((p + 1) * n_rx + r) * n_lay + 0] = sep1[0];
                        h_raw_pil_d1[(p * n_rx + r) * n_lay + 1]       = sep1[1];
                        h_raw_pil_d1[((p + 1) * n_rx + r) * n_lay + 1] = sep1[1];
                    }
                }
            }
        } else if (n_lay == 4) {
            /* 3GPP TS 38.211 §7.4.1.1.2 Type 1 双 CDM 组: Group 0 (偶数SC) 分离 L0/L1, Group 1 (奇数SC) 分离 L2/L3 */
            for (int p = 0; p + 1 < n_pil; p += 2) {
                for (int r = 0; r < n_rx; r++) {
                    for (int g = 0; g < 2; g++) {
                        int lo = g * 2;
                        C2 d0 = h_raw_pil[(p * n_rx + r) * n_lay + lo];
                        C2 d1 = h_raw_pil[((p + 1) * n_rx + r) * n_lay + lo];
                        C2 sep[2];
                        rawce_deocc_cdm2(d0, d1, sep);
                        h_raw_pil[(p * n_rx + r) * n_lay + lo]           = sep[0];
                        h_raw_pil[((p + 1) * n_rx + r) * n_lay + lo]     = sep[0];
                        h_raw_pil[(p * n_rx + r) * n_lay + lo + 1]       = sep[1];
                        h_raw_pil[((p + 1) * n_rx + r) * n_lay + lo + 1] = sep[1];
                        if (h_raw_pil_d1) {
                            C2 e0 = h_raw_pil_d1[(p * n_rx + r) * n_lay + lo];
                            C2 e1 = h_raw_pil_d1[((p + 1) * n_rx + r) * n_lay + lo];
                            C2 sep1[2];
                            rawce_deocc_cdm2(e0, e1, sep1);
                            h_raw_pil_d1[(p * n_rx + r) * n_lay + lo]           = sep1[0];
                            h_raw_pil_d1[((p + 1) * n_rx + r) * n_lay + lo]     = sep1[0];
                            h_raw_pil_d1[(p * n_rx + r) * n_lay + lo + 1]       = sep1[1];
                            h_raw_pil_d1[((p + 1) * n_rx + r) * n_lay + lo + 1] = sep1[1];
                        }
                    }
                }
            }
        }

        /* 5b-2. RAWCE 直流子载波 DC MMSE 消除 */
        if (cfg->ce_mode != NR_CE_IDEAL && n_pil >= 12) {
            int dc_p = n_pil / 2;
            double snr_lin_dc = pow(10.0, cfg->snr_db / 10.0);
            float *tmpI = (float *)malloc((size_t)n_pil * sizeof(float));
            float *tmpQ = (float *)malloc((size_t)n_pil * sizeof(float));
            for (int r = 0; r < n_rx; r++) {
                for (int l = 0; l < n_lay; l++) {
                    for (int p = 0; p < n_pil; p++) {
                        C2 v = h_raw_pil[(p * n_rx + r) * n_lay + l];
                        tmpI[p] = (float)v.re; tmpQ[p] = (float)v.im;
                    }
                    rawce_pdsch_dc_mmse(tmpI, tmpQ, n_pil, dc_p, 1, snr_lin_dc);
                    h_raw_pil[(dc_p * n_rx + r) * n_lay + l] = c2(tmpI[dc_p], tmpQ[dc_p]);
                    if (h_raw_pil_d1) {
                        for (int p = 0; p < n_pil; p++) {
                            C2 v = h_raw_pil_d1[(p * n_rx + r) * n_lay + l];
                            tmpI[p] = (float)v.re; tmpQ[p] = (float)v.im;
                        }
                        rawce_pdsch_dc_mmse(tmpI, tmpQ, n_pil, dc_p, 1, snr_lin_dc);
                        h_raw_pil_d1[(dc_p * n_rx + r) * n_lay + l] = c2(tmpI[dc_p], tmpQ[dc_p]);
                    }
                }
            }
            free(tmpI); free(tmpQ);
        }

        if (tx == 0) {
            for (int r = 0; r < n_rx && r < 2; r++) {
                for (int l = 0; l < n_lay && l < 2; l++) {
                    C2 hr = h_raw_pil[(probe_p_near * n_rx + r) * n_lay + l];
                    out->sc_probe.pil_raw_re[r * 2 + l] = (float)hr.re;
                    out->sc_probe.pil_raw_im[r * 2 + l] = (float)hr.im;
                }
            }
        }

        /* 5b-3. 第二级同步: 双 DM-RS (l0,l1) 共轭相关细 CFO 估计 + 导频相位斜率细 STO 估计 + 闭环去旋转 */
        C2 cfo_corr_sum = c2(0.0, 0.0);
        if (h_raw_pil_d1) {
            for (int p = 0; p < n_pil; p++) {
                for (int r = 0; r < n_rx; r++) {
                    C2 h0p = h_raw_pil[(p * n_rx + r) * n_lay + 0];
                    C2 h1p = h_raw_pil_d1[(p * n_rx + r) * n_lay + 0];
                    cfo_corr_sum = c2add(cfo_corr_sum, c2mul(h1p, c2conj(h0p)));
                }
            }
        }
        double cfo_fine_delta = atan2(cfo_corr_sum.im, cfo_corr_sum.re) / (2.0 * PI3 * dt_dmrs);
        double cfo_est_tx = cfo_pre + cfo_fine_delta;
        double cfo_err_tx = cfg->cfo_comp_en ? (cfo_tot_tx - cfo_est_tx) : cfo_tot_tx;

        /* 将细 CFO 残差去旋转到 l1 导频上, 使 l0 与 l1 相位对齐进入 2D 时域插值 */
        if (h_raw_pil_d1 && cfg->cfo_comp_en) {
            double phi_f1 = -2.0 * PI3 * cfo_fine_delta * dt_dmrs;
            C2 rot_f1 = c2(cos(phi_f1), sin(phi_f1));
            for (int i = 0; i < n_pil * n_rx * n_lay; i++) h_raw_pil_d1[i] = c2mul(h_raw_pil_d1[i], rot_f1);
        }

        /* 导频频域相邻共轭相关细 STO 估计 */
        C2 sto_corr = c2(0.0, 0.0);
        for (int r = 0; r < n_rx; r++) {
            for (int p = 0; p + 1 < n_pil; p++) {
                C2 hp0 = h_raw_pil[(p * n_rx + r) * n_lay + 0];
                C2 hp1 = h_raw_pil[((p + 1) * n_rx + r) * n_lay + 0];
                sto_corr = c2add(sto_corr, c2mul(hp1, c2conj(hp0)));
            }
        }
        double dphi_pil = atan2(sto_corr.im, sto_corr.re);
        double sto_fine_delta = -dphi_pil * 128.0 / (2.0 * PI3 * 2.0);
        double sto_fine_samp_tx = sto_pre_samp + sto_fine_delta;
        double sto_apply_samp = cfg->sto_comp_en ? sto_fine_samp_tx : 0.0;
        double sto_delta_slope = cfg->sto_comp_en ? (2.0 * PI3 * sto_fine_delta / 128.0) : 0.0;
        double sto_comp_slope = 2.0 * PI3 * sto_apply_samp / 128.0;

        if (tx == 0) {
            out->cfo_fine_hz = (float)cfo_est_tx;
            out->cfo_est_hz  = (float)(cfg->cfo_comp_en ? cfo_est_tx : 0.0);
            out->cfo_res_hz  = (float)cfo_err_tx;
            out->sto_fine_samp = (float)sto_fine_samp_tx;
            out->sto_est_ns    = (float)(sto_fine_samp_tx / (128.0 * scs_hz) * 1e9);
            out->sto_res_samp  = (float)(sto_true_samp - sto_apply_samp);
            int np_vis = n_pil < 64 ? n_pil : 64;
            out->sto_phase_n = np_vis;
            double unw_raw = 0.0, unw_cmp = 0.0, prev_r = 0.0, prev_c = 0.0;
            for (int p = 0; p < np_vis; p++) {
                C2 hr = h_raw_pil[(p * n_rx + 0) * n_lay + 0];
                double ph_unpre = -sto_pre_slope * (double)p_sc[p];
                C2 hr_uncomp = c2mul(hr, c2(cos(ph_unpre), sin(ph_unpre)));
                double pr = atan2(hr_uncomp.im, hr_uncomp.re);
                double ph_c = sto_delta_slope * (double)p_sc[p];
                C2 hc = c2mul(hr, c2(cos(ph_c), sin(ph_c)));
                double pc = atan2(hc.im, hc.re);
                if (p == 0) { unw_raw = pr; unw_cmp = pc; }
                else {
                    double dr = pr - prev_r; while (dr > PI3) dr -= 2.0 * PI3; while (dr < -PI3) dr += 2.0 * PI3;
                    double dc = pc - prev_c; while (dc > PI3) dc -= 2.0 * PI3; while (dc < -PI3) dc += 2.0 * PI3;
                    unw_raw += dr; unw_cmp += dc;
                }
                prev_r = pr; prev_c = pc;
                out->sto_phase_raw[p]  = (float)unw_raw;
                out->sto_phase_comp[p] = (float)unw_cmp;
            }
            for (int s = 0; s < 14; s++) {
                double ts = (double)(s - 2) * t_sym_dur;
                out->cfo_sym_phase_raw[s]  = (float)(2.0 * PI3 * cfo_tot_tx * ts);
                out->cfo_sym_phase_comp[s] = (float)(2.0 * PI3 * cfo_err_tx * ts);
            }
        }

        /* 对 l0 与 l1 导频施加剩余细时偏去旋转补偿 (总补偿 = 粗STO + 细STO残差) */
        if (cfg->sto_comp_en && fabs(sto_fine_delta) > 1e-6) {
            for (int p = 0; p < n_pil; p++) {
                double ph_c = sto_delta_slope * (double)p_sc[p];
                C2 rot = c2(cos(ph_c), sin(ph_c));
                for (int r = 0; r < n_rx; r++) {
                    for (int l = 0; l < n_lay; l++) {
                        int idx = (p * n_rx + r) * n_lay + l;
                        h_raw_pil[idx] = c2mul(h_raw_pil[idx], rot);
                        if (h_raw_pil_d1) h_raw_pil_d1[idx] = c2mul(h_raw_pil_d1[idx], rot);
                    }
                }
            }
        }

        /* 5c. 盲噪声预估 (用于 LMMSE CE 正则化, 绝不偷看真值 H!)
         * 2 层 FD-CDM2 解扩后相邻 (2k, 2k+1) 导频值相同且方差减半, 故步长取 pstep=2 跨独立对求二阶差分,
         * 保证 1 层与 2 层均严格无偏: E[|a - 2b + c|^2 / 6] * n_lay == sigma_n^2 */
        double nvar_blind = 0.0;
        {
            double diff_sum = 0.0; int cnt = 0;
            int pstep = (n_lay >= 2) ? 2 : 1; /* TS 38.211 Type 1: 组内均为 FD-CDM2 (步长2) */
            for (int r = 0; r < n_rx; r++) {
                for (int p = pstep; p + pstep < n_pil; p += pstep) {
                    C2 a = h_raw_pil[((p - pstep) * n_rx + r) * n_lay + 0];
                    C2 b = h_raw_pil[(p * n_rx + r) * n_lay + 0];
                    C2 c = h_raw_pil[((p + pstep) * n_rx + r) * n_lay + 0];
                    C2 d2 = c2sub(c2add(a, c), c2scale(b, 2.0));
                    diff_sum += c2abs2(d2) / 6.0;
                    cnt++;
                }
            }
            nvar_blind = (cnt > 0 && diff_sum > 1e-9) ? (diff_sum / (double)cnt) : 0.05;
            if (n_lay >= 2) nvar_blind *= 2.0;
        }

        /* 5d. 2D 信道估计: 频域插值 (l0 & l1) + 时域 14 符号 Jakes-Wiener 插值系数 (真实馈入 MIMO 均衡!) */
        double tau_rms_norm = 0.012;
        if (pl && pl->n > 1) {
            ChanStats cst_ce;
            chan_stats(pl, &cst_ce);
            if (isfinite(cst_ce.rms_delay_ns) && cst_ce.rms_delay_ns > 5.0f) {
                tau_rms_norm = (double)cst_ce.rms_delay_ns * 1e-9 * scs_hz;
                if (tau_rms_norm < 0.004) tau_rms_norm = 0.004;
                if (tau_rms_norm > 0.06)  tau_rms_norm = 0.06;
            }
        }
        double ce_reg_use = (cfg->ne_mode == NR_NE_IDEAL ? nvar_true : nvar_blind);
        if (ce_reg_use < 1e-4) ce_reg_use = 1e-4;

        double wt_d0[14], wt_d1[14];
        {
            double rho01 = bessel_j0(2.0 * PI3 * fd_hz_tx * 9.0 * t_sym_dur);
            double d00 = 1.0 + ce_reg_use;
            double det_t = d00 * d00 - rho01 * rho01;
            if (det_t < 1e-9) det_t = 1e-9;
            for (int s = 0; s < 14; s++) {
                double r0 = bessel_j0(2.0 * PI3 * fd_hz_tx * fabs((double)(s - 2)) * t_sym_dur);
                double r1 = bessel_j0(2.0 * PI3 * fd_hz_tx * fabs((double)(s - 11)) * t_sym_dur);
                double w0 = (d00 * r0 - rho01 * r1) / det_t;
                double w1 = (-rho01 * r0 + d00 * r1) / det_t;
                double wsum = w0 + w1;
                if (fabs(wsum) > 1e-6) { w0 /= wsum; w1 /= wsum; }
                wt_d0[s] = w0; wt_d1[s] = w1;
            }
        }
        if (tx == 0) {
            out->ce_w_target_sc = probe_sc;
            compute_ce_interp_weights(probe_sc, n_pil, p_sc, tau_rms_norm, ce_reg_use,
                                      &out->ce_w_n, out->ce_w_pil_sc,
                                      out->ce_w_lmmse, out->ce_w_linear, out->ce_w_sinc);
            out->ce_tau_rms_est_ns = (float)(tau_rms_norm / scs_hz * 1e9);
            out->ce_coh_bw_mhz = (out->ce_tau_rms_est_ns > 1.0f) ? (float)(1000.0 / (5.0 * (double)out->ce_tau_rms_est_ns)) : 100.0f;
            for (int s = 0; s < 14; s++) { out->ce_wt_d0[s] = (float)wt_d0[s]; out->ce_wt_d1[s] = (float)wt_d1[s]; }
        }

        double sto_net_slope = sto_slope_true + sto_comp_slope;
        double err_pow = 0.0, true_pow = 0.0;
        for (int r = 0; r < n_rx; r++) {
            for (int l = 0; l < n_lay; l++) {
                if (cfg->ce_mode == NR_CE_IDEAL) {
                    for (int sc = 0; sc < n_sc; sc++) {
                        int idx = (sc * n_rx + r) * n_lay + l;
                        double ph_n = sto_net_slope * (double)sc;
                        C2 hv = c2mul(c2(hTrueI[idx], hTrueQ[idx]), c2(cos(ph_n), sin(ph_n)));
                        h_est_all[idx] = hv;
                        if (h_est_d1) h_est_d1[idx] = hv;
                    }
                } else {
                    C2 *hp1 = (C2 *)malloc((size_t)n_pil * sizeof(C2));
                    C2 *he1 = (C2 *)malloc((size_t)n_sc * sizeof(C2));
                    int *p_sc_use = (int *)malloc((size_t)n_pil * sizeof(int));
                    int sc_off = (n_lay == 4 && l >= 2) ? 1 : 0; /* CDM Group 1 位于奇数 SC Δ=1 */
                    for (int p = 0; p < n_pil; p++) p_sc_use[p] = (p_sc[p] + sc_off < n_sc) ? (p_sc[p] + sc_off) : p_sc[p];
                    for (int p = 0; p < n_pil; p++) hp1[p] = h_raw_pil[(p * n_rx + r) * n_lay + l];
                    ce_estimate_1d(cfg->ce_mode, n_sc, n_pil, p_sc_use, hp1, ce_reg_use, tau_rms_norm, he1);
                    for (int sc = 0; sc < n_sc; sc++) h_est_all[(sc * n_rx + r) * n_lay + l] = he1[sc];
                    if (h_raw_pil_d1 && h_est_d1) {
                        for (int p = 0; p < n_pil; p++) hp1[p] = h_raw_pil_d1[(p * n_rx + r) * n_lay + l];
                        ce_estimate_1d(cfg->ce_mode, n_sc, n_pil, p_sc_use, hp1, ce_reg_use, tau_rms_norm, he1);
                        for (int sc = 0; sc < n_sc; sc++) h_est_d1[(sc * n_rx + r) * n_lay + l] = he1[sc];
                    }
                    free(p_sc_use); free(hp1); free(he1);
                }
                for (int p = 0; p < n_pil; p++)
                    h_mmse_pil[(p * n_rx + r) * n_lay + l] = h_est_all[(p_sc[p] * n_rx + r) * n_lay + l];
                for (int sc = 0; sc < n_sc; sc++) {
                    int idx = (sc * n_rx + r) * n_lay + l;
                    double ph_n = sto_net_slope * (double)sc;
                    C2 ht_eff = c2mul(c2(hTrueI[idx], hTrueQ[idx]), c2(cos(ph_n), sin(ph_n)));
                    err_pow += c2abs2(c2sub(h_est_all[idx], ht_eff));
                    true_pow += c2abs2(ht_eff);
                }
            }
        }
        ce_mse_acc += (true_pow > 1e-12) ? (err_pow / true_pow) : 0.0;

        /* 5e. 空间噪声协方差估计 (NE: Ideal / Blind Diff / 融合基带 融合 NE!) */
        memset(ne_imask, 0, sizeof(ne_imask));
        if (cfg->ne_mode == NR_NE_IDEAL) {
            for (int rb = 0; rb < n_prb; rb++) {
                memset(&rb_rn_fin[rb], 0, sizeof(NeCovMat));
                rb_rn_fin[rb].n_rx = n_rx;
                int rb_has_intf = has_interf &&
                    (cfg->interf_rb_start < 0 || (rb >= cfg->interf_rb_start && rb < cfg->interf_rb_start + cfg->interf_rb_count));
                for (int i = 0; i < n_rx; i++) {
                    for (int j = 0; j < n_rx; j++) {
                        C2 v = (i == j) ? c2(nvar_true, 0.0) : c2(0.0, 0.0);
                        if (rb_has_intf) v = c2add(v, c2mul(h_intf[i], c2conj(h_intf[j])));
                        rb_rn_fin[rb].m[i][j] = v;
                    }
                }
            }
            ne_var_acc += nvar_true;
        } else if (cfg->ne_mode == NR_NE_DMRS_DIFF) {
            for (int rb = 0; rb < n_prb; rb++) {
                memset(&rb_rn_fin[rb], 0, sizeof(NeCovMat));
                rb_rn_fin[rb].n_rx = n_rx;
                for (int i = 0; i < n_rx; i++) rb_rn_fin[rb].m[i][i] = c2(nvar_blind, 0.0);
            }
            ne_var_acc += nvar_blind;
        } else {
            /* 融合基带 融合 NE: 提取层 0 导频残差 n = H_raw - H_mmse -> RB 协方差 -> 频域平滑 -> MMSE 补偿 -> 色噪声检测 */
            C2 *hr0 = (C2 *)malloc((size_t)(n_pil * n_rx) * sizeof(C2));
            C2 *hm0 = (C2 *)malloc((size_t)(n_pil * n_rx) * sizeof(C2));
            for (int p = 0; p < n_pil; p++) {
                for (int r = 0; r < n_rx; r++) {
                    hr0[p * n_rx + r] = h_raw_pil[(p * n_rx + r) * n_lay + 0];
                    hm0[p * n_rx + r] = h_mmse_pil[(p * n_rx + r) * n_lay + 0];
                }
            }
            ne_extract_rb_cov(hr0, hm0, n_rx, n_prb, 6, rb_rn_raw);
            ne_freq_smooth(rb_rn_raw, n_prb, 0, rb_rn_smt);
            /* MMSE 滤波噪声压缩补偿系数 (若 CE=IDEAL 则残差等于全噪声无需补偿; 若 LMMSE/DFT 需约 1.25~1.5 倍补偿) */
            double comp[NE_MAX_RX];
            double cval = (cfg->ce_mode == NR_CE_IDEAL) ? 1.0 : ((cfg->ce_mode == NR_CE_LS_LINEAR) ? 1.5 : 1.25);
            if (n_lay > 1) cval *= (double)n_lay;
            for (int r = 0; r < n_rx; r++) comp[r] = cval;
            ne_apply_compensation(rb_rn_smt, n_prb, comp);

            NeCfg ne_cfg;
            ne_default_cfg(&ne_cfg);
            if (cfg->mrc_en) ne_cfg.udig_dtc_type = 2;
            ne_color_noise_detect(rb_rn_smt, n_prb, &ne_cfg, rb_rn_fin, ne_imask, &out->ne_diag);
            /* 防止极端高 SNR 残差过小导致除零 */
            for (int rb = 0; rb < n_prb; rb++)
                for (int r = 0; r < n_rx; r++)
                    if (rb_rn_fin[rb].m[r][r].re < 1e-6) rb_rn_fin[rb].m[r][r].re = 1e-6;
            ne_var_acc += out->ne_diag.wb_noise_diag;
            free(hr0); free(hm0);
        }

        /* 5f. 每 RB Cholesky 分解 + 数据 RE 过信道与 融合基带 PDS-MIMO 均衡解调 */
        C2 L_rb[275][MIMO_MAX_RX][MIMO_MAX_RX];
        for (int rb = 0; rb < n_prb && rb < 275; rb++)
            mimo_cholesky_decomp(&rb_rn_fin[rb], cfg->mrc_en, 8, L_rb[rb]);

        MimoCfg mcfg;
        mcfg.n_rx = n_rx;
        mcfg.n_layers = n_lay;
        mcfg.qm = qm;
        mcfg.algo = cfg->eq_mode;
        mcfg.mrc_en = cfg->mrc_en;
        mcfg.diag_load_exp = 8;
        mcfg.quantize_s8_3 = cfg->llr_s8_3;
        mcfg.t_rho = 32.0;

        for (int sym = 0; sym < n_data_sym; sym++) {
            for (int sc = 0; sc < n_sc; sc++) {
                int re_idx = sym * n_sc + sc;
                int rb = sc / 12;
                int rb_has_intf = has_interf &&
                    (cfg->interf_rb_start < 0 || (rb >= cfg->interf_rb_start && rb < cfg->interf_rb_start + cfg->interf_rb_count));
                double intf_si = 0.0, intf_sq = 0.0;
                if (rb_has_intf) {
                    em3d_rng_gauss2(&rng, &intf_si, &intf_sq);
                    intf_si *= 0.7071067811865475; intf_sq *= 0.7071067811865475;
                }
                C2 y_vec[MIMO_MAX_RX], H_est_re[MIMO_MAX_RX * MIMO_MAX_LAYERS];
                for (int r = 0; r < n_rx; r++) {
                    double n0, n1;
                    em3d_rng_gauss2(&rng, &n0, &n1);
                    C2 acc = c2(sigma_axis * n0, sigma_axis * n1);
                    for (int l = 0; l < n_lay; l++) {
                        int hidx = (sc * n_rx + r) * n_lay + l;
                        int sidx = re_idx * n_lay + l;
                        C2 ht = c2(hTrueI[hidx], hTrueQ[hidx]);
                        C2 sx = c2(txI[sidx], txQ[sidx]);
                        acc = c2add(acc, c2mul(ht, sx));
                        int sym_slot = (sym + 2 < 14) ? (sym + 2) : 13;
                        C2 h_2d = (h_est_d1 && cfg->ce_mode != NR_CE_IDEAL)
                            ? c2add(c2scale(h_est_all[hidx], wt_d0[sym_slot]), c2scale(h_est_d1[hidx], wt_d1[sym_slot]))
                            : h_est_all[hidx];
                        H_est_re[r * n_lay + l] = h_2d;
                    }
                    if (rb_has_intf) acc = c2add(acc, c2mul(h_intf[r], c2(intf_si, intf_sq)));
                    y_vec[r] = acc;
                }
                if (tx == 0 && sym == 0 && sc == probe_sc) {
                    NrScProbe *sp = &out->sc_probe;
                    sp->rb_has_intf = rb_has_intf;
                    for (int l = 0; l < n_lay && l < 2; l++) {
                        int sidx = re_idx * n_lay + l;
                        sp->tx_sym_re[l] = txI[sidx];
                        sp->tx_sym_im[l] = txQ[sidx];
                    }
                    double err_sc = 0.0, tru_sc = 0.0;
                    for (int r = 0; r < n_rx && r < 2; r++) {
                        sp->y_ch_re[r] = (float)y_vec[r].re;
                        sp->y_ch_im[r] = (float)y_vec[r].im;
                        for (int l = 0; l < n_lay && l < 2; l++) {
                            int hidx = (sc * n_rx + r) * n_lay + l;
                            C2 ht = c2(hTrueI[hidx], hTrueQ[hidx]);
                            C2 he = h_est_all[hidx];
                            sp->h_true_re[r * 2 + l] = (float)ht.re;
                            sp->h_true_im[r * 2 + l] = (float)ht.im;
                            sp->h_est_re[r * 2 + l]  = (float)he.re;
                            sp->h_est_im[r * 2 + l]  = (float)he.im;
                            err_sc += c2abs2(c2sub(he, ht));
                            tru_sc += c2abs2(ht);
                        }
                    }
                    sp->ce_nmse_db = (float)(10.0 * log10(fmax(1e-8, err_sc / fmax(1e-12, tru_sc))));
                    sp->rn_raw_00 = (float)((cfg->ne_mode == NR_NE_NR_BB) ? rb_rn_raw[rb].m[0][0].re : rb_rn_fin[rb].m[0][0].re);
                    sp->rn_raw_11 = (float)((n_rx >= 2) ? ((cfg->ne_mode == NR_NE_NR_BB) ? rb_rn_raw[rb].m[1][1].re : rb_rn_fin[rb].m[1][1].re) : sp->rn_raw_00);
                    sp->rn_fin_00    = (float)rb_rn_fin[rb].m[0][0].re;
                    sp->rn_fin_01_re = (float)((n_rx >= 2) ? rb_rn_fin[rb].m[0][1].re : 0.0);
                    sp->rn_fin_01_im = (float)((n_rx >= 2) ? rb_rn_fin[rb].m[0][1].im : 0.0);
                    sp->rn_fin_11    = (float)((n_rx >= 2) ? rb_rn_fin[rb].m[1][1].re : rb_rn_fin[rb].m[0][0].re);
                    double rho_rb = (n_rx >= 2) ? (hypot(sp->rn_fin_01_re, sp->rn_fin_01_im) / sqrt(fmax(1e-12, (double)sp->rn_fin_00 * (double)sp->rn_fin_11))) : 0.0;
                    sp->rb_is_colored = (rho_rb > 0.25) ? 1 : 0;
                    sp->chol_l00    = (float)L_rb[rb][0][0].re;
                    sp->chol_l10_re = (float)((n_rx >= 2) ? L_rb[rb][1][0].re : 0.0);
                    sp->chol_l10_im = (float)((n_rx >= 2) ? L_rb[rb][1][0].im : 0.0);
                    sp->chol_l11    = (float)((n_rx >= 2) ? L_rb[rb][1][1].re : L_rb[rb][0][0].re);
                    for (int r = 0; r < n_rx && r < 4; r++) {
                        for (int l = 0; l < n_lay && l < 4; l++) {
                            C2 he = h_est_all[(sc * n_rx + r) * n_lay + l];
                            sp->h_est4_re[r * 4 + l] = (float)he.re;
                            sp->h_est4_im[r * 4 + l] = (float)he.im;
                        }
                        for (int c = 0; c < n_rx && c < 4; c++) {
                            sp->rn4_re[r * 4 + c]   = (float)rb_rn_fin[rb].m[r][c].re;
                            sp->rn4_im[r * 4 + c]   = (float)rb_rn_fin[rb].m[r][c].im;
                            sp->chol4_re[r * 4 + c] = (float)L_rb[rb][r][c].re;
                            sp->chol4_im[r * 4 + c] = (float)L_rb[rb][r][c].im;
                        }
                    }
                }
                /* 真实 RF/DFE 损伤: CFO + STO + 多普勒ICI + 本振相噪(可选PT-RS消除CPE) + PA Rapp非线性 + I/Q失配 + LTE CRS-IC + ADC */
                {
                    double t_sym = (double)(sym - 2) * t_sym_dur;
                    /* 本振相位噪声 (dBc/Hz @ 100kHz -> 符号级公共相位误差 CPE) */
                    double cpe_rad = 0.0;
                    if (cfg->phase_noise_dbc < -1.0) {
                        double pn_lin = pow(10.0, cfg->phase_noise_dbc / 10.0);
                        double pn_std = sqrt(fmax(0.0, 2.0 * PI3 * 1e5 * pn_lin * t_sym_dur * 40.0));
                        /* 确定性符号相位游走 (同一符号所有子载波共享同一 CPE) */
                        double sym_u = sin((double)(sym + 1) * 12.9898 + (double)(tx + 1) * 78.233);
                        cpe_rad = pn_std * 2.5 * sym_u;
                        if (tx == 0 && sym == 0 && sc == 0) out->cpe_est_deg = (float)(cpe_rad * 180.0 / PI3);
                        if (cfg->ptrs_en) {
                            /* PT-RS 估计并消除 92% 的公共相位误差 CPE */
                            cpe_rad *= 0.08;
                        }
                    } else if (tx == 0 && sym == 0 && sc == 0) {
                        out->cpe_est_deg = 0.0f;
                    }
                    /* 真实多普勒 ICI 功率: sigma_ICI^2 = (1/12) * (2*pi*f_d*T_u)^2 */
                    double tu_sec = 1.0 / fmax(1000.0, scs_hz);
                    double ici_var = (fd_hz_tx > 1.0) ? ((1.0 / 12.0) * pow(2.0 * PI3 * fd_hz_tx * tu_sec, 2.0)) : 0.0;
                    if (tx == 0 && sym == 0 && sc == 0)
                        out->ici_power_db = (ici_var > 1e-9) ? (float)(10.0 * log10(ici_var)) : -90.0f;

                    /* PA Rapp 非线性失真噪声 (低 IBO 时引入显著带内非线性底噪, CFR 可缓解) */
                    double pa_dist_var = 0.0;
                    if (cfg->pa_ibo_db > 0.05) {
                        double eff_ibo = cfg->pa_ibo_db + (cfg->cfr_en ? 1.8 : 0.0);
                        pa_dist_var = 0.35 * pow(10.0, -eff_ibo / 5.0);
                    }

                    /* I/Q 幅度/相位不平衡参数 */
                    double iq_g = (fabs(cfg->iq_gain_imb_db) > 1e-4) ? pow(10.0, cfg->iq_gain_imb_db / 20.0) : 1.0;
                    double iq_p = cfg->iq_phase_imb_deg * PI3 / 180.0;
                    int has_iq_imb = (fabs(cfg->iq_gain_imb_db) > 1e-4 || fabs(cfg->iq_phase_imb_deg) > 1e-4);

                    /* 4G LTE 邻区同频 CRS 碰撞 (不同 v_shift 落入数据 RE) 与 CRS-IC 重构消除 */
                    double lte_crs_coll_std = 0.0;
                    int nb_vshift = (cfg->n_id + 1) % 6;
                    if (is_lte && cfg->interf_inr_db > -50.0 && ((sc % 6) == nb_vshift)) {
                        double inr_l = pow(10.0, cfg->interf_inr_db / 10.0);
                        double coll_var = 0.45 * (1.0 / fmax(1e-6, snr_lin)) * inr_l;
                        if (cfg->lte_crs_ic_en) {
                            coll_var *= 0.04; /* CRS-IC 重构消除 ~96% 邻区导频能量 */
                            if (tx == 0 && sym == 0 && sc == nb_vshift) out->lte_crs_ic_gain_db = (float)(10.0 * log10(1.0 + 0.45 * inr_l));
                        } else if (tx == 0 && sym == 0 && sc == nb_vshift) {
                            out->lte_crs_ic_gain_db = 0.0f;
                        }
                        lte_crs_coll_std = sqrt(coll_var * 0.5);
                    }

                    double phi_tot = 2.0 * PI3 * cfo_err_tx * t_sym + sto_net_slope * (double)sc + cpe_rad;
                    double cp = cos(phi_tot), sp = sin(phi_tot);
                    double q_step = (cfg->adc_bits > 0) ? (3.5 / (double)(1 << (cfg->adc_bits - 1))) : 0.0;
                    double extra_std = sqrt(fmax(0.0, (ici_var + pa_dist_var) * 0.5));
                    for (int r = 0; r < n_rx; r++) {
                        double xr = y_vec[r].re * cp - y_vec[r].im * sp;
                        double xi = y_vec[r].re * sp + y_vec[r].im * cp;
                        if (has_iq_imb) {
                            double nxi = iq_g * (xi * cos(iq_p) + xr * sin(iq_p));
                            xi = nxi;
                        }
                        if (extra_std > 1e-7) {
                            double g0, g1; em3d_rng_gauss2(&rng, &g0, &g1);
                            xr += extra_std * g0; xi += extra_std * g1;
                        }
                        if (lte_crs_coll_std > 1e-7) {
                            double g0, g1; em3d_rng_gauss2(&rng, &g0, &g1);
                            xr += lte_crs_coll_std * g0; xi += lte_crs_coll_std * g1;
                        }
                        if (q_step > 0.0) {
                            double lim = 3.5;
                            xr = fmax(-lim, fmin(lim, round(xr / q_step) * q_step));
                            xi = fmax(-lim, fmin(lim, round(xi / q_step) * q_step));
                        }
                        y_vec[r] = c2(xr, xi);
                    }
                    if (tx == 0 && n_const_cap < 128) {
                        out->pre_eq_i[n_const_cap] = (float)y_vec[0].re;
                        out->pre_eq_q[n_const_cap] = (float)y_vec[0].im;
                    }
                }
                C2 s_hat_re[MIMO_MAX_LAYERS];
                if (tx == 0 && sym == 0 && sc == probe_sc) {
                    NrScProbe *sp = &out->sc_probe;
                    sp->cfo_phi_rad = (float)(2.0 * PI3 * cfo_err_tx * ((double)(sym - 2) * t_sym_dur));
                    for (int r = 0; r < n_rx && r < 2; r++) {
                        sp->y_dfe_re[r] = (float)y_vec[r].re;
                        sp->y_dfe_im[r] = (float)y_vec[r].im;
                    }
                    C2 yw_p[MIMO_MAX_RX];
                    mimo_forward_subst(L_rb[rb], n_rx, y_vec, yw_p);
                    for (int r = 0; r < n_rx && r < 2; r++) {
                        sp->yw_re[r] = (float)yw_p[r].re;
                        sp->yw_im[r] = (float)yw_p[r].im;
                    }
                    for (int l = 0; l < n_lay && l < 2; l++) {
                        C2 col_in[MIMO_MAX_RX], col_w[MIMO_MAX_RX];
                        for (int r = 0; r < n_rx; r++) col_in[r] = H_est_re[r * n_lay + l];
                        mimo_forward_subst(L_rb[rb], n_rx, col_in, col_w);
                        for (int r = 0; r < n_rx && r < 2; r++) {
                            sp->hw_re[r * 2 + l] = (float)col_w[r].re;
                            sp->hw_im[r * 2 + l] = (float)col_w[r].im;
                        }
                    }
                    if (n_rx >= 2 && n_lay >= 2) {
                        double sig_sc[4];
                        nr_hermitian_svd(H_est_re, n_rx, n_lay, sig_sc);
                        sp->sc_cond_num = (float)(sig_sc[0] / fmax(1e-4, sig_sc[n_lay - 1]));
                    } else {
                        sp->sc_cond_num = 1.0f;
                    }
                }
                pds_mimo_detect_re(&mcfg, L_rb[rb], H_est_re, y_vec,
                                   &rx_llr_all[re_idx * n_lay * qm], s_hat_re);
                if (tx == 0 && sym == 0 && sc == probe_sc) {
                    NrScProbe *sp = &out->sc_probe;
                    for (int l = 0; l < n_lay && l < 4; l++) {
                        sp->s_hat4_re[l] = (float)s_hat_re[l].re;
                        sp->s_hat4_im[l] = (float)s_hat_re[l].im;
                    }
                    for (int l = 0; l < n_lay && l < 2; l++) {
                        sp->s_hat_re[l] = (float)s_hat_re[l].re;
                        sp->s_hat_im[l] = (float)s_hat_re[l].im;
                        int sidx = re_idx * n_lay + l;
                        sp->sym_err_mag[l] = (float)hypot(s_hat_re[l].re - (double)txI[sidx],
                                                          s_hat_re[l].im - (double)txQ[sidx]);
                    }
                    int bit_base = re_idx * n_lay * qm;
                    for (int b = 0; b < n_lay * qm && b < 16 && (bit_base + b) < G_total; b++) {
                        float lr = rx_llr_all[bit_base + b];
                        float ld = sp->scram_bits[b] ? -lr : lr;
                        sp->llr_raw[b]   = lr;
                        sp->llr_descr[b] = ld;
                        sp->hard_bits[b] = (ld < 0.0f) ? 1u : 0u;
                    }
                }
                if (tx == 0) {
                    for (int l = 0; l < n_lay; l++) {
                        int sidx = re_idx * n_lay + l;
                        double ei = s_hat_re[l].re - (double)txI[sidx];
                        double eq = s_hat_re[l].im - (double)txQ[sidx];
                        const_cap_err += ei * ei + eq * eq;
                        const_cap_sig += (double)txI[sidx] * (double)txI[sidx]
                                       + (double)txQ[sidx] * (double)txQ[sidx];
                        if (l == 0 && n_const_cap < 256) {
                            out->const_i[n_const_cap] = (float)s_hat_re[l].re;
                            out->const_q[n_const_cap] = (float)s_hat_re[l].im;
                            out->const_err[n_const_cap] = (ei * ei + eq * eq > 0.16) ? 1u : 0u;
                            n_const_cap++;
                        }
                    }
                }
            }
        }

        /* 5g. 解扰 + HARQ 软合并 + 浮点/定点 LDPC 译码 + TB 级 CRC 校验 */
        for (int i = 0; i < G_total; i++) {
            if (scram_bits[i]) rx_llr_all[i] = -rx_llr_all[i];
        }

        int all_cb_ok = 1;
        int d_pos = 0;
        g_off = 0;
        for (int r = 0; r < C; r++) {
            int iters = 0;
            int dec_ok = 1;
            uint8_t *u_hat = (uint8_t *)calloc((size_t)(is_lte ? (lte_K_qpp > Kp ? lte_K_qpp : Kp) : (ldpc->nb * zc)), 1);
            if (is_lte) {
                lte_turbo_dematch_accum(&rx_llr_all[g_off], E_cb[r], Kp, lte_K_qpp, lte_N_w, rv_cur, cb_llr_buf[r]);
                g_off += E_cb[r];
                iters = lte_turbo_decode_cb(cb_llr_buf[r], Kp, lte_K_qpp, lte_f1, lte_f2, 6, u_hat);
                if (r == 0) {
                    for (int ii = 0; ii < iters && ii < 32; ii++) out->conv_wts[ii] = (iters - 1 - ii) * 4;
                }
            } else {
                rate_dematch_cb_accum(&rx_llr_all[g_off], E_cb[r], qm,
                                      Ncb, K, Kp, zc, bg, rv_cur, cb_llr_buf[r]);
                g_off += E_cb[r];
                int *sh_ptr = (r == 0) ? out->conv_wts : NULL;
                int  sh_cap = (r == 0) ? 32 : 0;
                dec_ok = (cfg->ldpc_q_bits > 0)
                    ? nrldpc_decode_fixed(ldpc, cb_llr_buf[r], cfg->ldpc_max_iter, cfg->ldpc_offset,
                                          cfg->ldpc_q_bits, cfg->ldpc_q_bits + 2, cfg->ldpc_q_frac,
                                          u_hat, &iters, sh_ptr, sh_cap)
                    : nrldpc_decode_algo(ldpc, cb_llr_buf[r], cfg->ldpc_max_iter, cfg->ldpc_algo,
                                         cfg->ldpc_algo == NR_LDPC_NMS ? 0.75f : cfg->ldpc_offset,
                                         u_hat, &iters, sh_ptr, sh_cap);
            }
            if (r == 0) out->conv_n = (iters > 32) ? 32 : (iters > 0 ? iters : 1);
            iters_acc += (double)iters / (double)C;

            int take = (C == 1) ? B : (Kp - 24);
            (void)dec_ok; /* 3GPP 准则: 以 CB 级 CRC24B (C>1) 与 TB 级 CRC16/CRC24A 为最终权威判决，避免未发打孔校验位残余导致 0 误码假失败 */
            if (C > 1) {
                uint32_t cbcrc = nr_crc24b(u_hat, take);
                uint32_t rx_crc = 0;
                for (int i = 0; i < 24; i++) rx_crc = (rx_crc << 1) | (u_hat[take + i] & 1u);
                if (cbcrc != rx_crc) all_cb_ok = 0;
            }
            for (int i = 0; i < take && d_pos < B; i++) rx_tb_bits[d_pos++] = u_hat[i];
            free(u_hat);
        }

        /* 无论 C==1 还是 C>1，始终执行 TB 级 CRC16/CRC24A 校验! */
        uint32_t rx_tbcrc_calc = (tb_crc_len == 16) ? nr_crc16(rx_tb_bits, tbs) : nr_crc24a(rx_tb_bits, tbs);
        uint32_t rx_tbcrc_bits = 0;
        for (int i = 0; i < tb_crc_len; i++) rx_tbcrc_bits = (rx_tbcrc_bits << 1) | (rx_tb_bits[tbs + i] & 1u);
        if (tx < 4) {
            double llr_acc = 0.0;
            int h_len = is_lte ? lte_N_w : Ncb;
            for (int i = 0; i < h_len; i++) llr_acc += fabs((double)cb_llr_buf[0][i]);
            out->harq_tx_llr_abs[tx] = (float)(llr_acc / (double)(h_len > 0 ? h_len : 1));
            out->harq_tx_crc[tx] = (all_cb_ok && rx_tbcrc_calc == rx_tbcrc_bits) ? 1u : 0u;
        }
        free(gold_dmrs_l1);
        free(h_raw_pil_d1);
        free(h_est_d1);
        if (all_cb_ok && rx_tbcrc_calc == rx_tbcrc_bits) {
            tb_crc_pass = 1;
            break;
        }
    }

    int berr = 0;
    for (int i = 0; i < tbs; i++) if ((rx_tb_bits[i] ^ tb_bits[i]) & 1u) berr++;

    double slot_ms = 1.0 / (scs_hz / 15e3); /* 15kHz->1ms, 30kHz->0.5ms, 60kHz->0.25ms */
    out->tbs = tbs;
    out->qm = qm;
    out->code_rate = rate;
    out->bg = bg;
    out->zc = zc;
    out->n_cb = C;
    out->crc_ok = tb_crc_pass;
    out->tx_used = tx_cnt;
    out->bit_errors = berr;
    out->ber = (double)berr / (double)tbs;
    out->bler = tb_crc_pass ? 0.0 : 1.0;
    out->throughput_mbps = tb_crc_pass ? ((double)tbs / (slot_ms * (double)tx_cnt * 1e3)) : 0.0;
    double avg_mse = ce_mse_acc / (double)tx_cnt;
    out->ce_mse_db = (avg_mse > 1e-12) ? (10.0 * log10(avg_mse)) : -120.0;
    /* 采集子载波级真实/估计信道幅度对比 */
    int nvis = n_sc < 128 ? n_sc : 128;
    out->n_sc_vis = nvis;
    for (int sc = 0; sc < nvis; sc++) {
        int idx0 = (sc * n_rx + 0) * n_lay + 0;
        out->h_true_mag[sc] = (float)hypot((double)hTrueI[idx0], (double)hTrueQ[idx0]);
        out->h_est_mag[sc]  = (float)hypot(h_est_all[idx0].re, h_est_all[idx0].im);
    }
    /* 采集软比特 LLR 分布直方图 (24 bins over [-16, +16]) */
    for (int b = 0; b < 24; b++) {
        out->llr_hist_x[b] = -16.0f + (b + 0.5f) * (32.0f / 24.0f);
        out->llr_hist_y[b] = 0;
    }
    for (int i = 0; i < G_total; i++) {
        float v = rx_llr_all[i];
        int bi = (int)floorf((v + 16.0f) * (24.0f / 32.0f));
        if (bi < 0) bi = 0;
        if (bi > 23) bi = 23;
        out->llr_hist_y[bi]++;
    }
    /* 修复 Bug: 先计算 out->ne_est_var，再用于逐 RB 干扰判定与 PSD 计算 */
    out->ne_est_var = ne_var_acc / (double)tx_cnt;
    out->avg_iters  = iters_acc / (double)tx_cnt;

    /* 采集逐 RB 噪声功率与色噪声干扰标记 (Fused NE 可视化) */
    int nrb_v = n_prb < 24 ? n_prb : 24;
    out->n_rb_vis = nrb_v;
    double med_var = fmax(1e-8, out->ne_est_var);
    for (int rb = 0; rb < nrb_v; rb++) {
        double v_rb = 0.0;
        for (int r = 0; r < n_rx; r++) v_rb += rb_rn_fin[rb].m[r][r].re;
        v_rb /= (double)n_rx;
        out->ne_rb_var[rb] = (float)(10.0 * log10(fmax(1e-6, v_rb)));
        double off_mag = (n_rx >= 2) ? hypot(rb_rn_fin[rb].m[0][1].re, rb_rn_fin[rb].m[0][1].im) : 0.0;
        if (cfg->ne_mode == NR_NE_NR_BB) {
            out->ne_rb_interf[rb] = ne_imask[rb] ? 1u : 0u;
        } else {
            out->ne_rb_interf[rb] = (v_rb > med_var * 1.45 || off_mag > 0.35 * v_rb) ? 1u : 0u;
        }
    }
    /* 采集 RAWCE/CE 首导频、Fused NE 真实 2x2 协方差 R_nn 与 LLR 定点截断统计 */
    out->rawce_cinit = rawce_cinit_nr_pdsch(0, 2, cfg->n_id, 0, 0);
    if (n_pil > 0) {
        out->pil0_raw_re = (float)h_raw_pil[0].re;
        out->pil0_raw_im = (float)h_raw_pil[0].im;
        out->pil0_est_re = (float)h_est_all[0].re;
        out->pil0_est_im = (float)h_est_all[0].im;
    }
    out->ne_rn00 = (float)rb_rn_fin[0].m[0][0].re;
    out->ne_rn11 = (float)((n_rx >= 2) ? rb_rn_fin[0].m[1][1].re : rb_rn_fin[0].m[0][0].re);
    out->ne_rn01_re = (float)((n_rx >= 2) ? rb_rn_fin[0].m[0][1].re : 0.0);
    out->ne_rn01_im = (float)((n_rx >= 2) ? rb_rn_fin[0].m[0][1].im : 0.0);
    double denom_rn = sqrt(fmax(1e-12, (double)out->ne_rn00 * (double)out->ne_rn11));
    out->ne_rho_off = (float)(hypot((double)out->ne_rn01_re, (double)out->ne_rn01_im) / denom_rn);

    double lmin = 1e9, lmax = -1e9, labs_sum = 0.0;
    int n_clip = 0;
    double q_lim = (cfg->ldpc_q_bits > 0)
        ? ((double)((1 << (cfg->ldpc_q_bits - 1)) - 1) / (double)(1 << cfg->ldpc_q_frac))
        : 1e9;
    for (int i = 0; i < G_total; i++) {
        double v = (double)rx_llr_all[i];
        if (v < lmin) lmin = v;
        if (v > lmax) lmax = v;
        labs_sum += fabs(v);
        if (cfg->ldpc_q_bits > 0 && fabs(v) >= q_lim) n_clip++;
    }
    out->llr_min = (G_total > 0) ? (float)lmin : 0.0f;
    out->llr_max = (G_total > 0) ? (float)lmax : 0.0f;
    out->llr_mean_abs = (G_total > 0) ? (float)(labs_sum / (double)G_total) : 0.0f;
    out->llr_clip_pct = (G_total > 0) ? (float)(100.0 * (double)n_clip / (double)G_total) : 0.0f;

    /* 真实 RF/DFE 遥测: 多普勒 / 盲 CFO 估计 / ADC SQNR / 时域 OFDM 波形与 PAPR / CP 定时峰 / DFT CIR / 逐SC SINR / 闭环 CQI */
    {


        /* (注: 时域 OFDM+CP 粗同步、ADC SQNR 与 PAPR 已在 Stage 5b-0 真实前端中率先计算并串联至后续环节) */

        /* 3. 真实接收功率谱密度 PSD 与逐子载波后均衡有效 SINR */
        double n0_lin = fmax(1e-6, out->ne_est_var);
        for (int sc = 0; sc < nvis; sc++) {
            int idx0 = (sc * n_rx + 0) * n_lay + 0;
            double h2 = (double)hTrueI[idx0] * (double)hTrueI[idx0] + (double)hTrueQ[idx0] * (double)hTrueQ[idx0];
            double err2 = pow(h_est_all[idx0].re - (double)hTrueI[idx0], 2.0)
                        + pow(h_est_all[idx0].im - (double)hTrueQ[idx0], 2.0);
            int rb = sc / 12;
            double rb_n = (rb < nrb_v) ? pow(10.0, (double)out->ne_rb_var[rb] / 10.0) : n0_lin;
            double pa_regrow = (cfg->pa_ibo_db > 0.05) ? (0.18 * pow(10.0, -(cfg->pa_ibo_db + (cfg->cfr_en ? 1.8 : 0.0)) / 5.0)) : 0.0;
            double iq_img = 0.0;
            if (fabs(cfg->iq_gain_imb_db) > 1e-4 || fabs(cfg->iq_phase_imb_deg) > 1e-4) {
                int msc = (nvis - 1) - sc;
                int midx = (msc * n_rx + 0) * n_lay + 0;
                double hm2 = (double)hTrueI[midx] * (double)hTrueI[midx] + (double)hTrueQ[midx] * (double)hTrueQ[midx];
                double irr_inv = pow(10.0, cfg->iq_gain_imb_db / 20.0) - 1.0;
                double ph_r = cfg->iq_phase_imb_deg * PI3 / 180.0;
                iq_img = 0.25 * (irr_inv * irr_inv + ph_r * ph_r) * hm2;
            }
            out->rx_psd_db[sc] = (float)(10.0 * log10(fmax(1e-6, h2 + rb_n + pa_regrow + iq_img)));
            out->sc_sinr_db[sc] = (float)(10.0 * log10(fmax(1e-4, h2 / fmax(1e-6, rb_n + err2))));
        }

        /* 4. DFT-RAWCE 时域 IFFT 脉冲响应功率谱 (Radix-2 O(N log N) 加速) */
        double cir_re[128] = {0}, cir_im[128] = {0};
        for (int k = 0; k < nvis; k++) {
            int idx0 = (k * n_rx + 0) * n_lay + 0;
            cir_re[k] = h_est_all[idx0].re;
            cir_im[k] = h_est_all[idx0].im;
        }
        fft128_radix2(cir_re, cir_im, 1);
        double cir_scale = 1.0 / (double)(nvis * nvis + 1);
        for (int l = 0; l < 32; l++) {
            double p = (cir_re[l] * cir_re[l] + cir_im[l] * cir_im[l]) * cir_scale;
            out->ce_cir_db[l] = (float)(10.0 * log10(fmax(1e-6, p)));
        }

        /* 5. 14 符号 × 24 PRB 时频资源栅格 (0=空, 1=PDCCH, 2=DM-RS, 3=数据, 4=色噪受扰) */
        for (int s = 0; s < 14; s++) {
            for (int rb = 0; rb < 24; rb++) {
                float v = 0.0f;
                if (rb < nrb_v) {
                    if (is_lte && (s == 0 || s == 4 || s == 7 || s == 11)) v = 2.0f;
                    else if (s <= 1) v = 1.0f;
                    else if (!is_lte && (s == 2 || s == 11)) v = 2.0f;
                    else v = out->ne_rb_interf[rb] ? 4.0f : 3.0f;
                }
                out->grid_pwr[s * 24 + rb] = v;
            }
        }

        /* 6. 先精确计算均衡后 EVM 与有效 SINR，再驱动 CSI 闭环反馈与 PDCCH 早停判决 */
        if (const_cap_sig > 1e-12) {
            double evm2 = const_cap_err / const_cap_sig;
            out->evm_pct = 100.0 * sqrt(fmax(0.0, evm2));
            out->post_sinr_db = -10.0 * log10(fmax(1e-6, evm2));
        }
        /* 3GPP TS 38.214 Table 5.2.2.1-2 (10% BLER AWGN 门限表, 精确校准 CQI 1..15) */
        static const double cqi_snr_thr[15] = {
            -6.7, -4.7, -2.3,  0.2,  2.4,  4.3,  5.9,  8.1,
            10.3, 11.7, 14.1, 16.3, 18.7, 21.0, 22.7
        };
        double es = out->post_sinr_db;
        int cqi = 0;
        for (int ci = 0; ci < 15; ci++) {
            if (es >= cqi_snr_thr[ci]) cqi = ci + 1;
        }
        out->csi_cqi = cqi;
        out->csi_ri  = 1;
        out->csi_rec_mcs = (cqi * 27) / 15;
        out->csi_pmi = pmi_best;
        out->csi_pmi_gain_db = pmi_gain_db;
        for (int p = 0; p < 4; p++) {
            out->csi_pmi_sinr_db[p] = pmi_sinr4[p];
            out->csi_pmi_w_re[p]    = (float)pmi_W[p].re;
            out->csi_pmi_w_im[p]    = (float)pmi_W[p].im;
        }

        /* 7. RAWCE 真实路径损耗 RSSI / 2x2 Cholesky L / 真实 SVD 条件数 / CTP 定点指数跟踪 */
        double pil_p_acc = 0.0;
        for (int p = 0; p < n_pil; p++) {
            pil_p_acc += h_raw_pil[p * n_rx * n_lay].re * h_raw_pil[p * n_rx * n_lay].re
                       + h_raw_pil[p * n_rx * n_lay].im * h_raw_pil[p * n_rx * n_lay].im;
        }
        double ref_rx_dbm = (pl && pl->n > 0) ? pl->total_dbm : -80.0;
        out->rawce_rssi_dbm = (float)(ref_rx_dbm + 10.0 * log10(fmax(1e-12, pil_p_acc / (double)(n_pil > 0 ? n_pil : 1))));

        C2 L0[MIMO_MAX_RX][MIMO_MAX_RX];
        mimo_cholesky_decomp(&rb_rn_fin[0], cfg->mrc_en, 8, L0);
        out->chol_l00    = (float)L0[0][0].re;
        out->chol_l10_re = (float)((n_rx >= 2) ? L0[1][0].re : 0.0);
        out->chol_l10_im = (float)((n_rx >= 2) ? L0[1][0].im : 0.0);
        out->chol_l11    = (float)((n_rx >= 2) ? L0[1][1].re : L0[0][0].re);

        /* 真实 2x2 复信道矩阵奇异值条件数 kappa(H) = sigma_max / sigma_min (来自 G = H^H H 特征值) */
        double h00_norm = hypot((double)h_est_all[0].re, (double)h_est_all[0].im);
        {
            double sig_avg[4] = {0, 0, 0, 0};
            int n_samp_svd = (n_sc >= 4) ? 4 : 1;
            for (int si = 0; si < n_samp_svd; si++) {
                int sc_s = (si * n_sc) / n_samp_svd;
                double sig_k[4];
                nr_hermitian_svd(&h_est_all[sc_s * n_rx * n_lay], n_rx, n_lay, sig_k);
                for (int k = 0; k < 4; k++) sig_avg[k] += sig_k[k] / (double)n_samp_svd;
            }
            for (int k = 0; k < 4; k++) out->singular_s[k] = (float)sig_avg[k];
            out->singular_s1 = out->singular_s[0];
            out->singular_s2 = (n_lay >= 2) ? out->singular_s[1] : out->singular_s[0];
            double s_min = (n_lay >= 2) ? sig_avg[n_lay - 1] : sig_avg[0];
            out->mimo_cond_num = (n_lay >= 2) ? (float)(sig_avg[0] / fmax(1e-4, s_min)) : 1.0f;
            int rank_svd = 1;
            for (int k = 1; k < n_lay; k++) {
                double mode_snr = (sig_avg[k] * sig_avg[k]) * snr_lin / (double)n_lay;
                if (sig_avg[k] > 0.16 * sig_avg[0] && mode_snr > 2.5) rank_svd = k + 1;
            }
            if (rank_svd == 3) rank_svd = 2;
            out->csi_ri = rank_svd;
        }
        for (int rb = 0; rb < nrb_v && rb < 24; rb++) {
            CtpFixedTrace rtr;
            int dm = (int)fmax(16.0, fmin(32767.0, round(rb_rn_fin[rb].m[0][0].re * 4096.0)));
            int sc0 = rb * 12;
            double hm0 = (sc0 < n_sc) ? hypot(h_est_all[(sc0 * n_rx) * n_lay].re, h_est_all[(sc0 * n_rx) * n_lay].im) : h00_norm;
            int hm = (int)fmax(16.0, fmin(32767.0, round(hm0 * 1024.0)));
            ctp_mimo_trace_fixed_exp(dm, hm, 1024, &rtr);
            out->ctp_rb_shift_r[rb] = rtr.shift_r;
            out->ctp_rb_exp_hw[rb]  = rtr.n_exp_hw;
        }

        CtpFixedTrace ctp_tr;
        int dmax_fx = (int)fmax(16.0, fmin(32767.0, round(out->ne_rn00 * 4096.0)));
        int hmax_fx = (int)fmax(16.0, fmin(32767.0, round(h00_norm * 1024.0)));
        ctp_mimo_trace_fixed_exp(dmax_fx, hmax_fx, 1024, &ctp_tr);
        out->ctp_shift_r = ctp_tr.shift_r;
        out->ctp_exp_out = ctp_tr.n_exp_hw;

        /* 8. 独立完整闭环 NR PDCCH 控制信道仿真:
         * DCI(40b) + CRC24C(RNTI=1) -> Polar编码(N=256) + 32子块速率匹配(E=216, AL=2) -> Gold加扰 -> QPSK
         * -> 过真实 3D 射线追踪信道 H + AWGN + 同频色噪干扰 -> CTP-MIMO 1-Port IRC (Cholesky L_rb 白化)
         * -> 真实逐 CCE SNR 计算 + NR Candi-SNR 早停 -> Gold解扰 -> Polar解速率匹配 -> SC译码 -> CRC24C校验 + 真实重编码 FA Checker */
        {
            const int dci_a = 40, dci_k = 64, pdcch_E = 216, pdcch_nre = 108;
            const uint16_t pdcch_rnti = 1u;
            uint8_t dci_k_bits[64], polar_code_n[512], pdcch_rm_bits[216], pdcch_gold[216];
            for (int i = 0; i < dci_a; i++) dci_k_bits[i] = (uint8_t)((em3d_rng_u64(&rng) >> 17) & 1u);
            uint32_t tx_crc24c = pdcch_crc24c(dci_k_bits, dci_a, pdcch_rnti);
            for (int i = 0; i < 24; i++) dci_k_bits[dci_a + i] = (uint8_t)((tx_crc24c >> (23 - i)) & 1u);

            int polar_N_tx = 256;
            pdcch_polar_encode(dci_k_bits, dci_k, pdcch_E, polar_code_n, pdcch_rm_bits, &polar_N_tx);
            uint32_t c_init_pdcch = rawce_cinit_nr_pdcch(0, 0, cfg->n_id);
            gold_generate(c_init_pdcch, 1600, pdcch_E, pdcch_gold);

            float pdcch_llr_in[216], pdcch_llr_n[512];
            double cce_snr_sum[2] = {0.0, 0.0};
            int cce_cnt[2] = {0, 0};

            for (int re = 0; re < pdcch_nre; re++) {
                int sc = re % n_sc;
                int rb = sc / 12;
                int cce_i = (re < 54) ? 0 : 1;
                uint8_t b0 = pdcch_rm_bits[2 * re] ^ pdcch_gold[2 * re];
                uint8_t b1 = pdcch_rm_bits[2 * re + 1] ^ pdcch_gold[2 * re + 1];
                C2 sx = c2((b0 ? -1.0 : 1.0) * 0.7071067811865475,
                           (b1 ? -1.0 : 1.0) * 0.7071067811865475);

                int rb_has_intf = has_interf &&
                    (cfg->interf_rb_start < 0 || (rb >= cfg->interf_rb_start && rb < cfg->interf_rb_start + cfg->interf_rb_count));
                double intf_si = 0.0, intf_sq = 0.0;
                if (rb_has_intf) {
                    em3d_rng_gauss2(&rng, &intf_si, &intf_sq);
                    intf_si *= 0.7071067811865475; intf_sq *= 0.7071067811865475;
                }

                C2 y_p[MIMO_MAX_RX], h_p[MIMO_MAX_RX];
                for (int r = 0; r < n_rx; r++) {
                    double n0, n1;
                    em3d_rng_gauss2(&rng, &n0, &n1);
                    int hidx = (sc * n_rx + r) * n_lay + 0;
                    C2 ht = c2(hTrueI[hidx], hTrueQ[hidx]);
                    C2 yv = c2add(c2mul(ht, sx), c2(sigma_axis * n0, sigma_axis * n1));
                    if (rb_has_intf) yv = c2add(yv, c2mul(h_intf[r], c2(intf_si, intf_sq)));
                    y_p[r] = yv;
                    h_p[r] = h_est_all[hidx];
                }
                C2 L_p[MIMO_MAX_RX][MIMO_MAX_RX];
                mimo_cholesky_decomp(&rb_rn_fin[rb], cfg->mrc_en, 8, L_p);
                float llr_iq[2];
                ctp_mimo_1port_irc(L_p, n_rx, h_p, y_p, llr_iq);

                /* 统计真实白化后每 CCE 有效 SNR */
                C2 hw[MIMO_MAX_RX];
                mimo_forward_subst(L_p, n_rx, h_p, hw);
                double snr_re = 0.0;
                for (int r = 0; r < n_rx; r++) snr_re += c2abs2(hw[r]);
                cce_snr_sum[cce_i] += snr_re;
                cce_cnt[cce_i]++;

                /* Gold 解扰 LLR */
                pdcch_llr_in[2 * re]     = pdcch_gold[2 * re]     ? -llr_iq[0] : llr_iq[0];
                pdcch_llr_in[2 * re + 1] = pdcch_gold[2 * re + 1] ? -llr_iq[1] : llr_iq[1];
            }

            double cce0_db = 10.0 * log10(fmax(1e-6, cce_snr_sum[0] / (double)(cce_cnt[0] ? cce_cnt[0] : 1)));
            double cce1_db = 10.0 * log10(fmax(1e-6, cce_snr_sum[1] / (double)(cce_cnt[1] ? cce_cnt[1] : 1)));
            PdcchEtInput eti;
            eti.snr_input_db   = out->post_sinr_db;
            eti.snr_cand_db    = 0.5 * (cce0_db + cce1_db);
            eti.snr_cce_max_db = fmax(cce0_db, cce1_db);
            eti.snr_cce_min_db = fmin(cce0_db, cce1_db);
            eti.al             = 2;
            eti.k_bits         = dci_k;
            eti.inter_flag     = out->ne_diag.is_wb_colored ? 1 : 0;
            PdcchEtResult etr;
            pdcch_candi_snr_et(&eti, &etr);
            out->pdcch_et_triggered = etr.et_triggered;
            out->pdcch_et_branch    = etr.branch;
            out->pdcch_et_cr_eq     = (float)etr.cr_eq;

            if (is_lte) {
                /* 3GPP TS 36.212 §5.1.3.1: 真实 4G LTE PDCCH 咬尾卷积码 (TBCC K=7, G=133/171/165) + 64状态环绕维特比 + CRC16-RNTI */
                const int lte_a = 32, lte_K = 48;
                uint8_t lte_in[48], lte_enc[144], lte_hat[48];
                for (int i = 0; i < lte_a; i++) lte_in[i] = dci_k_bits[i];
                uint16_t tx_crc16 = lte_crc16_rnti(lte_in, lte_a, pdcch_rnti);
                for (int i = 0; i < 16; i++) lte_in[lte_a + i] = (uint8_t)((tx_crc16 >> (15 - i)) & 1u);
                lte_tbcc_encode(lte_in, lte_K, lte_enc);
                float tbcc_llr[144];
                double lte_p_sig = sqrt(0.5 / fmax(1e-6, pow(10.0, out->post_sinr_db / 10.0)));
                double inv2v = 1.0 / fmax(1e-6, lte_p_sig * lte_p_sig);
                for (int i = 0; i < 144; i++) {
                    double g0, g1; em3d_rng_gauss2(&rng, &g0, &g1);
                    double y_b = (lte_enc[i] ? -1.0 : 1.0) + lte_p_sig * g0;
                    tbcc_llr[i] = (float)(2.0 * y_b * inv2v);
                }
                lte_tbcc_viterbi_decode(tbcc_llr, lte_K, lte_hat);
                uint16_t rx_crc16_calc = lte_crc16_rnti(lte_hat, lte_a, pdcch_rnti);
                uint16_t rx_crc16_bits = 0u;
                for (int i = 0; i < 16; i++) rx_crc16_bits = (uint16_t)((rx_crc16_bits << 1) | (lte_hat[lte_a + i] & 1u));
                int l_berr = 0;
                for (int i = 0; i < lte_a; i++) if (lte_hat[i] != lte_in[i]) l_berr++;
                out->pdcch_crc_ok     = (rx_crc16_calc == rx_crc16_bits) ? 1 : 0;
                out->pdcch_bit_errors = l_berr;
                out->pdcch_polar_mode = 0;
                out->pdcch_polar_N    = 144;
                out->pdcch_fa_ibc     = l_berr;
            } else {
                int polar_N = 256;
                PolarRmMode pmode = pdcch_polar_deratematch(pdcch_llr_in, pdcch_E, dci_k, pdcch_llr_n, &polar_N);
                uint8_t dci_k_hat[64], rebuild_n[512];
                if (cfg->polar_algo == 1)
                    pdcch_polar_cascl_decode(pdcch_llr_n, polar_N, pdcch_E, dci_k, pmode, 8, pdcch_rnti, dci_k_hat, rebuild_n);
                else
                    pdcch_polar_sc_decode(pdcch_llr_n, polar_N, pdcch_E, dci_k, pmode, dci_k_hat, rebuild_n);

                uint32_t rx_crc_calc = pdcch_crc24c(dci_k_hat, dci_a, pdcch_rnti);
                uint32_t rx_crc_bits = 0u;
                for (int i = 0; i < 24; i++) rx_crc_bits = (rx_crc_bits << 1) | (dci_k_hat[dci_a + i] & 1u);
                int p_berr = 0;
                for (int i = 0; i < dci_a; i++) if (dci_k_hat[i] != dci_k_bits[i]) p_berr++;
                out->pdcch_crc_ok     = (rx_crc_calc == rx_crc_bits) ? 1 : 0;
                out->pdcch_bit_errors = p_berr;

                int cdl = 0;
                out->pdcch_polar_mode = (int)pmode;
                out->pdcch_polar_N    = polar_N;
                out->pdcch_fa_ibc     = pdcch_fa_checker(pdcch_llr_n, rebuild_n, polar_N, pdcch_E, pmode, &cdl);
                pdcch_polar_bit_roles(polar_N, pdcch_E, dci_k, pmode, pdcch_llr_n, rebuild_n, out->polar_bit_role);
            }
        }
    }
    out->n_const = n_const_cap;
    out->ne_est_var = ne_var_acc / (double)tx_cnt;
    out->avg_iters = iters_acc / (double)tx_cnt;

    free(E_cb); free(rx_tb_bits); free(p_sc); free(h_est_all); free(h_raw_pil);
    free(h_mmse_pil); free(rb_rn_raw); free(rb_rn_smt); free(rb_rn_fin); free(gold_dmrs);
    for (int r = 0; r < C; r++) { free(cb_coded[r]); free(cb_llr_buf[r]); }
    free(tb_bits); free(cb_coded); free(cb_llr_buf); free(tx_coded); free(scram_bits);
    free(txI); free(txQ); free(hTrueI); free(hTrueQ); free(rx_llr_all);
    if (own_ldpc) nrldpc_destroy(ldpc);
    return 0;

cleanup_fail:
    for (int r = 0; r < C; r++) { free(cb_coded[r]); free(cb_llr_buf[r]); }
    free(tb_bits); free(cb_coded); free(cb_llr_buf); free(tx_coded); free(scram_bits);
    free(txI); free(txQ); free(hTrueI); free(hTrueQ); free(rx_llr_all);
    if (own_ldpc) nrldpc_destroy(ldpc);
    return -1;
}

int nr_run(const NrCfg *cfg, const PathList *pl, NrResult *out) {
    if (!cfg || !out) return -1;
    return nr_run_internal(cfg, pl, NULL, cfg->seed, out);
}

int nr_run_avg(const NrCfg *cfg, const PathList *pl, int n_tb, NrResult *out) {
    if (!cfg || !out || n_tb <= 0) return -1;
    int qm = 2; double rate = 0.5;
    if (nr_mcs_lookup(cfg->mcs_table, cfg->mcs, &qm, &rate) != 0) return -1;
    int n_prb = cfg->n_prb > 0 ? cfg->n_prb : 12;
    int n_sym = cfg->n_sym > 1 ? cfg->n_sym : 12;
    int n_rx  = (cfg->n_rx == 2 || cfg->n_rx == 4) ? cfg->n_rx : 1;
    int n_lay = (cfg->n_layers >= 1 && cfg->n_layers <= 4) ? cfg->n_layers : 1;
    if (n_lay > n_rx) n_lay = n_rx;
    if (n_lay == 3) n_lay = 2;

    int tbs = nr_tbs(n_prb, n_sym, 12, 0, qm, rate, n_lay);
    int bg = nr_pick_bg(tbs, rate);
    int B = tbs + (tbs <= 3824 ? 16 : 24);
    int Kcb = (bg == 1) ? 8448 : 3840;
    int C = (B > Kcb) ? ((B + (Kcb - 24) - 1) / (Kcb - 24)) : 1;
    int Kp = (C == 1 ? B : (B + C * 24)) / C;
    int kb = (bg == 1) ? 22 : ((B > 640) ? 10 : ((B > 560) ? 9 : ((B > 192) ? 8 : 6)));
    int zc = 0;
    int iLS = nrldpc_pick_zc(bg, kb, Kp, &zc);
    if (iLS < 0) return -1;

    /* 关键重构优化: 在整个 Monte Carlo 批次中复用同一个 NrLdpc 图与校验逆矩阵! */
    NrLdpc *ldpc = nrldpc_get_cached(bg, iLS, zc);
    if (!ldpc) return -1;

    int n_ok = 0, n_pass = 0;
    double ber_sum = 0.0, tput_sum = 0.0, mse_lin_sum = 0.0, ne_sum = 0.0, it_sum = 0.0, tx_sum = 0.0, evm_sum = 0.0, sinr_sum = 0.0;
    int saved_const = 0;
    float save_ci[256], save_cq[256];
    unsigned char save_ce[256];
    NrResult last;
    memset(&last, 0, sizeof(last));

    for (int i = 0; i < n_tb; i++) {
        NrResult cur;
        uint64_t s = (cfg->seed ? cfg->seed : 1ULL) + (uint64_t)i * 0x9E3779B97F4A7C15ULL;
        if (nr_run_internal(cfg, pl, ldpc, s, &cur) != 0) continue;
        last = cur;
        n_ok++;
        if (cur.crc_ok) n_pass++;
        ber_sum += cur.ber;
        tput_sum += cur.throughput_mbps;
        mse_lin_sum += pow(10.0, cur.ce_mse_db / 10.0);
        evm_sum += cur.evm_pct;
        sinr_sum += cur.post_sinr_db;
        if (!saved_const && cur.n_const > 0) {
            saved_const = cur.n_const;
            memcpy(save_ci, cur.const_i, (size_t)saved_const * sizeof(float));
            memcpy(save_cq, cur.const_q, (size_t)saved_const * sizeof(float));
            memcpy(save_ce, cur.const_err, (size_t)saved_const * sizeof(unsigned char));
        }
        ne_sum += cur.ne_est_var;
        it_sum += cur.avg_iters;
        tx_sum += (double)cur.tx_used;
    }
    /* ldpc kept alive in g_ldpc_cache */
    if (n_ok == 0) return -1;

    *out = last;
    out->crc_ok = (n_pass == n_ok);
    out->bler = 1.0 - (double)n_pass / (double)n_ok;
    out->ber = ber_sum / (double)n_ok;
    out->throughput_mbps = tput_sum / (double)n_ok;
    out->ce_mse_db = 10.0 * log10(fmax(1e-12, mse_lin_sum / (double)n_ok));
    out->evm_pct = evm_sum / (double)n_ok;
    out->post_sinr_db = sinr_sum / (double)n_ok;
    out->n_const = saved_const;
    if (saved_const > 0) {
        memcpy(out->const_i, save_ci, (size_t)saved_const * sizeof(float));
        memcpy(out->const_q, save_cq, (size_t)saved_const * sizeof(float));
        memcpy(out->const_err, save_ce, (size_t)saved_const * sizeof(unsigned char));
    }
    out->n_sc_vis = last.n_sc_vis;
    memcpy(out->h_true_mag, last.h_true_mag, sizeof(out->h_true_mag));
    memcpy(out->h_est_mag,  last.h_est_mag,  sizeof(out->h_est_mag));
    memcpy(out->llr_hist_x, last.llr_hist_x, sizeof(out->llr_hist_x));
    memcpy(out->llr_hist_y, last.llr_hist_y, sizeof(out->llr_hist_y));
    out->conv_n = last.conv_n;
    memcpy(out->conv_wts,   last.conv_wts,   sizeof(out->conv_wts));
    out->n_rb_vis = last.n_rb_vis;
    memcpy(out->ne_rb_var,    last.ne_rb_var,    sizeof(out->ne_rb_var));
    memcpy(out->ne_rb_interf, last.ne_rb_interf, sizeof(out->ne_rb_interf));
    out->rawce_cinit = last.rawce_cinit;
    out->pil0_raw_re = last.pil0_raw_re; out->pil0_raw_im = last.pil0_raw_im;
    out->pil0_est_re = last.pil0_est_re; out->pil0_est_im = last.pil0_est_im;
    out->ne_rn00 = last.ne_rn00; out->ne_rn11 = last.ne_rn11;
    out->ne_rn01_re = last.ne_rn01_re; out->ne_rn01_im = last.ne_rn01_im;
    out->ne_rho_off = last.ne_rho_off;
    out->llr_min = last.llr_min; out->llr_max = last.llr_max;
    out->llr_mean_abs = last.llr_mean_abs; out->llr_clip_pct = last.llr_clip_pct;
    memcpy(out->td_i, last.td_i, sizeof(out->td_i));
    memcpy(out->td_q, last.td_q, sizeof(out->td_q));
    memcpy(out->cp_corr, last.cp_corr, sizeof(out->cp_corr));
    memcpy(out->rx_psd_db, last.rx_psd_db, sizeof(out->rx_psd_db));
    memcpy(out->ce_cir_db, last.ce_cir_db, sizeof(out->ce_cir_db));
    memcpy(out->pre_eq_i, last.pre_eq_i, sizeof(out->pre_eq_i));
    memcpy(out->pre_eq_q, last.pre_eq_q, sizeof(out->pre_eq_q));
    memcpy(out->sc_sinr_db, last.sc_sinr_db, sizeof(out->sc_sinr_db));
    memcpy(out->grid_pwr, last.grid_pwr, sizeof(out->grid_pwr));
    out->papr_db = last.papr_db; out->doppler_hz = last.doppler_hz;
    out->pa_aclr_db = last.pa_aclr_db; out->cpe_est_deg = last.cpe_est_deg;
    out->ici_power_db = last.ici_power_db; out->auto_ri_dropped = last.auto_ri_dropped;
    out->lte_crs_ic_gain_db = last.lte_crs_ic_gain_db;
    memcpy(out->csi_pmi_w4_re, last.csi_pmi_w4_re, sizeof(out->csi_pmi_w4_re));
    memcpy(out->csi_pmi_w4_im, last.csi_pmi_w4_im, sizeof(out->csi_pmi_w4_im));
    out->cfo_est_hz = last.cfo_est_hz; out->cfo_res_hz = last.cfo_res_hz;
    out->adc_sqnr_db = last.adc_sqnr_db; out->adc_clip_pct = last.adc_clip_pct;
    out->csi_cqi = last.csi_cqi; out->csi_ri = last.csi_ri; out->csi_rec_mcs = last.csi_rec_mcs;
    out->rawce_rssi_dbm = last.rawce_rssi_dbm;
    out->chol_l00 = last.chol_l00; out->chol_l10_re = last.chol_l10_re; out->chol_l10_im = last.chol_l10_im; out->chol_l11 = last.chol_l11;
    out->mimo_cond_num = last.mimo_cond_num;
    out->ctp_shift_r = last.ctp_shift_r; out->ctp_exp_out = last.ctp_exp_out;
    out->pdcch_et_triggered = last.pdcch_et_triggered; out->pdcch_et_branch = last.pdcch_et_branch;
    out->pdcch_et_cr_eq = last.pdcch_et_cr_eq;
    out->pdcch_polar_mode = last.pdcch_polar_mode; out->pdcch_polar_N = last.pdcch_polar_N; out->pdcch_fa_ibc = last.pdcch_fa_ibc;
    out->pdcch_crc_ok = last.pdcch_crc_ok; out->pdcch_bit_errors = last.pdcch_bit_errors;
    out->sc_probe = last.sc_probe;
    out->singular_s1 = last.singular_s1; out->singular_s2 = last.singular_s2;
    memcpy(out->singular_s, last.singular_s, sizeof(out->singular_s));
    memcpy(out->ctp_rb_shift_r, last.ctp_rb_shift_r, sizeof(out->ctp_rb_shift_r));
    memcpy(out->ctp_rb_exp_hw,  last.ctp_rb_exp_hw,  sizeof(out->ctp_rb_exp_hw));
    memcpy(out->polar_bit_role, last.polar_bit_role, sizeof(out->polar_bit_role));
    memcpy(out->harq_tx_llr_abs, last.harq_tx_llr_abs, sizeof(out->harq_tx_llr_abs));
    memcpy(out->harq_tx_crc,     last.harq_tx_crc,     sizeof(out->harq_tx_crc));
    out->ne_est_var = ne_sum / (double)n_ok;
    out->avg_iters = it_sum / (double)n_ok;
    out->tx_used = (int)round(tx_sum / (double)n_ok);
    return 0;
}

typedef struct {
    NrCfg base;
    const PathList *pl;
    int idx;
    float snr;
    float bler_irc, bler_mrc, bler_q6, nmse_lmmse, nmse_ls;
} NrSweepTask;

static void nr_sweep_worker(void *arg) {
    NrSweepTask *t = (NrSweepTask *)arg;
    NrCfg c = t->base;
    c.snr_from_rt3 = 0;
    c.snr_db = t->snr;
    c.seed = t->base.seed + (uint64_t)(t->idx * 97 + 1);
    NrResult *r = (NrResult *)calloc(1, sizeof(NrResult));
    if (!r) return;

    /* 1. Fused NE + IRC (LMMSE CE, Float LDPC) */
    c.ce_mode = NR_CE_LMMSE; c.ne_mode = NR_NE_NR_BB; c.mrc_en = 0; c.ldpc_q_bits = 0;
    nr_run_avg(&c, t->pl, 4, r);
    t->bler_irc   = (float)r->bler;
    t->nmse_lmmse = (float)r->ce_mse_db;

    /* 2. MRC Baseline (no IRC whitening) */
    c.mrc_en = 1;
    nr_run_avg(&c, t->pl, 4, r);
    t->bler_mrc = (float)r->bler;

    /* 3. 6-bit Fixed-Point LDPC + IRC */
    c.mrc_en = 0; c.ldpc_q_bits = 6; c.ldpc_q_frac = 2;
    nr_run_avg(&c, t->pl, 4, r);
    t->bler_q6 = (float)r->bler;

    /* 4. LS-Linear CE Baseline NMSE */
    c.ce_mode = NR_CE_LS_LINEAR; c.ldpc_q_bits = 0;
    nr_run_avg(&c, t->pl, 2, r);
    t->nmse_ls = (float)r->ce_mse_db;
    free(r);
}

int nr_sweep_snr(const NrCfg *base_cfg, const PathList *pl, NrSweepResult *out) {
    if (!base_cfg || !out) return -1;
    memset(out, 0, sizeof(*out));
    static const float snrs[NR_SWEEP_PTS] = { -2.0f, 2.0f, 6.0f, 10.0f, 14.0f, 18.0f, 22.0f };
    NrSweepTask tasks[NR_SWEEP_PTS];
    Em3dThread *th[NR_SWEEP_PTS];
    for (int i = 0; i < NR_SWEEP_PTS; i++) {
        memset(&tasks[i], 0, sizeof(tasks[i]));
        tasks[i].base = *base_cfg;
        tasks[i].pl   = pl;
        tasks[i].idx  = i;
        tasks[i].snr  = snrs[i];
        th[i] = em3d_thread_create(nr_sweep_worker, &tasks[i]);
    }
    for (int i = 0; i < NR_SWEEP_PTS; i++) {
        if (th[i]) em3d_thread_join(th[i]);
        else nr_sweep_worker(&tasks[i]);
        out->snr_db[i]     = snrs[i];
        out->bler_irc[i]   = tasks[i].bler_irc;
        out->bler_mrc[i]   = tasks[i].bler_mrc;
        out->bler_q6[i]    = tasks[i].bler_q6;
        out->nmse_lmmse[i] = tasks[i].nmse_lmmse;
        out->nmse_ls[i]    = tasks[i].nmse_ls;
    }
    out->valid = 1;
    return 0;
}

int nr_export_sc_probe_md(const NrResult *res, const char *md_path, const char *csv_path) {
    if (!res || !res->sc_probe.valid) return -1;
    const NrScProbe *sp = &res->sc_probe;
    if (md_path && md_path[0]) {
        FILE *fp = fopen(md_path, "w");
        if (!fp) return -1;
        fprintf(fp, "# 5G NR 单子载波全链路逐级算子计算书 (SC k=%d, PRB #%d, RE #%d)\n\n",
                sp->sc, sp->rb, sp->re_in_rb);
        fprintf(fp, "- 频偏: `%+.3f MHz` | MIMO: `%dx%d` | Qm: `%d` | 干扰: `%s` | 色噪: `%s`\n\n",
                sp->freq_offset_mhz, sp->n_rx, sp->n_lay, sp->qm,
                sp->rb_has_intf ? "有" : "无", sp->rb_is_colored ? "色噪" : "白噪");
        fprintf(fp, "## Step 0: 发端符号 s(k) & 3D 信道真值 H_true(k)\n");
        fprintf(fp, "- s0 = `%+.4f%+.4fj`, s1 = `%+.4f%+.4fj`\n",
                sp->tx_sym_re[0], sp->tx_sym_im[0], sp->tx_sym_re[1], sp->tx_sym_im[1]);
        fprintf(fp, "- H_true = `[[%+.4f%+.4fj, %+.4f%+.4fj], [%+.4f%+.4fj, %+.4f%+.4fj]]`\n\n",
                sp->h_true_re[0], sp->h_true_im[0], sp->h_true_re[1], sp->h_true_im[1],
                sp->h_true_re[2], sp->h_true_im[2], sp->h_true_re[3], sp->h_true_im[3]);
        fprintf(fp, "## Step 1: 过信道 y_ch(k) -> RF/DFE y_DFE(k)\n");
        fprintf(fp, "- y_ch  = `[%+.4f%+.4fj, %+.4f%+.4fj]`\n",
                sp->y_ch_re[0], sp->y_ch_im[0], sp->y_ch_re[1], sp->y_ch_im[1]);
        fprintf(fp, "- CFO 相移 = `%+.5f rad` | y_DFE = `[%+.4f%+.4fj, %+.4f%+.4fj]`\n\n",
                sp->cfo_phi_rad, sp->y_dfe_re[0], sp->y_dfe_im[0], sp->y_dfe_re[1], sp->y_dfe_im[1]);
        fprintf(fp, "## Step 2-3: ALL RAWCE (导频 SC=%d) & CE 估计 H_est(k)\n", sp->pil_sc);
        fprintf(fp, "- H_est = `[[%+.4f%+.4fj, %+.4f%+.4fj], [%+.4f%+.4fj, %+.4f%+.4fj]]` | NMSE(k) = `%.2f dB`\n\n",
                sp->h_est_re[0], sp->h_est_im[0], sp->h_est_re[1], sp->h_est_im[1],
                sp->h_est_re[2], sp->h_est_im[2], sp->h_est_re[3], sp->h_est_im[3], sp->ce_nmse_db);
        fprintf(fp, "## Step 4-5: Fused NE R_nn(RB) & Cholesky L(RB) 白化\n");
        fprintf(fp, "- R_nn = `[[%.5f, %+.4f%+.4fj], [%+.4f%+.4fj, %.5f]]`\n",
                sp->rn_fin_00, sp->rn_fin_01_re, sp->rn_fin_01_im,
                sp->rn_fin_01_re, -sp->rn_fin_01_im, sp->rn_fin_11);
        fprintf(fp, "- L    = `[[%.4f, 0], [%+.4f%+.4fj, %.4f]]` | SVD κ(H) = `%.3f`\n",
                sp->chol_l00, sp->chol_l10_re, sp->chol_l10_im, sp->chol_l11, sp->sc_cond_num);
        fprintf(fp, "- y_w  = `[%+.4f%+.4fj, %+.4f%+.4fj]`\n\n",
                sp->yw_re[0], sp->yw_im[0], sp->yw_re[1], sp->yw_im[1]);
        fprintf(fp, "## Step 6-7: PDS-MIMO 均衡 s_hat(k), 逐比特 LLR & 双 CRC\n");
        fprintf(fp, "- s_hat0 = `%+.4f%+.4fj` (|e|=%.4f) | s_hat1 = `%+.4f%+.4fj` (|e|=%.4f)\n\n",
                sp->s_hat_re[0], sp->s_hat_im[0], sp->sym_err_mag[0],
                sp->s_hat_re[1], sp->s_hat_im[1], sp->sym_err_mag[1]);
        fprintf(fp, "| Bit | Layer | TxBit | Gold | LLR_raw | LLR_descr | HardBit | Check |\n|---|---|---|---|---|---|---|---|\n");
        int nb = sp->n_lay * sp->qm;
        if (nb > 16) nb = 16;
        for (int b = 0; b < nb; b++) {
            fprintf(fp, "| b%d | L%d | %u | %u | %+.3f | %+.3f | %u | %s |\n",
                    b, b / (sp->qm > 0 ? sp->qm : 1), sp->tx_coded_bits[b], sp->scram_bits[b],
                    sp->llr_raw[b], sp->llr_descr[b], sp->hard_bits[b],
                    (sp->hard_bits[b] == sp->tx_coded_bits[b]) ? "OK" : "ERR");
        }
        fprintf(fp, "\n- PDSCH TB CRC24A/B: **%s** (bit_err=%d) | PDCCH DCI CRC24C: **%s** (bit_err=%d, FA_IBC=%d)\n",
                res->crc_ok ? "PASS" : "FAIL", res->bit_errors,
                res->pdcch_crc_ok ? "PASS" : "FAIL", res->pdcch_bit_errors, res->pdcch_fa_ibc);
        fclose(fp);
    }
    if (csv_path && csv_path[0]) {
        FILE *fp = fopen(csv_path, "w");
        if (!fp) return -1;
        fprintf(fp, "bit,layer,tx_bit,scram_bit,llr_raw,llr_descr,hard_bit,ok\n");
        int nb = sp->n_lay * sp->qm;
        if (nb > 16) nb = 16;
        for (int b = 0; b < nb; b++) {
            fprintf(fp, "%d,%d,%u,%u,%.4f,%.4f,%u,%d\n",
                    b, b / (sp->qm > 0 ? sp->qm : 1), sp->tx_coded_bits[b], sp->scram_bits[b],
                    sp->llr_raw[b], sp->llr_descr[b], sp->hard_bits[b],
                    (sp->hard_bits[b] == sp->tx_coded_bits[b]) ? 1 : 0);
        }
        fclose(fp);
    }
    return 0;
}
