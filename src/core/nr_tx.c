/* nr_tx.c — 3GPP TS 38.211/38.212 发端编码、CRC、Gray-QAM 调制/解调、速率匹配与 FFT 模块 */
#include "em3d/trace.h"
#include "nr_phy_internal.h"
#include "em3d/platform.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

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
/* 旋转因子表: 由 em3d_once 保证只初始化一次且对所有线程可见
   (旧实现为函数内 static + 普通 int 标志, 多线程首次调用时存在数据竞争, TSan 可复现)。 */
static double g_fft128_tw_c[64], g_fft128_tw_s[64];
static em3d_once_t g_fft128_tw_once = EM3D_ONCE_INIT;
static void fft128_tw_init(void) {
    for (int k = 0; k < 64; k++) {
        double ang = -2.0 * 3.141592653589793 * (double)k / 128.0;
        g_fft128_tw_c[k] = cos(ang);
        g_fft128_tw_s[k] = sin(ang);
    }
}

void nr_fft128_radix2(double *re, double *im, int inverse) {
    em3d_once(&g_fft128_tw_once, fft128_tw_init);
    const double *tw_c = g_fft128_tw_c, *tw_s = g_fft128_tw_s;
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
    EM3D_WATCH("reg", &reg, EM3D_TV_U32, 1);
    for (int i = 0; i < n; i++) {
        uint32_t fb = ((reg & top) ? 1u : 0u) ^ (bits[i] & 1u);
        reg = (reg << 1) & mask;
        if (fb) reg ^= poly;
        EM3D_SCALAR("bit", bits[i] & 1u); EM3D_SCALAR("fb", fb);
        EM3D_STEP("crc.shift", i, i); /* @step crc.shift */
    }
    EM3D_WATCH("reg", NULL, EM3D_TV_U32, 1);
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
    memset(llr_out, 0, sizeof(float) * (size_t)n_sym * (size_t)qm);
    EM3D_WATCH("llr", llr_out, EM3D_TV_F32, n_sym * qm);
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
            EM3D_SCALAR("d0i", d0i); EM3D_SCALAR("d1i", d1i); EM3D_SCALAR("d0q", d0q); EM3D_SCALAR("d1q", d1q);
            EM3D_STEP("llr.dist", i, k); /* @step llr.dist */
            float li = (d1i - d0i) * inv2v;
            float lq = (d1q - d0q) * inv2v;
            if (li > 20.0f) li = 20.0f; else if (li < -20.0f) li = -20.0f;
            if (lq > 20.0f) lq = 20.0f; else if (lq < -20.0f) lq = -20.0f;
            llr_out[i * qm + 2 * k]     = li;
            llr_out[i * qm + 2 * k + 1] = lq;
            EM3D_STEP("llr.out", i, k); /* @step llr.out */
        }
    }
    EM3D_WATCH("llr", NULL, EM3D_TV_F32, n_sym * qm);
}

/* ======================== 3GPP TS 38.212 §5.4.2 速率匹配 (支持 rv 0,1,2,3) ======================== */
int nr_rm_k0(int bg, int rv, int zc, int ncb) {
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

void nr_rate_match_cb(const uint8_t *d, int Ncb, int K, int Kp, int zc,
                          int bg, int rv, int E, int qm, uint8_t *f_out) {
    /* d 长度 Ncb = (nb-2)*zc, 对应原编码输出 x[2*zc .. nb*zc-1];
     * 填充位区间为 [Kp - 2*zc, K - 2*zc) */
    int fill_lo = Kp - 2 * zc;
    int fill_hi = K - 2 * zc;
    int k0 = nr_rm_k0(bg, rv, zc, Ncb);
    uint8_t *e = (uint8_t *)malloc((size_t)E);
    if (!e) return;
    int k = 0, j = 0;
    memset(e, 0, (size_t)E);
    memset(f_out, 0, (size_t)E);
    EM3D_WATCH("e", e, EM3D_TV_U8, E);
    EM3D_WATCH("f", f_out, EM3D_TV_U8, E);
    EM3D_SCALAR("k0", k0);
    EM3D_STEP("rm.k0", 0, 0); /* @step rm.k0 */
    while (k < E) {
        int idx = (k0 + j) % Ncb;
        int take = idx < fill_lo || idx >= fill_hi;
        if (take) e[k++] = d[idx];
        EM3D_SCALAR("pos", idx); EM3D_SCALAR("take", take);
        EM3D_STEP("rm.select", 1, j); /* @step rm.select */
        j++;
    }
    /* 位交织 (§5.4.2.2) */
    if (qm > 1 && (E % qm == 0)) {
        int rows = E / qm;
        for (int r = 0; r < rows; r++) {
            for (int c = 0; c < qm; c++)
                f_out[r * qm + c] = e[c * rows + r];
            EM3D_STEP("rm.interleave", 2, r); /* @step rm.interleave */
        }
    } else {
        memcpy(f_out, e, (size_t)E);
        EM3D_STEP("rm.interleave", 2, 0);
    }
    EM3D_WATCH("e", NULL, EM3D_TV_U8, E);
    EM3D_WATCH("f", NULL, EM3D_TV_U8, E);
    free(e);
}

void nr_rate_dematch_cb_accum(const float *llr_in, int E, int qm,
                                  int Ncb, int K, int Kp, int zc, int bg, int rv,
                                  float *cb_llr_accum) {
    int fill_lo = Kp - 2 * zc;
    int fill_hi = K - 2 * zc;
    int k0 = nr_rm_k0(bg, rv, zc, Ncb);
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
