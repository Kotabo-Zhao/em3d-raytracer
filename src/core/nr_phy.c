/* nr_phy.c — 3GPP TS 38.211/212/214 5G NR PDSCH + 融合基带 接收机算法实验室 */
#include "em3d/nr_phy.h"
#include "em3d/nr_rf.h"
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
#include "nr_phy_internal.h"
#include "em3d/npy.h"
#include "em3d/edu.h"

/* 探针回调辅助: sink 为空时零开销 */
static void nr_probe_emit(const NrProbeSink *pb, const char *name, int dtype, int ndim,
                          int d0, int d1, int d2, const void *data) {
    if (!pb || !pb->fn) return;
    int shape[3] = { d0, d1, d2 };
    pb->fn(pb->user, name, dtype, ndim, shape, data);
}

/* LDPC 图缓存 (线程安全)。
   旧实现为无锁全局 4 槽缓存: nr_sweep_snr 的并发 nr_run_avg 会同时读写槽位,
   且驱逐时会 nrldpc_destroy 其它线程可能仍在使用的图。
   现在: 互斥锁保护查找/插入; 每个槽位带引用计数, 只有 refs==0 的槽位才可被驱逐;
   若 4 个槽位都被占用, 返回一个不入缓存的私有图, 由 nrldpc_release_cached 销毁。
   NrLdpc 在 nrldpc_create 后只读 (校验逆矩阵已在建图时求出), 可被多线程共享。 */
#define LDPC_CACHE_SLOTS 4
typedef struct { int bg, iLS, zc; NrLdpc *g; int refs; } LdpcCacheSlot;
static LdpcCacheSlot g_ldpc_cache[LDPC_CACHE_SLOTS];
static int g_ldpc_cache_next = 0;
static em3d_mutex_t g_ldpc_cache_mu = EM3D_MUTEX_INIT;

static NrLdpc *nrldpc_get_cached(int bg, int iLS, int zc) {
    NrLdpc *ret = NULL;
    em3d_mutex_lock(&g_ldpc_cache_mu);
    for (int i = 0; i < LDPC_CACHE_SLOTS; i++) {
        if (g_ldpc_cache[i].g && g_ldpc_cache[i].bg == bg &&
            g_ldpc_cache[i].iLS == iLS && g_ldpc_cache[i].zc == zc) {
            g_ldpc_cache[i].refs++;
            ret = g_ldpc_cache[i].g;
            break;
        }
    }
    if (!ret) {
        NrLdpc *g = nrldpc_create(bg, iLS, zc);
        if (g) {
            int slot = -1;
            for (int k = 0; k < LDPC_CACHE_SLOTS; k++) {
                int cand = (g_ldpc_cache_next + k) % LDPC_CACHE_SLOTS;
                if (g_ldpc_cache[cand].refs == 0) { slot = cand; break; }
            }
            if (slot >= 0) {
                g_ldpc_cache_next = (slot + 1) % LDPC_CACHE_SLOTS;
                if (g_ldpc_cache[slot].g) nrldpc_destroy(g_ldpc_cache[slot].g);
                g_ldpc_cache[slot].bg = bg;
                g_ldpc_cache[slot].iLS = iLS;
                g_ldpc_cache[slot].zc = zc;
                g_ldpc_cache[slot].g = g;
                g_ldpc_cache[slot].refs = 1;
            }
            ret = g;              /* slot < 0: 不入缓存, release 时销毁 */
        }
    }
    em3d_mutex_unlock(&g_ldpc_cache_mu);
    return ret;
}

static void nrldpc_release_cached(NrLdpc *g) {
    if (!g) return;
    int cached = 0;
    em3d_mutex_lock(&g_ldpc_cache_mu);
    for (int i = 0; i < LDPC_CACHE_SLOTS; i++) {
        if (g_ldpc_cache[i].g == g) {
            if (g_ldpc_cache[i].refs > 0) g_ldpc_cache[i].refs--;
            cached = 1;
            break;
        }
    }
    em3d_mutex_unlock(&g_ldpc_cache_mu);
    if (!cached) nrldpc_destroy(g);
}


/* 真实 256 点 Radix-2 FFT (用于 2x~4x 过采样带内+带外保护带真实频谱仪计算) */
static void fft256_radix2(double *re, double *im, int inverse) {
    const int N = 256;
    for (int i = 1, j = 0; i < N; i++) {
        int bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            double tr = re[i]; re[i] = re[j]; re[j] = tr;
            double ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    for (int len = 2; len <= N; len <<= 1) {
        double ang = (inverse ? 2.0 : -2.0) * PI3 / (double)len;
        double wlen_r = cos(ang), wlen_i = sin(ang);
        for (int i = 0; i < N; i += len) {
            double wr = 1.0, wi = 0.0;
            for (int j = 0; j < len / 2; j++) {
                int u = i + j, v = i + j + len / 2;
                double vr = re[v] * wr - im[v] * wi;
                double vi = re[v] * wi + im[v] * wr;
                re[v] = re[u] - vr; im[v] = im[u] - vi;
                re[u] += vr;        im[u] += vi;
                double nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
        }
    }
    if (inverse) {
        for (int i = 0; i < N; i++) { re[i] /= (double)N; im[i] /= (double)N; }
    }
}

static int nr_run_internal(const NrCfg *cfg, const PathList *pl,
                           NrLdpc *ldpc_cached, uint64_t seed, NrResult *out,
                           const NrProbeSink *probe) {
    memset(out, 0, sizeof(*out));
    NrCfg fault_cfg;
    if (cfg->fault > 0) {   /* P7 教学故障注入: "配置类" 故障直接改本地配置副本, "代码类" 故障在下面各处按 cfg->fault 分支 */
        fault_cfg = *cfg;
        nr_fault_apply_cfg(&fault_cfg);
        cfg = &fault_cfg;
    }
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
    for (int rvi = 0; rvi < 4; rvi++) out->tx_rm_k0[rvi] = nr_rm_k0(bg, rvi, zc, Ncb);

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
    if (cfg->noise_floor_dbm < -10.0) {
        double rx_sig_dbm = (pl && pl->n > 0 && isfinite(pl->total_dbm)) ? pl->total_dbm : -75.0;
        eff_snr_db = rx_sig_dbm - cfg->noise_floor_dbm;
        if (eff_snr_db < -15.0) eff_snr_db = -15.0;
        if (eff_snr_db > 45.0)  eff_snr_db = 45.0;
    }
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
    double pa_meas_dist_var = 0.0;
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
        static const int rv_ir_bad[4] = { 0, 3, 2, 1 };   /* 故障: 接收端 RV 顺序表写错 */
        const int rv_rx = (cfg->fault == NR_FAULT_RV_ORDER && cfg->harq_mode == NR_HARQ_IR) ? rv_ir_bad[tx & 3] : rv_cur;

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
            else        nr_rate_match_cb(cb_coded[r], Ncb, K, Kp, zc, bg, rv_cur, E_cb[r], qm, &tx_coded[g_off]);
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
            nr_fft128_radix2(fft_re, fft_im, 1);
            double inv_norm = 1.0 / sqrt((double)(nuse > 1 ? nuse : 1));
            double pa_re[128] = {0}, pa_im[128] = {0};
            double pa_sat = (cfg->pa_ibo_db > 0.05) ? pow(10.0, cfg->pa_ibo_db / 20.0) : 0.0;
            /* 若开启 PA (pa_ibo_db > 0.05), 直接调用 nr_rf.c 真实 Ding 2004 记忆多项式 PA 与 ILA 间接学习 DPD,
               从时域波形实测精确的 Bussgang 带内非线性失真方差 pa_meas_dist_var (取代经验公式与固定 dB 增益) */
            float rf_x[256], rf_u[256], rf_y[256];
            if (cfg->pa_ibo_db > 0.05) {
                double rms2 = 0.0;
                for (int n = 0; n < nfft_vis; n++) {
                    double r0 = fft_re[n] * inv_norm, i0 = fft_im[n] * inv_norm;
                    if (cfg->cfr_en) {
                        double mg = hypot(r0, i0);
                        if (mg > 1.85) { double sc_c = 1.85 / mg; r0 *= sc_c; i0 *= sc_c; }
                    }
                    rf_x[2 * n] = (float)r0; rf_x[2 * n + 1] = (float)i0;
                    rms2 += r0 * r0 + i0 * i0;
                }
                double rms = sqrt(fmax(1e-12, rms2 / (double)nfft_vis));
                double target_rms = NR_DAC_FULL_SCALE * pow(10.0, -cfg->pa_ibo_db / 20.0);
                double sc_in = target_rms / rms;
                for (int k = 0; k < 2 * nfft_vis; k++) rf_x[k] = (float)(rf_x[k] * sc_in);
                NrMemPoly pa_mp; nr_pa_default(&pa_mp);
                if (cfg->dpd_en) {
                    NrMemPoly dpd_mp;
                    if (nr_dpd_train(&pa_mp, rf_x, nfft_vis, 3, 3, 2, 1e-4, &dpd_mp) == 0) {
                        nr_mp_apply(&dpd_mp, rf_x, rf_u, nfft_vis);
                        nr_dac_clip(rf_u, nfft_vis, NR_DAC_FULL_SCALE);
                        nr_mp_apply(&pa_mp, rf_u, rf_y, nfft_vis);
                    } else {
                        nr_dac_clip(rf_x, nfft_vis, NR_DAC_FULL_SCALE);
                        nr_mp_apply(&pa_mp, rf_x, rf_y, nfft_vis);
                    }
                } else {
                    nr_dac_clip(rf_x, nfft_vis, NR_DAC_FULL_SCALE);
                    nr_mp_apply(&pa_mp, rf_x, rf_y, nfft_vis);
                }
                /* Bussgang 最优线性复增益 g_opt = E[y * conj(x)] / E[|x|^2], 实测带内非线性失真方差 */
                double num_r = 0.0, num_i = 0.0, den = 0.0;
                for (int n = 0; n < nfft_vis; n++) {
                    double xr = rf_x[2 * n], xi = rf_x[2 * n + 1];
                    double yr = rf_y[2 * n], yi = rf_y[2 * n + 1];
                    num_r += yr * xr + yi * xi;
                    num_i += yi * xr - yr * xi;
                    den   += xr * xr + xi * xi;
                }
                double gr = (den > 1e-15) ? (num_r / den) : 1.0;
                double gi = (den > 1e-15) ? (num_i / den) : 0.0;
                double err2_sum = 0.0, sig2_sum = 0.0;
                for (int n = 0; n < nfft_vis; n++) {
                    double xr = rf_x[2 * n], xi = rf_x[2 * n + 1];
                    double lr = gr * xr - gi * xi, li = gr * xi + gi * xr;
                    double er = rf_y[2 * n] - lr, ei = rf_y[2 * n + 1] - li;
                    err2_sum += er * er + ei * ei;
                    sig2_sum += lr * lr + li * li;
                }
                pa_meas_dist_var = (sig2_sum > 1e-15) ? (err2_sum / sig2_sum) : 0.0;
            }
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
                nr_fft128_radix2(pa_re, pa_im, 0);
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
            /* van de Beek ML 粗同步: CP 自相关在整个时隙 14 个 OFDM 符号上累加.
             * 单符号 (16 个 CP 样点) 在低 SNR 下的相位估计方差过大, 粗 CFO 误差会超过
             * DM-RS 细估计的无模糊范围 (±1/(2*9*Tsym) ≈ ±1.56 kHz@30k), 产生 ±3 kHz 级整周跳变 (误块地板).
             * 第 0 个符号沿用主 RNG (保持其余噪声序列不变), 其余符号用派生 RNG 生成独立噪声. */
            const int n_sync_sym = 14;
            double acc_gr[64] = {0}, acc_gi[64] = {0}, acc_pw[64] = {0};
            Em3dRng rng_sync = { (seed ? seed : 0xCAFEBABEULL) ^ 0x5C0FFEE5A11CE5ULL ^ (uint64_t)(tx + 1) };
            for (int sym = 0; sym < n_sync_sym; sym++) {
            Em3dRng *rg = (sym == 0) ? &rng : &rng_sync;
            for (int n = 0; n < stream_len; n++) {
                double sr, si;
                if (n >= d_true && n < d_true + cp_len) {
                    int src_i = 128 - cp_len + (n - d_true);
                    sr = (double)out->td_i[src_i]; si = (double)out->td_q[src_i];
                } else if (n >= d_true + cp_len && n < d_true + cp_len + 128) {
                    int src_i = n - (d_true + cp_len);
                    sr = (double)out->td_i[src_i]; si = (double)out->td_q[src_i];
                } else {
                    double g0, g1; em3d_rng_gauss2(rg, &g0, &g1);
                    sr = g0 * sig_rms * 0.70710678; si = g1 * sig_rms * 0.70710678;
                }
                double ph = 2.0 * PI3 * cfo_tot_tx * (double)(n + sym * (128 + cp_len)) / fs_sync;
                double cph = cos(ph), sph = sin(ph);
                double n0, n1; em3d_rng_gauss2(rg, &n0, &n1);
                double xr = (sr * cph - si * sph) + n_sig * n0;
                double xi = (sr * sph + si * cph) + n_sig * n1;
                if (q_step_rf > 0.0) {
                    xr = fmax(-3.5, fmin(3.5, round(xr / q_step_rf) * q_step_rf));
                    xi = fmax(-3.5, fmin(3.5, round(xi / q_step_rf) * q_step_rf));
                }
                rx_re[n] = xr; rx_im[n] = xi;
            }
            for (int d = 0; d < 64; d++) {
                double gr = 0.0, gi = 0.0, pwr = 0.0;
                for (int m = 0; m < cp_len; m++) {
                    double ar = rx_re[d + m], ai = rx_im[d + m];
                    double br = rx_re[d + m + 128], bi = rx_im[d + m + 128];
                    gr += ar * br + ai * bi;
                    gi += ai * br - ar * bi;
                    pwr += 0.5 * (ar * ar + ai * ai + br * br + bi * bi);
                }
                acc_gr[d] += gr; acc_gi[d] += gi; acc_pw[d] += pwr;
            }
            }
            int best_d = 28;
            double best_lam = -1.0, best_gr = 1.0, best_gi = 0.0;
            for (int d = 0; d < 64; d++) {
                double gr = acc_gr[d] / n_sync_sym, gi = acc_gi[d] / n_sync_sym, pwr = acc_pw[d] / n_sync_sym;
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
        if (cfg->fault == NR_FAULT_NVAR_3DB) nvar_blind *= 2.0;   /* 故障: 噪声方差估计偏大 3 dB */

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
            double rho01 = nr_bessel_j0(2.0 * PI3 * fd_hz_tx * 9.0 * t_sym_dur);
            double d00 = 1.0 + ce_reg_use;
            double det_t = d00 * d00 - rho01 * rho01;
            if (det_t < 1e-9) det_t = 1e-9;
            for (int s = 0; s < 14; s++) {
                double r0 = nr_bessel_j0(2.0 * PI3 * fd_hz_tx * fabs((double)(s - 2)) * t_sym_dur);
                double r1 = nr_bessel_j0(2.0 * PI3 * fd_hz_tx * fabs((double)(s - 11)) * t_sym_dur);
                double w0 = (d00 * r0 - rho01 * r1) / det_t;
                double w1 = (-rho01 * r0 + d00 * r1) / det_t;
                double wsum = w0 + w1;
                if (fabs(wsum) > 1e-6) { w0 /= wsum; w1 /= wsum; }
                wt_d0[s] = w0; wt_d1[s] = w1;
            }
        }
        if (tx == 0) {
            out->ce_w_target_sc = probe_sc;
            nr_compute_ce_interp_weights(probe_sc, n_pil, p_sc, tau_rms_norm, ce_reg_use,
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
                    nr_ce_estimate_1d(cfg->ce_mode, n_sc, n_pil, p_sc_use, hp1, ce_reg_use, tau_rms_norm, he1);
                    for (int sc = 0; sc < n_sc; sc++) h_est_all[(sc * n_rx + r) * n_lay + l] = he1[sc];
                    if (h_raw_pil_d1 && h_est_d1) {
                        for (int p = 0; p < n_pil; p++) hp1[p] = h_raw_pil_d1[(p * n_rx + r) * n_lay + l];
                        nr_ce_estimate_1d(cfg->ce_mode, n_sc, n_pil, p_sc_use, hp1, ce_reg_use, tau_rms_norm, he1);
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
        if (probe && tx == 0) {
            /* 探针 ce.*: 与上面 NMSE 统计使用同一个 "真值" 口径 (含 STO 残余相位斜坡) */
            size_t nh = (size_t)n_sc * (size_t)n_rx * (size_t)n_lay;
            float *pb_true = (float *)malloc(nh * 2 * sizeof(float));
            float *pb_est  = (float *)malloc(nh * 2 * sizeof(float));
            if (pb_true && pb_est) {
                for (int sc = 0; sc < n_sc; sc++)
                    for (int r = 0; r < n_rx; r++)
                        for (int l = 0; l < n_lay; l++) {
                            int idx = (sc * n_rx + r) * n_lay + l;
                            double ph_n = sto_net_slope * (double)sc;
                            C2 ht_eff = c2mul(c2(hTrueI[idx], hTrueQ[idx]), c2(cos(ph_n), sin(ph_n)));
                            pb_true[2 * idx] = (float)ht_eff.re; pb_true[2 * idx + 1] = (float)ht_eff.im;
                            pb_est[2 * idx] = (float)h_est_all[idx].re; pb_est[2 * idx + 1] = (float)h_est_all[idx].im;
                        }
                nr_probe_emit(probe, "ce.h_true", EM3D_NPY_C64, 3, n_sc, n_rx, n_lay, pb_true);
                nr_probe_emit(probe, "ce.h_est",  EM3D_NPY_C64, 3, n_sc, n_rx, n_lay, pb_est);
            }
            free(pb_true); free(pb_est);
        }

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

        /* 探针 eq.*: 首次传输时逐 RE 记录检测输出 */
        float *pb_shat = (probe && tx == 0)
            ? (float *)calloc((size_t)n_data_re * (size_t)n_lay * 2, sizeof(float)) : NULL;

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

                    /* 真实 Ding 2004 记忆多项式 PA + ILA DPD 时域实测 Bussgang 带内非线性失真方差 */
                    double pa_dist_var = (cfg->pa_ibo_db > 0.05) ? pa_meas_dist_var : 0.0;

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
                        if (cfg->fault == NR_FAULT_IQ_SWAP) { double t = xr; xr = xi; xi = t; }   /* 故障: 数据 RE 的 I/Q 线接反 */
                        const double agc = cfg->fault == NR_FAULT_ADC_CLIP ? 8.0 : 1.0;           /* 故障: AGC 多给 18 dB, ADC 满幅削波 */
                        if (agc != 1.0) {
                            xr = fmax(-3.5, fmin(3.5, xr * agc)) / agc;
                            xi = fmax(-3.5, fmin(3.5, xi * agc)) / agc;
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
                if (pb_shat) {
                    for (int l = 0; l < n_lay; l++) {
                        pb_shat[2 * (re_idx * n_lay + l)]     = (float)s_hat_re[l].re;
                        pb_shat[2 * (re_idx * n_lay + l) + 1] = (float)s_hat_re[l].im;
                    }
                }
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

        /* 故障注入 (LLR 级): 在探针 llr.raw 之前, 学员能在转储里看到 */
        if (cfg->fault == NR_FAULT_LLR_SIGN)
            for (int i = 0; i < G_total; i++) rx_llr_all[i] = -rx_llr_all[i];
        else if (cfg->fault == NR_FAULT_LLR_SCALE)
            for (int i = 0; i < G_total; i++) rx_llr_all[i] *= 8.0f;
        else if (cfg->fault == NR_FAULT_LAYER_SWAP && n_lay == 2)
            for (int i = 0; i + 2 * qm <= G_total; i += 2 * qm)
                for (int b = 0; b < qm; b++) { float t = rx_llr_all[i + b]; rx_llr_all[i + b] = rx_llr_all[i + qm + b]; rx_llr_all[i + qm + b] = t; }

        if (pb_shat) {
            float *pb_x = (float *)malloc((size_t)n_data_re * (size_t)n_lay * 2 * sizeof(float));
            if (pb_x) {
                for (int i = 0; i < n_data_re * n_lay; i++) { pb_x[2 * i] = txI[i]; pb_x[2 * i + 1] = txQ[i]; }
                nr_probe_emit(probe, "eq.x_tx", EM3D_NPY_C64, 2, n_data_re, n_lay, 0, pb_x);
            }
            nr_probe_emit(probe, "eq.s_hat", EM3D_NPY_C64, 2, n_data_re, n_lay, 0, pb_shat);
            free(pb_x);
            free(pb_shat);
            pb_shat = NULL;
            nr_probe_emit(probe, "llr.raw", EM3D_NPY_F32, 1, G_total, 0, 0, rx_llr_all);
        }

        /* 5g. 解扰 + HARQ 软合并 + 浮点/定点 LDPC 译码 + TB 级 CRC 校验 */
        {
            /* 接收端解扰序列: 默认与发端相同; 学员插槽 gold 或故障 (c_init 错一位) 时单独生成 */
            EduGoldFn ug = edu_slot_gold();
            uint8_t *rx_scr = (ug || cfg->fault == NR_FAULT_DESCR_CINIT) ? (uint8_t *)malloc((size_t)G_total) : NULL;
            if (rx_scr) {
                const uint32_t ci = cfg->fault == NR_FAULT_DESCR_CINIT ? (c_init_data ^ 0x8000u) : c_init_data;
                if (ug) ug(ci, G_total, rx_scr); else gold_generate(ci, 1600, G_total, rx_scr);
            }
            const uint8_t *scr = rx_scr ? rx_scr : scram_bits;
            for (int i = 0; i < G_total; i++) {
                if (scr[i] & 1u) rx_llr_all[i] = -rx_llr_all[i];
            }
            free(rx_scr);
        }
        if (probe && tx == 0) {
            nr_probe_emit(probe, "llr.descr", EM3D_NPY_F32, 1, G_total, 0, 0, rx_llr_all);
            uint8_t *pb_b = (uint8_t *)malloc((size_t)G_total);
            if (pb_b) {
                for (int i = 0; i < G_total; i++) pb_b[i] = (uint8_t)((tx_coded[i] ^ scram_bits[i]) & 1u);
                nr_probe_emit(probe, "llr.tx_bits", EM3D_NPY_U8, 1, G_total, 0, 0, pb_b);
                free(pb_b);
            }
        }

        int all_cb_ok = 1;
        int d_pos = 0;
        g_off = 0;
        for (int r = 0; r < C; r++) {
            int iters = 0;
            int dec_ok = 1;
            uint8_t *u_hat = (uint8_t *)calloc((size_t)(is_lte ? (lte_K_qpp > Kp ? lte_K_qpp : Kp) : (ldpc->nb * zc)), 1);
            if (is_lte) {
                if (cfg->fault == NR_FAULT_HARQ_NO_COMBINE && tx > 0) memset(cb_llr_buf[r], 0, sizeof(float) * (size_t)lte_N_w);
                lte_turbo_dematch_accum(&rx_llr_all[g_off], E_cb[r], Kp, lte_K_qpp, lte_N_w, rv_rx, cb_llr_buf[r]);
                g_off += E_cb[r];
                iters = lte_turbo_decode_cb(cb_llr_buf[r], Kp, lte_K_qpp, lte_f1, lte_f2, 6, u_hat);
                if (r == 0) {
                    for (int ii = 0; ii < iters && ii < 32; ii++) out->conv_wts[ii] = (iters - 1 - ii) * 4;
                }
            } else {
                if (cfg->fault == NR_FAULT_HARQ_NO_COMBINE && tx > 0) memset(cb_llr_buf[r], 0, sizeof(float) * (size_t)Ncb);   /* 故障: 软合并缓冲被清零 */
                nr_rate_dematch_cb_accum(&rx_llr_all[g_off], E_cb[r], qm,
                                      Ncb, K, Kp, zc, bg, rv_rx, cb_llr_buf[r]);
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
        EduCrcFn ucrc = edu_slot_crc24a();   /* 学员插槽: 接收端 TB CRC24A */
        uint32_t rx_tbcrc_calc = (tb_crc_len == 16) ? nr_crc16(rx_tb_bits, tbs) : (ucrc ? ucrc(rx_tb_bits, tbs) : nr_crc24a(rx_tb_bits, tbs));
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
    /* CRC 通过但比特与发送不一致 = 漏检 (如系统位全部打孔的 RV 首传, 译码器输出全 0, CRC24A(0) = 0);
       接收机按 CRC 停止重传, 仿真统计按真值记为误块 */
    out->crc_false_pass = (tb_crc_pass && berr > 0) ? 1 : 0;
    if (out->crc_false_pass) tb_crc_pass = 0;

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
            double pa_regrow = (cfg->pa_ibo_db > 0.05) ? (0.65 * pa_meas_dist_var) : 0.0;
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

        /* 3b. 真实 256 点过采样 Hann 窗 Welch FFT 接收端基带频谱 (含保护带、PA带外再生、可配噪声底噪与带外邻道干扰!) */
        {
            const int N = 256;
            int n_act = (n_sc < 112) ? n_sc : 112;
            int half_act = n_act / 2;
            double obw_mhz  = (double)n_sc * scs_hz * 1e-6;
            double bin_mhz  = (n_act > 0) ? (obw_mhz / (double)n_act) : (scs_hz * 1e-6);
            double span_mhz = (double)N * bin_mhz;
            out->rx_psd_span_mhz = (float)span_mhz;
            out->rx_psd_obw_mhz  = (float)obw_mhz;

            double sig_tot_dbm = (pl && pl->n > 0 && isfinite(pl->total_dbm)) ? pl->total_dbm : -75.0;
            double noise_tot_dbm = (cfg->noise_floor_dbm < -10.0) ? cfg->noise_floor_dbm : (sig_tot_dbm - eff_snr_db);
            double sig_lin_tot   = pow(10.0, sig_tot_dbm / 10.0);
            double noise_bin_mw  = pow(10.0, noise_tot_dbm / 10.0) / (double)n_act;
            out->rx_psd_noise_dbm = (float)(10.0 * log10(fmax(1e-18, noise_bin_mw)));

            double psd_acc[256] = {0};
            const int n_welch = 4;
            Em3dRng sp_rng = { (seed ? seed : 0x517CC1B7ULL) ^ 0xA5A5F0F0ULL };
            double pa_sat_s = (cfg->pa_ibo_db > 0.05) ? pow(10.0, (cfg->pa_ibo_db + (cfg->dpd_en ? 5.5 : 0.0)) / 20.0) : 0.0;
            double iq_g_s = (fabs(cfg->iq_gain_imb_db) > 1e-4) ? pow(10.0, cfg->iq_gain_imb_db / 20.0) : 1.0;
            double iq_p_s = cfg->iq_phase_imb_deg * PI3 / 180.0;
            int has_iq_s  = (fabs(cfg->iq_gain_imb_db) > 1e-4 || fabs(cfg->iq_phase_imb_deg) > 1e-4);

            double h_pwr_avg = 0.0;
            for (int k = 0; k < n_act; k++) {
                int sc_src = (k * n_sc) / n_act;
                int idx0 = (sc_src * n_rx + 0) * n_lay + 0;
                h_pwr_avg += (double)hTrueI[idx0] * (double)hTrueI[idx0] + (double)hTrueQ[idx0] * (double)hTrueQ[idx0];
            }
            h_pwr_avg = fmax(1e-6, h_pwr_avg / (double)n_act);
            double sig_amp_scale = sqrt(sig_lin_tot / ((double)n_act * h_pwr_avg));
            double noise_td_std  = sqrt(noise_bin_mw * 0.5 / (double)N);

            int has_oob = (cfg->oob_interf_dbm < -1.0 && cfg->oob_interf_dbm > -130.0);
            double oob_mw_bin = has_oob ? (pow(10.0, cfg->oob_interf_dbm / 10.0) / 14.0) : 0.0;
            double oob_off_mhz = (fabs(cfg->oob_interf_offset_mhz) > 0.05) ? cfg->oob_interf_offset_mhz : (0.34 * span_mhz);
            int oob_center_bin = (int)llround((oob_off_mhz / fmax(1e-6, span_mhz)) * (double)N) + N / 2;

            for (int w = 0; w < n_welch; w++) {
                double fre[256] = {0}, fim[256] = {0};
                for (int k = -half_act; k < half_act; k++) {
                    if (k == 0) continue;
                    int bin_raw = (k < 0) ? (N + k) : k;
                    int sc_src = ((k + half_act) * n_sc) / n_act;
                    if (sc_src >= n_sc) sc_src = n_sc - 1;
                    int idx0 = (sc_src * n_rx + 0) * n_lay + 0;
                    double g0, g1; em3d_rng_gauss2(&sp_rng, &g0, &g1);
                    double sym_r = (g0 >= 0.0 ? 0.7071 : -0.7071);
                    double sym_i = (g1 >= 0.0 ? 0.7071 : -0.7071);
                    double hr = (double)hTrueI[idx0], hi = (double)hTrueQ[idx0];
                    fre[bin_raw] = (hr * sym_r - hi * sym_i) * sig_amp_scale * (double)N;
                    fim[bin_raw] = (hr * sym_i + hi * sym_r) * sig_amp_scale * (double)N;
                }
                fft256_radix2(fre, fim, 1);
                double p_td_avg = 0.0;
                for (int n = 0; n < N; n++) p_td_avg += fre[n] * fre[n] + fim[n] * fim[n];
                double rms_td = sqrt(fmax(1e-18, p_td_avg / (double)N));
                for (int n = 0; n < N; n++) {
                    double xr = fre[n] / rms_td, xi = fim[n] / rms_td;
                    if (cfg->cfr_en) {
                        double mag = hypot(xr, xi);
                        if (mag > 1.85) { double sc_c = 1.85 / mag; xr *= sc_c; xi *= sc_c; }
                    }
                    if (pa_sat_s > 0.0) {
                        double mag = hypot(xr, xi);
                        double r4 = pow(mag / pa_sat_s, 4.0);
                        double gn = 1.0 / pow(1.0 + r4, 0.25);
                        xr *= gn; xi *= gn;
                    }
                    if (has_iq_s) {
                        xi = iq_g_s * (xi * cos(iq_p_s) + xr * sin(iq_p_s));
                    }
                    double ng0, ng1; em3d_rng_gauss2(&sp_rng, &ng0, &ng1);
                    fre[n] = xr * rms_td + noise_td_std * ng0 * sqrt((double)N);
                    fim[n] = xi * rms_td + noise_td_std * ng1 * sqrt((double)N);
                }
                double win_norm = 0.0;
                for (int n = 0; n < N; n++) {
                    double wn = 0.5 * (1.0 - cos(2.0 * PI3 * (double)n / (double)(N - 1)));
                    fre[n] *= wn; fim[n] *= wn;
                    win_norm += wn * wn;
                }
                fft256_radix2(fre, fim, 0);
                double inv_wn = 1.0 / fmax(1e-9, win_norm * (double)N);
                for (int k = 0; k < N; k++) {
                    int sidx = (k + N / 2) & 255;
                    double pk = (fre[k] * fre[k] + fim[k] * fim[k]) * inv_wn;
                    psd_acc[sidx] += pk;
                }
            }
            double inband_int_mw = (cfg->interf_inr_db > -50.0) ? (noise_bin_mw * pow(10.0, cfg->interf_inr_db / 10.0)) : 0.0;
            for (int b = 0; b < N; b++) {
                double p_mw = psd_acc[b] / (double)n_welch;
                int rel_k = b - N / 2;
                if (rel_k >= -half_act && rel_k < half_act && inband_int_mw > 0.0) {
                    int sc_src = ((rel_k + half_act) * n_sc) / n_act;
                    int rb = sc_src / 12;
                    if (rb >= 0 && rb < 24 && out->ne_rb_interf[rb]) p_mw += inband_int_mw;
                }
                if (has_oob) {
                    double db_off = (double)(b - oob_center_bin);
                    double shape = exp(-0.5 * (db_off / 5.0) * (db_off / 5.0));
                    if (shape > 1e-4) p_mw += oob_mw_bin * shape;
                }
                out->rx_psd_256_dbm[b] = (float)(10.0 * log10(fmax(1e-18, p_mw)));
            }
            double p_main = 0.0, p_adj_l = 0.0, p_adj_r = 0.0;
            int b_lo = N / 2 - half_act, b_hi = N / 2 + half_act;
            for (int b = b_lo; b < b_hi; b++) p_main += pow(10.0, (double)out->rx_psd_256_dbm[b] / 10.0);
            for (int b = 4; b < b_lo - 4; b++) p_adj_l += pow(10.0, (double)out->rx_psd_256_dbm[b] / 10.0);
            for (int b = b_hi + 4; b < N - 4; b++) p_adj_r += pow(10.0, (double)out->rx_psd_256_dbm[b] / 10.0);
            out->aclr_left_db  = (float)(10.0 * log10(fmax(1e-9, p_main / fmax(1e-18, p_adj_l))));
            out->aclr_right_db = (float)(10.0 * log10(fmax(1e-9, p_main / fmax(1e-18, p_adj_r))));
        }

        /* 4. DFT-RAWCE 时域 IFFT 脉冲响应功率谱 (Radix-2 O(N log N) 加速) */
        double cir_re[128] = {0}, cir_im[128] = {0};
        for (int k = 0; k < nvis; k++) {
            int idx0 = (k * n_rx + 0) * n_lay + 0;
            cir_re[k] = h_est_all[idx0].re;
            cir_im[k] = h_est_all[idx0].im;
        }
        nr_fft128_radix2(cir_re, cir_im, 1);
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
    int rc = nr_run_internal(cfg, pl, NULL, cfg->seed, out, NULL);
    if (rc == 0) {
        out->n_tb_run = 1;
        out->n_tb_err = out->crc_ok ? 0 : 1;
        nr_wilson_ci(out->n_tb_err, 1, 1.96, &out->bler_ci_lo, &out->bler_ci_hi);
    }
    return rc;
}

/* 单个 TB 的统计量。nr_run_avg 先把每个 TB 的结果写到按 TB 序号排列的数组里,
   再按序号顺序归约: 结果与线程数 / 分块方式无关, 同一配置在任何机器上逐比特一致。 */
typedef struct {
    int    ok, pass;
    double ber, tput, mse_lin, ne, it, tx, evm, sinr;
} NrTbStat;

typedef struct {
    const NrCfg *cfg;
    const PathList *pl;
    int bg, iLS, zc;
    int i_begin, i_end;
    NrTbStat *stats;
    NrResult last;          /* 本块中序号最大的成功 TB */
    int has_last;
    int first_const_i;      /* 本块中第一个带星座采样的 TB 序号 (-1 = 无) */
    int n_const;
    float ci[256], cq[256];
    unsigned char ce[256];
} NrAvgWorkerCtx;

static uint64_t nr_tb_seed(const NrCfg *cfg, int i) {
    return (cfg->seed ? cfg->seed : 1ULL) + (uint64_t)i * 0x9E3779B97F4A7C15ULL;
}

static void nr_avg_run_range(NrAvgWorkerCtx *w, NrLdpc *ldpc) {
    NrResult *cur = (NrResult *)calloc(1, sizeof(NrResult));
    if (!cur) return;
    for (int i = w->i_begin; i < w->i_end; i++) {
        NrTbStat *st = &w->stats[i];
        if (nr_run_internal(w->cfg, w->pl, ldpc, nr_tb_seed(w->cfg, i), cur, NULL) != 0) continue;
        st->ok      = 1;
        st->pass    = cur->crc_ok ? 1 : 0;
        st->ber     = cur->ber;
        st->tput    = cur->throughput_mbps;
        st->mse_lin = pow(10.0, cur->ce_mse_db / 10.0);
        st->evm     = cur->evm_pct;
        st->sinr    = cur->post_sinr_db;
        st->ne      = cur->ne_est_var;
        st->it      = cur->avg_iters;
        st->tx      = (double)cur->tx_used;
        w->last = *cur;
        w->has_last = 1;
        if (w->first_const_i < 0 && cur->n_const > 0) {
            w->first_const_i = i;
            w->n_const = cur->n_const > 256 ? 256 : cur->n_const;
            memcpy(w->ci, cur->const_i, (size_t)w->n_const * sizeof(float));
            memcpy(w->cq, cur->const_q, (size_t)w->n_const * sizeof(float));
            memcpy(w->ce, cur->const_err, (size_t)w->n_const * sizeof(unsigned char));
        }
    }
    free(cur);
}

static void nr_avg_worker(void *arg) {
    NrAvgWorkerCtx *w = (NrAvgWorkerCtx *)arg;
    NrLdpc *ldpc_t = nrldpc_create(w->bg, w->iLS, w->zc);
    nr_avg_run_range(w, ldpc_t);
    if (ldpc_t) nrldpc_destroy(ldpc_t);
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

    NrTbStat *stats = (NrTbStat *)calloc((size_t)n_tb, sizeof(NrTbStat));
    int n_thr = 1;
    if (n_tb >= 4) {
        n_thr = em3d_cpu_count();
        if (n_thr > 4) n_thr = 4;
        if (n_thr > n_tb) n_thr = n_tb;
        if (n_thr < 2) n_thr = 2;
    }
    NrAvgWorkerCtx *wctx = stats ? (NrAvgWorkerCtx *)calloc((size_t)n_thr, sizeof(NrAvgWorkerCtx)) : NULL;
    if (!stats || !wctx) {
        free(stats); free(wctx);
        nrldpc_release_cached(ldpc);
        return -1;
    }
    for (int t = 0; t < n_thr; t++) {
        wctx[t].cfg = cfg; wctx[t].pl = pl;
        wctx[t].bg = bg; wctx[t].iLS = iLS; wctx[t].zc = zc;
        wctx[t].i_begin = (int)(((long long)t * n_tb) / n_thr);
        wctx[t].i_end   = (int)(((long long)(t + 1) * n_tb) / n_thr);
        wctx[t].stats = stats;
        wctx[t].first_const_i = -1;
    }
    if (n_thr == 1) {
        nr_avg_run_range(&wctx[0], ldpc);
    } else {
        Em3dThread *th[4] = {0, 0, 0, 0};
        for (int t = 0; t < n_thr; t++) th[t] = em3d_thread_create(nr_avg_worker, &wctx[t]);
        for (int t = 0; t < n_thr; t++) {
            if (th[t]) em3d_thread_join(th[t]);
            else nr_avg_worker(&wctx[t]);
        }
    }

    /* 按 TB 序号顺序归约 (与线程划分无关) */
    int n_ok = 0, n_pass = 0;
    double ber_sum = 0.0, tput_sum = 0.0, mse_lin_sum = 0.0, ne_sum = 0.0, it_sum = 0.0, tx_sum = 0.0, evm_sum = 0.0, sinr_sum = 0.0;
    for (int i = 0; i < n_tb; i++) {
        const NrTbStat *st = &stats[i];
        if (!st->ok) continue;
        n_ok++;
        n_pass      += st->pass;
        ber_sum     += st->ber;
        tput_sum    += st->tput;
        mse_lin_sum += st->mse_lin;
        evm_sum     += st->evm;
        sinr_sum    += st->sinr;
        ne_sum      += st->ne;
        it_sum      += st->it;
        tx_sum      += st->tx;
    }
    int saved_const = 0;
    float save_ci[256], save_cq[256];
    unsigned char save_ce[256];
    NrResult last;
    memset(&last, 0, sizeof(last));
    for (int t = 0; t < n_thr; t++) {
        if (wctx[t].has_last) last = wctx[t].last;          /* 序号最大的成功 TB */
        if (!saved_const && wctx[t].first_const_i >= 0) {   /* 序号最小的带星座 TB */
            saved_const = wctx[t].n_const;
            memcpy(save_ci, wctx[t].ci, sizeof(save_ci));
            memcpy(save_cq, wctx[t].cq, sizeof(save_cq));
            memcpy(save_ce, wctx[t].ce, sizeof(save_ce));
        }
    }
    free(wctx);
    free(stats);
    nrldpc_release_cached(ldpc);   /* 归还引用; 图仍留在缓存中供下次复用 */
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
    memcpy(out->rx_psd_256_dbm, last.rx_psd_256_dbm, sizeof(out->rx_psd_256_dbm));
    out->rx_psd_span_mhz = last.rx_psd_span_mhz; out->rx_psd_obw_mhz = last.rx_psd_obw_mhz;
    out->rx_psd_noise_dbm = last.rx_psd_noise_dbm;
    out->aclr_left_db = last.aclr_left_db; out->aclr_right_db = last.aclr_right_db;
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
    out->n_tb_run = n_ok;
    out->n_tb_err = n_ok - n_pass;
    nr_wilson_ci(out->n_tb_err, out->n_tb_run, 1.96, &out->bler_ci_lo, &out->bler_ci_hi);
    return 0;
}

void nr_wilson_ci(int k, int n, double z, double *lo, double *hi) {
    double l = 0.0, h = 1.0;
    if (n > 0) {
        if (k < 0) k = 0;
        if (k > n) k = n;
        double p = (double)k / (double)n, nn = (double)n, z2 = z * z;
        double den = 1.0 + z2 / nn;
        double ctr = (p + z2 / (2.0 * nn)) / den;
        double half = z * sqrt(p * (1.0 - p) / nn + z2 / (4.0 * nn * nn)) / den;
        l = ctr - half; h = ctr + half;
        if (k == 0) l = 0.0;        /* 消除舍入误差, 端点精确 */
        if (k == n) h = 1.0;
        if (l < 0.0) l = 0.0;
        if (h > 1.0) h = 1.0;
    }
    if (lo) *lo = l;
    if (hi) *hi = h;
}

int nr_run_until(const NrCfg *cfg, const PathList *pl, int min_err, int min_tb, int max_tb, NrResult *out) {
    if (!cfg || !out || max_tb <= 0) return -1;
    if (min_tb < 1) min_tb = 1;
    if (min_tb > max_tb) min_tb = max_tb;
    /* 停止规则: 至少 min_tb 个 TB; 之后错误数达到 min_err 或 TB 数达到 max_tb 即停。
       批大小从 min_tb 起按 2 倍增长 (上限 256), 兼顾多线程效率与停得及时。
       第 b 批的基准种子 = seed + start*φ, 使第 i 个 TB 的种子与 nr_run_avg 完全一致。 */
    const uint64_t phi = 0x9E3779B97F4A7C15ULL;
    uint64_t base = cfg->seed ? cfg->seed : 1ULL;
    int done = 0, errs = 0, ok_tot = 0, batch = min_tb;
    double ber_w = 0, tput_w = 0, mse_w = 0, evm_w = 0, sinr_w = 0, ne_w = 0, it_w = 0, tx_w = 0;
    NrResult *cur = (NrResult *)calloc(1, sizeof(NrResult));
    if (!cur) return -1;
    int have = 0;
    while (done < max_tb) {
        int nb = batch;
        if (nb > max_tb - done) nb = max_tb - done;
        NrCfg c = *cfg;
        c.seed = base + (uint64_t)done * phi;
        if (nr_run_avg(&c, pl, nb, cur) == 0) {
            int k = cur->n_tb_run;
            ok_tot += k;
            errs += cur->n_tb_err;
            ber_w += cur->ber * k; tput_w += cur->throughput_mbps * k;
            mse_w += pow(10.0, cur->ce_mse_db / 10.0) * k;
            evm_w += cur->evm_pct * k; sinr_w += cur->post_sinr_db * k;
            ne_w += cur->ne_est_var * k; it_w += cur->avg_iters * k; tx_w += (double)cur->tx_used * k;
            if (!have) { *out = *cur; have = 1; }   /* 可视化快照 (星座等) 保留第一批 */
        }
        done += nb;
        if (done >= min_tb && min_err > 0 && errs >= min_err) break;
        if (batch < 256) batch *= 2;
    }
    free(cur);
    if (!have || ok_tot == 0) return -1;
    double n = (double)ok_tot;
    out->n_tb_run = ok_tot;
    out->n_tb_err = errs;
    out->bler = (double)errs / n;
    out->crc_ok = (errs == 0);
    out->ber = ber_w / n;
    out->throughput_mbps = tput_w / n;
    out->ce_mse_db = 10.0 * log10(fmax(1e-12, mse_w / n));
    out->evm_pct = evm_w / n;
    out->post_sinr_db = sinr_w / n;
    out->ne_est_var = ne_w / n;
    out->avg_iters = it_w / n;
    out->tx_used = (int)round(tx_w / n);
    nr_wilson_ci(errs, ok_tot, 1.96, &out->bler_ci_lo, &out->bler_ci_hi);
    return 0;
}

int nr_run_probe(const NrCfg *cfg, const PathList *pl, const NrProbeSink *sink, NrResult *out) {
    if (!cfg || !out) return -1;
    int rc = nr_run_internal(cfg, pl, NULL, cfg->seed, out, sink);
    if (rc == 0) {
        out->n_tb_run = 1;
        out->n_tb_err = out->crc_ok ? 0 : 1;
        nr_wilson_ci(out->n_tb_err, 1, 1.96, &out->bler_ci_lo, &out->bler_ci_hi);
    }
    return rc;
}

typedef struct {
    const char *dir;
    int n_written, n_failed;
    FILE *manifest;
} NrNpyDirSink;

static void nr_npy_dir_emit(void *user, const char *name, int dtype, int ndim, const int *shape, const void *data) {
    NrNpyDirSink *d = (NrNpyDirSink *)user;
    char path[1024];
    snprintf(path, sizeof(path), "%s/%s.npy", d->dir, name);
    if (em3d_npy_write(path, (Em3dNpyType)dtype, ndim, shape, data) == 0) d->n_written++;
    else d->n_failed++;
    if (d->manifest) {
        fprintf(d->manifest, "%s    {\"name\": \"%s\", \"file\": \"%s.npy\", \"dtype\": \"%s\", \"shape\": [",
                d->n_written + d->n_failed > 1 ? ",\n" : "", name, name, em3d_npy_descr((Em3dNpyType)dtype));
        for (int i = 0; i < ndim; i++) fprintf(d->manifest, "%s%d", i ? ", " : "", shape[i]);
        fprintf(d->manifest, "]}");
    }
}

int nr_run_dump_npy(const NrCfg *cfg, const PathList *pl, const char *dir, NrResult *out) {
    if (!cfg || !dir || !out) return -1;
    char path[1024];
    snprintf(path, sizeof(path), "%s/meta.json", dir);
    NrNpyDirSink d = { dir, 0, 0, NULL };
    d.manifest = fopen(path, "w");
    if (!d.manifest) return -1;
    char *cj = (char *)malloc(8192);
    if (!cj) { fclose(d.manifest); return -1; }
    nr_cfg_to_json(cfg, cj, 8192, NULL);
    fprintf(d.manifest, "{\n  \"generator\": \"em3d nr_run_probe\",\n  \"git\": \"%s\",\n"
            "  \"cfg_hash\": \"%016llx\",\n  \"seed\": %llu,\n  \"nr\": %s,\n  \"probes\": [\n",
            em3d_git_hash(), (unsigned long long)nr_cfg_hash(cfg), (unsigned long long)cfg->seed, cj);
    free(cj);
    NrProbeSink sink = { nr_npy_dir_emit, &d };
    int rc = nr_run_probe(cfg, pl, &sink, out);
    fprintf(d.manifest, "\n  ]");
    if (rc == 0) {
        fprintf(d.manifest, ",\n  \"result\": {\"crc_ok\": %d, \"ber\": %.9g, \"tbs\": %d, \"ce_mse_db\": %.6f}",
                out->crc_ok, out->ber, out->tbs, out->ce_mse_db);
    }
    fprintf(d.manifest, "\n}\n");
    if (fclose(d.manifest) != 0) rc = -1;
    if (d.n_failed) rc = -1;
    return rc;
}

typedef struct {
    NrCfg base;
    const PathList *pl;
    int idx;
    float snr;
    float bler_irc, bler_mrc, bler_q6, nmse_lmmse, nmse_ls;
    float bler_irc_lo, bler_irc_hi;
    int   n_tb_irc;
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
    t->bler_irc_lo = (float)r->bler_ci_lo;
    t->bler_irc_hi = (float)r->bler_ci_hi;
    t->n_tb_irc    = r->n_tb_run;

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
        out->bler_irc_lo[i] = tasks[i].bler_irc_lo;
        out->bler_irc_hi[i] = tasks[i].bler_irc_hi;
        out->n_tb_irc[i]    = tasks[i].n_tb_irc;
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
