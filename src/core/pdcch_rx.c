/* pdcch_rx.c — 融合基带 NR PDCCH 盲检控制与 BRP 模块实现 */
#include "em3d/trace.h"
#include "em3d/pdcch_rx.h"
#include <string.h>

int pdcch_hash_y(int cst_id, int rnti, int slot_idx) {
    static const int A_map[3] = { 39827, 39829, 39839 };
    const int D = 65537;
    int A = A_map[(cst_id % 3 + 3) % 3];
    long long y = rnti % D;
    if (y <= 0) y = 1;
    for (int s = 0; s <= slot_idx; s++) y = (y * (long long)A) % D;
    return (int)y;
}

int pdcch_candi_cce_start(int n_cce, int al, int m_idx, int m_max, int y_val, int n_ci) {
    if (al <= 0 || n_cce < al || m_max <= 0) return 0;
    int groups = n_cce / al;
    int step = (m_idx * n_cce) / (al * m_max);
    return al * ((y_val + step + n_ci) % groups);
}

int pdcch_interleave_bundle(const PdcchCoreset *cst, int logical_bundle) {
    if (!cst || cst->bundle_size <= 0) return logical_bundle;
    int n_reg = cst->n_cce * 6;
    int n_bundle = n_reg / cst->bundle_size;
    if (n_bundle <= 0 || cst->map_type == 0 || cst->intlv_rows <= 0)
        return logical_bundle % (n_bundle > 0 ? n_bundle : 1);
    int R = cst->intlv_rows;
    int C = n_bundle / R;
    if (C <= 0) return logical_bundle % n_bundle;
    int r = logical_bundle % R;
    int c = logical_bundle / R;
    return (r * C + c + cst->shift) % n_bundle;
}

int pdcch_build_non_ovlp_cce(const PdcchCoreset *cst, const PdcchCandi *cands, int n_cands,
                             PdcchCceEntry table[PDCCH_MAX_CCE], int *out_saved_cce_ops) {
    int count = 0, saved = 0;
    int b_per_cce = (cst && cst->bundle_size > 0) ? (6 / cst->bundle_size) : 1;
    if (b_per_cce > 3) b_per_cce = 3;

    for (int ci = 0; ci < n_cands; ci++) {
        for (int i = 0; i < cands[ci].al; i++) {
            int cce = cands[ci].cce_start + i;
            int found = 0;
            for (int t = 0; t < count; t++) {
                if (table[t].cst_id == cands[ci].cst_id &&
                    table[t].sym_idx == cands[ci].sym_start &&
                    table[t].cce_idx == cce) {
                    found = 1;
                    break;
                }
            }
            if (found) {
                saved++;
            } else if (count < PDCCH_MAX_CCE) {
                PdcchCceEntry *e = &table[count++];
                e->cst_id = cands[ci].cst_id;
                e->sym_idx = cands[ci].sym_start;
                e->cce_idx = cce;
                e->n_bundles = b_per_cce;
                for (int b = 0; b < b_per_cce; b++)
                    e->bundles[b] = pdcch_interleave_bundle(cst, cce * b_per_cce + b);
                /* 升序排序 */
                for (int a = 0; a < b_per_cce - 1; a++)
                    for (int b = a + 1; b < b_per_cce; b++)
                        if (e->bundles[a] > e->bundles[b]) {
                            int tmp = e->bundles[a]; e->bundles[a] = e->bundles[b]; e->bundles[b] = tmp;
                        }
            }
        }
    }
    if (out_saved_cce_ops) *out_saved_cce_ops = saved;
    return count;
}

void pdcch_candi_snr_et(const PdcchEtInput *in, PdcchEtResult *out) {
    if (!in || !out) return;
    memset(out, 0, sizeof(*out));
    int al = in->al > 0 ? in->al : 1;
    out->cr_eq = (double)in->k_bits / (double)al;

    /* 强场使能检查: SNR_input > 18 dB */
    if (in->snr_input_db <= 18.0) return;

    if (in->inter_flag) {
        double th2 = (out->cr_eq <= 16.2) ? -12.0 : ((out->cr_eq <= 54.0) ? -6.0 : -3.0);
        out->th_used_db = th2;
        if (in->snr_cand_db < th2) {
            out->et_triggered = 1;
            out->branch = 1;
        }
    } else {
        double th0 = (al <= 2) ? -1.0 : 0.0;
        double th1 = (al <= 2) ? 18.0 : 15.0;
        out->th_used_db = th0;
        if ((in->snr_input_db - in->snr_cand_db) > th1 && in->snr_cand_db < th0) {
            out->et_triggered = 1;
            out->branch = 2;
        } else if ((in->snr_cce_max_db - in->snr_cce_min_db) > th1 && in->snr_cce_min_db < th0) {
            out->et_triggered = 1;
            out->branch = 3;
        }
    }
}

static const int POLAR_PC[32] = {
    0, 1, 2, 4, 3, 5, 6, 7, 8, 10, 12, 14, 16, 18, 20, 22,
    9, 11, 13, 15, 17, 19, 21, 23, 24, 25, 26, 28, 27, 29, 30, 31
};

PolarRmMode pdcch_polar_deratematch(const float *llr_in, int E, int K,
                                    float *llr_n_out, int *N_out) {
    int N = (E <= 128) ? 128 : ((E <= 256) ? 256 : 512);
    if (N_out) *N_out = N;
    int sub = N / 32;
    PolarRmMode mode;
    if (E >= N) {
        mode = POLAR_RM_REPETITION;
        for (int i = 0; i < N; i++) llr_n_out[i] = 0.0f;
        for (int i = 0; i < E; i++) {
            int n = i % N;
            int addr = POLAR_PC[(32 * n) / N] * sub + (n % sub);
            llr_n_out[addr] += llr_in[i];
        }
    } else if (16 * K <= 7 * E) {
        mode = POLAR_RM_PUNCTURE;
        for (int i = 0; i < N; i++) llr_n_out[i] = 0.0f; /* 打孔位置填中立值 0 */
        for (int i = 0; i < E; i++) {
            int n = i + N - E;
            int addr = POLAR_PC[(32 * n) / N] * sub + (n % sub);
            llr_n_out[addr] = llr_in[i];
        }
    } else {
        mode = POLAR_RM_SHORTEN;
        for (int i = 0; i < N; i++) llr_n_out[i] = 1e6f; /* 缩短位置填 +inf (确定 bit 0) */
        for (int i = 0; i < E; i++) {
            int addr = POLAR_PC[(32 * i) / N] * sub + (i % sub);
            llr_n_out[addr] = llr_in[i];
        }
    }
    return mode;
}

int pdcch_fa_checker(const float *llr_n, const uint8_t *rebuild_bits,
                     int N, int E, PolarRmMode mode, int *cdl_out) {
    if (!llr_n || !rebuild_bits || N <= 0) return 0;
    int start = 0, end = N;
    if (mode == POLAR_RM_PUNCTURE) { start = (N > E) ? (N - E) : 0; end = N; }
    else if (mode == POLAR_RM_SHORTEN) { start = 0; end = (E < N) ? E : N; }
    if (cdl_out) *cdl_out = end - start;
    int sub = (N >= 32) ? (N / 32) : 1;
    int ibc = 0;
    for (int n = start; n < end; n++) {
        int addr = (N >= 32) ? (POLAR_PC[(32 * n) / N] * sub + (n % sub)) : n;
        if (addr < 0 || addr >= N) continue;
        float l = llr_n[addr];
        uint8_t b = rebuild_bits[addr] & 1u;
        if (l == 0.0f || (l < 0.0f && b == 0) || (l > 0.0f && b == 1))
            ibc++;
    }
    return ibc;
}

#include <math.h>
#include <stdlib.h>
#include <stdio.h>

uint32_t pdcch_crc24c(const uint8_t *dci_bits, int a_len, uint16_t rnti) {
    /* 3GPP TS 38.212 §5.1.2 CRC24C: 0x1B2B117, PDCCH 需先输入 24 个全 1 前缀 */
    const uint32_t poly = 0x1B2B117u;
    uint32_t reg = 0u;
    for (int i = 0; i < 24; i++) {
        uint32_t bit = 1u;
        uint32_t msb = (reg >> 23) & 1u;
        reg = ((reg << 1) | bit) & 0xFFFFFFu;
        if (msb) reg ^= (poly & 0xFFFFFFu);
    }
    for (int i = 0; i < a_len; i++) {
        uint32_t bit = (uint32_t)(dci_bits[i] & 1u);
        uint32_t msb = (reg >> 23) & 1u;
        reg = ((reg << 1) | bit) & 0xFFFFFFu;
        if (msb) reg ^= (poly & 0xFFFFFFu);
    }
    for (int i = 0; i < 24; i++) {
        uint32_t msb = (reg >> 23) & 1u;
        reg = (reg << 1) & 0xFFFFFFu;
        if (msb) reg ^= (poly & 0xFFFFFFu);
    }
    return reg ^ (uint32_t)rnti;
}

static void polar_build_frozen_mask(int N, int E, int K, PolarRmMode mode, uint8_t *frozen) {
    int sub = N / 32;
    uint8_t forced_frozen[512];
    memset(forced_frozen, 0, sizeof(forced_frozen));
    if (mode == POLAR_RM_PUNCTURE) {
        for (int n = 0; n < N - E; n++) {
            int addr = POLAR_PC[(32 * n) / N] * sub + (n % sub);
            if (addr < N) forced_frozen[addr] = 1;
        }
    } else if (mode == POLAR_RM_SHORTEN) {
        for (int n = E; n < N; n++) {
            int addr = POLAR_PC[(32 * n) / N] * sub + (n % sub);
            if (addr < N) forced_frozen[addr] = 1;
        }
    }
    /* Polarization Weight (PW) 可靠度排序: W_i = sum_b bit(i,b) * 2^(b/4) */
    double pw[512];
    int idx[512];
    int n_log = 0;
    while ((1 << n_log) < N) n_log++;
    for (int i = 0; i < N; i++) {
        double w = 0.0;
        for (int b = 0; b < n_log; b++) {
            if ((i >> b) & 1) w += pow(2.0, 0.25 * (double)b);
        }
        pw[i] = forced_frozen[i] ? -1e9 : w;
        idx[i] = i;
    }
    /* 按可靠度降序选出前 K 个信息比特位 */
    for (int i = 0; i < N; i++) frozen[i] = 1;
    for (int k = 0; k < K && k < N; k++) {
        int best = k;
        for (int j = k + 1; j < N; j++) {
            if (pw[idx[j]] > pw[idx[best]]) best = j;
        }
        int tmp = idx[k]; idx[k] = idx[best]; idx[best] = tmp;
        if (pw[idx[k]] > -1e8) frozen[idx[k]] = 0;
    }
}

static void polar_butterfly_encode(const uint8_t *u, int N, uint8_t *c) {
    memcpy(c, u, (size_t)N);
    for (int step = 1; step < N; step <<= 1) {
        for (int i = 0; i < N; i += (step << 1)) {
            for (int j = 0; j < step; j++) {
                c[i + j] ^= c[i + j + step];
            }
        }
    }
}

PolarRmMode pdcch_polar_encode(const uint8_t *k_bits, int K, int E,
                               uint8_t *code_n_out, uint8_t *rm_bits_out, int *N_out) {
    int N = (E <= 128) ? 128 : ((E <= 256) ? 256 : 512);
    if (N_out) *N_out = N;
    int sub = N / 32;
    PolarRmMode mode;
    if (E >= N) mode = POLAR_RM_REPETITION;
    else if (16 * K <= 7 * E) mode = POLAR_RM_PUNCTURE;
    else mode = POLAR_RM_SHORTEN;

    uint8_t frozen[512], u[512], c[512];
    polar_build_frozen_mask(N, E, K, mode, frozen);
    int pos = 0;
    for (int i = 0; i < N; i++) u[i] = frozen[i] ? 0u : (pos < K ? (k_bits[pos++] & 1u) : 0u);
    polar_butterfly_encode(u, N, c);
    if (code_n_out) memcpy(code_n_out, c, (size_t)N);

    /* 32 子块交织 + 速率匹配 (与 pdcch_polar_deratematch 严格互逆) */
    if (rm_bits_out) {
        if (mode == POLAR_RM_REPETITION) {
            for (int i = 0; i < E; i++) {
                int n = i % N;
                int addr = POLAR_PC[(32 * n) / N] * sub + (n % sub);
                rm_bits_out[i] = c[addr];
            }
        } else if (mode == POLAR_RM_PUNCTURE) {
            for (int i = 0; i < E; i++) {
                int n = i + N - E;
                int addr = POLAR_PC[(32 * n) / N] * sub + (n % sub);
                rm_bits_out[i] = c[addr];
            }
        } else {
            for (int i = 0; i < E; i++) {
                int addr = POLAR_PC[(32 * i) / N] * sub + (i % sub);
                rm_bits_out[i] = c[addr];
            }
        }
    }
    return mode;
}

static inline float polar_f_minsum(float a, float b) {
    float sa = (a >= 0.0f) ? 1.0f : -1.0f;
    float sb = (b >= 0.0f) ? 1.0f : -1.0f;
    float aa = fabsf(a), ab = fabsf(b);
    return sa * sb * (aa < ab ? aa : ab);
}

/* trace: 每层 (长度 n) 的 α / β 缓冲按 "alpha.n" / "beta.n" 登记; 同一长度同时只有一个活动栈帧 */
static void polar_tw(const char *pfx, int n, const void *p, Em3dTvType ty) {
#if EM3D_TRACE
    if (em3d_trace_on && em3d_trace_active()) {
        char nm[24];
        snprintf(nm, sizeof nm, "%s.%d", pfx, n);
        em3d_trace_watch(em3d_trace_active(), nm, p, ty, n);
    }
#else
    (void)pfx; (void)n; (void)p; (void)ty;
#endif
}

static void polar_sc_rec(const float *llr, int len, int offset,
                         const uint8_t *frozen, uint8_t *u_hat, uint8_t *beta) {
    if (len <= 1) {
        uint8_t b = frozen[offset] ? 0u : ((llr[0] < 0.0f) ? 1u : 0u);
        u_hat[offset] = b;
        beta[0] = b;
        EM3D_SCALAR("llr_leaf", llr[0]); EM3D_SCALAR("frozen", frozen[offset]);
        EM3D_STEP("polar.leaf", 0, offset); /* @step polar.leaf */
        return;
    }
    int lv = 0; while ((1 << lv) < len) lv++;
    int half = len >> 1;
    float llr_l[256], llr_r[256];
    uint8_t beta_l[256], beta_r[256];
    for (int i = 0; i < half; i++) llr_l[i] = polar_f_minsum(llr[i], llr[i + half]);
    polar_tw("alpha", half, llr_l, EM3D_TV_F32);
    EM3D_STEP("polar.f", lv, offset); /* @step polar.f */
    polar_sc_rec(llr_l, half, offset, frozen, u_hat, beta_l);
    for (int i = 0; i < half; i++) {
        llr_r[i] = (beta_l[i] ? -llr[i] : llr[i]) + llr[i + half];
    }
    polar_tw("alpha", half, llr_r, EM3D_TV_F32);
    EM3D_STEP("polar.g", lv, offset + half); /* @step polar.g */
    polar_sc_rec(llr_r, half, offset + half, frozen, u_hat, beta_r);
    for (int i = 0; i < half; i++) {
        beta[i] = beta_l[i] ^ beta_r[i];
        beta[i + half] = beta_r[i];
    }
    polar_tw("alpha", half, NULL, EM3D_TV_F32);
    polar_tw("beta", len, beta, EM3D_TV_U8);
    EM3D_STEP("polar.combine", lv, offset); /* @step polar.combine */
    polar_tw("beta", len, NULL, EM3D_TV_U8);
}

void pdcch_polar_sc_decode(const float *llr_n, int N, int E, int K, PolarRmMode mode,
                           uint8_t *k_hat_out, uint8_t *rebuild_code_n) {
    if (N > 512) N = 512;
    uint8_t frozen[512], u_hat[512], beta[512];
    polar_build_frozen_mask(N, E, K, mode, frozen);
    memset(u_hat, 0, sizeof u_hat);
    EM3D_WATCH("u_hat", u_hat, EM3D_TV_U8, N);
    polar_sc_rec(llr_n, N, 0, frozen, u_hat, beta);
    EM3D_WATCH("u_hat", NULL, EM3D_TV_U8, N);
    int pos = 0;
    for (int i = 0; i < N && pos < K; i++) {
        if (!frozen[i]) {
            if (k_hat_out) k_hat_out[pos] = u_hat[i];
            pos++;
        }
    }
    if (rebuild_code_n) memcpy(rebuild_code_n, beta, (size_t)N);
}

void pdcch_polar_bit_roles(int N, int E, int K, PolarRmMode mode,
                           const float *llr_n, const uint8_t *rebuild_bits,
                           uint8_t *roles_out) {
    if (!roles_out || N <= 0) return;
    int N_real = (N > 512) ? 512 : N;
    uint8_t frozen[512], roles_full[512];
    polar_build_frozen_mask(N_real, E, K, mode, frozen);
    int sub = (N_real >= 32) ? (N_real / 32) : 1;
    for (int i = 0; i < N_real; i++) roles_full[i] = frozen[i] ? 0u : 1u;
    if (mode == POLAR_RM_PUNCTURE) {
        for (int n = 0; n < N_real - E; n++) {
            int addr = POLAR_PC[(32 * n) / N_real] * sub + (n % sub);
            if (addr >= 0 && addr < N_real) roles_full[addr] = 2u;
        }
    } else if (mode == POLAR_RM_SHORTEN) {
        for (int n = E; n < N_real; n++) {
            int addr = POLAR_PC[(32 * n) / N_real] * sub + (n % sub);
            if (addr >= 0 && addr < N_real) roles_full[addr] = 2u;
        }
    }
    if (llr_n && rebuild_bits) {
        int start = 0, end = N_real;
        if (mode == POLAR_RM_PUNCTURE) { start = (N_real > E) ? (N_real - E) : 0; end = N_real; }
        else if (mode == POLAR_RM_SHORTEN) { start = 0; end = (E < N_real) ? E : N_real; }
        for (int n = start; n < end; n++) {
            int addr = (N_real >= 32) ? (POLAR_PC[(32 * n) / N_real] * sub + (n % sub)) : n;
            if (addr < 0 || addr >= N_real) continue;
            float l = llr_n[addr];
            uint8_t b = rebuild_bits[addr] & 1u;
            if (l == 0.0f || (l < 0.0f && b == 0) || (l > 0.0f && b == 1))
                roles_full[addr] = 3u;
        }
    }
    int n_copy = (N_real < 256) ? N_real : 256;
    memset(roles_out, 0, 256);
    memcpy(roles_out, roles_full, (size_t)n_copy);
}

/* ==================== 真实 Polar CA-SCL (List <= 8 + CRC24C 路径择优) ==================== */
static void polar_scl_leaf_llr(const float *llr_n, const uint8_t *u_prev, int N, int target_bit, float *out_llr) {
    /* 迭代计算第 target_bit 个信息比特的条件 LLR (利用已知 u_prev[0..target_bit-1]) */
    float cur[512];
    memcpy(cur, llr_n, (size_t)N * sizeof(float));
    int len = N, idx = target_bit;
    uint8_t u_sub[512];
    memcpy(u_sub, u_prev, (size_t)N);
    int base = 0;
    while (len > 1) {
        int half = len >> 1;
        if (idx < half) {
            for (int i = 0; i < half; i++) cur[i] = polar_f_minsum(cur[i], cur[i + half]);
        } else {
            uint8_t beta_l[256];
            polar_butterfly_encode(&u_sub[base], half, beta_l);
            for (int i = 0; i < half; i++)
                cur[i] = (beta_l[i] ? -cur[i] : cur[i]) + cur[i + half];
            base += half;
            idx -= half;
        }
        len = half;
    }
    *out_llr = cur[0];
}

void pdcch_polar_cascl_decode(const float *llr_n, int N, int E, int K, PolarRmMode mode,
                              int list_size, uint16_t rnti,
                              uint8_t *k_hat_out, uint8_t *rebuild_code_n) {
    if (N > 512) N = 512;
    if (list_size < 1) list_size = 1;
    if (list_size > 8) list_size = 8;
    if (list_size == 1) {
        pdcch_polar_sc_decode(llr_n, N, E, K, mode, k_hat_out, rebuild_code_n);
        return;
    }
    uint8_t frozen[512];
    polar_build_frozen_mask(N, E, K, mode, frozen);

    /* 维护最多 L=8 条幸存路径 (u_path[l][512], pm[l]) */
    uint8_t u_path[8][512];
    float   pm[8];
    memset(u_path, 0, sizeof(u_path));
    pm[0] = 0.0f;
    int n_act = 1;

    uint8_t cand_u[16][512];
    float   cand_pm[16];

    for (int i = 0; i < N; i++) {
        if (frozen[i]) {
            for (int l = 0; l < n_act; l++) {
                float lv = 0.0f;
                polar_scl_leaf_llr(llr_n, u_path[l], N, i, &lv);
                u_path[l][i] = 0u;
                if (lv < 0.0f) pm[l] += fabsf(lv);
            }
        } else {
            int nc = 0;
            for (int l = 0; l < n_act; l++) {
                float lv = 0.0f;
                polar_scl_leaf_llr(llr_n, u_path[l], N, i, &lv);
                /* 分支 0 */
                memcpy(cand_u[nc], u_path[l], (size_t)N);
                cand_u[nc][i] = 0u;
                cand_pm[nc] = pm[l] + (lv < 0.0f ? fabsf(lv) : 0.0f);
                nc++;
                /* 分支 1 */
                memcpy(cand_u[nc], u_path[l], (size_t)N);
                cand_u[nc][i] = 1u;
                cand_pm[nc] = pm[l] + (lv >= 0.0f ? fabsf(lv) : 0.0f);
                nc++;
            }
            /* 按 Path Metric 升序保留最优 list_size 条路径 */
            int keep = nc < list_size ? nc : list_size;
            for (int k = 0; k < keep; k++) {
                int best = k;
                for (int j = k + 1; j < nc; j++) if (cand_pm[j] < cand_pm[best]) best = j;
                if (best != k) {
                    float tp = cand_pm[k]; cand_pm[k] = cand_pm[best]; cand_pm[best] = tp;
                    uint8_t tu[512];
                    memcpy(tu, cand_u[k], (size_t)N);
                    memcpy(cand_u[k], cand_u[best], (size_t)N);
                    memcpy(cand_u[best], tu, (size_t)N);
                }
                memcpy(u_path[k], cand_u[k], (size_t)N);
                pm[k] = cand_pm[k];
            }
            n_act = keep;
        }
    }

    /* CRC24C 辅助择优: 从最优 PM 到最差 PM 依次校验 CRC24C，首个通过者即胜出! */
    int pick = 0;
    if (K > 24) {
        int a_len = K - 24;
        for (int l = 0; l < n_act; l++) {
            uint8_t kb[128]; int pos = 0;
            for (int i = 0; i < N && pos < K; i++) if (!frozen[i]) kb[pos++] = u_path[l][i];
            uint32_t calc = pdcch_crc24c(kb, a_len, rnti);
            uint32_t rxb = 0u;
            for (int b = 0; b < 24; b++) rxb = (rxb << 1) | (kb[a_len + b] & 1u);
            if (calc == rxb) { pick = l; break; }
        }
    }
    int pos = 0;
    for (int i = 0; i < N && pos < K; i++) {
        if (!frozen[i]) {
            if (k_hat_out) k_hat_out[pos] = u_path[pick][i];
            pos++;
        }
    }
    if (rebuild_code_n) polar_butterfly_encode(u_path[pick], N, rebuild_code_n);
}
