/* pdcch_rx.c — 融合基带 NR PDCCH 盲检控制与 BRP 模块实现 */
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
    int start = 0, end = N;
    if (mode == POLAR_RM_PUNCTURE) { start = N - E; end = N; }
    else if (mode == POLAR_RM_SHORTEN) { start = 0; end = E; }
    if (cdl_out) *cdl_out = end - start;
    int ibc = 0;
    for (int i = start; i < end; i++) {
        float l = llr_n[i];
        uint8_t b = rebuild_bits[i] & 1u;
        if (l == 0.0f || (l < 0.0f && b == 0) || (l > 0.0f && b == 1))
            ibc++;
    }
    return ibc;
}
