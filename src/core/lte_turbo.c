/* lte_turbo.c — 3GPP TS 36.212 4G LTE 8状态双RSC Turbo 编解码 (QPP/Max-Log-MAP BCJR) 与 64状态 TBCC WAVA */
#include "nr_phy_internal.h"
#include "em3d/trace.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

uint16_t lte_crc16_rnti(const uint8_t *bits, int len, uint16_t rnti) {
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

void lte_tbcc_encode(const uint8_t *in_bits, int K, uint8_t *out3K) {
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

void lte_tbcc_viterbi_decode(const float *llr3K, int K, uint8_t *out_bits) {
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
void lte_turbo_pick_qpp(int K_req, int *K_out, int *f1_out, int *f2_out) {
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

void lte_turbo_encode_cb(const uint8_t *u_in, int K_eff, int K_qpp, int f1, int f2, uint8_t *cb_out) {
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
void lte_turbo_rm(const uint8_t *cb_buf, int K_eff, int K_qpp, int N_w, int rv, int E, uint8_t *out_e) {
    int k0 = ((rv & 3) * (N_w / 4)) % N_w;
    int pos = k0, sent = 0;
    while (sent < E) {
        if (!(pos >= K_eff && pos < K_qpp)) out_e[sent++] = cb_buf[pos];
        if (++pos >= N_w) pos = 0;
    }
}

void lte_turbo_dematch_accum(const float *llr_in, int E, int K_eff, int K_qpp, int N_w, int rv, float *cb_llr) {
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

int lte_turbo_decode_cb(const float *cb_llr, int K_eff, int K_qpp, int f1, int f2, int max_iter, uint8_t *u_hat) {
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
        {
            double ia = 0, ie = 0; int nmi = K_eff > 0 ? K_eff : K_qpp;
            for (int i = 0; i < nmi; i++) {
                ia += log2(1.0 + exp(-fabs((double)la1[i])));
                ie += log2(1.0 + exp(-fabs((double)ext[i])));
            }
            EM3D_SCALAR("I_a", 1.0 - ia / nmi); EM3D_SCALAR("I_e", 1.0 - ie / nmi);
            EM3D_WATCH("ext", ext, EM3D_TV_F32, K_qpp);
            EM3D_STEP("turbo.bcjr1", it, 0); /* @step turbo.bcjr1 */
            EM3D_WATCH("ext", NULL, EM3D_TV_F32, K_qpp);
        }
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
        {
            double ie = 0; int nmi = K_eff > 0 ? K_eff : K_qpp;
            for (int i = 0; i < nmi; i++) ie += log2(1.0 + exp(-fabs((double)ext[i])));
            EM3D_SCALAR("I_e", 1.0 - ie / nmi); EM3D_SCALAR("diffs", diffs);
            EM3D_WATCH("app", app, EM3D_TV_F32, K_qpp);
            EM3D_STEP("turbo.iter", it, diffs); /* @step turbo.iter */
            EM3D_WATCH("app", NULL, EM3D_TV_F32, K_qpp);
        }
        if (it >= 1 && diffs == 0) break;
    }
    free(ls0); free(ls1); free(lp1); free(lp2); free(la1); free(la2);
    free(app); free(ext); free(pi_map); free(prev);
    return it_used;
}

/* ======================== 精确 1..4 阶 Hermitian Jacobi SVD (用于 2x2 / 4x2 / 4x4 真实奇异值与 RI 判决) ======================== */
