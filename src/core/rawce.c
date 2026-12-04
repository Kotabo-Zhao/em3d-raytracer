/* rawce.c — 融合基带 ALL RAWCE 实现 */
#include "em3d/trace.h"
#include "em3d/rawce.h"
#include <math.h>
#include <string.h>

static inline uint8_t gold_step(GoldSeq *g) {
    uint32_t out1 = g->x1 & 1u;
    uint32_t out2 = g->x2 & 1u;
    uint32_t nb1 = ((g->x1 >> 3) ^ g->x1) & 1u;
    uint32_t nb2 = ((g->x2 >> 3) ^ (g->x2 >> 2) ^ (g->x2 >> 1) ^ g->x2) & 1u;
    g->x1 = (g->x1 >> 1) | (nb1 << 30);
    g->x2 = (g->x2 >> 1) | (nb2 << 30);
    return (uint8_t)(out1 ^ out2);
}

void gold_init(GoldSeq *g, uint32_t c_init, int nc_skip) {
    g->x1 = 1u; /* x1(0)=1, x1(1..30)=0 */
    g->x2 = c_init & 0x7FFFFFFFu; /* 合法支持 c_init = 0 */
    int skip = nc_skip >= 0 ? nc_skip : 1600;
    for (int i = 0; i < skip; i++) (void)gold_step(g);
}

uint8_t gold_next_bit(GoldSeq *g) {
    return gold_step(g);
}

void gold_generate(uint32_t c_init, int nc_skip, int len, uint8_t *out_bits) {
    if (!out_bits || len <= 0) return;
    GoldSeq g;
    EM3D_WATCH("x1", &g.x1, EM3D_TV_U32, 1);
    EM3D_WATCH("x2", &g.x2, EM3D_TV_U32, 1);
    g.x1 = 1u;
    g.x2 = c_init & 0x7FFFFFFFu;
    EM3D_SCALAR("c_init", c_init);
    EM3D_STEP("gold.load", 0, 0); /* @step gold.load */
    int skip = nc_skip >= 0 ? nc_skip : 1600;
    for (int i = 0; i < skip; i++) (void)gold_step(&g);
    EM3D_STEP("gold.skip", skip, 0); /* @step gold.skip */
    memset(out_bits, 0, (size_t)len);
    EM3D_WATCH("c", out_bits, EM3D_TV_U8, len);
    for (int i = 0; i < len; i++) {
        out_bits[i] = gold_step(&g);
        EM3D_STEP("gold.out", 0, i); /* @step gold.out */
    }
    EM3D_WATCH("c", NULL, EM3D_TV_U8, len);
    EM3D_WATCH("x1", NULL, EM3D_TV_U32, 1);
    EM3D_WATCH("x2", NULL, EM3D_TV_U32, 1);
}

uint32_t rawce_cinit_nr_pdcch(int slot, int sym, int n_id) {
    uint64_t t = (uint64_t)(14 * slot + sym + 1);
    uint64_t v = ((t * (uint64_t)(2 * n_id + 1)) << 17) + (uint64_t)(2 * n_id);
    return (uint32_t)(v & 0x7FFFFFFFULL);
}

uint32_t rawce_cinit_nr_pdsch(int slot, int sym, int n_id, int n_scid, int lambda_bar) {
    uint64_t t = (uint64_t)(14 * slot + sym + 1);
    uint64_t v = ((t * (uint64_t)(2 * n_id + 1)) << 17)
               + (uint64_t)(2 * n_id)
               + (uint64_t)(n_scid & 1)
               + ((uint64_t)(lambda_bar / 2) << 17);
    return (uint32_t)(v & 0x7FFFFFFFULL);
}

uint32_t rawce_cinit_nr_csirs(int slot, int sym, int n_id) {
    uint64_t t = (uint64_t)(14 * slot + sym + 1);
    uint64_t v = ((t * (uint64_t)(2 * n_id + 1)) << 10) + (uint64_t)n_id;
    return (uint32_t)(v & 0x7FFFFFFFULL);
}

uint32_t rawce_cinit_lte_crs(int ns, int sym, int cell_id, int n_cp) {
    uint64_t v = ((uint64_t)(7 * (ns + 1) + sym + 1) * (uint64_t)(2 * cell_id + 1) << 10)
               + (uint64_t)(2 * cell_id) + (uint64_t)(n_cp & 1);
    return (uint32_t)(v & 0x7FFFFFFFULL);
}

void rawce_descramble_float(const float *yI, const float *yQ, const uint8_t *gold_bits,
                            int n_re, float *hI, float *hQ) {
    const float inv_s2 = 0.7071067811865475f;
    for (int i = 0; i < n_re; i++) {
        float si = gold_bits[2 * i] ? -1.0f : 1.0f;
        float sq = gold_bits[2 * i + 1] ? -1.0f : 1.0f;
        /* y * r* = (yI + j yQ) * (si - j sq) / sqrt(2) */
        hI[i] = (yI[i] * si + yQ[i] * sq) * inv_s2;
        hQ[i] = (yQ[i] * si - yI[i] * sq) * inv_s2;
    }
}

static inline int16_t sat_s12(int32_t x) {
    if (x > 2047) return 2047;
    if (x < -2048) return -2048;
    return (int16_t)x;
}

void rawce_descramble_fixed(const int16_t *yI, const int16_t *yQ, const uint8_t *gold_bits,
                            int n_re, int16_t *hI, int16_t *hQ) {
    /* 融合基带 RAWCE 定点: S(12,0) -> S(13,0) -> *181 [S(21,0)] -> RND(>>8) -> Sat S(12,0) */
    for (int i = 0; i < n_re; i++) {
        int32_t si = gold_bits[2 * i] ? -1 : 1;
        int32_t sq = gold_bits[2 * i + 1] ? -1 : 1;
        int32_t tmp_r = (int32_t)yI[i] * si + (int32_t)yQ[i] * sq; /* S(13,0) */
        int32_t tmp_i = (int32_t)yQ[i] * si - (int32_t)yI[i] * sq; /* S(13,0) */
        int32_t prod_r = tmp_r * 181; /* S(21,0) */
        int32_t prod_i = tmp_i * 181; /* S(21,0) */
        int32_t rnd_r = (prod_r >= 0) ? ((prod_r + 128) >> 8) : -(((-prod_r) + 128) >> 8);
        int32_t rnd_i = (prod_i >= 0) ? ((prod_i + 128) >> 8) : -(((-prod_i) + 128) >> 8);
        hI[i] = sat_s12(rnd_r);
        hQ[i] = sat_s12(rnd_i);
    }
}

void rawce_deocc_cdm2(C2 d0, C2 d1, C2 out[2]) {
    out[0] = c2scale(c2add(d0, d1), 0.5);
    out[1] = c2scale(c2sub(d0, d1), 0.5);
}

void rawce_deocc_cdm4(const C2 d[4], C2 out[4]) {
    C2 s01 = c2add(d[0], d[1]), d01 = c2sub(d[0], d[1]);
    C2 s23 = c2add(d[2], d[3]), d23 = c2sub(d[2], d[3]);
    out[0] = c2scale(c2add(s01, s23), 0.25);
    out[1] = c2scale(c2add(d01, d23), 0.25);
    out[2] = c2scale(c2sub(s01, s23), 0.25);
    out[3] = c2scale(c2sub(d01, d23), 0.25);
}

void rawce_deocc_cdm8(const C2 d[8], C2 out[8]) {
    C2 lo[4], hi[4];
    rawce_deocc_cdm4(&d[0], lo);
    rawce_deocc_cdm4(&d[4], hi);
    for (int i = 0; i < 4; i++) {
        out[i]     = c2scale(c2add(lo[i], hi[i]), 0.5);
        out[i + 4] = c2scale(c2sub(lo[i], hi[i]), 0.5);
    }
}

C2 rawce_phase_lut(int idx2048) {
    /* 256 点八分圆对称查表, 量化为 S(12,11) 精度 */
    int k = ((idx2048 % 2048) + 2048) % 2048;
    int quad = k / 512;
    int off  = k % 512;
    int oct  = (off <= 256) ? off : (512 - off);
    double th = (2.0 * PI3 * (double)oct) / 2048.0;
    double c_oct = round(cos(th) * 2048.0) / 2048.0;
    double s_oct = round(sin(th) * 2048.0) / 2048.0;
    double c0 = (off <= 256) ? c_oct : s_oct;
    double s0 = (off <= 256) ? s_oct : c_oct;
    switch (quad) {
        case 0:  return c2( c0,  s0);
        case 1:  return c2(-s0,  c0);
        case 2:  return c2(-c0, -s0);
        default: return c2( s0, -c0);
    }
}

void rawce_phase_rotate(float *hI, float *hQ, int n_re, const int *sc_idx,
                        int rotate_n, int derotate) {
    if (!hI || !hQ || n_re <= 0 || rotate_n == 0) return;
    for (int i = 0; i < n_re; i++) {
        int sc = sc_idx ? sc_idx[i] : i;
        int idx = (sc * rotate_n) % 2048;
        if (derotate) idx = -idx;
        C2 w = rawce_phase_lut(idx);
        double re = (double)hI[i] * w.re - (double)hQ[i] * w.im;
        double im = (double)hI[i] * w.im + (double)hQ[i] * w.re;
        hI[i] = (float)re;
        hQ[i] = (float)im;
    }
}

static void pdcch_dc_fix_rb(float *hI, float *hQ, int rb, int pat) {
    /* 每 RB 3 个 PDCCH DMRS: [3*rb+0]=rs1, [3*rb+1]=rs5, [3*rb+2]=rs9 */
    int b = 3 * rb;
    switch (pat) {
        case 1: hI[b+0] = hI[b+1]; hQ[b+0] = hQ[b+1]; break; /* rs1 <- rs5 */
        case 2: hI[b+1] = hI[b+0]; hQ[b+1] = hQ[b+0]; break; /* rs5 <- rs1 */
        case 3: hI[b+2] = hI[b+1]; hQ[b+2] = hQ[b+1]; break; /* rs9 <- rs5 */
        case 4: /* rs1 & rs5 <- rs9 */
            hI[b+0] = hI[b+1] = hI[b+2]; hQ[b+0] = hQ[b+1] = hQ[b+2]; break;
        case 5: /* rs5 & rs9 <- rs1 */
            hI[b+1] = hI[b+2] = hI[b+0]; hQ[b+1] = hQ[b+2] = hQ[b+0]; break;
        case 6: /* rs1 & rs9 <- rs5 */
            hI[b+0] = hI[b+2] = hI[b+1]; hQ[b+0] = hQ[b+2] = hQ[b+1]; break;
        default: break;
    }
}

void rawce_pdcch_dc_remove(float *hI, float *hQ, int n_rb,
                           int dc0_rb, int dc0_pattern,
                           int dc1_rb, int dc1_pattern) {
    if (!hI || !hQ || n_rb <= 0) return;
    if (dc0_pattern >= 1 && dc0_pattern <= 6 && dc0_rb >= 0 && dc0_rb < n_rb)
        pdcch_dc_fix_rb(hI, hQ, dc0_rb, dc0_pattern);
    if (dc1_pattern >= 1 && dc1_pattern <= 3 && dc1_rb >= 0 && dc1_rb < n_rb)
        pdcch_dc_fix_rb(hI, hQ, dc1_rb, dc1_pattern);
}

void rawce_pdsch_dc_mmse(float *hI, float *hQ, int n_pilots, int dc_pilot_idx,
                         int two_prb_mode, double snr_lin) {
    /* 1-PRB (3-tap) 或 2-PRB (6-tap) 相邻完好导频 Wiener/MMSE 内插修复 DC 导频 */
    if (!hI || !hQ || n_pilots < 2 || dc_pilot_idx < 0 || dc_pilot_idx >= n_pilots) return;
    int half = two_prb_mode ? 3 : 1;
    double wsum = 0.0, re = 0.0, im = 0.0;
    double bw_scale = 0.35; /* 频域相关尺度 */
    double reg = (snr_lin > 1e-6) ? (1.0 / snr_lin) : 0.1;
    for (int d = -half; d <= half; d++) {
        if (d == 0) continue;
        int j = dc_pilot_idx + d;
        if (j < 0 || j >= n_pilots) continue;
        double r = exp(-bw_scale * fabs((double)d));
        double w = r / (1.0 + reg);
        re += w * (double)hI[j];
        im += w * (double)hQ[j];
        wsum += w;
    }
    if (wsum > 1e-12) {
        hI[dc_pilot_idx] = (float)(re / wsum);
        hQ[dc_pilot_idx] = (float)(im / wsum);
    }
}
