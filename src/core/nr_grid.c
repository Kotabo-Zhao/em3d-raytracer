/* nr_grid.c — NR 资源网格与发端物理层构件, 见 include/em3d/nr_grid.h (条款号写在每个函数前) */
#include "em3d/trace.h"
#include "em3d/nr_grid.h"
#include "em3d/nr_phy.h"
#include "em3d/rawce.h"
#include "em3d/math3.h"   /* gold_generate (TS 38.211 §5.2.1 长度 31 Gold 序列) */

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ---------------- §4.2 numerology ---------------- */
int nr_numerology(int mu, int ext_cp, NrNumerology *out) {
    if (!out || mu < 0 || mu > 4 || (ext_cp && mu != 2)) return -1;
    out->mu = mu;
    out->ext_cp = ext_cp ? 1 : 0;
    out->scs_hz = 15e3 * (double)(1 << mu);
    out->symb_per_slot = ext_cp ? 12 : 14;
    out->slots_per_subframe = 1 << mu;
    out->slot_s = 1e-3 / (double)(1 << mu);
    return 0;
}

static int is_pow2(int n) { return n > 0 && (n & (n - 1)) == 0; }

/* §5.3.1: N_u = 2048κ·2^-μ; 常规 CP 144κ·2^-μ (+16κ, 注意不乘 2^-μ; 若子帧内符号号 l = 0 或 7·2^μ); 扩展 CP 512κ·2^-μ。
   以 fs = n_fft·Δf 采样时 1 个 N_u = n_fft 个样点, 所以 CP 样点 = (Tc 数 / N_u) * n_fft */
int nr_cp_len(const NrNumerology *nm, int n_fft, int slot_in_subframe, int l) {
    if (!nm || !is_pow2(n_fft) || n_fft < 128 || l < 0 || l >= nm->symb_per_slot) return -1;
    if (nm->ext_cp) return 512 * n_fft / 2048;
    int l_sf = slot_in_subframe * nm->symb_per_slot + l;
    int cp = 144 * n_fft / 2048;
    /* 额外的 16κ 不随 μ 缩放: 以 N_u = 2048κ·2^-μ 为 n_fft 样点换算后是 16·2^μ·n_fft/2048 */
    if (l_sf == 0 || l_sf == 7 * (1 << nm->mu)) cp += 16 * (1 << nm->mu) * n_fft / 2048;
    return cp;
}

int nr_slot_samples(const NrNumerology *nm, int n_fft, int slot_in_subframe) {
    int n = 0;
    for (int l = 0; l < nm->symb_per_slot; l++) {
        int cp = nr_cp_len(nm, n_fft, slot_in_subframe, l);
        if (cp < 0) return -1;
        n += cp + n_fft;
    }
    return n;
}

/* 迭代 radix-2 DIT, 旋转因子用 cos/sin 现算 (教学规模, 不追求极致性能) */
int nr_fft_pow2(double *re, double *im, int n, int inverse) {
    if (!is_pow2(n)) return -1;
    EM3D_WATCH("re", re, EM3D_TV_F64, n);
    EM3D_WATCH("im", im, EM3D_TV_F64, n);
    EM3D_STEP("fft.input", 0, 0); /* @step fft.input */
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { double t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t;
            EM3D_SCALAR("j", j); EM3D_STEP("fft.bitrev", 0, i); /* @step fft.bitrev */ }
    }
    const double sgn = inverse ? 1.0 : -1.0;
    int stage = 0;
    for (int len = 2; len <= n; len <<= 1, stage++) {
        double ang = sgn * 2.0 * 3.14159265358979323846 / (double)len;
        EM3D_SCALAR("len", len); EM3D_STEP("fft.stage", stage + 1, 0); /* @step fft.stage */
        for (int k = 0; k < len / 2; k++) {
            double wr = cos(ang * k), wi = sin(ang * k);
            for (int i = k; i < n; i += len) {
                int j = i + len / 2;
                double xr = re[j] * wr - im[j] * wi, xi = re[j] * wi + im[j] * wr;
                re[j] = re[i] - xr; im[j] = im[i] - xi;
                re[i] += xr;        im[i] += xi;
                EM3D_SCALAR("k", k); EM3D_SCALAR("j", j); EM3D_SCALAR("wr", wr); EM3D_SCALAR("wi", wi);
                EM3D_STEP("fft.butterfly", stage + 1, i); /* @step fft.butterfly */
            }
        }
    }
    EM3D_WATCH("re", NULL, EM3D_TV_F64, n);
    EM3D_WATCH("im", NULL, EM3D_TV_F64, n);
    return 0;
}

static int sc_to_bin(int k, int n_sc, int n_fft) {
    return ((k - n_sc / 2) % n_fft + n_fft) % n_fft;
}

int nr_ofdm_modulate(const NrNumerology *nm, int n_fft, int slot_in_subframe,
                     int n_sc, const float *grid, float *out) {
    if (!nm || !grid || !out || !is_pow2(n_fft) || n_fft < 128 || n_sc <= 0 || n_sc > n_fft) return -1;
    double *re = (double *)malloc(sizeof(double) * (size_t)n_fft * 2);
    if (!re) return -1;
    double *im = re + n_fft;
    const double sc = 1.0 / sqrt((double)n_fft);
    size_t o = 0;
    for (int l = 0; l < nm->symb_per_slot; l++) {
        memset(re, 0, sizeof(double) * (size_t)n_fft * 2);
        for (int k = 0; k < n_sc; k++) {
            int b = sc_to_bin(k, n_sc, n_fft);
            re[b] = grid[2 * ((size_t)l * n_sc + k)];
            im[b] = grid[2 * ((size_t)l * n_sc + k) + 1];
        }
        nr_fft_pow2(re, im, n_fft, 1);
        int cp = nr_cp_len(nm, n_fft, slot_in_subframe, l);
        for (int i = 0; i < cp + n_fft; i++) {
            int t = (i - cp + n_fft) % n_fft;     /* 前 cp 个样点 = 符号尾部 */
            out[2 * o] = (float)(re[t] * sc);
            out[2 * o + 1] = (float)(im[t] * sc);
            o++;
        }
    }
    free(re);
    return 0;
}

int nr_ofdm_demodulate(const NrNumerology *nm, int n_fft, int slot_in_subframe,
                       int n_sc, const float *in, float *grid) {
    if (!nm || !grid || !in || !is_pow2(n_fft) || n_fft < 128 || n_sc <= 0 || n_sc > n_fft) return -1;
    double *re = (double *)malloc(sizeof(double) * (size_t)n_fft * 2);
    if (!re) return -1;
    double *im = re + n_fft;
    const double sc = 1.0 / sqrt((double)n_fft);
    size_t o = 0;
    for (int l = 0; l < nm->symb_per_slot; l++) {
        int cp = nr_cp_len(nm, n_fft, slot_in_subframe, l);
        o += (size_t)cp;
        for (int i = 0; i < n_fft; i++) { re[i] = in[2 * (o + i)]; im[i] = in[2 * (o + i) + 1]; }
        o += (size_t)n_fft;
        nr_fft_pow2(re, im, n_fft, 0);
        for (int k = 0; k < n_sc; k++) {
            int b = sc_to_bin(k, n_sc, n_fft);
            grid[2 * ((size_t)l * n_sc + k)] = (float)(re[b] * sc);
            grid[2 * ((size_t)l * n_sc + k) + 1] = (float)(im[b] * sc);
        }
    }
    free(re);
    return 0;
}

/* 38.101-1 Table 5.3.2-1 (FR1) */
int nr_fr1_n_rb(int bw_mhz, int scs_khz) {
    static const int bw[] = { 5, 10, 15, 20, 25, 30, 40, 50, 60, 70, 80, 90, 100 };
    static const int t15[] = { 25, 52, 79, 106, 133, 160, 216, 270, 0, 0, 0, 0, 0 };
    static const int t30[] = { 11, 24, 38, 51, 65, 78, 106, 133, 162, 189, 217, 245, 273 };
    static const int t60[] = { 0, 11, 18, 24, 31, 38, 51, 65, 79, 93, 107, 121, 135 };
    const int *t = scs_khz == 15 ? t15 : scs_khz == 30 ? t30 : scs_khz == 60 ? t60 : NULL;
    if (!t) return 0;
    for (int i = 0; i < 13; i++) if (bw[i] == bw_mhz) return t[i];
    return 0;
}

/* ---------------- §7.4.1.1 PDSCH DM-RS ---------------- */
uint32_t nr_dmrs_cinit(int symb_per_slot, int slot, int l, int n_id, int n_scid) {
    uint64_t a = (uint64_t)symb_per_slot * (uint64_t)slot + (uint64_t)l + 1u;
    uint64_t v = (1ULL << 17) * a * (2ULL * (uint64_t)n_id + 1ULL) + 2ULL * (uint64_t)n_id + (uint64_t)n_scid;
    return (uint32_t)(v % (1ULL << 31));
}

void nr_dmrs_seq(uint32_t c_init, int len, float *r) {
    uint8_t *c = (uint8_t *)malloc((size_t)len * 2);
    if (!c) return;
    gold_generate(c_init, 1600, len * 2, c);
    const float s = (float)(1.0 / sqrt(2.0));
    for (int m = 0; m < len; m++) {
        r[2 * m]     = s * (1.0f - 2.0f * c[2 * m]);
        r[2 * m + 1] = s * (1.0f - 2.0f * c[2 * m + 1]);
    }
    free(c);
}

int nr_dmrs_symbols_type_a(int ld, int l0, int add_pos, int *pos) {
    if (ld < 3 || ld > 14 || (l0 != 2 && l0 != 3) || add_pos < 0 || add_pos > 3 || !pos) return -1;
    /* Table 7.4.1.1.2-3, PDSCH mapping type A, single-symbol DM-RS; 行 = ld, 列 = dmrs-AdditionalPosition */
    static const signed char tab[15][4][4] = {
        [3]  = { {0,-1}, {0,-1}, {0,-1}, {0,-1} },
        [4]  = { {0,-1}, {0,-1}, {0,-1}, {0,-1} },
        [5]  = { {0,-1}, {0,-1}, {0,-1}, {0,-1} },
        [6]  = { {0,-1}, {0,-1}, {0,-1}, {0,-1} },
        [7]  = { {0,-1}, {0,-1}, {0,-1}, {0,-1} },
        [8]  = { {0,-1}, {0,7,-1}, {0,7,-1}, {0,7,-1} },
        [9]  = { {0,-1}, {0,7,-1}, {0,7,-1}, {0,7,-1} },
        [10] = { {0,-1}, {0,9,-1}, {0,6,9,-1}, {0,6,9,-1} },
        [11] = { {0,-1}, {0,9,-1}, {0,6,9,-1}, {0,6,9,-1} },
        [12] = { {0,-1}, {0,9,-1}, {0,6,9,-1}, {0,5,8,11} },
        [13] = { {0,-1}, {0,11,-1}, {0,7,11,-1}, {0,5,8,11} },
        [14] = { {0,-1}, {0,11,-1}, {0,7,11,-1}, {0,5,8,11} },
    };
    int n = 0;
    for (int i = 0; i < 4 && tab[ld][add_pos][i] >= 0; i++) {
        int v = tab[ld][add_pos][i];
        if (i > 0 && v == 0) break;          /* 未填充的槽位 (静态零初始化) */
        pos[n++] = (i == 0) ? l0 : v;        /* 表中第一项 "l0" 用实际 dmrs-TypeA-Position */
    }
    return n;
}

int nr_dmrs_re_in_prb(int type, int cdm_group, int *k) {
    int n = 0;
    if (type == 1) {
        if (cdm_group < 0 || cdm_group > 1) return -1;
        for (int i = 0; i < 3; i++) for (int kp = 0; kp < 2; kp++) k[n++] = 4 * i + 2 * kp + cdm_group;
    } else if (type == 2) {
        if (cdm_group < 0 || cdm_group > 2) return -1;
        for (int i = 0; i < 2; i++) for (int kp = 0; kp < 2; kp++) k[n++] = 6 * i + kp + 2 * cdm_group;
    } else return -1;
    return n;
}

int nr_dmrs_port_params(int type, int port, int *cdm_group, int wf[2], int wt[2]) {
    int p = port - 1000;
    if (type == 1 && (p < 0 || p > 7)) return -1;
    if (type == 2 && (p < 0 || p > 11)) return -1;
    if (type != 1 && type != 2) return -1;
    int per = (type == 1) ? 4 : 6;           /* 一个 w_t 组内的端口数 */
    int q = p % per;
    if (cdm_group) *cdm_group = q / 2;
    wf[0] = 1; wf[1] = (q % 2) ? -1 : 1;
    wt[0] = 1; wt[1] = (p >= per) ? -1 : 1;
    return 0;
}

/* ---------------- §7.4.1.2.2 PT-RS ---------------- */
int nr_ptrs_symbols(int l_start, int l_dur, int l_ptrs, const int *dmrs_pos, int n_dmrs, int *out) {
    if (l_ptrs != 1 && l_ptrs != 2 && l_ptrs != 4) return -1;
    int is_dmrs[14] = {0};
    for (int i = 0; i < n_dmrs; i++) {
        int r = dmrs_pos[i] - l_start;
        if (r >= 0 && r < 14) is_dmrs[r] = 1;
    }
    int n = 0, i = 0, l_ref = 0;
    while (l_ref + i * l_ptrs < l_dur) {
        int lo = l_ref + (i - 1) * l_ptrs + 1;
        if (lo < l_ref) lo = l_ref;
        int hi = l_ref + i * l_ptrs, hit = -1;
        for (int l = lo; l <= hi && l < 14; l++) if (is_dmrs[l]) hit = l;
        if (hit >= 0) { i = 1; l_ref = hit; continue; }
        out[n++] = l_start + l_ref + i * l_ptrs;
        i++;
    }
    return n;
}

int nr_ptrs_rbs(int n_rb, int k_ptrs, int n_rnti, int *rb_out) {
    if (n_rb <= 0 || (k_ptrs != 2 && k_ptrs != 4)) return -1;
    int k_ref = (n_rb % k_ptrs == 0) ? n_rnti % k_ptrs : n_rnti % (n_rb % k_ptrs);
    int n = 0;
    for (int rb = k_ref; rb < n_rb; rb += k_ptrs) rb_out[n++] = rb;
    return n;
}

/* ---------------- §7.4.1.5 CSI-RS ---------------- */
uint32_t nr_csirs_cinit(int symb_per_slot, int slot, int l, int n_id) {
    uint64_t a = (uint64_t)(symb_per_slot * slot + l + 1) * (uint64_t)(2 * n_id + 1);
    return (uint32_t)(((a << 10) + (uint64_t)n_id) % 2147483648ULL);
}

int nr_csirs_map(int row, int density_x2, int rb_odd, int k0, int l0, int n_rb, int slot, int n_id,
                 int *k, int *port, float *val) {
    if (n_rb <= 0 || l0 < 0 || l0 > 13) return -1;
    int nk, x;  /* 每 RB 的 k̄ 个数, 端口数 X */
    if (row == 1) { if (density_x2 != 6 || k0 < 0 || k0 > 3) return -1; nk = 3; x = 1; }
    else if (row == 2) { if ((density_x2 != 2 && density_x2 != 1) || k0 < 0 || k0 > 11) return -1; nk = 1; x = 1; }
    else if (row == 3) { if ((density_x2 != 2 && density_x2 != 1) || k0 < 0 || k0 > 10 || (k0 & 1)) return -1; nk = 1; x = 2; }
    else return -1;
    const double rho = density_x2 / 2.0, alpha = (x == 1) ? rho : 2.0 * rho;
    int len = (int)ceil(alpha * n_rb) + 4;
    float *r = (float *)malloc(sizeof(float) * 2 * (size_t)len);
    if (!r) return -1;
    nr_dmrs_seq(nr_csirs_cinit(14, slot, l0, n_id), len, r);   /* 同一 QPSK Gold 映射 (§7.4.1.5.2) */
    int n = 0;
    for (int rb = 0; rb < n_rb; rb++) {
        if (density_x2 == 1 && (rb & 1) != (rb_odd & 1)) continue;
        for (int i = 0; i < nk; i++) {
            int kbar = (row == 1) ? k0 + 4 * i : k0;
            for (int kp = 0; kp < (x == 2 ? 2 : 1); kp++) {
                int m = (int)floor(rb * alpha) + kp + (int)floor(kbar * rho / 12.0);
                for (int p = 0; p < x; p++) {
                    float wf = (p == 1 && kp == 1) ? -1.0f : 1.0f;   /* FD-CDM2: w_f = [1 1] / [1 -1] */
                    k[n] = 12 * rb + kbar + kp; port[n] = 3000 + p;
                    val[2 * n] = wf * r[2 * m]; val[2 * n + 1] = wf * r[2 * m + 1];
                    n++;
                }
            }
        }
    }
    free(r);
    return n;
}

/* ---------------- §7.4.2 SSB ---------------- */
void nr_pss(int n_id2, float *d) {
    uint8_t x[127 + 7];
    static const uint8_t init[7] = { 0, 1, 1, 0, 1, 1, 1 };   /* x(0..6), 即 [x(6)..x(0)] = [1 1 1 0 1 1 0] */
    memcpy(x, init, 7);
    for (int i = 0; i < 127; i++) x[i + 7] = (uint8_t)((x[i + 4] + x[i]) & 1);
    for (int n = 0; n < 127; n++) d[n] = 1.0f - 2.0f * (float)x[(n + 43 * n_id2) % 127];
}

void nr_sss(int n_id1, int n_id2, float *d) {
    uint8_t x0[127 + 7] = { 1, 0, 0, 0, 0, 0, 0 }, x1[127 + 7] = { 1, 0, 0, 0, 0, 0, 0 };
    for (int i = 0; i < 127; i++) {
        x0[i + 7] = (uint8_t)((x0[i + 4] + x0[i]) & 1);
        x1[i + 7] = (uint8_t)((x1[i + 1] + x1[i]) & 1);
    }
    int m0 = 15 * (n_id1 / 112) + 5 * n_id2, m1 = n_id1 % 112;
    for (int n = 0; n < 127; n++)
        d[n] = (1.0f - 2.0f * (float)x0[(n + m0) % 127]) * (1.0f - 2.0f * (float)x1[(n + m1) % 127]);
}

int nr_ssb_pbch_dmrs_re(int n_cell_id, int *sym, int *k) {
    int nu = n_cell_id % 4, n = 0;
    for (int s = 1; s <= 3; s++) {
        for (int kk = nu; kk < 240; kk += 4) {
            if (s == 2 && kk >= 48 && kk < 192) continue;
            sym[n] = s; k[n] = kk; n++;
        }
    }
    return n;
}

void nr_ssb_map_sync(int n_cell_id, float *g) {
    float d[127];
    nr_pss(n_cell_id % 3, d);
    for (int i = 0; i < 127; i++) g[2 * (0 * 240 + 56 + i)] = d[i];
    nr_sss(n_cell_id / 3, n_cell_id % 3, d);
    for (int i = 0; i < 127; i++) g[2 * (2 * 240 + 56 + i)] = d[i];
}

/* ---------------- §7.3.1.3 层映射 ---------------- */
void nr_layers_per_cw(int v, int *cw0, int *cw1) {
    if (v <= 4) { *cw0 = v; *cw1 = 0; }
    else { *cw0 = v / 2; *cw1 = v - v / 2; }
}

int nr_layer_map(int v, const float *d0, int m0, const float *d1, int m1, float *x) {
    if (v < 1 || v > 8) return -1;
    int v0, v1;
    nr_layers_per_cw(v, &v0, &v1);
    if (m0 % v0) return -1;
    int m = m0 / v0;
    if (v1 && (!d1 || m1 != m * v1)) return -1;
    for (int i = 0; i < m; i++) {
        for (int j = 0; j < v0; j++) {
            x[2 * ((size_t)j * m + i)]     = d0[2 * ((size_t)v0 * i + j)];
            x[2 * ((size_t)j * m + i) + 1] = d0[2 * ((size_t)v0 * i + j) + 1];
        }
        for (int j = 0; j < v1; j++) {
            x[2 * ((size_t)(v0 + j) * m + i)]     = d1[2 * ((size_t)v1 * i + j)];
            x[2 * ((size_t)(v0 + j) * m + i) + 1] = d1[2 * ((size_t)v1 * i + j) + 1];
        }
    }
    return m;
}

/* ---------------- 38.212 §5.4.2.1 LBRM ---------------- */
int nr_lbrm_n_prb(int max_bwp_prb) {
    static const int lim[] = { 33, 67, 108, 136, 163, 218 }, val[] = { 32, 66, 107, 135, 162, 217 };
    for (int i = 0; i < 6; i++) if (max_bwp_prb < lim[i]) return val[i];
    return 273;
}

int nr_lbrm_ncb(int n, int c, int n_prb_lbrm, int max_layers, int qm_max) {
    if (n <= 0 || c <= 0) return -1;
    if (max_layers > 4) max_layers = 4;
    /* TBS_LBRM: 38.214 §5.1.3.2, N_RE = 156·n_PRB, R = 948/1024 */
    int tbs = nr_tbs(n_prb_lbrm, 14, 0, 0, qm_max, 948.0 / 1024.0, max_layers);
    long long n_ref = ((long long)tbs * 3) / (2LL * c);    /* floor(TBS / (C · 2/3)) */
    return (int)(n_ref < n ? n_ref : n);
}

/* ---------------- 整时隙 PDSCH 网格 ---------------- */
void nr_slot_cfg_default(NrSlotCfg *c) {
    memset(c, 0, sizeof(*c));
    c->mu = 1; c->n_prb = 24; c->l0 = 2; c->ld = 14; c->add_pos = 1;
    c->dmrs_type = 1; c->cdm_no_data = 2; c->l_ptrs = 1; c->k_ptrs = 2; c->n_rnti = 0x4601;
    c->n_id = 1; c->seed = 1;
}

int nr_build_pdsch_slot(const NrSlotCfg *c, uint8_t *type, float *grid) {
    if (c->mu < 0 || c->mu > 4 || c->n_prb < 1 || c->n_prb > 275 || c->ld < 3 || c->ld > 14 ||
        (c->l0 != 2 && c->l0 != 3) || c->add_pos < 0 || c->add_pos > 3 ||
        (c->dmrs_type != 1 && c->dmrs_type != 2) || c->cdm_no_data < 1 || c->cdm_no_data > (c->dmrs_type == 1 ? 2 : 3))
        return -1;
    const int n_sc = 12 * c->n_prb, symb = 14;
    int pos[4];
    int n_dm = nr_dmrs_symbols_type_a(c->ld, c->l0, c->add_pos, pos);
    if (n_dm <= 0) return -1;
    memset(type, NR_RE_EMPTY, (size_t)symb * n_sc);
    if (grid) memset(grid, 0, sizeof(float) * 2 * symb * n_sc);
    int is_dm[14] = { 0 };
    for (int i = 0; i < n_dm; i++) is_dm[pos[i]] = 1;
    int ptrs_l[14], n_pl = 0, ptrs_rb[275], n_prb_pt = 0;
    if (c->ptrs_en) {
        n_pl = nr_ptrs_symbols(c->l0, c->ld - c->l0, c->l_ptrs, pos, n_dm, ptrs_l);
        n_prb_pt = nr_ptrs_rbs(c->n_prb, c->k_ptrs, c->n_rnti, ptrs_rb);
        if (n_pl < 0 || n_prb_pt < 0) return -1;
    }
    int k_dm[6], n_k = nr_dmrs_re_in_prb(c->dmrs_type, 0, k_dm);   /* 端口 1000 = CDM 组 0 */
    const int per_prb = n_k;
    float *r = (float *)malloc(sizeof(float) * 4 * (size_t)per_prb * c->n_prb);
    if (!r) return -1;
    float *r0 = r + 2 * per_prb * c->n_prb;   /* §7.4.1.2.1: PT-RS 取首个 DM-RS 符号 l0 的序列 r(2m + k') */
    nr_dmrs_seq(nr_dmrs_cinit(symb, c->slot, pos[0], c->n_id, c->n_scid), per_prb * c->n_prb, r0);
    Em3dRng g = { c->seed };
    const float a = 0.70710678f;
    for (int l = 0; l < symb; l++) {
        uint8_t *tl = type + (size_t)l * n_sc;
        float *gl = grid ? grid + (size_t)2 * l * n_sc : NULL;
        if (l < c->l0) { memset(tl, NR_RE_CTRL, n_sc); continue; }
        if (l >= c->ld) continue;
        if (is_dm[l]) {
            nr_dmrs_seq(nr_dmrs_cinit(symb, c->slot, l, c->n_id, c->n_scid), per_prb * c->n_prb, r);
            for (int k = 0; k < n_sc; k++) {
                int cdm = c->dmrs_type == 1 ? (k % 2) : ((k % 6) / 2);
                tl[k] = cdm < c->cdm_no_data ? NR_RE_EMPTY : NR_RE_DATA;
            }
            for (int p = 0; p < c->n_prb; p++)
                for (int j = 0; j < n_k; j++) {
                    int k = 12 * p + k_dm[j], m = p * per_prb + j;
                    tl[k] = NR_RE_DMRS;
                    if (gl) { gl[2 * k] = r[2 * m]; gl[2 * k + 1] = r[2 * m + 1]; }
                }
        } else {
            memset(tl, NR_RE_DATA, n_sc);
        }
        int has_pt = 0;
        for (int i = 0; i < n_pl; i++) if (ptrs_l[i] == l) has_pt = 1;
        if (has_pt && !is_dm[l])
            for (int i = 0; i < n_prb_pt; i++) {
                int k = 12 * ptrs_rb[i] + k_dm[0], m = ptrs_rb[i] * per_prb;
                tl[k] = NR_RE_PTRS;
                if (gl) { gl[2 * k] = r0[2 * m]; gl[2 * k + 1] = r0[2 * m + 1]; }
            }
        if (gl)
            for (int k = 0; k < n_sc; k++)
                if (tl[k] == NR_RE_DATA) {
                    uint64_t b = em3d_rng_u64(&g);
                    gl[2 * k] = (b & 1) ? -a : a; gl[2 * k + 1] = (b & 2) ? -a : a;
                }
    }
    free(r);
    return 0;
}
