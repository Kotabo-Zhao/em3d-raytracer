/* fxp.c — 定点类型库与 bit-true 模块, 见 include/em3d/fxp.h */
#include "em3d/trace.h"
#include "em3d/fxp.h"
#include "em3d/nr_phy.h"
#include "em3d/rawce.h"
#include "em3d/math3.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FX_PI 3.14159265358979323846

/* ---------------- 定点核心 ---------------- */
FxFmt fx_fmt(int w, int f, int sgn, FxRnd rnd, FxOvf ovf) {
    FxFmt t; t.w = w; t.f = f; t.sgn = sgn; t.rnd = rnd; t.ovf = ovf;
    return t;
}
int64_t fx_min(const FxFmt *t) { return t->sgn ? -((int64_t)1 << (t->w - 1)) : 0; }
int64_t fx_max(const FxFmt *t) { return t->sgn ? ((int64_t)1 << (t->w - 1)) - 1 : ((int64_t)1 << t->w) - 1; }

static int64_t floor_shr(int64_t x, int s) {   /* floor(x / 2^s), 不依赖实现定义的负数右移 */
    if (s <= 0) return x;
    if (s >= 63) return x < 0 ? -1 : 0;
    if (x >= 0) return x >> s;
    return -(int64_t)((((uint64_t)(-(x + 1))) >> s) + 1);
}

int64_t fx_shift(int64_t x, int s, FxRnd rnd) {
    if (s <= 0) return (int64_t)((uint64_t)x << (-s));
    int64_t q = floor_shr(x, s);
    if (rnd == FX_TRUNC) return q;
    int64_t rem = x - (int64_t)((uint64_t)q << s);      /* 0 .. 2^s - 1 */
    int64_t half = (int64_t)1 << (s - 1);
    if (rem > half) return q + 1;
    if (rem < half) return q;
    if (rnd == FX_ROUND) return q + 1;                   /* 半值向上 */
    return (q & 1) ? q + 1 : q;                          /* 收敛: 半值取偶 */
}

int64_t fx_fit(int64_t x, const FxFmt *t, FxStat *st) {
    const int64_t lo = fx_min(t), hi = fx_max(t);
    if (st) { st->n++; int64_t a = x < 0 ? -x : x; if (a > st->max_abs) st->max_abs = a; }
    if (x >= lo && x <= hi) return x;
    if (st) st->n_ovf++;
    if (t->ovf == FX_SAT) return x < lo ? lo : hi;
    uint64_t m = t->w >= 64 ? ~0ULL : ((1ULL << t->w) - 1);
    uint64_t u = (uint64_t)x & m;
    if (t->sgn && (u >> (t->w - 1)) & 1) return (int64_t)(u | ~m);
    return (int64_t)u;
}

int64_t fx_requant(int64_t x, int f_in, const FxFmt *t, FxStat *st) {
    int64_t sh = fx_shift(x, f_in - t->f, t->rnd);
    EM3D_SCALAR("x", (double)x); EM3D_SCALAR("shifted", (double)sh);
    EM3D_STEP("fxq.shift", 0, f_in - t->f); /* @step fxq.shift */
    int64_t y = fx_fit(sh, t, st);
    EM3D_SCALAR("y", (double)y); EM3D_SCALAR("sat", y != sh);
    EM3D_STEP("fxq.fit", 1, t->w); /* @step fxq.fit */
    return y;
}

int64_t fx_from_double(double v, const FxFmt *t, FxStat *st) {
    double s = ldexp(v, t->f), fl = floor(s), fr = s - fl;
    int64_t q;
    if (!(fabs(s) < 9.0e18)) q = s > 0 ? INT64_MAX / 2 : -(INT64_MAX / 2);
    else if (t->rnd == FX_TRUNC) q = (int64_t)fl;
    else if (fr > 0.5) q = (int64_t)fl + 1;
    else if (fr < 0.5) q = (int64_t)fl;
    else q = (t->rnd == FX_ROUND || (((int64_t)fl) & 1)) ? (int64_t)fl + 1 : (int64_t)fl;
    return fx_fit(q, t, st);
}

double fx_to_double(int64_t x, const FxFmt *t) { return ldexp((double)x, -t->f); }

int fx_parse(const char *s, FxFmt *t) {
    if (!s || (s[0] != 's' && s[0] != 'u')) return -1;
    int w, f, n = 0;
    if (sscanf(s + 1, "%d.%d%n", &w, &f, &n) != 2) return -1;
    *t = fx_fmt(w, f, s[0] == 's', FX_ROUND, FX_SAT);
    const char *p = s + 1 + n;
    while (*p == ':') {
        p++;
        if (!strncmp(p, "sat", 3)) { t->ovf = FX_SAT; p += 3; }
        else if (!strncmp(p, "wrap", 4)) { t->ovf = FX_WRAP; p += 4; }
        else if (!strncmp(p, "trunc", 5)) { t->rnd = FX_TRUNC; p += 5; }
        else if (!strncmp(p, "round", 5)) { t->rnd = FX_ROUND; p += 5; }
        else if (!strncmp(p, "conv", 4)) { t->rnd = FX_CONV; p += 4; }
        else return -1;
    }
    if (*p) return -1;
    if (w < 1 || w > 48 || f < -16 || f > 64) return -1;
    return 0;
}

int fx_format(const FxFmt *t, char *buf, size_t cap) {
    static const char *const rn[3] = { "trunc", "round", "conv" };
    return snprintf(buf, cap, "%c%d.%d:%s:%s", t->sgn ? 's' : 'u', t->w, t->f, t->ovf == FX_SAT ? "sat" : "wrap", rn[t->rnd % 3]);
}

double fx_sqnr_db(const double *ref, const double *q, int n) {
    double p = 0, e = 0;
    for (int i = 0; i < n; i++) { p += ref[i] * ref[i]; e += (ref[i] - q[i]) * (ref[i] - q[i]); }
    return e > 0 ? 10.0 * log10(p / e) : INFINITY;
}

/* (a · b) 经舍入右移 s 位; 中间结果 128 位 */
static int64_t mul_shift(int64_t a, int64_t b, int s, FxRnd rnd) {
#if defined(__SIZEOF_INT128__)
    __int128 p = (__int128)a * b;
    if (s <= 0) return (int64_t)p;
    __int128 q = p >> s;   /* gcc/clang: 算术右移 = floor */
    if (rnd == FX_TRUNC) return (int64_t)q;
    __int128 rem = p - q * ((__int128)1 << s), half = (__int128)1 << (s - 1);
    if (rem > half || (rem == half && (rnd == FX_ROUND || (q & 1)))) q += 1;
    return (int64_t)q;
#else
    long double p = (long double)a * (long double)b;
    long double v = ldexpl(p, -s), fl = floorl(v), fr = v - fl;
    if (rnd == FX_TRUNC) return (int64_t)fl;
    if (fr > 0.5L || (fr == 0.5L && (rnd == FX_ROUND || (((int64_t)fl) & 1)))) return (int64_t)fl + 1;
    return (int64_t)fl;
#endif
}

/* ---------------- FFT ---------------- */
static int64_t round_half_away(double v) { return (int64_t)(v >= 0 ? floor(v + 0.5) : -floor(-v + 0.5)); }

void fxb_fft_twiddles(int n, int tw_bits, int32_t *wr, int32_t *wi) {
    const double a = ldexp(1.0, tw_bits - 1);
    const int64_t mx = ((int64_t)1 << (tw_bits - 1)) - 1;
    for (int k = 0; k < n / 2; k++) {
        int64_t c = round_half_away(cos(2 * FX_PI * k / n) * a), s = round_half_away(-sin(2 * FX_PI * k / n) * a);
        wr[k] = (int32_t)(c > mx ? mx : c); wi[k] = (int32_t)(s > mx ? mx : s);
    }
}

int fxb_fft(int32_t *re, int32_t *im, int n, int dw, int tw_bits, int inverse) {
    if (n < 2 || (n & (n - 1)) || dw < 4 || dw > 31 || tw_bits < 4 || tw_bits > 24) return -1;
    int32_t *wr = (int32_t *)malloc(sizeof(int32_t) * (size_t)n);
    if (!wr) return -1;
    int32_t *wi = wr + n / 2;
    fxb_fft_twiddles(n, tw_bits, wr, wi);
    const FxFmt d = fx_fmt(dw, dw - 1, 1, FX_CONV, FX_SAT);
    FxStat st = { 0, 0, 0 };
    for (int half = n / 2, step = 1; half >= 1; half >>= 1, step <<= 1) {
        for (int g = 0; g < n; g += 2 * half)
            for (int j = 0; j < half; j++) {
                const int i0 = g + j, i1 = i0 + half;
                int64_t sr = (int64_t)re[i0] + re[i1], si = (int64_t)im[i0] + im[i1];
                int64_t dr = (int64_t)re[i0] - re[i1], di = (int64_t)im[i0] - im[i1];
                sr = fx_fit(fx_shift(sr, 1, FX_CONV), &d, &st); si = fx_fit(fx_shift(si, 1, FX_CONV), &d, &st);
                dr = fx_shift(dr, 1, FX_CONV); di = fx_shift(di, 1, FX_CONV);
                const int64_t cr = wr[j * step], ci = inverse ? -wi[j * step] : wi[j * step];
                int64_t pr = dr * cr - di * ci, pi = dr * ci + di * cr;
                re[i0] = (int32_t)sr; im[i0] = (int32_t)si;
                re[i1] = (int32_t)fx_fit(fx_shift(pr, tw_bits - 1, FX_CONV), &d, &st);
                im[i1] = (int32_t)fx_fit(fx_shift(pi, tw_bits - 1, FX_CONV), &d, &st);
            }
    }
    /* 位反序 -> 自然序 */
    int lg = 0; while ((1 << lg) < n) lg++;
    for (int i = 0; i < n; i++) {
        int r = 0; for (int b = 0; b < lg; b++) if (i >> b & 1) r |= 1 << (lg - 1 - b);
        if (r > i) { int32_t t = re[i]; re[i] = re[r]; re[r] = t; t = im[i]; im[i] = im[r]; im[r] = t; }
    }
    free(wr);
    return (int)st.n_ovf;
}

/* ---------------- min-sum CNU ---------------- */
void fxb_cnu_minsum(const int32_t *in, int deg, int offset, int q_bits, int32_t *out) {
    const int32_t mx = (1 << (q_bits - 1)) - 1;
    int32_t m1 = INT32_MAX, m2 = INT32_MAX; int idx = -1, sgn = 0;
    for (int i = 0; i < deg; i++) {
        int32_t a = in[i] < 0 ? -in[i] : in[i];
        if (a > mx) a = mx;
        sgn ^= in[i] < 0;
        if (a < m1) { m2 = m1; m1 = a; idx = i; } else if (a < m2) m2 = a;
    }
    for (int i = 0; i < deg; i++) {
        int32_t m = (i == idx ? m2 : m1) - offset;
        if (m < 0) m = 0;
        if (m > mx) m = mx;
        out[i] = (sgn ^ (in[i] < 0)) ? -m : m;
    }
}

/* ---------------- CORDIC NCO ---------------- */
int fxb_cordic_rom(int iters, int out_bits, int64_t *at, int64_t *x0) {
    if (iters < 1 || iters > 30 || out_bits < 4 || out_bits > 30) return -1;
    double k = 1.0;
    for (int i = 0; i < iters; i++) { at[i] = round_half_away(atan(ldexp(1.0, -i)) / (2 * FX_PI) * 4294967296.0); k *= sqrt(1.0 + ldexp(1.0, -2 * i)); }
    *x0 = round_half_away(ldexp(1.0, out_bits - 2 + FXB_CORDIC_GUARD) / k);
    return 0;
}

int fxb_cordic_nco(uint32_t phase0, uint32_t inc, int n, int iters, int out_bits, int32_t *co, int32_t *so) {
    int64_t at[30], x0;
    if (fxb_cordic_rom(iters, out_bits, at, &x0)) return -1;
    const int G = FXB_CORDIC_GUARD;   /* 内部保护位: 抵消 iters 次截断移位的累积误差, 最后一次舍入回输出位宽 */
    uint32_t ph = phase0;
    for (int s = 0; s < n; s++, ph += inc) {
        const uint32_t q = (ph + 0x20000000u) >> 30;          /* 最近的 π/2 倍数 */
        int64_t z = (int64_t)(int32_t)(ph - (uint32_t)((uint32_t)q << 30));       /* 残差 [-π/4, π/4) */
        int64_t x = x0, y = 0;
        for (int i = 0; i < iters; i++) {
            int64_t xs = floor_shr(x, i), ys = floor_shr(y, i);
            if (z >= 0) { x -= ys; y += xs; z -= at[i]; }
            else        { x += ys; y -= xs; z += at[i]; }
            EM3D_SCALAR("x", (double)x); EM3D_SCALAR("y", (double)y); EM3D_SCALAR("z", (double)z);
            EM3D_STEP("cordic.iter", s, i); /* @step cordic.iter */
        }
        int64_t c, sn;
        switch (q & 3) {
        case 0: c = x; sn = y; break;
        case 1: c = -y; sn = x; break;
        case 2: c = -x; sn = -y; break;
        default: c = y; sn = -x; break;
        }
        co[s] = (int32_t)fx_shift(c, G, FX_ROUND); so[s] = (int32_t)fx_shift(sn, G, FX_ROUND);
        EM3D_SCALAR("cos", (double)co[s]); EM3D_SCALAR("sin", (double)so[s]);
        EM3D_STEP("cordic.out", s, 0); /* @step cordic.out */
    }
    return 0;
}

/* ---------------- max-log LLR ---------------- */
static int32_t llr_out(int64_t metric, int32_t gain, int shift, int llr_bits) {   /* 对称饱和 ±(2^(b-1) - 1) */
    const int64_t mx = ((int64_t)1 << (llr_bits - 1)) - 1, v = fx_shift(metric * gain, shift, FX_ROUND);
    return (int32_t)(v > mx ? mx : v < -mx ? -mx : v);
}

void fxb_llr_demod(const int32_t *yi, const int32_t *yq, int n, int qm, int32_t a, int32_t gain, int shift, int llr_bits, int32_t *llr) {
    for (int s = 0; s < n; s++) {
        const int64_t y[2] = { yi[s], yq[s] };
        if (qm == 2) {
            for (int b = 0; b < 2; b++) llr[2 * s + b] = llr_out(4 * (int64_t)a * y[b], gain, shift, llr_bits);
        } else {   /* 16QAM: b0/b1 = I/Q 符号位, b2/b3 = I/Q 幅度位 */
            for (int b = 0; b < 2; b++) {
                const int64_t v = y[b], av = v < 0 ? -v : v, sg = v < 0 ? -1 : 1;
                const int64_t m_sign = av <= 2 * (int64_t)a ? 4 * (int64_t)a * v : 8 * (int64_t)a * (v - sg * a);
                const int64_t m_amp = 4 * (int64_t)a * (2 * (int64_t)a - av);
                llr[4 * s + b] = llr_out(m_sign, gain, shift, llr_bits);
                llr[4 * s + 2 + b] = llr_out(m_amp, gain, shift, llr_bits);
            }
        }
    }
}

/* ---------------- 2×2 MMSE ---------------- */
int fxb_mmse2x2(const int32_t h[8], const int32_t yv[4], int32_t sigma2, int32_t x[4]) {
    /* H[r][c] = (h[2(2r+c)], h[2(2r+c)+1]); 全部 .12 -> 乘积 .24 */
    const FxFmt o = fx_fmt(16, 12, 1, FX_ROUND, FX_SAT);
    int64_t g00 = 0, g11 = 0, g01r = 0, g01i = 0, z[4] = { 0, 0, 0, 0 };
    for (int r = 0; r < 2; r++) {
        const int64_t a_r = h[2 * (2 * r)], a_i = h[2 * (2 * r) + 1], b_r = h[2 * (2 * r + 1)], b_i = h[2 * (2 * r + 1) + 1];
        g00 += a_r * a_r + a_i * a_i;
        g11 += b_r * b_r + b_i * b_i;
        g01r += a_r * b_r + a_i * b_i;        /* conj(a) b */
        g01i += a_r * b_i - a_i * b_r;
        const int64_t y_r = yv[2 * r], y_i = yv[2 * r + 1];
        z[0] += a_r * y_r + a_i * y_i; z[1] += a_r * y_i - a_i * y_r;   /* conj(H[r][0]) y_r */
        z[2] += b_r * y_r + b_i * y_i; z[3] += b_r * y_i - b_i * y_r;   /* conj(H[r][1]) y_r */
        EM3D_SCALAR("g00", (double)g00); EM3D_SCALAR("g11", (double)g11); EM3D_SCALAR("g01r", (double)g01r); EM3D_SCALAR("g01i", (double)g01i);
        EM3D_WATCH("z", z, EM3D_TV_I64, 4);
        EM3D_STEP("mmse.gram", 0, r); /* @step mmse.gram */
    }
    g00 += (int64_t)sigma2 << 12; g11 += (int64_t)sigma2 << 12;
    EM3D_SCALAR("g00", (double)g00); EM3D_SCALAR("g11", (double)g11);
    EM3D_STEP("mmse.reg", 1, 0); /* @step mmse.reg */
    /* det (.48) -> .24 */
    const int64_t det = mul_shift(g00, g11, 24, FX_ROUND) - mul_shift(g01r, g01r, 24, FX_ROUND) - mul_shift(g01i, g01i, 24, FX_ROUND);
    EM3D_SCALAR("det", (double)det);
    EM3D_STEP("mmse.det", 2, 0); /* @step mmse.det */
    if (det <= 0) { EM3D_WATCH("z", NULL, EM3D_TV_I64, 4); return -1; }
    /* u = adj(G) z, adj = [[g11, -g01], [-conj(g01), g00]] (.48 -> .24) */
    const int64_t u0r = mul_shift(g11, z[0], 24, FX_ROUND) - (mul_shift(g01r, z[2], 24, FX_ROUND) - mul_shift(g01i, z[3], 24, FX_ROUND));
    const int64_t u0i = mul_shift(g11, z[1], 24, FX_ROUND) - (mul_shift(g01r, z[3], 24, FX_ROUND) + mul_shift(g01i, z[2], 24, FX_ROUND));
    const int64_t u1r = mul_shift(g00, z[2], 24, FX_ROUND) - (mul_shift(g01r, z[0], 24, FX_ROUND) + mul_shift(g01i, z[1], 24, FX_ROUND));
    const int64_t u1i = mul_shift(g00, z[3], 24, FX_ROUND) - (mul_shift(g01r, z[1], 24, FX_ROUND) - mul_shift(g01i, z[0], 24, FX_ROUND));
    /* recip = round(2^44 / det): x(.12) = u(.24) · recip >> 32 */
    const int64_t recip = (((int64_t)1 << 44) + det / 2) / det;
    const int64_t u[4] = { u0r, u0i, u1r, u1i };
    EM3D_WATCH("u", u, EM3D_TV_I64, 4);
    EM3D_SCALAR("recip", (double)recip);
    EM3D_STEP("mmse.adj", 3, 0); /* @step mmse.adj */
    for (int i = 0; i < 4; i++) x[i] = (int32_t)fx_fit(mul_shift(u[i], recip, 32, FX_ROUND), &o, NULL);
    EM3D_WATCH("x", x, EM3D_TV_I32, 4);
    EM3D_STEP("mmse.out", 4, 0); /* @step mmse.out */
    EM3D_WATCH("x", NULL, EM3D_TV_I32, 4); EM3D_WATCH("u", NULL, EM3D_TV_I64, 4); EM3D_WATCH("z", NULL, EM3D_TV_I64, 4);
    return 0;
}

/* ---------------- CIC ---------------- */
int fxb_cic_decim(const int32_t *in, int n, int ns, int r, int in_bits, int64_t *out) {
    if (ns < 1 || ns > 8 || r < 1 || in_bits < 2) return -1;
    int lr = 0; while ((1 << lr) < r) lr++;
    const FxFmt b = fx_fmt(in_bits + ns * lr, 0, 1, FX_TRUNC, FX_WRAP);
    if (b.w > 62) return -1;
    int64_t integ[8] = { 0 }, comb[8] = { 0 };
    int m = 0;
    for (int i = 0; i < n; i++) {
        int64_t v = in[i];
        for (int k = 0; k < ns; k++) { integ[k] = fx_fit(integ[k] + v, &b, NULL); v = integ[k]; }
        if (i % r == r - 1) {
            for (int k = 0; k < ns; k++) { int64_t d = fx_fit(v - comb[k], &b, NULL); comb[k] = v; v = d; }
            out[m++] = v;
        }
    }
    return m;
}

/* ---------------- 位宽表与预算 ---------------- */
static const FxbModuleInfo k_mod[] = {
    { "fft", "s16.15 (I/Q)", "s16.15 每级 >>1 收敛舍入; 旋转因子 s16.15; 积 s32.30", "s16.15 (= FFT/N)",
      "每级缩放 1/2 防溢出, 总增益 1/N; 16 位时 SQNR 约 70 dB (单音), 远高于 256QAM 所需 ~35 dB",
      "SDF 基 2: N-1 个延迟单元 + 每级 1 拍流水, 时延 N-1+log2N 周期, 吞吐 1 样点/周期" },
    { "cnu", "s6.0 (q=6 LLR)", "|·| u5.0, min1/min2/索引/符号积", "s6.0",
      "与链路 ldpc_q_bits=6 一致; offset 1 LSB; 饱和对称到 ±31",
      "比较树 log2(deg) 级 + 1 级输出, 时延 ceil(log2 deg)+2 周期, 吞吐 1 校验节点/周期" },
    { "cordic", "u32.0 相位 (2π = 2^32)", "x/y s(B+4).(B+2) (4 位保护位), z s32.0, atan ROM", "s16.14 cos/sin",
      "16 次迭代角度误差 < 2^-16 rad; 4 位保护位吸收逐级截断误差 (< 2 LSB); 预乘 1/K 后幅度 1.0 留 1 位余量",
      "每次迭代 1 级流水, 时延 iters+1 周期, 吞吐 1 样点/周期" },
    { "llr", "s16.12 (I/Q 均衡输出)", "度量 s32.24 (4a·y 等)", "s8.0 LLR (对称饱和 ±127)",
      "max-log 分段线性 (精确到 max-log); gain/shift 合并 1/σ² 与输出定标",
      "乘法 1 级 + 选择 1 级 + 舍入饱和 1 级, 时延 3 周期, 吞吐 1 RE/周期" },
    { "mmse2x2", "H、y: s16.12; σ²: u16.12", "G、z: s32.24 (实际取 int64); det s32.24; recip = round(2^44/det)", "x̂: s16.12",
      "|h| <= 4 时 G < 2^5, 中间量不溢出; 一次倒数 + 4 次乘法代替 4 次除法",
      "G/z 1 级、det/adj 2 级、迭代除法 44 周期 (可流水), 时延约 50 周期, 吞吐 1 RE/周期 (流水除法)" },
    { "cic", "s16.0", "B = in_bits + N·ceil(log2 R), 模 2^B 回绕 (Hogenauer)", "sB.0 全精度",
      "积分器溢出由梳状级相消 (模运算), 增益 R^N",
      "积分 N 拍 + 梳状 N 拍, 时延约 2N 周期, 吞吐 1 输入样点/周期" },
    { "crc", "u1.0 比特流", "u24.0 LFSR 状态 (CRC24A 0x864CFB)", "u24.0",
      "与 nr_crc24a 逐比特一致", "比特串行 1 比特/周期, 时延 = 消息长度 + 1" },
    { "scrambler", "u31.0 c_init", "x1/x2 两个 31 位 LFSR (Nc = 1600 预跑)", "u1.0 c(n)",
      "与 gold_generate (38.211 §5.2.1) 一致", "预跑 1600 拍 (或跳步矩阵 1 拍) 后 1 比特/周期" },
};
#define N_MOD ((int)(sizeof(k_mod) / sizeof(k_mod[0])))
int fxb_module_count(void) { return N_MOD; }
const FxbModuleInfo *fxb_module_info(int i) { return (i >= 0 && i < N_MOD) ? &k_mod[i] : NULL; }
int fxb_module_find(const char *name) {
    for (int i = 0; i < N_MOD; i++) if (!strcmp(k_mod[i].name, name)) return i;
    return -1;
}

int fxb_budget(int n_prb, int scs_khz, int n_layers, int ldpc_iter, double clk_mhz, FxbBudget *o, int cap) {
    if (n_prb < 1 || scs_khz < 15 || n_layers < 1 || ldpc_iter < 1 || clk_mhz <= 0 || cap < N_MOD) return -1;
    int nfft = 128; while (nfft < 12 * n_prb * 1.2) nfft <<= 1;
    int lg = 0; while ((1 << lg) < nfft) lg++;
    const double slot_us = 1000.0 * 15.0 / scs_khz;
    const double cp = nfft * 144.0 / 2048.0, samples = 14.0 * (nfft + cp);
    const double n_re = 12.0 * n_prb * 12;          /* 12 个数据符号 */
    const double qm = 4, G = n_re * n_layers * qm;  /* 16QAM 编码比特 */
    const double deg = 316.0 / 46.0;                /* BG1 平均行重 */
    const double cnu_calls = G / 68.0 * 46.0 * ldpc_iter;
    const double tbs = G * 0.5;
    const int cic_r = 4, cic_n = 4;
    const double cic_in = samples * cic_r;
    struct { double calls, mults, adds, mem, lat, cyc_per_call; } v[N_MOD] = {
        { 14.0 * n_layers, 2.0 * nfft * lg, 3.0 * nfft * lg, 2.0 * 16 * (nfft - 1), nfft - 1 + lg, nfft },
        { cnu_calls, 0, 3.0 * deg, 6.0 * deg * 2, ceil(log2(deg)) + 2, 1 },
        { samples, 0, 3.0 * 16, 16.0 * 32, 17, 1 },
        { n_re * n_layers, 3.0 * qm, 2.0 * qm, 0, 3, 1 },
        { n_layers >= 2 ? n_re : 0, 40, 30, 0, 50, 1 },
        { cic_in, 0, 2.0 * cic_n, 2.0 * cic_n * (16 + cic_n * 2), 2 * cic_n, 1 },
        { tbs + 24, 0, 24, 24, tbs + 1, 1 },
        { G, 0, 3, 62, 1600, 1 },
    };
    for (int i = 0; i < N_MOD; i++) {
        o[i].name = k_mod[i].name;
        o[i].calls = v[i].calls;
        o[i].mults = v[i].calls * v[i].mults;
        o[i].adds = v[i].calls * v[i].adds;
        o[i].mem_bits = v[i].mem;
        o[i].latency_cycles = v[i].lat;
        o[i].cycles = v[i].calls * v[i].cyc_per_call;
        o[i].util = o[i].cycles / (clk_mhz * slot_us);
    }
    return N_MOD;
}

/* ---------------- 测试向量 ---------------- */
int fx_vec_write(const char *path, const char *module, int fields, int rows, const int64_t *data, const FxFmt *fmt, const char *meta) {
    FILE *fp = fopen(path, "w");
    if (!fp) return -1;
    char fs[48]; fx_format(fmt, fs, sizeof(fs));
    fprintf(fp, "// em3d-vec v1 module=%s fields=%d rows=%d fmt=%s%s%s\n", module, fields, rows, fs, meta && *meta ? " " : "", meta ? meta : "");
    const int digits = (fmt->w + 3) / 4;
    const uint64_t mask = fmt->w >= 64 ? ~0ULL : ((1ULL << fmt->w) - 1);
    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < fields; c++)
            fprintf(fp, "%s%0*llx", c ? " " : "", digits, (unsigned long long)((uint64_t)data[(size_t)r * fields + c] & mask));
        fputc('\n', fp);
    }
    return fclose(fp) == 0 ? 0 : -1;
}

int fx_vec_read(const char *path, int *fields, int64_t *data, int cap, FxFmt *fmt) {
    FILE *fp = fopen(path, "r");
    if (!fp) return -1;
    char line[4096];
    int nf = 0, rows = 0, cnt = 0, have = 0;
    FxFmt t = fx_fmt(16, 0, 1, FX_ROUND, FX_SAT);
    while (fgets(line, sizeof(line), fp)) {
        if (!strncmp(line, "//", 2)) {
            const char *p = strstr(line, "em3d-vec v1");
            if (p) {
                const char *q = strstr(p, "fields="); if (q) nf = atoi(q + 7);
                q = strstr(p, "rows="); if (q) rows = atoi(q + 5);
                q = strstr(p, "fmt=");
                if (q) { char fs[48]; if (sscanf(q + 4, "%47s", fs) == 1 && fx_parse(fs, &t) == 0) have = 1; }
            }
            continue;
        }
        char *s = line;
        for (;;) {
            while (*s == ' ' || *s == '\t') s++;
            if (!*s || *s == '\n' || *s == '\r') break;
            char *e; unsigned long long u = strtoull(s, &e, 16);
            if (e == s) { fclose(fp); return -1; }
            s = e;
            int64_t v = (int64_t)u;
            if (t.sgn && t.w < 64 && ((u >> (t.w - 1)) & 1)) v = (int64_t)(u | ~((1ULL << t.w) - 1));
            if (cnt < cap) data[cnt] = v;
            cnt++;
        }
    }
    fclose(fp);
    if (!have || nf <= 0 || cnt != nf * rows) return -1;
    if (fields) *fields = nf;
    if (fmt) *fmt = t;
    return rows;
}

static int vec_pair(const char *dir, const char *name, int f_in, int r_in, const int64_t *in, const FxFmt *fi,
                    int f_out, int r_out, const int64_t *out, const FxFmt *fo, const char *meta) {
    char p[1024];
    snprintf(p, sizeof(p), "%s/%s_in.vec", dir, name);
    if (fx_vec_write(p, name, f_in, r_in, in, fi, meta)) return -1;
    snprintf(p, sizeof(p), "%s/%s_out.vec", dir, name);
    return fx_vec_write(p, name, f_out, r_out, out, fo, meta);
}

int fxb_export_vectors(const char *name, const char *dir, int n, uint64_t seed) {
    if (n < 1 || n > (1 << 20)) return -1;
    Em3dRng g = { seed ^ 0xF00DULL };
    int rc = -1;
    char meta[256] = "";
    if (!strcmp(name, "fft")) {
        if (n < 8 || (n & (n - 1))) return -1;
        int32_t *re = (int32_t *)malloc(sizeof(int32_t) * 2 * (size_t)n), *im = re + n;
        int64_t *vi = (int64_t *)malloc(sizeof(int64_t) * 4 * (size_t)n), *vo = vi + 2 * n;
        if (!re || !vi) { free(re); free(vi); return -1; }
        FxFmt f = fx_fmt(16, 15, 1, FX_CONV, FX_SAT);
        for (int i = 0; i < n; i++) {
            double u, v; em3d_rng_gauss2(&g, &u, &v);
            re[i] = (int32_t)fx_from_double(0.25 * u, &f, NULL); im[i] = (int32_t)fx_from_double(0.25 * v, &f, NULL);
            vi[2 * i] = re[i]; vi[2 * i + 1] = im[i];
        }
        fxb_fft(re, im, n, 16, 16, 0);
        for (int i = 0; i < n; i++) { vo[2 * i] = re[i]; vo[2 * i + 1] = im[i]; }
        snprintf(meta, sizeof(meta), "n=%d dw=16 tw=16 inverse=0 scale=1/N", n);
        rc = vec_pair(dir, name, 2, n, vi, &f, 2, n, vo, &f, meta);
        if (!rc) {   /* 旋转因子 ROM (RTL 用 $readmemh 读同一份, 保证与 bit-true 模型同源) */
            int32_t *wr = (int32_t *)malloc(sizeof(int32_t) * (size_t)n), *wi = wr ? wr + n / 2 : NULL;
            int64_t *vw = (int64_t *)malloc(sizeof(int64_t) * (size_t)n);
            if (wr && vw) {
                fxb_fft_twiddles(n, 16, wr, wi);
                for (int k = 0; k < n / 2; k++) { vw[2 * k] = wr[k]; vw[2 * k + 1] = wi[k]; }
                char p[1024]; snprintf(p, sizeof(p), "%s/fft_tw.vec", dir);
                rc = fx_vec_write(p, "fft_tw", 2, n / 2, vw, &f, meta);
            } else rc = -1;
            free(wr); free(vw);
        }
        free(re); free(vi);
    } else if (!strcmp(name, "cnu")) {
        const int deg = 8;
        int32_t a[8], b[8];
        int64_t *vi = (int64_t *)malloc(sizeof(int64_t) * 2 * deg * (size_t)n), *vo = vi + (size_t)deg * n;
        if (!vi) return -1;
        FxFmt f = fx_fmt(6, 0, 1, FX_ROUND, FX_SAT);
        for (int r = 0; r < n; r++) {
            for (int i = 0; i < deg; i++) a[i] = (int32_t)(em3d_rng_u64(&g) % 63) - 31;
            fxb_cnu_minsum(a, deg, 1, 6, b);
            for (int i = 0; i < deg; i++) { vi[(size_t)r * deg + i] = a[i]; vo[(size_t)r * deg + i] = b[i]; }
        }
        snprintf(meta, sizeof(meta), "deg=8 offset=1 q=6");
        rc = vec_pair(dir, name, deg, n, vi, &f, deg, n, vo, &f, meta);
        free(vi);
    } else if (!strcmp(name, "cordic")) {
        int32_t *c = (int32_t *)malloc(sizeof(int32_t) * 2 * (size_t)n), *s = c + n;
        int64_t *vi = (int64_t *)malloc(sizeof(int64_t) * 3 * (size_t)n), *vo = vi + n;
        if (!c || !vi) { free(c); free(vi); return -1; }
        const uint32_t p0 = (uint32_t)em3d_rng_u64(&g), inc = 0x9E3779B9u;   /* 黄金分割步进: 任意 n 下相位都均匀铺满四个象限 (RTL 覆盖率要求) */
        fxb_cordic_nco(p0, inc, n, 16, 16, c, s);
        for (int i = 0; i < n; i++) { vi[i] = (uint32_t)(p0 + (uint32_t)i * inc); vo[2 * i] = c[i]; vo[2 * i + 1] = s[i]; }
        FxFmt fi = fx_fmt(32, 0, 0, FX_TRUNC, FX_WRAP), fo = fx_fmt(16, 14, 1, FX_TRUNC, FX_SAT);
        snprintf(meta, sizeof(meta), "iters=16 out_bits=16 phase0=%u inc=%u", p0, inc);
        rc = vec_pair(dir, name, 1, n, vi, &fi, 2, n, vo, &fo, meta);
        if (!rc) {   /* atan ROM + x0 (= 2^(out_bits-2+G)/K): RTL 的常数表 */
            int64_t rom[17], at[16], x0;
            fxb_cordic_rom(16, 16, at, &x0);
            rom[0] = x0; for (int i = 0; i < 16; i++) rom[1 + i] = at[i];
            FxFmt fr = fx_fmt(32, 0, 1, FX_TRUNC, FX_WRAP);
            char p[1024]; snprintf(p, sizeof(p), "%s/cordic_rom.vec", dir);
            rc = fx_vec_write(p, "cordic_rom", 1, 17, rom, &fr, "layout=x0,atan[0..15] guard=4 iters=16 out_bits=16");
        }
        free(c); free(vi);
    } else if (!strcmp(name, "llr")) {
        int32_t *yi = (int32_t *)malloc(sizeof(int32_t) * 6 * (size_t)n), *yq = yi + n, *l = yq + n;
        int64_t *vi = (int64_t *)malloc(sizeof(int64_t) * 6 * (size_t)n), *vo = vi + 2 * n;
        if (!yi || !vi) { free(yi); free(vi); return -1; }
        FxFmt fi = fx_fmt(16, 12, 1, FX_ROUND, FX_SAT), fo = fx_fmt(8, 0, 1, FX_ROUND, FX_SAT);
        const double lv[4] = { -3, -1, 1, 3 };
        for (int i = 0; i < n; i++) {
            uint64_t b = em3d_rng_u64(&g); double u, v; em3d_rng_gauss2(&g, &u, &v);
            yi[i] = (int32_t)fx_from_double(lv[b & 3] / sqrt(10.0) + 0.1 * u, &fi, NULL);
            yq[i] = (int32_t)fx_from_double(lv[(b >> 2) & 3] / sqrt(10.0) + 0.1 * v, &fi, NULL);
        }
        const int32_t a = (int32_t)fx_from_double(1.0 / sqrt(10.0), &fi, NULL), gain = 5, sh = 20;
        fxb_llr_demod(yi, yq, n, 4, a, gain, sh, 8, l);
        for (int i = 0; i < n; i++) { vi[2 * i] = yi[i]; vi[2 * i + 1] = yq[i]; for (int k = 0; k < 4; k++) vo[4 * i + k] = l[4 * i + k]; }
        snprintf(meta, sizeof(meta), "qm=4 a_raw=%d gain=%d shift=%d llr_bits=8", a, gain, sh);
        rc = vec_pair(dir, name, 2, n, vi, &fi, 4, n, vo, &fo, meta);
        free(yi); free(vi);
    } else if (!strcmp(name, "mmse2x2")) {
        int64_t *vi = (int64_t *)malloc(sizeof(int64_t) * 17 * (size_t)n), *vo = vi + 13 * (size_t)n;
        if (!vi) return -1;
        FxFmt f = fx_fmt(16, 12, 1, FX_ROUND, FX_SAT);
        int ok = 0;
        while (ok < n) {
            int32_t h[8], y[4], x[4], s2;
            for (int k = 0; k < 8; k++) { double u, v; em3d_rng_gauss2(&g, &u, &v); h[k] = (int32_t)fx_from_double(0.7 * u, &f, NULL); (void)v; }
            for (int k = 0; k < 4; k++) { double u, v; em3d_rng_gauss2(&g, &u, &v); y[k] = (int32_t)fx_from_double(0.7 * u, &f, NULL); (void)v; }
            s2 = (int32_t)fx_from_double(0.05 + 0.2 * em3d_rng_u01(&g), &f, NULL);
            if (fxb_mmse2x2(h, y, s2, x)) continue;
            for (int k = 0; k < 8; k++) vi[(size_t)ok * 13 + k] = h[k];
            for (int k = 0; k < 4; k++) vi[(size_t)ok * 13 + 8 + k] = y[k];
            vi[(size_t)ok * 13 + 12] = s2;
            for (int k = 0; k < 4; k++) vo[(size_t)ok * 4 + k] = x[k];
            ok++;
        }
        snprintf(meta, sizeof(meta), "layout=h00r,h00i,h01r,h01i,h10r,h10i,h11r,h11i,y0r,y0i,y1r,y1i,sigma2");
        rc = vec_pair(dir, name, 13, n, vi, &f, 4, n, vo, &f, meta);
        free(vi);
    } else if (!strcmp(name, "cic")) {
        const int R = 4, N = 4;
        int32_t *x = (int32_t *)malloc(sizeof(int32_t) * (size_t)n);
        int64_t *vi = (int64_t *)malloc(sizeof(int64_t) * 2 * (size_t)n), *vo = vi + n;
        if (!x || !vi) { free(x); free(vi); return -1; }
        for (int i = 0; i < n; i++) { x[i] = (int32_t)(em3d_rng_u64(&g) % 65536) - 32768; vi[i] = x[i]; }
        int m = fxb_cic_decim(x, n, N, R, 16, vo);
        FxFmt fi = fx_fmt(16, 0, 1, FX_TRUNC, FX_WRAP), fo = fx_fmt(16 + N * 2, 0, 1, FX_TRUNC, FX_WRAP);
        snprintf(meta, sizeof(meta), "stages=%d R=%d M=1 in_bits=16", N, R);
        rc = vec_pair(dir, name, 1, n, vi, &fi, 1, m, vo, &fo, meta);
        free(x); free(vi);
    } else if (!strcmp(name, "crc")) {
        uint8_t *b = (uint8_t *)malloc((size_t)n);
        int64_t *vi = (int64_t *)malloc(sizeof(int64_t) * (size_t)n), out;
        if (!b || !vi) { free(b); free(vi); return -1; }
        for (int i = 0; i < n; i++) { b[i] = (uint8_t)(em3d_rng_u64(&g) & 1); vi[i] = b[i]; }
        out = nr_crc24a(b, n);
        FxFmt fi = fx_fmt(1, 0, 0, FX_TRUNC, FX_WRAP), fo = fx_fmt(24, 0, 0, FX_TRUNC, FX_WRAP);
        snprintf(meta, sizeof(meta), "poly=0x864CFB len=24 msb_first=1 init=0");
        rc = vec_pair(dir, name, 1, n, vi, &fi, 1, 1, &out, &fo, meta);
        free(b); free(vi);
    } else if (!strcmp(name, "scrambler")) {
        uint8_t *b = (uint8_t *)malloc((size_t)n);
        int64_t *vo = (int64_t *)malloc(sizeof(int64_t) * (size_t)n), cin = (int64_t)(em3d_rng_u64(&g) & 0x7FFFFFFF);
        if (!b || !vo) { free(b); free(vo); return -1; }
        gold_generate((uint32_t)cin, 1600, n, b);
        for (int i = 0; i < n; i++) vo[i] = b[i];
        FxFmt fi = fx_fmt(31, 0, 0, FX_TRUNC, FX_WRAP), fo = fx_fmt(1, 0, 0, FX_TRUNC, FX_WRAP);
        snprintf(meta, sizeof(meta), "Nc=1600 (38.211 5.2.1)");
        rc = vec_pair(dir, name, 1, 1, &cin, &fi, 1, n, vo, &fo, meta);
        free(b); free(vo);
    }
    return rc;
}
