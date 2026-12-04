/* test_fxp.c — 定点类型库、bit-true 模块、位宽/复杂度表、测试向量 */
#include "test_harness.h"
#include "em3d/fxp.h"
#include "em3d/nr_grid.h"
#include "em3d/nr_phy.h"
#include "em3d/rawce.h"
#include "em3d/math3.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <direct.h>
#include <process.h>
#define MKDIR_ONE(p) _mkdir(p)
#define getpid _getpid
#else
#include <sys/stat.h>
#include <unistd.h>
#define MKDIR_ONE(p) mkdir((p), 0755)
#endif

#define PI 3.14159265358979323846

static void test_core(void) {
    const int64_t v[4] = { 5, 7, -5, -7 };
    const int64_t tr[4] = { 2, 3, -3, -4 }, rd[4] = { 3, 4, -2, -3 }, cv[4] = { 2, 4, -2, -4 };
    int ok = 1;
    for (int i = 0; i < 4; i++)
        ok &= fx_shift(v[i], 1, FX_TRUNC) == tr[i] && fx_shift(v[i], 1, FX_ROUND) == rd[i] && fx_shift(v[i], 1, FX_CONV) == cv[i];
    CHECK("shift: trunc = floor, round = half up, conv = half to even on ±5/2, ±7/2", ok);
    CHECK("shift: negative s shifts left", fx_shift(-3, -2, FX_TRUNC) == -12);
    FxFmt s8 = fx_fmt(8, 0, 1, FX_ROUND, FX_SAT), w8 = fx_fmt(8, 0, 1, FX_ROUND, FX_WRAP), u4 = fx_fmt(4, 0, 0, FX_ROUND, FX_SAT);
    FxStat st = { 0, 0, 0 };
    CHECK("fit: s8 saturates 130 -> 127, -200 -> -128; wrap 130 -> -126", fx_fit(130, &s8, &st) == 127 && fx_fit(-200, &s8, &st) == -128 && fx_fit(130, &w8, NULL) == -126);
    CHECK("fit: stats count 2 overflows, max |x| = 200", st.n == 2 && st.n_ovf == 2 && st.max_abs == 200);
    CHECK("fit: unsigned u4 clamps negatives to 0 and caps at 15", fx_fit(-3, &u4, NULL) == 0 && fx_fit(99, &u4, NULL) == 15);
    FxFmt q = fx_fmt(8, 4, 1, FX_CONV, FX_SAT);
    CHECK("from_double: s8.4 conv 0.03125 (= 0.5 LSB) -> 0, 0.09375 (1.5 LSB) -> 2, -2.5/16 -> -2",
          fx_from_double(0.03125, &q, NULL) == 0 && fx_from_double(0.09375, &q, NULL) == 2 && fx_from_double(-2.5 / 16, &q, NULL) == -2);
    q.rnd = FX_ROUND;
    CHECK("from_double: round mode -2.5 LSB -> -2 (half up), to_double inverse", fx_from_double(-2.5 / 16, &q, NULL) == -2 && fx_to_double(-2, &q) == -0.125);
    CHECK("requant: .8 -> s8.4 drops 4 fraction bits with rounding", fx_requant(0x18, 8, &q, NULL) == 2 && fx_requant(0x17, 8, &q, NULL) == 1);
    FxFmt p; char buf[64];
    CHECK("parse: 's16.15' -> signed, 16/15, sat, round", fx_parse("s16.15", &p) == 0 && p.sgn && p.w == 16 && p.f == 15 && p.ovf == FX_SAT && p.rnd == FX_ROUND);
    CHECK("parse: 'u12.0:wrap:conv' and format round trip", fx_parse("u12.0:wrap:conv", &p) == 0 && !p.sgn && p.ovf == FX_WRAP && p.rnd == FX_CONV &&
          fx_format(&p, buf, sizeof(buf)) > 0 && !strcmp(buf, "u12.0:wrap:conv"));
    CHECK("parse: rejects 'x8.0', 's8', 's8.0:foo', 's99.0'", fx_parse("x8.0", &p) && fx_parse("s8", &p) && fx_parse("s8.0:foo", &p) && fx_parse("s99.0", &p));
    double r[3] = { 1, -1, 1 }, qq[3] = { 1, -1, 1 };
    CHECK("sqnr: identical -> +inf", isinf(fx_sqnr_db(r, qq, 3)));
}

static double fft_sqnr(int n, int dw, int tw, double rms, uint64_t seed, int *ovf) {
    int32_t *re = (int32_t *)malloc(sizeof(int32_t) * 2 * n), *im = re + n;
    double *fr = (double *)malloc(sizeof(double) * 6 * n), *fi = fr + n, *a = fi + n, *b = a + 2 * n;
    FxFmt f = fx_fmt(dw, dw - 1, 1, FX_CONV, FX_SAT);
    Em3dRng g = { seed };
    for (int i = 0; i < n; i++) {
        double u, v; em3d_rng_gauss2(&g, &u, &v);
        re[i] = (int32_t)fx_from_double(rms * u, &f, NULL); im[i] = (int32_t)fx_from_double(rms * v, &f, NULL);
        fr[i] = fx_to_double(re[i], &f); fi[i] = fx_to_double(im[i], &f);
    }
    *ovf = fxb_fft(re, im, n, dw, tw, 0);
    nr_fft_pow2(fr, fi, n, 0);
    for (int i = 0; i < n; i++) { a[2 * i] = fr[i] / n; a[2 * i + 1] = fi[i] / n; b[2 * i] = fx_to_double(re[i], &f); b[2 * i + 1] = fx_to_double(im[i], &f); }
    double s = fx_sqnr_db(a, b, 2 * n);
    free(re); free(fr);
    return s;
}

static void test_fft(void) {
    int ovf;
    double s16 = fft_sqnr(256, 16, 16, 0.25, 1, &ovf);
    int o12; double s12 = fft_sqnr(256, 12, 16, 0.25, 1, &o12);
    printf("    FFT 256: SQNR 16-bit %.1f dB, 12-bit %.1f dB\n", s16, s12);
    CHECK("fft: 256-pt, 16-bit data/twiddles, Gaussian rms 0.25 -> SQNR > 45 dB vs double FFT/N, no saturation", s16 > 45.0 && ovf == 0);
    CHECK("fft: 4 fewer data bits cost ~24 dB SQNR (18..30 dB)", s16 - s12 > 18.0 && s16 - s12 < 30.0);
    int32_t re[64] = { 0 }, im[64] = { 0 };
    for (int i = 0; i < 64; i++) { re[i] = (int32_t)lround(16000 * cos(2 * PI * 5 * i / 64)); im[i] = (int32_t)lround(16000 * sin(2 * PI * 5 * i / 64)); }
    fxb_fft(re, im, 64, 16, 16, 0);
    int pk = 0; for (int i = 1; i < 64; i++) if (abs(re[i]) + abs(im[i]) > abs(re[pk]) + abs(im[pk])) pk = i;
    CHECK("fft: complex tone at bin 5 -> natural-order peak at 5 with amplitude ~A (16000 ± 8)", pk == 5 && abs(re[5] - 16000) <= 8 && abs(im[5]) <= 8);
    for (int i = 0; i < 64; i++) { re[i] = i == 0 ? 32767 : 0; im[i] = 0; }
    fxb_fft(re, im, 64, 16, 16, 1);
    int flat = 1; for (int i = 0; i < 64; i++) flat &= abs(re[i] - 512) <= 1 && im[i] == 0;
    CHECK("fft: impulse 32767 -> flat 32767/64 = 512 (±1) on every bin (inverse twiddles)", flat);
    CHECK("fft: rejects non power-of-two size", fxb_fft(re, im, 48, 16, 16, 0) == -1);
    int32_t wr[8], wi[8];
    fxb_fft_twiddles(16, 16, wr, wi);
    CHECK("fft: twiddle ROM W_16^0 = 32767 (saturated 1.0), W_16^4 = -j·32768 -> (0, -32768)", wr[0] == 32767 && wi[0] == 0 && wr[4] == 0 && wi[4] == -32768);
}

static void test_cnu_cordic_llr(void) {
    int32_t in[6] = { 5, -3, 12, -31, 7, 2 }, out[6];
    fxb_cnu_minsum(in, 6, 1, 6, out);
    /* 符号积: (-)(-) = +; min1 = 2 (idx 5), min2 = 3 */
    const int32_t exp_[6] = { 1, -1, 1, -1, 1, 2 };
    int ok = 1; for (int i = 0; i < 6; i++) ok &= out[i] == exp_[i];
    CHECK("cnu: offset min-sum on a 6-edge check (min1/min2, extrinsic sign, offset 1)", ok);
    int32_t sat_in[3] = { -32, -32, 40 }, so[3];
    fxb_cnu_minsum(sat_in, 3, 0, 6, so);
    CHECK("cnu: |-32| and 40 clamp to 31 before min (q = 6)", so[0] == -31 && so[2] == 31);
    const int n = 4096;
    int32_t *c = (int32_t *)malloc(sizeof(int32_t) * 2 * n), *s = c + n;
    fxb_cordic_nco(0x12345678u, 0x01000193u, n, 16, 16, c, s);
    double e = 0;
    for (int i = 0; i < n; i++) {
        double ph = 2 * PI * (double)(uint32_t)(0x12345678u + (uint32_t)i * 0x01000193u) / 4294967296.0;
        e = fmax(e, fmax(fabs(c[i] / 16384.0 - cos(ph)), fabs(s[i] / 16384.0 - sin(ph))));
    }
    printf("    CORDIC 16 iterations, s16.14: max |error| %.2f LSB\n", e * 16384);
    CHECK("cordic: 16 iterations, s16.14 output, |error| < 2 LSB over 4096 phases", e * 16384 < 2.0);
    fxb_cordic_nco(0, 0x40000000u, 4, 16, 16, c, s);
    CHECK("cordic: quadrant phases 0, π/2, π, 3π/2 -> (1,0), (0,1), (-1,0), (0,-1) within 2 LSB",
          abs(c[0] - 16384) <= 2 && abs(s[0]) <= 2 && abs(c[1]) <= 2 && abs(s[1] - 16384) <= 2 && abs(c[2] + 16384) <= 2 && abs(s[3] + 16384) <= 2);
    free(c);
    /* LLR: 与 double max-log 比较 */
    FxFmt fi = fx_fmt(16, 12, 1, FX_ROUND, FX_SAT);
    const double a = 1 / sqrt(10.0);
    const int32_t ar = (int32_t)fx_from_double(a, &fi, NULL);
    const double lv[4] = { -3, -1, 1, 3 };
    double emax = 0; int sign_ok = 1;
    Em3dRng g = { 9 };
    for (int t = 0; t < 2000; t++) {
        uint64_t b = em3d_rng_u64(&g); double u, v; em3d_rng_gauss2(&g, &u, &v);
        double y[2] = { lv[b & 3] * a + 0.05 * u, lv[(b >> 2) & 3] * a + 0.05 * v };
        int32_t yi = (int32_t)fx_from_double(y[0], &fi, NULL), yq = (int32_t)fx_from_double(y[1], &fi, NULL), l[4];
        fxb_llr_demod(&yi, &yq, 1, 4, ar, 1, 20, 16, l);
        double yd[2] = { fx_to_double(yi, &fi), fx_to_double(yq, &fi) }, ad = fx_to_double(ar, &fi);
        for (int k = 0; k < 2; k++) {
            /* 精确 max-log: min_{b=1} d² - min_{b=0} d², 星座点 ±ad, ±3ad */
            double best0 = 1e9, best1 = 1e9, bestA0 = 1e9, bestA1 = 1e9;
            for (int m = 0; m < 4; m++) {
                double sv = lv[m] * ad, d2 = (yd[k] - sv) * (yd[k] - sv);
                if (sv > 0) best0 = fmin(best0, d2); else best1 = fmin(best1, d2);
                if (fabs(lv[m]) == 1) bestA0 = fmin(bestA0, d2); else bestA1 = fmin(bestA1, d2);
            }
            double ls = (best1 - best0) * 256.0, la = (bestA1 - bestA0) * 256.0;   /* 度量 .24 -> >>20 = ×2^4 ... */
            ls = (best1 - best0) * 16.0; la = (bestA1 - bestA0) * 16.0;           /* 2^24 / 2^20 = 16 */
            emax = fmax(emax, fmax(fabs(l[k] - ls), fabs(l[2 + k] - la)));
            /* 发送比特: I 轴 lv 索引 m: m >= 2 -> b0 = 0; |lv| = 1 -> b2 = 0 */
            int m = k == 0 ? (int)(b & 3) : (int)((b >> 2) & 3);
            sign_ok &= ((l[k] > 0) == (m >= 2)) && ((l[2 + k] > 0) == (m == 1 || m == 2));
        }
    }
    CHECK("llr: 16QAM fixed-point LLR equals double max-log on the quantised input within 1 LSB", emax <= 1.0);
    CHECK("llr: at 26 dB the LLR signs reproduce all 38.211 Gray bits (b0/b1 sign, b2/b3 amplitude)", sign_ok);
    int32_t yi = 1000, yq = -1000, l2[2];
    fxb_llr_demod(&yi, &yq, 1, 2, 2896, 1, 16, 8, l2);
    CHECK("llr: QPSK LLR = 4·a·y scaled, saturates to ±127 at 8 bits", l2[0] == 127 && l2[1] == -127);
}

static void test_mmse_cic(void) {
    FxFmt f = fx_fmt(16, 12, 1, FX_ROUND, FX_SAT);
    Em3dRng g = { 77 };
    double emax = 0; int fails = 0;
    for (int t = 0; t < 500; t++) {
        int32_t h[8], y[4], x[4];
        double hd[8], yd[4];
        for (int k = 0; k < 8; k++) { double u, v; em3d_rng_gauss2(&g, &u, &v); h[k] = (int32_t)fx_from_double(0.7 * u, &f, NULL); hd[k] = fx_to_double(h[k], &f); (void)v; }
        for (int k = 0; k < 4; k++) { double u, v; em3d_rng_gauss2(&g, &u, &v); y[k] = (int32_t)fx_from_double(0.7 * u, &f, NULL); yd[k] = fx_to_double(y[k], &f); (void)v; }
        int32_t s2 = (int32_t)fx_from_double(0.1, &f, NULL); double s2d = fx_to_double(s2, &f);
        if (fxb_mmse2x2(h, y, s2, x)) { fails++; continue; }
        /* double 参考: (H^H H + σ² I)^-1 H^H y */
        double g00 = s2d, g11 = s2d, g01r = 0, g01i = 0, z[4] = { 0 };
        for (int r = 0; r < 2; r++) {
            double ar_ = hd[4 * r], ai = hd[4 * r + 1], br = hd[4 * r + 2], bi = hd[4 * r + 3];
            g00 += ar_ * ar_ + ai * ai; g11 += br * br + bi * bi; g01r += ar_ * br + ai * bi; g01i += ar_ * bi - ai * br;
            z[0] += ar_ * yd[2 * r] + ai * yd[2 * r + 1]; z[1] += ar_ * yd[2 * r + 1] - ai * yd[2 * r];
            z[2] += br * yd[2 * r] + bi * yd[2 * r + 1]; z[3] += br * yd[2 * r + 1] - bi * yd[2 * r];
        }
        double det = g00 * g11 - g01r * g01r - g01i * g01i;
        double xr0 = (g11 * z[0] - (g01r * z[2] - g01i * z[3])) / det, xi0 = (g11 * z[1] - (g01r * z[3] + g01i * z[2])) / det;
        double xr1 = (g00 * z[2] - (g01r * z[0] + g01i * z[1])) / det, xi1 = (g00 * z[3] - (g01r * z[1] - g01i * z[0])) / det;
        double ref[4] = { xr0, xi0, xr1, xi1 };
        for (int k = 0; k < 4; k++) if (fabs(ref[k]) < 7.9) emax = fmax(emax, fabs(fx_to_double(x[k], &f) - ref[k]));
    }
    printf("    MMSE 2x2: max |x_fx - x_double| = %.2e (LSB = %.2e)\n", emax, 1.0 / 4096);
    CHECK("mmse2x2: bit-true output within 2 LSB (s16.12) of the double MMSE on the same quantised inputs", fails == 0 && emax <= 2.0 / 4096);
    int32_t hz[8] = { 0 }, yz[4] = { 0 }, xz[4];
    CHECK("mmse2x2: H = 0 and σ² = 0 -> singular, returns -1", fxb_mmse2x2(hz, yz, 0, xz) == -1);
    /* CIC: 与级联 boxcar (长度 R) N 次卷积后抽取逐整数相等 */
    const int n = 1024, R = 4, N = 3;
    int32_t *x = (int32_t *)malloc(sizeof(int32_t) * n);
    int64_t *o = (int64_t *)malloc(sizeof(int64_t) * n), *ref = (int64_t *)malloc(sizeof(int64_t) * n), *tmp = (int64_t *)malloc(sizeof(int64_t) * n);
    for (int i = 0; i < n; i++) x[i] = (int32_t)(em3d_rng_u64(&g) % 65536) - 32768;
    int m = fxb_cic_decim(x, n, N, R, 16, o);
    for (int i = 0; i < n; i++) ref[i] = x[i];
    for (int s = 0; s < N; s++) {
        for (int i = 0; i < n; i++) { int64_t acc = 0; for (int k = 0; k < R && k <= i; k++) acc += ref[i - k]; tmp[i] = acc; }
        memcpy(ref, tmp, sizeof(int64_t) * n);
    }
    int eq = m == n / R;
    for (int j = 0; j < m; j++) eq &= o[j] == ref[j * R + R - 1];
    CHECK("cic: N = 3, R = 4, full-scale input: wrapped integrators reproduce boxcar^N exactly (Hogenauer)", eq);
    for (int i = 0; i < n; i++) x[i] = 32767;
    m = fxb_cic_decim(x, n, N, R, 16, o);
    CHECK("cic: DC gain R^N = 64 at steady state (32767·64)", o[m - 1] == 32767LL * 64);
    free(x); free(o); free(ref); free(tmp);
}

static void test_tables_vectors(void) {
    CHECK("table: 8 modules, lookup by name, out of range -> NULL",
          fxb_module_count() == 8 && fxb_module_find("cic") == 5 && fxb_module_find("nope") == -1 && !fxb_module_info(8) && fxb_module_info(0)->fmt_in);
    FxbBudget b[8];
    int nb = fxb_budget(273, 30, 2, 8, 500.0, b, 8);
    printf("    budget 273 PRB / 30 kHz / 2 layers @500 MHz: FFT util %.2f, CNU util %.2f, MMSE util %.2f\n", b[0].util, b[1].util, b[4].util);
    CHECK("budget: 273 PRB -> 4096-pt FFT (latency 4095 + 12), 28 FFTs per slot", nb == 8 && b[0].latency_cycles == 4107 && b[0].calls == 28);
    CHECK("budget: utilisation > 1 flags the CNU array as needing parallelism at 500 MHz", b[1].util > 1.0 && b[0].util < 1.0);
    CHECK("budget: rejects bad args / small cap", fxb_budget(0, 30, 1, 8, 500, b, 8) < 0 && fxb_budget(10, 30, 1, 8, 500, b, 4) < 0);
    char d[512], p[600];
    {   /* 每进程独立子目录: 不污染仓库根目录, test/tsan/asan 并行跑也互不覆盖 */
        char sub[64]; snprintf(sub, sizeof(sub), "em3d_fxp_%ld", (long)getpid());
        test_tmp_path(d, sizeof(d), sub);
        MKDIR_ONE(d);
    }
    snprintf(p, sizeof(p), "%s/fxp_rt.vec", d);
    const int64_t data[6] = { -1, 32767, -32768, 0, 5, -5 };
    FxFmt f = fx_fmt(16, 15, 1, FX_CONV, FX_SAT), rf;
    int fields = 0;
    int64_t back[6];
    CHECK("vec: write 3 rows x 2 fields", fx_vec_write(p, "unit", 2, 3, data, &f, "k=v") == 0);
    int rows = fx_vec_read(p, &fields, back, 6, &rf);
    CHECK("vec: read back rows/fields/fmt and sign-extended values", rows == 3 && fields == 2 && rf.w == 16 && rf.f == 15 && memcmp(back, data, sizeof(data)) == 0);
    FILE *fp = fopen(p, "r"); char l1[256] = "", l2[64] = "";
    if (fp) { if (!fgets(l1, sizeof(l1), fp) || !fgets(l2, sizeof(l2), fp)) l1[0] = 0; fclose(fp); }
    CHECK("vec: '//' header + 4-digit two's-complement hex words ($readmemh compatible)",
          !strncmp(l1, "// em3d-vec v1 module=unit fields=2 rows=3 fmt=s16.15:sat:conv k=v", 66) && !strcmp(l2, "ffff 7fff\n"));
    static const char *const mods[8] = { "fft", "cnu", "cordic", "llr", "mmse2x2", "cic", "crc", "scrambler" };
    int all = 1;
    for (int i = 0; i < 8; i++) all &= fxb_export_vectors(mods[i], d, 64, 5) == 0;
    CHECK("vec: export in/out vectors for all 8 modules", all && fxb_export_vectors("nope", d, 64, 5) != 0);
    int64_t *vi = (int64_t *)malloc(sizeof(int64_t) * 256), *vo = (int64_t *)malloc(sizeof(int64_t) * 256);
    snprintf(p, sizeof(p), "%s/fft_in.vec", d); int r1 = fx_vec_read(p, &fields, vi, 256, &rf);
    snprintf(p, sizeof(p), "%s/fft_out.vec", d); int r2 = fx_vec_read(p, &fields, vo, 256, &rf);
    int32_t re[64], im[64];
    for (int i = 0; i < 64; i++) { re[i] = (int32_t)vi[2 * i]; im[i] = (int32_t)vi[2 * i + 1]; }
    fxb_fft(re, im, 64, 16, 16, 0);
    int same = r1 == 64 && r2 == 64;
    for (int i = 0; i < 64; i++) same &= re[i] == vo[2 * i] && im[i] == vo[2 * i + 1];
    CHECK("vec: FFT out.vec == bit-true model re-run on in.vec", same);
    snprintf(p, sizeof(p), "%s/crc_in.vec", d); r1 = fx_vec_read(p, &fields, vi, 256, &rf);
    snprintf(p, sizeof(p), "%s/crc_out.vec", d); r2 = fx_vec_read(p, &fields, vo, 256, &rf);
    uint8_t bits[64]; for (int i = 0; i < 64; i++) bits[i] = (uint8_t)vi[i];
    CHECK("vec: CRC vector = nr_crc24a of the exported bits", r1 == 64 && r2 == 1 && (uint32_t)vo[0] == nr_crc24a(bits, 64));
    free(vi); free(vo);
}

int main(void) {
    printf("== test_fxp ==\n");
    test_core();
    test_fft();
    test_cnu_cordic_llr();
    test_mmse_cic();
    test_tables_vectors();
    TEST_SUMMARY("test_fxp");
}
