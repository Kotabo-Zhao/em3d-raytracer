/* test_chan38901.c — TR 38.901 信道与传播模型的条款不变量测试 */
#include "test_harness.h"
#include "em3d/chan38901.h"
#include "em3d/channel.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static double bessel_j0(double x) {   /* 级数 (|x| < 25 足够), 测试自带, 不依赖 libm 的 j0 */
    double s = 0, t = 1, q = x * x / 4.0;
    for (int k = 0; k < 120; k++) { s += t; t *= -q / ((k + 1.0) * (k + 1.0)); }
    return s;
}

static void test_tdl(void) {
    double tau[24], pw[24]; int los[24];
    int ok = 1;
    static const int nt[5] = { 23, 23, 24, 14, 15 };
    for (int m = 0; m < 5; m++) {
        int n = c38_tdl_taps((C38TdlModel)m, 100.0, NAN, tau, pw, los);
        double s = 0, mu = 0, m2 = 0;
        for (int i = 0; i < n; i++) { s += pw[i]; mu += pw[i] * tau[i]; m2 += pw[i] * tau[i] * tau[i]; }
        double ds = sqrt(m2 - mu * mu);
        if (n != nt[m] || fabs(s - 1.0) > 1e-12 || fabs(ds - 100.0) > 1.0) ok = 0;
    }
    CHECK("tdl: A..E tap counts (23/23/24/14/15), unit power, rms DS = DS within 1%", ok);
    c38_tdl_taps(C38_TDL_D, 30.0, NAN, tau, pw, los);
    CHECK("tdl-d: first tap is the LOS (Rician) component at delay 0", los[0] && !los[1] && tau[0] == 0.0 && tau[1] == 0.0);
    c38_tdl_taps(C38_TDL_D, 30.0, 6.0, tau, pw, los);
    double nl = 0; for (int i = 1; i < 14; i++) nl += pw[i];
    CHECK("tdl-d: §7.7.6 K-factor rescaling to 6 dB", fabs(10.0 * log10(pw[0] / nl) - 6.0) < 1e-9);
    CHECK("tdl: invalid model rejected", c38_tdl_taps((C38TdlModel)7, 1, NAN, tau, pw, los) < 0);
}

static void test_fading_acf(void) {
    /* 验收: 时变衰落自相关与 J0(2π f_D τ) 偏差 < 0.05 (集合 + 时间平均) */
    const double fd = 100.0, dt = 0.25e-3;
    const int n_lag = 40, n_real = 300, n_t = 64;
    double acc_re[40] = { 0 }, acc_p = 0;
    C38TdlFading *f = (C38TdlFading *)malloc(sizeof(C38TdlFading));
    for (int r = 0; r < n_real; r++) {
        c38_tdl_fading_init(f, C38_TDL_A, 100.0, NAN, fd, 32, 0, 1000 + r);
        f->n_taps = 1; f->pw[0] = 1.0;   /* 只看一个 Rayleigh 径 */
        for (int t0 = 0; t0 < n_t; t0++) {
            double g0r, g0i;
            c38_tdl_fading_eval(f, t0 * 3e-3, &g0r, &g0i);
            acc_p += g0r * g0r + g0i * g0i;
            for (int l = 0; l < n_lag; l++) {
                double gr, gi;
                c38_tdl_fading_eval(f, t0 * 3e-3 + l * dt, &gr, &gi);
                acc_re[l] += g0r * gr + g0i * gi;
            }
        }
    }
    double worst = 0;
    for (int l = 0; l < n_lag; l++) {
        double rho = acc_re[l] / acc_p, j = bessel_j0(2.0 * 3.14159265358979 * fd * l * dt);
        if (fabs(rho - j) > worst) worst = fabs(rho - j);
    }
    printf("    max |rho - J0| over 0..%.1f ms = %.4f\n", n_lag * dt * 1e3, worst);
    CHECK("fading: autocorrelation within 0.05 of J0(2π f_D τ) (300 realizations, ~3 zero crossings)", worst < 0.05);
    c38_tdl_fading_init(f, C38_TDL_D, 30.0, NAN, fd, 16, 60.0, 7);
    double g1r[24], g1i[24], g2r[24], g2i[24];
    c38_tdl_fading_eval(f, 0.0, g1r, g1i); c38_tdl_fading_eval(f, 1e-3, g2r, g2i);
    double dph = atan2(g1r[0] * g2i[0] - g1i[0] * g2r[0], g1r[0] * g2r[0] + g1i[0] * g2i[0]);
    CHECK("fading: LOS tap has constant |g| and Doppler phase 2π f_D cos(60°) Δt",
          fabs(hypot(g1r[0], g1i[0]) - hypot(g2r[0], g2i[0])) < 1e-12 && fabs(dph - 2.0 * 3.14159265358979 * fd * 0.5 * 1e-3) < 1e-9);
    float hr[64], hi[64];
    c38_tdl_fading_cfr(f, 0.0, 64, 30e3, hr, hi);
    double sr = 0, si = 0; for (int i = 0; i < f->n_taps; i++) { sr += g1r[i]; si += g1i[i]; }
    /* 子载波 n_sc/2 (f = 0) 处 H = Σ g_i */
    CHECK("fading: CFR at f = 0 equals the sum of tap gains", fabs(hr[32] - sr) < 1e-5 && fabs(hi[32] - si) < 1e-5);
    free(f);
}

static void test_antenna(void) {
    CHECK("antenna: Table 7.3-1 boresight 8 dBi, 65° -> -4 dBi, back lobe 8-30 dBi",
          fabs(c38_element_gain_db(90, 0) - 8.0) < 1e-12 && fabs(c38_element_gain_db(90, 65) + 4.0) < 1e-12 &&
          fabs(c38_element_gain_db(90, 180) + 22.0) < 1e-12 && fabs(c38_element_gain_db(25, 0) + 4.0) < 1e-12);
    C38Array a; c38_array_default(&a);
    a.rows = 2; a.cols = 4; a.n_pol = 2; a.slant_deg = 45; a.pattern = 1;
    double t0, p0, t1, p1, pos[3];
    c38_field(&a, 0, 80, 20, &t0, &p0); c38_field(&a, 1, 80, 20, &t1, &p1);
    CHECK("antenna: ±45° cross-polarized fields are orthogonal, |F|² = element gain",
          fabs(t0 * t1 + p0 * p1) < 1e-12 && fabs(10 * log10(t0 * t0 + p0 * p0) - c38_element_gain_db(80, 20)) < 1e-9);
    c38_elem_pos(&a, 2 * (1 * 4 + 3) + 1, pos);
    CHECK("antenna: UPA element (m=1, n=3) at (0, 1.5, 0.5) λ, both polarizations co-located",
          c38_array_n(&a) == 16 && fabs(pos[0]) < 1e-12 && fabs(pos[1] - 1.5) < 1e-12 && fabs(pos[2] - 0.5) < 1e-12);
}

static void test_cdl(void) {
    C38Cdl *c = (C38Cdl *)malloc(sizeof(C38Cdl));
    int ok = 1;
    static const int nr[5] = { 23 * 20, 23 * 20, 24 * 20, 1 + 13 * 20, 1 + 14 * 20 };
    for (int m = 0; m < 5; m++) {
        if (c38_cdl_init(c, (C38CdlModel)m, 100, NAN, 3.5, 0, 0, NULL, NULL, 1) || c->n_rays != nr[m]) ok = 0;
        double s = 0; for (int r = 0; r < c->n_rays; r++) s += c->ray[r].pw;
        if (fabs(s - 1.0) > 1e-12) ok = 0;
    }
    CHECK("cdl: A..E ray counts (20 rays per NLOS cluster + 1 LOS ray for D/E), unit power", ok);
    c38_cdl_init(c, C38_CDL_B, 100, NAN, 3.5, 0, 0, NULL, NULL, 3);
    double mean = 0; for (int r = 80; r < 100; r++) mean += c->ray[r].aoa;   /* 簇 4: AoA = -88.0°, c_ASA = 22 */
    CHECK("cdl-b: ray AoAs of cluster 4 are centred on the table AoA with c_ASA offsets",
          c->ray[80].cluster == 4 && fabs(mean / 20 - (-88.0)) < 1e-9 && fabs(c->ray[80].aoa - (-88.0 + 22 * 0.0447)) < 1e-9);
    /* 全向垂直极化 1x1: E|H(f)|^2 = 1 */
    double p = 0; int n = 0;
    float h[2 * 64];
    for (int sd = 0; sd < 200; sd++) {
        c38_cdl_init(c, C38_CDL_C, 300, NAN, 3.5, 0, 0, NULL, NULL, 100 + sd);
        c38_cdl_cfr(c, 0, 64, 1.5e6, h);
        for (int k = 0; k < 64; k++) { p += h[2 * k] * h[2 * k] + h[2 * k + 1] * h[2 * k + 1]; n++; }
    }
    CHECK("cdl-c: omni V-pol 1x1 average |H(f)|² = 1 within 0.05", fabs(p / n - 1.0) < 0.05);
    /* LOS 射线多普勒: φ_AoA(CDL-D LOS) = -180°, θ_ZoA = 81.5°, UE 朝 0° 运动 -> 频移 -v/λ */
    c38_cdl_init(c, C38_CDL_D, 30, NAN, 3.5, 36, 0, NULL, NULL, 5);
    double r0, i0, r1, i1;
    c38_cdl_ray_coeff(c, 0, 0, 0, 0, &r0, &i0); c38_cdl_ray_coeff(c, 0, 0, 0, 1e-4, &r1, &i1);
    double dph = atan2(r0 * i1 - i0 * r1, r0 * r1 + i0 * i1), want = -2 * 3.14159265358979 * 10.0 * sin(81.5 * 3.14159265358979 / 180) * 1e-4 * 3.5e9 / 299792458.0;
    CHECK("cdl-d: LOS ray Doppler phase = 2π (r̂·v) t / λ", c->ray[0].los && fabs(dph - want) < 1e-9);
    free(c);
}

static void test_pathloss(void) {
    C38Link l;
    c38_link_default(C38_UMA, 3.5, &l);
    double dbp = c38_breakpoint_m(C38_UMA, &l);
    CHECK("pathloss: UMa d'_BP = 4 (h_BS-1)(h_UT-1) f_c / c", fabs(dbp - 4 * 24 * 0.5 * 3.5e9 / 299792458.0) < 1e-9);
    CHECK("pathloss: UMa LOS continuous at the breakpoint (PL1 = PL2)",
          fabs(c38_pathloss_db(C38_UMA, &l, dbp - 1e-6, 1) - c38_pathloss_db(C38_UMA, &l, dbp + 1e-6, 1)) < 1e-4);
    c38_link_default(C38_UMI, 28, &l);
    dbp = c38_breakpoint_m(C38_UMI, &l);
    CHECK("pathloss: UMi LOS continuous at the breakpoint",
          fabs(c38_pathloss_db(C38_UMI, &l, dbp - 1e-6, 1) - c38_pathloss_db(C38_UMI, &l, dbp + 1e-6, 1)) < 1e-4);
    c38_link_default(C38_RMA, 0.7, &l);
    dbp = c38_breakpoint_m(C38_RMA, &l);
    CHECK("pathloss: RMa LOS continuous at d_BP = 2π h_BS h_UT f_c / c",
          fabs(c38_pathloss_db(C38_RMA, &l, dbp - 1e-6, 1) - c38_pathloss_db(C38_RMA, &l, dbp + 1e-6, 1)) < 1e-4);
    int ok = 1;
    for (int s = 0; s < C38_SCEN_COUNT; s++) {
        c38_link_default((C38Scenario)s, 3.5, &l);
        for (double d = 10; d < 2000; d *= 1.7)
            if (!(c38_pathloss_db((C38Scenario)s, &l, d, 0) >= c38_pathloss_db((C38Scenario)s, &l, d, 1))) ok = 0;
    }
    CHECK("pathloss: NLOS >= LOS for every scenario and distance", ok);
    c38_link_default(C38_UMA, 2.0, &l);
    CHECK("pathloss: UMa NLOS 2 GHz, 500 m = 13.54 + 39.08 log10(d3D) + 20 log10(2)",
          fabs(c38_pathloss_db(C38_UMA, &l, 500, 0) - (13.54 + 39.08 * log10(sqrt(500.0 * 500 + 23.5 * 23.5)) + 20 * log10(2.0))) < 1e-9);
    CHECK("los prob: 1 below 18 m (UMa/UMi), 10 m (RMa); UMi 100 m = 18/d + e^(-d/36)(1 - 18/d)",
          c38_los_prob(C38_UMA, 17, 1.5) == 1.0 && c38_los_prob(C38_RMA, 10, 1.5) == 1.0 &&
          fabs(c38_los_prob(C38_UMI, 100, 1.5) - (0.18 + exp(-100.0 / 36) * 0.82)) < 1e-12);
    CHECK("los prob: UMa grows with h_UT above 13 m (C'(h_UT))", c38_los_prob(C38_UMA, 100, 22) > c38_los_prob(C38_UMA, 100, 1.5));
    double sg;
    double lo = c38_o2i_loss_db(0, 3.5, 10, &sg);
    CHECK("o2i: low-loss model at 3.5 GHz, 10 m indoor = 12.70 + 5 dB, σ = 4.4",
          fabs(lo - (5 - 10 * log10(0.3 * pow(10, -0.27) + 0.7 * pow(10, -1.9)) + 5)) < 1e-9 && sg == 4.4);
    CHECK("o2i: high-loss > low-loss, car = 9 dB σ 5",
          c38_o2i_loss_db(1, 3.5, 10, NULL) > lo && c38_o2i_loss_db(2, 3.5, 0, &sg) == 9.0 && sg == 5.0);
}

static void test_pathlist(void) {
    const char *names[10] = { "tdl-a", "tdl-b", "tdl-c", "tdl-d", "tdl-e", "cdl-a", "cdl-b", "cdl-c", "cdl-d", "cdl-e" };
    static const int np[10] = { 23, 23, 24, 14, 15, 23, 23, 24, 14, 15 };
    PathList *a = (PathList *)malloc(sizeof(PathList)), *b = (PathList *)malloc(sizeof(PathList));
    int ok = 1;
    for (int i = 0; i < 10; i++) {
        if (c38_make_pathlist(names[i], 300, 3.5, 9, a) || a->n != np[i]) ok = 0;
        c38_make_pathlist(names[i], 300, 3.5, 9, b);
        if (memcmp(a, b, sizeof(PathList))) ok = 0;
    }
    CHECK("pathlist: all 10 TDL/CDL names build deterministic PathLists with one path per tap/cluster", ok);
    ChanStats st;
    c38_make_pathlist("tdl-d", 300, 3.5, 9, a);
    chan_stats(a, &st);
    CHECK("pathlist: tdl-d snapshot is LOS-dominated (has_los, K > 0 dB)", st.has_los && st.k_factor_db > 0);
    CHECK("pathlist: unknown name rejected", c38_make_pathlist("tdl-f", 300, 3.5, 1, a) < 0 && !c38_known_model("tdl_a"));
    free(a); free(b);
}

int main(void) {
    printf("=== test_chan38901: TR 38.901 TDL/CDL/fading/antenna/pathloss/LOS/O2I ===\n");
    test_tdl();
    test_fading_acf();
    test_antenna();
    test_cdl();
    test_pathloss();
    test_pathlist();
    TEST_SUMMARY("test_chan38901");
}
