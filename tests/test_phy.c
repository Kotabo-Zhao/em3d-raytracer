/* 物理层 BER 仿真自检: 理论公式 / 蒙特卡洛 / 多径 OFDM 链路。
   构建:
   export PATH="/c/msys64/ucrt64/bin:$PATH"
   gcc -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -Isrc3 -DUNICODE -D_UNICODE \
       tests/test_phy.c src3/phy.c src3/rt3.c src3/scene.c src3/channel.c \
       -o test_phy.exe -lgdi32 -luser32 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "phy.h"

static int fails = 0;
static void chk(const char *name, int ok, const char *detail) {
    printf("[%s] %-40s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) fails++;
}

static int is_nan(float x) { return !(x == x); }

static double rel_err(double a, double b) {
    double d = fabs(b);
    return d > 0.0 ? fabs(a - b) / d : fabs(a);
}

/* ---- 手工 PathList: p 线性功率, tau 绝对时延 ns ---- */
static PathList mk_list(int n) {
    PathList pl;
    memset(&pl, 0, sizeof pl);
    pl.p = (PathRec *)calloc((size_t)n, sizeof(PathRec));
    pl.n = pl.cap = n;
    return pl;
}

static void set_path(PathList *pl, int i, double p, double tau_ns, double phs) {
    PathRec *q = &pl->p[i];
    q->amp_db    = (float)(10.0 * log10(p));
    q->tau_ns    = (float)tau_ns;
    q->len_m     = (float)(tau_ns * 1e-9 * C0);
    q->phase_rad = (float)phs;
    q->aoa_az = q->aoa_el = 0.0f;
}

/* ================= 参考积分: 自适应 Simpson ================= */
/* 用公开的 AWGN 公式做独立数值积分, 交叉核对 Rayleigh M-QAM 的闭式结果。
   被积函数 Q(sqrt(A*x)) 在 x=0 处有 sqrt 型无穷导数, 直接分段 Simpson 收敛
   很慢 (旧版 h=5e-5 仍有 ~2e-4 相对误差)。代换 x=t^2:
       ∫_0^∞ f(x) e^-x dx = ∫_0^∞ 2t f(t^2) e^{-t^2} dt
   被积函数 ~ 2t*(0.5 - c t) 在 t=0 处光滑, 自适应 Simpson 快速收敛到 1e-12。 */
static double awgn_d(int mod, double g) {
    int k = mod == MOD_BPSK ? 1 : mod == MOD_QPSK ? 2 :
            mod == MOD_16QAM ? 4 : mod == MOD_64QAM ? 6 : 8;
    /* BPSK/QPSK: Q(sqrt(2g)) = 0.5*erfc(sqrt(g)) */
    if (k <= 2) return 0.5 * erfc(sqrt(g));
    /* M-QAM: c*Q(sqrt(A g)), A = 3k/(M-1) */
    double m = (double)(1 << k);
    double A = 3.0 * (double)k / (m - 1.0);
    return (4.0 / (double)k) * (1.0 - 1.0 / sqrt(m)) *
           0.5 * erfc(sqrt(A * g) / sqrt(2.0));
}

static double simp_f(int mod, double g, double t) {
    return 2.0 * t * awgn_d(mod, g * t * t) * exp(-t * t);
}

/* 复合 Simpson (偶数子区间), n 为子区间数 */
static double simp_seg(int mod, double g, double a, double b, int n) {
    double h = (b - a) / (double)n, s = simp_f(mod, g, a) + simp_f(mod, g, b);
    for (int i = 1; i < n; i++)
        s += (i & 1 ? 4.0 : 2.0) * simp_f(mod, g, a + (double)i * h);
    return s * h / 3.0;
}

/* 逐段倍增子区间直到相对变化 < eps */
static double simpson_ref(int mod, double g) {
    /* [0,4] 主瓣, [4,8] 与 [8,40] 尾部 (e^-16 以下可忽略) */
    const double seg[3][2] = { { 0.0, 4.0 }, { 4.0, 8.0 }, { 8.0, 40.0 } };
    double tot = 0.0;
    for (int s = 0; s < 3; s++) {
        int n = 64;
        double prev = simp_seg(mod, g, seg[s][0], seg[s][1], n);
        for (int it = 0; it < 22; it++) {
            n *= 2;
            double cur = simp_seg(mod, g, seg[s][0], seg[s][1], n);
            if (fabs(cur - prev) <= 1e-14 * (1.0 + fabs(cur)) ||
                fabs(cur - prev) <= 1e-13 * (1.0 + fabs(cur))) { prev = cur; break; }
            prev = cur;
        }
        tot += prev;
    }
    return tot;
}

int main(void) {
    char buf[400];

    /* ================= 1. 调制表 ================= */
    int c1 = phy_bits_per_sym(MOD_BPSK) == 1.0f &&
             phy_bits_per_sym(MOD_QPSK) == 2.0f &&
             phy_bits_per_sym(MOD_16QAM) == 4.0f &&
             phy_bits_per_sym(MOD_64QAM) == 6.0f &&
             phy_bits_per_sym(MOD_256QAM) == 8.0f &&
             is_nan(phy_bits_per_sym(MOD_COUNT)) && is_nan(phy_bits_per_sym(-1));
    int c2 = phy_mod_order(MOD_BPSK) == 2 && phy_mod_order(MOD_QPSK) == 4 &&
             phy_mod_order(MOD_16QAM) == 16 && phy_mod_order(MOD_64QAM) == 64 &&
             phy_mod_order(MOD_256QAM) == 256 && phy_mod_order(MOD_COUNT) == 0 &&
             phy_mod_order(-3) == 0;
    int c3 = wcscmp(phy_mod_name(MOD_16QAM), L"16QAM") == 0 &&
             wcscmp(phy_mod_name(MOD_COUNT), L"?") == 0 &&
             wcscmp(phy_mod_name(-1), L"?") == 0;
    snprintf(buf, sizeof buf, "k=1/2/4/6/8, M=2/4/16/64/256, 非法 => NAN/0/L\"?\"");
    chk("调制参数表", c1 && c2 && c3, buf);

    /* ================= 2. Q 函数 ================= */
    int qok = phy_qfunc(0.0f) == 0.5f, qmono = 1;
    double qprev = 2.0;
    for (double x = -5.0; x <= 5.0001; x += 0.1) {
        double ref = 0.5 * erfc(x / sqrt(2.0));
        double got = (double)phy_qfunc((float)x);
        if (fabs(got - ref) > 1e-6 * (1.0 + fabs(ref))) qok = 0;
        if (got > qprev + 1e-7) qmono = 0;
        qprev = got;
    }
    snprintf(buf, sizeof buf, "Q(0)=%.7f, Q(1)=%.7f, Q(10)=%.3e, Q(40)=%.3e",
             (double)phy_qfunc(0.0f), (double)phy_qfunc(1.0f),
             (double)phy_qfunc(10.0f), (double)phy_qfunc(40.0f));
    chk("Q(0)=0.5 / 大 x->0 / 与 erfc 逐点一致 / 单调",
        qok && qmono && phy_qfunc(40.0f) == 0.0f &&
        phy_qfunc(-40.0f) == 1.0f, buf);

    /* ================= 3. AWGN 理论: 参考值与单调性 ================= */
    double b16 = (double)phy_ber_awgn(MOD_16QAM, 10.0f);
    double b64 = (double)phy_ber_awgn(MOD_64QAM, 10.0f);
    double b256 = (double)phy_ber_awgn(MOD_256QAM, 10.0f);
    double bpsk10 = (double)phy_ber_awgn(MOD_BPSK, 10.0f);
    snprintf(buf, sizeof buf, "16QAM@10dB=%.3e, 64QAM=%.3e, 256QAM=%.3e, BPSK=%.3e",
             b16, b64, b256, bpsk10);
    chk("16QAM@10dB ~1e-3 量级",
        b16 > 5e-4 && b16 < 5e-3 && b64 > b16 && b256 > b64 &&
        bpsk10 < 1e-5, buf);

    int mono = 1;
    for (int m = 0; m < MOD_COUNT; m++)
        for (float e = -2.0f; e < 20.0f; e += 0.5f)
            if (!(phy_ber_awgn(m, e) > phy_ber_awgn(m, e + 0.5f) - 1e-12f)) mono = 0;
    int order_ok = 1;
    for (float e = 0.0f; e <= 20.0f; e += 2.0f) {
        float q = phy_ber_awgn(MOD_QPSK, e);
        if (fabs((double)q - (double)phy_ber_awgn(MOD_BPSK, e)) > 1e-9) order_ok = 0;
        if (!(phy_ber_awgn(MOD_16QAM, e) >= q)) order_ok = 0;
        if (!(phy_ber_awgn(MOD_64QAM, e) >= phy_ber_awgn(MOD_16QAM, e))) order_ok = 0;
        if (!(phy_ber_awgn(MOD_256QAM, e) >= phy_ber_awgn(MOD_64QAM, e))) order_ok = 0;
    }
    snprintf(buf, sizeof buf, "BPSK 1e-2@%.1fdB, QPSK==BPSK, 高阶更大, 全曲线单调",
             0.0);
    chk("BER 单调递减 + 阶数越高越大 + QPSK=BPSK(每比特)",
        mono && order_ok, buf);

    /* BPSK/QPSK 精确值抽查: Q(sqrt(2*gb)) */
    int exact_ok = 1;
    for (float e = 0.0f; e <= 12.0f; e += 3.0f) {
        double ref = 0.5 * erfc(sqrt(pow(10.0, (double)e / 10.0)));
        if (fabs((double)phy_ber_awgn(MOD_BPSK, e) - ref) > 1e-7 * (1.0 + ref)) exact_ok = 0;
        if (fabs((double)phy_ber_awgn(MOD_QPSK, e) - ref) > 1e-7 * (1.0 + ref)) exact_ok = 0;
    }
    snprintf(buf, sizeof buf, "Q(sqrt(2*gb)) 手算逐点一致 (0..12 dB)");
    chk("BPSK/QPSK AWGN 公式 = Q(sqrt(2gb))", exact_ok, buf);

    /* 非法输入 */
    int bad = is_nan(phy_ber_awgn(MOD_COUNT, 5.0f)) && is_nan(phy_ber_awgn(-1, 5.0f)) &&
              is_nan(phy_ber_awgn(MOD_BPSK, NAN)) && is_nan(phy_ber_awgn(MOD_BPSK, INFINITY)) &&
              is_nan(phy_ber_rayleigh(MOD_COUNT, 5.0f)) &&
              is_nan(phy_ber_rayleigh(MOD_BPSK, NAN));
    snprintf(buf, sizeof buf, "非法 mod / NAN / INF 均返回 NAN");
    chk("理论接口非法输入", bad, buf);

    /* ================= 4. BPSK AWGN: 理论 vs 蒙特卡洛 ================= */
    {
        struct { float ebn0; int nbits; } pts[] = {
            { 0.0f, 500000 }, { 2.0f, 1000000 }, { 4.0f, 2000000 },
            { 6.0f, 6000000 }, { 8.0f, 40000000 }
        };
        const double tol[] = { 0.05, 0.05, 0.05, 0.05, 0.06 };
        int all_ok = 1;
        for (int i = 0; i < 5; i++) {
            PhyMcCfg c;
            memset(&c, 0, sizeof c);
            c.mod = MOD_BPSK;
            c.nbits = pts[i].nbits;
            c.seed = 2024u + (unsigned)i;
            float mc = phy_ber_mc(&c, pts[i].ebn0);
            double th = (double)phy_ber_awgn(MOD_BPSK, pts[i].ebn0);
            double e = rel_err((double)mc, th);
            snprintf(buf, sizeof buf, "%2.0f dB: MC=%.6e 理论=%.6e 相对误差 %.2f%% (N=%d)",
                     (double)pts[i].ebn0, (double)mc, th, 100.0 * e, pts[i].nbits);
            chk("BPSK AWGN MC vs 理论", e < tol[i], buf);
            if (!(e < tol[i])) all_ok = 0;
        }
        (void)all_ok;
    }

    /* ================= 5. QPSK MC 与 BPSK 同 BER ================= */
    {
        PhyMcCfg cb, cq;
        memset(&cb, 0, sizeof cb); memset(&cq, 0, sizeof cq);
        cb.mod = MOD_BPSK; cb.nbits = 4000000; cb.seed = 77u;
        cq.mod = MOD_QPSK; cq.nbits = 4000000; cq.seed = 77u;
        float b = phy_ber_mc(&cb, 6.0f), q = phy_ber_mc(&cq, 6.0f);
        double th = (double)phy_ber_awgn(MOD_QPSK, 6.0f);
        snprintf(buf, sizeof buf, "QPSK MC=%.6e vs 理论 %.6e (误差 %.2f%%), BPSK MC=%.6e",
                 (double)q, th, 100.0 * rel_err((double)q, th), (double)b);
        chk("QPSK 每比特 BER 与 BPSK 一致",
            rel_err((double)q, th) < 0.05 && fabs(b - q) < 0.15 * th + 2e-6, buf);
    }

    /* ================= 6. 16QAM / 64QAM MC ================= */
    {
        /* 样本量按统计置信选取: 相对标准差 sigma_BER ≈ 1/sqrt(N*p)。
           16QAM@12dB p≈1.39e-4: N=2e7 -> ~2800 个错误, sigma≈1.9%,
           10% 容差 ≈ 5 sigma; 256QAM@20dB p≈5.1e-4: N=8e6 -> ~4000 个错误,
           sigma≈1.6%; 其余点错误数 >1e4, sigma<1%。 */
        struct { int mod; float ebn0; int nbits; } pts[] = {
            { MOD_16QAM, 8.0f, 2000000 }, { MOD_16QAM, 12.0f, 20000000 },
            { MOD_64QAM, 12.0f, 3000000 }, { MOD_256QAM, 20.0f, 8000000 }
        };
        int ok = 1;
        for (int i = 0; i < 4; i++) {
            PhyMcCfg c;
            memset(&c, 0, sizeof c);
            c.mod = pts[i].mod; c.nbits = pts[i].nbits; c.seed = 991u + (unsigned)i;
            float mc = phy_ber_mc(&c, pts[i].ebn0);
            double th = (double)phy_ber_awgn(pts[i].mod, pts[i].ebn0);
            double e = rel_err((double)mc, th);
            snprintf(buf, sizeof buf, "%s @ %.0f dB: MC=%.5e 理论=%.5e 误差 %.2f%%",
                     pts[i].mod == MOD_16QAM ? "16QAM" : pts[i].mod == MOD_64QAM ? "64QAM" : "256QAM",
                     (double)pts[i].ebn0, (double)mc, th, 100.0 * e);
            chk("M-QAM MC vs 理论 (<10%)", e < 0.10, buf);
            if (!(e < 0.10)) ok = 0;
        }
        (void)ok;
    }

    /* ================= 7. Rayleigh 理论 ================= */
    {
        int ok = 1;
        for (float e = 0.0f; e <= 20.0f; e += 5.0f) {
            double g = pow(10.0, (double)e / 10.0);
            double ref = 0.5 * (1.0 - sqrt(g / (1.0 + g)));
            double got = (double)phy_ber_rayleigh(MOD_BPSK, e);
            if (rel_err(got, ref) > 1e-6) ok = 0;
            if (fabs((double)phy_ber_rayleigh(MOD_QPSK, e) - ref) > 1e-7) ok = 0;
        }
        snprintf(buf, sizeof buf, "BPSK/QPSK 0.5(1-sqrt(g/(1+g))) 逐点一致");
        chk("Rayleigh BPSK 精确闭式", ok, buf);
    }
    {
        /* M-QAM 数值积分 vs 独立 Simpson 参考 */
        int ok = 1;
        float es[] = { 0.0f, 6.0f, 10.0f, 15.0f };
        int ms[] = { MOD_16QAM, MOD_64QAM, MOD_256QAM };
        for (int im = 0; im < 3; im++)
            for (int ie = 0; ie < 4; ie++) {
                double g = pow(10.0, (double)es[ie] / 10.0);
                double got = (double)phy_ber_rayleigh(ms[im], es[ie]);
                double ref = simpson_ref(ms[im], g);
                double e = rel_err(got, ref);
                snprintf(buf, sizeof buf, "%s @ %.0f dB: 闭式=%.6e Simpson=%.6e 误差 %.2e",
                         ms[im] == MOD_16QAM ? "16QAM" : ms[im] == MOD_64QAM ? "64QAM" : "256QAM",
                         (double)es[ie], got, ref, e);
                chk("Rayleigh M-QAM 积分精度", e < 1e-3, buf);
                if (!(e < 1e-3)) ok = 0;
            }
        (void)ok;
    }
    {
        /* Rayleigh BPSK MC vs 理论 */
        PhyMcCfg c;
        memset(&c, 0, sizeof c);
        c.mod = MOD_BPSK; c.nbits = 1000000; c.seed = 5150u; c.fading = 1;
        float mc = phy_ber_mc(&c, 10.0f);
        double th = (double)phy_ber_rayleigh(MOD_BPSK, 10.0f);
        double e = rel_err((double)mc, th);
        snprintf(buf, sizeof buf, "10 dB: MC=%.5f 理论=%.5f 误差 %.2f%% (N=1e6)",
                 (double)mc, th, 100.0 * e);
        chk("Rayleigh BPSK MC vs 理论 (<8%)", e < 0.08, buf);

        PhyMcCfg c2;
        memset(&c2, 0, sizeof c2);
        c2.mod = MOD_QPSK; c2.nbits = 1000000; c2.seed = 5151u; c2.fading = 1;
        float mc2 = phy_ber_mc(&c2, 10.0f);
        snprintf(buf, sizeof buf, "QPSK 衰落 MC=%.5f (理论 %.5f)", (double)mc2, th);
        chk("Rayleigh QPSK MC vs 理论 (<8%)", rel_err((double)mc2, th) < 0.08, buf);
    }

    /* ================= 8. 可复现性 ================= */
    {
        PhyMcCfg c;
        memset(&c, 0, sizeof c);
        c.mod = MOD_16QAM; c.nbits = 200000; c.seed = 12345u;
        float a = phy_ber_mc(&c, 10.0f), b = phy_ber_mc(&c, 10.0f);
        c.seed = 54321u;
        float d = phy_ber_mc(&c, 10.0f);
        c.fading = 1;
        float f1 = phy_ber_mc(&c, 10.0f), f2 = phy_ber_mc(&c, 10.0f);
        snprintf(buf, sizeof buf, "同 seed 两次 %.6e/%.6e, 异 seed %.6e, 衰落同 seed 可复现",
                 (double)a, (double)b, (double)d);
        chk("同 seed 逐位可复现, 异 seed 不同",
            a == b && a != d && f1 == f2, buf);

        PhyMcCfg badc = c;
        badc.nbits = 0;
        int e1 = is_nan(phy_ber_mc(&badc, 5.0f));
        badc.nbits = 1000; badc.mod = MOD_COUNT;
        int e2 = is_nan(phy_ber_mc(&badc, 5.0f));
        int e3 = is_nan(phy_ber_mc(NULL, 5.0f));
        PhyMcCfg nan_e = c;
        nan_e.fading = 0;
        int e4 = is_nan(phy_ber_mc(&nan_e, NAN));
        snprintf(buf, sizeof buf, "nbits<=0 / 非法 mod / NULL / NAN Eb/N0 => NAN");
        chk("MC 非法输入", e1 && e2 && e3 && e4, buf);
    }

    /* ================= 9. OFDM 单径无失真 ================= */
    OfdmCfg oc;
    OfdmResult or_;
    {
        memset(&oc, 0, sizeof oc);
        oc.nsc = 64; oc.scs_khz = 15.0f; oc.cp_us = 4.6875f;
        oc.noise_dbm = -90.0f; oc.mod = MOD_BPSK;

        PathList pl = mk_list(1);
        set_path(&pl, 0, 1.0, 500.0, 0.3);
        pl.total_dbm = 0.0f;

        /* 目标 SNR = 4 (6.02 dB): tx_dbm = 10log10(4 * N) */
        double des_snr = 4.0, n_lin = pow(10.0, (double)oc.noise_dbm / 10.0);
        float tx = (float)(10.0 * log10(des_snr * n_lin));
        memset(&or_, 0, sizeof or_);
        int rc = phy_ofdm(&pl, &oc, tx, &or_);

        double hmin = 1e9, hmax = -1e9, mean_h2 = 0.0, sN = 0.0;
        double bernan = 0.0;
        int flat = 1;
        for (int j = 0; j < oc.nsc; j++) {
            if (or_.h_mag[j] < hmin) hmin = (double)or_.h_mag[j];
            if (or_.h_mag[j] > hmax) hmax = (double)or_.h_mag[j];
            mean_h2 += (double)or_.h_mag[j] * (double)or_.h_mag[j];
            sN += (double)or_.snr_db[j];
            bernan += (double)or_.ber_sc[j];
            if (fabs((double)or_.h_mag[j] - 1.0) > 1e-5) flat = 0;
        }
        mean_h2 /= (double)oc.nsc;
        sN /= (double)oc.nsc;
        bernan /= (double)oc.nsc;

        double exp_snr_db = 10.0 * log10(des_snr);
        double exp_ber = (double)phy_ber_awgn(MOD_BPSK, (float)exp_snr_db);
        snprintf(buf, sizeof buf, "rc=%d, |H|∈[%.6f,%.6f], 平均SNR %.4f dB (理论 %.4f), BER %.5e (理论 %.5e)",
                 rc, hmin, hmax, sN, exp_snr_db, bernan, exp_ber);
        chk("单径: H 平坦 / SNR 一致 / BER = AWGN 公式",
            rc == 0 && flat && fabs(sN - exp_snr_db) < 1e-4 &&
            rel_err(bernan, exp_ber) < 1e-5 &&
            rel_err((double)or_.ber, exp_ber) < 1e-5, buf);

        double p_tot = pow(10.0, (double)tx / 10.0) * 1.0;   /* tx * Σp */
        double tp_exp = (double)oc.nsc * (double)oc.scs_khz * 1e3 * 1.0 *
                        (1.0 - (double)or_.ber) / 1e6;
        snprintf(buf, sizeof buf, "mean|H|^2=%.9f (1), EVM=%.3e%%, 吞吐 %.6f (理论 %.6f), RMS %.2f ns, isi=%d",
                 mean_h2, (double)or_.evm_pct, (double)or_.throughput_mbps, tp_exp,
                 (double)or_.delay_spread_ns, or_.isi_free);
        chk("单径: 功率守恒 / EVM≈0 / 吞吐公式 / isi_free",
            fabs(mean_h2 - 1.0) < 1e-6 && (double)or_.evm_pct < 1e-3 &&
            rel_err((double)or_.throughput_mbps, tp_exp) < 1e-6 &&
            or_.delay_spread_ns == 0.0f && or_.isi_free == 1 &&
            fabs((double)or_.snr_mean_db - exp_snr_db) < 1e-4, buf);

        /* 线性域功率守恒: Σ|H|²·P/Nsc == P */
        double ssum = 0.0;
        for (int j = 0; j < oc.nsc; j++)
            ssum += (double)or_.h_mag[j] * (double)or_.h_mag[j] * p_tot / (double)oc.nsc;
        snprintf(buf, sizeof buf, "Σ|H|²P/nsc = %.9e vs P = %.9e (相对差 %.2e)",
                 ssum, p_tot, rel_err(ssum, p_tot));
        chk("OFDM 总功率守恒 (线性域)", rel_err(ssum, p_tot) < 1e-6, buf);

        /* 16QAM 的 Eb/N0 = SNR/k 换算 */
        oc.mod = MOD_16QAM;
        OfdmResult r16;
        memset(&r16, 0, sizeof r16);
        int rc2 = phy_ofdm(&pl, &oc, tx, &r16);
        double exp16 = (double)phy_ber_awgn(MOD_16QAM, (float)(exp_snr_db - 10.0 * log10(4.0)));
        snprintf(buf, sizeof buf, "16QAM rc=%d, SNR %.4f dB, Eb/N0 %.4f dB, BER %.5e (理论 %.5e)",
                 rc2, (double)r16.snr_db[0], exp_snr_db - 10.0 * log10(4.0),
                 (double)r16.ber, exp16);
        chk("OFDM 16QAM: Eb/N0 = SNR/k", rc2 == 0 &&
            rel_err((double)r16.ber, exp16) < 1e-5, buf);
        phy_ofdm_free(&r16);
        phy_ofdm_free(&or_);

        /* CP 覆盖: 单径附加时延恒 0, cp=0 也 isi_free */
        oc.mod = MOD_BPSK;
        oc.cp_us = 0.0f;
        memset(&or_, 0, sizeof or_);
        int rc3 = phy_ofdm(&pl, &oc, tx, &or_);
        snprintf(buf, sizeof buf, "cp=0 us, 单径 isi_free=%d (附加时延 0)", or_.isi_free);
        chk("CP=0 单径仍 isi_free", rc3 == 0 && or_.isi_free == 1, buf);
        phy_ofdm_free(&or_);
        pathlist_free(&pl);
    }

    /* ================= 10. OFDM 两径: 频选凹陷 ================= */
    {
        /* nsc=60 使频率栅格 (-30..+29)*1MHz 恰好包含 6 个完整凹陷周期
           (1/Δtau=10 MHz, k 上周期 10), 故 mean_k|H_raw|² 精确等于连续的
           2·P = 2, 归一化后峰位 |H| 精确为 √2。若取 nsc=64 (k=-32..31),
           栅格只覆盖 6.4 个周期, 栅格均值 2.0915 ≠ 2, 峰位幅度被压低到
           1.3829 —— 这是栅格失配而非物理错误, 故测试改用整数周期的栅格。 */
        memset(&oc, 0, sizeof oc);
        oc.nsc = 60; oc.scs_khz = 1000.0f;    /* 带宽 60 MHz */
        oc.cp_us = 0.2f; oc.noise_dbm = -100.0f; oc.mod = MOD_QPSK;

        const double dtau = 100.0;            /* ns => 凹陷周期 10 MHz */
        PathList pl = mk_list(2);
        set_path(&pl, 0, 1.0, 1000.0, 0.0);
        set_path(&pl, 1, 1.0, 1000.0 + dtau, 0.0);

        memset(&or_, 0, sizeof or_);
        int rc = phy_ofdm(&pl, &oc, -60.0f, &or_);

        /* 局部极小值: 相邻两侧都更大 */
        int idx[64], nmin = 0;
        for (int j = 1; j < oc.nsc - 1; j++)
            if (or_.h_mag[j] < or_.h_mag[j - 1] && or_.h_mag[j] < or_.h_mag[j + 1])
                idx[nmin++] = j;
        int spacing_ok = (nmin >= 2);
        for (int i = 1; i < nmin; i++)
            if (idx[i] - idx[i - 1] != 10) spacing_ok = 0;
        snprintf(buf, sizeof buf, "凹陷数 %d, 索引间距 %d/%d/%d (理论 1/Δtau = 10 子载波)",
                 nmin, nmin > 0 ? idx[0] : -1, nmin > 1 ? idx[1] : -1,
                 nmin > 2 ? idx[2] : -1);
        chk("两径: 凹陷间隔 = 1/Δtau", rc == 0 && nmin >= 5 && spacing_ok, buf);

        /* 解析: f = 5 MHz (k=5) 处完全抵消; f = 10 MHz (k=10) 处完全增强;
           栅格原点 klo = -nsc/2, 故索引 = nsc/2 + k */
        int jn = oc.nsc / 2 + 5, jp = oc.nsc / 2 + 10;
        snprintf(buf, sizeof buf, "f=+5MHz |H|=%.3e (理论 0), f=+10MHz |H|=%.6f (理论 %.6f)",
                 (double)or_.h_mag[jn], (double)or_.h_mag[jp], sqrt(2.0));
        chk("两径: 解析凹陷/峰位幅度",
            fabs((double)or_.h_mag[jn]) < 1e-5 &&
            fabs((double)or_.h_mag[jp] - sqrt(2.0)) < 1e-5, buf);

        snprintf(buf, sizeof buf, "RMS %.4f ns (理论 %.1f), isi_free=%d (CP 200ns >= 100ns), EVM %.3f%% (理论 100)",
                 (double)or_.delay_spread_ns, dtau / 2.0, or_.isi_free,
                 (double)or_.evm_pct);
        chk("两径: RMS 时延扩展 / isi_free / EVM=100%",
            fabs((double)or_.delay_spread_ns - dtau / 2.0) < 1e-3 &&
            or_.isi_free == 1 && fabs((double)or_.evm_pct - 100.0) < 1e-3, buf);

        /* 等功率两径: mean|H|^2 归一化后恒为 1 */
        double mh2 = 0.0;
        for (int j = 0; j < oc.nsc; j++)
            mh2 += (double)or_.h_mag[j] * (double)or_.h_mag[j];
        mh2 /= (double)oc.nsc;
        snprintf(buf, sizeof buf, "mean|H|^2 = %.9f (归一化应为 1), 平均 SNR %.3f dB",
                 mh2, (double)or_.snr_mean_db);
        chk("两径: 归一化后平均 |H|^2 = 1", fabs(mh2 - 1.0) < 1e-6, buf);

        /* CP 不足 -> isi_free = 0 */
        oc.cp_us = 0.05f;   /* 50 ns < 100 ns */
        OfdmResult r2;
        memset(&r2, 0, sizeof r2);
        int rc4 = phy_ofdm(&pl, &oc, -60.0f, &r2);
        snprintf(buf, sizeof buf, "CP=50ns < Δtau=100ns => isi_free=%d", r2.isi_free);
        chk("CP 不足判 isi_free=0", rc4 == 0 && r2.isi_free == 0, buf);
        phy_ofdm_free(&r2);
        phy_ofdm_free(&or_);
        pathlist_free(&pl);
    }

    /* ================= 11. OFDM 非法输入 / 清零 / 重复 free ================= */
    {
        memset(&oc, 0, sizeof oc);
        oc.nsc = 16; oc.scs_khz = 15.0f; oc.cp_us = 4.0f;
        oc.noise_dbm = -90.0f; oc.mod = MOD_QPSK;
        PathList pl = mk_list(1);
        set_path(&pl, 0, 1.0, 100.0, 0.0);

        OfdmResult o;
        memset(&o, 0, sizeof o);
        o.snr_db = (float *)malloc(4 * sizeof(float));
        o.h_mag  = (float *)malloc(4 * sizeof(float));
        o.ber_sc = (float *)malloc(4 * sizeof(float));
        o.nsc = 4; o.evm_pct = 7.0f;

        int r1 = phy_ofdm(NULL, &oc, 0.0f, &o);
        int zero1 = o.snr_db == NULL && o.h_mag == NULL && o.ber_sc == NULL &&
                    o.nsc == 0 && o.evm_pct == 0.0f && o.ber == 0.0f &&
                    o.throughput_mbps == 0.0f && o.delay_spread_ns == 0.0f &&
                    o.isi_free == 0 && o.snr_mean_db == 0.0f;

        int r2 = phy_ofdm(&pl, NULL, 0.0f, &o);
        int r3 = phy_ofdm(&pl, &oc, 0.0f, NULL);

        OfdmCfg z = oc; z.nsc = 0;
        int r4 = phy_ofdm(&pl, &z, 0.0f, &o);
        z = oc; z.scs_khz = 0.0f;
        int r5 = phy_ofdm(&pl, &z, 0.0f, &o);
        z = oc; z.scs_khz = -15.0f;
        int r6 = phy_ofdm(&pl, &z, 0.0f, &o);
        z = oc; z.noise_dbm = NAN;
        int r7 = phy_ofdm(&pl, &z, 0.0f, &o);
        z = oc; z.mod = MOD_COUNT;
        int r8 = phy_ofdm(&pl, &z, 0.0f, &o);
        int r9 = phy_ofdm(&pl, &oc, NAN, &o);

        PathList empty;
        memset(&empty, 0, sizeof empty);
        int r10 = phy_ofdm(&empty, &oc, 0.0f, &o);
        PathList badpl;
        memset(&badpl, 0, sizeof badpl);
        badpl.n = 3;
        int r11 = phy_ofdm(&badpl, &oc, 0.0f, &o);

        int allbad = r1 && r2 && r3 && r4 && r5 && r6 && r7 && r8 && r9 && r10 && r11;
        snprintf(buf, sizeof buf, "11 种非法输入全部返回非 0, out 清零=%s", zero1 ? "是" : "否");
        chk("OFDM 非法输入", allbad && zero1, buf);

        phy_ofdm_free(&o);
        phy_ofdm_free(&o);
        phy_ofdm_free(NULL);
        snprintf(buf, sizeof buf, "free 后 p=%p/%p/%p nsc=%d, 重复 free 安全",
                 (void *)o.snr_db, (void *)o.h_mag, (void *)o.ber_sc, o.nsc);
        chk("phy_ofdm_free 幂等", o.snr_db == NULL && o.h_mag == NULL &&
            o.ber_sc == NULL && o.nsc == 0, buf);
        pathlist_free(&pl);
    }

    printf("\n%s (%d 项失败)\n", fails ? "存在失败" : "全部通过", fails);
    return fails ? 1 : 0;
}