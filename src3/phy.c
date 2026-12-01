/* 物理层 BER 仿真: 解析理论 + 比特级蒙特卡洛 + 多径 OFDM 链路。

   约定
   ----
   - 复幅度 a_i = sqrt(10^(amp_db/10)) * exp(j*phase_rad), tau_ns 为绝对时延。
   - OFDM 子载波编号 k = -nsc/2 .. nsc/2-1 (奇 nsc 时自 -(nsc/2) 起共 nsc 个),
     f_k = k*scs。直流子载波 k=0 保留 (不打孔), 与其余子载波一起参与 SNR/BER
     与吞吐统计。
   - 频响归一化: norm^2 = mean_k |H_raw(f_k)|^2, H = H_raw/norm, 故
     mean_k |H|^2 = 1; P_total = 10^(tx_dbm/10)*Σ10^(amp_db/10) 为子载波基准
     接收功率, 每子载波功率 = |H|^2*P_total, 子载波平均功率恒等于 P_total
     (线性域功率守恒)。每子载波 SNR = |H|^2*P_total/N, Eb/N0 = SNR/k。
   - EVM 的无失真参考 H_ideal 取最强径 (等功率取先到) 的单径平坦信道
     a_ref*exp(-j*2*pi*f_k*tau_ref)/norm: 单径时 EVM = 0, 多径时只反映频率
     选择性造成的失真。
   - Rayleigh M-QAM: ∫_0^∞ BER_awgn(g*x) e^{-x} dx (x 为归一化瞬时 Eb/N0)。
     AWGN 公式可写成 c*Q(sqrt(A x)), 而 ∫_0^∞ Q(sqrt(A x)) e^{-x} dx =
     0.5*(1-sqrt(A/(A+2))) 有闭式, 故直接取该积分值 (无求积截断误差);
     BPSK/QPSK 的 A = 2g 退化为 0.5*(1-sqrt(g/(1+g))) 与精确闭式一致。
     注: 40 点 Gauss-Laguerre 在 15 dB 处被积函数衰减尺度 ~2/(A+2) 远小于
     节点间距, 会低估 ~5%, 故不再使用。 */
#include "phy.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define PHY_SQRT2 1.4142135623730951

/* ---------------- 调制表 ---------------- */

static int mod_k(int mod) {
    switch (mod) {
    case MOD_BPSK:   return 1;
    case MOD_QPSK:   return 2;
    case MOD_16QAM:  return 4;
    case MOD_64QAM:  return 6;
    case MOD_256QAM: return 8;
    default:         return 0;
    }
}

float phy_bits_per_sym(int mod) {
    int k = mod_k(mod);
    return k ? (float)k : NAN;
}

int phy_mod_order(int mod) {
    int k = mod_k(mod);
    return k ? (1 << k) : 0;
}

static const wchar_t *const MOD_NAME[MOD_COUNT] = {
    L"BPSK", L"QPSK", L"16QAM", L"64QAM", L"256QAM"
};

const wchar_t *phy_mod_name(int mod) {
    if (mod < 0 || mod >= MOD_COUNT) return L"?";
    return MOD_NAME[mod];
}

/* ---------------- Q 函数与 AWGN 理论 ---------------- */

static double qfunc_d(double x) {
    return 0.5 * erfc(x / PHY_SQRT2);
}

float phy_qfunc(float x) {
    return (float)qfunc_d((double)x);
}

/* gb = Eb/N0 线性值 */
static double ber_awgn_lin(int mod, double gb) {
    int k = mod_k(mod);
    if (k <= 0 || !(gb >= 0.0)) return NAN;
    if (mod == MOD_BPSK || mod == MOD_QPSK) return qfunc_d(sqrt(2.0 * gb));
    double m = (double)(1 << k);
    return (4.0 / (double)k) * (1.0 - 1.0 / sqrt(m)) *
           qfunc_d(sqrt(3.0 * (double)k * gb / (m - 1.0)));
}

float phy_ber_awgn(int mod, float ebn0_db) {
    if (mod_k(mod) <= 0 || !isfinite(ebn0_db)) return NAN;
    return (float)ber_awgn_lin(mod, pow(10.0, (double)ebn0_db / 10.0));
}

/* ---------------- Rayleigh M-QAM (闭式积分) ----------------
   AWGN 公式统一形如 c*Q(sqrt(A*g)), (BPSK/QPSK: c=1, A=2;
   M-QAM: c=(4/k)(1-1/sqrt(M)), A=3k/(M-1))。对 x~Exp(1) 平均:
   ∫_0^∞ Q(sqrt(A*g*x)) e^{-x} dx = 0.5*(1 - sqrt(A*g/(A*g+2)))。 */
static double rayleigh_lin(int mod, double g) {
    int k = mod_k(mod);
    double c, A;
    if (k <= 0) return NAN;
    if (mod == MOD_BPSK || mod == MOD_QPSK) {
        c = 1.0;
        A = 2.0;
    } else {
        double m = (double)(1 << k);
        c = (4.0 / (double)k) * (1.0 - 1.0 / sqrt(m));
        A = 3.0 * (double)k / (m - 1.0);
    }
    double Ag = A * g;
    return c * 0.5 * (1.0 - sqrt(Ag / (Ag + 2.0)));
}

float phy_ber_rayleigh(int mod, float ebn0_db) {
    int k = mod_k(mod);
    if (k <= 0 || !isfinite(ebn0_db)) return NAN;
    double g = pow(10.0, (double)ebn0_db / 10.0);
    if (isinf(g)) return 0.0f;
    return (float)rayleigh_lin(mod, g);
}

/* ---------------- 蒙特卡洛 ---------------- */

typedef struct {
    uint64_t s;
    double   spare;
    int      has_spare;
} PhyRng;

static uint64_t rng_u64(PhyRng *r) {
    uint64_t z = (r->s += UINT64_C(0x9E3779B97F4A7C15));
    z = (z ^ (z >> 30)) * UINT64_C(0xBF58476D1CE4E5B9);
    z = (z ^ (z >> 27)) * UINT64_C(0x94D049BB133111EB);
    return z ^ (z >> 31);
}

/* 53 位均匀数, 开区间 (0,1), 避免 log(0) */
static double rng_u01(PhyRng *r) {
    return ((double)(rng_u64(r) >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}

/* Box-Muller, 缓存第二个分量 */
static double rng_gauss(PhyRng *r) {
    if (r->has_spare) {
        r->has_spare = 0;
        return r->spare;
    }
    double u1 = rng_u01(r), u2 = rng_u01(r);
    double m = sqrt(-2.0 * log(u1));
    double a = 2.0 * PI3 * u2;
    r->spare = m * sin(a);
    r->has_spare = 1;
    return m * cos(a);
}

static void rng_seed(PhyRng *r, unsigned seed) {
    r->s = UINT64_C(0x243F6A8885A308D3) ^
           ((uint64_t)seed * UINT64_C(0xD1B54A32D192ED03));
    r->spare = 0.0;
    r->has_spare = 0;
    for (int i = 0; i < 4; i++) rng_u64(r);   /* 预热 */
}

/* 单轴 Gray 映射: 标签 g (Gray 码) -> 电平 ±1, ±3, ...
   逆变换: 自然序号 = g ^ (g>>1) ^ (g>>2) ^ ... (逐级倍增异或)。 */
static double pam_map(int kb, unsigned g) {
    int m = 1 << kb;
    unsigned bin = (g & (unsigned)(m - 1));
    for (unsigned s = 1; s < (unsigned)m; s <<= 1) bin ^= (bin >> s);
    return (double)(2 * (int)bin - (m - 1));
}

/* 单轴硬判决: 最近电平 (单位间距 ±1,±3,...) -> Gray 标签。 */
static unsigned pam_slice(int kb, double y) {
    int m = 1 << kb;
    double t = (y + (double)(m - 1)) * 0.5;
    int idx = (int)floor(t + 0.5);
    if (idx < 0) idx = 0;
    if (idx >= m) idx = m - 1;
    return (unsigned)idx ^ ((unsigned)idx >> 1);
}

float phy_ber_mc(const PhyMcCfg *cfg, float ebn0_db) {
    if (!cfg) return NAN;
    int k = mod_k(cfg->mod);
    if (k <= 0 || cfg->nbits <= 0 || !isfinite(ebn0_db)) return NAN;

    double gb = pow(10.0, (double)ebn0_db / 10.0);
    if (!(gb > 0.0)) return NAN;

    int bpsk = (cfg->mod == MOD_BPSK);
    int kb = bpsk ? 0 : k / 2;                  /* 每轴比特数 */
    double scale = bpsk ? 1.0
                        : sqrt(3.0 / (2.0 * ((double)(1 << k) - 1.0)));
    /* Es = 1, Es/N0 = k*gb, 每实维噪声方差 = N0/2 = 1/(2*k*gb) */
    double sigma = sqrt(1.0 / (2.0 * (double)k * gb));
    if (!isfinite(sigma)) sigma = 1e150;
    int fading = cfg->fading != 0;

    PhyRng rng;
    rng_seed(&rng, cfg->seed);

    long long errors = 0;
    int done = 0;
    while (done < cfg->nbits) {
        unsigned g = 0;
        for (int i = 0; i < k; i++)
            g = (g << 1) | (unsigned)(rng_u64(&rng) >> 63);

        double re, im;
        if (bpsk) {
            re = (g & 1u) ? -1.0 : 1.0;
            im = 0.0;
        } else {
            re = scale * pam_map(kb, g >> kb);
            im = scale * pam_map(kb, g & ((1u << kb) - 1u));
        }

        double yI, yQ;
        if (fading) {
            /* 单位平均功率复高斯衰落 h; 收端 r = h*s + n, 理想 CSI 下
               ŝ = conj(h)*r/|h|^2 = s + conj(h)*n/|h|^2。
               注意 h 必须乘在噪声之前 (先加噪再除 h 会把信号本身随机化)。 */
            double hI = 0.7071067811865476 * rng_gauss(&rng);
            double hQ = 0.7071067811865476 * rng_gauss(&rng);
            double h2 = hI * hI + hQ * hQ;
            double rI = hI * re - hQ * im + sigma * rng_gauss(&rng);
            double rQ = hI * im + hQ * re + sigma * rng_gauss(&rng);
            if (h2 < 1e-30) h2 = 1e-30;
            yI = (hI * rI + hQ * rQ) / h2;
            yQ = (hI * rQ - hQ * rI) / h2;
        } else {
            yI = re + sigma * rng_gauss(&rng);
            yQ = im + sigma * rng_gauss(&rng);
        }

        unsigned dg;
        if (bpsk) {
            dg = (yI < 0.0) ? 1u : 0u;
        } else {
            /* 判决器工作在未归一化电平 (±1,±3,...): 先还原 scale */
            dg = (pam_slice(kb, yI / scale) << kb) | pam_slice(kb, yQ / scale);
        }

        for (int b = k - 1; b >= 0 && done < cfg->nbits; b--, done++)
            errors += (long long)(((g >> b) ^ (dg >> b)) & 1u);
    }
    return (float)((double)errors / (double)cfg->nbits);
}

/* ---------------- OFDM ---------------- */

typedef struct { double re, im; } D2;

static D2 dadd(D2 a, D2 b) { D2 r = { a.re + b.re, a.im + b.im }; return r; }
static D2 dmul(D2 a, D2 b) {
    D2 r = { a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re };
    return r;
}
static D2 dej(double t) { D2 r = { cos(t), sin(t) }; return r; }
static double dabs2(D2 a) { return a.re * a.re + a.im * a.im; }

void phy_ofdm_free(OfdmResult *r) {
    if (!r) return;
    free(r->snr_db);
    free(r->h_mag);
    free(r->ber_sc);
    memset(r, 0, sizeof *r);
}

int phy_ofdm(const PathList *pl, const OfdmCfg *cfg, float tx_dbm, OfdmResult *out) {
    if (!out) return -1;
    phy_ofdm_free(out);                      /* 允许对同一 out 重复调用 */
    if (!pl || !pl->p || pl->n <= 0 || !cfg) return -1;
    int k = mod_k(cfg->mod);
    if (k <= 0) return -1;
    int nsc = cfg->nsc;
    if (nsc <= 0) return -1;
    if (!(cfg->scs_khz > 0.0f) || !isfinite(cfg->scs_khz)) return -1;
    if (!isfinite(cfg->cp_us) || cfg->cp_us < 0.0f) return -1;
    if (!isfinite(cfg->noise_dbm)) return -1;
    if (!isfinite(tx_dbm)) return -1;

    /* 有效径计数与首/末时延 */
    int np = 0;
    double t0 = INFINITY, tmax = -INFINITY;
    for (int i = 0; i < pl->n; i++) {
        const PathRec *q = &pl->p[i];
        if (!isfinite(q->amp_db) || !isfinite(q->tau_ns) || !isfinite(q->phase_rad))
            continue;
        np++;
        if ((double)q->tau_ns < t0) t0 = (double)q->tau_ns;
        if ((double)q->tau_ns > tmax) tmax = (double)q->tau_ns;
    }
    if (np <= 0) return -1;

    D2     *a   = (D2 *)malloc((size_t)np * sizeof *a);
    double *tau = (double *)malloc((size_t)np * sizeof *tau);
    D2     *raw = (D2 *)malloc((size_t)nsc * sizeof *raw);
    float  *snr = (float *)malloc((size_t)nsc * sizeof *snr);
    float  *hm  = (float *)malloc((size_t)nsc * sizeof *hm);
    float  *bs  = (float *)malloc((size_t)nsc * sizeof *bs);
    if (!a || !tau || !raw || !snr || !hm || !bs) {
        free(a); free(tau); free(raw); free(snr); free(hm); free(bs);
        return -1;
    }

    double sp = 0.0, se = 0.0, se2 = 0.0;
    int m = 0;
    for (int i = 0; i < pl->n; i++) {
        const PathRec *q = &pl->p[i];
        if (!isfinite(q->amp_db) || !isfinite(q->tau_ns) || !isfinite(q->phase_rad))
            continue;
        double p = pow(10.0, (double)q->amp_db / 10.0);
        double amp = sqrt(p);
        a[m].re = amp * cos((double)q->phase_rad);
        a[m].im = amp * sin((double)q->phase_rad);
        tau[m] = (double)q->tau_ns;
        double e = (double)q->tau_ns - t0;
        sp += p;
        se += p * e;
        se2 += p * e * e;
        m++;
    }
    if (!(sp > 0.0)) {
        free(a); free(tau); free(raw); free(snr); free(hm); free(bs);
        return -1;
    }

    /* H(f_k) 与归一化: 使 mean_k |H|^2 = 1 */
    const double df = (double)cfg->scs_khz * 1e3;
    const int klo = -(nsc / 2);
    double s1 = 0.0;
    for (int j = 0; j < nsc; j++) {
        double f = (double)(klo + j) * df;
        D2 h = { 0.0, 0.0 };
        for (int i = 0; i < np; i++)
            h = dadd(h, dmul(a[i], dej(-2.0 * PI3 * f * (tau[i] * 1e-9))));
        raw[j] = h;
        s1 += dabs2(h);
    }
    double norm = sqrt(s1 / (double)nsc);
    if (!(norm > 0.0) || !isfinite(norm)) {
        free(a); free(tau); free(raw); free(snr); free(hm); free(bs);
        return -1;
    }

    /* 线性功率口径 */
    double p_lin = pow(10.0, (double)tx_dbm / 10.0) * sp;
    if (!isfinite(p_lin)) p_lin = 1e300;
    double n_lin = pow(10.0, (double)cfg->noise_dbm / 10.0);
    if (!(n_lin > 0.0)) n_lin = 1e-300;      /* 噪底极端下溢: 近无噪 */
    double ratio = p_lin / n_lin;
    if (!isfinite(ratio)) ratio = 1e300;

    double n2 = norm * norm;
    double ber_sum = 0.0, snr_sum = 0.0;
    int nsnr = 0;
    for (int j = 0; j < nsc; j++) {
        double g2 = dabs2(raw[j]) / n2;
        double snr_lin = g2 * ratio;
        double sdb = snr_lin > 0.0 ? 10.0 * log10(snr_lin) : -INFINITY;
        double ber = ber_awgn_lin(cfg->mod, snr_lin / (double)k);
        snr[j] = (float)sdb;
        hm[j] = (float)sqrt(g2);
        bs[j] = (float)ber;
        ber_sum += ber;
        if (snr_lin > 0.0) {
            snr_sum += snr_lin;
            nsnr++;
        }
    }

    /* EVM: 无失真参考 H_ideal 取最强径 (等功率取先到) 的单径平坦信道
       a_ref*exp(-j*2*pi*f*tau_ref)/norm —— 与 phy.h 的约定一致。
       单径时 H == H_ideal, EVM = 0; 多径时参考已吸收最强径的线性相位,
       只剩单抽头均衡器消除不掉的频率选择性失真。 */
    int iref = 0;
    double pmax = dabs2(a[0]);
    for (int i = 1; i < np; i++) {
        double pi = dabs2(a[i]);
        if (pi > pmax || (pi == pmax && tau[i] < tau[iref])) { pmax = pi; iref = i; }
    }
    double enum_ = 0.0, eden = 0.0;
    for (int j = 0; j < nsc; j++) {
        double f = (double)(klo + j) * df;
        D2 hi = dmul(a[iref], dej(-2.0 * PI3 * f * (tau[iref] * 1e-9)));
        D2 er = { raw[j].re / norm - hi.re / norm, raw[j].im / norm - hi.im / norm };
        D2 re = { hi.re / norm, hi.im / norm };
        enum_ += dabs2(er);
        eden += dabs2(re);
    }
    double evm = eden > 0.0 ? sqrt(enum_ / eden) * 100.0 : 0.0;

    /* 功率加权 RMS 时延扩展 (与 channel.c 同口径) 与 CP 覆盖 */
    double mean_e = se / sp;
    double var = se2 / sp - mean_e * mean_e;
    if (var < 0.0) var = 0.0;
    double rms = sqrt(var);
    double max_exc = tmax - t0;
    double cp_ns = (double)cfg->cp_us * 1e3;
    double ber_tot = ber_sum / (double)nsc;

    out->snr_db = snr;
    out->h_mag = hm;
    out->ber_sc = bs;
    out->nsc = nsc;
    out->evm_pct = (float)evm;
    out->ber = (float)ber_tot;
    out->throughput_mbps = (float)((double)nsc * (double)cfg->scs_khz * 1e3 *
                                   (double)k * (1.0 - ber_tot) / 1e6);
    out->delay_spread_ns = (float)rms;
    out->isi_free = max_exc <= cp_ns + 1e-6 ? 1 : 0;
    out->snr_mean_db = nsnr ? (float)(10.0 * log10(snr_sum / (double)nsnr))
                            : -INFINITY;

    free(a);
    free(tau);
    free(raw);
    return 0;
}