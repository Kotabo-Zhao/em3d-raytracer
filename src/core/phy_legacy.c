/* phy_legacy.c — 未编码 BER 理论/蒙特卡洛与多径 OFDM 教学基线 (修复天线增益、1/nsc功率分摊与CP开销) */
#include "em3d/phy_legacy.h"
#include "em3d/channel.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

static const char *const MOD_NAMES[MOD_COUNT] = {
    "BPSK", "QPSK", "16QAM", "64QAM", "256QAM"
};
static const int MOD_BITS[MOD_COUNT] = { 1, 2, 4, 6, 8 };

float phy_bits_per_sym(int mod) {
    return (mod >= 0 && mod < MOD_COUNT) ? (float)MOD_BITS[mod] : NAN;
}
int phy_mod_order(int mod) {
    return (mod >= 0 && mod < MOD_COUNT) ? (1 << MOD_BITS[mod]) : 0;
}
const char *phy_mod_name(int mod) {
    return (mod >= 0 && mod < MOD_COUNT) ? MOD_NAMES[mod] : "?";
}
float phy_qfunc(float x) {
    return (float)(0.5 * erfc((double)x / sqrt(2.0)));
}

float phy_ber_awgn(int mod, float ebn0_db) {
    if (mod < 0 || mod >= MOD_COUNT || !isfinite(ebn0_db)) return NAN;
    double gb = pow(10.0, (double)ebn0_db / 10.0);
    if (mod == MOD_BPSK || mod == MOD_QPSK) {
        return (float)(0.5 * erfc(sqrt(gb)));
    }
    double k = (double)MOD_BITS[mod];
    double M = (double)(1 << MOD_BITS[mod]);
    double sM = sqrt(M);
    double arg = sqrt(3.0 * k * gb / (M - 1.0));
    return (float)((4.0 / k) * (1.0 - 1.0 / sM) * 0.5 * erfc(arg / sqrt(2.0)));
}

float phy_ber_rayleigh(int mod, float ebn0_db) {
    if (mod < 0 || mod >= MOD_COUNT || !isfinite(ebn0_db)) return NAN;
    double gb = pow(10.0, (double)ebn0_db / 10.0);
    if (mod == MOD_BPSK || mod == MOD_QPSK) {
        return (float)(0.5 * (1.0 - sqrt(gb / (1.0 + gb))));
    }
    double k = (double)MOD_BITS[mod];
    double M = (double)(1 << MOD_BITS[mod]);
    double sM = sqrt(M);
    double c = 1.5 * k * gb / (M - 1.0);
    return (float)((2.0 / k) * (1.0 - 1.0 / sM) * (1.0 - sqrt(c / (1.0 + c))));
}

static int pam_gray_level(int idx, int nbits) {
    int g = idx ^ (idx >> 1);
    /* binary-to-Gray inverse is handled by direct lookup on small table */
    (void)g;
    int levels = 1 << nbits;
    /* Gray code index -> odd amplitude -(L-1)..+(L-1) */
    int bin = idx;
    for (int s = 1; s < nbits; s <<= 1) bin ^= (bin >> s);
    return 2 * bin - (levels - 1);
}

static int pam_slice_gray(double x, int nbits) {
    int levels = 1 << nbits;
    int bin = (int)floor(0.5 * (x + (double)(levels - 1)) + 0.5);
    if (bin < 0) bin = 0;
    if (bin >= levels) bin = levels - 1;
    return bin ^ (bin >> 1);
}

float phy_ber_mc(const PhyMcCfg *cfg, float ebn0_db) {
    if (!cfg || cfg->mod < 0 || cfg->mod >= MOD_COUNT || cfg->nbits <= 0 || !isfinite(ebn0_db))
        return NAN;
    int k = MOD_BITS[cfg->mod];
    int nsym = (cfg->nbits + k - 1) / k;
    double gb = pow(10.0, (double)ebn0_db / 10.0);
    double esn0 = gb * (double)k;
    double sigma = sqrt(0.5 / esn0);

    Em3dRng rng = { cfg->seed ? (uint64_t)cfg->seed : 0x12345678ULL };
    long long errs = 0;

    if (cfg->mod == MOD_BPSK) {
        for (int i = 0; i < nsym; i++) {
            int b = (int)(em3d_rng_u64(&rng) & 1ULL);
            double s = b ? -1.0 : 1.0;
            double n0, n1;
            em3d_rng_gauss2(&rng, &n0, &n1);
            double r;
            if (cfg->fading) {
                double h0, h1;
                em3d_rng_gauss2(&rng, &h0, &h1);
                h0 *= 0.7071067811865475; h1 *= 0.7071067811865475;
                double y0 = h0 * s + sigma * n0;
                double y1 = h1 * s + sigma * n1;
                r = (h0 * y0 + h1 * y1) / (h0 * h0 + h1 * h1 + 1e-18);
            } else {
                r = s + sigma * n0;
            }
            int bh = (r < 0.0) ? 1 : 0;
            if (bh != b) errs++;
        }
        return (float)((double)errs / (double)nsym);
    }

    int nb = k / 2;
    int mask = (1 << nb) - 1;
    double norm = 1.0 / sqrt(2.0 * (double)((1 << (2 * nb)) - 1) / 3.0);

    for (int i = 0; i < nsym; i++) {
        uint64_t rbits = em3d_rng_u64(&rng);
        int bi = (int)(rbits & (uint64_t)mask);
        int bq = (int)((rbits >> nb) & (uint64_t)mask);
        double si = (double)pam_gray_level(bi, nb) * norm;
        double sq = (double)pam_gray_level(bq, nb) * norm;
        double n0, n1;
        em3d_rng_gauss2(&rng, &n0, &n1);
        double ri, rq;
        if (cfg->fading) {
            double h0, h1;
            em3d_rng_gauss2(&rng, &h0, &h1);
            h0 *= 0.7071067811865475; h1 *= 0.7071067811865475;
            double y0 = h0 * si - h1 * sq + sigma * n0;
            double y1 = h1 * si + h0 * sq + sigma * n1;
            double h2 = h0 * h0 + h1 * h1 + 1e-18;
            ri = (h0 * y0 + h1 * y1) / h2;
            rq = (h0 * y1 - h1 * y0) / h2;
        } else {
            ri = si + sigma * n0;
            rq = sq + sigma * n1;
        }
        int bhi = pam_slice_gray(ri / norm, nb);
        int bhq = pam_slice_gray(rq / norm, nb);
        int di = bi ^ bhi, dq = bq ^ bhq;
        while (di) { errs += di & 1; di >>= 1; }
        while (dq) { errs += dq & 1; dq >>= 1; }
    }
    return (float)((double)errs / (double)((long long)nsym * k));
}

int phy_ofdm(const PathList *pl, const OfdmCfg *cfg, float tx_dbm, OfdmResult *out) {
    if (!pl || pl->n <= 0 || !cfg || cfg->nsc <= 0 || cfg->scs_khz <= 0.0f ||
        cfg->mod < 0 || cfg->mod >= MOD_COUNT || !out)
        return -1;
    memset(out, 0, sizeof(*out));
    int nsc = cfg->nsc;
    float *hI = (float *)malloc((size_t)nsc * sizeof(float));
    float *hQ = (float *)malloc((size_t)nsc * sizeof(float));
    out->snr_db = (float *)malloc((size_t)nsc * sizeof(float));
    out->h_mag  = (float *)malloc((size_t)nsc * sizeof(float));
    out->ber_sc = (float *)malloc((size_t)nsc * sizeof(float));
    if (!hI || !hQ || !out->snr_db || !out->h_mag || !out->ber_sc) {
        free(hI); free(hQ); phy_ofdm_free(out);
        return -1;
    }

    /* 统一使用 chan_cfr (含定时同步 tau - tau0 与单位平均功率归一化) */
    chan_cfr(pl, nsc, (double)cfg->scs_khz * 1e3, 1, 1, hI, hQ);

    /* 修复原版 Bug: 包含天线增益并按 1/nsc 分摊总接收功率到各子载波 */
    double p_tot_dbm = isfinite(pl->total_dbm)
        ? pl->total_dbm
        : ((double)tx_dbm + pl->tx_gain_dbi + pl->rx_gain_dbi + pl->p[0].amp_db);
    double p_sc_mw = pow(10.0, p_tot_dbm / 10.0) / (double)nsc;
    double n_sc_mw = pow(10.0, (double)cfg->noise_dbm / 10.0);

    double k = (double)MOD_BITS[cfg->mod];
    double ber_sum = 0.0, snr_sum = 0.0, evm2_sum = 0.0;

    for (int i = 0; i < nsc; i++) {
        double h2 = (double)hI[i] * hI[i] + (double)hQ[i] * hQ[i];
        out->h_mag[i] = (float)sqrt(h2);
        double snr_lin = (h2 * p_sc_mw) / n_sc_mw;
        if (snr_lin < 1e-12) snr_lin = 1e-12;
        out->snr_db[i] = (float)(10.0 * log10(snr_lin));
        double ebn0_db = 10.0 * log10(snr_lin / k);
        out->ber_sc[i] = phy_ber_awgn(cfg->mod, (float)ebn0_db);
        ber_sum += out->ber_sc[i];
        snr_sum += snr_lin;
        evm2_sum += 1.0 / snr_lin;
    }

    ChanStats cs;
    chan_stats(pl, &cs);
    out->nsc = nsc;
    out->ber = (float)(ber_sum / (double)nsc);
    out->snr_mean_db = (float)(10.0 * log10(snr_sum / (double)nsc));
    out->evm_pct = (float)(100.0 * sqrt(evm2_sum / (double)nsc));
    out->delay_spread_ns = cs.rms_delay_ns;
    out->isi_free = (cs.max_excess_ns <= cfg->cp_us * 1000.0f) ? 1 : 0;

    /* 修复原版 Bug: 吞吐量扣除循环前缀 (CP) 开销 Ts / (Ts + Tcp) */
    double ts_us = 1000.0 / (double)cfg->scs_khz;
    double sym_us = ts_us + (double)(cfg->cp_us > 0.0f ? cfg->cp_us : 0.0f);
    double raw_mbps = ((double)nsc * k) / sym_us;
    out->throughput_mbps = (float)(raw_mbps * (1.0 - (double)out->ber));

    free(hI); free(hQ);
    return 0;
}

void phy_ofdm_free(OfdmResult *r) {
    if (!r) return;
    free(r->snr_db);
    free(r->h_mag);
    free(r->ber_sc);
    memset(r, 0, sizeof(*r));
}
