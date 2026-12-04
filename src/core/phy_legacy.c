/* phy_legacy.c — 未编码 AWGN BER 理论与多径 OFDM 教学基线 (修复天线增益、1/nsc功率分摊与CP开销) */
#include "em3d/phy_legacy.h"
#include "em3d/channel.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

static const int MOD_BITS[MOD_COUNT] = { 1, 2, 4, 6, 8 };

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
