/* channel.c — 多径信道统计、统一 CFR H(f) (含定时同步 tau-tau0) 与 MIMO 空间信道生成 */
#include "em3d/channel.h"
#include <math.h>
#include <string.h>

void chan_stats(const PathList *pl, ChanStats *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->total_dbm = NAN;
    out->strongest_dbm = NAN;
    out->k_factor_db = NAN;
    out->dominant_ratio_db = NAN;
    out->coh_bw_mhz = NAN;
    if (!pl || pl->n <= 0) return;

    int n = pl->n;
    double p_tot = 0.0, p_max = -1.0, p_los = 0.0;
    double t0 = 1e30;
    int has_los = 0;

    for (int i = 0; i < n; i++) {
        double p = pow(10.0, pl->p[i].amp_db / 10.0);
        p_tot += p;
        if (p > p_max) p_max = p;
        if (pl->p[i].delay_ns < t0) t0 = pl->p[i].delay_ns;
        if (pl->p[i].nref == 0 && pl->p[i].ntrans == 0 && pl->p[i].ndiff == 0) {
            has_los = 1;
            p_los += p;
        }
    }
    if (p_tot <= 0.0) return;

    double mean_ex = 0.0, mean_ex2 = 0.0, max_ex = 0.0;
    double sum_cos = 0.0, sum_sin = 0.0;
    for (int i = 0; i < n; i++) {
        double w = pow(10.0, pl->p[i].amp_db / 10.0) / p_tot;
        double ex = pl->p[i].delay_ns - t0;
        if (ex < 0.0) ex = 0.0;
        mean_ex += w * ex;
        mean_ex2 += w * ex * ex;
        if (ex > max_ex) max_ex = ex;
        sum_cos += w * cos((double)pl->p[i].aoa_az);
        sum_sin += w * sin((double)pl->p[i].aoa_az);
    }
    double var_ex = mean_ex2 - mean_ex * mean_ex;
    if (var_ex < 0.0) var_ex = 0.0;
    double rms_ns = sqrt(var_ex);

    double R = hypot(sum_cos, sum_sin);
    if (R > 1.0) R = 1.0;
    double as_rad = (R > 1e-12) ? sqrt(fmax(0.0, -2.0 * log(R))) : PI3;

    out->npath = n;
    out->has_los = has_los;
    out->total_dbm = isfinite(pl->total_dbm) ? (float)pl->total_dbm
                                             : (float)(pl->tx_dbm + 10.0 * log10(p_tot));
    out->strongest_dbm = (float)(pl->tx_dbm + 10.0 * log10(p_max));

    double p_rest = p_tot - p_max;
    out->dominant_ratio_db = (p_rest > 1e-30) ? (float)(10.0 * log10(p_max / p_rest)) : 99.0f;
    if (has_los) {
        double p_nlos = p_tot - p_los;
        out->k_factor_db = (p_nlos > 1e-30) ? (float)(10.0 * log10(p_los / p_nlos)) : 99.0f;
    } else {
        out->k_factor_db = NAN;
    }

    out->mean_excess_ns = (float)mean_ex;
    out->rms_delay_ns = (float)rms_ns;
    out->max_excess_ns = (float)max_ex;
    out->ang_spread_deg = (float)(as_rad * 180.0 / PI3);
    out->coh_bw_mhz = (rms_ns > 1e-6) ? (float)(1000.0 / (5.0 * rms_ns)) : INFINITY;
}

int chan_cir_bins(const PathList *pl, float bin_ns, float *tau, float *pdb, int maxbin) {
    if (!pl || pl->n <= 0 || !tau || !pdb || maxbin <= 0) return 0;
    double t0 = pl->p[0].delay_ns, tmax = t0;
    for (int i = 1; i < pl->n; i++) {
        if (pl->p[i].delay_ns < t0) t0 = pl->p[i].delay_ns;
        if (pl->p[i].delay_ns > tmax) tmax = pl->p[i].delay_ns;
    }
    double span = tmax - t0;
    double bw = (bin_ns > 0.0f) ? (double)bin_ns : fmax(1.0, span / 32.0);
    int nb = (int)floor(span / bw) + 1;
    if (nb > maxbin) nb = maxbin;
    for (int i = 0; i < nb; i++) {
        tau[i] = (float)((i + 0.5) * bw);
        pdb[i] = 0.0f;
    }
    for (int i = 0; i < pl->n; i++) {
        int b = (int)floor((pl->p[i].delay_ns - t0) / bw);
        if (b < 0) b = 0;
        if (b >= nb) b = nb - 1;
        pdb[b] += (float)pow(10.0, pl->p[i].amp_db / 10.0);
    }
    for (int i = 0; i < nb; i++) {
        pdb[i] = (pdb[i] > 1e-30f) ? (float)(pl->tx_dbm + 10.0 * log10((double)pdb[i])) : -200.0f;
    }
    return nb;
}

int chan_pas_bins(const PathList *pl, float *ang, float *pdb, int maxbin) {
    if (!pl || pl->n <= 0 || !ang || !pdb || maxbin <= 0) return 0;
    int nb = maxbin > 72 ? 72 : maxbin;
    double step = 360.0 / (double)nb;
    for (int i = 0; i < nb; i++) {
        ang[i] = (float)((i + 0.5) * step);
        pdb[i] = 0.0f;
    }
    for (int i = 0; i < pl->n; i++) {
        double deg = (double)pl->p[i].aoa_az * 180.0 / PI3;
        while (deg < 0.0) deg += 360.0;
        while (deg >= 360.0) deg -= 360.0;
        int b = (int)floor(deg / step);
        if (b >= nb) b = nb - 1;
        pdb[b] += (float)pow(10.0, pl->p[i].amp_db / 10.0);
    }
    for (int i = 0; i < nb; i++) {
        pdb[i] = (pdb[i] > 1e-30f) ? (float)(pl->tx_dbm + 10.0 * log10((double)pdb[i])) : -200.0f;
    }
    return nb;
}

void chan_cfr(const PathList *pl, int n_sc, double scs_hz,
              int remove_tau0, int normalize_power,
              float *hI, float *hQ) {
    if (n_sc <= 0 || !hI || !hQ) return;
    if (!pl || pl->n <= 0) {
        for (int sc = 0; sc < n_sc; sc++) { hI[sc] = 1.0f; hQ[sc] = 0.0f; }
        return;
    }

    double tau0 = 0.0;
    if (remove_tau0) {
        tau0 = pl->p[0].delay_ns;
        for (int i = 1; i < pl->n; i++) {
            if (pl->p[i].delay_ns < tau0) tau0 = pl->p[i].delay_ns;
        }
    }

    double amp[EM3D_MAX_PATHS];
    double tau_s[EM3D_MAX_PATHS];
    int np = pl->n < EM3D_MAX_PATHS ? pl->n : EM3D_MAX_PATHS;
    for (int i = 0; i < np; i++) {
        amp[i] = pow(10.0, pl->p[i].amp_db / 20.0);
        tau_s[i] = (pl->p[i].delay_ns - tau0) * 1e-9;
    }

    double p_sum = 0.0;
    double half = 0.5 * (double)n_sc;
    for (int sc = 0; sc < n_sc; sc++) {
        double f = ((double)sc - half) * scs_hz;
        double re = 0.0, im = 0.0;
        for (int i = 0; i < np; i++) {
            double ph = pl->p[i].phase_rad - 2.0 * PI3 * f * tau_s[i];
            re += amp[i] * cos(ph);
            im += amp[i] * sin(ph);
        }
        hI[sc] = (float)re;
        hQ[sc] = (float)im;
        p_sum += re * re + im * im;
    }

    if (normalize_power && p_sum > 1e-30) {
        float inv = (float)sqrt((double)n_sc / p_sum);
        for (int sc = 0; sc < n_sc; sc++) {
            hI[sc] *= inv;
            hQ[sc] *= inv;
        }
    }
}

void chan_cfr_mimo(const PathList *pl, int n_sc, double scs_hz,
                   int n_rx, int n_tx, int remove_tau0,
                   float *hI, float *hQ) {
    if (n_sc <= 0 || n_rx <= 0 || n_tx <= 0 || !hI || !hQ) return;
    int mat_sz = n_rx * n_tx;
    if (!pl || pl->n <= 0) {
        for (int sc = 0; sc < n_sc; sc++) {
            for (int r = 0; r < n_rx; r++) {
                for (int t = 0; t < n_tx; t++) {
                    int idx = sc * mat_sz + r * n_tx + t;
                    hI[idx] = (r == t) ? 1.0f : 0.0f;
                    hQ[idx] = 0.0f;
                }
            }
        }
        return;
    }

    double tau0 = 0.0;
    if (remove_tau0) {
        tau0 = pl->p[0].delay_ns;
        for (int i = 1; i < pl->n; i++) {
            if (pl->p[i].delay_ns < tau0) tau0 = pl->p[i].delay_ns;
        }
    }

    int np = pl->n < EM3D_MAX_PATHS ? pl->n : EM3D_MAX_PATHS;
    double amp[EM3D_MAX_PATHS], tau_s[EM3D_MAX_PATHS];
    double s_rx[EM3D_MAX_PATHS], s_tx[EM3D_MAX_PATHS];
    for (int i = 0; i < np; i++) {
        amp[i] = pow(10.0, pl->p[i].amp_db / 20.0);
        tau_s[i] = (pl->p[i].delay_ns - tau0) * 1e-9;
        /* 半波长 ULA 阵元相位增量 (d = lambda/2 => k*d = pi) */
        s_rx[i] = PI3 * sin((double)pl->p[i].aoa_az) * cos((double)pl->p[i].aoa_el);
        s_tx[i] = PI3 * sin((double)pl->p[i].aod_az) * cos((double)pl->p[i].aod_el);
    }

    double p_sum = 0.0;
    double half = 0.5 * (double)n_sc;
    /* 3GPP TR 38.901 §7.3.2 双极化 (±45° X-Pol) 天线阵列模型:
     * 真实 5G gNB/UE 采用交叉极化阵元，保证即使在纯 LOS 单径下 2x2 MIMO 仍保持满秩 (Rank-2) 而非秩亏崩溃!
     * 同极化 (r&1)==(t&1) 增益 1.0; 交叉极化按 LOS XPD≈15dB (0.18) / NLOS XPD≈7dB (0.45) 耦合。 */
    int use_xpol = (n_rx >= 2 && n_tx >= 2);
    for (int sc = 0; sc < n_sc; sc++) {
        double f = ((double)sc - half) * scs_hz;
        for (int r = 0; r < n_rx; r++) {
            int r_spa = use_xpol ? (r / 2) : r;
            int r_pol = r & 1;
            for (int t = 0; t < n_tx; t++) {
                int t_spa = use_xpol ? (t / 2) : t;
                int t_pol = t & 1;
                double re = 0.0, im = 0.0;
                for (int i = 0; i < np; i++) {
                    int is_los_ray = (pl->p[i].nref == 0 && pl->p[i].ntrans == 0 && pl->p[i].ndiff == 0 && pl->p[i].nscat == 0);
                    double pol_g = 1.0;
                    double pol_ph = 0.0;
                    if (use_xpol) {
                        if (r_pol == t_pol) {
                            pol_g = 1.0;
                            pol_ph = (r_pol == 1 && !is_los_ray) ? 1.0472 : 0.0; /* 反射对 +45/-45° 引入不同 Fresnel 相移 */
                        } else {
                            pol_g = is_los_ray ? 0.1778 : 0.4467; /* LOS XPD=15dB, NLOS XPD=7dB */
                            pol_ph = 1.5707963 * (double)(r_pol - t_pol) + 0.37 * (double)i;
                        }
                    }
                    double ph = pl->p[i].phase_rad
                              - 2.0 * PI3 * f * tau_s[i]
                              - (double)r_spa * s_rx[i]
                              + (double)t_spa * s_tx[i]
                              + pol_ph;
                    re += amp[i] * pol_g * cos(ph);
                    im += amp[i] * pol_g * sin(ph);
                }
                int idx = sc * mat_sz + r * n_tx + t;
                hI[idx] = (float)re;
                hQ[idx] = (float)im;
                p_sum += re * re + im * im;
            }
        }
    }
    if (p_sum > 1e-30) {
        float inv = (float)sqrt((double)(n_sc * mat_sz) / p_sum);
        for (int i = 0; i < n_sc * mat_sz; i++) {
            hI[i] *= inv;
            hQ[i] *= inv;
        }
    }
}

void chan_make_preset(ChanPreset preset, double freq_ghz, uint64_t seed, PathList *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->freq_ghz = freq_ghz > 0.0 ? freq_ghz : 3.5;
    out->tx_dbm = 30.0;
    Em3dRng rng = { seed ? seed : 0x5EED1234ULL };

    if (preset == CHAN_PRESET_AWGN) {
        out->n = 1;
        out->p[0].delay_ns = 100.0;
        out->p[0].amp_db = -80.0;
        out->p[0].phase_rad = 0.0;
        out->tau0_ns = 100.0;
        out->total_dbm = -50.0;
        return;
    }
    if (preset == CHAN_PRESET_TWO_RAY) {
        out->n = 2;
        out->p[0].delay_ns = 100.0; out->p[0].amp_db = -80.0; out->p[0].phase_rad = 0.0;
        out->p[0].aoa_az = 0.1f; out->p[0].aod_az = -0.1f;
        out->p[1].delay_ns = 350.0; out->p[1].amp_db = -83.0; out->p[1].phase_rad = 2.4;
        out->p[1].aoa_az = 1.2f; out->p[1].aod_az = 0.9f; out->p[1].nref = 1;
        out->tau0_ns = 100.0;
        out->total_dbm = -48.2;
        return;
    }

    /* 简化 3GPP TR 38.901 TDL-A (100 ns) / TDL-C (300 ns) 抽头功率时延谱 */
    static const double tdl_a_tau[8] = {0.0, 38.0, 62.0, 108.0, 146.0, 210.0, 305.0, 420.0};
    static const double tdl_a_db[8]  = {-13.4, 0.0, -2.2, -4.0, -6.0, -8.2, -9.9, -12.5};
    static const double tdl_c_tau[8] = {0.0, 63.0, 152.0, 260.0, 410.0, 615.0, 880.0, 1250.0};
    static const double tdl_c_db[8]  = {-4.4, -1.2, -3.5, -5.2, -2.5, -7.8, -10.3, -13.1};

    const double *taus = (preset == CHAN_PRESET_TDL_C_300NS) ? tdl_c_tau : tdl_a_tau;
    const double *dbs  = (preset == CHAN_PRESET_TDL_C_300NS) ? tdl_c_db  : tdl_a_db;
    double tot = 0.0;
    out->n = 8;
    out->tau0_ns = 200.0;
    for (int i = 0; i < 8; i++) {
        out->p[i].delay_ns = 200.0 + taus[i];
        out->p[i].amp_db = -80.0 + dbs[i];
        out->p[i].phase_rad = (2.0 * em3d_rng_u01(&rng) - 1.0) * PI3;
        out->p[i].aoa_az = (float)((2.0 * em3d_rng_u01(&rng) - 1.0) * PI3);
        out->p[i].aoa_el = (float)((em3d_rng_u01(&rng) - 0.5) * 0.4);
        out->p[i].aod_az = (float)((2.0 * em3d_rng_u01(&rng) - 1.0) * PI3);
        out->p[i].aod_el = (float)((em3d_rng_u01(&rng) - 0.5) * 0.4);
        out->p[i].nref = (i == 0 && preset == CHAN_PRESET_TDL_C_300NS) ? 0 : 1;
        tot += pow(10.0, out->p[i].amp_db / 10.0);
    }
    out->total_dbm = out->tx_dbm + 10.0 * log10(tot);
}
