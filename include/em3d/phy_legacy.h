/* phy_legacy.h — 未编码 AWGN BER 理论与多径 OFDM 教学基线 (修复天线增益与子载波功率分摊) */
#ifndef EM3D_PHY_LEGACY_H
#define EM3D_PHY_LEGACY_H

#include "em3d/cir.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MOD_BPSK = 0,
    MOD_QPSK,
    MOD_16QAM,
    MOD_64QAM,
    MOD_256QAM,
    MOD_COUNT
} Modulation;

float       phy_ber_awgn(int mod, float ebn0_db);

typedef struct {
    int   nsc;
    float scs_khz;
    float cp_us;
    float noise_dbm; /* 每子载波噪声功率 dBm */
    int   mod;
} OfdmCfg;

typedef struct {
    float *snr_db;
    float *h_mag;
    float *ber_sc;
    int    nsc;
    float  evm_pct;
    float  ber;
    float  throughput_mbps;
    float  delay_spread_ns;
    int    isi_free;
    float  snr_mean_db;
} OfdmResult;

int  phy_ofdm(const PathList *pl, const OfdmCfg *cfg, float tx_dbm, OfdmResult *out);
void phy_ofdm_free(OfdmResult *r);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_PHY_LEGACY_H */
