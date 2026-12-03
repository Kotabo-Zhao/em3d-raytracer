/* nr_ic_audit.h — 数字基带芯片 (ASIC/DSP) PPA 算力/SRAM/延迟评估、定点实现损失扫频与 RTL 测试向量导出 */
#ifndef EM3D_NR_IC_AUDIT_H
#define EM3D_NR_IC_AUDIT_H

#include "em3d/nr_phy.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double gops_fft;         /* OFDM FFT/IFFT 算力需求 (GOPS) */
    double gops_ce;          /* 信道估计 (LS/DFT/2D LMMSE) 算力 (GOPS) */
    double gops_ne_chol;     /* Fused NE + Cholesky 白化算力 (GOPS) */
    double gops_mimo;        /* MIMO 检测 (ZF/MMSE/SIC/RML/MLD) 算力 (GOPS) */
    double gops_dec;         /* 信道译码 (LDPC/Turbo + Polar/TBCC) 算力 (GOPS) */
    double gops_total;       /* 接收机基带总算力 (GOPS) */
    double sram_kb_harq;     /* HARQ 软合并环形缓冲片上 SRAM (KB) */
    double sram_kb_dec;      /* 译码器状态/校验节点片上 SRAM (KB) */
    double sram_kb_fft_ce;   /* FFT/CE/白化流水线缓存 SRAM (KB) */
    double sram_kb_total;    /* 估算片上总 SRAM 占用 (KB) */
    double latency_us;       /* 估算单时隙基带流水线译码延迟 (us) */
    long long mac_per_slot;  /* 每时隙总复数/实数 MAC 数 */
    long long cmp_per_slot;  /* 每时隙总比较器/加比选操作数 */
    char   summary[256];     /* 人类可读芯片 PPA 摘要 */
} NrHwPpa;

typedef struct {
    int   valid;
    int   adc_bits;
    int   llr_bits;
    float snr_db[NR_SWEEP_PTS];
    float bler_float[NR_SWEEP_PTS];
    float bler_fixed[NR_SWEEP_PTS];
    float impl_loss_db;      /* 在 BLER=0.1 附近估算的定点实现损失 (dB) */
} NrFxpSweepResult;

/* 根据当前 4G/5G 配置与算法估算基带 ASIC 的 GOPS / SRAM / 延迟 */
void nr_estimate_hw_ppa(const NrCfg *cfg, const NrResult *res, NrHwPpa *out);

/* 多线程并行对比：浮点基准 vs 指定 ADC/LLR 位宽定点实现损失扫频 */
int nr_sweep_fxp_loss(const NrCfg *base_cfg, const PathList *pl,
                      int adc_bits, int llr_bits, NrFxpSweepResult *out);

/* 一键导出 Verilog/SystemVerilog $readmemh 兼容的定点测试向量与黄金参考 */
int nr_export_rtl_vectors(const NrCfg *cfg, const NrResult *res, const char *out_dir);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_NR_IC_AUDIT_H */
