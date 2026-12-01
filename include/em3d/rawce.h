/* rawce.h — 融合基带 ALL RAWCE 全参考信号预处理引擎 (Gold序列/LS解扰/DeOCC/2048-LUT/去DC) */
#ifndef EM3D_RAWCE_H
#define EM3D_RAWCE_H

#include <stdint.h>
#include "em3d/math3.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 3GPP TS 38.211 §5.2.1 31阶 Gold 序列生成器 (严格右移 LFSR, Nc=1600, 支持 c_init=0) */
typedef struct {
    uint32_t x1;
    uint32_t x2;
} GoldSeq;

void     gold_init(GoldSeq *g, uint32_t c_init, int nc_skip);
uint8_t  gold_next_bit(GoldSeq *g);
void     gold_generate(uint32_t c_init, int nc_skip, int len, uint8_t *out_bits);

/* 3GPP 各参考信号 c_init 计算 (与 融合基带 ALL RAWCE 2.1 节完全对齐) */
uint32_t rawce_cinit_nr_pdcch(int slot, int sym, int n_id);
uint32_t rawce_cinit_nr_pdsch(int slot, int sym, int n_id, int n_scid, int lambda_bar);
uint32_t rawce_cinit_nr_csirs(int slot, int sym, int n_id);
uint32_t rawce_cinit_lte_crs(int ns, int sym, int cell_id, int n_cp);

/* LS 解扰: 理想浮点 vs 融合基带 定点 S(12,0) -> S(13,0) -> x181>>8 -> Sat S(12,0) */
void rawce_descramble_float(const float *yI, const float *yQ, const uint8_t *gold_bits,
                            int n_re, float *hI, float *hQ);
void rawce_descramble_fixed(const int16_t *yI, const int16_t *yQ, const uint8_t *gold_bits,
                            int n_re, int16_t *hI, int16_t *hQ);

/* 解正交覆盖码 (DeOCC): FD-CDM2 / CDM4 / CDM8 */
void rawce_deocc_cdm2(C2 d0, C2 d1, C2 out[2]);
void rawce_deocc_cdm4(const C2 d[4], C2 out[4]);
void rawce_deocc_cdm8(const C2 d[8], C2 out[8]);

/* 融合基带 2048 点相位旋转 LUT (S(12,11) 精度, 八分圆 256 点对称查表) */
C2   rawce_phase_lut(int idx2048);
void rawce_phase_rotate(float *hI, float *hQ, int n_re, const int *sc_idx,
                        int rotate_n, int derotate);

/* NR PDCCH 去 DC (15 种场景邻近导频替换 + Derot) */
void rawce_pdcch_dc_remove(float *hI, float *hQ, int n_rb,
                           int dc0_rb, int dc0_pattern,
                           int dc1_rb, int dc1_pattern);

/* NR PDSCH 1-PRB (3-tap) / 2-PRB (6-tap) MMSE 去 DC 滤波 */
void rawce_pdsch_dc_mmse(float *hI, float *hQ, int n_pilots, int dc_pilot_idx,
                         int two_prb_mode, double snr_lin);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_RAWCE_H */
