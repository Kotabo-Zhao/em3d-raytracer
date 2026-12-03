/* pdcch_rx.h — 融合基带 NR PDCCH 盲检控制层 (OB / Non-ovlp CCE / Candi-ET / Polar De-RM / FA) */
#ifndef EM3D_PDCCH_RX_H
#define EM3D_PDCCH_RX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PDCCH_MAX_CANDI 44
#define PDCCH_MAX_CCE   56

typedef struct {
    int cst_id;
    int n_cce;        /* CORESET 总 CCE 数 */
    int duration;     /* 1, 2, 3 symbols */
    int bundle_size;  /* L in {2, 3, 6} */
    int map_type;     /* 0: 非交织, 1: 交织 */
    int intlv_rows;   /* R in {2, 3, 6} */
    int shift;        /* n_shift */
} PdcchCoreset;

typedef struct {
    int ss_id;
    int cst_id;
    int is_uss;       /* 0: CSS, 1: USS */
    int sym_start;
    int al;           /* 1, 2, 4, 8, 16 */
    int m_idx;        /* 候选索引 m */
    int m_max;        /* 该 AL 最大候选数 */
    int cce_start;    /* 计算得到的起始 CCE */
    int cinit;
    int dci_size_bmp;
} PdcchCandi;

typedef struct {
    int cst_id;
    int sym_idx;
    int cce_idx;
    int bundles[3];   /* 最多 3 个物理 REG bundle (升序) */
    int n_bundles;
} PdcchCceEntry;

/* 1. 3GPP TS 38.213 搜索空间哈希 Y_{p,n} (A_p = 39827/39829/39839, D = 65537) */
int pdcch_hash_y(int cst_id, int rnti, int slot_idx);
int pdcch_candi_cce_start(int n_cce, int al, int m_idx, int m_max, int y_val, int n_ci);

/* 2. 3GPP TS 38.211 CCE-to-REG Bundle 交织映射 f(x) */
int pdcch_interleave_bundle(const PdcchCoreset *cst, int logical_bundle);

/* 3. Non-ovlp CCE 缓存表构建 (返回唯一非重叠 CCE 数 <= 56, 并输出每个候选的缓存命中统计) */
int pdcch_build_non_ovlp_cce(const PdcchCoreset *cst, const PdcchCandi *cands, int n_cands,
                             PdcchCceEntry table[PDCCH_MAX_CCE], int *out_saved_cce_ops);

/* 4. 融合基带 NR Candi-SNR 早停判决 (Chapter 8: 强场>18dB, InterFlag, 免除法 CR_eq = K >> al_type) */
typedef struct {
    double snr_input_db;    /* 参考宽带 SNR (默认 >18dB 开启) */
    double snr_cand_db;     /* 候选平均 SNR */
    double snr_cce_max_db;  /* 候选内最大 CCE SNR */
    double snr_cce_min_db;  /* 候选内最小 CCE SNR */
    int    al;              /* 1, 2, 4, 8, 16 */
    int    k_bits;          /* DCI 长度 + 24bit CRC */
    int    inter_flag;      /* 0: 非干扰, 1: 同频干扰 */
} PdcchEtInput;

typedef struct {
    int    et_triggered;    /* 1 = 触发早停 */
    int    branch;          /* 0: 未触发, 1: 干扰分支A, 2: 非干扰B1(均跌), 3: 非干扰B2(极差) */
    double cr_eq;           /* 免除法等效码率 K / AL */
    double th_used_db;
} PdcchEtResult;

void pdcch_candi_snr_et(const PdcchEtInput *in, PdcchEtResult *out);

/* 5. 融合基带 Polar 32 子块解速率匹配 (Puncturing / Shortening / Repetition) + FA Checker */
typedef enum {
    POLAR_RM_PUNCTURE   = 0,
    POLAR_RM_SHORTEN    = 1,
    POLAR_RM_REPETITION = 2
} PolarRmMode;

PolarRmMode pdcch_polar_deratematch(const float *llr_in, int E, int K,
                                    float *llr_n_out, int *N_out);

/* FA Checker: 比对重编码硬比特与 LLR 符号，返回不一致比特数 IBC (fachk_counter) */
int pdcch_fa_checker(const float *llr_n, const uint8_t *rebuild_bits,
                     int N, int E, PolarRmMode mode, int *cdl_out);


/* 6. 3GPP TS 38.212 §5.1.2 CRC24C (含 24-bit 全 1 前缀与 RNTI 掩码) */
uint32_t pdcch_crc24c(const uint8_t *dci_bits, int a_len, uint16_t rnti);

/* 7. 3GPP TS 38.212 Polar 编码 + 32 子块速率匹配 (与 pdcch_polar_deratematch 严格互逆) */
PolarRmMode pdcch_polar_encode(const uint8_t *k_bits, int K, int E,
                               uint8_t *code_n_out, uint8_t *rm_bits_out, int *N_out);

/* 8. Polar SC (Successive Cancellation) 译码器 + 重编码 (供真实 FA Checker 闭环校验) */
void pdcch_polar_sc_decode(const float *llr_n, int N, int E, int K, PolarRmMode mode,
                           uint8_t *k_hat_out, uint8_t *rebuild_code_n);

/* 9. 导出 Polar 母码各比特角色图 (0=冻结, 1=信息/CRC, 2=打孔/缩短, 3=FA报错) */
void pdcch_polar_bit_roles(int N, int E, int K, PolarRmMode mode,
                           const float *llr_n, const uint8_t *rebuild_bits,
                           uint8_t *roles_out);


/* 10. Polar CA-SCL (CRC24C-Aided Successive Cancellation List, L <= 8) 译码器 */
void pdcch_polar_cascl_decode(const float *llr_n, int N, int E, int K, PolarRmMode mode,
                              int list_size, uint16_t rnti,
                              uint8_t *k_hat_out, uint8_t *rebuild_code_n);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_PDCCH_RX_H */
