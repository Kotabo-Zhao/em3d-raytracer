/* nr_grid.h — 3GPP NR 资源网格与发端物理层构件 (TS 38.211 / 38.212 / 38.101-1)
 *
 * 与 nr_phy.h 的端到端链路并列, 提供逐条款可单测的“教科书级”构件:
 *   §4.2/5.3   numerology、循环前缀长度、真实时域 OFDM 调制/解调 (任意 2 的幂 FFT)
 *   38.101-1   FR1 信道带宽 -> 最大传输带宽 N_RB 表
 *   §7.4.1.1   PDSCH DM-RS 序列、Type 1/2 RE 位置、CDM 权重、映射类型 A 的符号位置表
 *   §7.4.1.2   PT-RS 时域位置算法与频域 RB 位置
 *   §7.4.2     SSB: PSS / SSS 序列与 PBCH DM-RS 位置
 *   §7.3.1.3   码字到层映射 (1..8 层全表)
 *   38.212 §5.4.2.1  有限缓冲速率匹配 (LBRM) 的 N_cb
 * 复数一律用交错 float (re, im) 或 C2 (double)。
 */
#ifndef EM3D_NR_GRID_H
#define EM3D_NR_GRID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- numerology 与 OFDM ---------- */
typedef struct {
    int    mu;                 /* 0..4 */
    int    ext_cp;             /* 1 = 扩展 CP (仅 mu = 2) */
    double scs_hz;             /* 15 kHz * 2^mu */
    int    symb_per_slot;      /* 14 (常规 CP) / 12 (扩展 CP) */
    int    slots_per_subframe; /* 2^mu */
    double slot_s;             /* 时隙时长 */
} NrNumerology;

int  nr_numerology(int mu, int ext_cp, NrNumerology *out);              /* 0 = 成功 */
/* 采样率 fs = n_fft * scs 时, 时隙内第 l 个符号 (0..symb_per_slot-1) 的 CP 采样数 (n_fft >= 128 且为 2 的幂)。
   常规 CP: 每 0.5 ms 的第一个符号多 16κ (§5.3.1), 由 slot_in_subframe 决定 */
int  nr_cp_len(const NrNumerology *nm, int n_fft, int slot_in_subframe, int l);
/* 一个时隙的总采样数 */
int  nr_slot_samples(const NrNumerology *nm, int n_fft, int slot_in_subframe);

/* 原地 2 的幂 FFT (inverse=1 为 IFFT, 不含 1/N); n 非 2 的幂返回 -1 */
int  nr_fft_pow2(double *re, double *im, int n, int inverse);

/* OFDM 调制: grid 为 [symb][n_sc] 交错复数 (子载波 0 对应最低频), 居中映射到 n_fft 点 IFFT,
   输出 out[nr_slot_samples] 交错复数; 归一化使时域平均功率 = 频域每 RE 功率 * n_sc / n_fft */
int  nr_ofdm_modulate(const NrNumerology *nm, int n_fft, int slot_in_subframe,
                      int n_sc, const float *grid, float *out);
/* OFDM 解调 (去 CP, FFT, 取回 n_sc 个子载波); 与 nr_ofdm_modulate 互逆 */
int  nr_ofdm_demodulate(const NrNumerology *nm, int n_fft, int slot_in_subframe,
                        int n_sc, const float *in, float *grid);

/* 38.101-1 Table 5.3.2-1: FR1 最大传输带宽 N_RB; 组合无效返回 0 */
int  nr_fr1_n_rb(int bw_mhz, int scs_khz);

/* ---------- PDSCH DM-RS ---------- */
/* §7.4.1.1.1: 长度 len 的 DM-RS 序列 r(m), c_init = (2^17 (N_symb n_s + l + 1)(2 N_ID + 1) + 2 N_ID + n_SCID) mod 2^31 */
uint32_t nr_dmrs_cinit(int symb_per_slot, int slot, int l, int n_id, int n_scid);
void     nr_dmrs_seq(uint32_t c_init, int len, float *r);   /* r: 交错复数 */
/* Table 7.4.1.1.2-3 (映射类型 A, 单符号 DM-RS): 返回 DM-RS 符号数并写 pos[]; ld = PDSCH 持续符号数 (含 l0 前的控制区),
   l0 = dmrs-TypeA-Position (2 或 3), add_pos = 0..3 */
int      nr_dmrs_symbols_type_a(int ld, int l0, int add_pos, int *pos);
/* 每 PRB 内 DM-RS 子载波 (相对 PRB 起点, 0..11): type 1/2, CDM 组 delta (Type1: 0/1, Type2: 0/1/2) -> 写 k[], 返回个数 */
int      nr_dmrs_re_in_prb(int type, int cdm_group, int *k);
/* 端口 p (1000..) 的 CDM 组与 w_f(k') / w_t(l') 权重 (Table 7.4.1.1.2-1/2) */
int      nr_dmrs_port_params(int type, int port, int *cdm_group, int wf[2], int wt[2]);

/* ---------- PT-RS ---------- */
/* §7.4.1.2.2 时域: 在 [l_start, l_start+l_dur) 内按 L_PTRS (1/2/4) 放置, 避开 DM-RS 符号; 返回个数 */
int      nr_ptrs_symbols(int l_start, int l_dur, int l_ptrs, const int *dmrs_pos, int n_dmrs, int *out);
/* 频域: 分配 n_rb 个 RB, K_PTRS (2/4), n_rnti -> PT-RS 所在 RB 序号 (相对分配起点), 返回个数 */
int      nr_ptrs_rbs(int n_rb, int k_ptrs, int n_rnti, int *rb_out);

/* ---------- CSI-RS (§7.4.1.5) ---------- */
/* c_init = (2^10 (N_symb n_s + l + 1)(2 n_ID + 1) + n_ID) mod 2^31 */
uint32_t nr_csirs_cinit(int symb_per_slot, int slot, int l, int n_id);
/* Table 7.4.1.5.3-1 第 1..3 行 (1 端口 TRS ρ=3 / 1 端口 ρ=1,0.5 / 2 端口 FD-CDM2 ρ=1,0.5):
   density_x2 = 2ρ (6 / 2 / 1), rb_odd: ρ=0.5 时占用奇数 RB; k0 = 频域起点 (row1: 0..3, row2: 0..11, row3: 偶数 0..10),
   写 k[] (子载波, 相对分配起点), port[] 与交错复数 val[] (含 w_f), 返回 RE 个数; 非法组合返回 -1 */
int      nr_csirs_map(int row, int density_x2, int rb_odd, int k0, int l0, int n_rb, int slot, int n_id,
                      int *k, int *port, float *val);

/* ---------- SSB ---------- */
void     nr_pss(int n_id2, float *d);                    /* 127 点 BPSK, 实数 */
void     nr_sss(int n_id1, int n_id2, float *d);         /* 127 点 BPSK, 实数 */
/* SSB 4×240 网格内 PBCH DM-RS 子载波 (符号 1/3 各 60 个, 符号 2 的两侧各 12 个), 返回总数, 写 (sym, k) 对 */
int      nr_ssb_pbch_dmrs_re(int n_cell_id, int *sym, int *k);
/* 把 PSS/SSS 放进 4×240 的 SSB 网格 (交错复数, 预先清零) */
void     nr_ssb_map_sync(int n_cell_id, float *grid4x240);

/* ---------- 层映射与 LBRM ---------- */
/* Table 7.3.1.3-1: 总层数 v (1..8) 时两个码字各自的层数 (cw1 = 0 表示单码字) */
void     nr_layers_per_cw(int v, int *cw0_layers, int *cw1_layers);
/* 码字符号 d0 (长 m0) / d1 (长 m1) -> 层符号 x[layer][i] (交错复数, 每层 m_layer 个); 返回每层符号数, 长度不匹配返回 -1 */
int      nr_layer_map(int v, const float *d0, int m0, const float *d1, int m1, float *x);
/* 38.212 §5.4.2.1: LBRM 下的 N_cb = min(N, floor(TBS_LBRM / (C * 2/3)))。n_prb_lbrm 由 38.212 Table 5.4.2.1-1
   按 BWP 最大 PRB 数取 32/66/107/135/162/217/273; max_layers 取 min(X, 4); qm_max 为 6 或 8 */
int      nr_lbrm_n_prb(int max_bwp_prb);
int      nr_lbrm_ncb(int n, int c, int n_prb_lbrm, int max_layers, int qm_max);

/* ---------- 整时隙 PDSCH 资源网格 (组合以上构件, CLI nr-grid 与 GUI 资源网格视图共用) ---------- */
enum { NR_RE_EMPTY = 0, NR_RE_DATA = 1, NR_RE_DMRS = 2, NR_RE_PTRS = 3, NR_RE_CTRL = 4 };
typedef struct {
    int mu, n_prb, n_fft;      /* n_fft = 0: 取 >= 12 n_prb 的最小 2 的幂 */
    int slot;                  /* 子帧内时隙号 */
    int l0;                    /* dmrs-TypeA-Position 2/3; 之前的符号视为控制区 */
    int ld;                    /* PDSCH 持续符号数 (含控制区), 3..14 */
    int add_pos;               /* dmrs-AdditionalPosition 0..3 */
    int dmrs_type;             /* 1 / 2 */
    int cdm_no_data;           /* 不承载数据的 CDM 组数 1..3 */
    int ptrs_en, l_ptrs, k_ptrs, n_rnti;
    int n_id, n_scid;
    uint64_t seed;             /* 数据 QPSK 符号的随机种子 */
} NrSlotCfg;
void nr_slot_cfg_default(NrSlotCfg *c);
/* type[14 * n_sc] 写 NR_RE_*, grid[14 * n_sc] 交错复数 (可为 NULL); 返回 0 或 -1 (配置非法) */
int  nr_build_pdsch_slot(const NrSlotCfg *c, uint8_t *type, float *grid);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_NR_GRID_H */
