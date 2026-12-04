/* fxp.h — 定点类型库 + bit-true 模块模型 + 位宽/复杂度表 + 测试向量格式
 *
 * 1) 定点格式 FxFmt: 总位宽 w、小数位 f、有/无符号, 舍入 (截断/四舍五入/收敛) 与溢出 (回绕/饱和) 方式;
 *    所有 bit-true 运算以 int64 承载原始整数, 移位/舍入/饱和语义与 RTL 一致 (算术右移 = floor)。
 * 2) bit-true 模块 (P9 参考 RTL 的黄金模型): 基 2 DIF FFT (每级 >>1 缩放, 旋转因子量化)、offset min-sum CNU、
 *    CORDIC NCO、QPSK/16QAM max-log LLR、2×2 MMSE、CIC 抽取; CRC / 加扰沿用 nr_crc* / gold_generate。
 * 3) 位宽表与复杂度/时延预算: fxb_module_info / fxb_budget, CLI fx-table 与 GUI 定点页共用。
 * 4) 测试向量 (.vec): 文本, '//' 注释头 + 每行一个十六进制补码字, 可直接被 Verilog $readmemh 读取。
 */
#ifndef EM3D_FXP_H
#define EM3D_FXP_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { FX_TRUNC = 0, FX_ROUND = 1, FX_CONV = 2 } FxRnd;   /* floor / 四舍五入 (半值向上) / 收敛 (半值取偶) */
typedef enum { FX_WRAP = 0, FX_SAT = 1 } FxOvf;
typedef struct {
    int   w, f, sgn;      /* 总位宽 (1..48), 小数位, 1 = 补码有符号 */
    FxRnd rnd;
    FxOvf ovf;
} FxFmt;
typedef struct { long n, n_ovf; int64_t max_abs; } FxStat;   /* 量化计数、溢出次数、量化前最大 |raw| */

FxFmt   fx_fmt(int w, int f, int sgn, FxRnd rnd, FxOvf ovf);
int64_t fx_min(const FxFmt *t);
int64_t fx_max(const FxFmt *t);
/* 按 rnd 方式右移 s 位 (s <= 0 时左移) */
int64_t fx_shift(int64_t x, int s, FxRnd rnd);
/* 把整数 x (已与 t 同小数位) 套进 t 的位宽: 饱和或回绕; st 可为 NULL */
int64_t fx_fit(int64_t x, const FxFmt *t, FxStat *st);
/* 小数位 f_in 的 x -> 格式 t (先舍入再溢出处理) */
int64_t fx_requant(int64_t x, int f_in, const FxFmt *t, FxStat *st);
int64_t fx_from_double(double v, const FxFmt *t, FxStat *st);
double  fx_to_double(int64_t x, const FxFmt *t);
/* "s16.15" / "u8.0", 可选 ":sat|wrap" ":trunc|round|conv" 后缀 (默认 sat + round); 成功返回 0 */
int     fx_parse(const char *s, FxFmt *t);
int     fx_format(const FxFmt *t, char *buf, size_t cap);
/* 10 log10(Σ ref² / Σ (ref - q)²) */
double  fx_sqnr_db(const double *ref, const double *q, int n);

/* ---------- bit-true 模块 ---------- */
/* 旋转因子 ROM: W_N^k = exp(-j 2π k / N), k = 0..N/2-1, 量化到 s(tw_bits).(tw_bits-1) (+1 饱和到最大正值), 收敛舍入 */
void fxb_fft_twiddles(int n, int tw_bits, int32_t *wr, int32_t *wi);
/* 基 2 DIF FFT (原位, 自然序输入 -> 自然序输出): 数据 s(dw).(dw-1), 每级蝶形输出 >>1 (收敛舍入), 乘旋转因子后
   >> (tw_bits-1) (收敛舍入), 整体 = FFT / N; inverse = 1 时用共轭旋转因子。饱和到 dw 位, 返回饱和次数 */
int  fxb_fft(int32_t *re, int32_t *im, int n, int dw, int tw_bits, int inverse);
/* offset min-sum 校验节点: in[deg] 为 q 位有符号 LLR, out_i = Π_{j≠i} sign · max(min_{j≠i}|in_j| - offset, 0), 饱和到 q 位 */
void fxb_cnu_minsum(const int32_t *in, int deg, int offset, int q_bits, int32_t *out);
/* CORDIC NCO: 32 位相位累加器 (步进 phase_inc), n 个样点, iters 次迭代, 输出 s(out_bits).(out_bits-2) 的 cos / sin
   (x0 预乘 1/K, 象限预旋转, 内部 4 位保护位, 输出前四舍五入); 返回 0 */
/* CORDIC 常数: atan ROM at[i] = round(atan(2^-i)/(2π)·2^32), x0 = round(2^(out_bits-2+G)/K) (G = FXB_CORDIC_GUARD 保护位) */
#define FXB_CORDIC_GUARD 4
int  fxb_cordic_rom(int iters, int out_bits, int64_t *at, int64_t *x0);
int  fxb_cordic_nco(uint32_t phase0, uint32_t phase_inc, int n, int iters, int out_bits, int32_t *cos_out, int32_t *sin_out);
/* max-log LLR (逐轴分段线性, 38.211 Gray 映射): qm = 2 (QPSK) / 4 (16QAM); y 为 s(dw).f 的 I/Q, a_raw = 星座单位 a·2^f
   (QPSK a = 1/√2, 16QAM a = 1/√10), LLR = metric · gain >> shift (四舍五入), 对称饱和到 ±(2^(llr_bits-1)-1); 输出顺序与 38.211 比特序一致 */
void fxb_llr_demod(const int32_t *yi, const int32_t *yq, int n, int qm, int32_t a_raw, int32_t gain, int shift, int llr_bits, int32_t *llr);
/* 2×2 MMSE: H (行主序 4 个复数) 与 y (2 个复数) 为 s16.12, sigma2 为 u16.12; 输出 x_hat 2 个复数 s16.12
   内部: G = H^H H + σ²I (s32.24), det (s48.48 -> 截到 s32.24), recip = round(2^44 / det) (整数除法), x = adj(G) H^H y · recip
   见 fxb_module_info("mmse2x2") 的位宽表; 返回 0, det <= 0 返回 -1 */
int  fxb_mmse2x2(const int32_t h[8], const int32_t y[4], int32_t sigma2, int32_t x[4]);
/* CIC 抽取: N 级积分 (模 2^B 回绕, B = in_bits + N·ceil(log2 R)) -> 每 R 取一 -> N 级梳状 (差分延迟 1), 输出全精度 B 位;
   返回输出点数 n / R */
int  fxb_cic_decim(const int32_t *in, int n, int n_stages, int r, int in_bits, int64_t *out);

/* ---------- 位宽表与复杂度/时延 ---------- */
typedef struct {
    const char *name;           /* fft / cnu / cordic / llr / mmse2x2 / cic / crc / scrambler */
    const char *fmt_in, *fmt_internal, *fmt_out;
    const char *rationale;      /* 位宽理由 (一句话) */
    const char *latency_note;   /* 时延 (周期) 的结构假设 */
} FxbModuleInfo;
int                  fxb_module_count(void);
const FxbModuleInfo *fxb_module_info(int i);
int                  fxb_module_find(const char *name);   /* -1 = 不存在 */
/* 一个时隙的预算: 按 n_prb / scs / 层数 / LDPC 迭代 估每个模块的调用次数、乘法/加法、存储比特、单次时延 (周期)
   与在时钟 clk_mhz、并行度 1 下的时隙占用率 (> 1 表示需并行) */
typedef struct {
    const char *name;
    double calls, mults, adds, mem_bits, latency_cycles, cycles, util;
} FxbBudget;
int  fxb_budget(int n_prb, int scs_khz, int n_layers, int ldpc_iter, double clk_mhz, FxbBudget *out, int cap);

/* ---------- 测试向量 ---------- */
/* 写 rows × fields 个整数 (行主序), 每个按 fmt 位宽写补码十六进制; 头部 '// em3d-vec v1 module=... fields=... rows=... fmt=... <meta>' */
int  fx_vec_write(const char *path, const char *module, int fields, int rows, const int64_t *data, const FxFmt *fmt, const char *meta);
/* 读回 (符号按头部 fmt 扩展); 返回行数, 失败 -1; data 至多 cap 个整数 */
int  fx_vec_read(const char *path, int *fields, int64_t *data, int cap, FxFmt *fmt);
/* 为模块 name 生成随机激励与 bit-true 期望输出, 写 dir/<name>_in.vec 与 dir/<name>_out.vec; 返回 0
   fft 另写 dir/fft_tw.vec (旋转因子 ROM), cordic 另写 dir/cordic_rom.vec (x0 + atan ROM), 供 RTL $readmemh */
int  fxb_export_vectors(const char *name, const char *dir, int n, uint64_t seed);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_FXP_H */
