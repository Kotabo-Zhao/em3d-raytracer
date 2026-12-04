/* edu.c — 教学平台层: 学员插槽 / 课程模块 / 排障题库 / 三层评分, 见 include/em3d/edu.h */
#include "em3d/edu.h"
#include "em3d/nr_phy.h"
#include "em3d/nr_grid.h"
#include "em3d/rawce.h"
#include "em3d/channel.h"
#include "em3d/json.h"
#include "em3d/math3.h"
#include "em3d/platform.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ================= 故障注入 (nr_phy.h 声明) ================= */
static const char *const k_fault_names[NR_FAULT_COUNT] = {
    "none", "timing_off", "cfo_comp_off", "sto_comp_off", "ptrs_off", "irc_off", "llr_sign", "llr_scale",
    "descr_cinit", "iq_swap", "adc_clip", "nvar_3db", "rv_order", "harq_no_combine", "layer_swap", "ldpc_iter1",
};

const char *nr_fault_name(int f) { return (f >= 0 && f < NR_FAULT_COUNT) ? k_fault_names[f] : NULL; }

void nr_fault_apply_cfg(NrCfg *c) {
    switch (c->fault) {
    case NR_FAULT_TIMING_OFF:   c->remove_tau0 = 0; break;
    case NR_FAULT_CFO_COMP_OFF: c->cfo_comp_en = 0; break;
    case NR_FAULT_STO_COMP_OFF: c->sto_comp_en = 0; break;
    case NR_FAULT_PTRS_OFF:     c->ptrs_en = 0; break;
    case NR_FAULT_IRC_OFF:      c->mrc_en = 1; break;
    case NR_FAULT_LDPC_ITER1:   c->ldpc_max_iter = 1; break;
    default: break;   /* 代码类故障在 nr_phy.c 内分支 */
    }
}

/* ================= 学员插槽 ================= */
uint32_t edu_ref_crc24a(const uint8_t *bits, int n) { return nr_crc24a(bits, n); }
void edu_ref_gold(uint32_t c_init, int n, uint8_t *out) { if (n > 0) gold_generate(c_init, 1600, n, out); }

void edu_ref_llr(const float *iq, int n_sym, int qm, float nv, float *llr) {
    if (n_sym <= 0) return;
    float *ri = (float *)malloc(sizeof(float) * 3 * (size_t)n_sym);
    if (!ri) return;
    float *rq = ri + n_sym, *va = rq + n_sym;
    for (int i = 0; i < n_sym; i++) { ri[i] = iq[2 * i]; rq[i] = iq[2 * i + 1]; va[i] = 0.5f * nv; }
    nr_demod_maxlog(ri, rq, va, n_sym, qm, llr);
    free(ri);
}

void edu_ref_fft(const float *in, float *out, int n) {
    double *re = (double *)malloc(sizeof(double) * 2 * (size_t)n);
    if (!re) return;
    double *im = re + n;
    for (int k = 0; k < n; k++) { re[k] = in[2 * k]; im[k] = in[2 * k + 1]; }
    if (nr_fft_pow2(re, im, n, 0) == 0)
        for (int k = 0; k < n; k++) { out[2 * k] = (float)re[k]; out[2 * k + 1] = (float)im[k]; }
    free(re);
}

void edu_ref_cnu(const float *in, int deg, float offset, float *out) {
    float m1 = INFINITY, m2 = INFINITY;
    int i1 = -1, neg = 0;
    for (int i = 0; i < deg; i++) {
        float a = fabsf(in[i]);
        neg ^= in[i] < 0;
        if (a < m1) { m2 = m1; m1 = a; i1 = i; } else if (a < m2) m2 = a;
    }
    for (int i = 0; i < deg; i++) {
        float mag = fmaxf((i == i1 ? m2 : m1) - offset, 0.0f);
        int s = neg ^ (in[i] < 0);
        out[i] = s ? -mag : mag;
    }
}

typedef struct { const char *name, *doc; void *fn; } EduSlot;
static EduSlot g_slots[] = {
    { "crc24a", "uint32_t f(const uint8_t *bits, int n): TS 38.212 §5.1 CRC24A, g = 0x1864CFB, 初值 0, 不反转; 接入 nr_phy 接收端 TB CRC", NULL },
    { "gold", "void f(uint32_t c_init, int n, uint8_t *out): TS 38.211 §5.2.1 长度 31 Gold 序列, Nc = 1600; 接入 nr_phy 接收端解扰", NULL },
    { "qam_llr", "void f(const float *iq, int n_sym, int qm, float noise_var, float *llr): 38.211 §5.1 Gray QAM max-log, LLR = ln P(b=0)/P(b=1), noise_var 为复噪声总方差", NULL },
    { "fft", "void f(const float *in, float *out, int n): 正向 DFT X[k] = Σ x[n] e^{-j2πkn/N}, 不归一化, 交错复数, N 为 2 的幂", NULL },
    { "cnu_minsum", "void f(const float *in, int deg, float offset, float *out): offset min-sum 校验节点, out_i = Π_{j≠i} sgn · max(min_{j≠i}|in_j| - offset, 0)", NULL },
};
#define N_SLOTS ((int)(sizeof(g_slots) / sizeof(g_slots[0])))

int edu_slot_count(void) { return N_SLOTS; }
const char *edu_slot_name(int i) { return i >= 0 && i < N_SLOTS ? g_slots[i].name : NULL; }
const char *edu_slot_doc(int i) { return i >= 0 && i < N_SLOTS ? g_slots[i].doc : NULL; }
int edu_slot_set(const char *name, void *fn) {
    for (int i = 0; i < N_SLOTS; i++)
        if (name && !strcmp(name, g_slots[i].name)) { g_slots[i].fn = fn; return 0; }
    return -1;
}
void edu_slot_reset_all(void) { for (int i = 0; i < N_SLOTS; i++) g_slots[i].fn = NULL; }
EduCrcFn edu_slot_crc24a(void) { return (EduCrcFn)g_slots[0].fn; }
EduGoldFn edu_slot_gold(void) { return (EduGoldFn)g_slots[1].fn; }

/* ================= 课程模块 (六段模板) ================= */
static const EduModule k_modules[] = {
    { "M01", "调制与 AWGN 下的 LLR", "L1",
      "38.211 §5.1 用 Gray 映射把 qm 个比特映到 I/Q 两轴的 PAM 电平; 接收端 max-log 近似只看每个比特取 0/1 时最近的星座点, 得到软信息 LLR。",
      "LLR_b = (min_{s:b=1}|r-s|² − min_{s:b=0}|r-s|²) / σ²;  QPSK: LLR = 2√2·Re(r)/σ²",
      "src/core/nr_tx.c:nr_mod_map; src/core/nr_tx.c:nr_demod_maxlog",
      "GUI 主工作台 Stg6 均衡后星座 + LLR 直方图; 10 关教学第 8 关 LLR 沙盒",
      "em3d_cli nr-sweep --chan awgn --mcs 9 --prb 6 --snr -2:2:6 --ntb 10",
      "BLER 随 SNR 陡降 (瀑布区约 1 dB 宽); 提交 BLER 曲线和 2 dB 处的 LLR 直方图 (探针 --dump)",
      2, { { "M01.1", "QPSK 在 σ² 翻倍时 LLR 幅度如何变化?", "A. 不变|B. 减半|C. 翻倍|D. 变为平方", "B" },
           { "M01.2", "16QAM 每个符号几个比特?", NULL, "4±0" } } },
    { "M02", "CRC 与 Gold 加扰", "L1",
      "38.212 §5.1 CRC24A 检测 TB 错误; 38.211 §5.2.1 Gold 序列 (两个 31 级 m 序列异或, 预跑 Nc = 1600) 对编码比特加扰, c_init 由 RNTI 和 n_ID 决定。",
      "CRC: p(D) = a(D)·D^24 mod g(D);  c(n) = (x1(n+Nc) + x2(n+Nc)) mod 2, x2 初值 = c_init",
      "src/core/nr_tx.c:nr_crc24a; src/core/rawce.c:gold_generate",
      "GUI 实验室 \"芯片 PPA / RTL 向量\" 页; CLI fx-vectors 的 crc/scrambler 向量",
      "em3d_cli fx-vectors --module scrambler --n 64 --dir vec_m02",
      "导出的 scrambler_out.vec 与自己写的 Gold 生成器逐比特一致; 提交对拍脚本输出",
      2, { { "M02.1", "Gold 序列为什么要预跑 1600 拍?", "A. 满足帧长|B. 让不同 c_init 的序列去相关|C. 降低功耗|D. 规范没有要求", "B" },
           { "M02.2", "CRC24A 的生成多项式有几阶?", NULL, "24±0" } } },
    { "M03", "LDPC 分层 min-sum 译码", "L2",
      "38.212 §5.3.2 准循环 LDPC (BG1/BG2, 提升因子 Z); 分层调度按行块更新, 校验节点用 offset min-sum 近似 tanh 规则。",
      "L_ij = Π sgn(q) · max(min|q| − β, 0);  后验 = 信道 LLR + Σ 校验信息",
      "src/core/nrldpc.c:nrldpc_decode_algo; src/core/nrldpc.c:nrldpc_decode_fixed",
      "GUI 实验室 \"高阶工程图谱\" 页 LDPC 收敛轨迹; CLI ldpc-quant 曲线",
      "em3d_cli ldpc-quant --ntb 10",
      "4/6/8 位定点与浮点的 BLER 曲线, 6 位与浮点差 < 0.3 dB; 提交曲线并解释 4 位的地板",
      2, { { "M03.1", "offset min-sum 的 offset β 主要补偿什么?", "A. 量化噪声|B. min-sum 对外信息的高估|C. 信道估计误差|D. 码率", "B" },
           { "M03.2", "分层译码相对泛洪调度收敛大约快几倍?", NULL, "2±0.5" } } },
    { "M04", "速率匹配与 HARQ", "L2",
      "38.212 §5.4.2 循环缓冲 + 冗余版本 RV 起点 k0; IR 重传发送不同 RV, 接收端按位置软合并, 同一码块的有效码率逐次降低。",
      "k0(rv) = floor((a_rv·N_cb)/(66 Z_c))·Z_c (BG1, a = 0, 17, 33, 56);  RV 顺序 0, 2, 3, 1",
      "src/core/nr_tx.c:nr_rate_dematch_cb_accum; src/core/nr_phy.c:nr_run",
      "GUI 主工作台 Stg8 HARQ 逐次 CRC; CLI harq-compare",
      "em3d_cli harq-compare --ntb 10",
      "IR 的 BLER 曲线比 CC 左移, 低 SNR 处差异最大; 提交曲线并标出重传增益",
      1, { { "M04.1", "NR 默认的 RV 发送顺序是?", "A. 0,1,2,3|B. 0,2,3,1|C. 0,3,2,1|D. 0,0,0,0", "B" } } },
    { "M05", "OFDM 参数集与资源网格", "L1",
      "38.211 §4.2/§5.3 子载波间隔 15·2^μ kHz, 每 0.5 ms 边界的长 CP; PDSCH 网格里 DM-RS/PT-RS/数据 RE 按映射类型 A 排布。",
      "N_CP,l = 144·κ·2^−μ (+16κ 每 0.5 ms 首符号);  T_slot = 1 ms / 2^μ",
      "src/core/nr_grid.c:nr_cp_len; src/core/nr_grid.c:nr_ofdm_modulate",
      "GUI 实验室 \"时隙资源网格 (DM-RS/PT-RS)\" 页",
      "em3d_cli nr-grid --dmrs-type 2 --add-pos 2",
      "输出每符号 CP 长度与 DM-RS/数据 RE 统计; 提交资源网格图并核对 DM-RS 符号位置",
      2, { { "M05.1", "μ = 1 时一个时隙多长 (ms)?", NULL, "0.5±0" },
           { "M05.2", "DM-RS Type 1 单符号每 PRB 占几个 RE?", NULL, "6±0" } } },
    { "M06", "TR 38.901 信道与路损", "L1",
      "38.901 §7.4 给出 UMa/UMi/RMa/InH 路损、LOS 概率和阴影标准差, §7.7 给出 TDL/CDL 时延与角度表; 链路级用 TDL/CDL, 系统级用路损 + 阴影。",
      "UMa LOS: PL = 28 + 22 log10(d3D) + 20 log10(fc) (d ≤ d'BP);  NLOS: max(PL_LOS, 13.54 + 39.08 log10 d3D + 20 log10 fc − 0.6(h_UT − 1.5))",
      "src/core/chan38901.c:c38_pathloss_db; src/core/chan38901.c:c38_tdl_fading_init",
      "GUI 主工作台 RF 卡片 PL 视图; CLI pathloss / chan-model",
      "em3d_cli pathloss --scen uma --freq 3.5",
      "LOS/NLOS 路损随距离曲线与断点; 提交曲线并标出 d'BP",
      1, { { "M06.1", "UMa 3.5 GHz, h_BS = 25 m, h_UT = 1.5 m 的 d'BP 约多少米?", NULL, "1121±30" } } },
    { "M07", "冷启动小区搜索与 CFO", "L2",
      "PSS 时域互相关粗定时 + 部分相关 CFO 估计, SSS 频域检测 N_ID^(1); 捕获率随 SNR 和 CFO 范围变化。",
      "N_ID^cell = 3 N_ID^(1) + N_ID^(2);  Δf = ∠(Σ r2·conj(r1)) / (2π·T_half)",
      "src/core/nr_rx.c:nr_cell_search; src/core/nr_rx.c:nr_capture_rate",
      "GUI 实验室 \"同步估计与插值系数\" 页",
      "em3d_cli sync-sweep --chan tdl-c --snr -9:3:3 --trials 20",
      "捕获率-SNR 曲线 (Wilson 区间), −6 dB 以上接近 1; 提交曲线",
      1, { { "M07.1", "NR 的物理小区 ID 一共多少个?", NULL, "1008±0" } } },
    { "M08", "信道估计 LS / DFT / LMMSE", "L2",
      "DM-RS 处 LS 估计后插值; DFT 法在时域截断 CP 窗内的抽头去噪; LMMSE 用频域相关 R_hh 和噪声方差做维纳滤波。",
      "H_hat_LMMSE = R_hp (R_pp + σ² I)^{-1} H_hat_LS",
      "src/core/nr_ce.c:nr_compute_ce_interp_weights; src/core/nr_rx.c:nr_ce_stats",
      "GUI 主工作台 Step 3 CE 与 NMSE; CLI ce-compare / ce-stats",
      "em3d_cli ce-stats --snr 0:10:20 --ntb 5",
      "LMMSE 的 NMSE 低于 LS 约 3~6 dB, 高 SNR 时差距缩小; 提交 NMSE 分位数表",
      1, { { "M08.1", "高 SNR 下 LMMSE 与 LS 的 NMSE 差距会?", "A. 增大|B. 缩小|C. 不变|D. 反号", "B" } } },
    { "M09", "MIMO 检测与 IRC", "L2",
      "有色干扰下先用噪声协方差 R_nn 的 Cholesky 因子白化 (IRC), 再做 MMSE; 关掉白化退化为 MRC, 干扰方向上的损失很大。",
      "R_nn = L L^H;  H_w = L^-1 H, y_w = L^-1 y;  s_hat = (H_wᴴ H_w + I)⁻¹ H_wᴴ y_w",
      "src/core/mimo_rx.c:mimo_cholesky_decomp; src/core/mimo_rx.c:pds_mimo_detect_re",
      "GUI 主工作台 Step 5 Cholesky 白化; CLI ne-color-demo / mimo-compare",
      "em3d_cli ne-color-demo --ntb 5",
      "有色干扰下 IRC 的 BLER 明显低于 MRC; 提交两条曲线",
      1, { { "M09.1", "IRC 白化需要哪个量?", "A. 信道均值|B. 噪声加干扰协方差|C. 发射功率|D. 码率", "B" } } },
    { "M10", "外环链路自适应 OLLA", "L2",
      "按 SINR 估计选 MCS, 每个 ACK 把偏置减 Δ·BLER_t/(1−BLER_t), 每个 NACK 加 Δ, 长期 BLER 收敛到目标。",
      "Δ_down / Δ_up = BLER_t / (1 − BLER_t);  稳态 BLER = BLER_t",
      "src/core/nr_rx.c:nr_olla_update; src/core/nr_rx.c:nr_olla_select_mcs",
      "CLI olla 逐 TB 轨迹; GUI 系统级面板 OLLA 开关",
      "em3d_cli olla --target 0.1 --bias 3 --ntb 60",
      "偏置从 0 爬升到约 3 dB 后围绕它抖动, 后半段 BLER 接近 10%; 提交 offset 轨迹",
      1, { { "M10.1", "目标 BLER 10% 时 Δ_down/Δ_up 是多少?", NULL, "0.111±0.002" } } },
    { "M11", "射频损伤与 DPD", "L3",
      "记忆多项式 PA 产生带内 EVM 和带外 ACLR; ILA DPD 在后失真器上做最小二乘再复制为预失真器; 相噪、IQ、DC、SFO 各有补偿方法。",
      "y[n] = Σ_k Σ_m a_km x[n−m]|x[n−m]|^{2k};  IRR = 10 log10 |(1+g e^{jφ})/(1−g e^{jφ})|²",
      "src/core/nr_rf.c:nr_dpd_train; src/core/nr_rf.c:nr_rf_chain_run",
      "GUI \"4. 射频损伤\" 面板 TX DFE 实验; CLI rf-chain",
      "em3d_cli rf-chain --bo 8:4:16 --dpd both",
      "12 dB 回退时 DPD 把 ACLR 提高 10 dB 以上; 提交 EVM/ACLR-回退曲线",
      1, { { "M11.1", "回退低于 OFDM PAPR 时 DPD 收益受什么限制?", "A. 采样率|B. DAC 满幅限幅|C. 码率|D. 信道估计", "B" } } },
    { "M12", "定点化与 bit-true 模型", "L3",
      "每个模块给出输入/内部/输出格式和舍入/饱和方式; bit-true C 模型是 RTL 的黄金参考, 用 .vec 向量对拍; 全链路实现损耗 ≤ 0.2 dB。",
      "SQNR ≈ 6.02 W + 1.76 − PAPR (dB);  FFT 每级 >>1: 输出 = DFT / N",
      "src/core/fxp.c:fx_shift; src/core/fxp.c:fxb_fft",
      "GUI 实验室 \"数字IC定点与硬件权衡\" 页; CLI fx-table / fx-loss",
      "em3d_cli fx-table --prb 52",
      "8 个模块的位宽、乘加数、时延和时钟占用; 提交位宽表并说明 CNU 为何需要并行; 进阶: make rtl 让 hw/rtl 参考 RTL 与导出向量逐比特对拍, 读 Yosys 面积与 OpenSTA slack",
      1, { { "M12.1", "16 位满幅正弦的理论 SQNR 约多少 dB?", NULL, "98±1" } } },
    { "M13", "系统级: 关联、调度与边缘吞吐", "L3",
      "19 站 wrap-around 撒点, 按 RSRP 关联, 100% 负载下得几何 SINR; PF 调度在吞吐和公平间折中; 下倾决定过覆盖与覆盖空洞。",
      "PF: k* = argmax r_k(t)/R_bar_k;  R_bar_k ← (1 − 1/t_c) R_bar_k + r_k/t_c;  EESM: γ_eff = −β ln(1/N Σ e^{−γ_i/β})",
      "src/core/nr_sls.c:nr_sls_drop; src/core/nr_sls.c:nr_sls_run",
      "GUI \"4. 射频损伤 / 3D邻区基站\" 面板系统级子节点; CLI sls",
      "em3d_cli sls --rings 1 --ue 4 --tti 100",
      "PF 的小区吞吐和 5% 边缘吞吐都高于 RR, Max-C/I 边缘为 0; 提交三条吞吐 CDF",
      1, { { "M13.1", "Jain 公平指数在所有用户吞吐相等时等于?", NULL, "1±0" } } },
    { "M14", "BLER 统计与置信区间", "L1",
      "BLER 点是二项分布估计; 每点至少 100 个错误块或达到最大块数即停, 给 Wilson 区间, 否则比较两条曲线没有意义。",
      "n ≈ z²(1 − p)/(p ε²);  Wilson: (p_hat + z²/2n ± z√(p_hat(1−p_hat)/n + z²/4n²)) / (1 + z²/n)",
      "src/core/nr_phy.c:nr_wilson_ci; src/core/nr_phy.c:nr_run_until",
      "CLI nr-sweep 的 bler_lo95 / bler_hi95 列",
      "em3d_cli nr-sweep --chan awgn --mcs 9 --prb 6 --snr 0:2:4 --ntb 10 --min-err 5 --max-tb 40",
      "每行 lo ≤ BLER ≤ hi; 错误数少的点区间很宽; 提交带误差棒的曲线",
      1, { { "M14.1", "p = 0.1、相对误差 10%、z = 1.96 约需多少块?", NULL, "3457±60" } } },
};
#define N_MODULES ((int)(sizeof(k_modules) / sizeof(k_modules[0])))
int edu_module_count(void) { return N_MODULES; }
const EduModule *edu_module(int i) { return i >= 0 && i < N_MODULES ? &k_modules[i] : NULL; }

/* ================= 排障题库 ================= */
#define BASE "mcs=9;n_prb=12;snr_db=12"
static const EduProblem k_problems[] = {
    { "F01", "大传播时延下 64QAM 偶发误块", "L1",
      "首径时延 4 µs, 64QAM 高 SNR; CE 的 NMSE 比参考差约 10 dB, 均衡前相位沿子载波快速卷绕", "chan=awgn;mcs=27;n_prb=12;snr_db=30;delay_ns=4000;ce_mode=3",
      NR_FAULT_TIMING_OFF, "看 ce.h_ls 探针的相位随子载波是否线性卷绕", "首径定时没有去除 (remove_tau0 = 0), 传播时延在频域变成相位斜坡; 打开首径定时同步" },
    { "F02", "有频偏时 EVM 很大", "L1",
      "配置了 1.5 kHz CFO, 均衡后星座呈弧形拖尾, EVM 比参考高很多", "chan=awgn;" BASE ";cfo_hz=1500;cfo_comp_en=1",
      NR_FAULT_CFO_COMP_OFF, "看 out.cfo_est_hz 是否为 0、星座逐符号旋转", "CFO 估计/补偿模块未使能; 打开 cfo_comp_en" },
    { "F03", "定时偏移下高 SNR 仍有误块", "L1",
      "STO 8 个样点, 16QAM 高 SNR 下 BLER = 1, EVM 约 60%, 星座沿频率旋转", "chan=awgn;mcs=20;n_prb=12;snr_db=25;sto_samples=8;sto_comp_en=1;ce_mode=3",
      NR_FAULT_STO_COMP_OFF, "看均衡前星座相位随子载波的斜率", "STO 补偿未使能; 打开 sto_comp_en" },
    { "F04", "相噪下 BLER 地板", "L2",
      "−50 dBc/Hz 强相噪, 64QAM 30 dB 下 BLER = 1, 星座公共旋转 (CPE) 逐符号变化", "chan=awgn;mcs=27;n_prb=12;snr_db=30;phase_noise_dbc=-50;ptrs_en=1",
      NR_FAULT_PTRS_OFF, "看 cpe 读数和逐符号星座相位", "PT-RS 相位跟踪被关掉; 打开 ptrs_en" },
    { "F05", "有色干扰下双天线没有增益", "L2",
      "10 dB 定向干扰, 2 根接收天线, BLER 和单天线差不多", "chan=awgn;" BASE ";snr_db=6;n_rx=2;interf_inr_db=10;interf_aoa_rad=0.85;ne_mode=2",
      NR_FAULT_IRC_OFF, "看 NE 色噪检测标志与 Cholesky 因子是否为对角", "IRC 白化被旁路成 MRC; 去掉 mrc_en" },
    { "F06", "所有 TB 的 CRC 都错, 但星座很干净", "L1",
      "高 SNR, EVM 很低, CRC 全错, LDPC 每次都跑满迭代", "chan=awgn;" BASE,
      NR_FAULT_LLR_SIGN, "对比 llr.raw 与 llr.tx_bits: 符号是否整体相反", "LLR 符号约定取反 (把 ln P1/P0 当成 ln P0/P1); 统一为 LLR = ln P(0)/P(1)" },
    { "F07", "定点译码比浮点差很多", "L2",
      "6 位定点 LDPC, 中等 SNR 下 BLER 比浮点差一大截, LLR 截断率很高", "chan=awgn;" BASE ";snr_db=5;ldpc_q_bits=6;ldpc_q_frac=2",
      NR_FAULT_LLR_SCALE, "看 llr_clip_pct 与 llr.raw 的动态范围", "进译码器前 LLR 缩放错 8 倍, 6 位定点大量饱和; 按定点格式重新归一化" },
    { "F08", "星座干净、LLR 幅度正常, CRC 全错", "L2",
      "LLR 幅度合理, 但 llr.descr 与发送比特一半一致一半相反", "chan=awgn;" BASE,
      NR_FAULT_DESCR_CINIT, "对比 llr.raw 和 llr.descr 与 llr.tx_bits 的一致率", "解扰 c_init 错了一位 (RNTI/n_ID 拼接移位); 按 38.211 §7.3.1.1 重算 c_init" },
    { "F09", "均衡后星座像被镜像过", "L2",
      "CE 正常, 但数据星座点落在错误象限, BLER = 1", "chan=awgn;" BASE,
      NR_FAULT_IQ_SWAP, "看 eq.s_hat 与 eq.x_tx: 是否 s_hat ≈ j·conj(x)", "数据通路 I/Q 接反; 交换回来 (导频通路是对的, 所以 CE 看起来正常)" },
    { "F10", "高 SNR 下出现 BLER 地板", "L2",
      "SNR 继续升高 BLER 不降, EVM 有地板, 星座外圈被压扁", "chan=awgn;mcs=16;n_prb=12;snr_db=25;adc_bits=10",
      NR_FAULT_ADC_CLIP, "看 td 时域波形是否顶到满幅、外圈星座半径", "AGC 多给了约 12 dB, ADC 削波; 按目标 dBFS 重新设 AGC" },
    { "F11", "噪声估计偏高", "L2",
      "ne_est_var 比 10^(−SNR/10) 高约一倍, LMMSE CE 偏平滑", "chan=tdl_c;" BASE ";snr_db=10;ce_mode=3;ne_mode=1",
      NR_FAULT_NVAR_3DB, "对比 ne_est_var 与真值", "噪声方差估计多乘了 2 (3 dB); 检查差分估计的归一化系数" },
    { "F12", "HARQ 重传反而没用", "L2",
      "IR 4 次重传, 低 SNR 下 BLER 远高于参考; 首传结果与参考相同", "chan=awgn;" BASE ";snr_db=-2;harq_mode=2;max_retx=4",
      NR_FAULT_RV_ORDER, "看 harq_tx_crc 每次传输的结果: 第 2、3 次合并后反而更差", "接收端 RV 顺序写成 0,3,2,1, 与发端 0,2,3,1 不一致; 用规范顺序" },
    { "F13", "重传次数用满也收敛不了", "L2",
      "IR 重传, 每次传输像独立的一次首传, 没有合并增益", "chan=awgn;" BASE ";snr_db=-2;harq_mode=2;max_retx=4",
      NR_FAULT_HARQ_NO_COMBINE, "看 harq_tx_llr_abs: 合并后的 LLR 幅度是否随重传增大", "软合并缓冲在每次重传前被清零; 只在新 TB 时清零" },
    { "F14", "两层传输 BLER = 1, 单层正常", "L2",
      "2×2 两层, EVM 正常, CRC 全错; 改成单层就好", "chan=awgn;mcs=9;n_prb=12;snr_db=20;n_rx=2;n_layers=2",
      NR_FAULT_LAYER_SWAP, "看 llr.raw 每个 RE 的前 qm 个和后 qm 个 LLR 与发送比特的对应", "层解映射把层 0 和层 1 接反; 按 38.211 §7.3.1.3 层映射顺序解映射" },
    { "F15", "瀑布区整体右移 2 dB 以上", "L1",
      "星座和 LLR 都正常, BLER 曲线比参考差很多, 迭代数总是 1", "chan=awgn;" BASE ";snr_db=5",
      NR_FAULT_LDPC_ITER1, "看 avg_iters", "LDPC 最大迭代数被配置成 1; 恢复到 25 左右" },
    { "F16", "多径信道下 LS 估计相位乱跳", "L1",
      "TDL-C 300 ns + 首径时延 4 µs, LS 线性插值 CE, EVM 约 40%, NMSE 比参考差 9 dB", "chan=tdl_c;mcs=20;n_prb=12;snr_db=25;delay_ns=4000;ce_mode=1",
      NR_FAULT_TIMING_OFF, "看 ce.h_ls 的相位是否在 PRB 边界出现跳变", "首径时延没去除, 插值跨越 2π 卷绕; 打开首径定时同步" },
};
#define N_PROBLEMS ((int)(sizeof(k_problems) / sizeof(k_problems[0])))
int edu_problem_count(void) { return N_PROBLEMS; }
const EduProblem *edu_problem(int i) { return i >= 0 && i < N_PROBLEMS ? &k_problems[i] : NULL; }

int edu_problem_setup(const EduProblem *p, int with_fault, NrCfg *c, PathList *pl) {
    if (!p || !c || !pl) return -1;
    nr_default_cfg(c);
    char buf[512];
    snprintf(buf, sizeof(buf), "%s", p->setup);
    int chan = CHAN_PRESET_AWGN;
    double extra_delay_ns = 0.0;
    for (char *tok = strtok(buf, ";"); tok; tok = strtok(NULL, ";")) {
        char *eq = strchr(tok, '=');
        if (!eq) return -1;
        *eq = 0;
        if (!strcmp(tok, "chan")) {
            const char *v = eq + 1;
            chan = !strcmp(v, "awgn") ? CHAN_PRESET_AWGN : !strcmp(v, "two_ray") ? CHAN_PRESET_TWO_RAY
                 : !strcmp(v, "tdl_a") ? CHAN_PRESET_TDL_A_100NS : !strcmp(v, "tdl_c") ? CHAN_PRESET_TDL_C_300NS : -1;
            if (chan < 0) return -1;
        } else if (!strcmp(tok, "delay_ns")) {
            extra_delay_ns = atof(eq + 1);   /* 整体传播时延 (首径不在 0 时刻) */
        } else if (nr_cfg_set_str(c, tok, eq + 1)) return -1;
    }
    c->fault = with_fault ? p->fault : 0;
    chan_make_preset((ChanPreset)chan, 3.5, 42, pl);
    if (extra_delay_ns != 0.0) {
        if (pl->n == 0) {   /* 防御: 空路径表时补一条直射径 (AWGN 预设本身已有 1 条) */
            memset(&pl->p[0], 0, sizeof(pl->p[0]));
            pl->n = 1;
        }
        for (int i = 0; i < pl->n; i++) pl->p[i].delay_ns += extra_delay_ns;
        pl->tau0_ns += extra_delay_ns;
    }
    return 0;
}

int edu_problem_measure(const EduProblem *p, int with_fault, int n_tb, EduSymptom *s) {
    NrCfg c;
    PathList pl;
    if (!s || n_tb <= 0 || edu_problem_setup(p, with_fault, &c, &pl)) return -1;
    memset(s, 0, sizeof(*s));
    NrResult *r = (NrResult *)malloc(sizeof(NrResult));
    if (!r) return -1;
    int err = 0, err1 = 0;
    const uint64_t s0 = c.seed;
    for (int i = 0; i < n_tb; i++) {
        c.seed = s0 + 0x9E3779B97F4A7C15ULL * (uint64_t)i;   /* 参考与故障用同一组 TB 种子 */
        if (nr_run(&c, &pl, r)) { free(r); return -1; }
        err += !r->crc_ok;
        err1 += !r->harq_tx_crc[0];
        s->evm_pct += r->evm_pct; s->post_sinr_db += r->post_sinr_db; s->ce_mse_db += r->ce_mse_db;
        s->ne_est_var += r->ne_est_var; s->llr_mean_abs += r->llr_mean_abs;
    }
    s->n_tb = n_tb;
    s->bler = (double)err / n_tb; s->bler_first_tx = (double)err1 / n_tb;
    s->evm_pct /= n_tb; s->post_sinr_db /= n_tb; s->ce_mse_db /= n_tb; s->ne_est_var /= n_tb; s->llr_mean_abs /= n_tb;
    free(r);
    return 0;
}

/* ================= 评分 ================= */

static int grade_crc(EduSlotGrade *g) {
    EduCrcFn f = (EduCrcFn)g_slots[0].fn; if (!f) f = edu_ref_crc24a;
    uint8_t b[600];
    memset(b, 0, sizeof(b));
    g->l1_total = 3;
    g->l1_pass += f(b, 100) == 0;                 /* 全零消息的 CRC 为 0 */
    b[0] = 1;
    g->l1_pass += f(b, 1) == 0x864CFBu;           /* D^24 mod g(D) */
    Em3dRng r = { 77 };
    for (int i = 0; i < 64; i++) b[i] = (uint8_t)(em3d_rng_u64(&r) & 1);
    uint32_t c = f(b, 64);
    for (int k = 0; k < 24; k++) b[64 + k] = (uint8_t)((c >> (23 - k)) & 1);
    g->l1_pass += f(b, 88) == 0;                  /* 附上 CRC 后整体余数为 0 */
    g->l2_total = 200; g->l2_first_bad = -1;
    for (int t = 0; t < 200; t++) {
        int n = 1 + (int)(em3d_rng_u64(&r) % 512);
        for (int i = 0; i < n; i++) b[i] = (uint8_t)(em3d_rng_u64(&r) & 1);
        uint32_t got = f(b, n), want = edu_ref_crc24a(b, n);
        if (got == want) g->l2_pass++;
        else if (g->l2_first_bad < 0) { g->l2_first_bad = t; g->l2_got = got; g->l2_want = want; }
    }
    return 0;
}

static int grade_gold(EduSlotGrade *g) {
    EduGoldFn f = (EduGoldFn)g_slots[1].fn; if (!f) f = edu_ref_gold;
    uint8_t a[256], b[256];
    g->l1_total = 3;
    f(0x1234u, 256, a);
    int bin = 1; for (int i = 0; i < 256; i++) bin &= a[i] <= 1;
    g->l1_pass += bin;                                         /* 只输出 0/1 */
    f(0x1234u, 256, b);
    g->l1_pass += !memcmp(a, b, 256);                          /* 确定性 */
    int ones = 0; for (int i = 0; i < 256; i++) ones += a[i];
    g->l1_pass += ones > 96 && ones < 160;                     /* 近似平衡 */
    Em3dRng r = { 91 };
    g->l2_total = 100; g->l2_first_bad = -1;
    for (int t = 0; t < 100; t++) {
        uint32_t ci = (uint32_t)(em3d_rng_u64(&r) & 0x7FFFFFFFu);
        f(ci, 256, a); edu_ref_gold(ci, 256, b);
        int bad = -1; for (int i = 0; i < 256; i++) if (a[i] != b[i]) { bad = i; break; }
        if (bad < 0) g->l2_pass++;
        else if (g->l2_first_bad < 0) { g->l2_first_bad = t; g->l2_got = a[bad]; g->l2_want = b[bad]; }
    }
    return 0;
}

static int grade_llr(EduSlotGrade *g) {
    EduLlrFn f = (EduLlrFn)g_slots[2].fn; if (!f) f = edu_ref_llr;
    const float s = 0.70710678f;
    float iq[2] = { s, s }, l[8], l2[8];
    g->l1_total = 3;
    f(iq, 1, 2, 0.5f, l);
    g->l1_pass += l[0] > 0 && l[1] > 0;                        /* QPSK (+,+) 对应比特 00 → LLR > 0 */
    f(iq, 1, 2, 1.0f, l2);
    g->l1_pass += fabsf(l2[0] - 0.5f * l[0]) < 1e-4f * fabsf(l[0]) + 1e-6f;   /* LLR ∝ 1/σ² */
    iq[0] = -s;
    f(iq, 1, 2, 0.5f, l);
    g->l1_pass += l[0] < 0 && l[1] > 0;                        /* I 轴为偶数位 */
    Em3dRng r = { 5 };
    g->l2_total = 120; g->l2_first_bad = -1;
    for (int t = 0; t < 120; t++) {
        const int qm = 2 << (t % 3);   /* 2, 4, 8 */
        float x[2], a[8], b[8];
        double z0, z1; em3d_rng_gauss2(&r, &z0, &z1);
        x[0] = (float)z0; x[1] = (float)z1;
        const float nv = 0.05f + (float)em3d_rng_u01(&r);
        f(x, 1, qm, nv, a); edu_ref_llr(x, 1, qm, nv, b);
        int bad = -1;
        for (int k = 0; k < qm; k++) if (fabsf(a[k] - b[k]) > 1e-3f * (1.0f + fabsf(b[k]))) { bad = k; break; }
        if (bad < 0) g->l2_pass++;
        else if (g->l2_first_bad < 0) { g->l2_first_bad = t; g->l2_got = a[bad]; g->l2_want = b[bad]; }
    }
    return 0;
}

static int grade_fft(EduSlotGrade *g) {
    EduFftFn f = (EduFftFn)g_slots[3].fn; if (!f) f = edu_ref_fft;
    float x[2 * 64], y[2 * 64], z[2 * 64];
    g->l1_total = 3;
    memset(x, 0, sizeof(x)); x[0] = 1.0f;
    f(x, y, 16);
    int ok = 1; for (int k = 0; k < 16; k++) ok &= fabsf(y[2 * k] - 1) < 1e-5f && fabsf(y[2 * k + 1]) < 1e-5f;
    g->l1_pass += ok;                                          /* 冲激 → 全 1 */
    for (int n = 0; n < 16; n++) { x[2 * n] = 1; x[2 * n + 1] = 0; }
    f(x, y, 16);
    ok = fabsf(y[0] - 16) < 1e-4f; for (int k = 1; k < 16; k++) ok &= fabsf(y[2 * k]) < 1e-4f && fabsf(y[2 * k + 1]) < 1e-4f;
    g->l1_pass += ok;                                          /* 直流 → 只有 bin 0 = N */
    for (int n = 0; n < 8; n++) { x[2 * n] = (float)cos(2 * 3.14159265358979 * n / 8); x[2 * n + 1] = (float)sin(2 * 3.14159265358979 * n / 8); }
    f(x, y, 8);
    g->l1_pass += fabsf(y[2] - 8) < 1e-4f && fabsf(y[14]) < 1e-4f;   /* e^{+j2πn/N} → bin 1 (符号约定) */
    Em3dRng r = { 13 };
    g->l2_total = 60; g->l2_first_bad = -1;
    for (int t = 0; t < 60; t++) {
        const int n = 4 << (t % 5);   /* 4..64 */
        for (int i = 0; i < 2 * n; i++) x[i] = (float)(2 * em3d_rng_u01(&r) - 1);
        f(x, y, n); edu_ref_fft(x, z, n);
        int bad = -1;
        for (int i = 0; i < 2 * n; i++) if (fabsf(y[i] - z[i]) > 1e-3f * (1.0f + sqrtf((float)n))) { bad = i; break; }
        if (bad < 0) g->l2_pass++;
        else if (g->l2_first_bad < 0) { g->l2_first_bad = t; g->l2_got = y[bad]; g->l2_want = z[bad]; }
    }
    return 0;
}

static int grade_cnu(EduSlotGrade *g) {
    EduCnuFn f = (EduCnuFn)g_slots[4].fn; if (!f) f = edu_ref_cnu;
    const float in[3] = { 2.0f, -0.5f, 1.5f };
    float o[19], w[19], x[19];
    g->l1_total = 3;
    f(in, 3, 0.0f, o);
    g->l1_pass += fabsf(o[0] + 0.5f) < 1e-6f && fabsf(o[1] - 1.5f) < 1e-6f && fabsf(o[2] + 0.5f) < 1e-6f;   /* 其余输入的符号积 × 其余最小幅度 */
    f(in, 3, 0.25f, o);
    g->l1_pass += fabsf(o[0] + 0.25f) < 1e-6f && fabsf(o[1] - 1.25f) < 1e-6f;                             /* 幅度减 offset */
    f(in, 3, 1.0f, o);
    g->l1_pass += o[0] == 0.0f && fabsf(o[1] - 0.5f) < 1e-6f;                                               /* 减到 0 为止, 不翻符号 */
    Em3dRng r = { 17 };
    g->l2_total = 150; g->l2_first_bad = -1;
    for (int t = 0; t < 150; t++) {
        const int deg = 3 + (int)(em3d_rng_u64(&r) % 17);
        for (int i = 0; i < deg; i++) x[i] = (float)(8 * em3d_rng_u01(&r) - 4);
        const float off = (float)(0.5 * em3d_rng_u01(&r));
        f(x, deg, off, o); edu_ref_cnu(x, deg, off, w);
        int bad = -1;
        for (int i = 0; i < deg; i++) if (fabsf(o[i] - w[i]) > 1e-5f) { bad = i; break; }
        if (bad < 0) g->l2_pass++;
        else if (g->l2_first_bad < 0) { g->l2_first_bad = t; g->l2_got = o[bad]; g->l2_want = w[bad]; }
    }
    return 0;
}

static double link_bler(int n_tb) {
    NrCfg c; nr_default_cfg(&c);
    c.mcs = 9; c.n_prb = 25; c.snr_db = 10.0;   /* TBS > 3824 -> TB CRC 用 CRC24A (学员插槽生效) */
    PathList pl; chan_make_preset(CHAN_PRESET_AWGN, 3.5, 42, &pl);
    NrResult *r = (NrResult *)malloc(sizeof(NrResult));
    if (!r) return NAN;
    int err = 0;
    for (int i = 0; i < n_tb; i++) {
        c.seed = 20261204ULL + (uint64_t)i * 7919ULL;
        if (nr_run(&c, &pl, r)) { free(r); return NAN; }
        err += !r->crc_ok;
    }
    free(r);
    return (double)err / n_tb;
}

int edu_grade_slot(int i, int n_tb, EduSlotGrade *g) {
    if (!g || i < 0 || i >= N_SLOTS) return -1;
    memset(g, 0, sizeof(*g));
    g->l2_first_bad = -1;
    switch (i) {
    case 0: grade_crc(g); break;
    case 1: grade_gold(g); break;
    case 2: grade_llr(g); break;
    case 3: grade_fft(g); break;
    default: grade_cnu(g); break;
    }
    g->max_score = 10.0;
    g->score = 3.0 * g->l1_pass / g->l1_total + 4.0 * g->l2_pass / g->l2_total;
    if (i <= 1) {   /* crc24a / gold 接入 nr_phy 接收端 */
        g->l3_applicable = 1;
        /* 隔离: 学员链路只接入被评插槽, 参考链路全部用内置实现 */
        void *saved[N_SLOTS];
        for (int k = 0; k < N_SLOTS; k++) { saved[k] = g_slots[k].fn; if (k != i) g_slots[k].fn = NULL; }
        g->l3_bler = link_bler(n_tb > 0 ? n_tb : 4);
        g_slots[i].fn = NULL;
        g->l3_ref_bler = link_bler(n_tb > 0 ? n_tb : 4);
        for (int k = 0; k < N_SLOTS; k++) g_slots[k].fn = saved[k];
        g->l3_pass = isfinite(g->l3_bler) && g->l3_bler <= g->l3_ref_bler + 0.05;
        g->score += g->l3_pass ? 3.0 : 0.0;
    } else {
        g->score *= 10.0 / 7.0;   /* 无链路层: 前两层按比例折算到 10 分 */
    }
    return 0;
}

/* ---- JSON 输出 ---- */
typedef struct { char *p; size_t cap, n; } Sb;
static void sb_put(Sb *b, const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    char tmp[1024];
    int k = vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    if (k < 0) return;
    if ((size_t)k >= sizeof(tmp)) k = (int)sizeof(tmp) - 1;
    for (int i = 0; i < k; i++) { if (b->n + 1 < b->cap) b->p[b->n] = tmp[i]; b->n++; }
    if (b->cap) b->p[b->n < b->cap ? b->n : b->cap - 1] = 0;
}
static void sb_str(Sb *b, const char *s) {
    sb_put(b, "\"");
    for (; s && *s; s++) {
        if (*s == '"' || *s == '\\') sb_put(b, "\\%c", *s);
        else if ((unsigned char)*s < 0x20) sb_put(b, "\\u%04x", (unsigned char)*s);
        else sb_put(b, "%c", *s);
    }
    sb_put(b, "\"");
}
static double jnum(double v) { return isfinite(v) ? v : -1.0; }

static int toupper_ascii(int c) { return (c >= 'a' && c <= 'z') ? c - 32 : c; }

static int quiz_ok(const EduQuiz *q, const char *ans) {
    if (!ans || !*ans) return 0;
    if (q->options) return toupper_ascii(ans[0]) == q->answer[0];
    double want = atof(q->answer), tol = 0.0;
    const char *pm = strstr(q->answer, "±");
    if (pm) tol = atof(pm + strlen("±"));
    char *end = NULL;
    double v = strtod(ans, &end);
    return end != ans && fabs(v - want) <= tol + 1e-12;
}

int edu_answers_template(char *out, size_t cap) {
    Sb b = { out, cap, 0 };
    if (cap) out[0] = 0;
    sb_put(&b, "{\n  \"student\": \"\",\n  \"faults\": {");
    for (int i = 0; i < N_PROBLEMS; i++) sb_put(&b, "%s\n    \"%s\": \"\"", i ? "," : "", k_problems[i].id);
    sb_put(&b, "\n  },\n  \"quiz\": {");
    int first = 1;
    for (int m = 0; m < N_MODULES; m++)
        for (int q = 0; q < k_modules[m].n_quiz; q++) { sb_put(&b, "%s\n    \"%s\": \"\"", first ? "" : ",", k_modules[m].quiz[q].id); first = 0; }
    sb_put(&b, "\n  }\n}\n");
    return (int)b.n;
}

int edu_grade_all(const char *answers, int n_tb, char *out, size_t cap, double *score, double *max_score) {
    Em3dJson *doc = NULL;
    const Em3dJsonNode *root = NULL, *jf = NULL, *jq = NULL, *js = NULL;
    if (answers) {
        char err[256];
        doc = em3d_json_parse(answers, strlen(answers), err, sizeof(err));
        if (!doc) return -1;
        root = em3d_json_root(doc);
        if (!root || root->type != EM3D_JSON_OBJECT) { em3d_json_free(doc); return -1; }
        jf = em3d_json_get(root, "faults"); jq = em3d_json_get(root, "quiz"); js = em3d_json_get(root, "student");
    }
    Sb b = { out, cap, 0 };
    if (cap) out[0] = 0;
    double tot = 0, mx = 0;
    sb_put(&b, "{\n  \"em3d_grade\": 1,\n  \"git\": "); sb_str(&b, em3d_git_hash());
    sb_put(&b, ",\n  \"student\": "); sb_str(&b, js && js->type == EM3D_JSON_STRING ? js->str : "");
    sb_put(&b, ",\n  \"slots\": [");
    for (int i = 0; i < N_SLOTS; i++) {
        EduSlotGrade g;
        edu_grade_slot(i, n_tb, &g);
        tot += g.score; mx += g.max_score;
        sb_put(&b, "%s\n    {\"name\": ", i ? "," : ""); sb_str(&b, g_slots[i].name);
        sb_put(&b, ", \"student_impl\": %s, \"l1\": {\"pass\": %d, \"total\": %d}, \"l2\": {\"pass\": %d, \"total\": %d, \"first_mismatch\": ",
               g_slots[i].fn ? "true" : "false", g.l1_pass, g.l1_total, g.l2_pass, g.l2_total);
        if (g.l2_first_bad >= 0) sb_put(&b, "{\"vector\": %d, \"got\": %.9g, \"want\": %.9g}", g.l2_first_bad, g.l2_got, g.l2_want);
        else sb_put(&b, "null");
        if (g.l3_applicable) sb_put(&b, "}, \"l3\": {\"bler\": %.4f, \"ref_bler\": %.4f, \"pass\": %s}", jnum(g.l3_bler), jnum(g.l3_ref_bler), g.l3_pass ? "true" : "false");
        else sb_put(&b, "}, \"l3\": null");
        sb_put(&b, ", \"score\": %.3f, \"max\": %.1f}", g.score, g.max_score);
    }
    sb_put(&b, "\n  ],\n  \"faults\": [");
    int nf = 0;
    for (int i = 0; i < N_PROBLEMS; i++) {
        const EduProblem *p = &k_problems[i];
        const Em3dJsonNode *a = jf ? em3d_json_get(jf, p->id) : NULL;
        const char *ans = a && a->type == EM3D_JSON_STRING ? a->str : "";
        const int ok = *ans && !strcmp(ans, nr_fault_name(p->fault));
        mx += 1; tot += ok; nf += ok;
        sb_put(&b, "%s\n    {\"id\": \"%s\", \"answer\": ", i ? "," : "", p->id); sb_str(&b, ans);
        sb_put(&b, ", \"correct\": %s%s", ok ? "true" : "false", ok ? ", \"fix\": " : "");
        if (ok) sb_str(&b, p->fix);
        sb_put(&b, "}");
    }
    sb_put(&b, "\n  ],\n  \"quiz\": [");
    int first = 1, nq = 0;
    for (int m = 0; m < N_MODULES; m++)
        for (int q = 0; q < k_modules[m].n_quiz; q++) {
            const EduQuiz *z = &k_modules[m].quiz[q];
            const Em3dJsonNode *a = jq ? em3d_json_get(jq, z->id) : NULL;
            char nb[64] = "";
            const char *ans = "";
            if (a && a->type == EM3D_JSON_STRING) ans = a->str;
            else if (a && a->type == EM3D_JSON_NUMBER) { snprintf(nb, sizeof(nb), "%.10g", a->num); ans = nb; }
            const int ok = quiz_ok(z, ans);
            mx += 1; tot += ok; nq += ok;
            sb_put(&b, "%s\n    {\"id\": \"%s\", \"answer\": ", first ? "" : ",", z->id); sb_str(&b, ans);
            sb_put(&b, ", \"correct\": %s}", ok ? "true" : "false");
            first = 0;
        }
    sb_put(&b, "\n  ],\n  \"faults_correct\": %d, \"quiz_correct\": %d,\n  \"score\": %.3f,\n  \"max_score\": %.1f\n}\n", nf, nq, tot, mx);
    if (doc) em3d_json_free(doc);
    if (score) *score = tot;
    if (max_score) *max_score = mx;
    return (int)b.n;
}
