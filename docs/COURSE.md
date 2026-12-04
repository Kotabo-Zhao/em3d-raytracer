# 课程模块与排障题库

本页由 `tools/gen_course_docs.py` 从 `em3d_cli edu` 的输出生成，内容来源是 `src/core/edu.c`，不要手改。

## 课程模块

| 模块 | 级别 | 标题 |
| --- | --- | --- |
| [M01](#m01) | L1 | 调制与 AWGN 下的 LLR |
| [M02](#m02) | L1 | CRC 与 Gold 加扰 |
| [M03](#m03) | L2 | LDPC 分层 min-sum 译码 |
| [M04](#m04) | L2 | 速率匹配与 HARQ |
| [M05](#m05) | L1 | OFDM 参数集与资源网格 |
| [M06](#m06) | L1 | TR 38.901 信道与路损 |
| [M07](#m07) | L2 | 冷启动小区搜索与 CFO |
| [M08](#m08) | L2 | 信道估计 LS / DFT / LMMSE |
| [M09](#m09) | L2 | MIMO 检测与 IRC |
| [M10](#m10) | L2 | 外环链路自适应 OLLA |
| [M11](#m11) | L3 | 射频损伤与 DPD |
| [M12](#m12) | L3 | 定点化与 bit-true 模型 |
| [M13](#m13) | L3 | 系统级: 关联、调度与边缘吞吐 |
| [M14](#m14) | L1 | BLER 统计与置信区间 |

### M01

**调制与 AWGN 下的 LLR**（L1）

- **原理**: 38.211 §5.1 用 Gray 映射把 qm 个比特映到 I/Q 两轴的 PAM 电平; 接收端 max-log 近似只看每个比特取 0/1 时最近的星座点, 得到软信息 LLR。
- **公式**: LLR_b = (min_{s:b=1}|r-s|² − min_{s:b=0}|r-s|²) / σ²;  QPSK: LLR = 2√2·Re(r)/σ²
- **代码**: src/core/nr_tx.c:nr_mod_map; src/core/nr_tx.c:nr_demod_maxlog
- **可视化**: GUI 主工作台 Stg6 均衡后星座 + LLR 直方图; 10 关教学第 8 关 LLR 沙盒
- **实验**:

  ```sh
  em3d_cli nr-sweep --chan awgn --mcs 9 --prb 6 --snr -2:2:6 --ntb 10
  ```

- **预期**: BLER 随 SNR 陡降 (瀑布区约 1 dB 宽); 提交 BLER 曲线和 2 dB 处的 LLR 直方图 (探针 --dump)
- **动画**: a01.constellation 星座与 LLR 随 SNR 变化 (em3d_cli anim run a01.constellation --html a01.constellation.html; GUI 课程模块 → 动画)
- **动画**: s06.llr 软解调 max-log LLR (em3d_cli anim run s06.llr --html s06.llr.html; GUI 课程模块 → 动画)
- **自测 M01.1**: QPSK 在 σ² 翻倍时 LLR 幅度如何变化?  A. 不变 ｜ B. 减半 ｜ C. 翻倍 ｜ D. 变为平方
- **自测 M01.2**: 16QAM 每个符号几个比特?

### M02

**CRC 与 Gold 加扰**（L1）

- **原理**: 38.212 §5.1 CRC24A 检测 TB 错误; 38.211 §5.2.1 Gold 序列 (两个 31 级 m 序列异或, 预跑 Nc = 1600) 对编码比特加扰, c_init 由 RNTI 和 n_ID 决定。
- **公式**: CRC: p(D) = a(D)·D^24 mod g(D);  c(n) = (x1(n+Nc) + x2(n+Nc)) mod 2, x2 初值 = c_init
- **代码**: src/core/nr_tx.c:nr_crc24a; src/core/rawce.c:gold_generate
- **可视化**: GUI 实验室 "芯片 PPA / RTL 向量" 页; CLI fx-vectors 的 crc/scrambler 向量
- **实验**:

  ```sh
  em3d_cli fx-vectors --module scrambler --n 64 --dir vec_m02
  ```

- **预期**: 导出的 scrambler_out.vec 与自己写的 Gold 生成器逐比特一致; 提交对拍脚本输出
- **动画**: a02.crc_gold CRC24A 寄存器与 Gold 加扰逐比特 (em3d_cli anim run a02.crc_gold --html a02.crc_gold.html; GUI 课程模块 → 动画)
- **动画**: s03.crc CRC 移位寄存器逐比特 (em3d_cli anim run s03.crc --html s03.crc.html; GUI 课程模块 → 动画)
- **动画**: s04.gold Gold 序列: 装载、预跑与输出 (em3d_cli anim run s04.gold --html s04.gold.html; GUI 课程模块 → 动画)
- **自测 M02.1**: Gold 序列为什么要预跑 1600 拍?  A. 满足帧长 ｜ B. 让不同 c_init 的序列去相关 ｜ C. 降低功耗 ｜ D. 规范没有要求
- **自测 M02.2**: CRC24A 的生成多项式有几阶?

### M03

**LDPC 分层 min-sum 译码**（L2）

- **原理**: 38.212 §5.3.2 准循环 LDPC (BG1/BG2, 提升因子 Z); 分层调度按行块更新, 校验节点用 offset min-sum 近似 tanh 规则。
- **公式**: L_ij = Π sgn(q) · max(min|q| − β, 0);  后验 = 信道 LLR + Σ 校验信息
- **代码**: src/core/nrldpc.c:nrldpc_decode_algo; src/core/nrldpc.c:nrldpc_decode_fixed
- **可视化**: GUI 实验室 "高阶工程图谱" 页 LDPC 收敛轨迹; CLI ldpc-quant 曲线
- **实验**:

  ```sh
  em3d_cli ldpc-quant --ntb 10
  ```

- **预期**: 4/6/8 位定点与浮点的 BLER 曲线, 6 位与浮点差 < 0.3 dB; 提交曲线并解释 4 位的地板
- **动画**: a03.ldpc_iter LDPC 分层 min-sum 逐轮收敛 (em3d_cli anim run a03.ldpc_iter --html a03.ldpc_iter.html; GUI 课程模块 → 动画)
- **动画**: s02.ldpc74 Hamming(7,4) 分层 offset min-sum (em3d_cli anim run s02.ldpc74 --html s02.ldpc74.html; GUI 课程模块 → 动画)
- **动画**: s10.ldpc NR LDPC 分层 min-sum (小 Zc) (em3d_cli anim run s10.ldpc --html s10.ldpc.html; GUI 课程模块 → 动画)
- **动画**: s11.polar Polar SC: f/g 与冻结位 (em3d_cli anim run s11.polar --html s11.polar.html; GUI 课程模块 → 动画)
- **动画**: s19.turbo Turbo 迭代译码与 EXIT (em3d_cli anim run s19.turbo --html s19.turbo.html; GUI 课程模块 → 动画)
- **自测 M03.1**: offset min-sum 的 offset β 主要补偿什么?  A. 量化噪声 ｜ B. min-sum 对外信息的高估 ｜ C. 信道估计误差 ｜ D. 码率
- **自测 M03.2**: 分层译码相对泛洪调度收敛大约快几倍?

### M04

**速率匹配与 HARQ**（L2）

- **原理**: 38.212 §5.4.2 循环缓冲 + 冗余版本 RV 起点 k0; IR 重传发送不同 RV, 接收端按位置软合并, 同一码块的有效码率逐次降低。
- **公式**: k0(rv) = floor((a_rv·N_cb)/(66 Z_c))·Z_c (BG1, a = 0, 17, 33, 56);  RV 顺序 0, 2, 3, 1
- **代码**: src/core/nr_tx.c:nr_rate_dematch_cb_accum; src/core/nr_phy.c:nr_run
- **可视化**: GUI 主工作台 Stg8 HARQ 逐次 CRC; CLI harq-compare
- **实验**:

  ```sh
  em3d_cli harq-compare --ntb 10
  ```

- **预期**: IR 的 BLER 曲线比 CC 左移, 低 SNR 处差异最大; 提交曲线并标出重传增益
- **动画**: a04.harq_ir 环形缓冲速率匹配与 IR 重传 (em3d_cli anim run a04.harq_ir --html a04.harq_ir.html; GUI 课程模块 → 动画)
- **动画**: s05.rm 速率匹配: 环形缓冲与 RV (em3d_cli anim run s05.rm --html s05.rm.html; GUI 课程模块 → 动画)
- **自测 M04.1**: NR 默认的 RV 发送顺序是?  A. 0,1,2,3 ｜ B. 0,2,3,1 ｜ C. 0,3,2,1 ｜ D. 0,0,0,0

### M05

**OFDM 参数集与资源网格**（L1）

- **原理**: 38.211 §4.2/§5.3 子载波间隔 15·2^μ kHz, 每 0.5 ms 边界的长 CP; PDSCH 网格里 DM-RS/PT-RS/数据 RE 按映射类型 A 排布。
- **公式**: N_CP,l = 144·κ·2^−μ (+16κ 每 0.5 ms 首符号);  T_slot = 1 ms / 2^μ
- **代码**: src/core/nr_grid.c:nr_cp_len; src/core/nr_grid.c:nr_ofdm_modulate
- **可视化**: GUI 实验室 "时隙资源网格 (DM-RS/PT-RS)" 页
- **实验**:

  ```sh
  em3d_cli nr-grid --dmrs-type 2 --add-pos 2
  ```

- **预期**: 输出每符号 CP 长度与 DM-RS/数据 RE 统计; 提交资源网格图并核对 DM-RS 符号位置
- **动画**: a05.grid PDSCH 资源网格逐符号填充 (em3d_cli anim run a05.grid --html a05.grid.html; GUI 课程模块 → 动画)
- **动画**: s01.fft8 8 点 FFT: 位反转与逐级蝶形 (em3d_cli anim run s01.fft8 --html s01.fft8.html; GUI 课程模块 → 动画)
- **自测 M05.1**: μ = 1 时一个时隙多长 (ms)?
- **自测 M05.2**: DM-RS Type 1 单符号每 PRB 占几个 RE?

### M06

**TR 38.901 信道与路损**（L1）

- **原理**: 38.901 §7.4 给出 UMa/UMi/RMa/InH 路损、LOS 概率和阴影标准差, §7.7 给出 TDL/CDL 时延与角度表; 链路级用 TDL/CDL, 系统级用路损 + 阴影。
- **公式**: UMa LOS: PL = 28 + 22 log10(d3D) + 20 log10(fc) (d ≤ d'BP);  NLOS: max(PL_LOS, 13.54 + 39.08 log10 d3D + 20 log10 fc − 0.6(h_UT − 1.5))
- **代码**: src/core/chan38901.c:c38_pathloss_db; src/core/chan38901.c:c38_tdl_fading_init
- **可视化**: GUI 主工作台 RF 卡片 PL 视图; CLI pathloss / chan-model
- **实验**:

  ```sh
  em3d_cli pathloss --scen uma --freq 3.5
  ```

- **预期**: LOS/NLOS 路损随距离曲线与断点; 提交曲线并标出 d'BP
- **动画**: a06.pathloss TR 38.901 路损、LOS 概率与断点距离 (em3d_cli anim run a06.pathloss --html a06.pathloss.html; GUI 课程模块 → 动画)
- **动画**: s07.bvh BVH 构建 (分箱 SAH) (em3d_cli anim run s07.bvh --html s07.bvh.html; GUI 课程模块 → 动画)
- **动画**: s08.tri 射线–三角形求交 (Möller–Trumbore) (em3d_cli anim run s08.tri --html s08.tri.html; GUI 课程模块 → 动画)
- **动画**: s09.traverse BVH 遍历与剪枝 (em3d_cli anim run s09.traverse --html s09.traverse.html; GUI 课程模块 → 动画)
- **动画**: s18.sbr 射线弹跳 (SBR): 反射与接收 (em3d_cli anim run s18.sbr --html s18.sbr.html; GUI 课程模块 → 动画)
- **自测 M06.1**: UMa 3.5 GHz, h_BS = 25 m, h_UT = 1.5 m 的 d'BP 约多少米?

### M07

**冷启动小区搜索与 CFO**（L2）

- **原理**: PSS 时域互相关粗定时 + 部分相关 CFO 估计, SSS 频域检测 N_ID^(1); 捕获率随 SNR 和 CFO 范围变化。
- **公式**: N_ID^cell = 3 N_ID^(1) + N_ID^(2);  Δf = ∠(Σ r2·conj(r1)) / (2π·T_half)
- **代码**: src/core/nr_rx.c:nr_cell_search; src/core/nr_rx.c:nr_capture_rate
- **可视化**: GUI 实验室 "同步估计与插值系数" 页
- **实验**:

  ```sh
  em3d_cli sync-sweep --chan tdl-c --snr -9:3:3 --trials 20
  ```

- **预期**: 捕获率-SNR 曲线 (Wilson 区间), −6 dB 以上接近 1; 提交曲线
- **动画**: a07.cell_search 冷启动小区搜索: CFO 扫描 (em3d_cli anim run a07.cell_search --html a07.cell_search.html; GUI 课程模块 → 动画)
- **动画**: s13.pss PSS 相关峰与 CFO 估计 (em3d_cli anim run s13.pss --html s13.pss.html; GUI 课程模块 → 动画)
- **自测 M07.1**: NR 的物理小区 ID 一共多少个?

### M08

**信道估计 LS / DFT / LMMSE**（L2）

- **原理**: DM-RS 处 LS 估计后插值; DFT 法在时域截断 CP 窗内的抽头去噪; LMMSE 用频域相关 R_hh 和噪声方差做维纳滤波。
- **公式**: H_hat_LMMSE = R_hp (R_pp + σ² I)^{-1} H_hat_LS
- **代码**: src/core/nr_ce.c:nr_compute_ce_interp_weights; src/core/nr_rx.c:nr_ce_stats
- **可视化**: GUI 主工作台 Step 3 CE 与 NMSE; CLI ce-compare / ce-stats
- **实验**:

  ```sh
  em3d_cli ce-stats --snr 0:10:20 --ntb 5
  ```

- **预期**: LMMSE 的 NMSE 低于 LS 约 3~6 dB, 高 SNR 时差距缩小; 提交 NMSE 分位数表
- **动画**: a08.ce 信道估计: 真实 vs 估计随 SNR (em3d_cli anim run a08.ce --html a08.ce.html; GUI 课程模块 → 动画)
- **动画**: s12.ce 信道估计: LS → DFT 去噪 → LMMSE (em3d_cli anim run s12.ce --html s12.ce.html; GUI 课程模块 → 动画)
- **自测 M08.1**: 高 SNR 下 LMMSE 与 LS 的 NMSE 差距会?  A. 增大 ｜ B. 缩小 ｜ C. 不变 ｜ D. 反号

### M09

**MIMO 检测与 IRC**（L2）

- **原理**: 有色干扰下先用噪声协方差 R_nn 的 Cholesky 因子白化 (IRC), 再做 MMSE; 关掉白化退化为 MRC, 干扰方向上的损失很大。
- **公式**: R_nn = L L^H;  H_w = L^-1 H, y_w = L^-1 y;  s_hat = (H_wᴴ H_w + I)⁻¹ H_wᴴ y_w
- **代码**: src/core/mimo_rx.c:mimo_cholesky_decomp; src/core/mimo_rx.c:pds_mimo_detect_re
- **可视化**: GUI 主工作台 Step 5 Cholesky 白化; CLI ne-color-demo / mimo-compare
- **实验**:

  ```sh
  em3d_cli ne-color-demo --ntb 5
  ```

- **预期**: 有色干扰下 IRC 的 BLER 明显低于 MRC; 提交两条曲线
- **动画**: a09.mimo 2×2 MIMO 检测输出星座随 SNR (em3d_cli anim run a09.mimo --html a09.mimo.html; GUI 课程模块 → 动画)
- **动画**: s14.mmse 2×2 MMSE 均衡逐步求逆 (em3d_cli anim run s14.mmse --html s14.mmse.html; GUI 课程模块 → 动画)
- **动画**: s20.chol Cholesky 分解与前代 (em3d_cli anim run s20.chol --html s20.chol.html; GUI 课程模块 → 动画)
- **动画**: s21.qr 增广 Givens QR (MMSE) (em3d_cli anim run s21.qr --html s21.qr.html; GUI 课程模块 → 动画)
- **动画**: s22.kbest 球译码 (RML) / 教学 K-best (em3d_cli anim run s22.kbest --html s22.kbest.html; GUI 课程模块 → 动画)
- **动画**: s23.pmi 预编码 PMI/RI 选择 (em3d_cli anim run s23.pmi --html s23.pmi.html; GUI 课程模块 → 动画)
- **自测 M09.1**: IRC 白化需要哪个量?  A. 信道均值 ｜ B. 噪声加干扰协方差 ｜ C. 发射功率 ｜ D. 码率

### M10

**外环链路自适应 OLLA**（L2）

- **原理**: 按 SINR 估计选 MCS, 每个 ACK 把偏置减 Δ·BLER_t/(1−BLER_t), 每个 NACK 加 Δ, 长期 BLER 收敛到目标。
- **公式**: Δ_down / Δ_up = BLER_t / (1 − BLER_t);  稳态 BLER = BLER_t
- **代码**: src/core/nr_rx.c:nr_olla_update; src/core/nr_rx.c:nr_olla_select_mcs
- **可视化**: CLI olla 逐 TB 轨迹; GUI 系统级面板 OLLA 开关
- **实验**:

  ```sh
  em3d_cli olla --target 0.1 --bias 3 --ntb 60
  ```

- **预期**: 偏置从 0 爬升到约 3 dB 后围绕它抖动, 后半段 BLER 接近 10%; 提交 offset 轨迹
- **动画**: a10.olla 外环链路自适应: offset 与 MCS 轨迹 (em3d_cli anim run a10.olla --html a10.olla.html; GUI 课程模块 → 动画)
- **动画**: s15.olla OLLA 步长与 MCS 收敛 (em3d_cli anim run s15.olla --html s15.olla.html; GUI 课程模块 → 动画)
- **自测 M10.1**: 目标 BLER 10% 时 Δ_down/Δ_up 是多少?

### M11

**射频损伤与 DPD**（L3）

- **原理**: 记忆多项式 PA 产生带内 EVM 和带外 ACLR; ILA DPD 在后失真器上做最小二乘再复制为预失真器; 相噪、IQ、DC、SFO 各有补偿方法。
- **公式**: y[n] = Σ_k Σ_m a_km x[n−m]|x[n−m]|^{2k};  IRR = 10 log10 |(1+g e^{jφ})/(1−g e^{jφ})|²
- **代码**: src/core/nr_rf.c:nr_dpd_train; src/core/nr_rf.c:nr_rf_chain_run
- **可视化**: GUI "4. 射频损伤" 面板 TX DFE 实验; CLI rf-chain
- **实验**:

  ```sh
  em3d_cli rf-chain --bo 8:4:16 --dpd both
  ```

- **预期**: 12 dB 回退时 DPD 把 ACLR 提高 10 dB 以上; 提交 EVM/ACLR-回退曲线
- **动画**: s25.dpd DPD 间接学习 (ILA / LMS / RLS) (em3d_cli anim run s25.dpd --html s25.dpd.html; GUI 课程模块 → 动画)
- **自测 M11.1**: 回退低于 OFDM PAPR 时 DPD 收益受什么限制?  A. 采样率 ｜ B. DAC 满幅限幅 ｜ C. 码率 ｜ D. 信道估计

### M12

**定点化与 bit-true 模型**（L3）

- **原理**: 每个模块给出输入/内部/输出格式和舍入/饱和方式; bit-true C 模型是 RTL 的黄金参考, 用 .vec 向量对拍; 全链路实现损耗 ≤ 0.2 dB。
- **公式**: SQNR ≈ 6.02 W + 1.76 − PAPR (dB);  FFT 每级 >>1: 输出 = DFT / N
- **代码**: src/core/fxp.c:fx_shift; src/core/fxp.c:fxb_fft
- **可视化**: GUI 实验室 "数字IC定点与硬件权衡" 页; CLI fx-table / fx-loss
- **实验**:

  ```sh
  em3d_cli fx-table --prb 52
  ```

- **预期**: 8 个模块的位宽、乘加数、时延和时钟占用; 提交位宽表并说明 CNU 为何需要并行; 进阶: make rtl 让 hw/rtl 参考 RTL 与导出向量逐比特对拍, 读 Yosys 面积与 OpenSTA slack
- **动画**: s16.quant 定点量化与饱和 (em3d_cli anim run s16.quant --html s16.quant.html; GUI 课程模块 → 动画)
- **动画**: s17.cordic CORDIC 旋转迭代 (em3d_cli anim run s17.cordic --html s17.cordic.html; GUI 课程模块 → 动画)
- **自测 M12.1**: 16 位满幅正弦的理论 SQNR 约多少 dB?

### M13

**系统级: 关联、调度与边缘吞吐**（L3）

- **原理**: 19 站 wrap-around 撒点, 按 RSRP 关联, 100% 负载下得几何 SINR; PF 调度在吞吐和公平间折中; 下倾决定过覆盖与覆盖空洞。
- **公式**: PF: k* = argmax r_k(t)/R_bar_k;  R_bar_k ← (1 − 1/t_c) R_bar_k + r_k/t_c;  EESM: γ_eff = −β ln(1/N Σ e^{−γ_i/β})
- **代码**: src/core/nr_sls.c:nr_sls_drop; src/core/nr_sls.c:nr_sls_run
- **可视化**: GUI "4. 射频损伤 / 3D邻区基站" 面板系统级子节点; CLI sls
- **实验**:

  ```sh
  em3d_cli sls --rings 1 --ue 4 --tti 100
  ```

- **预期**: PF 的小区吞吐和 5% 边缘吞吐都高于 RR, Max-C/I 边缘为 0; 提交三条吞吐 CDF
- **动画**: s24.pf PF / RR / Max C/I 调度 (em3d_cli anim run s24.pf --html s24.pf.html; GUI 课程模块 → 动画)
- **自测 M13.1**: Jain 公平指数在所有用户吞吐相等时等于?

### M14

**BLER 统计与置信区间**（L1）

- **原理**: BLER 点是二项分布估计; 每点至少 100 个错误块或达到最大块数即停, 给 Wilson 区间, 否则比较两条曲线没有意义。
- **公式**: n ≈ z²(1 − p)/(p ε²);  Wilson: (p_hat + z²/2n ± z√(p_hat(1−p_hat)/n + z²/4n²)) / (1 + z²/n)
- **代码**: src/core/nr_phy.c:nr_wilson_ci; src/core/nr_phy.c:nr_run_until
- **可视化**: CLI nr-sweep 的 bler_lo95 / bler_hi95 列
- **实验**:

  ```sh
  em3d_cli nr-sweep --chan awgn --mcs 9 --prb 6 --snr 0:2:4 --ntb 10 --min-err 5 --max-tb 40
  ```

- **预期**: 每行 lo ≤ BLER ≤ hi; 错误数少的点区间很宽; 提交带误差棒的曲线
- **动画**: a14.bler_ci BLER 与 Wilson 置信区间随 TB 数收敛 (em3d_cli anim run a14.bler_ci --html a14.bler_ci.html; GUI 课程模块 → 动画)
- **自测 M14.1**: p = 0.1、相对误差 10%、z = 1.96 约需多少块?

## 排障题库

每题用 `em3d_cli edu run <题号>` 看带故障的症状，`--clean` 看无故障参考，根因从下面的选项里选。

### F01 大传播时延下 64QAM 偶发误块（L1）

- **现象**: 首径时延 4 µs, 64QAM 高 SNR; CE 的 NMSE 比参考差约 10 dB, 均衡前相位沿子载波快速卷绕
- **场景**: chan=awgn;mcs=27;n_prb=12;snr_db=30;delay_ns=4000;ce_mode=3
- **提示**: 看 ce.h_ls 探针的相位随子载波是否线性卷绕

### F02 有频偏时 EVM 很大（L1）

- **现象**: 配置了 1.5 kHz CFO, 均衡后星座呈弧形拖尾, EVM 比参考高很多
- **场景**: chan=awgn;mcs=9;n_prb=12;snr_db=12;cfo_hz=1500;cfo_comp_en=1
- **提示**: 看 out.cfo_est_hz 是否为 0、星座逐符号旋转

### F03 定时偏移下高 SNR 仍有误块（L1）

- **现象**: STO 8 个样点, 16QAM 高 SNR 下 BLER = 1, EVM 约 60%, 星座沿频率旋转
- **场景**: chan=awgn;mcs=20;n_prb=12;snr_db=25;sto_samples=8;sto_comp_en=1;ce_mode=3
- **提示**: 看均衡前星座相位随子载波的斜率

### F04 相噪下 BLER 地板（L2）

- **现象**: −50 dBc/Hz 强相噪, 64QAM 30 dB 下 BLER = 1, 星座公共旋转 (CPE) 逐符号变化
- **场景**: chan=awgn;mcs=27;n_prb=12;snr_db=30;phase_noise_dbc=-50;ptrs_en=1
- **提示**: 看 cpe 读数和逐符号星座相位

### F05 有色干扰下双天线没有增益（L2）

- **现象**: 10 dB 定向干扰, 2 根接收天线, BLER 和单天线差不多
- **场景**: chan=awgn;mcs=9;n_prb=12;snr_db=12;snr_db=6;n_rx=2;interf_inr_db=10;interf_aoa_rad=0.85;ne_mode=2
- **提示**: 看 NE 色噪检测标志与 Cholesky 因子是否为对角

### F06 所有 TB 的 CRC 都错, 但星座很干净（L1）

- **现象**: 高 SNR, EVM 很低, CRC 全错, LDPC 每次都跑满迭代
- **场景**: chan=awgn;mcs=9;n_prb=12;snr_db=12
- **提示**: 对比 llr.raw 与 llr.tx_bits: 符号是否整体相反

### F07 定点译码比浮点差很多（L2）

- **现象**: 6 位定点 LDPC, 中等 SNR 下 BLER 比浮点差一大截, LLR 截断率很高
- **场景**: chan=awgn;mcs=9;n_prb=12;snr_db=12;snr_db=5;ldpc_q_bits=6;ldpc_q_frac=2
- **提示**: 看 llr_clip_pct 与 llr.raw 的动态范围

### F08 星座干净、LLR 幅度正常, CRC 全错（L2）

- **现象**: LLR 幅度合理, 但 llr.descr 与发送比特一半一致一半相反
- **场景**: chan=awgn;mcs=9;n_prb=12;snr_db=12
- **提示**: 对比 llr.raw 和 llr.descr 与 llr.tx_bits 的一致率

### F09 均衡后星座像被镜像过（L2）

- **现象**: CE 正常, 但数据星座点落在错误象限, BLER = 1
- **场景**: chan=awgn;mcs=9;n_prb=12;snr_db=12
- **提示**: 看 eq.s_hat 与 eq.x_tx: 是否 s_hat ≈ j·conj(x)

### F10 高 SNR 下出现 BLER 地板（L2）

- **现象**: SNR 继续升高 BLER 不降, EVM 有地板, 星座外圈被压扁
- **场景**: chan=awgn;mcs=16;n_prb=12;snr_db=25;adc_bits=10
- **提示**: 看 td 时域波形是否顶到满幅、外圈星座半径

### F11 噪声估计偏高（L2）

- **现象**: ne_est_var 比 10^(−SNR/10) 高约一倍, LMMSE CE 偏平滑
- **场景**: chan=tdl_c;mcs=9;n_prb=12;snr_db=12;snr_db=10;ce_mode=3;ne_mode=1
- **提示**: 对比 ne_est_var 与真值

### F12 HARQ 重传反而没用（L2）

- **现象**: IR 4 次重传, 低 SNR 下 BLER 远高于参考; 首传结果与参考相同
- **场景**: chan=awgn;mcs=9;n_prb=12;snr_db=12;snr_db=-2;harq_mode=2;max_retx=4
- **提示**: 看 harq_tx_crc 每次传输的结果: 第 2、3 次合并后反而更差

### F13 重传次数用满也收敛不了（L2）

- **现象**: IR 重传, 每次传输像独立的一次首传, 没有合并增益
- **场景**: chan=awgn;mcs=9;n_prb=12;snr_db=12;snr_db=-2;harq_mode=2;max_retx=4
- **提示**: 看 harq_tx_llr_abs: 合并后的 LLR 幅度是否随重传增大

### F14 两层传输 BLER = 1, 单层正常（L2）

- **现象**: 2×2 两层, EVM 正常, CRC 全错; 改成单层就好
- **场景**: chan=awgn;mcs=9;n_prb=12;snr_db=20;n_rx=2;n_layers=2
- **提示**: 看 llr.raw 每个 RE 的前 qm 个和后 qm 个 LLR 与发送比特的对应

### F15 瀑布区整体右移 2 dB 以上（L1）

- **现象**: 星座和 LLR 都正常, BLER 曲线比参考差很多, 迭代数总是 1
- **场景**: chan=awgn;mcs=9;n_prb=12;snr_db=12;snr_db=5
- **提示**: 看 avg_iters

### F16 多径信道下 LS 估计相位乱跳（L1）

- **现象**: TDL-C 300 ns + 首径时延 4 µs, LS 线性插值 CE, EVM 约 40%, NMSE 比参考差 9 dB
- **场景**: chan=tdl_c;mcs=20;n_prb=12;snr_db=25;delay_ns=4000;ce_mode=1
- **提示**: 看 ce.h_ls 的相位是否在 PRB 边界出现跳变

## 根因选项

`timing_off` `cfo_comp_off` `sto_comp_off` `ptrs_off` `irc_off` `llr_sign` `llr_scale` `descr_cinit` `iq_swap` `adc_clip` `nvar_3db` `rv_order` `harq_no_combine` `layer_swap` `ldpc_iter1`
