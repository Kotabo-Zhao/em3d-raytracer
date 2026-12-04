# 重构后系统分层架构（em3d-phy-lab）

```
+-----------------------------------------------------------------------+
|  展示与交互层 (Presentation & Teaching Layer)                         |
|  - src/gui_win32/ (原生 Win32 + OpenGL 3.3 + Dear ImGui/ImPlot 工作室) |
|      studio_app.cpp + *.hpp : 统一工作台 / 教学面板 / 新手课堂        |
|      render.c / gfx.c / glcore.c : 3D 场景渲染、网格与纹理、GL 加载   |
|      gpu_compute.hpp : 可选 OpenGL 4.3 compute 射线后端 (失败回退 CPU)|
|  - labs/   (一键批跑脚本 run_all_labs.py + 5大物理层实验手册)         |
|  - src/cli/main.c (无头 CLI: CSV/JSON 输出, 支持 CI 与参数扫描)       |
+-----------------------------------+-----------------------------------+
                                    | 纯 C11 API (零 Win32 / 零 UI 耦合)
+-----------------------------------v-----------------------------------+
|  5G NR / LTE 物理层与 融合基带 基带核心层 (Baseband Receiver Layer)  |
|  - nr_phy.c    : 3GPP TS 38.211/212/214 PDSCH 链路 + HARQ-CC/IR       |
|  - nr_tx.c     : 发端编码 / CRC / Gray-QAM 调制解调 / 速率匹配 / FFT  |
|  - nr_ce.c     : 1D/2D 信道估计 (LS / DFT-RAWCE / 2D Wiener-LMMSE)    |
|  - nr_csi.c    : Jacobi SVD + Type I / Householder PMI 闭环预编码     |
|  - rawce.c     : 融合基带 Gold/定点LS解扰(×181>>8)/DeOCC/2048-LUT/DC |
|  - ne_engine.c : 融合基带 空间协方差 NE/频域平滑/MMSE补偿/色噪声检测 |
|  - mimo_rx.c   : 融合基带 CTP-MIMO (IRC/SFBC) & PDS-MIMO (QRD/RML)   |
|  - pdcch_rx.c  : 融合基带 PDCCH 哈希/Non-ovlp CCE/Candi-ET/Polar RM  |
|  - nrldpc.c    : 3GPP BG1/BG2 LDPC (浮点 + 定点 Q-Format 分层 OMS)    |
|  - lte_turbo.c : TS 36.212 Turbo (QPP/Max-Log-MAP) 与 TBCC WAVA       |
|  - nr_ic_audit.c : 基带芯片 PPA 评估 / 定点损失扫频 / RTL Hex 向量    |
+-----------------------------------+-----------------------------------+
                                    | 零依赖信道契约 include/em3d/cir.h
+-----------------------------------v-----------------------------------+
|  3D 电磁传播与宽带空间信道层 (EM Ray Tracing & Channel Layer)         |
|  - rt3.c / scene.c : 3D SAH-BVH 射线追踪 + ITU-R P.526 绕射           |
|  - curved.c    : 球/椭球/圆柱/圆台图元, 细分为三角网格并入场景 BVH    |
|  - gpu_pack.c  : GPU 后端 std430 三角形/BVH 打包 + shader 遍历 C 镜像  |
|  - channel.c   : 统计量 + 统一 chan_cfr() / chan_cfr_mimo() (AoA/AoD) |
|  - interf.c / models.c / phy_legacy.c : 多小区 SINR / 经验模型 / 基线 |
|  - platform.c  : POSIX (pthread/clock_gettime) & Win32 薄抽象层,      |
|                  含 em3d_once / em3d_mutex 一次性初始化与互斥锁       |
+-----------------------------------------------------------------------+
```

## 构建目标与验证

| 目标 | 内容 |
|---|---|
| `make all` | `build/libem3d_core.a` + `build/em3d_cli` |
| `make test` | 21 个测试程序（`tests/test_*.c`，共 512 个用例）+ `tests/test_cli_repro.sh`（67 项 CLI 可复现性），任一失败即非零退出 |
| `make shared` / `make test-py` | `-fPIC` 共享库 `build/libem3d.so` 与 Python 绑定测试（15 项）+ `test_nr_grid_ref.py` 与独立 Python 参考实现逐比特对比（48 组配置）+ `test_chan38901_ref.py`（TR 38.901）+ `test_nr_rx_ref.py`（接收机）+ `test_nr_rf_ref.py`（射频前端）+ `test_fxp_ref.py`（bit-true 模块）+ `test_nr_sls_ref.py`（系统级），需 numpy |
| `make tsan` / `make asan` | 同一套测试在 ThreadSanitizer / ASan+UBSan 下运行（独立构建目录） |
| `make bench` / `make bench-quick` | `bench/em3d_bench.c` 固定种子基准；校验和不一致时退出码 2 |
| `make glsl-check` | `tools/extract_gpu_shader.py` 抽取 compute shader，`glslangValidator` 离线编译 |
| `make win64` | MinGW-w64 交叉编译 `build/em3d_studio.exe` |
| `make rtl` (`rtl-rom` / `rtl-sim` / `rtl-synth`) | ASIC 参考 RTL：从 bit-true 模型导出的 ROM 重新生成 `hw/rtl/*.svh`、Icarus + cocotb 用 `fx-vectors` 向量逐比特对拍并出功能覆盖率报告、Yosys 综合 + OpenSTA 目标频率时序、`rtl-anim` 把 FFT 的 VCD 波形导入动画引擎并核对输出；需 iverilog / yosys / opensta / cocotb |
| `make anim-gui-check` | GUI 动画时间轴无头录制（Xvfb）：PNG 张数 = 帧数、GUI 与 CLI 同 seed 校验和一致，有 ffmpeg 时合成 MP4 |
| CMake | `em3d_core` / `em3d_cli` / 测试 / `em3d_bench`，`ctest` 运行全部测试 |

## 配置、元数据与探针

- **字段表**：`src/core/nr_cfg.c` 为 `NrCfg` 每个字段登记类型、范围、枚举名与说明；JSON 配置（CLI `--config` 的 `"nr"` 对象、GUI 保存的实验 JSON）、`--set key=value`、Python 绑定、配置哈希都从这张表派生。`test_run_meta` 按 C 对齐规则推算偏移，保证表覆盖结构体全部字段（给 `NrCfg` 加字段忘了登记会直接测试失败）。
- **配置文件**：`{"em3d_config": 1, "command": "...", "run": {...}, "nr": {...}}`。未知字段、越界、类型错误一律报错（带 行:列），不静默忽略。`--save-config` 写出的规范化配置再 `--config` 回来是不动点。
- **元数据**：每份 CSV 首行 `# em3d git=... command=... cfg_hash=... seed=... config={...}`；`cfg_hash` 是 command + run（不含输出路径）+ nr 规范化文本的 FNV-1a 64。`em3d_git_hash()` 由构建系统注入 `git describe --always --dirty`。
- **确定性**：`nr_run_avg` 每个 TB 的种子 = `seed + i·φ`，统计量按 TB 序号归约，与线程数无关。`nr_run_until` 是停止规则版本（至少 n 个 TB，之后错误数 ≥ min_err 或 TB 数 ≥ max_tb 即停），TB 序列与 `nr_run_avg` 相同。每个 BLER 点给出 95% Wilson 区间（`nr_wilson_ci`）。
- **探针**：`nr_run_probe` 在首传的各级输出处回调 `NrProbeSink`（`ce.h_true`/`ce.h_est`/`eq.x_tx`/`eq.s_hat`/`llr.raw`/`llr.descr`/`llr.tx_bits`），sink 为空时零开销、开探针不改变结果；`nr_run_dump_npy` 写 `.npy` + `meta.json`。CLI `nr-sweep --dump`、GUI 子载波追踪工作区的“探针导出与回放”、Python `em3d.probe()` 共用这条路径。

## 资源网格与发端构件 (`nr_grid.h`)

- 与 `nr_phy.c` 端到端链路并列的逐条款构件：numerology / CP 长度（§5.3.1，含每 0.5 ms 首符号的 16κ）、任意 2 的幂 FFT 的真实时域 OFDM 调制/解调、38.101-1 N_RB 表、PDSCH DM-RS 序列与 Type 1/2 RE、映射类型 A 符号位置表、CDM 权重、PT-RS 时频位置、PSS/SSS/PBCH DM-RS、CSI-RS（第 1..3 行）、1..8 层的层映射、LBRM `N_cb`。
- `nr_build_pdsch_slot` 把这些组合成整时隙网格（RE 类型 + 符号值），CLI `nr-grid`、GUI 教学实验抽屉的“时隙资源网格”页、Python `tools/em3d.py` 共用同一函数。
- 验证：`test_nr_grid.c`（条款不变量）+ `test_nr_grid_ref.py`（按条款文字从零写的独立 Python 参考实现，48 组配置逐比特/逐样点）。方案里的“对 MATLAB 5G Toolbox ≥30 组逐比特”在 CI 无授权，先以独立参考实现替代。CSI-RS 目前只实现 Table 7.4.1.5.3-1 第 1..3 行（TRS 与 1/2 端口）。

## TR 38.901 信道与传播 (`chan38901.h`)

- 表格：`tools/data/tr38901/*.json`（TDL/CDL-A..E，V16.1.0 §7.7）经 `tools/gen_38901_tables.py` 生成 `src/core/chan38901_tables.h`。
- TDL：归一化时延 × DS，TDL-D/E 首径为 LOS（Rician），§7.7.6 K 因子重标定；时变衰落为每径 32 条随机到达角的正弦和，集合平均自相关 = J0(2π f_D τ)（`test_chan38901` 实测偏差 < 0.02，验收 < 0.05）。
- CDL：每簇 20 条射线（Table 7.5-3 偏移，随机耦合）、XPR、四个初相、Table 7.3-1 单元方向图、极化模型 2（斜极化 ζ）、ULA/UPA 阵列、UE 速度多普勒，信道系数按公式 7.5-22 / 7.5-29。
- 路损：UMa / UMi-Street Canyon / RMa / InH-Office（Mixed/Open）LOS/NLOS、LOS 概率 Table 7.4.2-1、阴影 σ、O2I 低损/高损/车辆。
- 衔接既有平台：`c38_make_pathlist("tdl-a".."cdl-e")` 生成 `PathList` 快照，CLI `--chan tdl-x/cdl-x`（`probe` / `nr-sweep`）、GUI “信道源”下拉框直接复用现有 `chan_cfr` 与整条接收链；GUI 路损对照图叠加 38.901 LOS/NLOS/期望曲线；CLI `chan-model` / `pathloss`。
- 验证：`test_chan38901.c`（条款不变量、J0、断点连续性、K 因子、多普勒）+ `test_chan38901_ref.py`（独立实现：路损 360 点、LOS 概率、O2I、TDL 表、CDL 2×8 交叉极化 UPA 含多普勒的 CFR）。
- 未做：空间一致性 / LSP 互相关 / 阴影空间相关、角度缩放 (§7.7.5.1)、链路内逐符号时变（链路仍为每 TB 一次快照）；方案中“对 Sionna / 实测标定”在本环境不可做，以独立实现替代。

## 接收机全链路构件 (`nr_rx.h`)

- 冷启动小区搜索：4 符号 SSB 时域波形（PSS/SSS/PBCH，240 子载波居中）→ 随机起点 + TDL 快照 + CFO + AWGN → PSS 分两段相关（N_ID2、定时、分数 CFO）→ CFO 校正后 FFT，PSS 信道估计 + SSS 336 假设相干检测（N_ID1）→ PSS/SSS 相位差细 CFO。`nr_capture_rate` 统计捕获率（Wilson 区间）、定时 / CFO 残差；CLI `sync-sweep`、GUI 同步页“冷启动小区搜索”。TDL-C 300 ns：10 dB 捕获 100%，CFO 残差约 50 Hz（SCS 的 0.3%）。
- AGC：dBFS 域一阶环路 + 截断量化 ADC（`nr_agc_block`）。
- CE 统计：`nr_ce_stats` 逐 TB 跑 `nr_run`，给出 NMSE 均值/标准差/分位数；CLI `ce-stats`。
- OLLA：ACK −Δ·T/(1−T)、NACK +Δ；`nr_olla_run_abstract`（抽象 BLER 曲线，60k TB 收敛到目标 ±1%）与 `nr_olla_run_link`（逐 TB 真实链路）；CLI `olla`、GUI 高阶工程图谱页“OLLA 轨迹”。
- LLR/CSI 归一化：`nr_llr_normalize`（mean|LLR| 定标）。接入定点 LDPC 前的实验显示，对现有定点 OMS 译码器，改变 LLR 标度会改变 offset 的相对大小，结果有好有坏（q4.2 变好、q5.1 变差），因此链路默认不启用，只作为工具函数保留。

## 射频与数字前端 (`nr_rf.h`)

与 `nr_phy.c` 内置的 Rapp PA / 单参数相噪 / IQ 损伤并列，作为独立的发射机评估链（`nr_rf_chain_run`），CLI `rf-chain`、GUI 左栏 “4. 射频损伤” 面板下方、Python `em3d.rf_chain` 共用：

- 发射：16QAM 满 PRB 时隙（DC 子载波置空）→ OFDM（osr 4）→ Kaiser 窗 sinc 信道滤波（半长 = CP/2，接收 FFT 窗提前半长，线性时 EVM 0.01%、ACLR ≈ 79 dB）→ 按回退（相对 DAC 满幅 0.8）缩放 → [ILA DPD] → DAC 限幅 → 记忆多项式 PA（Ding 2004，1/3/5 阶 × 3 抽头）→ 相噪 → IQ/DC。
- DPD：间接学习结构，后失真器 LS（列均衡 + 对角加载），迭代 n 次后复制为预失真器；输出必须经 DAC 限幅（DPD 的峰值扩张若不限幅会把 PA 推出模型可信区，`test_nr_rf_ref.py` 用 numpy lstsq 复现了这一点）。24 PRB、seed 1：回退 12 dB 时 ACLR 43.6 → 56.3 dB、EVM 1.65% → 0.19%；回退 ≤ 10 dB 时受 PAPR 余量限制改善有限（未做 CFR）。
- 相噪：多极点/零点 PSD 模板（3.5 GHz LO、28 GHz LO、自由振荡，数值为示意，不对应具体器件），频域整形生成；平均周期图与模板在 3 个频段内差 < 1 dB。可选逐符号 CPE 补偿（理想 PT-RS）。
- IQ：I/Q 两路不同 FIR + 增益/相位失配，`nr_iq_irr_db` 给出 IRR(f)，与单音 FFT 实测一致到 0.001 dB；链路 EVM ≈ 10^(−IRR/20)。
- DC：均值估计去除（DC 子载波为空，估计误差 < 1e-4）。
- SFO：三次 Lagrange 插值重采样；估计为逐子载波相位差 arg(H_l H_0*) 对子载波下标的加权 LS 斜率，再对符号间隔过原点拟合，±200 ppm 内误差 < 0.1%（大带宽、大 SFO 时相位卷绕）；补偿后 20 ppm 的 EVM 4.3% → 0.3%。
- 指标：逐子载波 ZF 后 EVM（空 RE 不计）、Welch PSD（Hann、50%）、ACLR（同带宽相邻信道，间隔 = 占用带宽 / 0.9）。
- 未做：CFR、闭环 DPD 自适应跟踪、GMP 等更高阶模型、接收端 IQ 盲校正；方案中“对 MATLAB / 实测 PA 标定”不可做，PA 系数取自文献，PSD/ACLR/EVM/DPD 由 `test_nr_rf_ref.py` 的独立 numpy 实现交叉验证。

## 定点与实现 (`fxp.h`)

- 定点类型库：`FxFmt`（位宽、小数位、有/无符号、截断/四舍五入/收敛舍入、回绕/饱和），`fx_shift` / `fx_fit` / `fx_requant` / `fx_from_double`，格式串 `s16.15:sat:conv`；负数右移按 floor 显式实现，不依赖编译器。
- bit-true 模块（P9 参考 RTL 的黄金模型）：基 2 DIF FFT（每级 >>1 收敛舍入、16 位旋转因子 ROM）、offset min-sum CNU、CORDIC NCO（32 位相位、象限折叠、4 位保护位）、QPSK/16QAM 分段 max-log LLR（对称饱和）、2×2 MMSE（一次倒数 + 128 位乘积）、Hogenauer CIC（模 2^B 回绕）；CRC24A 与 Gold 加扰沿用 `nr_crc24a` / `gold_generate`。`test_fxp_ref.py` 用独立的 Python 大整数实现逐比特复算全部 8 个模块。
- 位宽表与预算：`fxb_module_info`（每个模块输入/内部/输出格式、位宽理由、时延结构假设）+ `fxb_budget`（按 PRB、SCS、层数、LDPC 迭代估每时隙调用次数、乘加次数、存储、单次时延与给定时钟下的占用率）；CLI `fx-table`、GUI 数字 IC 定点页。
- 测试向量：`.vec` 文本，`//` 头（模块、行列数、格式、参数）+ 每行若干补码十六进制字，可直接 `$readmemh`；CLI `fx-vectors`，Python `em3d.read_vec`。
- 全链路实现损耗：CLI `fx-loss` 在相同 TB 种子下对比浮点与定点档（ADC 10 位 + RAWCE 定点 + LLR S(8,3) + LDPC 信道 LLR 6.2 位），TDL-C 300 ns 静态快照、MCS 14：BLER 0.1 处损耗 0.01 dB（38.901 TDL-C 100 ns：−0.01 dB），满足 ≤ 0.2 dB；6 位 ADC + 4 位 LLR 档损耗 1.1 dB。
- 偏差：链路中的“定点档”是现有各定点开关的组合，而不是把 `nr_phy` 每个模块都换成 bit-true 模型（FFT、MMSE 等 bit-true 模块独立存在，供向量导出和 RTL 对拍）；复杂度/时延表是结构假设下的估算，不是综合结果（综合与时序在 P9）。

## ASIC 参考设计线 (`hw/`)

`fxp.h` 的 bit-true 模型就是 RTL 的黄金参考，`hw/` 里放对应的参考 RTL 和验证/综合流程，入口全部挂在原有的 `Makefile`、CI 和 `fx-vectors` 上。

- 参考 RTL（`hw/rtl/`，SystemVerilog，Icarus 与 Yosys 都能读）：`crc24a_serial`（CRC24A 串行 LFSR）、`gold_scrambler`（Gold 序列加扰，含 Nc=1600 预跑）、`minsum_cnu`（offset min-sum 校验节点，两最小值 + 符号积）、`cordic_nco`（32 位相位、象限折叠、18 级流水 CORDIC）、`llr_demod16`（16QAM 分段 max-log LLR + 对称饱和）、`cic_decim`（Hogenauer CIC 抽取，模 2^B 回绕）、`fft_r2sdf`（基 2 单路延迟反馈 DIF FFT，1 样点/周期，位反序输出）。
- 常数同源：`fft_tw_rom.svh`、`cordic_rom.svh` 由 `hw/gen_rom.py` 从 `fx-vectors` 导出的 `fft_tw.vec` / `cordic_rom.vec` 生成，不手改；CI 重新生成后 `git diff --exit-code hw/rtl/` 检查与 C 模型一致。
- 验证（`make rtl-sim` → `hw/run_rtl.py` + `hw/tb/test_rtl.py`）：每个模块先由 `em3d_cli fx-vectors --module <m>` 导出激励/期望，cocotb 逐拍驱动、逐比特比较，第一处不一致打印下标、期望和实际值；每个模块定义功能覆盖 bin（例如 CNU 的“最小值落在每个位置”“校验奇/偶”“offset 截到 0”“最小值并列”“反压”，CORDIC 的四象限与残差正负，LLR 的内/外区与正负饱和，CIC 的积分器回绕，FFT 的背靠背两帧与大幅输出），未全部命中即失败。报告 `build/rtl/coverage_report.md`。
- 综合与时序（`make rtl-synth` → `hw/synth.py`）：Yosys `synth -flatten` → `dfflibmap` / `abc` 映射到教学单元库 `hw/lib/em3d_edu45.lib`（`hw/lib/gen_lib.py` 生成；面积为 NanGate45 X1 量级、延迟为线性负载模型）→ `stat` 面积 → OpenSTA 在目标频率下 `report_checks` / `report_wns`，有违例即失败。报告 `build/rtl/synth_report.md`。当前结果：

# Yosys 面积与 OpenSTA 时序 (教学单元库 em3d_edu45)

| 模块 | 目标频率 | 单元数 | 触发器 | 面积 (µm², 教学库) | 关键路径到达 (ns) | 最差 slack (ns) | 结论 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| fft_r2sdf | 125 MHz (8.00 ns) | 23380 | 656 | 28366.0 | 4.124 | 3.846 | 无违例 |

- 偏差与边界：单元库是教学用简化库，数字只用于比较结构（如流水级数、乘法器位宽对面积/频率的影响），不是签核；FFT 综合用 N=16（4 级，每级结构相同，N=64 的 ABC 映射超过 5 分钟），仿真仍是 N=64；CORDIC 在 500 MHz 时输出级（象限取反 + 舍入加法）违例约 0.06 ns，目标定为 400 MHz；方案里的 2×2 MMSE RTL 还没做（bit-true 模型与向量已有）；CRC 只对 1 个 1024 比特块对拍。

## 动画引擎 (`anim.h`)

原则：动画只由仿真引擎实时数据或 RTL 波形驱动，不做预制帧；参数一改，画面就是引擎重新算出的结果。GUI、CLI、测试读同一条探针总线。

- 探针总线：命名轨道（实数/复数，每帧定长数组，double 存储）+ 帧（时间、解说）；某帧未写的轨道采样保持；环形缓冲超容量丢最旧帧且不破坏采样保持。`anim_bus_nr_sink` 把 `nr_run_probe` 的探针（`eq.s_hat`、`ce.h_est`、`llr.descr` …）直接接成轨道。`anim_bus_hash`（FNV-1a）是回放一致性与回归测试共用的校验和。
- 时间基：样点/比特、OFDM 符号、slot/TB、算法迭代、时钟周期（RTL）、参数扫描。
- 时间轴 `AnimTimeline`：单步、回退、拖动、播放、倍速 0.25–16×、循环、最多 16 个帧断点（播放经过时停下）。
- 转储与离线回放：JSON（`em3d-anim-1`：header + 轨道表 + 只写变化轨道的帧，数值最短往返），`anim_bus_load_json` 回放后校验和与原运行相同。
- VCD 导入：`anim_vcd_load` 在时钟上升沿采样沿前稳定值（无时钟时每个时间戳末尾采样），有符号信号按补码解释，x/z 记 NaN，跳过参数与仿真器内部块。`make rtl-anim`：`hw/tb/tb_fft_wave.sv` 用 em3d 导出的激励跑 R2SDF FFT 出 VCD → 导入 → 核对 64 个输出与 em3d 逐比特一致。
- Web 播放器：`anim_export_html` 写单文件 HTML（内嵌 JSON + Canvas 2D；播放/暂停/单步/回退/拖动/倍速/断点、键盘 ←/→/空格），按轨道画法出折线、星座、比特格、柱状、热图、标量曲线。
- 录屏：GUI 时间轴窗口“录制 PNG 序列”每个动画帧读回一张（`anim_write_png`，零依赖），`tools/anim_record.sh` 用 ffmpeg 合成 MP4/GIF（ffmpeg 可选）；无头：`em3d_studio --anim ID --record DIR`。
- 入口：CLI `em3d_cli anim list|run|replay|vcd`；GUI 左栏“5. 课程模块”里每个模块的“动画”区（选动画、调参数、运行）+ “动画时间轴”窗口。

首批 11 个动画覆盖 L1–L2 全部课程模块：

| id | 模块 | 内容 | 驱动 |
|---|---|---|---|
| a01.constellation | M01 | 星座与 LLR 随 SNR | `nr_run_probe` |
| a02.crc_gold | M02 | CRC24A 寄存器与 Gold 加扰逐比特 | `nr_crc24a`、`gold_generate` |
| a03.ldpc_iter | M03 | LDPC 分层 min-sum 逐轮错误比特与伴随式 | `nrldpc_decode_ex` |
| a04.harq_ir | M04 | 环形缓冲速率匹配，IR 每次重传读到哪里（位平面法从 `nr_rate_match_cb` 输出复原位置） | `nr_rate_match_cb`、`nr_rm_k0` |
| a05.grid | M05 | PDSCH 资源网格逐符号填充 | `nr_build_pdsch_slot` |
| a06.pathloss | M06 | 38.901 路损、LOS 概率、断点 | `c38_pathloss_db` 等 |
| a07.cell_search | M07 | 冷启动小区搜索 CFO 扫描 | `nr_cell_search` |
| a08.ce | M08 | 真实/估计信道随 SNR | `nr_run_probe` |
| a09.mimo | M09 | 2×2 检测输出星座 | `nr_run_probe` |
| a10.olla | M10 | OLLA offset 与 MCS 轨迹 | `nr_olla_run_link` |
| a14.bler_ci | M14 | BLER 与 Wilson 区间随 TB 数收敛 | `nr_run`、`nr_wilson_ci` |

- 测试：`test_anim`（38 项：总线/环形缓冲/时间轴/全部动画同 seed 一致、换 seed 改变、JSON 回放一致、登记探针齐全、与 `nr_rm_k0`/`c38_pathloss_db`/`nr_wilson_ci`/`nr_crc24a` 同源、VCD、HTML 转义）、`test_cli_repro.sh` 5 项、`make anim-gui-check`、`make rtl-anim`。
- 偏差与未做：Manim 精修视频未做（JSON 格式已能直接喂给它）；方案里的现象/硬件类动画（射线弹跳、AXI 握手、ping-pong 等）只做了首批 11 个 + FFT 波形，其余现象类随后续阶段补；GUI 时间轴里热图/星座由 ImPlot 绘制，不含 3D 视图联动。算法步进见下一节。

## 算法步进动画 (`trace.h` / `algo.h`)

P11 把算法级 trace 接到上面同一套动画引擎，不另开板块或独立网页。HTML 只作为 `anim export` 的格式。

- `EM3D_STEP` / `EM3D_WATCH` / `EM3D_SCALAR`：`-DEM3D_TRACE=0`（Release 可选）时宏展开为空；默认打开时，没有绑定的 trace 只多一次全局变量读。当前线程用 `em3d_trace_begin` 绑定。
- 存储：每步只存变化了的变量（差量），每 64 步存一次全量快照；取第 k 步 = 最近快照 + 重放差量。超过内存上限时降级为只记每轮迭代的第一步。
- 伪代码映射：源码用 `/* @step tag */` 打锚点，`tools/gen_algo_map.py` 生成 `docs/algo_map.json`（标签 ↔ 文件:行），CI 重新生成并比对。
- 公式代入：`algo_formula` 用当前步变量填模板（`{name}`、`{name[i]}`、`{iter}`）。
- 条件断点：`em3d_trace_eval` 支持 `var[i] == 0 && max_abs(app) > 20` 这一类表达式。
- 学员/参考对拍：`em3d_trace_diff` 按（锚点, iter, idx）对齐，整数完全相等、浮点按 atol/rtol，返回第一处分叉的步、变量和下标；评分器和排障题可复用。
- 入口不变：`em3d_cli anim run s01.fft8`、GUI 课程模块动画区 + 时间轴窗口（在原窗口里加伪代码高亮、公式、变量监视、下一迭代、条件断点、跳到第一处分叉）。

25 个算法步进动画（教学规模与真实规模调用同一份 C 实现，例如 8 点与 128 点都走 `nr_fft_pow2`；仓库里还没有的模型在下表注明为教学实现）：

| id | 模块 | 内容 | 驱动 |
|---|---|---|---|
| s01.fft8 | M05 | 8 点 FFT 位反转与逐级蝶形；学员漏位反转 / 旋转因子反号会标出第一处分叉 | `nr_fft_pow2` |
| s02.ldpc74 | M03 | Hamming(7,4) 分层 offset min-sum | `algo_ldpc74_decode`（与方案页同一公式） |
| s03.crc | M02 | CRC 移位寄存器逐比特 | `nr_crc24a` |
| s04.gold | M02 | Gold 装载、预跑与输出 | `gold_generate` |
| s05.rm | M04 | 环形缓冲速率匹配与 RV | `nr_rate_match_cb` |
| s06.llr | M01 | max-log LLR | `nr_demod_maxlog` |
| s07.bvh | M06 | BVH 分箱 SAH 构建 | `bvh_build` |
| s08.tri | M06 | Möller–Trumbore 求交 | `tri_hit` |
| s09.traverse | M06 | BVH 遍历与剪枝 | `scene_hit` |
| s10.ldpc | M03 | NR LDPC 分层 min-sum（小 Zc） | `nrldpc_decode_ex` |
| s11.polar | M03 | Polar SC 的 f/g 与冻结位 | `pdcch_polar_sc_decode` |
| s13.pss | M07 | PSS 相关峰与 CFO | 与 `nr_rx` 相同公式的教学规模相关 |
| s14.mmse | M09 | 2×2 MMSE 逐步求逆 | `fxb_mmse2x2` |
| s15.olla | M10 | OLLA 步长与 MCS | `nr_olla_update` |
| s16.quant | M12 | 定点量化与饱和 | `fx_requant` |
| s17.cordic | M12 | CORDIC 旋转迭代 | `fxb_cordic_nco` |
| s12.ce | M08 | 信道估计: LS → DFT 去噪 → LMMSE，对照三种方法的 MSE | `nr_ce_estimate_1d`（三种模式） |
| s18.sbr | M06 | 射线弹跳 (SBR): 反射与接收 | `rt3_probe` / `probe_trace` |
| s19.turbo | M03 | Turbo 迭代译码与 EXIT（I_A / I_E） | `lte_turbo_decode_cb` |
| s20.chol | M09 | Cholesky 分解与前代 | `mimo_cholesky_decomp`, `mimo_forward_subst` |
| s21.qr | M09 | 增广 Givens QR (MMSE) | `augmented_givens_qrd`（经 `pds_mimo_detect_re`） |
| s22.kbest | M09 | 球译码 (RML) / 教学 K-best（参数 method=0/1） | `rml_dfs`；K-best 为教学实现（仓库原先只有深度优先 RML） |
| s23.pmi | M09 | 预编码 PMI/RI 选择 | `nr_search_pmi`, `nr_hermitian_svd` |
| s24.pf | M13 | PF / RR / Max C/I 调度（4 UE 紧凑示意） | 与 `nr_sls_run` 同一度量公式；Jain 用 `nr_sls_jain`。完整 19 站仿真仍走 `nr_sls_run`，不在内环逐步 TRACE |
| s25.dpd | M11 | DPD 间接学习：ILA / 教学 LMS / 教学 RLS | ILA 走 `nr_dpd_train`（生产是批量 LS）；LMS/RLS 为教学实现，基函数与 `nr_rf` 记忆多项式相同 |

- 测试：`test_trace`（27 项）、`test_trace_off`（2 项，`-DEM3D_TRACE=0`）、`test_algo`（24 项：4 种输入的 8 点 FFT 对直接 DFT、768 组 Hamming 每层 APP 与独立实现逐步一致、学员实现对拍、其余 26 个动画出帧，含 K-best 与 LMS/RLS 分支）、`test_cli_repro.sh` 增补 s01/s02/s12/s18/s22（共 67 项）。
- 未做：PSS 教学相关器尚未接到 `nr_cell_search` 的完整冷启动波形；UTD 不在本仓库。

## 系统级 (`nr_sls.h`)

- 拓扑：六边形站点（1 圈 7 站 / 2 圈 19 站）× 3 扇区（方位 30°/150°/270°）；wrap-around 对每条 UE-站链路取 7 个平移副本（19 站平移 ISD·(4, √3)、7 站 ISD·(2.5, √3/2) 及其 60° 旋转）中最近的一个，`test_nr_sls` 验证原簇与 6 个副本恰好铺满晶格、外圈与内圈 SINR 统计等价。
- 大尺度：TR 38.901 §7.4 路损 / LOS 概率 / 阴影（复用 `chan38901`），室内 UE 比例默认 0.8（低损 O2I，d_in = 25·min(u1,u2)），每站点最小距离 35 m；天线为 36.814 / 38.901 Table 7.3-1 形式的 3D 扇区方向图（默认 70°/10°、A_m 25 dB、SLA_v 20 dB、17 dBi、下倾 12°）。
- 关联与几何 SINR：按 RSRP 选 57 个小区之一，100% 负载下 S / (ΣI + N)。默认 UMa 3.5 GHz ISD 500 m：5%/50%/95% 几何 SINR ≈ −2.4 / 5.6 / 19 dB，与公开 UMa 校准曲线同一区间（趋势对比，不是逐点复现）。
- 动态：服务链路用 `c38_tdl_fading_*`（默认 TDL-C 300 ns、3 km/h）逐子带 |H|²，干扰按平均功率（教学简化）；调度器 RR / PF（log2(1+SINR̂)/R̄，窗口 100 TTI）/ Max-C/I 逐子带分配；L2S 为 EESM（β 随调制阶数取文献量级，未用本仓库链路级标定）→ MCS 表 1 的 10% BLER 阈值（`nr_olla_default_thr`）→ logistic BLER → `nr_tbs`；CQI 延迟 + `nr_olla_*` 外环。
- 输出：几何 SINR 与 UE 吞吐的 CDF、小区平均吞吐与频谱效率、5% 边缘吞吐、Jain 公平性；7 站 × 6 UE/扇区 × 200 TTI 的典型结果 PF 相对 RR 小区吞吐 +45%、边缘吞吐 ×3，Max-C/I 小区吞吐最高但边缘为 0。
- 网规闭环：`nr_sls_tilt_sweep` 在同一撒点（公共随机数）上扫下倾，按 5% 边缘吞吐 / 小区吞吐 / 5% 几何 SINR 选最优，默认配置最优 10°（0° 过覆盖、20° 过倾都差 > 1 dB）；CLI `sls --tilt-sweep`，GUI 系统级面板“下倾扫描”。
- 入口：CLI `em3d_cli sls`（汇总 / `--per-ue` 每 UE 一行 / `--tilt-sweep`），GUI 左栏“4. 射频损伤 / 3D邻区基站”面板内的系统级子节点，Python `em3d.sls_drop` / `sls_run` / `sls_tilt_sweep`；`test_nr_sls_ref.py` 用独立 numpy 实现复算站点、wrap 距离、耦合增益、关联、几何 SINR、EESM 与汇总指标。
- 未做：干扰链路快衰落与 MIMO/波束赋形、非满缓冲业务模型、上行与功控、站间阴影相关、L2S 的链路级标定（β 与 BLER 曲线来自近似）；与 IMT-2020 / 38.802 校准结果只做了区间与趋势对比。

## 教学平台 (`edu.h`)

- 课程模块：14 个（M01–M14，L1 5 个 / L2 6 个 / L3 3 个），每个按六段模板填写：原理（含规范章节）、公式、代码锚点（`源文件:函数`）、可视化（GUI 页或 CLI 输出）、动手实验（可直接运行的 `em3d_cli` 命令 + 预期现象）、自测题（共 18 题，选择题或“值±容差”数值题）。
- 排障题库：15 道（F01–F15），每题 = 场景配置 + 隐藏故障 `NrCfg.fault`（`NrFault`：定时、CFO、STO、PT-RS、IRC、LLR 符号/缩放、解扰 c_init、I/Q 互换、ADC 削波、噪声估计偏 3 dB、RV 顺序、HARQ 不合并、层序、LDPC 1 次迭代）+ 现象 + 提示探针 + 根因与修复。配置类故障由 `nr_fault_apply_cfg` 改写配置，代码类故障在 `nr_phy.c` 的对应位置分支，只影响接收端；`test_edu` 保证每道题的带故障与无故障两次运行在 BLER / EVM / SINR / CE MSE 等指标上有可测差异。
- 学员插槽：`crc24a` / `gold`（接入 `nr_phy` 接收端，可跑端到端 BLER）、`qam_llr`、`fft`、`cnu_minsum`。注册方式：C 动态库导出 `student_<slot>`（`em3d_cli edu grade --slot-lib`，模板 `labs/edu/student_template.c`），或 Python ctypes 回调（`edu_slot_set`）。
- 评分：每个插槽三层——L1 接口单测、L2 黄金向量逐个对比（报第一处不一致的向量序号与期望/实际值）、L3 链路 BLER 不劣于参考 + 0.05；加排障题根因与自测题，输出成绩 JSON（`em3d_grade`、git 版本、每项明细、总分）。
- 入口：CLI `em3d_cli edu modules|problems|run|slots|template|grade`；GUI 左栏“5. 课程模块 / 排障题 / 自动评分”（模块六段与自测作答、排障题“测量症状（故障 vs 参考）”对比表与根因提交、一键评分写 `edu_grade.json`）。
- 未做：L2/L3 的 Python 回调插槽评分示例、按模块的学习进度持久化、题库随机化（同一场景换种子/参数出变体）。

## 跨平台 GUI 与打包

- GUI 一份代码三个平台：`src/gui_win32/studio_app.cpp` 的界面、状态和工作线程与平台无关，启动 / 每帧 / 退出拆成 `studio_init_imgui_fonts`、`studio_init_state`、`studio_frame_body`、`studio_shutdown_common`，工作线程完成消息统一走 `on_app_message`。Windows 入口仍是 Win32 + WGL；Linux / macOS 入口 `main_glfw.inc`（GLFW + OpenGL 3.3 core，macOS 前向兼容上下文、GLSL `#version 150`）。
- `gui_port.h`：非 Windows 平台上实现 GUI 用到的那一小组 Win32 接口——`CreateThread`/`WaitForSingleObject`/`CloseHandle`（pthread）、`PostMessageW`（互斥队列，主循环每帧取出）、`GetOpenFileNameA`/`GetSaveFileNameA`（zenity / osascript，缺失时按取消处理）、`GetFileAttributesA`、`CreateDirectoryA`、`Sleep`。GL 函数取址在非 Windows 平台由 `gl_set_loader(glfwGetProcAddress)` 提供。字体按 Windows → macOS（PingFang/STHeiti）→ Linux（Noto CJK/文泉驿/Droid）顺序找。
- 验证：`make gui-smoke` 在 Xvfb + Mesa 下渲染 30 帧，读回帧缓冲写 PPM，非背景像素占比 > 2% 才算通过（本地 1680×980 约 40%）；macOS CI 只构建 GUI 并运行 `--version`（托管机器没有可用的 GL 显示）。
- 打包：`tools/package.sh` 生成 `bin/`（CLI、GUI）、`lib/libem3d.so`、`include/em3d`、`share/em3d/{python,labs,docs}` 布局的 tar.gz，Linux 另出 `.deb`（依赖 libglfw3、libgl1），Windows 出 zip；`tools/em3d.py` 在安装包布局下自动找 `lib/libem3d.so`。CI 安装 .deb 后运行 `em3d_cli`。
- 文档站：`mkdocs.yml`（`docs/` 为源，输出 `build/site`），课程页 `docs/COURSE.md` 由 `tools/gen_course_docs.py` 调用 `em3d_cli edu` 生成，算法锚点表 `docs/algo_map.json` 由 `tools/gen_algo_map.py` 扫描 `@step` 生成，CI 对二者重新生成后 `git diff --exit-code`，再 `mkdocs build --strict`；`docs/QUICKSTART.md` 中标记的命令由 `tests/test_quickstart.sh` 原样执行并计时。
- 未做：macOS 上的 GPU compute 加速（GL 4.3 不可用）、macOS .app/.dmg 与 Windows 安装程序（目前是压缩包）、代码签名、文档站自动发布（只上传构建产物）。

## 线程与 GPU 约定

- `rt3_run` 按输入规模划分 chunk，chunk 内与 chunk 间累加顺序固定，结果与线程数无关（`bench` 会校验）。线程数优先级：`rt3_set_threads`（仅测试/基准使用，不在 `rt3.h` 导出）> 环境变量 `EM3D_THREADS` > CPU 核数。
- 全局懒初始化表（FFT 旋转因子）用 `em3d_once`；LDPC 图缓存用 `em3d_mutex` + 引用计数，`nrldpc_release_cached` 归还。
- GPU 后端的 BVH 叶索引表即 `scene.order[]`，遍历栈深 `EM3D_GPU_BVH_STACK = 64`（≥ `SCENE_BVH_MAX_DEPTH + 1`），由 `include/em3d/gpu_pack.h` 统一定义并注入 shader。
