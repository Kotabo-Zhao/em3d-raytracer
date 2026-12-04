# em3d-phy-lab（`em3d-raytracer` 全面重构版）

> **3D 电磁射线追踪 × 3GPP TS 38.211/212/214 5G NR 链路 × 融合基带 工业级基带接收机算法学习平台**

本项目对原 `em3d-raytracer` 进行了彻底的物理审计、协议纠偏、跨平台架构解耦与 UI 全面重构：
- **零 Win32 污染的纯 C11 计算核心（`libem3d_core.a`）**：Linux / macOS / Windows (MSYS2/CMake) 一键编译，全部自动化单元测试严格断言通过，并在 CI 中经 ThreadSanitizer / ASan+UBSan 检查。
- **深度融合 融合基带 工业级下行基带接收机算法**：涵盖 **ALL RAWCE**（定点 `×181 >> 8` 解扰、CDM2/4/8 DeOCC、2048 点对称相位旋转 LUT、15 场景去 DC）、**融合 NE**（`H_raw - H_mmse` 残差提取、频域平滑、MMSE 噪声损耗补偿、色噪声检测 `InterfRBSet` 与连续 `>3` 邻域扩展）、**CTP-MIMO**（1/2 端口 IRC + Alamouti SFBC + 全链路定点指数追踪）、**PDS-MIMO**（对角加载 Cholesky 白化、8×5 增广矩阵 Givens QRD、RML 树搜索与 Gray-QAM 分段线性折叠 LLR）以及 **PDCCH 盲检控制层**（哈希 `Y_p`、56 槽位 Non-ovlp CCE 缓存、Candi-SNR ET 早停、Polar 32 子块解速率匹配与 FA Checker）。
- **原生 Windows 桌面工作室（`src/gui_win32/` → `build/em3d_studio.exe`）**：Dear ImGui + ImPlot + OpenGL 3.3（PBR 光照 + 1.5×SSAA + 等值线热图），把射线追踪与 5G NR 融合基带全部 9 个算法环节收进同一块实时工作台：3D 射线点选拾取与 TX/RX 自由布点、多径射线按次反射星级标注与双向表格联动高亮、真实 RF/DFE 前端（多普勒、两级 CFO/STO 同步、ADC 量化、时域 OFDM PAPR、CP 相关）、14×24 资源网格与 2D CE 插值权重、3GPP Type I PMI 码本闭环预编码、逐级 C11 中间量与实时公式/数据流图，以及 JSON 实验存档与 24 项教学面板。

## 快速开始

> 新手请直接看 [docs/QUICKSTART.md](docs/QUICKSTART.md)：30 分钟内跑通 L1 第一个实验（CI 原样执行其中的命令）。文档站：`mkdocs build`（`mkdocs.yml`，课程页 `docs/COURSE.md` 由 `tools/gen_course_docs.py` 从代码生成）。

```bash
# 1. 编译纯 C11 核心静态库与无头 CLI 引擎（零第三方依赖）
make all

# 2. 运行全部自动化单元测试（tests/test_*.c，物理与黄金向量断言 + 并发安全回归）
make test
#    或用 CMake: cmake -S . -B build-cmake && cmake --build build-cmake && ctest --test-dir build-cmake

# 2b. Sanitizer 变体（Linux/macOS，CI 中每个 PR 自动运行）
make tsan   # ThreadSanitizer：任何数据竞争都会让测试失败
make asan   # AddressSanitizer + UndefinedBehaviorSanitizer

# 2c. 固定种子基准（耗时 + 结果校验和；校验和在重复或不同线程数之间不一致时退出码 2）
make bench          # 完整规模, 结果另存 build/bench.csv
make bench-quick    # 缩小规模 (CI 冒烟)
#    参数: build/em3d_bench [--quick] [--reps N] [--seed S] [--threads 1,2,4,8] [--csv out.csv]

# 2d. 离线编译 GUI 的 GPU compute shader（需 glslangValidator；从 gpu_compute.hpp 抽取后按 GLSL 4.30 校验）
make glsl-check

# 3. 编译原生桌面工作室（Win32 + OpenGL 3.3 + Dear ImGui/ImPlot；Linux 上需 mingw-w64 交叉编译器）
#    MSYS2 ucrt64 环境下一键（自动在 make / mingw32-make 之间选择）：
./build_win_gui.bat
#    或直接走 make 目标：
make win64
#    产物：build/em3d_studio.exe（约 9.8 MB，静态链接 libstdc++）
#    Linux / macOS 原生 GUI（同一份 studio_app.cpp，窗口与输入用 GLFW；Ubuntu: apt install libglfw3-dev，macOS: brew install glfw）：
make gui            # 产物 build/em3d_studio
make gui-smoke      # 无显示器时自动套 Xvfb，渲染 30 帧并截图检查（CI 使用）

# 3b. 安装包：Linux tar.gz + .deb / macOS tar.gz（make package），Windows zip（make win64 && make package-win），产物在 build/packages/
make package

# 4. 或一键运行全部 5 组命令行物理层对照实验并生成 CSV + 图表
python3 labs/run_all_labs.py

# 5. 配置文件驱动与可复现 (所有 CLI 命令通用)
build/em3d_cli nr-sweep --chan tdl_c --mcs 9 --snr 0:2:12 --save-config run.json --out a.csv
build/em3d_cli nr-sweep --config run.json --out b.csv      # 与 a.csv 逐字节相同
#    每份输出首行: # em3d git=<版本> command=... cfg_hash=<16 位> seed=... config={完整配置}
#    BLER 置信区间与停止规则: --min-err 100 --max-tb 20000 (列 n_tb/n_err/bler_lo95/bler_hi95)
#    探针转储: --dump probes/ 每个 SNR 点写 ce.h_est / eq.s_hat / llr.descr 等 .npy + meta.json
build/em3d_cli config-schema                               # 列出 NrCfg 全部字段与默认值
build/em3d_cli chan-model --chan tdl-d --ds 50 --fd 200     # TR 38.901 TDL/CDL 表 + 时变衰落自相关 vs J0
build/em3d_cli pathloss --scen rma --freq 0.7               # TR 38.901 路损 / LOS 概率 / 阴影 / O2I
build/em3d_cli nr-sweep --chan cdl-c --ds 100              # 链路仿真直接跑 38.901 TDL-A..E / CDL-A..E
build/em3d_cli sync-sweep --chan tdl-c --snr -12:3:9           # 冷启动小区搜索捕获率-SNR (Wilson 区间)
build/em3d_cli olla --target 0.1 --bias 3 --ntb 300          # 外环链路自适应逐 TB 轨迹
build/em3d_cli rf-chain --bo 6:2:16 --dpd both                # 记忆多项式 PA 回退扫描, ILA DPD 前后 EVM / ACLR
build/em3d_cli fx-table --prb 273 --set scs_khz=30            # bit-true 模块位宽表 + 每时隙复杂度/时延/时钟占用
build/em3d_cli fx-vectors --dir vec/                           # 8 个模块的 bit-true 激励/期望 (.vec, Verilog $readmemh 可读)
build/em3d_cli anim run a03 --html ldpc.html                     # 引擎驱动的动画 → 单文件 HTML 播放器 (anim list 看全部 27 个: 11 现象 + 16 算法步进)
make rtl                                                        # 参考 RTL: cocotb 逐比特对拍 + 覆盖率, Yosys 面积 + OpenSTA 时序 (需 iverilog/yosys/opensta/cocotb)
build/em3d_cli fx-loss --snr 8:0.25:10 --ntb 200               # 浮点 vs 定点档全链路 BLER, 目标 BLER 处实现损耗
build/em3d_cli sls --sched all                                 # 19 站 wrap-around 系统级: 几何 SINR + RR/PF/MaxCI 吞吐与 5% 边缘
build/em3d_cli sls --geo --tilt-sweep 0:2:20 --obj geo          # 下倾扫描网规闭环 (5% 几何 SINR 最优下倾)
build/em3d_cli rf-chain --bo 20:1:20 --pn lo-28GHz --iq-gain 0.5 --iq-phase 3 --sfo 20 --comp   # 相噪 / IQ / SFO 注入与补偿
build/em3d_cli nr-grid --dmrs-type 2 --add-pos 2 --set ptrs_en=1 --dump grid/   # 时隙资源网格 + 时域 OFDM 样点 (.npy)

# 6. Python 绑定雏形 (ctypes): make shared && make test-py; 用法见 tools/em3d.py 文件头
```

## 目录架构

| 目录 | 定位与核心内容 |
|---|---|
| `include/em3d/` | 纯 C11 公共头文件（零 `<windows.h>`、`cir.h` 解耦契约、UTF-8 字符串） |
| `src/core/` | 25 个核心计算模块：EM 射线追踪与信道（`scene`/`curved`/`rt3`/`channel`/`models`/`interf`/`gpu_pack`）+ 融合基带 接收机（`rawce`/`ne_engine`/`mimo_rx`/`pdcch_rx`）+ 3GPP NR / LTE PHY（`nr_phy`/`nr_tx`/`nr_ce`/`nr_csi`/`nrldpc`/`lte_turbo`/`nr_ic_audit`/`phy_legacy`）+ 平台抽象（`platform`：线程、计时、`em3d_once`/`em3d_mutex`、`em3d_git_hash`）+ 射频与数字前端（`nr_rf`：记忆多项式 PA + ILA DPD、相噪模板、频率相关 IQ、DC、SFO、EVM/ACLR）+ 定点与实现（`fxp`：定点类型库、bit-true FFT/CNU/CORDIC/LLR/MMSE/CIC、位宽表与复杂度预算、`.vec` 测试向量）+ 系统级（`nr_sls`：19 站 wrap-around、RSRP 关联、几何 SINR、RR/PF/MaxCI 调度、EESM L2S + OLLA、下倾网规）+ 工程底座（`json` 配置解析、`npy` 数组读写、`nr_cfg` NrCfg 字段表/配置哈希）+ 动画引擎（`anim`：探针总线、时间轴、JSON 回放、VCD 导入、HTML 播放器、PNG 录屏；`anim_lib`：11 个现象动画 + 16 个算法步进）+ 算法步进（`trace`/`algo`：`EM3D_STEP` 差量/快照回放、伪代码锚点、公式代入、学员/参考对拍） |
| `src/cli/` | 跨平台无头实验 CLI（`probe` / `nr-sweep` / `ce-compare` / `ne-color-demo` / `harq-compare` / `ldpc-quant` / `mimo-compare` / `pdcch-demo` / `nr-grid` / `chan-model` / `pathloss` / `sync-sweep` / `ce-stats` / `olla` / `rf-chain` / `fx-table` / `fx-vectors` / `fx-loss` / `sls` / `anim` / `config-schema`），全部支持 `--config` / `--save-config` / `--seed` / `--set key=value` |
| `src/gui_win32/` | 原生 Windows 桌面工作室（Win32 + OpenGL 3.3 + Dear ImGui/ImPlot；界面与文字全部由 ImGui 绘制）：3D PBR 场景渲染、TX/RX 布点、RF/DFE 前端与 8 级 PHY 图表，构建为 `build/em3d_studio.exe`。射线追踪可选 OpenGL 4.3 compute 后端（`gpu_compute.hpp`），驱动不支持或 BVH 栈溢出时自动回退 CPU |
| `src/core/gpu_pack.c` | GPU（OpenGL 4.3 compute，GUI 中可选）后端的三角形/BVH 打包与 shader 遍历的 CPU 参考实现，由 `tests/test_gpu_pack.c` 在无 GPU 环境下测试；`make glsl-check` 离线编译 shader |
| `hw/` | ASIC 参考设计线：7 个参考 RTL（CRC24A、Gold 加扰、min-sum CNU、CORDIC NCO、16QAM LLR、CIC、R2SDF FFT）、cocotb 逐比特对拍 em3d 导出向量 + 功能覆盖率、Yosys 面积与 OpenSTA 时序（`make rtl`），ROM 常数由 `hw/gen_rom.py` 从 bit-true 模型生成 |
| `bench/` | 固定种子基准 `em3d_bench`：场景/BVH 构建、`scene_hit`、`scene_occluded`、多线程 `rt3_run`、`nr_run_avg`，输出最小/中位耗时与 FNV-1a 结果校验和 |
| `third_party/` | vendored Dear ImGui + ImPlot 源码（MIT），随仓库一起提交，编译期无外部依赖 |
| `tests/` | 纯 C11 单元测试，21 个测试程序共 512 个用例（`test_anim` / `test_trace` / `test_algo` / `test_trace_off` / `test_edu` / `test_nr_sls` / `test_fxp` / `test_nr_rf` / `test_nr_rx` / `test_chan38901` / `test_nr_grid` / `test_rt3_physics` / `test_nr_3gpp` / `test_nr_baseband` / `test_nr_rx_algos` / `test_calibration_gold` / `test_full_pipeline_coverage` / `test_thread_safety` / `test_gpu_pack` / `test_bvh_brute` / `test_run_meta`）+ CLI 端到端可复现性测试 `test_cli_repro.sh`（63 项）+ Python 绑定测试 `test_python_binding.py`（15 项）与独立参考实现对比 `test_nr_grid_ref.py`（48 组配置）/ `test_chan38901_ref.py`（路损 360 点 < 0.01 dB、CDL 公式 7.5-22）/ `test_nr_rx_ref.py`（小区搜索、OLLA）/ `test_nr_rf_ref.py`（PA/DPD/IQ/相噪/SFO/EVM/ACLR）/ `test_fxp_ref.py`（8 个 bit-true 模块逐比特、导出向量复算）/ `test_nr_sls_ref.py`（站点、wrap、耦合增益、关联、几何 SINR），`make test-py`，可在任意工作目录运行（临时文件写入 `TMPDIR`/`TEMP`）；`make test`/`tsan`/`asan` 与 CMake `ctest` 运行同一套测试 |
| `tools/` | `extract_gpu_shader.py`：从 `gpu_compute.hpp` 抽取 compute shader 源码供 `make glsl-check` 离线编译；`gen_algo_map.py`：从 `/* @step */` 锚点生成 `docs/algo_map.json`；`em3d.py`：核心库的 ctypes 绑定雏形（`make shared` 生成 `build/libem3d.so`） |
| `.github/workflows/build.yml` | CI：Linux 构建 + 单元测试、`bench-quick`、`glsl-check`、Win64 交叉编译（上传 exe 产物），以及 `tsan`/`asan` 矩阵；push 到 `main`、pull_request 与手动触发 |
| `labs/` | 5 组循序渐进的物理层与数字基带 IC 学习实验指南 + 一键跑数脚本 `run_all_labs.py`；`labs/results/` 为已提交的参考输出（CSV + 汇总图） |
| `docs/` | `ARCHITECTURE.md`（分层架构与模块清单）与 `AUDIT_AND_CHANGELOG.md`（原仓库缺陷复盘、修复台账与变更记录） |

> 重构前的旧版单体实现 `src3/` 与 `build3.bat` 已从仓库删除（功能已被 `src/core` + `src/gui_win32` 完整取代）。审计台账中引用的 `src3/...` 行号可在提交 `501ccd1` 中查阅，例如 `git show 501ccd1:src3/nr.c`。

## 物理层学习路径（5 大核心实验）

1. **Lab 1（电磁传播与信道）**：`em3d_cli probe --scene city` — 观察 3D 射线追踪多径 CIR、Fresnel 反射相移、首径定时同步（`tau - tau0`）对频域 `H(f)` 相位卷绕的影响。
2. **Lab 2（信道估计 CE）**：`em3d_cli ce-compare` — 对比 `Ideal` / `LMMSE Wiener` / `DFT-Denoised (CP窗)` / `LS-Linear` 在 3GPP TDL-C 300ns 信道下的 NMSE 与 BLER 增益。
3. **Lab 3（融合基带 融合 NE + IRC）**：`em3d_cli ne-color-demo` — 在 10 dB 定向同频色噪声干扰下，对比传统 MRC 与 Fused NE（色噪声检测 + 空间协方差白化 IRC）的 BLER 碾压级增益。
4. **Lab 4（HARQ-IR 与定点 IC 量化）**：`em3d_cli harq-compare` & `em3d_cli ldpc-quant` — 对比 HARQ-CC (`rv 0,0,0,0`) vs HARQ-IR (`rv 0,2,3,1`) 有效吞吐，并直接测出 8-bit / 6-bit / 4-bit LLR 定点 LDPC 的 Implementation Loss（芯片位宽选型核心直觉）。
5. **Lab 5（2×2 MIMO 与 PDCCH 盲检）**：`em3d_cli mimo-compare` & `em3d_cli pdcch-demo` — 对比 2×2 空间复用 ZF / 增广 QRD MMSE / PDS-MIMO RML 树搜索，以及 PDCCH 56 槽位 Non-ovlp CCE 缓存与 Candi-SNR 早停。
6. **教学平台（课程 / 排障 / 自动评分）**：`em3d_cli edu modules` 列出 14 个六段式课程模块，`em3d_cli edu problems` 列出 15 道故障注入排障题，`em3d_cli edu run F02` 与 `--clean` 对比症状后提交根因；学员实现 `labs/edu/student_template.c` 编成动态库后 `em3d_cli edu grade --slot-lib ./libstu.so --answers answers.json --out grade.json` 一键评分（插槽三层评分 + 排障 + 自测）。GUI 中同样的内容在左栏“5. 课程模块 / 排障题 / 自动评分”。
