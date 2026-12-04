# 原仓库深度审计与重构修复台账

> 归档说明：下表「原仓库缺陷」一列引用的 `src3/...`、`build3.bat` 以及无目录前缀的 `rt3.c`/`scene.h`/`rt3.h`/`nr.c` 行号均指重构前的旧版单体实现。该实现已在 2026-12 的代码库清理中删除，表格作为历史复盘保留不再更新；需要对照原代码时可用 `git show 501ccd1:src3/<文件>`（例如 `git show 501ccd1:src3/nr.c`）。右列的修复位置指当前代码。

| 类别 | 原仓库缺陷（含原路径与行号） | 重构修复方案与验证方式 |
|---|---|---|
| **3GPP 调制** | `src3/nr.c:180-196` 16/64/256QAM 为自然二进制非 Gray 码，且 I/Q 按前后半拆分而非偶 I/奇 Q 交织 | `src/core/nr_phy.c` 按 TS 38.211 §5.1.3-5.1.5 重写嵌套 Gray 映射与偶 I/奇 Q 交织，`test_nr_3gpp` 黄金向量验证 |
| **3GPP Gold** | `src3/nr.c:155-170` LFSR 左移写反、错偏 31 拍、`c_init=0` 强改 `x2=1` | `src/core/rawce.c` 实现严格右移 LFSR（`Nc=1600`，合法支持 `c_init=0`） |
| **3GPP TBS & 多 CB** | `src3/nr.c:82-94,241` 缺失 `max(3840)` 与 `8C` 对齐（98 组失配），导致多 CB 静默丢比特且未校验 TB CRC24A | `src/core/nr_phy.c` 补全 `max(3840)` 与 `N'_info > 8424` 的 `8C` 对齐、支持 64/256QAM 双表与 TB 级 CRC16/CRC24A 校验 |
| **LLR 尺度与作弊** | `src3/nr.c:220` Max-Log LLR 漏除因子 2；`src3/nr.c:755` 读取真值 `hI/hQ` 计算误差方差 | 修正 `/ (2*var_axis)` 尺度；彻底移除 Oracle 泄露，接入盲 NE 与 融合基带 `H_raw - H_mmse` NE |
| **CE 与定时同步** | `src3/nr.c:361` 未减首径时延 `tau0` 导致相位卷绕；`nr.c:711-719` PRB 末尾插值回绕至 `sc=0` | `channel.c` 统一 `chan_cfr(remove_tau0=1)`；新增跨 PRB 线性插值、DFT-Denoised 与 LMMSE Wiener CE |
| **EM 射线物理** | `rt3.c:984,995` 相干模式少除一个 `W0`；`rt3_probe` 丢弃 Fresnel 相移；封闭盒体薄墙双重扣损；`README` 误标 UTD 且绕射无视他楼遮挡与水平净空 | 修复 `W0^2` 归一、保留 `esum` 复相移与 AoD/`tau0`、出射面去重扣损、3D 垂直净空与全建筑遮挡检测，文档如实标注 ITU-R P.526 单刃绕射 |
| **跨平台与工程** | `scene.h:4`/`rt3.h:4` 引入 `<windows.h>` 污染核心；`build3.bat test` 吞掉失败退出码；无 CLI；GDI 静态图集缺字 | 抽离 `platform.h` + `cir.h` 实现 100% 跨平台 C11 零警告编译；新增 `em3d_cli`、严格退出码 `Makefile`/`CMakeLists.txt` 与原生 Win32+OpenGL 3.3 桌面工作室 `em3d_studio`（界面与中文文字改由 Dear ImGui 绘制，面板可折叠；早期过渡版的自绘 2048² 字形图集已随 2026-12 清理删除） |

## 2026-12 并发安全修复（improve/race-gpu-bench）

| 问题 | 位置 | 修复 |
|---|---|---|
| `nr_fft128_radix2` 旋转因子表用函数内 `static` + 普通 `int` 标志懒初始化，`nr_run_avg` 的多个 worker 首次并发调用时数据竞争（TSan 可复现） | `src/core/nr_tx.c` | 改为文件级常量表 + `em3d_once` 一次性初始化 |
| LDPC 图缓存为无锁全局 4 槽：`nr_sweep_snr` 并发调用 `nr_run_avg` 时同时读写槽位，驱逐时可能 `nrldpc_destroy` 其它线程仍在使用的图（TSan 在 `nrldpc_get_cached` 报竞争） | `src/core/nr_phy.c` | 互斥锁保护 + 槽位引用计数；仅 `refs==0` 可驱逐，满时返回私有图并由 `nrldpc_release_cached` 销毁 |
| 平台层缺少一次性初始化与锁原语 | `include/em3d/platform.h`、`src/core/platform.c` | 新增 `em3d_once` / `em3d_mutex_lock/unlock`（Win32: `INIT_ONCE`/`SRWLOCK`；POSIX: `pthread_once`/`pthread_mutex`），支持静态初始化 |
| 导出测试写入 `build/tmp_sc_probe.*`，工作目录下没有 `build/` 时失败 | `tests/test_nr_rx_algos.c` | 改写到 `TMPDIR`/`TEMP`/`TMP`（否则当前目录），并校验文件存在后删除 |

新增 `tests/test_thread_safety.c`（平台原语、FFT 并发首次调用、> 4 种 LDPC 图并发与驱逐、并发结果与串行逐位一致），以及 `make tsan` / `make asan` 与 CI 的 `pull_request` 触发和 sanitizer 任务。

## 2026-12 GPU 后端 BVH 上传修复（improve/race-gpu-bench）

| 问题 | 位置 | 修复 |
|---|---|---|
| BVH 叶节点 `start/count` 指向 `scene.order[]`，但 GPU 上传的叶索引表是渲染网格 `sc->idx[]`（顶点索引恒等序列 `i*3+j`）。BVH 构建会重排 `order`，shader 因此测试了错误的三角形 | `src/gui_win32/gpu_compute.hpp` | 打包逻辑移到纯 C 的 `src/core/gpu_pack.c`（`em3d_gpu_pack_bvh`），叶索引表 = `order[]`；同时上传真实根节点 `u_bvh_root` |
| shader 遍历栈 `int stk[32]` 小于 BVH 深度上限 48 所需的 49 个槽位，满栈时 `if (sp < 32)` 静默丢弃节点 | 同上 | 栈深统一为 `EM3D_GPU_BVH_STACK = 64`（`include/em3d/gpu_pack.h`，由 C 侧 `#define` 注入 shader），C 侧 `_Static_assert` 与打包时检查实际深度；万一溢出，shader 标记结果，CPU 侧检测后回退 CPU 追踪 |

新增 `tests/test_gpu_pack.c`：在 CPU 上校验叶索引 = `order[]`、叶节点包含性、深度上限（含重合/几何级数病态场景），并用 shader 遍历的 C 镜像 `em3d_gpu_ref_count_occlusions` 与暴力遍历对拍；同一测试证明旧的恒等索引会产生错误计数。`make glsl-check` 用 glslangValidator 离线编译 shader（CI 中运行）。

未验证：没有在真实 GPU 上运行该 shader；上述测试验证的是上传数据与遍历算法的 C 镜像，以及 shader 能通过 glslang 编译。在本仓库的 15 个生成场景中实测 BVH 深度最大为 19，因此旧的 32 栈在这些场景下并未真正溢出；溢出是深度接近上限时的潜在问题。

## 2026-12 基准与 BVH 对拍（improve/race-gpu-bench）

- 新增 `bench/em3d_bench.c`（`make bench` / `make bench-quick`，CMake 目标 `em3d_bench`）：固定种子，覆盖场景生成 + SAH-BVH 构建、`scene_hit`、`scene_occluded`、`rt3_run`（按线程数列表）、`nr_run_avg`。每项输出多次重复的最小/中位耗时与结果校验和；同一基准的重复之间、或 `rt3_run` 不同线程数之间校验和不一致时退出码为 2。耗时仅作趋势参考，CI 只做冒烟运行、不按耗时判定。本次不做 BVH 布局优化。
- 新增 `tests/test_bvh_brute.c`：30 个生成场景（5 种模式 × 3 个种子 × 2 种密度）加程序化几何体、50 个重合盒子、仅地面场景，约 2.4 万条射线覆盖随机方向、坐标轴方向、水平掠射屋顶与地面、瞄准共享边/顶点、场景外射入/射出、`tmax` 截断、`skip`、两点线段；`scene_hit`（BVH）与库内暴力路径要求命中、三角形编号完全一致，另与独立 Möller–Trumbore 实现及 `scene_occluded` 对拍。

## 2026-12 代码库清理（improve/race-gpu-bench）

不改变对外行为（CLI 输出、GUI、测试与基准校验和均不变），只删除无引用的代码：

- 删除重构前的旧版单体实现 `src3/`（约 1.2 万行）与其构建脚本 `build3.bat`：`Makefile`、`CMakeLists.txt`、CI 均不编译它，全仓除本文件外无引用。
- 删除 `src/core` 中无任何调用方的函数：`chan_pas_bins`、`model_names`/`model_domains`/`model_count`、`nrldpc_decode`（仅转调 `nrldpc_decode_ex`）、`nrldpc_tx_index`、`phy_bits_per_sym`/`phy_mod_order`/`phy_mod_name`/`phy_qfunc`/`phy_ber_rayleigh`/`phy_ber_mc`、`rt3_get_threads`、`scene_inside`。
- 删除 `src/gui_win32` 中旧自绘 UI 的遗留：`gfx2_*` 2D 批绘制、GDI 字形图集与 `gfx_text*`、`gfx_points3`、`render_frame`（调用方已直接用 `render_frame_rect`）、`render_heat_active`、`gl_load_wgl` 及相关 WGL 指针/常量。
- 判定依据：`-ffunction-sections` 编译后对全部 Linux 可执行文件（CLI、9 个测试、基准）做 `--gc-sections` 链接，并以 GUI 目标文件为根做重定位可达性分析，再用 `rg` 全仓复核（含 `labs/`、`tools/`、`bench/`）。
- 保留但目前无调用方的函数（属于 README/本文描述的算法能力，可能供后续接入或教学引用）：`rawce_deocc_cdm8`、`rawce_phase_lut`/`rawce_phase_rotate`、`rawce_pdcch_dc_remove`、`rawce_cinit_nr_csirs`、`gold_next_bit`、`ne_time_alpha_filter`，以及 `curved_hit`/`curved_inside`/`curved_area` 解析求交（当前场景把曲面细分为三角网格后走 BVH，见 `curved.c` 文件头）。
