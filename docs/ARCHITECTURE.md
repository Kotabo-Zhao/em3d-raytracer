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
| `make test` | 9 个测试程序（`tests/test_*.c`，共 141 个用例），任一失败即非零退出 |
| `make tsan` / `make asan` | 同一套测试在 ThreadSanitizer / ASan+UBSan 下运行（独立构建目录） |
| `make bench` / `make bench-quick` | `bench/em3d_bench.c` 固定种子基准；校验和不一致时退出码 2 |
| `make glsl-check` | `tools/extract_gpu_shader.py` 抽取 compute shader，`glslangValidator` 离线编译 |
| `make win64` | MinGW-w64 交叉编译 `build/em3d_studio.exe` |
| CMake | `em3d_core` / `em3d_cli` / 测试 / `em3d_bench`，`ctest` 运行全部测试 |

## 线程与 GPU 约定

- `rt3_run` 按输入规模划分 chunk，chunk 内与 chunk 间累加顺序固定，结果与线程数无关（`bench` 会校验）。线程数优先级：`rt3_set_threads`（仅测试/基准使用，不在 `rt3.h` 导出）> 环境变量 `EM3D_THREADS` > CPU 核数。
- 全局懒初始化表（FFT 旋转因子）用 `em3d_once`；LDPC 图缓存用 `em3d_mutex` + 引用计数，`nrldpc_release_cached` 归还。
- GPU 后端的 BVH 叶索引表即 `scene.order[]`，遍历栈深 `EM3D_GPU_BVH_STACK = 64`（≥ `SCENE_BVH_MAX_DEPTH + 1`），由 `include/em3d/gpu_pack.h` 统一定义并注入 shader。
