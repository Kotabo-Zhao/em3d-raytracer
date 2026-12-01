# em3d — 三维电磁射线追踪 + 5G NR 下行链路仿真器

Windows 原生 C11 + Win32/WGL + OpenGL 3.3。**零第三方依赖**（不用 SDL/GLFW/ImGui/FFTW/numpy），
编译只需 MSYS2 的 ucrt64 GCC（`C:\msys64\ucrt64\bin`）与系统自带的 opengl32/gdi32/user32/comdlg32。

## 功能

**射线追踪引擎**
- 三维场景内镜像法/射线弹射，支持平面与圆柱等曲面（`curved.c`）
- 反射、绕射（UTD）、穿墙损耗
- 逐路径生成宽带 CIR，可作为下游信道模型

**5G NR 下行链路（PDSCH，按 38.212 / 38.211 / 38.214 实现）**

发端：
```
TB → CRC24A → 码块分段(§5.2.2, 多块加 CRC24B)
   → LDPC 编码(§5.3.2, BG1/BG2, base graph 表内置于 nrldpc_tables.h)
   → 速率匹配(§5.4.2, 位选择 + 位交织)
   → 加扰(§7.3.1.1, length-31 Gold)
   → 调制(§5.1.1–5.1.5, QPSK/16QAM/64QAM/256QAM)
   → 资源映射(DM-RS 占第 2 符号, 38.211 §7.4.1.1)
```
信道：把射线追踪 CIR 的频域响应 `H(f)` 逐子载波施加，平均功率归一为 1，
因此 SNR 可按链路级仿真口径直接设置。

收端（逐环节可观测）：
```
DM-RS LS 信道估计 + 子载波线性插值 → 单抽头 ZF 均衡
→ 每比特 max-log LLR → 解扰 → 速率解匹配(软合并)
→ 分层 offset min-sum LDPC 译码 → CRC 判决(BLER/BER/吞吐)
```

**实时可视化**：资源栅格、`|H(f)|` 真值 vs 估计（含 LS 估计点）、均衡后星座图、
接收频谱、LLR 分布、译码收敛曲线；所有面板可拖动、可折叠。

## 构建

```bat
build3.bat          :: 生成 em3d.exe
build3.bat test     :: 编译并运行全部测试
build3.bat clean
```

测试覆盖：scene / rt3 / perf / models / channel / diffraction / interference /
phy ber / curved / nr / ui —— 每套自带断言，全部通过才返回 0。

旧版 `src/` + `Makefile` 是早期原型（`em_raytracer.exe`），由 `build3.bat` 之外独立构建。

## 目录

| 路径 | 说明 |
|---|---|
| `src3/` | 现役实现：`app.c` 界面与页面、`ui.c` 立即模式 GUI 与图表控件、`gfx.c` GDI 字形图集 + GL 文本、`rt3.c`/`curved.c` 射线追踪、`channel.c` 宽带 CIR、`interf.c` 同频干扰 SINR、`phy.c` 物理层 BER、`nr.c`/`nrldpc.c` NR 下行链路 |
| `tests/` | 各模块自测程序（纯 C，无第三方测试框架） |
| `tools/` | `charset.py` 扫描源码中的 `L"..."` 中文字面量补全字符集；`gfx_test.c` 字体渲染自检；`shot.ps1`/`runsim.ps1` 截图与批跑脚本 |
| `src/` | 早期原型（保留，供对照） |

## 说明

- 字形图集：`gfx.c` 用 `CreateFontW` + `TextOutW` 把整字表烘到一张单通道纹理（`ATLAS_SZ × ATLAS_SZ`，每格 `CELL`）。
  容量不足时只会在 stderr 打印告警、后面的字会静默消失，因此字符集扩展后请留意图集尺寸。
- NR 链路当前仅单层、rv0；多码块已支持（C 可 > 1）。
