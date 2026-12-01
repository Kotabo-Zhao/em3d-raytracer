# 重构后系统分层架构（em3d-phy-lab）

```
+-----------------------------------------------------------------------+
|  展示与交互层 (Presentation & Teaching Layer)                         |
|  - src/gui_win32/ (原生 Win32 + OpenGL 3.3 桌面工作室 em3d_studio)      |
|  - labs/   (一键批跑脚本 run_all_labs.py + 5大物理层实验手册)         |
|  - src/cli/main.c (无头 CLI: CSV/JSON 输出, 支持 CI 与参数扫描)       |
+-----------------------------------+-----------------------------------+
                                    | 纯 C11 API (零 Win32 / 零 UI 耦合)
+-----------------------------------v-----------------------------------+
|  5G NR 物理层与 融合基带 基带核心层 (Baseband Receiver Layer)        |
|  - nr_phy.c    : 3GPP TS 38.211/212/214 PDSCH 链路 + HARQ-CC/IR       |
|  - rawce.c     : 融合基带 Gold/定点LS解扰(×181>>8)/DeOCC/2048-LUT/DC |
|  - ne_engine.c : 融合基带 空间协方差 NE/频域平滑/MMSE补偿/色噪声检测 |
|  - mimo_rx.c   : 融合基带 CTP-MIMO (IRC/SFBC) & PDS-MIMO (QRD/RML)   |
|  - pdcch_rx.c  : 融合基带 PDCCH 哈希/Non-ovlp CCE/Candi-ET/Polar RM  |
|  - nrldpc.c    : 3GPP BG1/BG2 LDPC (浮点 + 定点 Q-Format 分层 OMS)    |
+-----------------------------------+-----------------------------------+
                                    | 零依赖信道契约 include/em3d/cir.h
+-----------------------------------v-----------------------------------+
|  3D 电磁传播与宽带空间信道层 (EM Ray Tracing & Channel Layer)         |
|  - rt3.c / scene.c / curved.c : 3D BVH 射线追踪 + ITU-R P.526 绕射    |
|  - channel.c   : 统计量 + 统一 chan_cfr() / chan_cfr_mimo() (AoA/AoD) |
|  - interf.c / models.c / phy_legacy.c : 多小区 SINR / 经验模型 / 基线 |
|  - platform.c  : POSIX (pthread/clock_gettime) & Win32 薄抽象层       |
+-----------------------------------------------------------------------+
```
