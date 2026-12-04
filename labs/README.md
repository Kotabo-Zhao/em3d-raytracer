# 物理层算法学习实验手册（Labs 01 ~ 05）

所有实验均由原生 C11 引擎 `build/em3d_cli` 驱动，支持命令行一键批跑（`python3 labs/run_all_labs.py`），或在原生桌面工作室 `build/em3d_studio.exe` 的统一工作台中交互式调参（左栏场景/射线/信道/射频参数，中栏 3D 视图与 RF/DFE 卡片，右侧 8 级基带处理矩阵与教学面板）。参考输出已提交在 `labs/results/`（重新运行 `run_all_labs.py` 会覆盖）：

- **Lab 01 — 3D 射线追踪到宽带 CFR（`probe`）**：理解多径时延扩展 $\sigma_\tau$、50% 相干带宽 $B_c \approx 1/(5\sigma_\tau)$、Fresnel 反射相移与首径定时同步（`remove_tau0`）对 DM-RS 频域插值的决定性影响。
- **Lab 02 — 信道估计演进（`ce-compare`）**：在 3GPP TDL-C 300ns 多径衰落信道下，对比 `LS-Linear`、`DFT-Denoised (CP 窗截断)` 与 `LMMSE Wiener` 的 NMSE 与 BLER 瀑布图。
- **Lab 03 — 融合基带 融合 NE 与 IRC 空间白化（`ne-color-demo`）**：在 10 dB 定向同频色噪声干扰下，直观验证 融合基带 `InterfRBSet` 检测、空间协方差矩阵 $R_{nn}$ 估计与 Cholesky 白化（IRC）相对传统 MRC 的巨大增益。
- **Lab 04 — HARQ-IR 与数字基带 IC 定点量化（`harq-compare` & `ldpc-quant`）**：对比 Chase Combining 与 Incremental Redundancy (`rv={0,2,3,1}`) 的吞吐量曲线，并实测 8-bit / 6-bit / 4-bit LLR 定点分层 OMS LDPC 的实现损耗（Implementation Loss）。
- **Lab 05 — 2×2 MIMO 检测与 PDCCH 盲检控制（`mimo-compare` & `pdcch-demo`）**：对比 2×2 空间复用下的 ZF、增广 QRD MMSE 与 PDS-MIMO RML 树搜索，并验证 PDCCH 56 槽位 Non-ovlp CCE 缓存与 Candi-SNR 早停机制。
