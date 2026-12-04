/* ws_edu_curriculum.hpp — 14 模块信号流学习路线、五段式体系精讲 (含矢量 LaTeX) 与 18 道随堂考题逐题解析 */
#ifndef EM3D_WS_EDU_CURRICULUM_HPP
#define EM3D_WS_EDU_CURRICULUM_HPP

struct EduPathStage {
    const char *stage_title;
    int count;
    int mods[5]; /* 对应 edu_module(idx) 的 0..13 索引 (M01=0 .. M14=13) */
};

/* 按「发端波形 -> 无线信道 -> 接收机链路 -> 闭环与网规 -> 芯片与统计」信号流连贯编排 */
static const EduPathStage kEduStages[5] = {
    { "一、发端编码与波形射频", 4, { 1, 0, 4, 10, -1 } },   /* M02 -> M01 -> M05 -> M11 */
    { "二、3D 电磁与标准信道",  1, { 5, -1, -1, -1, -1 } }, /* M06 */
    { "三、接收机同步与译码",   5, { 6, 7, 8, 2, 3 } },     /* M07 -> M08 -> M09 -> M03 -> M04 */
    { "四、闭环自适应与网规",   2, { 9, 12, -1, -1, -1 } }, /* M10 -> M13 */
    { "五、芯片定点与统计验证", 2, { 11, 13, -1, -1, -1 } } /* M12 -> M14 */
};

/* 线性化后的 14 课连贯顺序 (供「← 上一课 / 下一课 →」按钮无缝推进) */
static const int kEduPathSeq[14] = { 1, 0, 4, 10, 5, 6, 7, 8, 2, 3, 9, 12, 11, 13 };

static int edu_path_pos_of(int mod_idx) {
    for (int i = 0; i < 14; i++) if (kEduPathSeq[i] == mod_idx) return i;
    return 0;
}

struct EduDeepGuide {
    const char *pipeline_link; /* ① 链路位置与承上启下 */
    const char *intuition;     /* ② 物理直觉与核心机理 */
    const char *latex_tex;     /* ③ 矢量 LaTeX 核心公式 */
    const char *engineering;   /* ④ 工程权衡与芯片实现 */
    const char *observe_guide; /* ⑤ 动手调参观察指引 */
};

/* 按 mod_idx = 0..13 (对应 M01..M14) 索引的五段式结构化精讲 */
static const EduDeepGuide kEduDeepGuides[14] = {
    /* M01 (idx 0): 调制与 AWGN 下的 LLR */
    {
        "上游承接加扰后的编码比特流 (M02)，本模块将其映射为 QPSK/16/64/256QAM 复符号送入 OFDM 网格 (M05)；在接收端对称地把均衡后复符号转化为软信息 LLR 送给 LDPC 译码器 (M03)。",
        "高阶 QAM 在同一符号内塞入更多比特（2/4/6/8 bit），频谱效率成倍提升，但相邻星座点间距急剧缩小，抗噪声能力下降。接收端不直接“一刀切”硬判 0/1，而是用对数似然比 LLR 保留“判为 0 或 1 的把握有多大”，把软置信度交给信道译码器联合纠错。",
        R"(\mathrm{LLR}(b_k) = \frac{\min_{s:b_k=1}|r-s|^2 - \min_{s:b_k=0}|r-s|^2}{\sigma^2})",
        "3GPP 采用 Gray 映射使相邻星座点仅差 1 bit，避免单次越界引发多比特雪崩；商用芯片利用 I/Q 轴独立对称的折叠公式计算 256QAM 软解调，省去 256 点穷举欧氏距离，并将 LLR 饱和量化为 6~8 bit 节省 HARQ SRAM。",
        "拖动右侧顶部 MCS 从 4 (QPSK) 升至 27 (256QAM)，再把 SNR 从 20 dB 降到 8 dB，观察星座点团何时跨过判决边界、LLR 直方图双峰如何向零点塌缩。"
    },
    /* M02 (idx 1): CRC 与 Gold 加扰 */
    {
        "位于发射链路最前端：先对传输块 (TB) 追加 24 位 CRC24A 检错码，经信道编码后用小区专属 Gold 伪随机序列加扰，再交由调制器 (M01)；接收端在译码前解扰、译码后校验 CRC 决定 ACK/NACK。",
        "CRC 本质是把整包比特看作二进制多项式除以生成多项式 g(D) 取余数，任何 1~24 位突发错误几乎必然导致余数非零。Gold 加扰把连续全 0/全 1 或强相关比特打散为白噪状序列，避免相邻小区同频干扰长期同相叠加，也防止频谱出现尖峰。",
        R"(c(n) = (x_1(n+1600) + x_2(n+1600)) \bmod 2)",
        "规范强制 Gold 序列先预跑 Nc=1600 拍，彻底抹平不同 c_init（RNTI 与小区 PCI 组合）初态的相关性；硬件上 CRC24A 和 Gold 均用线性反馈移位寄存器 (LFSR) 按字节/字并行展开，面积极小且单周期可处理 32~64 bit。",
        "观察右侧频谱与参数摘要，切换不同 MCS/PRB 观察 TB 净吞吐变化；如需看逐比特加扰与解扰核对，可切到「交互推导沙盒」或「④ 数字IC」单子载波审计。"
    },
    /* M03 (idx 2): LDPC 分层 min-sum 译码 */
    {
        "上游接收速率解匹配与 HARQ 软合并后的信道 LLR (M04)，本模块通过迭代消息传递纠错并输出硬判决比特，最后由 CRC24A 检验整包是否无误。",
        "LDPC 用极其稀疏的奇偶校验矩阵 H 把成千上万比特编织成约束网（Tanner 图）：每个校验节点要求相连比特异或为 0。迭代译码像“多人交叉核对账本”——高置信度比特不断把外信息传给被噪声污染的低置信度比特，逐轮把翻转比特拉回正确符号。",
        R"(L_{c\to v} = \prod \mathrm{sgn}(q_{v'\to c}) \cdot \max\!\left(\min|q_{v'\to c}| - \beta,\; 0\right))",
        "精确双曲正切 (SPA) 硬件代价高，商用基带普遍采用偏移最小和 (OMS) 并配合分层调度 (Layered)：每更新完一行校验立即回写后验 APP，收敛速度比泛洪调度快约 2 倍；配合校验和为零早停，高 SNR 下 1~2 次迭代即关断省电。",
        "将右侧 SNR 调至当前 MCS 译码门限附近（如 MCS=16 时调至 10~14 dB），观察 LLR 双峰分离度与 BLER 突变（瀑布区悬崖效应）。"
    },
    /* M04 (idx 3): 速率匹配与 HARQ */
    {
        "夹在 LDPC 编码器 (M03) 与物理资源映射之间：按当前时隙可用 RE 数从循环缓冲 (Circular Buffer) 截取指定长度的编码比特；若接收端 CRC 失败，则触发 HARQ 重传并做软合并。",
        "无线信道瞬时深衰落不可避免。若直接丢弃错包重发太浪费，HARQ-CC（追赶合并）把多次重传的同一比特 LLR 直接相加提升信噪比；HARQ-IR（增量冗余）更进一步，按 RV 顺序 0->2->3->1 每次发送不同的校验比特，既累积能量又不断降低等效码率。",
        R"(k_0(\mathrm{rv}) = \mathrm{floor}\!\left(\frac{a_{\mathrm{rv}}\,N_{\mathrm{cb}}}{66\,Z_c}\right) Z_c,\quad \mathrm{RV} \in \{0,2,3,1\})",
        "为什么默认顺序是 0, 2, 3, 1 而不是 0, 1, 2, 3？因为 RV0 和 RV3 包含完整系统比特可自译码，RV2 覆盖大量新校验比特，0->2->3->1 能让第 1 次重传就获得最大增量冗余增益。芯片中 HARQ 软缓存占据整个基带最大块的片上 SRAM。",
        "把右侧 SNR 调低至 2~6 dB（使初传失败触发重传），观察右侧柱状图第 1~4 次传输后合并平均 |LLR| 的单调跃升。"
    },
    /* M05 (idx 4): OFDM 参数集与资源网格 */
    {
        "上游承接调制后的 QAM 符号 (M01) 与导频 (DM-RS/PT-RS)，本模块把它们排布进 14 符号 × 12*N_PRB 子载波的时频二维网格，经 IFFT + 加循环前缀 (CP) 生成时域基带波形送往射频前端 (M11)。",
        "高速宽带信号在多径信道下会产生严重符号间串扰 (ISI)。OFDM 把宽带切成大量正交窄带子载波，让每个子载波上信道近似平坦；并在每个符号前复制尾部作为循环前缀 (CP)，只要最大多径时延小于 CP，线卷积就变成圆卷积，单抽头频域均衡即可消除 ISI。",
        R"(\Delta f = 15 \cdot 2^\mu\;\mathrm{kHz},\quad T_{\mathrm{slot}} = \frac{1\;\mathrm{ms}}{2^\mu})",
        "5G NR 引入可变参数集 μ：低频广覆盖用 μ=0/1（CP 长抗大时延），高频大带宽/高速移动用 μ=2/3（子载波宽抗相噪与多普勒）。每 0.5 ms 第 1 个符号多出 16κ 样点长 CP，确保各 μ 的时隙边界严格对齐。",
        "观察右侧 256 点实时频谱仪的主带宽占用、保护带滚降与底噪台阶；可前往「② 射频与链路 -> 同步与资源网格」查看 DM-RS/PT-RS 的精确 RE 排布。"
    },
    /* M06 (idx 5): TR 38.901 信道与路损 */
    {
        "位于发端射频 (M11) 与收端天线之间：决定电磁波经过自由空间、建筑反射/透射/绕射后的大尺度路径损耗和小尺度多径衰落，是后续同步 (M07)、信道估计 (M08) 和 MIMO 检测 (M09) 面对的真实物理环境。",
        "电波经直视 (LOS) 和多条建筑反射径以不同时延到达接收机。大尺度路损在断点距离 d'_BP 前后斜率由 22 陡增至 40（地面反射相消干涉）；小尺度多径在频域叠加出深浅不一的“频率选择性衰落凹口”，时延扩展 τ_rms 越大，相干带宽 Bc ≈ 1/(5τ_rms) 越窄。",
        R"(\mathrm{PL}_{\mathrm{UMa,LOS}} = 28 + 22\log_{10}(d_{3\mathrm{D}}) + 20\log_{10}(f_c),\quad B_c \approx \frac{1}{5\tau_{\mathrm{rms}}})",
        "工程仿真分两层：单链路算法研发常用 3GPP 38.901 TDL/CDL 统计信道（标准化可复现），站点级覆盖与波束验证则用 3D 射线追踪（真实几何遮挡与到达角）。本平台在「① 场景与信道」支持两类信道源一键切换。",
        "观察右侧实时多径功率时延谱 (CIR/PDP) 与频域响应 |H(f)|：多径抽头越分散，下方 |H(f)| 起伏越剧烈；也可在 ① 切换 38.901 TDL-C 对比。"
    },
    /* M07 (idx 6): 冷启动小区搜索与 CFO */
    {
        "接收机开机上电后的第一道关卡：在完全不知道小区 ID、符号边界和晶振频偏的情况下，先通过 PSS/SSS 捕获物理小区 ID (PCI) 并完成粗/细时频同步，才能正确切出 FFT 窗送往信道估计 (M08)。",
        "收发晶振误差与 UE 移动多普勒会导致载波频偏 (CFO)，使时域信号持续旋转相位并破坏 OFDM 子载波正交性 (ICI)；定时偏移 (STO) 则会在频域引入线性相位斜坡。利用 PSS 互相关与 CP 自相关可先抓粗定时/粗频偏，再用双列 DM-RS 做高精度细跟踪。",
        R"(N_{\mathrm{ID}}^{\mathrm{cell}} = 3 N_{\mathrm{ID}}^{(1)} + N_{\mathrm{ID}}^{(2)},\quad \Delta f = \frac{\angle(\sum r_2 r_1^*)}{2\pi T_{\mathrm{half}}})",
        "5G NR 共 336×3 = 1008 个 PCI。冷启动时最大可捕 CFO 受限于 ±SCS/2，超出整数倍子载波频偏需频域滑动搜索。硬件同步环路必须把残余 CFO 压到子载波间隔的 1% 以内，否则 256QAM 星座会显著旋转劣化。",
        "观察右侧 CP 滑窗自相关尖峰以及 14 符号 CFO 相位旋转轨迹：未补偿曲线随符号线性抬升，NCO 补偿后被拉平贴近 0 rad。"
    },
    /* M08 (idx 7): 信道估计 LS / DFT / LMMSE */
    {
        "上游承接同步与 FFT 后的频域接收符号 (M07)，本模块利用已知的 DM-RS 导频估计整张资源网格的无线信道矩阵 H_est(k,l)，为下游噪声估计与 MIMO 均衡 (M09) 提供精确信道参考。",
        "最简单的 LS 估计直接用接收导频除以已知导频，再线性插值到数据 RE，但会把导频上的噪声原封不动透传下去。DFT-CE 利用“真实多径能量集中在 CP 时延窗内，而噪声均匀铺满全时域”的物理特征，IFFT 后截断窗外噪声再 FFT；2D LMMSE 则按信道相关矩阵与 SNR 做最优维纳滤波。",
        R"(\hat{\mathbf{H}}_{\mathrm{LMMSE}} = \mathbf{R}_{hp}\left(\mathbf{R}_{pp} + \sigma^2 \mathbf{I}\right)^{-1}\hat{\mathbf{H}}_{\mathrm{LS}})",
        "低中 SNR 下 LMMSE/DFT 比 LS 可省出 3~8 dB CE NMSE；高 SNR 下噪声项 σ^2 I 趋近 0，LMMSE 自然收敛向 LS。商用芯片常把不同 τ_rms/SNR 档位的 LMMSE 系数预先离线算出存入 ROM，在线查表乘加实现近似最优且低时延。",
        "把右侧 SNR 从 20 dB 降到 2 dB，观察 |H_est(k)| 相对真值 |H_true(k)| 的毛刺变化；可在「② 射频与链路」切换 LS / DFT / 2D-LMMSE 对比 NMSE 差距。"
    },
    /* M09 (idx 8): MIMO 检测与 IRC */
    {
        "上游接收信道估计 H_est (M08) 与接收向量 y，本模块先估计空间噪声协方差 R_nn 并完成 Cholesky 白化，再分离多路并行数据流 s_hat 送往软解调 (M01)。",
        "多天线接收时，来自邻区基站的同频干扰具有明确到达角，在各接收天线上高度相关（称为“有色干扰”）。传统 MRC/白噪 MMSE 把干扰当各向同性白噪处理，性能雪崩；IRC 通过对 R_nn 做 Cholesky 分解并在白化域均衡，等效于在干扰来波方向自动挖出天线零陷。",
        R"(\mathbf{R}_{nn} = \mathbf{L}\mathbf{L}^H,\quad \mathbf{H}_w = \mathbf{L}^{-1}\mathbf{H},\quad \hat{\mathbf{s}} = (\mathbf{H}_w^H\mathbf{H}_w + \mathbf{I})^{-1}\mathbf{H}_w^H\mathbf{y}_w)",
        "空间白化后，后续无论是线性 MMSE 还是非线性 RML/K-Best 树搜索都可以直接复用标准白噪引擎，极大简化基带芯片架构。RB 级共享 R_nn 与块浮点偶数右移 shift_r 是降低 Cholesky 硬件开销的关键。",
        "把右侧顶部「色噪 INR」从 0 dB 拉到 12 dB，观察下方 R_nn 特征椭圆如何从正圆被拉成扁椭圆，以及星座图在 IRC 保护下的收敛表现。"
    },
    /* M10 (idx 9): 外环链路自适应 OLLA */
    {
        "位于接收机译码 CRC (M03) 之后并闭环回馈至发端调度器：结合瞬时 CSI（CQI/PMI/RI）与历史 ACK/NACK 统计，动态修正 SINR 偏置并选择最合适的调制编码方案 MCS。",
        "实际链路测量得到的 SINR 总存在偏差（如干扰突变、信道老化、硬件实现损耗），直接查表选 MCS 要么过于激进导致 BLER 飙升，要么过于保守浪费吞吐。OLLA 用极简的“锯齿步长”闭环：每错一包大幅减偏置降阶，每对一包小幅加偏置试探升阶，长期稳态 BLER 精确锁定在目标值（通常 10%）。",
        R"(\frac{\Delta_{\mathrm{down}}}{\Delta_{\mathrm{up}}} = \frac{\mathrm{BLER}_{\mathrm{target}}}{1 - \mathrm{BLER}_{\mathrm{target}}})",
        "目标 BLER = 10% 时步长比为 1:9（即 0.111）。配合 3GPP Type I PMI 闭环预编码和自动 RI 降秩（纯 LOS 下 4×4 主动降秩为 RI=2），可在高速移动与强相关性信道下最大化小区净吞吐。",
        "观察右侧 4 个 Type I PMI 码字的等效 SINR 柱状图对比，最高柱即当前信道最优波束；可前往「② 射频与链路 -> 接收机与自适应」运行多 TB OLLA 收敛轨迹。"
    },
    /* M11 (idx 10): 射频损伤与 DPD */
    {
        "位于基带 IFFT (M05) 与天线辐射 (M06) 之间的模拟/数字前端 (RF/DFE)：真实功放 (PA)、本振相噪、I/Q 失配、DC 偏置与采样频偏 (SFO) 都在此处引入非线性与相位畸变。",
        "OFDM 是大量独立子载波叠加，峰值平均功率比 (PAPR) 高达 9~10 dB。若功放回退 (IBO) 过小，峰值冲入饱和区产生三/五阶互调，既劣化带内 EVM 又抬升邻道频谱再生 (ACLR)。数字预失真 (DPD) 在进 PA 前施加逆非线性，但在回退低于 PAPR 时受限于 DAC 满幅硬削峰。",
        R"(y[n] = \sum_{k,m} a_{k,m}\, x[n-m]\,|x[n-m]|^{2k},\quad \mathrm{IRR} = 10\log_{10}\!\left|\frac{1+g e^{j\phi}}{1-g e^{j\phi}}\right|^2)",
        "商用基站普遍组合 CFR 削峰 + ILA 间接学习 DPD，在满足 45 dB ACLR 规范前提下少退 3~5 dB 功放回退，整机功放效率提升一倍以上；毫米波频段还必须依赖 PT-RS 跟踪消除本振公共相位误差 (CPE)。",
        "观察右侧 256 点主链路实时频谱仪，点击上方按钮前往「② 射频前端 DFE」拉低 PA 回退并开关 DPD/CFR/带外干扰，亲眼看邻道肩膀如何压低。"
    },
    /* M12 (idx 11): 定点化与 bit-true 模型 */
    {
        "贯穿整个基带算法向数字芯片 RTL 落地的桥梁：把浮点仿真验证通过的 FFT/CE/Cholesky/MMSE/LLR/LDPC 算法转化为严格位宽受限的 bit-true 定点模型，并生成 .vec/.hex 黄金向量与 Verilog 仿真对拍。",
        "硬件乘法器面积随位宽平方增长，SRAM 功耗随存储比特数线性增长。定点化本质是在“硬件面积/功耗”与“量化底噪/饱和截断带来的 BLER 损失 (Implementation Loss)”之间寻找最佳拐点：每多 1 bit 约带来 6.02 dB SQNR 增益。",
        R"(\mathrm{SQNR}_{\mathrm{dB}} \approx 6.02\,W + 1.76 - \mathrm{PAPR}_{\mathrm{dB}})",
        "商用基带芯片对全链路定点实现损失的红线通常为 ≤ 0.2~0.5 dB (@BLER=10%)。关键技巧包括：FFT 逐级右移防溢出、Cholesky 逐 RB 块浮点偶数右移 shift_r、LLR 饱和截断 S(8,3) 与半向偶舍入 (Convergent Rounding) 消除直流偏置。",
        "观察右侧 CTP-MIMO 逐 RB 块浮点指数追踪曲线，点击上方按钮前往「④ 数字IC/RTL」运行浮点 vs 定点实现损失扫频并导出 RTL .hex 向量。"
    },
    /* M13 (idx 12): 系统级: 关联、调度与边缘吞吐 */
    {
        "从单链路物理层跃升到多小区网络视角：在 7/19 站 3 扇区蜂窝拓扑下，综合评估 RSRP 小区关联、同频邻区干扰、无线资源调度器 (RR/PF/Max-C/I) 与基站天线下倾角规划。",
        "全网满负载同频复用时，小区中心用户 SINR 高达 20 dB，而 5% 边缘用户往往跌至 0 dB 以下。Max-C/I 只挑信道最好的用户发包，小区总吞吐最高但直接饿死边缘用户；比例公平 (PF) 按瞬时速率与历史平均速率之比排序，在多用户分集增益与公平性间取得最佳折中。",
        R"(k^* = \arg\max_k \frac{r_k(t)}{\bar{R}_k(t)},\quad J = \frac{(\sum x_i)^2}{n \sum x_i^2})",
        "天线电下倾角存在经典折中：下倾过小 (0°) 信号越区覆盖造成严重邻区干扰；下倾过大 (20°) 导致本小区边缘出现覆盖空洞。通过「③ 系统级网规」可将 5% 最差边缘 UE 一键下钻导入单链路，打通网规与基带算法闭环。",
        "观察右侧 7 站 UMa 几何 SINR CDF 曲线的 5% 边缘与 50% 中位数位置，点击上方按钮前往「③ 系统级网规」对比 RR/PF/Max-C/I 与电下倾角扫描。"
    },
    /* M14 (idx 13): BLER 统计与置信区间 */
    {
        "贯穿所有链路级蒙特卡洛仿真的科学方法论底座：决定每档 SNR 应该跑多少个传输块 (TB)、何时可以提前停止、以及两条算法的 BLER 曲线差距是否具有统计显著性。",
        "每次 TB 译码成败是一次伯努利试验，测得的 BLER 只是真实概率 p 的样本估计。在 p=0.01 或 0.1 时，只跑 10 个 TB 看到 0 错块或 2 错块完全可能是随机波动；必须给出 95% Wilson 置信区间，并采用“累计错块数达到门限 (如 100 块) 即停”的早停法则，才能既省算力又保证结论可信。",
        R"(n \approx \frac{z^2 (1 - p)}{p\,\varepsilon^2},\quad z_{95\%} = 1.96)",
        "工程仿真中比较两种算法（如 IRC vs MRC）时，若两者的 95% Wilson 置信区间重叠，就不能草率宣称谁更优；高 SNR 低 BLER 点需大幅增加最大 TB 上限，而低 SNR 高 BLER 点很快集满错块即可早停释放算力。",
        "点击右侧按钮运行 7 点 SNR 扫频生成实时 BLER 瀑布曲线，或在「② 射频与链路 -> SNR 扫频与实时趋势」观察持续仿真中累计 BLER 如何随 TB 数增加逐步收敛。"
    }
};

/* 18 道随堂考题的逐题详细原理解析 */
static const char *edu_quiz_explain(const char *qid) {
    if (!qid) return "";
    if (!strcmp(qid, "M01.1")) return "解析：由 QPSK 的 max-log 公式 LLR = 2√2·Re(r)/σ² 可知，LLR 幅度与噪声方差 σ² 成反比；σ² 翻倍意味着信道不确定性加倍，因此软信息置信度 LLR 幅度减半（选 B）。";
    if (!strcmp(qid, "M01.2")) return "解析：调制阶数 M = 2^Qm，16QAM 满足 2^4 = 16，因此每个复符号携带 Qm = 4 比特（I 轴 2 bit + Q 轴 2 bit）。";
    if (!strcmp(qid, "M02.1")) return "解析：3GPP 38.211 规定 Gold 序列由两路 31 级 m 序列异或生成，预跑 Nc=1600 拍用于充分混合寄存器状态，使不同 c_init（不同小区/RNTI）产生的序列互相关性接近零（选 B）。";
    if (!strcmp(qid, "M02.2")) return "解析：CRC24A 中的“24”即表示生成多项式 g_CRC24A(D) 的最高次数为 24 阶，校验位长度为 24 bit。";
    if (!strcmp(qid, "M03.1")) return "解析：min-sum 用最小值近似精确 tanh 乘积运算，数学上恒大于精确外信息幅度（高估置信度）；offset min-sum 通过减去偏置 β 修正该高估，显著降低误码平台（选 B）。";
    if (!strcmp(qid, "M03.2")) return "解析：分层译码 (Layered) 每处理完一个校验行块就立即更新变量节点后验 APP，后续行块在同一轮迭代内就能用到最新信息，因此收敛速度约为传统泛洪调度的 2 倍。";
    if (!strcmp(qid, "M04.1")) return "解析：3GPP 38.212 推荐的 HARQ-IR 冗余版本顺序为 0 -> 2 -> 3 -> 1（选 B），确保初传 RV0 自译码、首次重传 RV2 提供最大新增校验比特、第二次重传 RV3 再次补充完整系统比特。";
    if (!strcmp(qid, "M05.1")) return "解析：NR 时隙长度 T_slot = 1 ms / 2^μ。当 μ = 1（30 kHz 子载波间隔）时，1 ms 子帧包含 2 个时隙，每时隙长度为 0.5 ms。";
    if (!strcmp(qid, "M05.2")) return "解析：DM-RS Type 1 采用频域梳状间隔 2（偶数或奇数子载波），每个 PRB 共 12 个子载波，因此单个 DM-RS 符号每 PRB 占用 12 / 2 = 6 个 RE。";
    if (!strcmp(qid, "M06.1")) return "解析：3GPP TR 38.901 UMa 断点距离公式为 d'_BP = 4·h'_BS·h'_UT·f_c / c（本题参考口径取约 1121 m，±30 m 内均判正确）；超过断点后地面反射与直视径发生相消干涉，路损斜率由 22 陡增至 40 dB/十倍频。";
    if (!strcmp(qid, "M07.1")) return "解析：5G NR 物理小区 ID N_ID^cell = 3·N_ID^(1) + N_ID^(2)，其中 SSS 承载 336 组 (0..335)，PSS 承载 3 组 (0..2)，共计 336 × 3 = 1008 个唯一 PCI。";
    if (!strcmp(qid, "M08.1")) return "解析：由 H_LMMSE = R_hp (R_pp + σ²I)^(-1) H_LS 可见，当 SNR 很高（σ² -> 0）时，维纳滤波退化为无噪声插值，因此 LMMSE 与 LS 的 NMSE 差距会不断缩小（选 B）。";
    if (!strcmp(qid, "M09.1")) return "解析：IRC 干扰抑制合并的核心是利用噪声加干扰协方差矩阵 R_nn 的 Cholesky 因子做空间白化，从而在定向干扰方向形成零陷（选 B）。";
    if (!strcmp(qid, "M10.1")) return "解析：OLLA 稳态时上调与下调期望相等：Δ_down·(1-BLER_t) = Δ_up·BLER_t，故 Δ_down/Δ_up = 0.1 / 0.9 ≈ 0.111。";
    if (!strcmp(qid, "M11.1")) return "解析：当输入回退小于 OFDM 的 PAPR（约 9~10 dB）时，预失真器为了补偿 PA 压缩需要输出更大的峰值，直接撞上 DAC 满幅硬限幅，产生不可逆削峰失真，限制 DPD 收益（选 B）。";
    if (!strcmp(qid, "M12.1")) return "解析：满幅正弦波的理想均匀量化信噪比为 SQNR = 6.02·W + 1.76 dB；代入 W = 16 bit 得 6.02×16 + 1.76 = 98.08 dB（约 98 dB）。";
    if (!strcmp(qid, "M13.1")) return "解析：Jain 公平指数 J = (Σx_i)² / (n·Σx_i²)。当所有 n 个用户吞吐完全相等 (x_i = c) 时，分子分母均为 n²c²，J 取得最大值 1。";
    if (!strcmp(qid, "M14.1")) return "解析：由样本量估算公式 n ≈ z²(1-p)/(p·ε²)，代入 z=1.96、p=0.1、相对误差 ε=0.1 得 n ≈ 3.8416 × 0.9 / (0.1 × 0.01) ≈ 3457 个传输块。";
    return "可结合左侧五段式精讲与右侧实时图像核对物理规律。";
}

/* 校验数值题输入 (解析 "val±tol" 字符串) */
static int edu_check_numeric_ans(const char *input, const char *ans_spec) {
    if (!input || !input[0] || !ans_spec || !ans_spec[0]) return 0; /* 0=未作答 */
    char *endp = nullptr;
    double v = strtod(input, &endp);
    if (endp == input) return -1;
    double target = 0.0, tol = 0.0;
    const char *pm = strstr(ans_spec, "±");
    target = atof(ans_spec);
    if (pm) tol = atof(pm + strlen("±"));
    return (fabs(v - target) <= tol + 1e-9) ? 1 : -1; /* 1=正确, -1=偏差 */
}

#endif /* EM3D_WS_EDU_CURRICULUM_HPP */
