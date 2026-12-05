/* ws_edu.hpp — ⑤ 课程与实验工作区 (统一 M01~M14 目录 + 考题实时联动图示 + 排障实时对比图 + 交互实验与步进动画) */
#ifndef EM3D_WS_EDU_HPP
#define EM3D_WS_EDU_HPP
#include "ws_edu_curriculum.hpp"

static int edu_mod_primary_quest(int mod_idx) {
    static const int map_q[14] = {
        7,  /* M01: 调制与 AWGN 下的 LLR -> Q8 */
        0,  /* M02: CRC 与 Gold 加扰 -> Q1 */
        7,  /* M03: LDPC 分层 min-sum 译码 -> Q8 */
        8,  /* M04: 速率匹配与 HARQ -> Q9 */
        0,  /* M05: OFDM 参数集与资源网格 -> Q1 */
        1,  /* M06: TR 38.901 信道与路损 -> Q2 */
        2,  /* M07: 冷启动小区搜索与 CFO -> Q3 */
        4,  /* M08: 信道估计 LS/DFT/LMMSE -> Q5 (旁挂 Q4) */
        6,  /* M09: MIMO 检测与 IRC -> Q7 (旁挂 Q6) */
        9,  /* M10: 外环链路自适应 OLLA -> Q10 */
        -1, /* M11: 射频损伤与 DPD */
        -1, /* M12: 定点化与 bit-true */
        -1, /* M13: 系统级网规 */
        -1  /* M14: BLER 统计与置信区间 */
    };
    return (mod_idx >= 0 && mod_idx < 14) ? map_q[mod_idx] : -1;
}

/* 考题右侧实时联动图示：为 M01..M14 每个模块提供与其考题直接对应的实时可调图像 + [图意]/[成因] */
/* 模块专属「一键互动对比实验」按钮组：让学习者点击即见物理现象对比 */
static void draw_edu_interactive_presets(int mod_idx) {
    ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.32f, 1.0f), "一键互动对比实验:");
    ImGui::SameLine();
    bool trig = false;
    if (mod_idx == 0) { /* M01 调制与 LLR */
        if (ImGui::SmallButton("QPSK 强场##ep1")) { g_nrcfg.mcs = 4; g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 16.0; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("64QAM 门限##ep2")) { g_nrcfg.mcs = 18; g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 15.0; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("256QAM 高压##ep3")) { g_nrcfg.mcs = 27; g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 16.0; trig = true; }
    } else if (mod_idx == 2) { /* M03 LDPC */
        if (ImGui::SmallButton("高SNR快速收敛##ep1")) { g_nrcfg.mcs = 14; g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 18.0; g_nrcfg.ldpc_q_bits = 8; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("门限瀑布区##ep2")) { g_nrcfg.mcs = 18; g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 11.0; g_nrcfg.ldpc_q_bits = 8; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("Q4定点截断##ep3")) { g_nrcfg.mcs = 16; g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 12.0; g_nrcfg.ldpc_q_bits = 4; trig = true; }
    } else if (mod_idx == 3) { /* M04 HARQ */
        if (ImGui::SmallButton("高SNR 1次成功##ep1")) { g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 16.0; g_nrcfg.max_retx = 4; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("低SNR HARQ-IR 4次救活##ep2")) { g_nrcfg.mcs = 10; g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 3.5; g_nrcfg.max_retx = 4; g_nrcfg.harq_mode = NR_HARQ_IR; trig = true; }
    } else if (mod_idx == 5) { /* M06 信道 */
        if (ImGui::SmallButton("3D 射线追踪##ep1")) { g_chan_src = 0; run_probe_at(g_has_probe ? g_probe.rx : g_rb); }
        ImGui::SameLine();
        if (ImGui::SmallButton("38.901 TDL-C (NLOS 300ns)##ep2")) { g_chan_src = 3; g_chan_ds_ns = 300.0f; run_probe_at(g_has_probe ? g_probe.rx : g_rb); }
        ImGui::SameLine();
        if (ImGui::SmallButton("38.901 TDL-D (LOS 30ns)##ep3")) { g_chan_src = 4; g_chan_ds_ns = 30.0f; run_probe_at(g_has_probe ? g_probe.rx : g_rb); }
    } else if (mod_idx == 6) { /* M07 同步与 CFO */
        if (ImGui::SmallButton("正常同步##ep1")) { g_nrcfg.cfo_hz = 0.0; g_nrcfg.cfo_comp_en = 1; g_nrcfg.remove_tau0 = 1; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("注入 +450Hz CFO##ep2")) { g_nrcfg.cfo_hz = 450.0; g_nrcfg.cfo_comp_en = 1; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("关闭CFO补偿看旋转##ep3")) { g_nrcfg.cfo_hz = 450.0; g_nrcfg.cfo_comp_en = 0; trig = true; }
    } else if (mod_idx == 7) { /* M08 信道估计 */
        if (ImGui::SmallButton("LS 线性插值##ep1")) { g_nrcfg.ce_mode = NR_CE_LS_LINEAR; g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 6.0; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("DFT 去噪##ep2")) { g_nrcfg.ce_mode = NR_CE_DFT; g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 6.0; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("2D-LMMSE 最优##ep3")) { g_nrcfg.ce_mode = NR_CE_LMMSE; g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = 6.0; trig = true; }
    } else if (mod_idx == 8) { /* M09 MIMO 与 IRC */
        if (ImGui::SmallButton("无色噪白噪##ep1")) { g_nrcfg.interf_inr_db = -100.0; g_nrcfg.mrc_en = 0; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("12dB色噪+MRC雪崩##ep2")) { g_nrcfg.interf_inr_db = 12.0; g_nrcfg.mrc_en = 1; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("12dB色噪+IRC救活##ep3")) { g_nrcfg.interf_inr_db = 12.0; g_nrcfg.mrc_en = 0; trig = true; }
    } else if (mod_idx == 10) { /* M11 射频与 DPD */
        if (ImGui::SmallButton("线性高IBO##ep1")) { g_nrcfg.pa_ibo_db = 0.0; g_nrcfg.dpd_en = 0; g_nrcfg.oob_interf_dbm = 0.0; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("低IBO 3dB 频谱再生##ep2")) { g_nrcfg.pa_ibo_db = 3.0; g_nrcfg.dpd_en = 0; g_nrcfg.cfr_en = 0; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("开启 CFR+DPD 线性化##ep3")) { g_nrcfg.pa_ibo_db = 3.0; g_nrcfg.dpd_en = 1; g_nrcfg.cfr_en = 1; trig = true; }
    } else if (mod_idx == 11) { /* M12 定点化 */
        if (ImGui::SmallButton("12-bit 近似浮点##ep1")) { g_nrcfg.adc_bits = 12; g_nrcfg.ldpc_q_bits = 8; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("6-bit 实用ADC##ep2")) { g_nrcfg.adc_bits = 6; g_nrcfg.ldpc_q_bits = 6; trig = true; }
        ImGui::SameLine();
        if (ImGui::SmallButton("4-bit 严重削波##ep3")) { g_nrcfg.adc_bits = 4; g_nrcfg.ldpc_q_bits = 4; trig = true; }
    } else {
        if (ImGui::SmallButton("强场 LOS 预设##ep1")) { apply_teaching_preset(1); }
        ImGui::SameLine();
        if (ImGui::SmallButton("城市 NLOS 深衰落##ep2")) { apply_teaching_preset(2); }
    }
    if (trig) { capture_ghost_h(); start_nr(); }
}

static void draw_edu_module_live_visual(int mod_idx) {
    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "实时联动观察区 (可边调参数边观察图像，再作答左侧考题)");
    /* 顶部快捷微调条：实时驱动主链路 */
    bool chg = false;
    ImGui::SetNextItemWidth(S(115.0f));
    chg |= ImGui::SliderInt("MCS##edq", &g_nrcfg.mcs, 0, 27);
    ImGui::SameLine();
    float snr = (float)g_nrcfg.snr_db;
    ImGui::SetNextItemWidth(S(125.0f));
    if (ImGui::SliderFloat("SNR##edq", &snr, -4.0f, 28.0f, "%.1f dB")) {
        g_nrcfg.snr_from_rt3 = 0; g_nrcfg.snr_db = snr; chg = true;
    }
    ImGui::SameLine();
    float inr = (g_nrcfg.interf_inr_db > -50.0) ? (float)g_nrcfg.interf_inr_db : 0.0f;
    ImGui::SetNextItemWidth(S(115.0f));
    if (ImGui::SliderFloat("色噪INR##edq", &inr, 0.0f, 16.0f, "%.1f dB")) {
        g_nrcfg.interf_inr_db = (inr > 0.5f) ? (double)inr : -100.0; chg = true;
    }
    if (chg) start_nr();
    draw_edu_interactive_presets(mod_idx);
    ImGui::Separator();

    float ph = S(215.0f);
    if (mod_idx == 0 || mod_idx == 2) {
        /* M01 调制与 LLR / M03 LDPC: 实时星座图 + LLR 分布直方图 */
        if (ImPlot::BeginPlot("实时均衡后星座图 (I/Q 散点)##educonst", ImVec2(-1, ph), ImPlotFlags_Equal)) {
            ImPlot::SetupAxes("同相 I", "正交 Q");
            ImPlot::SetupAxisLimits(ImAxis_X1, -1.65, 1.65, ImGuiCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, -1.65, 1.65, ImGuiCond_Always);
            if (g_nr_ok) {
                ImPlot::PlotScatter("均衡符号", g_nr.const_i, g_nr.const_q, 256);
            }
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "展示均衡后 256 个 QAM 星座点分布；点团越紧致、越靠近标准格点，EVM 越低、软判决 LLR 越可靠。",
            "AWGN 噪声方差增大或高阶调制 (64/256QAM) 最小欧氏距离缩小，会导致点团扩散跨过判决边界，引发硬判决误码与低置信度 LLR。");

        float ly[24];
        for (int i = 0; i < 24; i++) ly[i] = (float)g_nr.llr_hist_y[i];
        if (ImPlot::BeginPlot("LDPC 输入软信息 LLR 直方图##edullr", ImVec2(-1, S(175.0f)))) {
            ImPlot::SetupAxes("LLR 值 (正=判0, 负=判1)", "比特计数");
            if (g_nr_ok) ImPlot::PlotBars("LLR 分布", g_nr.llr_hist_x, ly, 24, 0.65f);
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "展示解扰后送入 LDPC 译码器的软比特 LLR 统计分布；双峰越远离 0，说明译码器置信度越高。",
            "高 SNR 下比特 0/1 的似然比呈对称双峰分离；低 SNR 或过窄定点位宽会造成零点附近混叠或两端截断，降低迭代译码纠错能力。");
    } else if (mod_idx == 1 || mod_idx == 4) {
        /* M02 CRC/加扰 / M05 OFDM 资源网格: 256点实时频谱仪 + 当前比特流摘要 */
        draw_rx_spectrum_widget(S(230.0f));
        ImGui::Separator();
        if (g_nr_ok) {
            draw_colored_wrapped(ImVec4(0.35f, 0.94f, 0.72f, 1.0f),
                "当前 OFDM 参数集: PRB=%d (%d 子载波) | SCS=%.0f kHz | PAPR=%.2f dB | 有效吞吐=%.2f Mbps | BLER=%.3f",
                g_nrcfg.n_prb, g_nrcfg.n_prb * 12, g_nrcfg.scs_khz, g_nr.papr_db, g_nr.throughput_mbps, g_nr.bler);
        }
    } else if (mod_idx == 3) {
        /* M04 速率匹配与 HARQ: HARQ-IR 多次重传 |LLR| 递增 + 当前 BLER */
        float tx_x[4] = { 1, 2, 3, 4 };
        if (ImPlot::BeginPlot("HARQ-IR 多次重传软合并 |LLR| 能量递增##eduharq", ImVec2(-1, ph))) {
            ImPlot::SetupAxes("传输次数 (RV0 -> RV2 -> RV3 -> RV1)", "平均 |LLR|");
            if (g_nr_ok) ImPlot::PlotBars("|LLR| 均值", tx_x, g_nr.harq_tx_llr_abs, 4, 0.48f);
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "展示第 1~4 次 HARQ 传输软合并后的平均 |LLR| 幅度；随重传次数增加，合并后软信息能量单调增强。",
            "HARQ-IR 每次发送不同冗余版本 (RV) 的校验比特，既累积接收信号能量又降低等效码率，从而在低 SNR 下把初传失败的 TB 救活。");
    } else if (mod_idx == 5) {
        /* M06 TR 38.901 信道与路损: 实时 CIR 功率时延谱 + |H(f)| */
        if (ImPlot::BeginPlot("实时多径功率时延谱 (CIR / PDP)##educir", ImVec2(-1, ph))) {
            ImPlot::SetupAxes("时延 (ns)", "归一化路径功率 (dB)");
            if (g_cir_n > 0) ImPlot::PlotBars("多径抽头", g_cir_tau, g_cir_pdb, g_cir_n, 4.0f);
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "展示当前无线信道的各条多径到达时延与功率分布；抽头跨度决定时延扩展 τ_rms 与相干带宽 B_c。",
            "反射/绕射径比直视径走过更长几何路程，产生多径时延差；当 τ_rms 增大时，相干带宽 B_c ≈ 1/(5τ_rms) 变窄，频域衰落加剧。");
        int nsc = std::min(128, std::max(0, g_nr.n_sc_vis));
        if (nsc > 0 && ImPlot::BeginPlot("频域信道响应 |H(f)| (频率选择性衰落)##educfr", ImVec2(-1, S(175.0f)))) {
            ImPlot::SetupAxes("子载波索引 k", "|H(k)|");
            ImPlot::PlotLine("真值 |H_true(k)|", g_nr.h_true_mag, nsc);
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "展示多径叠加在频域形成的幅度起伏；深陷凹口处的子载波信噪比会骤降。",
            "不同时延的多径在各子载波频率上以不同相位叠加，相消干涉处形成频域深衰落凹口。");
    } else if (mod_idx == 6) {
        /* M07 冷启动小区搜索与 CFO: CP 自相关峰 + 14 符号 CFO 相位旋转轨迹 */
        if (ImPlot::BeginPlot("CP 滑窗自相关定时同步峰 (van de Beek)##educp", ImVec2(-1, S(185.0f)))) {
            ImPlot::SetupAxes("样点偏移", "归一化相关度");
            if (g_nr_ok) ImPlot::PlotLine("CP 相关", g_nr.cp_corr, 64);
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "利用 OFDM 循环前缀与符号尾部的重复性做滑动相关，尖峰位置即符号起始边界，峰值相位给出粗频偏估计。",
            "CP 复制了 OFDM 符号末尾样点，对齐时相关度达到最大；噪声越大或多径时延越长，主峰越平缓。");
        float sx[14]; for (int i = 0; i < 14; i++) sx[i] = (float)i;
        if (ImPlot::BeginPlot("14 符号 CFO 相位旋转轨迹 (补偿前 vs 补偿后)##educfo", ImVec2(-1, S(185.0f)))) {
            ImPlot::SetupAxes("OFDM 符号 l", "累积相位 (rad)");
            if (g_nr_ok) {
                ImPlot::PlotLine("未补偿 (随符号线性旋转)", sx, g_nr.cfo_sym_phase_raw, 14);
                ImPlot::PlotLine("NCO 补偿后 (拉平归零)", sx, g_nr.cfo_sym_phase_comp, 14);
            }
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "对比载波频偏 (CFO) 补偿前后的 14 符号相位演化；未补偿时相位线性漂移，补偿后趋近 0。",
            "收发本振频差与高速多普勒造成 Δφ = 2π·Δf·t 随时间累积旋转，若不补偿会导致星座图旋转成圆环并破坏子载波正交性 (ICI)。");
    } else if (mod_idx == 7) {
        /* M08 信道估计 LS/DFT/LMMSE: |H_true| vs |H_est| */
        int nsc = std::min(128, std::max(0, g_nr.n_sc_vis));
        if (ImPlot::BeginPlot("信道估计对比: 真值 |H_true| vs 估计 |H_est|##educe", ImVec2(-1, ph))) {
            ImPlot::SetupAxes("子载波索引 k", "|H(k)|");
            if (g_nr_ok && nsc > 0) {
                ImPlot::PlotLine("真值 |H_true|", g_nr.h_true_mag, nsc);
                ImPlot::PlotLine("估计 |H_est|", g_nr.h_est_mag, nsc);
            }
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "对比信道估计输出 |H_est(k)| 与真值 |H_true(k)| 的贴合程度；两线越重合，CE NMSE 越低。",
            "LS 插值直接把导频噪声透传到数据 RE；DFT 截断窗和 2D LMMSE 利用多径有限时延与频域相关性滤除带外噪声，显著降低估计误差。");
    } else if (mod_idx == 8) {
        /* M09 MIMO 检测与 IRC: 均衡后星座图 + Cholesky 噪声椭圆 */
        if (ImPlot::BeginPlot("MIMO 均衡后星座图 (IRC vs MRC 可切换对比)##edumimo", ImVec2(-1, S(195.0f)), ImPlotFlags_Equal)) {
            ImPlot::SetupAxes("I", "Q");
            ImPlot::SetupAxisLimits(ImAxis_X1, -1.65, 1.65, ImGuiCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, -1.65, 1.65, ImGuiCond_Always);
            if (g_nr_ok) ImPlot::PlotScatter("均衡输出", g_nr.const_i, g_nr.const_q, 256);
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "观察同频色噪干扰下 MIMO 均衡输出的星座收敛度；调高上方色噪 INR 可直观对比 IRC 白化抑噪能力。",
            "邻区定向干扰在多天线间高度相关，IRC 利用噪声协方差 R_nn 的 Cholesky 分解做空间白化，在干扰来波方向形成零陷。");
        ImGui::TextDisabled("当前主链路空间噪声协方差 R_nn 特征椭圆 (圆=白噪, 扁椭圆=强定向色噪):");
        draw_cholesky_ellipse(g_nr.ne_rn00, g_nr.ne_rn01_re, g_nr.ne_rn01_im, g_nr.ne_rn11);
    } else if (mod_idx == 9) {
        /* M10 OLLA 与闭环 CSI: Type I PMI 码本增益柱状图 */
        float px[4] = { 0, 1, 2, 3 };
        if (ImPlot::BeginPlot("Type I 码本 PMI (0..3) 等效 SINR 对比##edupmi", ImVec2(-1, ph))) {
            ImPlot::SetupAxes("PMI 码字索引", "等效 SINR (dB)");
            if (g_nr_ok) ImPlot::PlotBars("码字 SINR", px, g_nr.csi_pmi_sinr_db, 4, 0.50f);
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "展示各 PMI 预编码码字对应的接收等效 SINR；最高柱即为 UE 上报的最优 PMI。",
            "发端多天线按最优预编码向量加权发射，使多路信号在接收端同相叠加形成波束赋形增益；配合 OLLA 闭环偏移把 BLER 稳在 10%。");
    } else if (mod_idx == 10) {
        /* M11 射频与 DPD: 实时 256点主链路频谱仪 */
        draw_rx_spectrum_widget(S(240.0f));
    } else if (mod_idx == 11) {
        /* M12 定点化: 实时 CTP-MIMO 块浮点指数追踪 */
        int nrb = std::min(24, std::max(1, g_nr.n_rb_vis));
        float rbx[24], shf[24], exph[24];
        for (int i = 0; i < nrb; i++) { rbx[i] = (float)i; shf[i] = (float)g_nr.ctp_rb_shift_r[i]; exph[i] = (float)g_nr.ctp_rb_exp_hw[i]; }
        if (ImPlot::BeginPlot("CTP-MIMO 逐 RB 块浮点指数追踪##edubfp", ImVec2(-1, ph))) {
            ImPlot::SetupAxes("PRB 索引", "硬件指数/右移位");
            ImPlot::PlotStairs("shift_r (偶数右移)", rbx, shf, nrb);
            ImPlot::PlotStairs("n_exp_hw (公共指数)", rbx, exph, nrb);
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "展示逐 RB 块浮点硬件缩放指数与偶数右移位，反映芯片定点化时兼顾动态范围与位宽面积的核心机制。",
            "每个 RB 独立维护公共指数可避免全带统一缩放导致的深衰落 RB 下溢或强干扰 RB 饱和溢出。");
    } else if (mod_idx == 12) {
        /* M13 系统级网规: 快速预览 7 站几何 SINR CDF */
        static std::vector<float> s_ex, s_ey;
        if (s_ex.empty()) {
            NrSlsCfg sc; nr_sls_default(&sc); sc.n_rings = 1; sc.ue_per_cell = 6;
            NrSlsResult sr;
            if (nr_sls_drop(&sc, &sr) == 0) { sls_cdf(sr.geo_sinr_db, sr.n_ue, s_ex, s_ey); nr_sls_free(&sr); }
        }
        if (!s_ex.empty() && ImPlot::BeginPlot("7 站 21 扇区 UMa 几何 SINR 分布 (CDF)##edusls", ImVec2(-1, ph))) {
            ImPlot::SetupAxes("几何 SINR (dB)", "累积概率 CDF");
            ImPlot::SetupAxisLimits(ImAxis_Y1, 0.0, 1.02, ImGuiCond_Always);
            ImPlot::PlotLine("UMa 7站 CDF", s_ex.data(), s_ey.data(), (int)s_ex.size());
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "展示多小区网络中全体 UE 的几何 SINR 累积分布；纵轴 0.05 处对应 5% 小区边缘用户性能。",
            "多小区同频复用下，边缘用户同时受服务站路损和邻区强同频干扰压制，需依靠电下倾角与 PF 调度平衡吞吐与公平性。");
    } else {
        /* M14 BLER 统计与置信区间 */
        if (g_sweep.valid && ImPlot::BeginPlot("SNR 扫频 BLER 瀑布图##edusw", ImVec2(-1, ph))) {
            ImPlot::SetupAxes("SNR (dB)", "BLER");
            ImPlot::SetupAxisLimits(ImAxis_Y1, -0.04, 1.05, ImGuiCond_Always);
            ImPlot::PlotLine("IRC + LMMSE", g_sweep.snr_db, g_sweep.bler_irc, NR_SWEEP_PTS);
            ImPlot::PlotLine("MRC (无白化)", g_sweep.snr_db, g_sweep.bler_mrc, NR_SWEEP_PTS);
            ImPlot::EndPlot();
        } else {
            if (ImGui::Button("运行 7 点 SNR 扫频生成瀑布图##eduswbtn")) start_sweep_async();
            ImGui::TextDisabled("点击按钮或前往 ② 射频与链路 -> SNR 扫频生成实时 BLER 瀑布曲线");
        }
        draw_chart_note(
            "展示 BLER 随 SNR 下降的瀑布曲线；有限 TB 样本统计的 BLER 需结合 Wilson 置信区间评估可信度。",
            "低 BLER (如 10^-2) 时错块属于稀有事件，至少需累计 30~100 个错块才能使置信区间收敛，否则单次仿真波动极大。");
    }
}

static void draw_edu_workspace(void) {
    static int s_prob = 0, s_cause = 0, s_ntb = 10;
    static int s_quiz_sel[64][EDU_MAX_QUIZ];
    static char s_quiz_num[64][EDU_MAX_QUIZ][24];
    static int s_fault_ans[32];
    static bool s_init = false;
    static bool s_have_sym = false;
    static EduSymptom s_sym[2];
    static int s_sym_prob = -1;
    /* 排障题实时故障 vs 参考单时隙波形快照 (选题目即自动生成可视化诊断图) */
    static int s_diag_prob = -1;
    static bool s_have_diag = false;
    static NrResult s_diag_fault = {}, s_diag_ref = {};
    static double s_score = -1, s_max = 0;
    static char s_grade_msg[160] = "";
    static int s_sub_quest_alt = 0;
    if (!s_init) {
        memset(s_quiz_sel, -1, sizeof(s_quiz_sel));
        memset(s_quiz_num, 0, sizeof(s_quiz_num));
        memset(s_fault_ans, 0, sizeof(s_fault_ans));
        s_init = true;
    }

    const int nm = edu_module_count() < 64 ? edu_module_count() : 64;
    const int np = edu_problem_count() < 32 ? edu_problem_count() : 32;
    if (g_edu_sel_mod < 0) g_edu_sel_mod = 0;
    if (g_edu_sel_mod >= nm) g_edu_sel_mod = nm - 1;

    float avail_w = ImGui::GetContentRegionAvail().x;
    float avail_h = ImGui::GetContentRegionAvail().y;
    float left_w  = clampf(avail_w * 0.21f, S(225.0f), S(285.0f));

    /* 左栏: 按信号流连贯编排的 5 阶段 × 14 模块学习路线 */
    ImGui::BeginChild("##EduModDir", ImVec2(left_w, avail_h), true);
    ImGui::TextColored(ImVec4(0.45f, 0.88f, 1.0f, 1.0f), "信号流体系课程 (14 课)");
    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled)); ImGui::TextWrapped("发端 -> 信道 -> 接收 -> 网规 -> 芯片"); ImGui::PopStyleColor();
    {
        int q_tot = 0, q_ok = 0;
        for (int i = 0; i < nm; i++) {
            const EduModule *mi = edu_module(i);
            for (int q = 0; q < mi->n_quiz; q++) {
                q_tot++;
                const EduQuiz *z = &mi->quiz[q];
                if (z->options) { if (z->answer && z->answer[0] && s_quiz_sel[i][q] == (z->answer[0] - 'A')) q_ok++; }
                else { if (edu_check_numeric_ans(s_quiz_num[i][q], z->answer) > 0) q_ok++; }
            }
        }
        char mp[48]; snprintf(mp, sizeof mp, "考题掌握: %d / %d", q_ok, q_tot);
        ImGui::ProgressBar(q_tot > 0 ? ((float)q_ok / (float)q_tot) : 0.0f, ImVec2(-1, S(16.0f)), mp);
    }
    ImGui::Separator();
    int lesson_no = 0;
    for (int st = 0; st < 5; st++) {
        ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.32f, 1.0f), "%s", kEduStages[st].stage_title);
        for (int j = 0; j < kEduStages[st].count; j++) {
            int i = kEduStages[st].mods[j];
            if (i < 0 || i >= nm) continue;
            lesson_no++;
            const EduModule *mi = edu_module(i);
            bool sel = (g_edu_sel_mod == i);
            char lbl[160];
            snprintf(lbl, sizeof(lbl), "%02d. %s %s##m%d", lesson_no, mi->id, mi->title, i);
            if (ImGui::Selectable(lbl, sel, 0, ImVec2(0, ImGui::GetTextLineHeightWithSpacing() + S(3.0f)))) {
                g_edu_sel_mod = i;
                s_sub_quest_alt = 0;
            }
            if (ImGui::IsItemHovered()) {
                ImGui::BeginTooltip();
                ImGui::Text("第 %d 课 · %s [%s] %s", lesson_no, mi->id, mi->level, mi->title);
                ImGui::TextDisabled("含五段式精讲 + %d 道随堂考题 + 实时联动图示", mi->n_quiz);
                ImGui::EndTooltip();
            }
        }
    }
    ImGui::EndChild();

    ImGui::SameLine();

    /* 右栏: 当前模块的 4 个清晰 Tab */
    ImGui::BeginChild("##EduModDetail", ImVec2(0, avail_h), true);
    const EduModule *m = edu_module(g_edu_sel_mod);
    int cur_pos = edu_path_pos_of(g_edu_sel_mod);
    ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "第 %d/14 课 · %s [%s] %s", cur_pos + 1, m->id, m->level, m->title);
    ImGui::SameLine();
    if (cur_pos > 0) {
        if (ImGui::SmallButton("← 上一课##eprev")) { g_edu_sel_mod = kEduPathSeq[cur_pos - 1]; s_sub_quest_alt = 0; }
        ImGui::SameLine();
    }
    if (cur_pos < 13) {
        if (ImGui::SmallButton("下一课 →##enext")) { g_edu_sel_mod = kEduPathSeq[cur_pos + 1]; s_sub_quest_alt = 0; }
    }
    if (g_edu_sel_mod == 10) {
        ImGui::SameLine();
        if (ImGui::SmallButton("前往 ② 射频前端 DFE 实操 ->")) { g_rf_link_tab_req = 0; g_active_workspace = 1; }
    } else if (g_edu_sel_mod == 11) {
        ImGui::SameLine();
        if (ImGui::SmallButton("前往 ④ 数字IC/RTL 定点验证 ->")) { g_ic_rtl_tab_req = 1; g_active_workspace = 3; }
    } else if (g_edu_sel_mod == 12) {
        ImGui::SameLine();
        if (ImGui::SmallButton("前往 ③ 系统级网规实操 ->")) { g_active_workspace = 2; }
    } else if (g_edu_sel_mod == 13) {
        ImGui::SameLine();
        if (ImGui::SmallButton("前往 ② SNR 扫频统计 ->")) { g_rf_link_tab_req = 3; g_active_workspace = 1; }
    }
    ImGui::Separator();

    if (ImGui::BeginTabBar("##EduModTabs")) {
        int pq = edu_mod_primary_quest(g_edu_sel_mod);

        /* Tab 1: 五段式精讲、随堂考题与实时图示 */
        if (ImGui::BeginTabItem("精讲、考题与实时图示")) {
            float tw = ImGui::GetContentRegionAvail().x;
            float th = std::max(S(380.0f), ImGui::GetContentRegionAvail().y - S(4.0f));
            float q_w = clampf(tw * 0.47f, S(340.0f), S(560.0f));

            /* 左列: 五段式结构化精讲 (含 LaTeX) + 卡片化随堂考题 (含逐题解析) */
            ImGui::BeginChild("##EduQuizCol", ImVec2(q_w, th), true);
            const EduDeepGuide &dg = kEduDeepGuides[(g_edu_sel_mod >= 0 && g_edu_sel_mod < 14) ? g_edu_sel_mod : 0];
            ImVec4 c_sec = g_dark_theme ? ImVec4(0.35f, 0.88f, 1.0f, 1.0f) : ImVec4(0.04f, 0.42f, 0.68f, 1.0f);
            ImVec4 c_tip = g_dark_theme ? ImVec4(0.98f, 0.80f, 0.32f, 1.0f) : ImVec4(0.70f, 0.40f, 0.02f, 1.0f);

            ImGui::TextColored(c_sec, "① 链路位置与承上启下");
            ImGui::TextWrapped("%s", dg.pipeline_link);
            ImGui::Spacing();
            ImGui::TextColored(ImVec4(0.45f, 0.94f, 0.72f, 1.0f), "② 通信原理根基");
            ImGui::TextWrapped("%s", dg.comm_theory);
            ImGui::Spacing();
            ImGui::TextColored(c_sec, "③ 物理直觉与核心机理");
            ImGui::TextWrapped("%s", dg.intuition);
            ImGui::Spacing();
            ImGui::TextColored(c_sec, "④ 核心数学公式与符号释义");
            draw_latex_eq_box(m->id, dg.latex_tex, "");
            ImGui::TextDisabled("符号释义:");
            ImGui::SameLine(); ImGui::TextWrapped("%s", dg.symbol_notes);
            ImGui::Spacing();
            ImGui::TextColored(c_sec, "⑤ 工程权衡、坑点与芯片实现");
            ImGui::TextWrapped("%s", dg.engineering);
            ImGui::Spacing();
            draw_colored_wrapped(c_tip, "⑥ 动手互动指引: %s", dg.observe_guide);

            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "本课随堂考题 (%d 题 · 即时判题与逐题解析)", m->n_quiz);

            for (int q = 0; q < m->n_quiz; q++) {
                const EduQuiz *z = &m->quiz[q];
                ImGui::PushID(g_edu_sel_mod * 16 + q);
                ImGui::PushStyleColor(ImGuiCol_ChildBg, g_dark_theme ? ImVec4(0.07f, 0.10f, 0.16f, 0.95f) : ImVec4(0.95f, 0.97f, 1.0f, 0.98f));
                ImGui::BeginChild("##qcard", ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
                draw_colored_wrapped(c_tip, "题 %s: %s", z->id, z->question);
                ImGui::Spacing();
                if (z->options) {
                    char opts[512]; snprintf(opts, sizeof(opts), "%s", z->options);
                    int oi = 0;
                    for (char *t = strtok(opts, "|"); t && oi < 8; t = strtok(NULL, "|"), oi++) {
                        bool sel = (s_quiz_sel[g_edu_sel_mod][q] == oi);
                        char rid[24]; snprintf(rid, sizeof(rid), "##rb%d", oi);
                        if (ImGui::RadioButton(rid, sel)) s_quiz_sel[g_edu_sel_mod][q] = oi;
                        ImGui::SameLine();
                        ImGui::TextWrapped("%s", t);
                    }
                    if (s_quiz_sel[g_edu_sel_mod][q] >= 0 && z->answer && z->answer[0]) {
                        int want = z->answer[0] - 'A';
                        bool ok = (s_quiz_sel[g_edu_sel_mod][q] == want);
                        draw_colored_wrapped(ok ? ImVec4(0.30f, 0.95f, 0.62f, 1.0f) : ImVec4(0.98f, 0.45f, 0.45f, 1.0f),
                            ok ? "√ 回答正确！" : "× 答案有误（正确选项: %s）", z->answer);
                        ImGui::TextWrapped("%s", edu_quiz_explain(z->id));
                    }
                } else {
                    ImGui::SetNextItemWidth(S(150.0f));
                    ImGui::InputText("输入数值##qn", s_quiz_num[g_edu_sel_mod][q], sizeof(s_quiz_num[0][0]));
                    int chk = edu_check_numeric_ans(s_quiz_num[g_edu_sel_mod][q], z->answer);
                    if (chk != 0) {
                        ImGui::SameLine();
                        ImGui::TextColored(chk > 0 ? ImVec4(0.30f, 0.95f, 0.62f, 1.0f) : ImVec4(0.98f, 0.45f, 0.45f, 1.0f),
                            chk > 0 ? "√ 正确" : "× 偏差 (参考: %s)", z->answer);
                        ImGui::TextWrapped("%s", edu_quiz_explain(z->id));
                    }
                }
                ImGui::EndChild();
                ImGui::PopStyleColor();
                ImGui::Spacing();
                ImGui::PopID();
            }
            ImGui::EndChild();

            ImGui::SameLine();

            /* 右列: 与考题实时联动的图像与参数微调 */
            ImGui::BeginChild("##EduLiveVisCol", ImVec2(0, th), true);
            draw_edu_module_live_visual(g_edu_sel_mod);
            ImGui::EndChild();
            ImGui::EndTabItem();
        }

        /* Tab 2: 排障实战 (左题目与判定 | 右实时故障 vs 参考对比图) */
        if (ImGui::BeginTabItem("排障实战 (带实时故障对比图)")) {
            float tw = ImGui::GetContentRegionAvail().x;
            float th = std::max(S(380.0f), ImGui::GetContentRegionAvail().y - S(4.0f));
            float p_w = clampf(tw * 0.34f, S(275.0f), S(385.0f));

            const EduProblem *p = edu_problem(s_prob);
            /* 切换题目时自动跑一次快速 1-slot 故障 vs 参考快照，确保立刻看到实时诊断图 */
            if (s_diag_prob != s_prob) {
                NrCfg cf, cr; PathList plf, plr;
                if (edu_problem_setup(p, 1, &cf, &plf) == 0 && edu_problem_setup(p, 0, &cr, &plr) == 0) {
                    nr_run(&cf, &plf, &s_diag_fault);
                    nr_run(&cr, &plr, &s_diag_ref);
                    s_have_diag = true;
                } else {
                    s_have_diag = false;
                }
                s_diag_prob = s_prob;
            }

            /* 左列: 排障题与根因提交 */
            ImGui::BeginChild("##EduFaultLeft", ImVec2(p_w, th), true);
            ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.35f, 1.0f), "排障实战题库 (%d 道)", np);
            char lbl[160];
            snprintf(lbl, sizeof(lbl), "%s [%s] %s", p->id, p->level, p->title);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::BeginCombo("##eduprob", lbl)) {
                for (int i = 0; i < np; i++) {
                    const EduProblem *pi = edu_problem(i);
                    snprintf(lbl, sizeof(lbl), "%s [%s] %s", pi->id, pi->level, pi->title);
                    if (ImGui::Selectable(lbl, i == s_prob)) s_prob = i;
                }
                ImGui::EndCombo();
            }
            p = edu_problem(s_prob);
            ImGui::Separator();
            draw_colored_wrapped(ImVec4(0.95f, 0.88f, 0.65f, 1.0f), "故障现象: %s", p->symptom);
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled)); ImGui::TextWrapped("测试配置: %s", p->setup); ImGui::PopStyleColor();
            ImGui::Spacing();
            ImGui::SliderInt("统计 TB 数##eduntb", &s_ntb, 4, 60);
            if (ImGui::Button("多帧统计测量 (故障 vs 参考)##edumeas", ImVec2(-1, 0))) {
                s_have_sym = edu_problem_measure(p, 1, s_ntb, &s_sym[0]) == 0 && edu_problem_measure(p, 0, s_ntb, &s_sym[1]) == 0;
                s_sym_prob = s_prob;
            }
            if (s_have_sym && s_sym_prob == s_prob && ImGui::BeginTable("##edusym", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_RowBg)) {
                ImGui::TableSetupColumn("指标"); ImGui::TableSetupColumn("带故障"); ImGui::TableSetupColumn("正常参考");
                ImGui::TableHeadersRow();
                const char *names[] = { "BLER", "首传 BLER", "EVM (%)", "后均衡 SINR", "CE MSE (dB)", "噪声估计", "|LLR| 均值" };
                for (int r = 0; r < 7; r++) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(names[r]);
                    for (int k = 0; k < 2; k++) {
                        const EduSymptom &s = s_sym[k];
                        const double v[] = { s.bler, s.bler_first_tx, s.evm_pct, s.post_sinr_db, s.ce_mse_db, s.ne_est_var, s.llr_mean_abs };
                        ImGui::TableSetColumnIndex(k + 1); ImGui::Text("%.4g", v[r]);
                    }
                }
                ImGui::EndTable();
            }
            ImGui::Separator();
            if (ImGui::TreeNode("查看排查提示##eduhint")) { ImGui::TextWrapped("%s", p->hint); ImGui::TreePop(); }
            const char *causes[NR_FAULT_COUNT];
            causes[0] = "(请选择根因...)";
            for (int f = 1; f < NR_FAULT_COUNT; f++) causes[f] = nr_fault_name(f);
            s_cause = s_fault_ans[s_prob];
            ImGui::SetNextItemWidth(-1);
            if (ImGui::Combo("##educause", &s_cause, causes, NR_FAULT_COUNT)) s_fault_ans[s_prob] = s_cause;
            if (s_cause > 0) {
                if (s_cause == p->fault) draw_colored_wrapped(ImVec4(0.32f, 0.96f, 0.62f, 1.0f), "√ 诊断正确！%s", p->fix);
                else draw_colored_wrapped(ImVec4(0.98f, 0.45f, 0.45f, 1.0f), "× 根因不匹配，请结合右侧星座图、信道估计与相位斜坡对比继续排查。");
            }
            ImGui::EndChild();

            ImGui::SameLine();

            /* 右列: 实时故障 vs 参考诊断对比图 (星座图 + 信道/相位 + 关键指标柱状对比) */
            ImGui::BeginChild("##EduFaultPlots", ImVec2(0, th), true);
            ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "实时排障诊断对比图 (红 = 带故障 | 绿 = 正常参考)");
            if (s_have_diag) {
                int fp_cols = (ImGui::GetContentRegionAvail().x >= S(640.0f)) ? 2 : 1;
                if (ImGui::BeginTable("##FaultPlot2", fp_cols, ImGuiTableFlags_SizingStretchSame)) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    if (ImPlot::BeginPlot("1. 均衡后星座图对比##fconst", ImVec2(-1, S(210.0f)), ImPlotFlags_Equal)) {
                        ImPlot::SetupAxes("I", "Q");
                        ImPlot::SetupAxisLimits(ImAxis_X1, -1.8, 1.8, ImGuiCond_Always);
                        ImPlot::SetupAxisLimits(ImAxis_Y1, -1.8, 1.8, ImGuiCond_Always);
                        ImPlotSpec sp_r; sp_r.LineColor = ImVec4(0.18f, 0.90f, 0.56f, 0.95f); sp_r.FillColor = ImVec4(0.18f, 0.90f, 0.56f, 0.80f); sp_r.Marker = ImPlotMarker_Circle; sp_r.MarkerSize = 3.2f;
                        ImPlotSpec sp_f; sp_f.LineColor = ImVec4(0.98f, 0.32f, 0.34f, 1.00f); sp_f.FillColor = ImVec4(0.98f, 0.32f, 0.34f, 0.85f); sp_f.Marker = ImPlotMarker_Cross;  sp_f.MarkerSize = 3.8f;
                        ImPlot::PlotScatter("正常参考 (绿)", s_diag_ref.const_i, s_diag_ref.const_q, 256, sp_r);
                        ImPlot::PlotScatter("带故障 (红)", s_diag_fault.const_i, s_diag_fault.const_q, 256, sp_f);
                        ImPlot::EndPlot();
                    }
                    draw_chart_note(
                        "对比故障链路（红叉）与正常参考（绿点）的均衡输出星座分布。",
                        "若红点呈圆环旋转多为 CFO/相噪未补偿；若呈方形边界压扁多为 ADC 削波；若整体发散混叠多为定时/CE/IRC 失效。");

                    if (fp_cols == 2) ImGui::TableSetColumnIndex(1); else { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); }
                    int nsc = std::min(128, std::max(0, s_diag_ref.n_sc_vis));
                    if (ImPlot::BeginPlot("2. 信道估计 |H_est(k)| 对比##fce", ImVec2(-1, S(210.0f)))) {
                        ImPlot::SetupAxes("子载波索引 k", "|H(k)|");
                        if (nsc > 0) {
                            ImPlot::PlotLine("真值 |H_true|", s_diag_ref.h_true_mag, nsc);
                            ImPlot::PlotLine("参考 |H_est|", s_diag_ref.h_est_mag, nsc);
                            ImPlot::PlotLine("故障 |H_est|", s_diag_fault.h_est_mag, nsc);
                        }
                        ImPlot::EndPlot();
                    }
                    draw_chart_note(
                        "对比带故障与正常参考的信道估计幅度响应，快速定位导频解扰、定时偏移或插值算法故障。",
                        "定时同步关闭或导频错误会导致频域相位快速卷绕，进而使 CE 插值严重失真、幅度大幅偏离真值。");
                    ImGui::EndTable();
                }

                ImGui::Separator();
                if (ImGui::BeginTable("##FaultPlotBot", fp_cols, ImGuiTableFlags_SizingStretchSame)) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImPlotSpec ln_f; ln_f.LineColor = ImVec4(0.98f, 0.34f, 0.36f, 1.0f); ln_f.LineWeight = 2.0f;
                    ImPlotSpec ln_r; ln_r.LineColor = ImVec4(0.18f, 0.90f, 0.56f, 1.0f); ln_r.LineWeight = 2.0f;
                    if (p->fault == NR_FAULT_TIMING_OFF) {
                        int np_s = std::min(64, std::max(2, s_diag_fault.sto_phase_n));
                        if (ImPlot::BeginPlot("3. 均衡前导频解卷绕相位 (首径定时诊断)##fsto", ImVec2(-1, S(175.0f)))) {
                            ImPlot::SetupAxes("导频索引", "解卷绕相位 (rad)");
                            ImPlot::PlotLine("故障相位 (未去首径时延)", s_diag_fault.sto_phase_raw, np_s, 1.0, 0.0, ln_f);
                            ImPlot::PlotLine("正常参考 (已去首径定时)", s_diag_ref.sto_phase_raw, np_s, 1.0, 0.0, ln_r);
                            ImPlot::EndPlot();
                        }
                        draw_chart_note(
                            "红线（未去首径定时）沿导频呈现陡峭线性相位斜坡（可达数十 rad），绿线（已同步）保持接近 0 rad。",
                            "未消除的传播时延 τ0 在频域表现为 exp(-j2πkΔfτ0)，导致相邻导频相位高速卷绕、CE 插值严重失真。");
                    } else if (p->fault == NR_FAULT_CFO_COMP_OFF) {
                        float sx14[14]; for (int i = 0; i < 14; i++) sx14[i] = (float)i;
                        if (ImPlot::BeginPlot("3. 14 符号时域相位漂移 (CFO 诊断)##fcfo", ImVec2(-1, S(175.0f)))) {
                            ImPlot::SetupAxes("OFDM 符号 l", "残余相位 (rad)");
                            ImPlot::PlotLine("带故障 (CFO 未补偿)", sx14, s_diag_fault.cfo_sym_phase_comp, 14, ln_f);
                            ImPlot::PlotLine("正常参考 (CFO 已补偿)", sx14, s_diag_ref.cfo_sym_phase_comp, 14, ln_r);
                            ImPlot::EndPlot();
                        }
                        draw_chart_note(
                            "对比 14 个 OFDM 符号的时域相位漂移轨迹；红线呈线性陡升说明载波频偏 CFO 未被补偿。",
                            "残余载波频偏 Δf 会使每个 OFDM 符号累积 2πΔfT_sym 相偏，导致星座呈弧形/圆环拖尾并破坏正交性。");
                    } else if (p->fault == NR_FAULT_STO_COMP_OFF) {
                        int np_s = std::min(64, std::max(2, s_diag_fault.sto_phase_n));
                        if (ImPlot::BeginPlot("3. 去旋转后导频相位斜坡 (STO 补偿诊断)##fsto", ImVec2(-1, S(175.0f)))) {
                            ImPlot::SetupAxes("导频索引", "相位 (rad)");
                            ImPlot::PlotLine("故障相位 (STO 未补偿)", s_diag_fault.sto_phase_comp, np_s, 1.0, 0.0, ln_f);
                            ImPlot::PlotLine("参考相位 (STO 已补偿)", s_diag_ref.sto_phase_comp, np_s, 1.0, 0.0, ln_r);
                            ImPlot::EndPlot();
                        }
                        draw_chart_note(
                            "红线保持陡峭斜坡说明 STO 补偿失效，绿线被成功拉平至 0 rad 附近。",
                            "时域采样偏移 Δn 对应频域线性相位斜率 -2π·k·Δn/N，未补偿时各子载波星座按频率系统性旋转。");
                    } else if (p->fault == NR_FAULT_RV_ORDER || p->fault == NR_FAULT_HARQ_NO_COMBINE) {
                        float hx1[4] = { 0.82f, 1.82f, 2.82f, 3.82f }, hx2[4] = { 1.18f, 2.18f, 3.18f, 4.18f };
                        ImPlotSpec br_r; br_r.FillColor = ImVec4(0.18f, 0.90f, 0.56f, 0.85f); br_r.LineColor = ImVec4(0.18f, 0.90f, 0.56f, 1.0f);
                        ImPlotSpec br_f; br_f.FillColor = ImVec4(0.98f, 0.34f, 0.36f, 0.85f); br_f.LineColor = ImVec4(0.98f, 0.34f, 0.36f, 1.0f);
                        if (ImPlot::BeginPlot("3. HARQ 1~4 次重传合并 |LLR| 对比##fharq", ImVec2(-1, S(175.0f)))) {
                            ImPlot::SetupAxes("传输次数", "合并平均 |LLR|");
                            ImPlot::PlotBars("正常参考", hx1, s_diag_ref.harq_tx_llr_abs, 4, 0.34, br_r);
                            ImPlot::PlotBars("带故障", hx2, s_diag_fault.harq_tx_llr_abs, 4, 0.34, br_f);
                            ImPlot::EndPlot();
                        }
                        draw_chart_note(
                            "对比 1~4 次 HARQ 重传后的平均 |LLR|；正常参考随重传递增并救活 TB，故障链路无法有效累积合并增益。",
                            "RV 顺序错误或未执行软缓存累加会导致每次重传等同于独立首传，低 SNR 下始终无法跨过译码门限。");
                    } else {
                        float ly_f[24], ly_r[24];
                        for (int i = 0; i < 24; i++) { ly_f[i] = (float)s_diag_fault.llr_hist_y[i]; ly_r[i] = (float)s_diag_ref.llr_hist_y[i]; }
                        if (ImPlot::BeginPlot("3. 译码输入 LLR 软信息分布对比##fllr", ImVec2(-1, S(175.0f)))) {
                            ImPlot::SetupAxes("LLR 值", "比特计数");
                            ImPlot::PlotLine("正常参考 LLR", s_diag_ref.llr_hist_x, ly_r, 24, ln_r);
                            ImPlot::PlotLine("带故障 LLR", s_diag_fault.llr_hist_x, ly_f, 24, ln_f);
                            ImPlot::EndPlot();
                        }
                        draw_chart_note(
                            "对比送入译码器的软信息 LLR 分布；红线向零点塌缩、两端截断尖峰或符号反转可迅速定位故障。",
                            "IRC 失效/相噪/削波会压缩双峰间距，LLR 缩放过大会在两端严重饱和截断，解扰或符号反接会导致星座干净但 CRC 全错。");
                    }

                    if (fp_cols == 2) ImGui::TableSetColumnIndex(1); else { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); }
                    static const char *mlbl[3] = { "SINR (dB)", "EVM (%)", "CE MSE (dB)" };
                    double m_ref[3] = { s_diag_ref.post_sinr_db, s_diag_ref.evm_pct, s_diag_ref.ce_mse_db };
                    double m_flt[3] = { s_diag_fault.post_sinr_db, s_diag_fault.evm_pct, s_diag_fault.ce_mse_db };
                    double mx1[3] = { -0.18, 0.82, 1.82 }, mx2[3] = { 0.18, 1.18, 2.18 };
                    if (ImPlot::BeginPlot("4. 单时隙核心 KPI 对比##fkpi", ImVec2(-1, S(175.0f)))) {
                        ImPlot::SetupAxes("诊断指标", "数值");
                        ImPlot::SetupAxisTicks(ImAxis_X1, 0, 2, 3, mlbl);
                        ImPlot::PlotBars("正常参考", mx1, m_ref, 3, 0.34);
                        ImPlot::PlotBars("带故障", mx2, m_flt, 3, 0.34);
                        ImPlot::EndPlot();
                    }
                    draw_chart_note(
                        "直观对比故障态与正常态的 SINR、EVM 与 CE MSE 落差，辅助区分前端、同步、CE 与译码类故障。",
                        "若 CE MSE 正常但 SINR/EVM 恶化，问题多在均衡/IRC/RF；若 CE MSE 与 EVM 均正常仅 BLER 飙升，问题多在解扰/LLR/LDPC。");
                    ImGui::EndTable();
                }
            } else {
                ImGui::TextDisabled("正在生成实时排障对比图...");
            }
            ImGui::EndChild();
            ImGui::EndTabItem();
        }

        /* Tab 3: 交互推导沙盒与步进动画 */
        if (ImGui::BeginTabItem("交互推导沙盒与步进动画")) {
            ImGui::BeginChild("##EduTab3Body", ImVec2(-1, -1), false);
            if (ImGui::CollapsingHeader("完整讲义 (代码锚点 / 可视化说明 / CLI 动手实验)", (pq < 0) ? ImGuiTreeNodeFlags_DefaultOpen : 0)) {
                ImGui::TextWrapped("代码锚点: %s", m->code);
                ImGui::TextWrapped("可视化: %s", m->visual);
                ImGui::TextWrapped("CLI 实验: %s", m->lab_cmd);
                ImGui::SameLine(); if (ImGui::SmallButton("复制命令##edulab")) ImGui::SetClipboardText(m->lab_cmd);
                ImGui::TextWrapped("预期现象: %s", m->lab_expect);
            }
            draw_anim_module_section(m->id);
            if (pq >= 0) {
                ImGui::Separator();
                int active_q = pq;
                if (g_edu_sel_mod == 7) {
                    ImGui::RadioButton("实验 A: 2D Wiener 信道估计 (Q5)##m8a", &s_sub_quest_alt, 0); ImGui::SameLine();
                    ImGui::RadioButton("实验 B: RAWCE 与 CDM2/4 解扩 (Q4)##m8b", &s_sub_quest_alt, 1);
                    active_q = s_sub_quest_alt ? 3 : 4;
                } else if (g_edu_sel_mod == 8) {
                    ImGui::RadioButton("实验 A: MIMO 检测全过程 (Q7)##m9a", &s_sub_quest_alt, 0); ImGui::SameLine();
                    ImGui::RadioButton("实验 B: Fused NE 与 Cholesky 白化 (Q6)##m9b", &s_sub_quest_alt, 1);
                    active_q = s_sub_quest_alt ? 5 : 6;
                }
                draw_quest_body_embedded(active_q);
            }
            ImGui::EndChild();
            ImGui::EndTabItem();
        }

        /* Tab 4: 自动评分与作业导出 */
        if (ImGui::BeginTabItem("自动评分与作业导出")) {
            ImGui::BeginChild("##EduTab4Body", ImVec2(-1, -1), false);
            draw_colored_wrapped(ImVec4(0.45f, 0.95f, 0.65f, 1.0f),
                "汇总所有模块随堂考题、排障实战题与学员算法插槽，一键自动评分并导出 edu_grade.json 成绩报告。");
            ImGui::Separator();
            if (ImGui::Button("一键评分 -> edu_grade.json##edugrade")) {
                std::string a = "{\"student\":\"gui\",\"faults\":{";
                bool first = true;
                for (int i = 0; i < np; i++) if (s_fault_ans[i] > 0) {
                    a += first ? "" : ","; first = false;
                    a += "\""; a += edu_problem(i)->id; a += "\":\""; a += nr_fault_name(s_fault_ans[i]); a += "\"";
                }
                a += "},\"quiz\":{"; first = true;
                for (int i = 0; i < nm; i++) {
                    const EduModule *mi = edu_module(i);
                    for (int q = 0; q < mi->n_quiz; q++) {
                        std::string v;
                        if (mi->quiz[q].options) { if (s_quiz_sel[i][q] >= 0) v = std::string(1, (char)('A' + s_quiz_sel[i][q])); }
                        else v = s_quiz_num[i][q];
                        if (v.empty() || v.find('"') != std::string::npos || v.find('\\') != std::string::npos) continue;
                        a += first ? "" : ","; first = false;
                        a += "\""; a += mi->quiz[q].id; a += "\":\""; a += v; a += "\"";
                    }
                }
                a += "}}";
                std::vector<char> out(1 << 18);
                int n = edu_grade_all(a.c_str(), 10, out.data(), out.size(), &s_score, &s_max);
                if (n < 0) snprintf(s_grade_msg, sizeof(s_grade_msg), "评分失败 (答案 JSON 无效)");
                else {
                    FILE *f = fopen("edu_grade.json", "wb");
                    if (f) { fwrite(out.data(), 1, strlen(out.data()), f); fclose(f); }
                    snprintf(s_grade_msg, sizeof(s_grade_msg), "得分 %.1f / %.0f%s", s_score, s_max, f ? " (已写 edu_grade.json)" : " (写文件失败)");
                }
            }
            if (s_grade_msg[0]) draw_colored_wrapped(ImVec4(0.32f, 0.95f, 0.65f, 1.0f), "%s", s_grade_msg);
            ImGui::TextDisabled("学员插槽: 用 em3d_cli edu grade --slot-lib 或 Python 绑定注册 student_<slot> 后评分");
            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::EndChild();
}

#endif /* EM3D_WS_EDU_HPP */
