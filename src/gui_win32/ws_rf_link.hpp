/* ws_rf_link.hpp — ② 射频与链路工作区 (可折叠快捷参数抽屉 + 4 个正交 Tab + RF/DPD 主链路闭环) */
#ifndef EM3D_WS_RF_LINK_HPP
#define EM3D_WS_RF_LINK_HPP

/* ② 工作区左侧可折叠「链路快捷参数抽屉」: 无需切回 ① 即可直接对比调制/MIMO/算法/干扰 */
static void draw_link_params_drawer(float avail_h) {
    ImGui::BeginChild("##LinkQuickDrawer", ImVec2(S(248.0f), avail_h), true);
    ImGui::TextColored(ImVec4(0.32f, 0.90f, 1.0f, 1.0f), "链路快捷参数 (实时联动)");
    ImGui::Separator();
    bool nr_chg = false;
    nr_chg |= ImGui::SliderInt("MCS##ql", &g_nrcfg.mcs, 0, 27);
    nr_chg |= ImGui::SliderInt("PRB##ql", &g_nrcfg.n_prb, 4, 24);
    bool auto_snr = g_nrcfg.snr_from_rt3 != 0;
    if (ImGui::Checkbox("3D功率联动SNR##ql", &auto_snr)) { g_nrcfg.snr_from_rt3 = auto_snr ? 1 : 0; nr_chg = true; }
    if (!auto_snr) {
        float snr = (float)g_nrcfg.snr_db;
        if (ImGui::SliderFloat("手动SNR##ql", &snr, -4.0f, 28.0f, "%.1f dB")) { g_nrcfg.snr_db = snr; nr_chg = true; }
    }
    float inr = (g_nrcfg.interf_inr_db > -50.0) ? (float)g_nrcfg.interf_inr_db : 0.0f;
    if (ImGui::SliderFloat("色噪INR##ql", &inr, 0.0f, 16.0f, "%.1f dB")) {
        g_nrcfg.interf_inr_db = (inr > 0.5f) ? (double)inr : -100.0;
        nr_chg = true;
    }
    ImGui::Separator();
    static const char *mimo_opts[] = { "1×1 SISO", "2×2 MIMO", "4×2 MIMO", "4×4 MIMO" };
    int mimo_idx = (g_nrcfg.n_rx == 1) ? 0 : (g_nrcfg.n_rx == 2 ? 1 : (g_nrcfg.n_layers == 2 ? 2 : 3));
    if (ImGui::Combo("MIMO##ql", &mimo_idx, mimo_opts, 4)) {
        if (mimo_idx == 0)      { g_nrcfg.n_rx = 1; g_nrcfg.n_layers = 1; }
        else if (mimo_idx == 1) { g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 2; }
        else if (mimo_idx == 2) { g_nrcfg.n_rx = 4; g_nrcfg.n_layers = 2; }
        else                    { g_nrcfg.n_rx = 4; g_nrcfg.n_layers = 4; }
        nr_chg = true;
    }
    static const char *ce_opts[] = { "LS 线性插值", "DFT-RAWCE", "2D-LMMSE" };
    nr_chg |= ImGui::Combo("CE算法##ql", &g_nrcfg.ce_mode, ce_opts, 3);
    static const char *eq_opts[] = { "IRC-MMSE", "RML 近似最大似然" };
    nr_chg |= ImGui::Combo("均衡器##ql", &g_nrcfg.eq_mode, eq_opts, 2);
    bool mrc = g_nrcfg.mrc_en != 0;
    if (ImGui::Checkbox("关闭IRC (退化MRC)##ql", &mrc)) { g_nrcfg.mrc_en = mrc ? 1 : 0; nr_chg = true; }
    bool pmi = g_nrcfg.pmi_precoding_en != 0, ari = g_nrcfg.auto_ri_en != 0;
    if (ImGui::Checkbox("闭环PMI预编码##ql", &pmi)) { g_nrcfg.pmi_precoding_en = pmi ? 1 : 0; nr_chg = true; }
    if (ImGui::Checkbox("自动RI降秩##ql", &ari)) { g_nrcfg.auto_ri_en = ari ? 1 : 0; nr_chg = true; }
    ImGui::Separator();
    float spd = (float)g_nrcfg.ue_speed_kmh;
    if (ImGui::SliderFloat("UE车速##ql", &spd, 0.0f, 350.0f, "%.0f km/h")) { g_nrcfg.ue_speed_kmh = spd; nr_chg = true; }
    float cfo = (float)g_nrcfg.cfo_hz;
    if (ImGui::SliderFloat("载波频偏CFO##ql", &cfo, -500.0f, 500.0f, "%.0f Hz")) { g_nrcfg.cfo_hz = cfo; nr_chg = true; }
    nr_chg |= ImGui::SliderInt("ADC位宽##ql", &g_nrcfg.adc_bits, 4, 16);
    nr_chg |= ImGui::SliderInt("LLR位宽##ql", &g_nrcfg.ldpc_q_bits, 4, 12);
    if (nr_chg) {
        capture_ghost_h();
        start_nr();
    }
    ImGui::Separator();
    if (g_nr_ok) {
        ImGui::TextDisabled("当前链路实时状态:");
        ImGui::Text("有效SINR: %.1f dB | EVM: %.2f%%", g_nr.post_sinr_db, g_nr.evm_pct);
        ImGui::Text("吞吐: %.2f Mbps | CRC: %s", g_nr.throughput_mbps, (g_nr.bler < 0.01f) ? "PASS" : "FAIL");
    }
    ImGui::EndChild();
}

static void draw_rf_frontend_lab(void) {
    static NrRfChainCfg s_c = [] { NrRfChainCfg c; nr_rf_chain_default(&c); c.dpd_iter = 2; return c; }();
    static NrRfChainResult s_r0, s_r1;
    static bool s_ok = false, s_dirty = true;
    static bool s_link_main = true; /* 默认开启: 射频前端参数与主链路 nr_run_one() 实时闭环 */
    static bool s_dpd_main  = true;
    static std::vector<float> s_f, s_p0, s_p1, s_bo, s_evm0, s_evm1, s_aclr0, s_aclr1;

    float avail_w = ImGui::GetContentRegionAvail().x;
    float avail_h = std::max(S(500.0f), ImGui::GetContentRegionAvail().y - S(8.0f));
    float left_w  = clampf(avail_w * 0.29f, S(280.0f), S(355.0f));

    /* 左栏: 射频前端、PA/DPD 与频谱干扰参数控制区 */
    ImGui::BeginChild("##RfParamCol", ImVec2(left_w, avail_h), true);
    ImGui::TextColored(ImVec4(0.98f, 0.82f, 0.32f, 1.0f), "射频前端 DFE 参数 (PA + DPD + 频谱干扰)");
    bool main_chg = false;
    if (ImGui::Checkbox("同步注入主链路 (实时闭环)##rflink", &s_link_main)) main_chg = true;
    help_tip("勾选后，此处的 PA 回退、DPD、相噪、IQ 失配、底噪和带外干扰将直接注入主 PHY 链路，实时改变星座图/EVM/BLER");
    ImGui::Separator();

    bool chg = false;
    float bo = (float)s_c.backoff_db;
    if (ImGui::SliderFloat("PA 回退 IBO##rf", &bo, 4.0f, 20.0f, "%.1f dB")) { s_c.backoff_db = bo; chg = true; }
    help_tip("Ding 2004 记忆多项式 PA (1/3/5 阶 x 3 抽头); OFDM PAPR 约 9~10 dB, 回退低于 PAPR 时将进入压缩区");
    if (ImGui::Checkbox("主链路开启 DPD 预失真##rfdpd", &s_dpd_main)) main_chg = true;
    ImGui::SameLine();
    bool cfr = g_nrcfg.cfr_en != 0;
    if (ImGui::Checkbox("CFR 削峰##rfcfr", &cfr)) { g_nrcfg.cfr_en = cfr ? 1 : 0; main_chg = true; }

    static const char *pn_it[4] = { "无相噪", "3.5 GHz LO (-105)", "28 GHz LO (-85)", "自由振荡 (-75)" };
    int pn = s_c.pn_template + 1;
    if (ImGui::Combo("本振相噪模板##rf", &pn, pn_it, 4)) { s_c.pn_template = pn - 1; chg = true; }
    float g = (float)s_c.iq.gain_db, ph = (float)s_c.iq.phase_deg, sfo = (float)s_c.sfo_ppm, dc = (float)s_c.iq.dc_re;
    if (ImGui::SliderFloat("IQ 幅度失配##rf", &g, 0.0f, 2.0f, "%.2f dB")) { s_c.iq.gain_db = g; chg = true; }
    if (ImGui::SliderFloat("IQ 相位失配##rf", &ph, 0.0f, 10.0f, "%.1f°")) { s_c.iq.phase_deg = ph; chg = true; }
    float hq1 = (float)s_c.iq.h_q[1];
    if (ImGui::SliderFloat("Q 路 FIR 第2抽头##rf", &hq1, -0.1f, 0.1f, "%.3f")) {
        s_c.iq.h_q[1] = hq1; s_c.iq.n_taps = hq1 != 0.0f ? 2 : 1; chg = true;
    }
    if (ImGui::SliderFloat("DC 偏置 (I)##rf", &dc, 0.0f, 0.05f, "%.3f")) { s_c.iq.dc_re = dc; chg = true; }
    if (ImGui::SliderFloat("采样频偏 SFO##rf", &sfo, -100.0f, 100.0f, "%.1f ppm")) { s_c.sfo_ppm = sfo; chg = true; }
    bool comp = s_c.sfo_comp != 0;
    if (ImGui::Checkbox("开启 SFO + CPE 补偿##rf", &comp)) { s_c.sfo_comp = s_c.cpe_comp = comp ? 1 : 0; chg = true; }

    ImGui::Separator();
    ImGui::TextColored(ImVec4(0.45f, 0.88f, 1.0f, 1.0f), "接收端底噪与带外邻道干扰 (主链路频谱)");
    bool nf_en = (g_nrcfg.noise_floor_dbm < -10.0);
    if (ImGui::Checkbox("手动配置噪声底噪##rfnf", &nf_en)) {
        g_nrcfg.noise_floor_dbm = nf_en ? -95.0 : 0.0;
        main_chg = true;
    }
    if (nf_en) {
        float nf = (float)g_nrcfg.noise_floor_dbm;
        if (ImGui::SliderFloat("噪声功率##rfnfv", &nf, -115.0f, -65.0f, "%.1f dBm")) { g_nrcfg.noise_floor_dbm = nf; main_chg = true; }
    }
    bool oob_en = (g_nrcfg.oob_interf_dbm > -129.0 && g_nrcfg.oob_interf_dbm < 0.0);
    if (ImGui::Checkbox("注入带外邻道干扰##rfoob", &oob_en)) {
        g_nrcfg.oob_interf_dbm = oob_en ? -58.0 : 0.0;
        if (oob_en && fabs(g_nrcfg.oob_interf_offset_mhz) < 0.1) g_nrcfg.oob_interf_offset_mhz = 3.2;
        main_chg = true;
    }
    if (oob_en) {
        float op = (float)g_nrcfg.oob_interf_dbm, of = (float)g_nrcfg.oob_interf_offset_mhz;
        if (ImGui::SliderFloat("带外干扰功率##rfop", &op, -90.0f, -30.0f, "%.1f dBm")) { g_nrcfg.oob_interf_dbm = op; main_chg = true; }
        if (ImGui::SliderFloat("带外中心频偏##rfof", &of, -8.0f, 8.0f, "%+.2f MHz")) { g_nrcfg.oob_interf_offset_mhz = of; main_chg = true; }
    }
    bool sweep = ImGui::Button("运行 PA 回退扫描 (6~16 dB)##rf", ImVec2(-1, 0));

    /* 闭环同步到主链路 g_nrcfg */
    if ((chg || main_chg) && s_link_main && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        g_nrcfg.pa_ibo_db        = (s_c.backoff_db < 19.5) ? s_c.backoff_db : 0.0;
        g_nrcfg.dpd_en           = s_dpd_main ? 1 : 0;
        g_nrcfg.iq_gain_imb_db   = s_c.iq.gain_db;
        g_nrcfg.iq_phase_imb_deg = s_c.iq.phase_deg;
        g_nrcfg.ptrs_en          = s_c.cpe_comp ? 1 : 0;
        static const double pn_map[4] = { 0.0, -105.0, -85.0, -75.0 };
        g_nrcfg.phase_noise_dbc  = pn_map[std::max(0, std::min(3, s_c.pn_template + 1))];
        start_nr();
    } else if (main_chg && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        start_nr();
    }

    s_dirty |= chg;
    if (s_dirty && !ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
        s_dirty = false;
        static double p0[512], p1[512];
        NrRfChainCfg c = s_c;
        c.dpd_en = 0; bool a = nr_rf_chain_run(&c, &s_r0, p0, 512) == 0;
        c.dpd_en = 1; bool b = nr_rf_chain_run(&c, &s_r1, p1, 512) == 0;
        s_ok = a && b;
        s_f.resize(512); s_p0.resize(512); s_p1.resize(512);
        for (int k = 0; k < 512; k++) { s_f[k] = (k - 256) / 512.0f; s_p0[k] = (float)p0[k]; s_p1[k] = (float)p1[k]; }
    }
    if (sweep) {
        s_bo.clear(); s_evm0.clear(); s_evm1.clear(); s_aclr0.clear(); s_aclr1.clear();
        for (double b = 6.0; b <= 16.0 + 1e-9; b += 1.0) {
            NrRfChainCfg c = s_c; c.backoff_db = b; NrRfChainResult r0, r1;
            c.dpd_en = 0; nr_rf_chain_run(&c, &r0, NULL, 0);
            c.dpd_en = 1; nr_rf_chain_run(&c, &r1, NULL, 0);
            s_bo.push_back((float)b); s_evm0.push_back((float)r0.evm_pct); s_evm1.push_back((float)r1.evm_pct);
            s_aclr0.push_back((float)fmin(r0.aclr_lo_db, r0.aclr_hi_db)); s_aclr1.push_back((float)fmin(r1.aclr_lo_db, r1.aclr_hi_db));
        }
    }
    if (s_ok) {
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "实测核心指标 (无DPD vs 开DPD)");
        ImGui::Text("EVM:   %.2f%%  ->  %.2f%%", s_r0.evm_pct, s_r1.evm_pct);
        if (s_c.sfo_comp || s_c.cpe_comp)
            ImGui::TextColored(ImVec4(0.45f, 0.95f, 0.65f, 1.0f), "补偿后 EVM: %.2f%% (SFO=%.1f ppm)", s_r1.evm_comp_pct, s_r1.sfo_est_ppm);
        ImGui::Text("ACLR:  %.1f dB -> %.1f dB", fmin(s_r0.aclr_lo_db, s_r0.aclr_hi_db), fmin(s_r1.aclr_lo_db, s_r1.aclr_hi_db));
        ImGui::Text("PAPR:  %.2f dB | 削峰: %.2f%%", s_r0.papr_db, s_r1.clip_pct);
        ImGui::Text("相噪 RMS: %.2f° | IRR: %.1f dB", s_r0.pn_rms_deg, s_r0.irr_db);
        if (s_link_main && g_nr_ok) {
            ImGui::TextColored(ImVec4(0.35f, 0.92f, 1.0f, 1.0f), "主链路联动: EVM=%.2f%% | SINR=%.1fdB", g_nr.evm_pct, g_nr.post_sinr_db);
        }
    }
    ImGui::EndChild();

    ImGui::SameLine();

    /* 右栏: 256点主链路实时频谱仪 + PA/DPD Welch PSD + 回退扫频 (每图带原理解说) */
    ImGui::BeginChild("##RfChartCol", ImVec2(0, avail_h), true);
    ImGui::TextColored(ImVec4(0.35f, 0.92f, 1.0f, 1.0f), "1) 主链路 256 点接收端实时频谱仪 (主带宽 / 保护带 / 带外干扰 / 底噪)");
    draw_rx_spectrum_widget(S(200.0f));

    if (s_ok) {
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.35f, 0.92f, 1.0f, 1.0f), "2) 发射端 Welch PSD 频谱再生对比 (无 DPD vs ILA DPD)");
        if (ImPlot::BeginPlot("##rfpsd", ImVec2(-1, S(215.0f)))) {
            ImPlot::SetupAxes("归一化频率 f / fs", "功率谱密度 (dB)");
            ImPlot::SetupAxisLimits(ImAxis_Y1, -85, 5, ImGuiCond_Always);
            ImPlot::PlotLine("无 DPD (PA 非线性)", s_f.data(), s_p0.data(), (int)s_f.size());
            ImPlot::PlotLine("开 DPD (ILA 预失真)", s_f.data(), s_p1.data(), (int)s_f.size());
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "展示主信道 (|f/fs|<0.15) 与邻道保护带内的发射功率谱密度；邻道“肩膀”抬升越低，ACLR 越高、对邻频干扰越小。",
            "OFDM 信号 PAPR 高达 9~10 dB，瞬时峰值冲入 PA 非线性区产生三/五阶互调 (IMD3/IMD5) 频谱再生；ILA DPD 在发射前施加逆非线性抵消失真。");
    }
    if (!s_bo.empty()) {
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.32f, 1.0f), "3) PA 输入回退 (IBO) vs EVM & ACLR 权衡扫频");
        if (ImPlot::BeginPlot("##rfbo", ImVec2(-1, S(200.0f)))) {
            ImPlot::SetupAxes("输入回退 IBO (dB)", "EVM (%)");
            ImPlot::SetupAxis(ImAxis_Y2, "ACLR (dB)", ImPlotAxisFlags_AuxDefault);
            ImPlot::SetAxes(ImAxis_X1, ImAxis_Y1);
            ImPlot::PlotLine("EVM (无DPD)", s_bo.data(), s_evm0.data(), (int)s_bo.size());
            ImPlot::PlotLine("EVM (开DPD)", s_bo.data(), s_evm1.data(), (int)s_bo.size());
            ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
            ImPlot::PlotLine("ACLR (无DPD)", s_bo.data(), s_aclr0.data(), (int)s_bo.size());
            ImPlot::PlotLine("ACLR (开DPD)", s_bo.data(), s_aclr1.data(), (int)s_bo.size());
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "量化 PA 回退与线性度 (EVM/ACLR) 的经典折中：横轴越大效率越低，但 EVM 越低、ACLR 越高。",
            "小回退时信号频繁触及 PA 饱和点与 DAC 削峰导致非线性失真骤增；引入 DPD 可在相同 ACLR 指标下少退 3~5 dB，显著提升功放效率。");
    }
    ImGui::Separator();
    draw_anim_module_section("M11");
    ImGui::EndChild();
}

static void draw_rf_link_workspace() {
    static bool s_show_drawer = true;
    float avail_h = ImGui::GetContentRegionAvail().y;

    if (s_show_drawer) {
        draw_link_params_drawer(avail_h);
        ImGui::SameLine();
    }

    ImGui::BeginChild("##RfLinkMain", ImVec2(0, avail_h), true);
    if (ImGui::SmallButton(s_show_drawer ? "« 隐藏快捷参数栏" : "» 展开快捷参数栏")) s_show_drawer = !s_show_drawer;
    ImGui::SameLine();
    ImGui::TextDisabled("单链路物理层分析工作台 (参数实时联动，支持一键切换 4 个层级视角)");
    ImGui::Separator();

    if (ImGui::BeginTabBar("##RfLinkTabs")) {
        ImGuiTabItemFlags f0 = (g_rf_link_tab_req == 0) ? ImGuiTabItemFlags_SetSelected : 0;
        ImGuiTabItemFlags f1 = (g_rf_link_tab_req == 1) ? ImGuiTabItemFlags_SetSelected : 0;
        ImGuiTabItemFlags f2 = (g_rf_link_tab_req == 2) ? ImGuiTabItemFlags_SetSelected : 0;
        ImGuiTabItemFlags f3 = (g_rf_link_tab_req == 3) ? ImGuiTabItemFlags_SetSelected : 0;
        g_rf_link_tab_req = -1;

        if (ImGui::BeginTabItem("射频前端 DFE (PA/DPD/频谱)", nullptr, f0)) {
            draw_rf_frontend_lab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("同步与资源网格 (PSS/CFO/DM-RS)", nullptr, f1)) {
            ImGui::BeginChild("##SyncGridBody", ImVec2(-1, -1), false);
            ImGui::TextColored(ImVec4(0.42f, 0.90f, 1.0f, 1.0f), "A. 3GPP TS 38.211 时隙资源网格 (DM-RS / PT-RS / PDSCH)");
                static int s_l0 = 2, s_add = 1, s_type = 1, s_slot = 0;
                ImGui::SetNextItemWidth(90); ImGui::SliderInt("l0##rg", &s_l0, 2, 3); ImGui::SameLine();
                ImGui::SetNextItemWidth(90); ImGui::SliderInt("AddPos##rg", &s_add, 0, 3); ImGui::SameLine();
                ImGui::SetNextItemWidth(90); ImGui::SliderInt("DMRS Type##rg", &s_type, 1, 2); ImGui::SameLine();
                ImGui::SetNextItemWidth(90); ImGui::SliderInt("Slot##rg", &s_slot, 0, 7);
                NrSlotCfg sc; nr_slot_cfg_default(&sc);
                int mu = 0; while (mu < 4 && 15.0 * (1 << mu) < g_nrcfg.scs_khz - 1e-9) mu++;
                sc.mu = mu; sc.n_prb = g_nrcfg.n_prb; sc.n_id = g_nrcfg.n_id; sc.ptrs_en = g_nrcfg.ptrs_en;
                sc.l0 = s_l0; sc.add_pos = s_add; sc.dmrs_type = s_type; sc.slot = s_slot % (1 << mu);
                sc.ld = g_nrcfg.n_sym + s_l0 > 14 ? 14 : g_nrcfg.n_sym + s_l0;
                const int n_sc = 12 * sc.n_prb;
                std::vector<uint8_t> rt((size_t)14 * n_sc);
                if (nr_build_pdsch_slot(&sc, rt.data(), NULL) != 0) {
                    ImGui::TextColored(ImVec4(1, 0.4f, 0.3f, 1), "当前配置不构成合法的映射类型 A PDSCH (ld=%d)", sc.ld);
                } else {
                    int cnt[5] = { 0 };
                    for (uint8_t v : rt) cnt[v]++;
                    ImGui::Text("μ=%d  %d PRB  ld=%d | 数据 RE %d  DM-RS %d  PT-RS %d  控制区 %d  空(CDM) %d  —— 同 em3d_cli nr-grid",
                                mu, sc.n_prb, sc.ld, cnt[1], cnt[2], cnt[3], cnt[4], cnt[0]);
                    const ImU32 col[5] = { IM_COL32(40, 40, 48, 255), IM_COL32(60, 120, 200, 255), IM_COL32(240, 80, 70, 255),
                                           IM_COL32(250, 210, 60, 255), IM_COL32(120, 120, 130, 255) };
                    ImVec2 o = ImGui::GetCursorScreenPos();
                    float avail = ImGui::GetContentRegionAvail().x - 40.0f;
                    float cw = std::max(2.0f, std::min(24.0f, avail / 14.0f)), ch = std::max(1.0f, std::min(6.0f, 360.0f / (float)n_sc));
                    ImDrawList *dl = ImGui::GetWindowDrawList();
                    for (int l = 0; l < 14; l++)
                        for (int k = 0; k < n_sc; k++) {
                            ImVec2 a(o.x + l * cw, o.y + (n_sc - 1 - k) * ch);
                            dl->AddRectFilled(a, ImVec2(a.x + cw - 1, a.y + ch), col[rt[(size_t)l * n_sc + k]]);
                        }
                    ImGui::Dummy(ImVec2(14 * cw, n_sc * ch + 4));
                    ImGui::TextDisabled("横轴: OFDM 符号 0..13, 纵轴: 子载波 0..%d | 蓝=数据 红=DM-RS 黄=PT-RS 灰=控制区 深=空 (CDM 组不承载数据)", n_sc - 1);
                }


            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.42f, 0.90f, 1.0f, 1.0f), "B. 时频同步估计 (CFO / STO / Wiener 插值) 与冷启动小区搜索");
                ImGui::TextWrapped("原理说明：真实接收机分为「时域 CP 粗同步 + 频域 DM-RS 细同步」两级。CP 自相关利用循环前缀与符号尾部的重复性捕获符号边界和粗频偏；随后双 DM-RS (l=2,11) 共轭相关消除残余细频偏，相邻导频相位斜率消除小数样点时偏带来的频域相位斜坡。完成同步后，再根据信道时延扩展 τ_rms 和多普勒 f_d 实时求解频域 Wiener/LMMSE 与时域 Jakes-Wiener 2D 插值系数，精确重建全时频栅格信道。");
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f),
                    "两级时偏 (STO): 注入=%+.2f samp | CP粗估计=%+.1f (峰idx=%d) | DM-RS细估计=%+.2f samp (%.1f ns) | 残余=%+.2f samp",
                    g_nrcfg.sto_samples, g_nr.sto_coarse_samp, g_nr.sto_cp_peak_idx,
                    g_nr.sto_fine_samp, g_nr.sto_est_ns, g_nr.sto_res_samp);
                ImGui::TextColored(ImVec4(0.55f, 0.95f, 0.65f, 1.0f),
                    "两级频偏 (CFO): 多普勒f_d=%.1f Hz | CP粗估计=%+.1f Hz | 双DM-RS细估计=%+.1f Hz | 补偿后残余=%+.1f Hz",
                    g_nr.doppler_hz, g_nr.cfo_coarse_hz, g_nr.cfo_fine_hz, g_nr.cfo_res_hz);

                if (ImGui::BeginTable("##RfTbl1", 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_PadOuterX)) {
                    ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0);
                /* 图1: 真实 van de Beek CP 滑窗自相关 + 定时峰值 */
                if (ImPlot::BeginPlot("真实 CP 滑窗自相关 (van de Beek ML)", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.34f)))) {
                    ImPlot::SetupAxes("样点索引 d", "Λ(d)");
                    ImPlot::SetupAxisLimits(ImAxis_Y1, 0.0, 1.08);
                    ImPlot::PlotLine("Λ(d)", g_nr.cp_corr, 64);
                    float pk = (float)g_nr.sto_cp_peak_idx;
                    ImPlot::PlotInfLines("CP粗同步峰", &pk, 1);
                    ImPlot::EndPlot();
                }
                    draw_chart_note(
                        "利用 OFDM 循环前缀与符号尾部的相关性定位符号起始点；尖峰位置即粗定时，峰值相位对应粗频偏。",
                        "CP 是符号末尾的周期拷贝，滑动相关在对齐点达到最大；信噪比越低或多径越长，主峰越低且旁瓣抬升。");
                ImGui::TableSetColumnIndex(1);
                /* 图2: STO 频域相位斜坡 (补偿前 vs 补偿后) */
                int np_p = std::min(64, std::max(2, g_nr.sto_phase_n));
                if (ImPlot::BeginPlot("STO 频域导频相位斜坡 (去旋转前后)", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.34f)))) {
                    ImPlot::SetupAxes("导频序号 p", "解卷绕相位 (rad)");
                    ImPlot::PlotLine("补偿前 (含STO斜坡)", g_nr.sto_phase_raw, np_p);
                    ImPlot::PlotLine("去旋转补偿后", g_nr.sto_phase_comp, np_p);
                    ImPlot::EndPlot();
                }
                    draw_chart_note(
                        "展示导频子载波相位随频率的变化斜率；补偿前呈明显斜坡，补偿后应基本拉平。",
                        "时域采样定时偏移 Δn 在频域产生线性相位旋转 -2π·k·Δn/N，若不补偿会导致高阶 QAM 星座整体旋转错判。");
                ImGui::EndTable();
                }

                if (ImGui::BeginTable("##RfTbl2", 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_PadOuterX)) {
                    ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0);
                /* 图3: CFO 14符号相位旋转轨迹 (补偿前 vs NCO补偿后) */
                float sym_x[14];
                for (int s = 0; s < 14; s++) sym_x[s] = (float)s;
                if (ImPlot::BeginPlot("14 符号 CFO 公共相位误差轨迹 (CPE)", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.34f)))) {
                    ImPlot::SetupAxes("OFDM 符号 l (0..13)", "累积相位 (rad)");
                    ImPlot::PlotLine("NCO 补偿前", sym_x, g_nr.cfo_sym_phase_raw, 14);
                    ImPlot::PlotLine("NCO 补偿后", sym_x, g_nr.cfo_sym_phase_comp, 14);
                    ImPlot::EndPlot();
                }
                    draw_chart_note(
                        "追踪一个时隙 14 个 OFDM 符号的累积相位漂移；NCO 补偿后残余相位应贴近 0 rad。",
                        "收发晶振频差与 UE 高速移动多普勒共同引入载波频偏 Δf，使符号相位随时间线性旋转并产生子载波间干扰 (ICI)。");
                ImGui::TableSetColumnIndex(1);
                /* 图4: 时域 14 符号 Jakes-Wiener 插值系数 (l0=2, l1=11) */
                if (ImPlot::BeginPlot("时域 14 符号 Jakes-Wiener 插值系数", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.34f)))) {
                    ImPlot::SetupAxes("OFDM 符号 l (0..13)", "时域权重 w_t(l)");
                    ImPlot::PlotLine("w_t0 (前导DM-RS l=2)", sym_x, g_nr.ce_wt_d0, 14);
                    ImPlot::PlotLine("w_t1 (附加DM-RS l=11)", sym_x, g_nr.ce_wt_d1, 14);
                    ImPlot::EndPlot();
                }
                    draw_chart_note(
                        "展示由两列 DM-RS 导频 (l0=2, l1=11) 向全部 14 个 OFDM 符号做时域信道插值的最优权重。",
                        "依据 UE 移动速度对应的多普勒扩展 f_d (Jakes 相关函数 J0(2πf_dΔt))，高速场景下远离导频符号的权重衰减更快。");
                ImGui::EndTable();
                }

                /* 图5: 频域信道插值系数对比 (LMMSE/Wiener vs Linear vs Windowed-Sinc) */
                int wn = std::min(12, std::max(0, g_nr.ce_w_n));
                ImGui::TextColored(ImVec4(0.95f, 0.85f, 0.35f, 1.0f),
                    "频域插值系数对比 (目标子载波 SC k=%d | 估计时延扩展 τ_rms=%.1f ns | 相干带宽 B_c=%.2f MHz)",
                    g_nr.ce_w_target_sc, g_nr.ce_tau_rms_est_ns, g_nr.ce_coh_bw_mhz);
                if (wn > 0) {
                    float px[12];
                    for (int i = 0; i < wn; i++) px[i] = (float)g_nr.ce_w_pil_sc[i];
                    if (ImPlot::BeginPlot("频域 12-Tap 导频插值权重 w_f(k, p)", ImVec2(-1, std::max(S(150.0f), ImGui::GetContentRegionAvail().y * 0.38f)))) {
                        ImPlot::SetupAxes("导频子载波索引 p_sc", "插值系数 w_i");
                        ImPlot::PlotLine("Wiener / LMMSE", px, g_nr.ce_w_lmmse, wn);
                        ImPlot::PlotLine("Linear 线性", px, g_nr.ce_w_linear, wn);
                        ImPlot::PlotLine("Windowed-Sinc (DFT等效)", px, g_nr.ce_w_sinc, wn);
                        float tsc = (float)g_nr.ce_w_target_sc;
                        ImPlot::PlotInfLines("目标 SC k", &tsc, 1);
                        ImPlot::EndPlot();
                    }
                    draw_chart_note(
                        "对比 LMMSE/Wiener、线性插值与加窗 Sinc 在频域合并相邻 12 个导频时的抽头权重形状。",
                        "2D LMMSE 根据信道时延扩展 τ_rms 和当前 SNR 自适应调整滤波带宽，比固定线性插值更能抑噪且保留真实频域起伏。");
                    if (ImGui::BeginTable("##CeWeightsTbl", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchSame)) {
                        ImGui::TableSetupColumn("导频 SC"); ImGui::TableSetupColumn("Wiener/LMMSE");
                        ImGui::TableSetupColumn("Linear"); ImGui::TableSetupColumn("Windowed-Sinc");
                        ImGui::TableHeadersRow();
                        for (int i = 0; i < wn; i++) {
                            ImGui::TableNextRow();
                            ImGui::TableSetColumnIndex(0); ImGui::Text("SC %d", g_nr.ce_w_pil_sc[i]);
                            ImGui::TableSetColumnIndex(1); ImGui::Text("%+.4f", g_nr.ce_w_lmmse[i]);
                            ImGui::TableSetColumnIndex(2); ImGui::Text("%+.4f", g_nr.ce_w_linear[i]);
                            ImGui::TableSetColumnIndex(3); ImGui::Text("%+.4f", g_nr.ce_w_sinc[i]);
                        }
                        ImGui::EndTable();
                    }
                }
                if (ImGui::CollapsingHeader("冷启动小区搜索 (PSS/SSS) 捕获率-SNR")) {
                    static float s_cap_x[10], s_cap_y[10], s_cap_lo[10], s_cap_hi[10], s_cfo_rms[10];
                    static int s_cap_n = 0, s_cap_ch = 3;
                    const char *chs[] = { "AWGN", "TDL-A", "TDL-B", "TDL-C", "TDL-D", "TDL-E" };
                    ImGui::SetNextItemWidth(S(110.0f)); ImGui::Combo("信道##cs", &s_cap_ch, chs, 6); ImGui::SameLine();
                    if (ImGui::Button("运行 40 次/点 扫描##cs")) {
                        NrSsbFmt f; nr_ssb_fmt_default(&f, 256, 15e3);
                        s_cap_n = 0;
                        for (double sn = -12.0; sn <= 9.0 + 1e-9; sn += 3.0) {
                            NrCaptureStat st;
                            nr_capture_rate(&f, s_cap_ch - 1, 300.0, 5000.0, sn, 40, g_nrcfg.seed, &st);
                            s_cap_x[s_cap_n] = (float)sn; s_cap_y[s_cap_n] = (float)st.captured / st.trials;
                            s_cap_lo[s_cap_n] = s_cap_y[s_cap_n] - (float)st.ci_lo; s_cap_hi[s_cap_n] = (float)st.ci_hi - s_cap_y[s_cap_n];
                            s_cfo_rms[s_cap_n] = (float)st.cfo_rms_hz;
                            s_cap_n++;
                        }
                    }
                    help_tip("随机 cell ID (0..1007)、随机起点、±5 kHz CFO: PSS 分两段相关 (N_ID2 + 定时 + 粗 CFO) → 频域 SSS 相干检测 (N_ID1) → PSS/SSS 相位差细 CFO。判据: cell ID 正确且定时误差 ≤ CP。同 em3d_cli sync-sweep");
                    if (s_cap_n > 0 && ImPlot::BeginPlot("捕获率 vs SNR (95% Wilson)", ImVec2(-1, S(170.0f)))) {
                        ImPlot::SetupAxes("每 RE SNR (dB)", "捕获率");
                        ImPlot::SetupAxisLimits(ImAxis_Y1, 0, 1.05, ImPlotCond_Always);
                        ImPlot::PlotErrorBars("##capci", s_cap_x, s_cap_y, s_cap_lo, s_cap_hi, s_cap_n);
                        ImPlot::PlotLine("捕获率", s_cap_x, s_cap_y, s_cap_n);
                        ImPlot::EndPlot();
                    }
                    draw_chart_note(
                        "统计不同 SNR 下冷启动 PSS/SSS 小区搜索的成功捕获概率及 95% Wilson 置信区间。",
                        "低 SNR 下噪声淹没 PSS/SSS 相关峰导致漏检或误检 PCI；随着 SNR 升高捕获率迅速爬升至 100%。");
                    if (s_cap_n > 0) ImGui::TextDisabled("CFO 残差 RMS: %.0f Hz @ %.0f dB, %.0f Hz @ %.0f dB", s_cfo_rms[s_cap_n - 1], s_cap_x[s_cap_n - 1], s_cfo_rms[s_cap_n / 2], s_cap_x[s_cap_n / 2]);
                }


            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("接收机与自适应 (AoA/NE/PMI/HARQ/OLLA)", nullptr, f2)) {
            ImGui::BeginChild("##RxAdaptBody", ImVec2(-1, -1), false);
                if (ImGui::BeginTable("##RfTbl3", 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_PadOuterX)) {
                    ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0);
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "多径到达角 AoA 极坐标玫瑰图 & SVD 奇异值");
                draw_aoa_rose(S(145.0f));
                ImGui::Text("σ1 = %.3f, σ2 = %.3f | κ(H) = %.3f | 建议秩 RI = %d",
                            g_nr.singular_s1, g_nr.singular_s2, g_nr.mimo_cond_num, g_nr.csi_ri);
                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "Polar N=256 比特角色与 FA 报错热力图");
                draw_polar_heatmap();
                ImGui::EndTable();
                }
                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "Fused NE 5步判决实时高亮流程图");
                draw_ne_flowchart();
                ImGui::Separator();
                if (ImGui::BeginTable("##RfTbl4", 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_PadOuterX)) {
                    ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0);
                ImGui::TextColored(ImVec4(0.98f, 0.82f, 0.32f, 1.0f),
                    "Type I 码本 PMI 搜索: 最优 PMI=%d (增益 %+.2f dB)", g_nr.csi_pmi, g_nr.csi_pmi_gain_db);
                float pmix[4] = { 0, 1, 2, 3 };
                if (ImPlot::BeginPlot("Type I 2-Port PMI 码字 (0..3) SINR", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.36f)))) {
                    ImPlot::SetupAxes("PMI 码字", "等效 SINR (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    ImPlot::PlotBars("PMI SINR", pmix, g_nr.csi_pmi_sinr_db, 4, 0.5);
                    ImPlot::EndPlot();
                }
                    draw_chart_note(
                        "对比 3GPP Type I 预编码码本中各码字对应的接收等效 SINR，最高柱即 UE 反馈的最优 PMI。",
                        "发端按最优预编码向量加权发射，使多路发射信号在当前信道矩阵 H 下于接收端同相叠加，获得波束赋形增益。");
                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "HARQ-IR 多次重传软合并 |LLR| 能量递增 (实际=%d次)", g_nr.tx_used);
                float tx_x[4] = {1, 2, 3, 4};
                if (ImPlot::BeginPlot("HARQ-IR 软合并 |LLR|", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.36f)))) {
                    ImPlot::SetupAxes("传输轮次 (RV0/2/3/1)", "均|LLR|", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    ImPlot::PlotBars("合并后|LLR|", tx_x, g_nr.harq_tx_llr_abs, 4, 0.5);
                    ImPlot::EndPlot();
                }
                    draw_chart_note(
                        "展示第 1~4 次 HARQ-IR 传输软合并后的平均 |LLR| 能量；每次重传均使软信息幅度显著抬升。",
                        "增量冗余 (IR) 每次发送不同冗余版本 (RV) 的校验比特，既累积信号能量又降低等效码率，从而救活初传失败的 TB。");
                ImGui::EndTable();
                }
                if (ImGui::CollapsingHeader("外环链路自适应 OLLA (逐 TB 真实链路)")) {
                    static std::vector<float> s_ol_x, s_ol_off, s_ol_mcs, s_ol_bler;
                    static float s_bias = 3.0f, s_tgt = 0.1f;
                    ImGui::SetNextItemWidth(S(110.0f)); ImGui::SliderFloat("SINR 估计偏置##ol", &s_bias, -6.0f, 6.0f, "%+.1f dB"); ImGui::SameLine();
                    ImGui::SetNextItemWidth(S(110.0f)); ImGui::SliderFloat("目标 BLER##ol", &s_tgt, 0.01f, 0.5f, "%.2f"); ImGui::SameLine();
                    if (ImGui::Button("运行 120 TB##ol")) {
                        PathList *pl = (PathList *)malloc(sizeof(PathList));
                        if (pl) {
                            if (g_has_probe && g_probe.n > 0) *pl = g_probe; else chan_make_preset(CHAN_PRESET_TDL_C_300NS, 3.5, 42, pl);
                            std::vector<double> tr(3 * 120);
                            NrOlla o; nr_olla_init(&o, s_tgt, 0.5);
                            NrOllaStat st;
                            if (nr_olla_run_link(&o, &g_nrcfg, pl, s_bias, 120, &st, tr.data()) == 0) {
                                s_ol_x.clear(); s_ol_off.clear(); s_ol_mcs.clear(); s_ol_bler.clear();
                                int nack = 0;
                                for (int i = 0; i < 120; i++) {
                                    nack += tr[3 * i + 2] == 0;
                                    s_ol_x.push_back((float)i); s_ol_mcs.push_back((float)tr[3 * i]);
                                    s_ol_off.push_back((float)tr[3 * i + 1]); s_ol_bler.push_back((float)nack / (i + 1));
                                }
                            }
                            free(pl);
                        }
                    }
                    help_tip("ACK: offset -= Δ·T/(1-T), NACK: offset += Δ (Δ = 0.5 dB); MCS = 满足 thr10[m] <= SINR_est - offset 的最大 m。长期 BLER 收敛到目标 T。同 em3d_cli olla");
                    if (!s_ol_x.empty() && ImPlot::BeginPlot("OLLA 轨迹", ImVec2(-1, S(170.0f)))) {
                        ImPlot::SetupAxes("TB", "MCS / offset (dB)");
                        ImPlot::SetupAxis(ImAxis_Y2, "累计 BLER", ImPlotAxisFlags_AuxDefault);
                        ImPlot::PlotStairs("MCS", s_ol_x.data(), s_ol_mcs.data(), (int)s_ol_x.size());
                        ImPlot::PlotLine("offset", s_ol_x.data(), s_ol_off.data(), (int)s_ol_x.size());
                        ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
                        ImPlot::PlotLine("累计 BLER", s_ol_x.data(), s_ol_bler.data(), (int)s_ol_x.size());
                        ImPlot::EndPlot();
                    }
                    draw_chart_note(
                        "追踪外环链路自适应 (OLLA) 随 TB 推进动态调整的 SINR 偏置 offset、所选 MCS 与累计 BLER。",
                        "当实际链路 BLER 高于目标 (10%) 时，OLLA 以 9:1 步长下调 offset 压低 MCS；低于目标时缓慢上调以榨取吞吐。");
                }
            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("SNR 扫频与实时趋势 (Live/BLER)", nullptr, f3)) {
            ImGui::BeginChild("##SweepLiveBody", ImVec2(-1, -1), false);
            ImGui::TextColored(ImVec4(0.35f, 0.92f, 1.0f, 1.0f), "A. 一键 7 点 SNR 扫频瀑布图 (BLER / NMSE)");
                if (g_sweep_busy) {
                    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "正在后台运行 7 点 SNR 扫频 (MRC vs IRC vs Q6-LDPC vs LS/LMMSE)...");
                } else {
                    if (ImGui::Button("按当前3D实测信道开始 SNR 扫频 (-2 ~ +22 dB)")) start_sweep_async();
                    if (g_sweep.valid && g_sweep_sync_gen != g_nr_gen) {
                        ImGui::SameLine();
                        ImGui::TextColored(ImVec4(0.98f, 0.78f, 0.28f, 1.0f), "(主仿真场景/参数已更新，点击重扫同步)");
                    }
                }
                if (g_sweep.valid) {
                    if (ImPlot::BeginPlot("##SweepBLER", ImVec2(-1, std::max(S(180.0f), ImGui::GetContentRegionAvail().y * 0.48f)))) {
                        ImPlot::SetupAxes("SNR (dB)", "BLER");
                        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.05, 1.05);
                        ImPlot::PlotLine("Fused NE + IRC (Float)", g_sweep.snr_db, g_sweep.bler_irc, NR_SWEEP_PTS);
                        {   /* 95% Wilson 置信区间误差棒: 样本量小时区间很宽, 提醒不要过度解读单点 */
                            float neg[NR_SWEEP_PTS], pos[NR_SWEEP_PTS];
                            for (int i = 0; i < NR_SWEEP_PTS; i++) {
                                neg[i] = std::max(0.0f, g_sweep.bler_irc[i] - g_sweep.bler_irc_lo[i]);
                                pos[i] = std::max(0.0f, g_sweep.bler_irc_hi[i] - g_sweep.bler_irc[i]);
                            }
                            ImPlot::PlotErrorBars("Fused NE + IRC (Float)", g_sweep.snr_db, g_sweep.bler_irc, neg, pos, NR_SWEEP_PTS);
                        }
                        ImPlot::PlotLine("MRC (无白化)", g_sweep.snr_db, g_sweep.bler_mrc, NR_SWEEP_PTS);
                        ImPlot::PlotLine("IRC + 6-bit 定点 LDPC", g_sweep.snr_db, g_sweep.bler_q6, NR_SWEEP_PTS);
                        ImPlot::EndPlot();
                    }
                    ImGui::TextDisabled("误差棒: IRC 曲线每点 %d 个 TB 的 95%% Wilson 置信区间", g_sweep.n_tb_irc[0]);
                    if (ImPlot::BeginPlot("##SweepNMSE", ImVec2(-1, std::max(S(160.0f), ImGui::GetContentRegionAvail().y * 0.44f)))) {
                        ImPlot::SetupAxes("SNR (dB)", "CE NMSE (dB)");
                        ImPlot::PlotLine("LMMSE CE", g_sweep.snr_db, g_sweep.nmse_lmmse, NR_SWEEP_PTS);
                        ImPlot::PlotLine("LS-Linear CE", g_sweep.snr_db, g_sweep.nmse_ls, NR_SWEEP_PTS);
                        ImPlot::EndPlot();
                    }
                    draw_chart_note(
                        "上图为 BLER 误块率瀑布曲线（越靠左代表所需 SNR 越低、灵敏度越高），下图为信道估计均方误差 NMSE（越低越准）。",
                        "同频有色干扰下 IRC 利用 Cholesky 白化在干扰来波方向挖出零陷，比盲目合并的 MRC 获得数 dB 增益；2D LMMSE 利用频域/时域相关性抑噪，在低中 SNR 下显著优于无滤波的 LS 插值。"
                    );
                }


            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.30f, 0.94f, 0.72f, 1.0f), "B. 持续仿真逐时隙趋势监控 (Live Telemetry)");
                ImGui::PushStyleColor(ImGuiCol_Button, g_live_sim ? ImVec4(0.86f, 0.30f, 0.22f, 1.0f) : ImVec4(0.06f, 0.62f, 0.42f, 1.0f));
                if (ImGui::Button(g_live_sim ? "■ 暂停仿真##lv" : "▶ 启动持续仿真##lv", ImVec2(0, 0))) {
                    g_live_sim = !g_live_sim;
                    if (g_live_sim && g_live_slots == 0) g_live_accum = 1.0f;
                }
                ImGui::PopStyleColor();
                ImGui::SameLine();
                const char *lrates[] = { "1 Slot/s", "2 Slot/s", "5 Slot/s", "10 Slot/s" };
                ImGui::SetNextItemWidth(S(100.0f));
                ImGui::Combo("步进速率##lv", &g_live_rate_idx, lrates, 4);
                ImGui::SameLine();
                ImGui::Checkbox("同步移动 UE 轨迹##lv", &g_live_move_ue);
                ImGui::SameLine();
                if (ImGui::Button("清零统计##lv", ImVec2(0, 0))) reset_live_stats();

                ImGui::TextWrapped("学习提示：开启持续仿真后，系统按真实 5G NR 时隙节拍逐 Slot 生成独立随机传输块、AWGN 噪声与干扰，连续串联执行「CP粗同步 → 双DM-RS细同步 → RAWCE → 2D频/时域CE → Fused NE → Cholesky白化 → MIMO均衡 → HARQ/LDPC与PDCCH Polar译码」，可直观观察链路吞吐量、累积 BLER 与同步误差的动态收敛过程。");

                double run_bler = (g_live_slots > 0) ? (1.0 - (double)g_live_crc_pass / (double)g_live_slots) : 0.0;
                double pdcch_ok = (g_live_slots > 0) ? (100.0 * (double)g_live_pdcch_pass / (double)g_live_slots) : 0.0;
                double avg_tput = (g_live_slots > 0) ? (g_live_tput_sum / (double)g_live_slots) : 0.0;
                double avg_sinr = (g_live_slots > 0) ? (g_live_sinr_sum / (double)g_live_slots) : 0.0;
                ImGui::TextColored(ImVec4(0.30f, 0.94f, 0.72f, 1.0f),
                    "已仿真 Slot: %d | 累积 PDSCH BLER: %.2f%% (%d/%d PASS) | PDCCH 通过率: %.1f%% | 均吞吐: %.2f Mbps | 累计交付: %.3f Mbits | 均 SINR: %.2f dB",
                    g_live_slots, run_bler * 100.0, g_live_crc_pass, g_live_slots, pdcch_ok, avg_tput, g_live_bits_total * 1e-6, avg_sinr);

                if (ImGui::BeginTable("##RfTbl5", 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_PadOuterX)) {
                    ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0);
                if (ImPlot::BeginPlot("实时后均衡 SINR (dB)", ImVec2(-1, std::max(S(155.0f), (ImGui::GetContentRegionAvail().y - S(20.0f)) * 0.48f)))) {
                    ImPlot::SetupAxes("Slot 序号", "SINR (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_live_hist_n > 0) ImPlot::PlotLine("Post-EQ SINR", g_live_slot_x, g_live_sinr, g_live_hist_n);
                    ImPlot::EndPlot();
                }
                    draw_chart_note(
                        "实时追踪持续仿真中每个时隙均衡后的有效信噪干扰比波动曲线。",
                        "UE 移动导致多径快衰落叠加随机噪声与邻区色噪，引发后均衡 SINR 逐时隙起伏。");
                ImGui::TableSetColumnIndex(1);
                if (ImPlot::BeginPlot("实时有效吞吐量 (Mbps)", ImVec2(-1, std::max(S(155.0f), (ImGui::GetContentRegionAvail().y - S(20.0f)) * 0.48f)))) {
                    ImPlot::SetupAxes("Slot 序号", "Mbps", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_live_hist_n > 0) ImPlot::PlotLine("Throughput", g_live_slot_x, g_live_tput, g_live_hist_n);
                    ImPlot::EndPlot();
                }
                    draw_chart_note(
                        "展示持续仿真中逐时隙实测有效净吞吐量变化；CRC 校验失败的时隙净吞吐跌落为 0。",
                        "受实时 SINR、调制阶数 MCS 与 HARQ 重传状态共同决定，链路处于门限边缘时吞吐会剧烈跳变。");
                ImGui::EndTable();
                }

                if (ImGui::BeginTable("##RfTbl6", 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_PadOuterX)) {
                    ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0);
                if (ImPlot::BeginPlot("实时累积 BLER 收敛曲线", ImVec2(-1, std::max(S(155.0f), (ImGui::GetContentRegionAvail().y - S(20.0f)) * 0.48f)))) {
                    ImPlot::SetupAxes("Slot 序号", "BLER", ImPlotAxisFlags_AutoFit, 0);
                    ImPlot::SetupAxisLimits(ImAxis_Y1, -0.03, 1.05);
                    if (g_live_hist_n > 0) ImPlot::PlotLine("Running BLER", g_live_slot_x, g_live_bler_ma, g_live_hist_n);
                    ImPlot::EndPlot();
                }
                    draw_chart_note(
                        "记录从仿真开始至今的累计误块率 (错块数/总 TB 数)，用于判断当前链路统计是否已收敛。",
                        "初期样本量少时 BLER 曲线波动剧烈，随着时隙数增加按大数定律逐渐收敛到真实物理层误块率。");
                ImGui::TableSetColumnIndex(1);
                if (ImPlot::BeginPlot("实时残余频偏 |ΔCFO| & 残余时偏 |ΔSTO|", ImVec2(-1, std::max(S(155.0f), (ImGui::GetContentRegionAvail().y - S(20.0f)) * 0.48f)))) {
                    ImPlot::SetupAxes("Slot 序号", "残余误差", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_live_hist_n > 0) {
                        ImPlot::PlotLine("|ΔCFO| (Hz)", g_live_slot_x, g_live_cfo_res, g_live_hist_n);
                        ImPlot::PlotLine("|ΔSTO| (samp)", g_live_slot_x, g_live_sto_res, g_live_hist_n);
                    }
                    ImPlot::EndPlot();
                }
                    draw_chart_note(
                        "监控两级同步补偿后的残余频偏 (Hz) 与残余时偏 (样点)，检验同步环路跟踪稳定性。",
                        "加性噪声与多径衰落导致每时隙导频估计存在随机方差，低 SNR 或高速多普勒下残余误差增大。");
                ImGui::EndTable();
                }


            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::EndChild();
}

#endif /* EM3D_WS_RF_LINK_HPP */
