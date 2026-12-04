/* ws_sls.hpp — ③ 系统级网规工作区 (7/19站小区拓扑 + 调度对比 + 一键下钻单链路诊断) */
#ifndef EM3D_WS_SLS_HPP
#define EM3D_WS_SLS_HPP

static void sls_cdf(const double *v, int n, std::vector<float> &x, std::vector<float> &y) {
    std::vector<double> t(v, v + n);
    std::sort(t.begin(), t.end());
    x.resize(n); y.resize(n);
    for (int i = 0; i < n; i++) { x[i] = (float)t[i]; y[i] = (float)(i + 1) / (float)n; }
}
static void draw_sls_lab(void) {
    static NrSlsCfg s_c = [] { NrSlsCfg c; nr_sls_default(&c); c.n_rings = 1; c.ue_per_cell = 6; c.n_tti = 200; return c; }();
    static std::vector<float> s_gx, s_gy, s_tx[3], s_ty[3], s_ux, s_uy, s_us, s_sx, s_sy, s_tilt, s_te, s_tm;
    static double s_sum[3][4], s_sinr_stat[3] = {0, 0, 0};
    static bool s_have = false, s_have_thr = false, s_all = true;
    static double s_best = NAN;
    static const char *sch[3] = { "RR 轮询", "PF 比例公平", "Max-C/I" };

    float avail_w = ImGui::GetContentRegionAvail().x;
    float avail_h = std::max(S(480.0f), ImGui::GetContentRegionAvail().y - S(8.0f));
    float left_w  = clampf(avail_w * 0.27f, S(280.0f), S(350.0f));

    /* 左栏: 系统级拓扑与调度参数区 */
    ImGui::BeginChild("##SlsParamCol", ImVec2(left_w, avail_h), true);
    ImGui::TextColored(ImVec4(0.32f, 0.92f, 0.96f, 1.0f), "系统级网规参数 (7/19站 Wrap-Around)");
    ImGui::Separator();
    int rings = s_c.n_rings;
    ImGui::RadioButton("7 站##sls", &rings, 1); ImGui::SameLine(); ImGui::RadioButton("19 站##sls", &rings, 2);
    bool wrap = s_c.wrap != 0;
    ImGui::Checkbox("启用 Wrap-Around 边界环绕##sls", &wrap);
    s_c.n_rings = rings; s_c.wrap = wrap ? 1 : 0;
    help_tip("每条链路在 7 个平移副本中取最近基站，消除外圈小区的边界虚高 SINR 效应");
    float isd = (float)s_c.isd_m, tilt = (float)s_c.tilt_deg, ind = (float)s_c.indoor_frac;
    if (ImGui::SliderFloat("站间距 ISD##sls", &isd, 200.0f, 1732.0f, "%.0f m")) s_c.isd_m = isd;
    if (ImGui::SliderFloat("电下倾角##sls", &tilt, 0.0f, 20.0f, "%.1f°")) s_c.tilt_deg = tilt;
    if (ImGui::SliderFloat("室内 UE 比例##sls", &ind, 0.0f, 1.0f, "%.2f")) s_c.indoor_frac = ind;
    ImGui::SliderInt("每扇区 UE 数##sls", &s_c.ue_per_cell, 1, 20);
    ImGui::SliderInt("仿真 TTI 数##sls", &s_c.n_tti, 50, 1000);
    ImGui::Combo("调度算法##sls", &s_c.sched, sch, 3);
    ImGui::Checkbox("同时对比三种调度器 (RR/PF/Max-C/I)##sls", &s_all);
    bool olla = s_c.olla != 0;
    if (ImGui::Checkbox("启用外环 OLLA##sls", &olla)) s_c.olla = olla ? 1 : 0;
    ImGui::SliderInt("CQI 反馈延迟 (TTI)##sls", &s_c.cqi_delay, 0, 16);
    ImGui::Separator();
    const bool geo   = ImGui::Button("1. 撒点评估几何 SINR##sls", ImVec2(-1, 0));
    const bool run   = ImGui::Button("2. 运行多小区调度与吞吐##sls", ImVec2(-1, 0));
    const bool sweep = ImGui::Button("3. 电下倾角扫描 (0~20°)##sls", ImVec2(-1, 0));

    if (!s_have) { /* 首次进入自动运行一次撒点，避免空白页 */
        NrSlsResult r;
        if (nr_sls_drop(&s_c, &r) == 0) {
            sls_cdf(r.geo_sinr_db, r.n_ue, s_gx, s_gy);
            s_ux.resize(r.n_ue); s_uy.resize(r.n_ue); s_us.resize(r.n_ue);
            for (int u = 0; u < r.n_ue; u++) { s_ux[u] = (float)r.ue_xy[2 * u]; s_uy[u] = (float)r.ue_xy[2 * u + 1]; s_us[u] = (float)r.geo_sinr_db[u]; }
            s_sx.resize(r.n_site); s_sy.resize(r.n_site);
            for (int k = 0; k < r.n_site; k++) { s_sx[k] = (float)r.site_xy[2 * k]; s_sy[k] = (float)r.site_xy[2 * k + 1]; }
            s_sinr_stat[0] = r.sinr_p5; s_sinr_stat[1] = r.sinr_p50; s_sinr_stat[2] = r.sinr_p95;
            s_have = true;
            nr_sls_free(&r);
        }
    }
    if (geo || run) {
        NrSlsResult r;
        if (nr_sls_drop(&s_c, &r) == 0) {
            sls_cdf(r.geo_sinr_db, r.n_ue, s_gx, s_gy);
            s_ux.resize(r.n_ue); s_uy.resize(r.n_ue); s_us.resize(r.n_ue);
            for (int u = 0; u < r.n_ue; u++) { s_ux[u] = (float)r.ue_xy[2 * u]; s_uy[u] = (float)r.ue_xy[2 * u + 1]; s_us[u] = (float)r.geo_sinr_db[u]; }
            s_sx.resize(r.n_site); s_sy.resize(r.n_site);
            for (int k = 0; k < r.n_site; k++) { s_sx[k] = (float)r.site_xy[2 * k]; s_sy[k] = (float)r.site_xy[2 * k + 1]; }
            s_sinr_stat[0] = r.sinr_p5; s_sinr_stat[1] = r.sinr_p50; s_sinr_stat[2] = r.sinr_p95;
            s_have = true;
            nr_sls_free(&r);
        }
        s_have_thr = false;
    }
    if (run) {
        for (int k = 0; k < 3; k++) {
            if (!s_all && k != s_c.sched) { s_tx[k].clear(); continue; }
            NrSlsCfg c = s_c; c.sched = k;
            NrSlsResult r;
            if (nr_sls_run(&c, &r) != 0) continue;
            sls_cdf(r.thr_mbps, r.n_ue, s_tx[k], s_ty[k]);
            s_sum[k][0] = r.cell_thr_mbps; s_sum[k][1] = r.thr_p5_mbps; s_sum[k][2] = r.jain; s_sum[k][3] = r.bler_avg;
            nr_sls_free(&r);
            s_have_thr = true;
        }
    }
    if (sweep) {
        double out[3 * 32];
        int n = nr_sls_tilt_sweep(&s_c, 0.0, 20.0, 2.0, 2, out, 32, &s_best);
        s_tilt.clear(); s_te.clear(); s_tm.clear();
        for (int k = 0; k < n; k++) { s_tilt.push_back((float)out[3 * k]); s_te.push_back((float)out[3 * k + 1]); s_tm.push_back((float)out[3 * k + 2]); }
    }
    ImGui::Separator();
    if (s_have) {
        ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "几何 SINR 统计");
        ImGui::Text("5%% 边缘: %.1f dB | 50%%: %.1f dB | 95%%: %.1f dB", s_sinr_stat[0], s_sinr_stat[1], s_sinr_stat[2]);
    }
    if (s_have_thr) {
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.68f, 1.0f), "调度吞吐与公平性");
        for (int k = 0; k < 3; k++)
            if (!s_tx[k].empty())
                ImGui::TextWrapped("%s: 小区 %.1f | 5%% %.2f Mbps | Jain %.2f", sch[k], s_sum[k][0], s_sum[k][1], s_sum[k][2]);
    }
    if (!s_tilt.empty()) {
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.30f, 1.0f), "推荐最优下倾角: %.0f°", s_best);
    }
    if (s_have) {
        ImGui::Separator();
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.08f, 0.56f, 0.76f, 1.0f));
        if (ImGui::Button("导入 5% 边缘 UE 到单链路诊断 ->##slshandoff", ImVec2(-1, 0))) {
            g_nrcfg.snr_from_rt3    = 0;
            g_nrcfg.snr_db          = clampf((float)s_sinr_stat[0], -4.0f, 26.0f);
            g_nrcfg.interf_inr_db   = 10.0; /* 小区边缘典型同频邻区强干扰 */
            g_nrcfg.interf_rb_start = -1;
            g_nrcfg.mcs             = (s_sinr_stat[0] < 2.0) ? 4 : ((s_sinr_stat[0] < 8.0) ? 10 : 16);
            capture_ghost_h();
            start_nr();
            g_rf_link_tab_req = 2; /* 跳转到 ② 射频与链路 -> 接收机与自适应 */
            g_active_workspace = 1;
        }
        ImGui::PopStyleColor();
        help_tip("将当前网规 5% 边缘用户的几何 SINR 与同频邻区干扰条件一键导入单链路 PHY，立刻在 ② 射频与链路 诊断 IRC/HARQ 救活能力");
    }
    ImGui::EndChild();

    ImGui::SameLine();

    /* 右栏: 2x2 宽屏系统级图表区 (每图配独立原理与成因说明) */
    ImGui::BeginChild("##SlsChartCol", ImVec2(-1, avail_h), true);
    if (ImGui::BeginTable("##Sls2x2", 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_PadOuterX)) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
    float plot_h = std::max(S(185.0f), (avail_h - S(150.0f)) * 0.50f);

    /* 左上: 拓扑与撒点 SINR */
    if (s_have && ImPlot::BeginPlot("1. 多站拓扑与 UE 几何 SINR 分布##slsmap", ImVec2(-1, plot_h), ImPlotFlags_Equal)) {
        ImPlot::SetupAxes("x (m)", "y (m)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        static const char *bn[4] = { "<0 dB", "0~10 dB", "10~20 dB", ">20 dB" };
        static const ImVec4 bc[4] = { ImVec4(0.95f, 0.30f, 0.30f, 0.85f), ImVec4(0.98f, 0.75f, 0.25f, 0.85f), ImVec4(0.35f, 0.85f, 0.45f, 0.85f), ImVec4(0.25f, 0.65f, 0.98f, 0.85f) };
        for (int b = 0; b < 4; b++) {
            std::vector<float> x, y;
            for (size_t u = 0; u < s_us.size(); u++) {
                int k = s_us[u] < 0 ? 0 : s_us[u] < 10 ? 1 : s_us[u] < 20 ? 2 : 3;
                if (k == b) { x.push_back(s_ux[u]); y.push_back(s_uy[u]); }
            }
            ImPlotSpec sp; sp.Marker = ImPlotMarker_Circle; sp.MarkerSize = 2.8f; sp.MarkerFillColor = bc[b]; sp.LineColor = bc[b];
            if (!x.empty()) ImPlot::PlotScatter(bn[b], x.data(), y.data(), (int)x.size(), sp);
        }
        ImPlotSpec ss; ss.Marker = ImPlotMarker_Up; ss.MarkerSize = 6.5f; ss.MarkerFillColor = ImVec4(1, 1, 1, 1);
        ImPlot::PlotScatter("基站", s_sx.data(), s_sy.data(), (int)s_sx.size(), ss);
        ImPlot::EndPlot();
    }
    draw_chart_note(
        "白色三角为三扇区基站位置，彩色圆点为随机撒放的 UE 及其长期几何 SINR 分档（蓝/绿为强场，红为弱场边缘）。",
        "靠近基站主瓣方向路损小且邻区干扰弱，呈蓝色高 SINR；处于小区交界或室内 O2I 穿损区域时，服务信号衰减且受相邻同频基站干扰叠加，呈红色低 SINR。"
    );

    ImGui::TableSetColumnIndex(1);

    /* 右上: 几何 SINR CDF */
    if (s_have && ImPlot::BeginPlot("2. 几何 SINR 累积分布曲线 (CDF)##slsg", ImVec2(-1, plot_h))) {
        ImPlot::SetupAxes("几何 SINR (dB)", "累积概率 CDF", ImPlotAxisFlags_AutoFit, 0);
        ImPlot::SetupAxisLimits(ImAxis_Y1, 0, 1, ImGuiCond_Always);
        ImPlot::PlotLine("几何 SINR CDF", s_gx.data(), s_gy.data(), (int)s_gx.size());
        ImPlot::EndPlot();
    }
    draw_chart_note(
        "纵轴 0.05 / 0.50 / 0.95 对应全网 5% 边缘、50% 中位数与 95% 峰值用户的 SINR 水平，曲线整体越靠右代表网络覆盖越优。",
        "曲线形态由 3GPP TR 38.901 路损、对数正态阴影衰落、室内 O2I 穿损与同频多站干扰共同决定；关闭 Wrap-Around 会使外圈小区缺少邻区干扰导致曲线虚高。"
    );

    ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0);
    ImGui::Spacing();

    /* 左下: 吞吐 CDF */
    if (s_have_thr && ImPlot::BeginPlot("3. 多调度器 UE 吞吐 CDF (RR / PF / Max-C/I)##slst", ImVec2(-1, plot_h))) {
        ImPlot::SetupAxes("用户吞吐 (Mbps)", "累积概率 CDF", ImPlotAxisFlags_AutoFit, 0);
        ImPlot::SetupAxisLimits(ImAxis_Y1, 0, 1, ImGuiCond_Always);
        for (int k = 0; k < 3; k++)
            if (!s_tx[k].empty()) ImPlot::PlotLine(sch[k], s_tx[k].data(), s_ty[k].data(), (int)s_tx[k].size());
        ImPlot::EndPlot();
    } else {
        ImGui::BeginChild("##SlsThrPh", ImVec2(-1, plot_h), true);
        ImGui::TextDisabled("点击左侧「2. 运行多小区调度与吞吐」生成 RR / PF / Max-C/I 吞吐 CDF 对比图");
        ImGui::EndChild();
    }
    draw_chart_note(
        "对比三种经典调度器的用户吞吐分布：曲线右移代表吞吐更高，底部 5% 抬高代表边缘用户体验更好。",
        "Max-C/I 永远把资源给信道最好的近点用户（总吞吐最高但边缘饿死）；RR 机械轮询最公平但损失多用户分集增益；PF 按瞬时速率与历史均速之比选人，兼顾容量与公平性。"
    );

    ImGui::TableSetColumnIndex(1);
    ImGui::Spacing();

    /* 右下: 电下倾扫描 */
    if (!s_tilt.empty() && ImPlot::BeginPlot("4. 电下倾角扫描 (0~20°) vs SINR 分位数##slstilt", ImVec2(-1, plot_h))) {
        ImPlot::SetupAxes("电下倾角 (°)", "几何 SINR (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::PlotLine("5% 边缘 SINR", s_tilt.data(), s_te.data(), (int)s_tilt.size());
        ImPlot::PlotLine("50% 中位 SINR", s_tilt.data(), s_tm.data(), (int)s_tilt.size());
        ImPlot::EndPlot();
    } else {
        ImGui::BeginChild("##SlsTiltPh", ImVec2(-1, plot_h), true);
        ImGui::TextDisabled("点击左侧「3. 电下倾角扫描 (0~20°)」寻找 5% 边缘最优网规下倾角");
        ImGui::EndChild();
    }
    draw_chart_note(
        "扫描天线垂直电下倾角对全网 5% 边缘与 50% 中位 SINR 的影响，峰值处即为当前站间距下的最优网规下倾角。",
        "下倾过小会导致主瓣打穿本小区、越区干扰邻区（同频干扰激增）；下倾过大则本小区边缘落入垂直旁瓣（覆盖空洞），因此在两者平衡点出现最佳 SINR 峰值。"
    );
        ImGui::EndTable();
    }
    ImGui::EndChild();
}


static void draw_sls_workspace() {
    ImGui::BeginChild("##SlsFullRoot", ImVec2(-1, -1), true);
    ImGui::TextColored(ImVec4(0.42f, 0.90f, 1.0f, 1.0f), "系统级多小区网规与无线资源调度 (3GPP 38.901 UMa · 7/19 站 3 扇区)");
    ImGui::SameLine();
    ImGui::TextDisabled("（支持一键将 5% 边缘 UE 导入 ② 单链路做深度诊断）");
    ImGui::Separator();
    draw_sls_lab();
    ImGui::Separator();
    draw_anim_module_section("M13");
    ImGui::EndChild();
}

#endif /* EM3D_WS_SLS_HPP */
