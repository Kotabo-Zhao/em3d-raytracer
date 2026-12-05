/* ws_ic_rtl.hpp — ④ 数字IC/RTL 工作区 (单子载波矩阵审计 / 定点量化与实现损失 / ASIC PPA 与验证向量) */
#ifndef EM3D_WS_IC_RTL_HPP
#define EM3D_WS_IC_RTL_HPP

/* 探针导出与回放 (CE / 均衡 / LLR 的 .npy 转储, 与 em3d_cli nr-sweep --dump 同格式) */
static const char *const k_pb_names[7] = { "ce.h_true", "ce.h_est", "eq.x_tx", "eq.s_hat", "llr.raw", "llr.descr", "llr.tx_bits" };
static Em3dNpyArray  g_pb[7]           = {};
static bool          g_pb_loaded       = false;
static char          g_pb_dir[MAX_PATH]= "";
static char          g_pb_msg[300]     = "";

static void probe_replay_free() {
    for (int i = 0; i < 7; i++) em3d_npy_free(&g_pb[i]);
    g_pb_loaded = false;
}

static void probe_replay_load_dir(const char *dir) {
    probe_replay_free();
    int n_ok = 0;
    char path[MAX_PATH + 32], err[128];
    for (int i = 0; i < 7; i++) {
        snprintf(path, sizeof(path), "%s\\%s.npy", dir, k_pb_names[i]);
        if (em3d_npy_read(path, &g_pb[i], err, sizeof(err)) == 0) n_ok++;
    }
    snprintf(g_pb_dir, sizeof(g_pb_dir), "%s", dir);
    g_pb_loaded = n_ok > 0;
    snprintf(g_pb_msg, sizeof(g_pb_msg), n_ok ? "已加载 %d/7 个探针: %s" : "目录中没有探针 .npy: %s", n_ok, dir);
}

/* 用当前参数重跑一个 TB 并导出全部探针, 然后直接载入回放 */
static void probe_export_current() {
    char dir[MAX_PATH];
    snprintf(dir, sizeof(dir), "em3d_probe_%016llx", (unsigned long long)nr_cfg_hash(&g_nrcfg));
    CreateDirectoryA(dir, nullptr);
    NrResult *r = (NrResult *)calloc(1, sizeof(NrResult));
    if (!r) return;
    int rc = nr_run_dump_npy(&g_nrcfg, (g_has_probe && g_probe.n > 0) ? &g_probe : nullptr, dir, r);
    free(r);
    if (rc != 0) { snprintf(g_pb_msg, sizeof(g_pb_msg), "探针导出失败: %s", dir); return; }
    probe_replay_load_dir(dir);
    snprintf(g_pb_msg, sizeof(g_pb_msg), "已导出并载入: %s\\*.npy + meta.json (git %s)", dir, em3d_git_hash());
}

static void probe_replay_pick() {
    char fn[MAX_PATH] = {0};
    OPENFILENAMEA ofn = {};
    ofn.lStructSize = sizeof(ofn); ofn.hwndOwner = g_hw;
    ofn.lpstrFilter = "EM3D 探针 (*.npy)\0*.npy\0All (*.*)\0*.*\0";
    ofn.lpstrFile = fn; ofn.nMaxFile = MAX_PATH;
    ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (!GetOpenFileNameA(&ofn)) return;
    char *slash = strrchr(fn, '\\');
    if (!slash) slash = strrchr(fn, '/');
    if (slash) *slash = 0; else snprintf(fn, sizeof(fn), ".");
    probe_replay_load_dir(fn);
}

static const Em3dNpyArray *pb_get(int i, Em3dNpyType t) {
    return (g_pb[i].data && g_pb[i].dtype == t) ? &g_pb[i] : nullptr;
}


/* P5 定点与实现: 位宽表 + 时隙复杂度/时延预算 (fxb_budget, 同 em3d_cli fx-table) + bit-true FFT 字长-SQNR 曲线 */
/* 统一图表原理说明卡片: 每个图表清晰阐明【图意】与【物理/算法成因】 */

static void draw_fx_budget_section(void) {
    ImGui::TextColored(ImVec4(0.45f, 0.90f, 1.0f, 1.0f), "3) P9 RTL bit-true 模块位宽表 / 复杂度与时延预算 / FFT 字长-SQNR");
    static int s_prb = 273, s_lay = 2, s_iter = 8; static float s_clk = 500.0f;
    ImGui::SetNextItemWidth(S(110.0f)); ImGui::SliderInt("PRB##fxb", &s_prb, 6, 273); ImGui::SameLine();
    ImGui::SetNextItemWidth(S(80.0f)); ImGui::SliderInt("层数##fxb", &s_lay, 1, 4); ImGui::SameLine();
    ImGui::SetNextItemWidth(S(80.0f)); ImGui::SliderInt("LDPC 迭代##fxb", &s_iter, 1, 25); ImGui::SameLine();
    ImGui::SetNextItemWidth(S(110.0f)); ImGui::SliderFloat("时钟##fxb", &s_clk, 100.0f, 1500.0f, "%.0f MHz");
    FxbBudget b[16];
    const int n = fxb_budget(s_prb, (int)(g_nrcfg.scs_khz + 0.5), s_lay, s_iter, s_clk, b, 16);
    if (n > 0 && ImGui::BeginTable("##FxbTbl", 8, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("模块"); ImGui::TableSetupColumn("输入"); ImGui::TableSetupColumn("内部"); ImGui::TableSetupColumn("输出");
        ImGui::TableSetupColumn("次/时隙"); ImGui::TableSetupColumn("乘法/时隙"); ImGui::TableSetupColumn("时延 (周期)"); ImGui::TableSetupColumn("时钟占用");
        ImGui::TableHeadersRow();
        for (int i = 0; i < n; i++) {
            const FxbModuleInfo *m = fxb_module_info(i);
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(m->name);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s\n%s", m->rationale, m->latency_note);
            ImGui::TableSetColumnIndex(1); ImGui::TextUnformatted(m->fmt_in);
            ImGui::TableSetColumnIndex(2); ImGui::TextWrapped("%s", m->fmt_internal);
            ImGui::TableSetColumnIndex(3); ImGui::TextUnformatted(m->fmt_out);
            ImGui::TableSetColumnIndex(4); ImGui::Text("%.0f", b[i].calls);
            ImGui::TableSetColumnIndex(5); ImGui::Text("%.3g", b[i].mults);
            ImGui::TableSetColumnIndex(6); ImGui::Text("%.0f", b[i].latency_cycles);
            ImGui::TableSetColumnIndex(7);
            if (b[i].util > 1.0) ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f), "%.2f (需 %d 路并行)", b[i].util, (int)ceil(b[i].util));
            else ImGui::Text("%.2f", b[i].util);
        }
        ImGui::EndTable();
    }
    help_tip("一个时隙内各模块的调用次数、运算量与单路实现的时钟占用 (> 1 表示需要并行); 悬停模块名看位宽理由与时延结构假设。同 em3d_cli fx-table; 向量用 em3d_cli fx-vectors 导出");
    static std::vector<float> s_w, s_sq;
    if (s_w.empty()) {
        for (int w = 8; w <= 20; w++) {
            const int N = 256;
            int32_t re[N], im[N]; double fr[N], fi[N], a[2 * N], q[2 * N];
            Em3dRng g = { 1234 };
            FxFmt f = fx_fmt(w, w - 1, 1, FX_CONV, FX_SAT);
            for (int i = 0; i < N; i++) {
                double u, v; em3d_rng_gauss2(&g, &u, &v);
                re[i] = (int32_t)fx_from_double(0.25 * u, &f, NULL); im[i] = (int32_t)fx_from_double(0.25 * v, &f, NULL);
                fr[i] = fx_to_double(re[i], &f); fi[i] = fx_to_double(im[i], &f);
            }
            fxb_fft(re, im, N, w, 16, 0);
            nr_fft_pow2(fr, fi, N, 0);
            for (int i = 0; i < N; i++) { a[2 * i] = fr[i] / N; a[2 * i + 1] = fi[i] / N; q[2 * i] = fx_to_double(re[i], &f); q[2 * i + 1] = fx_to_double(im[i], &f); }
            s_w.push_back((float)w); s_sq.push_back((float)fx_sqnr_db(a, q, 2 * N));
        }
    }
    if (ImPlot::BeginPlot("bit-true 256 点 FFT: SQNR vs 数据字长 (旋转因子 16 位)", ImVec2(-1, S(170.0f)))) {
        ImPlot::SetupAxes("数据位宽 (bit)", "SQNR (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::PlotLine("SQNR", s_w.data(), s_sq.data(), (int)s_w.size());
        ImPlot::EndPlot();
    }
                    draw_chart_note(
                        "量化 bit-true 256 点基-2 FFT 输出信噪量化比 (SQNR) 随数据位宽 (8~16 bit) 增长的规律。",
                        "定点蝶形运算每增加 1 bit 数据位宽，量化底噪降低约 6.02 dB；若位宽过窄，8 级蝶形舍入误差累积会显著劣化高频子载波 EVM。");
    ImGui::TextDisabled("约 6 dB/bit; 每级 1/2 缩放使总增益 1/N, 随机输入 rms 0.25 时 16 位约 60 dB。全链路定点档的 BLER 损耗用 em3d_cli fx-loss。");
}

/* 发射机数字前端 (nr_rf): 记忆多项式 PA + ILA DPD / 相噪模板 / 频率相关 IQ / DC / SFO; 嵌在左栏 "4. 射频损伤" 面板里, 同 em3d_cli rf-chain */

static void draw_probe_replay() {
    ImGui::TextDisabled("导出当前主链路 CE / 均衡 / LLR 探针为 .npy，或加载历史 .npy 做定点/浮点黄金比对");
    if (ImGui::Button("导出当前链路探针并回放")) probe_export_current();
    help_tip("用当前全部参数 (含随机种子) 重跑 1 个 TB, 把信道估计、均衡输出、LLR 写成 .npy + meta.json; "
             "Python 用 numpy.load 读取, 与 em3d_cli nr-sweep --dump 的目录格式相同");
    ImGui::SameLine();
    if (ImGui::Button("加载探针目录回放...")) probe_replay_pick();
    help_tip("选择探针目录中任意一个 .npy 文件, 载入同目录下的全部探针");
    if (g_pb_msg[0]) ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.55f, 1.0f), "%s", g_pb_msg);
    if (!g_pb_loaded) return;

    const Em3dNpyArray *ht = pb_get(0, EM3D_NPY_C64), *he = pb_get(1, EM3D_NPY_C64);
    const Em3dNpyArray *xt = pb_get(2, EM3D_NPY_C64), *sh = pb_get(3, EM3D_NPY_C64);
    const Em3dNpyArray *ld = pb_get(5, EM3D_NPY_F32);
    const Em3dNpyArray *tb = pb_get(6, EM3D_NPY_U8);
    /* 由探针重算的指标, 与 meta.json / 主仿真里的统计口径一致 */
    if (ht && he && ht->count == he->count) {
        const float *a = (const float *)ht->data, *b = (const float *)he->data;
        double e = 0, t = 0;
        for (size_t i = 0; i < he->count; i++) {
            double dr = b[2 * i] - a[2 * i], di = b[2 * i + 1] - a[2 * i + 1];
            e += dr * dr + di * di; t += (double)a[2 * i] * a[2 * i] + (double)a[2 * i + 1] * a[2 * i + 1];
        }
        ImGui::Text("CE NMSE (由 ce.h_est / ce.h_true 重算) = %.2f dB", t > 0 ? 10.0 * log10(std::max(e / t, 1e-12)) : 0.0);
    }
    if (ld && tb && ld->count == tb->count) {
        const float *l = (const float *)ld->data; const uint8_t *bt = (const uint8_t *)tb->data;
        size_t ne = 0;
        for (size_t i = 0; i < ld->count; i++) ne += ((l[i] < 0.0f) != (bt[i] == 1));
        ImGui::SameLine();
        ImGui::Text("| 译码前硬判决误比特率 = %.4f (%zu / %zu)", (double)ne / (double)std::max<size_t>(1, ld->count), ne, ld->count);
    }
    float h = S(200.0f);
    if (ImGui::BeginTable("##pb_tbl", 3, ImGuiTableFlags_SizingStretchSame)) {
        ImGui::TableNextColumn();
        if (ht && he && ht->ndim == 3 && ImPlot::BeginPlot("|H(k)| 估计 vs 真值 (Rx0, 层0)", ImVec2(-1, h))) {
            ImPlot::SetupAxes("子载波 k", "|H|");
            int n_sc = he->shape[0], stride = he->shape[1] * he->shape[2];
            std::vector<float> xs(n_sc), mt(n_sc), me(n_sc);
            const float *a = (const float *)ht->data, *b = (const float *)he->data;
            for (int k = 0; k < n_sc; k++) {
                xs[k] = (float)k;
                mt[k] = hypotf(a[2 * k * stride], a[2 * k * stride + 1]);
                me[k] = hypotf(b[2 * k * stride], b[2 * k * stride + 1]);
            }
            ImPlot::PlotLine("真值", xs.data(), mt.data(), n_sc);
            ImPlot::PlotLine("估计", xs.data(), me.data(), n_sc);
            ImPlot::EndPlot();
        }
                    draw_chart_note(
                        "对比离线回放 .npy 探针中信道估计与真值的幅度曲线，用于 RTL 与 C 黄金模型逐点核对。",
                        "若 RTL 估计曲线相对 C 模型出现明显偏离，通常源于定点缩放移位、导频索引对齐或复数共轭符号错误。");
        ImGui::TableNextColumn();
        if (sh && sh->ndim == 2 && ImPlot::BeginPlot("均衡输出星座 (层0)", ImVec2(-1, h), ImPlotFlags_Equal)) {
            ImPlot::SetupAxes("I", "Q");
            int n = std::min(sh->shape[0], 4096), nl = sh->shape[1];
            std::vector<float> si(n), sq(n), ti(n), tq(n);
            const float *a = (const float *)sh->data, *b = xt ? (const float *)xt->data : nullptr;
            for (int i = 0; i < n; i++) {
                si[i] = a[2 * i * nl]; sq[i] = a[2 * i * nl + 1];
                if (b) { ti[i] = b[2 * i * nl]; tq[i] = b[2 * i * nl + 1]; }
            }
            ImPlot::PlotScatter("s_hat", si.data(), sq.data(), n);
            if (b) ImPlot::PlotScatter("发端星座点", ti.data(), tq.data(), n);
            ImPlot::EndPlot();
        }
                    draw_chart_note(
                        "展示离线回放 .npy 探针的均衡输出星座点分布，检验定点 MIMO 均衡器是否引入相位或幅度畸变。",
                        "硬件矩阵求逆/Cholesky 溢出或块浮点指数对齐错误会直接表现为星座点整体缩放异常或旋转发散。");
        ImGui::TableNextColumn();
        if (ld && ImPlot::BeginPlot("解扰后 LLR 分布", ImVec2(-1, h))) {
            ImPlot::SetupAxes("LLR", "计数", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::PlotHistogram("llr.descr", (const float *)ld->data, (int)ld->count, 60);
            ImPlot::EndPlot();
        }
                    draw_chart_note(
                        "展示 .npy 探针解扰后的软比特 LLR 分布，用于核对软解调位宽与饱和截断行为。",
                        "LLR 符号决定硬判决 0/1，幅度决定译码置信度；若两端出现大量尖峰堆积说明定点 LLR 发生严重饱和截断。");
        ImGui::EndTable();
    }
}

/* #22: 3GPP 术语/条款悬停提示 */


static void draw_ic_fxp_unified_body() {
    ImGui::TextColored(ImVec4(0.95f, 0.78f, 0.30f, 1.0f),
                       "1) 实时浮点 vs 定点 (ADC=%d-bit / LLR=%d-bit) 量化误差与实现损失扫频",
                       g_nrcfg.adc_bits, g_nrcfg.ldpc_q_bits);
    ImGui::Checkbox("随主仿真自动同步对比", &g_fx_auto_sync);
    ImGui::SameLine();
    if (ImGui::Button("立即重算浮点 vs 定点差分") || (g_fx_auto_sync && g_nr_ok && g_fx_sync_gen != g_nr_gen && !g_nr_busy)) {
        run_float_vs_fixed_diff();
    }
    if (g_has_fx_diff) {
        if (ImGui::BeginTable("##FxDiffTbl", 4, ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
            ImGui::TableSetupColumn("指标"); ImGui::TableSetupColumn("浮点基准");
            ImGui::TableSetupColumn("硬件定点 (Q6+S8.3)"); ImGui::TableSetupColumn("实现损耗 Δ");
            ImGui::TableHeadersRow();
            auto row = [](const char *k, const char *a, const char *b, const char *d) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0); ImGui::TextUnformatted(k);
                ImGui::TableSetColumnIndex(1); ImGui::TextUnformatted(a);
                ImGui::TableSetColumnIndex(2); ImGui::TextUnformatted(b);
                ImGui::TableSetColumnIndex(3); ImGui::TextUnformatted(d);
            };
            char b1[32], b2[32], b3[32];
            snprintf(b1, 32, "%.2f dB", g_fx_ref_float.post_sinr_db);
            snprintf(b2, 32, "%.2f dB", g_fx_ref_fixed.post_sinr_db);
            snprintf(b3, 32, "%+.2f dB", g_fx_ref_fixed.post_sinr_db - g_fx_ref_float.post_sinr_db);
            row("后均衡 SINR", b1, b2, b3);
            snprintf(b1, 32, "%.2f%%", g_fx_ref_float.evm_pct);
            snprintf(b2, 32, "%.2f%%", g_fx_ref_fixed.evm_pct);
            snprintf(b3, 32, "%+.2f%%", g_fx_ref_fixed.evm_pct - g_fx_ref_float.evm_pct);
            row("星座 EVM", b1, b2, b3);
            snprintf(b1, 32, "%.2f%%", g_fx_ref_float.llr_clip_pct);
            snprintf(b2, 32, "%.2f%%", g_fx_ref_fixed.llr_clip_pct);
            snprintf(b3, 32, "%+.2f%%", g_fx_ref_fixed.llr_clip_pct - g_fx_ref_float.llr_clip_pct);
            row("LLR 截断率", b1, b2, b3);
            snprintf(b1, 32, "%.2f", g_fx_ref_float.bler);
            snprintf(b2, 32, "%.2f", g_fx_ref_fixed.bler);
            snprintf(b3, 32, "%+.2f", g_fx_ref_fixed.bler - g_fx_ref_float.bler);
            row("BLER", b1, b2, b3);
            ImGui::EndTable();
        }
    }
    ImGui::Separator();
    ImGui::SetNextItemWidth(S(110.0f)); ImGui::SliderInt("ADC位宽##fxp", &g_fxp_adc_b, 4, 12); ImGui::SameLine();
    ImGui::SetNextItemWidth(S(110.0f)); ImGui::SliderInt("LLR位宽##fxp", &g_fxp_llr_b, 4, 8); ImGui::SameLine();
    if (ImGui::Button("运行浮点 vs 定点实现损失扫频 (SNR)")) {
        nr_sweep_fxp_loss(&g_nrcfg, g_has_probe ? &g_probe : nullptr, g_fxp_adc_b, g_fxp_llr_b, &g_fxp_sweep);
    }
    if (g_fxp_sweep.valid) {
        ImGui::TextColored(ImVec4(0.98f, 0.78f, 0.30f, 1.0f),
            "实测定点实现损失 (Implementation Loss @ BLER=0.1, ADC %db / LLR %db): %.2f dB",
            g_fxp_sweep.adc_bits, g_fxp_sweep.llr_bits, g_fxp_sweep.impl_loss_db);
        if (ImPlot::BeginPlot("##FxpLossPlot", ImVec2(-1, S(180.0f)))) {
            ImPlot::SetupAxes("SNR (dB)", "BLER");
            ImPlot::SetupAxisLimits(ImAxis_Y1, -0.05, 1.05);
            ImPlot::PlotLine("浮点参考 (Float64)", g_fxp_sweep.snr_db, g_fxp_sweep.bler_float, NR_SWEEP_PTS);
            ImPlot::PlotLine("芯片定点 (ADC+RAWCE+LLR)", g_fxp_sweep.snr_db, g_fxp_sweep.bler_fixed, NR_SWEEP_PTS);
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "对比 64 位浮点黄金基准与指定 ADC/LLR 定点位宽的 BLER 曲线，两线在 BLER=0.1 处的水平间距即为芯片实现损失 (dB)。",
            "位宽过窄会同时引入 ADC 量化底噪 (SQNR≈6.02B+1.76 dB) 与 LLR 饱和截断误差；工程目标是将实现损失控制在 0.2~0.5 dB 内。");
    }
    ImGui::Separator();
    ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "2) CTP-MIMO 逐 RB 块浮点指数追踪 (shift_r 偶数右移 & n_exp_hw)");
    int nrb = std::min(24, std::max(1, g_nr.n_rb_vis));
    float rbx[24], shf[24], exph[24];
    for (int i = 0; i < nrb; i++) { rbx[i] = (float)i; shf[i] = (float)g_nr.ctp_rb_shift_r[i]; exph[i] = (float)g_nr.ctp_rb_exp_hw[i]; }
    if (ImPlot::BeginPlot("##CtpExp", ImVec2(-1, S(160.0f)))) {
        ImPlot::SetupAxes("PRB 索引", "位移/指数");
        ImPlot::PlotStairs("shift_r (偶数右移)", rbx, shf, nrb);
        ImPlot::PlotStairs("n_exp_hw (公共指数)", rbx, exph, nrb);
        ImPlot::EndPlot();
    }
    draw_chart_note(
        "展示每个 RB 噪声协方差矩阵 R_nn 的硬件块浮点公共指数 n_exp_hw 与 Cholesky 开方所需的偶数右移位 shift_r。",
        "芯片定点 Cholesky 分解需保证输入位宽对齐且平方根指数为偶数，防止深衰落 RB 下溢或强干扰 RB 溢出。");
    ImGui::Separator();
    draw_fx_budget_section();
    ImGui::Separator();
    draw_anim_module_section("M12");
}

static void draw_ic_ppa_vec_body() {
    NrHwPpa ppa;
    nr_estimate_hw_ppa(&g_nrcfg, &g_nr, &ppa);
    ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "1) 实时基带 ASIC PPA 架构级估算 (详细门级面积/时序见 Yosys/OpenSTA 综合报告):");
    ImGui::TextWrapped("%s", ppa.summary);
    ImGui::TextDisabled("每时隙 MAC=%lld | 比较器=%lld | SRAM明细: HARQ=%.1f KB, 译码=%.1f KB, FFT/CE=%.1f KB",
                        ppa.mac_per_slot, ppa.cmp_per_slot,
                        ppa.sram_kb_harq, ppa.sram_kb_dec, ppa.sram_kb_fft_ce);
    static const char *mod_lbl[5] = { "FFT", "CE", "NE+Chol", "MIMO", "Decoder" };
    double mod_gops[5] = { ppa.gops_fft, ppa.gops_ce, ppa.gops_ne_chol, ppa.gops_mimo, ppa.gops_dec };
    if (ImPlot::BeginPlot("##PpaGops", ImVec2(-1, S(165.0f)), ImPlotFlags_NoLegend)) {
        ImPlot::SetupAxes("硬件模块", "算力 (GOPS)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisTicks(ImAxis_X1, 0, 4, 5, mod_lbl);
        ImPlot::PlotBars("GOPS", mod_gops, 5, 0.55);
        ImPlot::EndPlot();
    }
    draw_chart_note(
        "按当前制式、MIMO 维度与检测/译码算法拆解 5 大基带硬件核的实时算力需求（十亿次运算/秒 GOPS）。",
        "4×4 高阶 QAM 下，MIMO 树搜索 (RML/MLD) 与 LDPC/Turbo 多轮迭代译码占据绝大部分算力与片上 SRAM；商用芯片通过分层 OMS 与 RB 级共享 Cholesky 压低功耗。");
    ImGui::Separator();
    ImGui::TextColored(ImVec4(0.98f, 0.80f, 0.32f, 1.0f), "2) Verilog / SystemVerilog RTL 黄金测试向量导出 (.hex)");
    if (ImGui::Button("导出 Verilog/SV 测试向量 (.hex)")) {
        if (nr_export_rtl_vectors(&g_nrcfg, &g_nr, ".") == 0)
            snprintf(g_rtl_msg, sizeof(g_rtl_msg), "√ 已导出 rtl_adc_in.hex / rtl_dmrs_est.hex / rtl_llr_out.hex / rtl_manifest.txt");
        else
            snprintf(g_rtl_msg, sizeof(g_rtl_msg), "× 导出失败");
    }
    if (g_rtl_msg[0]) ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.72f, 1.0f), "%s", g_rtl_msg);
    ImGui::Separator();
    ImGui::TextColored(ImVec4(0.45f, 0.90f, 1.0f, 1.0f), "3) 链路内部探针导出与 .npy 黄金参考向量回放");
    draw_probe_replay();
}

static void draw_ic_rtl_workspace() {
    ImGui::BeginChild("##IcRtlRoot", ImVec2(-1, -1), true);
    if (ImGui::BeginTabBar("##IcRtlTabs")) {
        ImGuiTabItemFlags f0 = (g_ic_rtl_tab_req == 0) ? ImGuiTabItemFlags_SetSelected : 0;
        ImGuiTabItemFlags f1 = (g_ic_rtl_tab_req == 1) ? ImGuiTabItemFlags_SetSelected : 0;
        ImGuiTabItemFlags f2 = (g_ic_rtl_tab_req == 2) ? ImGuiTabItemFlags_SetSelected : 0;
        g_ic_rtl_tab_req = -1;

        if (ImGui::BeginTabItem("单子载波全链路矩阵审计", nullptr, f0)) {
            draw_sc_probe_workspace();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("定点量化与实现损失 (bit-true)", nullptr, f1)) {
            ImGui::BeginChild("##IcFxpBody", ImVec2(-1, -1), false);
            draw_ic_fxp_unified_body();
            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("ASIC PPA 与验证向量 (.hex / .npy)", nullptr, f2)) {
            ImGui::BeginChild("##IcPpaBody", ImVec2(-1, -1), false);
            draw_ic_ppa_vec_body();
            ImGui::EndChild();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    ImGui::EndChild();
}

#endif /* EM3D_WS_IC_RTL_HPP */
