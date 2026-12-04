/* teaching_panels.hpp — 24 项 5G NR + 3D 电磁教学可视化与交互实验组件 (单屏一体化接入) */
#ifndef EM3D_TEACHING_PANELS_HPP
#define EM3D_TEACHING_PANELS_HPP

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <algorithm>
#include <vector>
#include "em3d/npy.h"
#include "em3d/nr_grid.h"
#include "em3d/nr_rx.h"
#include "em3d/edu.h"
#include "em3d/algo.h"
#include "em3d/trace.h"
#include <string>

/* 教学全局状态 */
static int           g_sel_path_idx    = -1;     /* #1: 3D射线 <-> CIR抽头双向高亮 */
static bool          g_ue_anim_play    = false;  /* #2: UE轨迹动画回放 */
static float         g_ue_anim_t       = 0.0f;
static float         g_ue_anim_accum   = 0.0f;
static bool          g_has_ghost       = false;  /* #4: 传播机制 A/B 虚影对比 */
static float         g_ghost_h_mag[128]= {0};
static bool          g_show_const_grid = true;   /* #8: 星座判决网格+Gray标签+RML半径 */
static bool          g_show_teach_lab  = false;  /* 综合教学实验抽屉 (#5/#7/#9/#10/#11/#12/#13/#15/#16/#17) */
static bool          g_has_snap_a      = false;  /* #18: 快照 A/B 锁定对比 */
static NrResult      g_snap_a          = {};
static bool          g_has_fx_diff     = false;  /* #12: 浮点 vs 定点并行差分 */
static bool          g_fx_auto_sync    = true;   /* 随主仿真变化自动同步浮点vs定点差分 */
static uint32_t      g_fx_sync_gen     = 0;
static uint32_t      g_sweep_sync_gen  = 0;
static NrResult      g_fx_ref_float    = {};
static NrResult      g_fx_ref_fixed    = {};
static bool          g_ldpc_play       = false;  /* #14: LDPC 逐次迭代单步播放 */
static int           g_ldpc_step       = 1;
static float         g_ldpc_timer      = 0.0f;
static bool          g_quiz_mask       = false;  /* #23: 手算核对遮罩 */
static bool          g_quiz_reveal_l   = false;
static bool          g_quiz_reveal_s   = false;
static char          g_term_search[64] = "";     /* #24: 全局术语/公式检索 */
static char          g_export_msg[128] = "";     /* #21: 计算书导出反馈 */
static NrFxpSweepResult g_fxp_sweep = {};
static int           g_fxp_adc_b = 6, g_fxp_llr_b = 5;
static char          g_rtl_msg[160] = "";
static int           g_preset_idx      = 0;      /* #19: 6大经典教学场景预设 */

/* #17: 异步 SNR 扫频状态 */
static NrSweepResult g_sweep           = {};
static volatile int  g_sweep_busy      = 0;
static HANDLE        g_sweep_th        = nullptr;

struct SweepJob {
    NrCfg    cfg;
    PathList pl;
};

static DWORD WINAPI sweep_worker(LPVOID p) {
    SweepJob *j = (SweepJob *)p;
    NrSweepResult tmp;
    nr_sweep_snr(&j->cfg, j->pl.n > 0 ? &j->pl : nullptr, &tmp);
    g_sweep = tmp;
    g_sweep_sync_gen = g_nr_gen;
    g_sweep_busy = 0;
    free(j);
    return 0;
}

static void start_sweep_async() {
    if (g_sweep_busy) return;
    SweepJob *j = (SweepJob *)calloc(1, sizeof(SweepJob));
    if (!j) return;
    j->cfg = g_nrcfg;
    if (g_has_probe && g_probe.n > 0) j->pl = g_probe;
    g_sweep_busy = 1;
    if (g_sweep_th) { CloseHandle(g_sweep_th); g_sweep_th = nullptr; }
    g_sweep_th = CreateThread(nullptr, 0, sweep_worker, j, 0, nullptr);
    if (!g_sweep_th) { g_sweep_busy = 0; free(j); }
}

static void help_tip(const char *desc);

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
static void draw_chart_note(const char *meaning, const char *cause) {
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.07f, 0.11f, 0.18f, 0.90f));
    ImGui::BeginChild(ImGui::GetID(meaning), ImVec2(-1, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::TextColored(ImVec4(0.35f, 0.88f, 0.96f, 1.0f), "[图意]");
    ImGui::SameLine(); ImGui::TextWrapped("%s", meaning);
    ImGui::TextColored(ImVec4(0.96f, 0.76f, 0.32f, 1.0f), "[成因]");
    ImGui::SameLine(); ImGui::TextWrapped("%s", cause);
    ImGui::EndChild();
    ImGui::PopStyleColor();
}

static void draw_fx_budget_section(void) {
    if (!ImGui::CollapsingHeader("bit-true 模块位宽表 / 复杂度与时延预算 / FFT 字长-SQNR (P9 RTL 黄金模型)")) return;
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
    ImGui::TextDisabled("约 6 dB/bit; 每级 1/2 缩放使总增益 1/N, 随机输入 rms 0.25 时 16 位约 60 dB。全链路定点档的 BLER 损耗用 em3d_cli fx-loss。");
}

/* 发射机数字前端 (nr_rf): 记忆多项式 PA + ILA DPD / 相噪模板 / 频率相关 IQ / DC / SFO; 嵌在左栏 "4. 射频损伤" 面板里, 同 em3d_cli rf-chain */
static void draw_rf_frontend_lab(void) {
    static NrRfChainCfg s_c = [] { NrRfChainCfg c; nr_rf_chain_default(&c); c.dpd_iter = 2; return c; }();
    static NrRfChainResult s_r0, s_r1;
    static bool s_ok = false, s_dirty = true;
    static std::vector<float> s_f, s_p0, s_p1, s_bo, s_evm0, s_evm1, s_aclr0, s_aclr1;

    float avail_w = ImGui::GetContentRegionAvail().x;
    float avail_h = std::max(S(460.0f), ImGui::GetContentRegionAvail().y - S(8.0f));
    float left_w  = clampf(avail_w * 0.27f, S(275.0f), S(350.0f));

    /* 左栏: 射频前端与 DFE 参数控制区 */
    ImGui::BeginChild("##RfParamCol", ImVec2(left_w, avail_h), true);
    ImGui::TextColored(ImVec4(0.98f, 0.82f, 0.32f, 1.0f), "射频前端参数 (记忆多项式 PA + ILA DPD)");
    ImGui::Separator();
    bool chg = false;
    float bo = (float)s_c.backoff_db;
    if (ImGui::SliderFloat("PA 回退 IBO##rf", &bo, 4.0f, 20.0f, "%.1f dB")) { s_c.backoff_db = bo; chg = true; }
    help_tip("Ding 2004 记忆多项式 PA (1/3/5 阶 x 3 抽头); OFDM PAPR 约 9~10 dB, 回退低于 PAPR 时将进入压缩区");
    static const char *pn_it[4] = { "无相噪", "3.5 GHz LO", "28 GHz LO", "自由振荡" };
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
    bool sweep = ImGui::Button("运行 PA 回退扫描 (6~16 dB)##rf", ImVec2(-1, 0));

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
    ImGui::Separator();
    ImGui::TextColored(ImVec4(0.35f, 0.90f, 1.0f, 1.0f), "当前实测射频 KPI");
    if (s_ok) {
        ImGui::Text("EVM: %.2f%% -> DPD %.2f%%", s_r0.evm_pct, s_r1.evm_pct);
        ImGui::Text("ACLR L/R: %.1f/%.1f dB", s_r0.aclr_lo_db, s_r0.aclr_hi_db);
        ImGui::Text("DPD ACLR: %.1f/%.1f dB", s_r1.aclr_lo_db, s_r1.aclr_hi_db);
        ImGui::TextDisabled("PAPR: %.1f dB | 限幅: %.2f%%", s_r0.papr_db, s_r1.clip_pct);
        ImGui::TextDisabled("PN RMS: %.2f° | IRR: %.1f dB", s_r0.pn_rms_deg, std::isfinite(s_r0.irr_db) ? s_r0.irr_db : 999.0);
        ImGui::TextDisabled("DC 估计: %.4f | SFO: %.2f ppm", s_r0.dc_est_re, s_r0.sfo_est_ppm);
        if (s_c.sfo_comp) ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.68f, 1.0f), "补偿后 EVM: %.2f%% / %.2f%%", s_r0.evm_comp_pct, s_r1.evm_comp_pct);
    }
    ImGui::EndChild();

    ImGui::SameLine();

    /* 右栏: 宽屏图表展示区 (每图附原理与成因卡片) */
    ImGui::BeginChild("##RfChartCol", ImVec2(-1, avail_h), true);
    if (!s_ok) {
        ImGui::TextColored(ImVec4(1, 0.4f, 0.4f, 1), "rf-chain 运行失败");
    } else {
        float ph_h = s_bo.empty() ? std::max(S(240.0f), avail_h * 0.62f) : std::max(S(175.0f), avail_h * 0.38f);
        if (ImPlot::BeginPlot("发射机 Welch 功率谱密度 PSD (无 DPD vs ILA DPD)##rfpsd", ImVec2(-1, ph_h))) {
            ImPlot::SetupAxes("归一化频率 f / fs", "PSD (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::PlotLine("无 DPD (原始 PA 输出)", s_f.data(), s_p0.data(), 512);
            ImPlot::PlotLine("ILA DPD (数字预失真线性化)", s_f.data(), s_p1.data(), 512);
            ImPlot::EndPlot();
        }
        draw_chart_note(
            "横轴为相对采样率归一化频率，中心平坦区为 OFDM 占用带宽，两侧跌落区为邻道保护带；蓝/橙线分别对应关闭与开启数字预失真 (DPD)。",
            "OFDM 多子载波叠加导致 9~10 dB 高峰均比 (PAPR)，峰值推入功放非线性压缩区后产生 3/5 阶交调分量，引起带外频谱再生 (肩部抬升、ACLR 恶化)；ILA DPD 通过反向预畸变抵消功放非线性，压低带外肩部 10~20 dB。"
        );
        ImGui::Spacing();
        if (!s_bo.empty()) {
            if (ImPlot::BeginPlot("EVM (%) 与 ACLR (dB) 随 PA 回退 (IBO) 扫描曲线##rfbo", ImVec2(-1, std::max(S(170.0f), avail_h * 0.34f)))) {
                ImPlot::SetupAxes("PA 输入回退 IBO (dB)", "EVM (%)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                ImPlot::SetupAxis(ImAxis_Y2, "ACLR (dB)", ImPlotAxisFlags_AuxDefault | ImPlotAxisFlags_AutoFit);
                ImPlot::PlotLine("EVM 无DPD", s_bo.data(), s_evm0.data(), (int)s_bo.size());
                ImPlot::PlotLine("EVM ILA DPD", s_bo.data(), s_evm1.data(), (int)s_bo.size());
                ImPlot::SetAxes(ImAxis_X1, ImAxis_Y2);
                ImPlot::PlotLine("ACLR 无DPD", s_bo.data(), s_aclr0.data(), (int)s_bo.size());
                ImPlot::PlotLine("ACLR ILA DPD", s_bo.data(), s_aclr1.data(), (int)s_bo.size());
                ImPlot::EndPlot();
            }
            draw_chart_note(
                "左纵轴显示带内调制误差 EVM（越低越好），右纵轴显示邻道泄漏比 ACLR（越高越好），横轴为功放输入功率回退量 IBO。",
                "增大 IBO 可让功放远离饱和点、显著改善 EVM 与 ACLR，但代价是功放直流效率急剧下降；开启 DPD 可在低 3~4 dB 回退下满足同等 3GPP ACLR/EVM 指标，大幅降低基站射频功耗。"
            );
        } else {
            ImGui::TextDisabled("提示: 点击左侧「运行 PA 回退扫描 (6~16 dB)」可绘制 EVM/ACLR 随回退折中曲线。");
        }
    }
    ImGui::EndChild();
}

/* 系统级 (nr_sls): 19/7 站 wrap-around + RSRP 关联 + 几何 SINR + RR/PF/MaxCI 调度 + EESM/OLLA; 同 em3d_cli sls.
   嵌在左栏 "4. 射频损伤 / 3D邻区基站" 面板, 是单小区 "多站SINR CDF" 视图的系统级延伸 */
static void sls_cdf(const double *v, int n, std::vector<float> &x, std::vector<float> &y) {
    std::vector<double> t(v, v + n);
    std::sort(t.begin(), t.end());
    x.resize(n); y.resize(n);
    for (int i = 0; i < n; i++) { x[i] = (float)t[i]; y[i] = (float)(i + 1) / (float)n; }
}
static void draw_sls_lab(void) {
    static NrSlsCfg s_c = [] { NrSlsCfg c; nr_sls_default(&c); c.n_rings = 1; c.ue_per_cell = 6; c.n_tti = 200; return c; }();
    static std::vector<float> s_gx, s_gy, s_tx[3], s_ty[3], s_ux, s_uy, s_us, s_sx, s_sy, s_tilt, s_te, s_tm;
    static double s_sum[3][4];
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
            s_sum[0][0] = r.sinr_p5; s_sum[0][1] = r.sinr_p50; s_sum[0][2] = r.sinr_p95;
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
            s_sum[0][0] = r.sinr_p5; s_sum[0][1] = r.sinr_p50; s_sum[0][2] = r.sinr_p95;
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
        ImGui::Text("5%% 边缘: %.1f dB | 50%%: %.1f dB | 95%%: %.1f dB", s_sum[0][0], s_sum[0][1], s_sum[0][2]);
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
    ImGui::EndChild();

    ImGui::SameLine();

    /* 右栏: 2x2 宽屏系统级图表区 (每图配独立原理与成因说明) */
    ImGui::BeginChild("##SlsChartCol", ImVec2(-1, avail_h), true);
    ImGui::Columns(2, "##Sls2x2", false);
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

    ImGui::NextColumn();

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

    ImGui::NextColumn();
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

    ImGui::NextColumn();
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
    ImGui::Columns(1);
    ImGui::EndChild();
}

static void draw_probe_replay() {
    if (!ImGui::CollapsingHeader("探针导出与回放 (CE / 均衡 / LLR, .npy)")) return;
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
        ImGui::TableNextColumn();
        if (ld && ImPlot::BeginPlot("解扰后 LLR 分布", ImVec2(-1, h))) {
            ImPlot::SetupAxes("LLR", "计数", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
            ImPlot::PlotHistogram("llr.descr", (const float *)ld->data, (int)ld->count, 60);
            ImPlot::EndPlot();
        }
        ImGui::EndTable();
    }
}

/* #22: 3GPP 术语/条款悬停提示 */
static void help_tip(const char *desc) {
    if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(340.0f);
        ImGui::TextUnformatted(desc);
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
}

/* #4: 保存传播机制切换前的 |H(f)| 虚影 */
static void capture_ghost_h() {
    int n = std::min(128, g_nr.n_sc_vis);
    if (n > 0) {
        memcpy(g_ghost_h_mag, g_nr.h_true_mag, (size_t)n * sizeof(float));
        g_has_ghost = true;
    }
}

/* #12: 浮点 vs 定点同信道并行差分 */
static void run_float_vs_fixed_diff() {
    NrCfg cf = g_nrcfg;
    cf.rawce_fixed = 0; cf.llr_s8_3 = 0; cf.ldpc_q_bits = 0;
    nr_run_avg(&cf, (g_has_probe && g_probe.n > 0) ? &g_probe : nullptr, 2, &g_fx_ref_float);
    NrCfg cq = g_nrcfg;
    cq.rawce_fixed = 1; cq.llr_s8_3 = 1; cq.ldpc_q_bits = 6; cq.ldpc_q_frac = 2;
    nr_run_avg(&cq, (g_has_probe && g_probe.n > 0) ? &g_probe : nullptr, 2, &g_fx_ref_fixed);
    g_has_fx_diff = true;
    g_fx_sync_gen = g_nr_gen;
}

/* #19: 6 大经典教学场景预设 */
static void apply_teaching_preset(int idx) {
    g_preset_idx = idx;
    capture_ghost_h();
    if (idx == 1) { /* 强场 LOS 256QAM */
        g_nrcfg.snr_db = 24.0; g_nrcfg.mcs_table = 1; g_nrcfg.mcs = 24;
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 2; g_nrcfg.interf_inr_db = -100.0;
        g_nrcfg.ue_speed_kmh = 5.0; g_nrcfg.cfo_hz = 20.0; g_nrcfg.cfo_comp_en = 1;
        g_nrcfg.remove_tau0 = 1; g_nrcfg.mrc_en = 0; g_nrcfg.adc_bits = 12; g_nrcfg.ldpc_q_bits = 0;
    } else if (idx == 2) { /* 城市 NLOS 多径深衰落 */
        g_nrcfg.snr_db = 12.0; g_nrcfg.mcs_table = 0; g_nrcfg.mcs = 10;
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 2; g_nrcfg.interf_inr_db = -100.0;
        g_nrcfg.ce_mode = NR_CE_LMMSE; g_nrcfg.eq_mode = MIMO_ALG_RML;
        g_nrcfg.ue_speed_kmh = 30.0; g_nrcfg.remove_tau0 = 1; g_nrcfg.mrc_en = 0;
    } else if (idx == 3) { /* 局部 4-RB 强同频色噪干扰 */
        g_nrcfg.snr_db = 16.0; g_nrcfg.mcs_table = 0; g_nrcfg.mcs = 12;
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 2; g_nrcfg.ne_mode = NR_NE_NR_BB;
        g_nrcfg.interf_inr_db = 12.0; g_nrcfg.interf_rb_start = 4; g_nrcfg.interf_rb_count = 4;
        g_nrcfg.mrc_en = 0; g_nrcfg.probe_sc = 53;
    } else if (idx == 4) { /* 高铁 300km/h 大多普勒 */
        g_nrcfg.snr_db = 16.0; g_nrcfg.mcs_table = 0; g_nrcfg.mcs = 12;
        g_nrcfg.ue_speed_kmh = 300.0; g_nrcfg.cfo_hz = 450.0; g_nrcfg.cfo_comp_en = 1;
        g_nrcfg.interf_inr_db = -100.0; g_nrcfg.remove_tau0 = 1;
    } else if (idx == 5) { /* 小区边缘低 SNR HARQ-IR 救活 */
        g_nrcfg.snr_db = 3.5; g_nrcfg.mcs_table = 0; g_nrcfg.mcs = 6;
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 1; g_nrcfg.harq_mode = NR_HARQ_IR; g_nrcfg.max_retx = 4;
        g_nrcfg.interf_inr_db = -100.0; g_nrcfg.remove_tau0 = 1;
    } else if (idx == 6) { /* Q4 定点极限压力 */
        g_nrcfg.snr_db = 14.0; g_nrcfg.mcs_table = 0; g_nrcfg.mcs = 14;
        g_nrcfg.rawce_fixed = 1; g_nrcfg.llr_s8_3 = 1; g_nrcfg.adc_bits = 6;
        g_nrcfg.ldpc_q_bits = 4; g_nrcfg.ldpc_q_frac = 1;
    }
    start_nr();
}

/* #5: AoA 到达角极坐标玫瑰图 + SVD 奇异值 */
static void draw_aoa_rose(float size) {
    ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList *dl = ImGui::GetWindowDrawList();
    ImVec2 c(p.x + size * 0.5f, p.y + size * 0.5f);
    float rad = size * 0.44f;
    dl->AddCircleFilled(c, rad, IM_COL32(16, 22, 32, 230), 32);
    dl->AddCircle(c, rad, IM_COL32(70, 110, 145, 180), 32, 1.0f);
    dl->AddCircle(c, rad * 0.5f, IM_COL32(55, 80, 105, 120), 24, 1.0f);
    dl->AddLine(ImVec2(c.x - rad, c.y), ImVec2(c.x + rad, c.y), IM_COL32(55, 80, 105, 110));
    dl->AddLine(ImVec2(c.x, c.y - rad), ImVec2(c.x, c.y + rad), IM_COL32(55, 80, 105, 110));
    if (g_has_probe && g_probe.n > 0) {
        double pmax = -200.0;
        for (int i = 0; i < g_probe.n; i++) if (g_probe.p[i].amp_db > pmax) pmax = g_probe.p[i].amp_db;
        for (int i = 0; i < g_probe.n; i++) {
            float rel = (float)std::max(0.12, 1.0 + (g_probe.p[i].amp_db - pmax) / 35.0);
            float ang = g_probe.p[i].aoa_az;
            ImVec2 tip(c.x + rad * rel * cosf(ang), c.y - rad * rel * sinf(ang));
            bool sel = (i == g_sel_path_idx);
            ImU32 col = sel ? IM_COL32(255, 220, 60, 255)
                            : ((g_probe.p[i].nref == 0 && g_probe.p[i].ndiff == 0) ? IM_COL32(80, 240, 150, 230)
                                                                                   : IM_COL32(80, 190, 255, 200));
            dl->AddLine(c, tip, col, sel ? 3.0f : 1.6f);
            dl->AddCircleFilled(tip, sel ? 4.0f : 2.3f, col);
        }
    }
    ImGui::Dummy(ImVec2(size, size));
}

/* #7: Cholesky 白化几何可视化 (R_nn 误差椭圆 -> L^-1 单位圆) */
static void draw_cholesky_ellipse(float r00, float r01_re, float r01_im, float r11) {
    ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList *dl = ImGui::GetWindowDrawList();
    float w = 310.0f, h = 118.0f;
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), IM_COL32(14, 19, 28, 235), 4.0f);
    dl->AddRect(p, ImVec2(p.x + w, p.y + h), IM_COL32(60, 95, 130, 180), 4.0f);

    /* 左圆心: 原始色噪声椭圆 (由 2x2 实对称投影特征值绘制) */
    ImVec2 c1(p.x + 76.0f, p.y + 62.0f);
    float tr = r00 + r11;
    float off = hypotf(r01_re, r01_im);
    float det = std::max(1e-8f, r00 * r11 - off * off);
    float disc = sqrtf(std::max(0.0f, tr * tr - 4.0f * det));
    float l1 = sqrtf(std::max(1e-6f, 0.5f * (tr + disc)));
    float l2 = sqrtf(std::max(1e-6f, 0.5f * (tr - disc)));
    float scale = 36.0f / std::max(1e-4f, l1);
    float a = l1 * scale, b = std::max(4.0f, l2 * scale);
    float theta = 0.5f * atan2f(2.0f * r01_re, r00 - r11);
    ImVec2 pts[49];
    for (int i = 0; i <= 48; i++) {
        float t = (float)i * 6.2831853f / 48.0f;
        float ex = a * cosf(t), ey = b * sinf(t);
        pts[i] = ImVec2(c1.x + ex * cosf(theta) - ey * sinf(theta),
                        c1.y - (ex * sinf(theta) + ey * cosf(theta)));
    }
    dl->AddPolyline(pts, 49, IM_COL32(255, 130, 75, 255), 0, 2.0f);
    latex_math::draw_tex_at(dl, p.x + 12.0f, p.y + 13.0f, S(13.5f), IM_COL32(255, 170, 110, 255), R"(\text{白化前 } \mathbf{R}_{nn} \text{ 误差椭圆})", true);

    /* 中间箭头 L^-1 */
    dl->AddLine(ImVec2(p.x + 132.0f, p.y + 62.0f), ImVec2(p.x + 178.0f, p.y + 62.0f), IM_COL32(110, 225, 255, 255), 2.0f);
    dl->AddTriangleFilled(ImVec2(p.x + 178.0f, p.y + 57.0f), ImVec2(p.x + 186.0f, p.y + 62.0f), ImVec2(p.x + 178.0f, p.y + 67.0f), IM_COL32(110, 225, 255, 255));
    latex_math::draw_tex_at(dl, p.x + 134.0f, p.y + 48.0f, S(14.0f), IM_COL32(140, 235, 255, 255), R"(\times \mathbf{L}^{-1})", true);

    /* 右圆心: 白化后各向同性单位圆 I */
    ImVec2 c2(p.x + 242.0f, p.y + 62.0f);
    dl->AddCircle(c2, 34.0f, IM_COL32(75, 240, 145, 255), 40, 2.0f);
    dl->AddLine(ImVec2(c2.x - 36.0f, c2.y), ImVec2(c2.x + 36.0f, c2.y), IM_COL32(75, 240, 145, 90));
    dl->AddLine(ImVec2(c2.x, c2.y - 36.0f), ImVec2(c2.x, c2.y + 36.0f), IM_COL32(75, 240, 145, 90));
    latex_math::draw_tex_at(dl, p.x + 180.0f, p.y + 13.0f, S(13.5f), IM_COL32(110, 245, 165, 255), R"(\mathbf{L}^{-1}\mathbf{R}_{nn}\mathbf{L}^{-H} = \mathbf{I})", true);
    ImGui::Dummy(ImVec2(w, h + 4.0f));
}

/* #10: Fused NE 决策树实时高亮流程图 */
static void draw_ne_flowchart() {
    ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList *dl = ImGui::GetWindowDrawList();
    const char *nodes[5] = { "1.导频残差\nH_raw-H_mmse", "2.频域滑窗\n[1,2,2,1]/6", "3.MMSE补偿\n×c_comp", "4.色噪判据\nρ_off>0.25", "5.扩边&输出\nInterfRBSet" };
    bool active[5] = { true, true, true, g_nr.ne_diag.is_wb_colored != 0 || g_nr.ne_diag.n_interf_rb > 0, g_nr.ne_diag.n_interf_rb > 0 };
    float x = p.x + 4.0f, y = p.y + 4.0f, bw = 112.0f, bh = 38.0f, gap = 14.0f;
    for (int i = 0; i < 5; i++) {
        ImU32 bg = active[i] ? (i >= 3 ? IM_COL32(170, 75, 25, 230) : IM_COL32(25, 95, 125, 230)) : IM_COL32(35, 42, 54, 210);
        ImU32 bd = active[i] ? IM_COL32(120, 235, 255, 255) : IM_COL32(90, 100, 115, 160);
        dl->AddRectFilled(ImVec2(x, y), ImVec2(x + bw, y + bh), bg, 4.0f);
        dl->AddRect(ImVec2(x, y), ImVec2(x + bw, y + bh), bd, 4.0f, 0, 1.5f);
        dl->AddText(ImVec2(x + 6.0f, y + 5.0f), IM_COL32(245, 250, 255, 255), nodes[i]);
        if (i < 4) {
            dl->AddLine(ImVec2(x + bw, y + bh * 0.5f), ImVec2(x + bw + gap, y + bh * 0.5f), IM_COL32(150, 210, 240, 220), 1.6f);
        }
        x += bw + gap;
    }
    ImGui::Dummy(ImVec2(5 * (bw + gap), bh + 8.0f));
}

/* #11: Polar N=256 16x16 比特角色与 FA 报错热力图 */
static void draw_polar_heatmap() {
    ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList *dl = ImGui::GetWindowDrawList();
    float cell = 12.0f;
    for (int i = 0; i < 256; i++) {
        int r = i / 16, c = i % 16;
        uint8_t role = g_nr.polar_bit_role[i];
        ImU32 col = (role == 1) ? IM_COL32(45, 195, 235, 240)
                  : (role == 2) ? IM_COL32(220, 155, 45, 235)
                  : (role == 3) ? IM_COL32(245, 55, 65, 255)
                                : IM_COL32(48, 56, 70, 210);
        dl->AddRectFilled(ImVec2(p.x + c * cell, p.y + r * cell),
                          ImVec2(p.x + (c + 1) * cell - 1.5f, p.y + (r + 1) * cell - 1.5f), col, 1.5f);
    }
    ImGui::Dummy(ImVec2(16 * cell + 6.0f, 16 * cell + 4.0f));
    ImGui::TextDisabled("图例: 灰=冻结  青=信息/CRC  黄=打孔/缩短  红=FA错位(%d)", g_nr.pdcch_fa_ibc);
}

/* #20: 链路瓶颈自动归因诊断 */
static void draw_auto_diagnosis_inline() {
    if (g_nrcfg.remove_tau0 == 0) {
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.3f, 1.0f), "[诊断] 未开首径定时同步(remove_tau0=0)，频域严重相位卷绕!");
    } else if (fabs(g_nrcfg.sto_samples) > 0.5 && !g_nrcfg.sto_comp_en) {
        ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.25f, 1.0f), "[诊断] 注入时偏 STO=%+.2f samp 且关闭了相位斜坡补偿，频域信道剧烈旋转!", g_nrcfg.sto_samples);
    } else if (g_nrcfg.ue_speed_kmh >= 120.0 && !g_nrcfg.cfo_comp_en) {
        ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.25f, 1.0f), "[诊断] 高速移动(%.0fkm/h)未开CFO补偿，跨符号相位旋转致星座发散!", g_nrcfg.ue_speed_kmh);
    } else if (g_nrcfg.n_layers >= 2 && g_nr.mimo_cond_num > 10.0f) {
        ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.25f, 1.0f), "[诊断] 信道条件数 κ(H)=%.1f 偏病态，建议降秩为 1-Layer!", g_nr.mimo_cond_num);
    } else if (g_nrcfg.interf_inr_db > 0.0 && g_nrcfg.mrc_en) {
        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.35f, 1.0f), "[诊断] 同频强色噪下关闭了IRC(退化MRC)，请开启IRC空间白化!");
    } else if (!g_nr.crc_ok && g_nrcfg.mcs > g_nr.csi_rec_mcs + 4) {
        ImGui::TextColored(ImVec4(1.0f, 0.65f, 0.25f, 1.0f), "[诊断] 当前MCS=%d高于信道推荐MCS=%d，码率过载致CRC失败!", g_nrcfg.mcs, g_nr.csi_rec_mcs);
    } else if (g_nrcfg.adc_bits > 0 && g_nrcfg.adc_bits <= 6) {
        ImGui::TextColored(ImVec4(1.0f, 0.78f, 0.3f, 1.0f), "[诊断] ADC位宽仅 %d-bit (SQNR=%.1fdB)，量化噪底限制高阶QAM!", g_nrcfg.adc_bits, g_nr.adc_sqnr_db);
    } else {
        ImGui::TextColored(ImVec4(0.35f, 0.92f, 0.58f, 1.0f), "[诊断] 链路工作正常 | PDSCH CRC:%s | PDCCH CRC24C:%s | κ(H)=%.2f",
                           g_nr.crc_ok ? "PASS" : "FAIL", g_nr.pdcch_crc_ok ? "PASS" : "FAIL", g_nr.mimo_cond_num);
    }
}

/* #24: 全局术语/公式检索跳转 */
static void handle_term_search() {
    if (g_term_search[0] == '\0') return;
    if (strstr(g_term_search, "子载波") || strstr(g_term_search, "SC") || strstr(g_term_search, "sc")) g_show_sc_probe = true;
    else if (strstr(g_term_search, "扫频") || strstr(g_term_search, "瀑布") || strstr(g_term_search, "定点") || strstr(g_term_search, "椭圆") || strstr(g_term_search, "AoA") || strstr(g_term_search, "时偏") || strstr(g_term_search, "STO") || strstr(g_term_search, "插值") || strstr(g_term_search, "Wiener") || strstr(g_term_search, "同步")) g_show_teach_lab = true;
    else if (strstr(g_term_search, "射线") || strstr(g_term_search, "Friis") || strstr(g_term_search, "Fresnel")) g_formula_stage = 1;
    else if (strstr(g_term_search, "CFO") || strstr(g_term_search, "ADC") || strstr(g_term_search, "多普勒")) g_formula_stage = 2;
    else if (strstr(g_term_search, "RAWCE") || strstr(g_term_search, "Gold") || strstr(g_term_search, "DeOCC") || strstr(g_term_search, "CE")) g_formula_stage = 3;
    else if (strstr(g_term_search, "色噪") || strstr(g_term_search, "NE") || strstr(g_term_search, "R_nn")) g_formula_stage = 4;
    else if (strstr(g_term_search, "Cholesky") || strstr(g_term_search, "MIMO") || strstr(g_term_search, "SVD") || strstr(g_term_search, "IRC")) g_formula_stage = 5;
    else if (strstr(g_term_search, "LLR") || strstr(g_term_search, "Gray") || strstr(g_term_search, "QAM")) g_formula_stage = 6;
    else if (strstr(g_term_search, "LDPC") || strstr(g_term_search, "HARQ")) g_formula_stage = 7;
    else if (strstr(g_term_search, "PDCCH") || strstr(g_term_search, "Polar") || strstr(g_term_search, "早停") || strstr(g_term_search, "CRC")) g_formula_stage = 8;
}

/* 综合教学实验与硬件分析抽屉 (#5/#7/#9/#10/#11/#12/#13/#15/#16/#17) */
static void draw_anim_module_section(const char *module_id);

static void draw_teaching_lab_workspace() {
    ImGui::BeginChild("##LabWorkspaceRoot", ImVec2(-1, -1), true);
    {
        const char *ce_nm[4] = { "Ideal", "LS-Linear", "DFT-CE", "2D-LMMSE" };
        const char *eq_nm[3] = { "ZF", "MMSE", "RML-QR" };
        ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f),
            "● 已与主仿真实时同步 (帧 #%u) | 3D: %d径(%s, %.1fdBm) | CE=%s | EQ=%s(%s) | HARQ=%s | SINR=%.1fdB | BLER=%.2f",
            g_nr_gen, g_has_probe ? g_probe.n : 0, (g_has_probe && g_cst.has_los) ? "LOS" : "NLOS",
            (g_has_probe && isfinite(g_probe.total_dbm)) ? g_probe.total_dbm : -140.0,
            ce_nm[g_nrcfg.ce_mode & 3], eq_nm[g_nrcfg.eq_mode % 3], g_nrcfg.mrc_en ? "MRC" : "IRC",
            g_nrcfg.harq_mode == NR_HARQ_IR ? "IR" : "CC", g_nr.post_sinr_db, g_nr.bler);
        ImGui::Separator();
        if (ImGui::BeginTabBar("##TeachTabs")) {
            /* Tab 0: 实时持续通信仿真监控 (Live Slot Stream) */
            if (ImGui::BeginTabItem("实时持续仿真监控 (Live)")) {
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

                ImGui::Columns(2, nullptr, false);
                if (ImPlot::BeginPlot("实时后均衡 SINR (dB)", ImVec2(-1, std::max(S(155.0f), (ImGui::GetContentRegionAvail().y - S(20.0f)) * 0.48f)))) {
                    ImPlot::SetupAxes("Slot 序号", "SINR (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_live_hist_n > 0) ImPlot::PlotLine("Post-EQ SINR", g_live_slot_x, g_live_sinr, g_live_hist_n);
                    ImPlot::EndPlot();
                }
                ImGui::NextColumn();
                if (ImPlot::BeginPlot("实时有效吞吐量 (Mbps)", ImVec2(-1, std::max(S(155.0f), (ImGui::GetContentRegionAvail().y - S(20.0f)) * 0.48f)))) {
                    ImPlot::SetupAxes("Slot 序号", "Mbps", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_live_hist_n > 0) ImPlot::PlotLine("Throughput", g_live_slot_x, g_live_tput, g_live_hist_n);
                    ImPlot::EndPlot();
                }
                ImGui::Columns(1);

                ImGui::Columns(2, nullptr, false);
                if (ImPlot::BeginPlot("实时累积 BLER 收敛曲线", ImVec2(-1, std::max(S(155.0f), (ImGui::GetContentRegionAvail().y - S(20.0f)) * 0.48f)))) {
                    ImPlot::SetupAxes("Slot 序号", "BLER", ImPlotAxisFlags_AutoFit, 0);
                    ImPlot::SetupAxisLimits(ImAxis_Y1, -0.03, 1.05);
                    if (g_live_hist_n > 0) ImPlot::PlotLine("Running BLER", g_live_slot_x, g_live_bler_ma, g_live_hist_n);
                    ImPlot::EndPlot();
                }
                ImGui::NextColumn();
                if (ImPlot::BeginPlot("实时残余频偏 |ΔCFO| & 残余时偏 |ΔSTO|", ImVec2(-1, std::max(S(155.0f), (ImGui::GetContentRegionAvail().y - S(20.0f)) * 0.48f)))) {
                    ImPlot::SetupAxes("Slot 序号", "残余误差", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    if (g_live_hist_n > 0) {
                        ImPlot::PlotLine("|ΔCFO| (Hz)", g_live_slot_x, g_live_cfo_res, g_live_hist_n);
                        ImPlot::PlotLine("|ΔSTO| (samp)", g_live_slot_x, g_live_sto_res, g_live_hist_n);
                    }
                    ImPlot::EndPlot();
                }
                ImGui::Columns(1);
                ImGui::EndTabItem();
            }
            /* Tab 1: 高阶工程图谱 (AoA玫瑰图 / Fused NE决策流 / PMI波束对比 / Polar热图 / HARQ-IR合并) */
            if (ImGui::BeginTabItem("射频前端 DFE (PA/DPD/相噪/IQ/SFO)")) {
                ImGui::BeginChild("##RfLabFull", ImVec2(-1, -1), false);
                draw_rf_frontend_lab();
                ImGui::Separator();
                draw_anim_module_section("M11");
                ImGui::EndChild();
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("高阶工程图谱 (AoA / NE / PMI / Polar / HARQ)")) {
                ImGui::Columns(2, nullptr, false);
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "多径到达角 AoA 极坐标玫瑰图 & SVD 奇异值");
                draw_aoa_rose(S(145.0f));
                ImGui::Text("σ1 = %.3f, σ2 = %.3f | κ(H) = %.3f | 建议秩 RI = %d",
                            g_nr.singular_s1, g_nr.singular_s2, g_nr.mimo_cond_num, g_nr.csi_ri);
                ImGui::NextColumn();
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "Polar N=256 比特角色与 FA 报错热力图");
                draw_polar_heatmap();
                ImGui::Columns(1);
                ImGui::Separator();
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "Fused NE 5步判决实时高亮流程图");
                draw_ne_flowchart();
                ImGui::Separator();
                ImGui::Columns(2, nullptr, false);
                ImGui::TextColored(ImVec4(0.98f, 0.82f, 0.32f, 1.0f),
                    "Type I 码本 PMI 搜索: 最优 PMI=%d (增益 %+.2f dB)", g_nr.csi_pmi, g_nr.csi_pmi_gain_db);
                float pmix[4] = { 0, 1, 2, 3 };
                if (ImPlot::BeginPlot("Type I 2-Port PMI 码字 (0..3) SINR", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.36f)))) {
                    ImPlot::SetupAxes("PMI 码字", "等效 SINR (dB)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    ImPlot::PlotBars("PMI SINR", pmix, g_nr.csi_pmi_sinr_db, 4, 0.5);
                    ImPlot::EndPlot();
                }
                ImGui::NextColumn();
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "HARQ-IR 多次重传软合并 |LLR| 能量递增 (实际=%d次)", g_nr.tx_used);
                float tx_x[4] = {1, 2, 3, 4};
                if (ImPlot::BeginPlot("HARQ-IR 软合并 |LLR|", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.36f)))) {
                    ImPlot::SetupAxes("传输轮次 (RV0/2/3/1)", "均|LLR|", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    ImPlot::PlotBars("合并后|LLR|", tx_x, g_nr.harq_tx_llr_abs, 4, 0.5);
                    ImPlot::EndPlot();
                }
                ImGui::Columns(1);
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
                }
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("时隙资源网格 (DM-RS/PT-RS)")) {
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
                ImGui::EndTabItem();
            }

            /* Tab 0/New: 真实接收机两级同步 (CFO/STO) & 2D 信道插值系数可视化 */
            if (ImGui::BeginTabItem("同步估计与插值系数 (CFO/STO/Wiener)")) {
                ImGui::TextWrapped("原理说明：真实接收机分为「时域 CP 粗同步 + 频域 DM-RS 细同步」两级。CP 自相关利用循环前缀与符号尾部的重复性捕获符号边界和粗频偏；随后双 DM-RS (l=2,11) 共轭相关消除残余细频偏，相邻导频相位斜率消除小数样点时偏带来的频域相位斜坡。完成同步后，再根据信道时延扩展 τ_rms 和多普勒 f_d 实时求解频域 Wiener/LMMSE 与时域 Jakes-Wiener 2D 插值系数，精确重建全时频栅格信道。");
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f),
                    "两级时偏 (STO): 注入=%+.2f samp | CP粗估计=%+.1f (峰idx=%d) | DM-RS细估计=%+.2f samp (%.1f ns) | 残余=%+.2f samp",
                    g_nrcfg.sto_samples, g_nr.sto_coarse_samp, g_nr.sto_cp_peak_idx,
                    g_nr.sto_fine_samp, g_nr.sto_est_ns, g_nr.sto_res_samp);
                ImGui::TextColored(ImVec4(0.55f, 0.95f, 0.65f, 1.0f),
                    "两级频偏 (CFO): 多普勒f_d=%.1f Hz | CP粗估计=%+.1f Hz | 双DM-RS细估计=%+.1f Hz | 补偿后残余=%+.1f Hz",
                    g_nr.doppler_hz, g_nr.cfo_coarse_hz, g_nr.cfo_fine_hz, g_nr.cfo_res_hz);

                ImGui::Columns(2, nullptr, false);
                /* 图1: 真实 van de Beek CP 滑窗自相关 + 定时峰值 */
                if (ImPlot::BeginPlot("真实 CP 滑窗自相关 (van de Beek ML)", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.34f)))) {
                    ImPlot::SetupAxes("样点索引 d", "Λ(d)");
                    ImPlot::SetupAxisLimits(ImAxis_Y1, 0.0, 1.08);
                    ImPlot::PlotLine("Λ(d)", g_nr.cp_corr, 64);
                    float pk = (float)g_nr.sto_cp_peak_idx;
                    ImPlot::PlotInfLines("CP粗同步峰", &pk, 1);
                    ImPlot::EndPlot();
                }
                ImGui::NextColumn();
                /* 图2: STO 频域相位斜坡 (补偿前 vs 补偿后) */
                int np_p = std::min(64, std::max(2, g_nr.sto_phase_n));
                if (ImPlot::BeginPlot("STO 频域导频相位斜坡 (去旋转前后)", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.34f)))) {
                    ImPlot::SetupAxes("导频序号 p", "解卷绕相位 (rad)");
                    ImPlot::PlotLine("补偿前 (含STO斜坡)", g_nr.sto_phase_raw, np_p);
                    ImPlot::PlotLine("去旋转补偿后", g_nr.sto_phase_comp, np_p);
                    ImPlot::EndPlot();
                }
                ImGui::Columns(1);

                ImGui::Columns(2, nullptr, false);
                /* 图3: CFO 14符号相位旋转轨迹 (补偿前 vs NCO补偿后) */
                float sym_x[14];
                for (int s = 0; s < 14; s++) sym_x[s] = (float)s;
                if (ImPlot::BeginPlot("14 符号 CFO 公共相位误差轨迹 (CPE)", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.34f)))) {
                    ImPlot::SetupAxes("OFDM 符号 l (0..13)", "累积相位 (rad)");
                    ImPlot::PlotLine("NCO 补偿前", sym_x, g_nr.cfo_sym_phase_raw, 14);
                    ImPlot::PlotLine("NCO 补偿后", sym_x, g_nr.cfo_sym_phase_comp, 14);
                    ImPlot::EndPlot();
                }
                ImGui::NextColumn();
                /* 图4: 时域 14 符号 Jakes-Wiener 插值系数 (l0=2, l1=11) */
                if (ImPlot::BeginPlot("时域 14 符号 Jakes-Wiener 插值系数", ImVec2(-1, std::max(S(145.0f), ImGui::GetContentRegionAvail().y * 0.34f)))) {
                    ImPlot::SetupAxes("OFDM 符号 l (0..13)", "时域权重 w_t(l)");
                    ImPlot::PlotLine("w_t0 (前导DM-RS l=2)", sym_x, g_nr.ce_wt_d0, 14);
                    ImPlot::PlotLine("w_t1 (附加DM-RS l=11)", sym_x, g_nr.ce_wt_d1, 14);
                    ImPlot::EndPlot();
                }
                ImGui::Columns(1);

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
                    if (s_cap_n > 0) ImGui::TextDisabled("CFO 残差 RMS: %.0f Hz @ %.0f dB, %.0f Hz @ %.0f dB", s_cfo_rms[s_cap_n - 1], s_cap_x[s_cap_n - 1], s_cfo_rms[s_cap_n / 2], s_cap_x[s_cap_n / 2]);
                }
                ImGui::EndTabItem();
            }

            /* Tab 4: #17 一键 SNR 扫频 BLER/NMSE 瀑布曲线 */
            if (ImGui::BeginTabItem("一键 SNR 扫频瀑布图 (#17)")) {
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
                ImGui::EndTabItem();
            }

            ImGui::EndTabBar();
        }
    }
    ImGui::EndChild();
}



/* ---------- P10 动画引擎: 课程模块里的 "动画" 区 + 动画时间轴窗口 ----------
 * 与 CLI "em3d_cli anim ..." 共用 src/core/anim*.c: 同一 seed、同一参数得到同一组帧 (校验和一致)。
 * 时间轴: 单步 / 回退 / 播放 / 倍速 / 拖动 / 帧断点 / 循环; 导出 JSON、单文件 HTML; 录制 PNG 序列 (每个动画帧一张)。 */
#include "em3d/anim.h"
static struct {
    AnimBus     *bus;
    int          def;            /* anim_get 下标, -1 = 未运行 */
    AnimArgs     args;
    int          args_def;       /* args 对应的动画 */
    AnimTimeline tl;
    bool         open;
    std::vector<double> lo, hi;  /* 每轨全时段范围, 坐标轴固定不跳 */
    int          rec;            /* 1 = 录制中 */
    long         rec_n;
    char         rec_dir[512];
    int          rec_exit;       /* --anim/--record 无头录制: 录完退出 */
    float        win_x, win_y, win_w, win_h;
    char         msg[512];
} g_anim = { nullptr, -1, {}, -1, {}, false, {}, {}, 0, 0, "anim_rec", 0, 0, 0, 0, 0, "" };

static void anim_gui_ranges(void) {
    int nt = anim_bus_ntracks(g_anim.bus);
    g_anim.lo.assign((size_t)nt, 1e300); g_anim.hi.assign((size_t)nt, -1e300);
    for (int k = 0; k < nt; k++) {
        AnimKind kind; int n; anim_bus_track_info(g_anim.bus, k, &kind, &n, NULL, NULL, NULL);
        size_t L = (size_t)n * (kind == ANIM_COMPLEX ? 2 : 1);
        for (long i = 0; i < anim_bus_nframes(g_anim.bus); i++) {
            int m; const double *p = anim_bus_get(g_anim.bus, i, k, &m);
            if (!p) continue;
            if (kind == ANIM_COMPLEX)
                for (size_t j = 0; j < L; j++) { double a = fabs(p[j]); if (a == a) { g_anim.lo[k] = std::min(g_anim.lo[k], -a); g_anim.hi[k] = std::max(g_anim.hi[k], a); } }
            else
                for (size_t j = 0; j < L; j++) if (p[j] == p[j]) { g_anim.lo[k] = std::min(g_anim.lo[k], p[j]); g_anim.hi[k] = std::max(g_anim.hi[k], p[j]); }
        }
        if (!(g_anim.hi[k] > g_anim.lo[k])) { double c = g_anim.hi[k] > -1e299 ? g_anim.hi[k] : 0; g_anim.lo[k] = c - 1; g_anim.hi[k] = c + 1; }
    }
}

static bool anim_gui_run(int def) {
    const AnimDef *d = anim_get(def);
    if (!d) return false;
    if (!g_anim.bus) g_anim.bus = anim_bus_new(1 << 16);
    algo_forget(g_anim.bus);
    if (g_anim.args_def != def) { anim_args_default(d, &g_anim.args, g_anim.args.seed ? g_anim.args.seed : 1); g_anim.args_def = def; }
    long n = anim_run(d, &g_anim.args, g_anim.bus);
    if (n <= 0) { snprintf(g_anim.msg, sizeof g_anim.msg, "%s 运行失败 (参数越界或不支持)", d->id); g_anim.def = -1; return false; }
    g_anim.def = def;
    anim_tl_init(&g_anim.tl, n, 4.0);
    anim_gui_ranges();
    g_anim.open = true;
    snprintf(g_anim.msg, sizeof g_anim.msg, "%s: %ld 帧, 校验和 %016llx (同 seed 与 CLI 一致)", d->id, n, (unsigned long long)anim_bus_hash(g_anim.bus));
    return true;
}

/* 课程模块面板里的动画区: 列出本模块的动画, 调参数, 运行 */
static void draw_anim_module_section(const char *module_id) {
    int ids[32], n = 0;
    for (int i = 0; i < anim_count() && n < 32; i++) if (!strcmp(anim_get(i)->module, module_id)) ids[n++] = i;
    ImGui::TextColored(ImVec4(0.55f, 0.95f, 0.6f, 1.0f), "动画 (%d 个, 由 em3d 引擎实时数据驱动)", n);
    if (!n) { ImGui::TextDisabled("本模块的动画在 P11 算法步进动画中补齐"); return; }
    static int s_pick = 0;
    if (s_pick >= n) s_pick = 0;
    const AnimDef *d = anim_get(ids[s_pick]);
    if (ImGui::BeginCombo("动画##animpick", d->title)) {
        for (int i = 0; i < n; i++) if (ImGui::Selectable(anim_get(ids[i])->title, i == s_pick)) s_pick = i;
        ImGui::EndCombo();
    }
    d = anim_get(ids[s_pick]);
    if (g_anim.args_def != ids[s_pick]) { anim_args_default(d, &g_anim.args, g_anim.args.seed ? g_anim.args.seed : 1); g_anim.args_def = ids[s_pick]; }
    ImGui::TextDisabled("%s  ·  驱动: %s", d->id, d->source);
    for (int k = 0; k < d->n_params; k++) {
        double v = g_anim.args.p[k];
        ImGui::PushID(k);
        if (ImGui::InputDouble(d->params[k].desc, &v, 0, 0, "%.4g")) g_anim.args.p[k] = std::min(d->params[k].hi, std::max(d->params[k].lo, v));
        ImGui::PopID();
    }
    int seed = (int)g_anim.args.seed;
    if (ImGui::InputInt("seed##animseed", &seed)) g_anim.args.seed = (uint64_t)(seed < 0 ? 0 : seed);
    if (ImGui::Button("运行动画##animrun")) anim_gui_run(ids[s_pick]);
    ImGui::SameLine();
    if (ImGui::Button("打开时间轴##animopen")) g_anim.open = true;
    if (g_anim.msg[0]) ImGui::TextWrapped("%s", g_anim.msg);
}

static void anim_plot_track(int k, long fi) {
    const char *name = anim_bus_track_name(g_anim.bus, k);
    AnimKind kind; int n, rows; AnimView view; const char *unit;
    anim_bus_track_info(g_anim.bus, k, &kind, &n, &view, &rows, &unit);
    int m; const double *p = anim_bus_get(g_anim.bus, fi, k, &m);
    if (!p) return;
    char title[160]; snprintf(title, sizeof title, "%s%s%s%s", name, unit && *unit ? " [" : "", unit ? unit : "", unit && *unit ? "]" : "");
    float h = ImGui::GetFontSize() * 8.0f;
    if (!ImPlot::BeginPlot(title, ImVec2(-1, h), ImPlotFlags_NoMenus | ImPlotFlags_NoLegend)) return;
    double lo = g_anim.lo[(size_t)k], hi = g_anim.hi[(size_t)k];
    long nf = anim_bus_nframes(g_anim.bus);
    if (view == ANIM_VIEW_SCALAR) {
        std::vector<double> xs((size_t)nf), ys((size_t)nf);
        for (long i = 0; i < nf; i++) { int q; const double *v = anim_bus_get(g_anim.bus, i, k, &q); xs[(size_t)i] = anim_bus_time(g_anim.bus, i); ys[(size_t)i] = v ? v[0] : NAN; }
        ImPlot::SetupAxesLimits(xs.front(), xs.back() > xs.front() ? xs.back() : xs.front() + 1, lo, hi, ImPlotCond_Always);
        ImPlot::PlotLine("##h", xs.data(), ys.data(), (int)nf);
        double cx = anim_bus_time(g_anim.bus, fi), cy = p[0];
        ImPlot::PlotScatter("##c", &cx, &cy, 1);
    } else if (kind == ANIM_COMPLEX) {
        std::vector<double> re((size_t)n), im((size_t)n);
        for (int j = 0; j < n; j++) { re[(size_t)j] = p[2 * j]; im[(size_t)j] = p[2 * j + 1]; }
        if (view == ANIM_VIEW_SCATTER) {
            ImPlot::SetupAxesLimits(lo, hi, lo, hi, ImPlotCond_Always);
            ImPlot::PlotScatter("##iq", re.data(), im.data(), n);
        } else {
            for (int j = 0; j < n; j++) re[(size_t)j] = hypot(re[(size_t)j], im[(size_t)j]);
            ImPlot::SetupAxesLimits(0, n > 1 ? n - 1 : 1, 0, hi, ImPlotCond_Always);
            ImPlot::PlotLine("|z|", re.data(), n);
        }
    } else if (view == ANIM_VIEW_HEAT) {
        int r = rows > 0 ? rows : 1, c = (n + r - 1) / r;
        std::vector<double> v((size_t)r * c, lo);
        for (int j = 0; j < n; j++) v[(size_t)j] = p[j] == p[j] ? p[j] : lo;
        ImPlot::SetupAxes(nullptr, nullptr, ImPlotAxisFlags_NoDecorations, ImPlotAxisFlags_NoDecorations);
        ImPlot::PlotHeatmap("##hm", v.data(), r, c, lo, hi, nullptr);
    } else if (view == ANIM_VIEW_BITS || view == ANIM_VIEW_BAR) {
        ImPlot::SetupAxesLimits(-0.5, n - 0.5, view == ANIM_VIEW_BITS ? 0 : std::min(0.0, lo), view == ANIM_VIEW_BITS ? 1.2 : hi, ImPlotCond_Always);
        ImPlot::PlotBars("##b", p, n, 0.8);
    } else {
        ImPlot::SetupAxesLimits(0, n > 1 ? n - 1 : 1, lo, hi, ImPlotCond_Always);
        ImPlot::PlotLine("##l", p, n);
    }
    ImPlot::EndPlot();
}

/* 动画时间轴窗口: 每帧调用 (窗口关闭时只推进播放) */
static void draw_anim_timeline_window(void) {
    if (g_anim.def < 0 || !g_anim.bus) return;
    AnimTimeline *t = &g_anim.tl;
    if (!g_anim.rec) anim_tl_tick(t, ImGui::GetIO().DeltaTime);
    if (!g_anim.open) return;
    const AnimDef *d = anim_get(g_anim.def);
    ImGui::SetNextWindowSize(ImVec2(ImGui::GetFontSize() * 46, ImGui::GetFontSize() * 40), ImGuiCond_FirstUseEver);
    if (g_anim.rec) ImGui::SetNextWindowFocus();
    char wt[160]; snprintf(wt, sizeof wt, "动画时间轴 · %s###animtl", d->title);
    if (!ImGui::Begin(wt, &g_anim.open)) { ImGui::End(); return; }
    ImVec2 wp = ImGui::GetWindowPos(), ws = ImGui::GetWindowSize();
    g_anim.win_x = wp.x; g_anim.win_y = wp.y; g_anim.win_w = ws.x; g_anim.win_h = ws.y;
    ImGui::TextDisabled("%s · 模块 %s · seed %llu · %s", d->id, d->module, (unsigned long long)g_anim.args.seed, anim_bus_unit(g_anim.bus));
    if (ImGui::Button("|<")) anim_tl_step(t, -t->n);
    ImGui::SameLine(); if (ImGui::Button("< 回退")) anim_tl_step(t, -1);
    ImGui::SameLine(); if (ImGui::Button(t->playing ? "暂停" : "播放")) { if (!t->playing && t->cur >= t->n - 1) anim_tl_seek(t, 0); t->playing = !t->playing; }
    ImGui::SameLine(); if (ImGui::Button("单步 >")) anim_tl_step(t, 1);
    ImGui::SameLine(); if (ImGui::Button(">|")) anim_tl_step(t, t->n);
    ImGui::SameLine();
    static const float speeds[] = { 0.25f, 0.5f, 1, 2, 4, 8, 16 };
    static int s_sp = 2;
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 5);
    if (ImGui::Combo("倍速", &s_sp, "0.25x\0" "0.5x\0" "1x\0" "2x\0" "4x\0" "8x\0" "16x\0")) t->speed = speeds[s_sp];
    ImGui::SameLine(); bool lp = t->loop != 0; if (ImGui::Checkbox("循环", &lp)) t->loop = lp;
    int cur = (int)t->cur;
    if (ImGui::SliderInt("帧", &cur, 0, (int)(t->n - 1))) { t->playing = 0; anim_tl_seek(t, cur); }
    bool is_bp = false;
    for (int i = 0; i < t->n_bp; i++) is_bp |= t->bp[i] == t->cur;
    ImGui::SameLine(); if (ImGui::Button(is_bp ? "取消断点" : "设断点")) anim_tl_toggle_bp(t, t->cur);
    if (t->n_bp) {
        ImGui::TextDisabled("断点:"); 
        for (int i = 0; i < t->n_bp; i++) { ImGui::SameLine(); char b[24]; snprintf(b, sizeof b, "%ld##bp%d", t->bp[i], i); if (ImGui::SmallButton(b)) anim_tl_seek(t, t->bp[i]); }
    }
    ImGui::Text("%s = %.6g", anim_bus_unit(g_anim.bus), anim_bus_time(g_anim.bus, t->cur));
    const char *cap = anim_bus_caption(g_anim.bus, t->cur);
    ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.4f, 1.0f), "%s", cap[0] ? cap : " ");
    if (ImGui::Button("导出 HTML")) {
        char hdr[2048]; anim_header_json(d, &g_anim.args, g_anim.bus, hdr, sizeof hdr);
        char path[300]; snprintf(path, sizeof path, "%s.html", d->id);
        snprintf(g_anim.msg, sizeof g_anim.msg, anim_export_html(g_anim.bus, path, d->title, hdr) ? "写 %s 失败" : "已导出 %s (单文件播放器)", path);
    }
    ImGui::SameLine();
    if (ImGui::Button("导出 JSON")) {
        char hdr[2048]; anim_header_json(d, &g_anim.args, g_anim.bus, hdr, sizeof hdr);
        char path[300]; snprintf(path, sizeof path, "%s.json", d->id);
        snprintf(g_anim.msg, sizeof g_anim.msg, anim_bus_save_json(g_anim.bus, path, hdr) ? "写 %s 失败" : "已导出 %s (em3d_cli anim replay 可回放)", path);
    }
    ImGui::SameLine();
    if (!g_anim.rec && ImGui::Button("录制 PNG 序列")) {
        CreateDirectoryA(g_anim.rec_dir, NULL);
        g_anim.rec = 1; g_anim.rec_n = 0; t->playing = 0; anim_tl_seek(t, 0);
    } else if (g_anim.rec) ImGui::TextDisabled("录制中 %ld / %ld", g_anim.rec_n, t->n);
    if (g_anim.msg[0]) ImGui::TextWrapped("%s", g_anim.msg);

    /* P11: 算法步进 (伪代码 / 公式代入 / 变量监视 / 条件断点 / 对拍分叉) 融在同一时间轴窗口里 */
    Em3dTrace *tr = algo_trace(g_anim.bus);
    if (tr) {
        static char s_cond[128] = "";
        if (ImGui::Button("下一迭代")) {
            int it = em3d_trace_iter(tr, t->cur);
            long k = t->cur + 1;
            for (; k < t->n; k++) if (em3d_trace_iter(tr, k) != it) break;
            if (k >= t->n) k = t->n - 1;
            anim_tl_seek(t, k);
        }
        ImGui::SameLine();
        if (ImGui::Button("下一层/同锚点下一次")) {
            const char *anc = em3d_trace_anchor(tr, t->cur);
            long k = t->cur + 1;
            for (; k < t->n; k++) if (strcmp(em3d_trace_anchor(tr, k), anc) == 0) break;
            if (k >= t->n) k = t->n - 1;
            anim_tl_seek(t, k);
        }
        int dvar = -1, delem = -1;
        long div = algo_diverge(g_anim.bus, &dvar, &delem);
        if (div >= 0) {
            ImGui::SameLine();
            char db[80];
            snprintf(db, sizeof db, "跳到第一处分叉 (第 %ld 步)", div);
            if (ImGui::Button(db)) anim_tl_seek(t, div);
        }
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 16);
        ImGui::InputText("条件断点 (如 synd_w == 0)", s_cond, sizeof s_cond);
        ImGui::SameLine();
        if (ImGui::Button("运行到条件") && s_cond[0]) {
            long k = t->cur + 1, hit = -1;
            for (; k < t->n; k++) {
                int r = em3d_trace_eval(tr, k, s_cond);
                if (r < 0) { snprintf(g_anim.msg, sizeof g_anim.msg, "条件语法错误"); break; }
                if (r == 1) { hit = k; break; }
            }
            if (hit >= 0) anim_tl_seek(t, hit);
            else if (s_cond[0]) snprintf(g_anim.msg, sizeof g_anim.msg, "之后没有满足条件的步");
        }
        const AlgoScript *sc = algo_script(d->id);
        int line = algo_pseudo_line(em3d_trace_anchor(tr, t->cur));
        ImGui::Separator();
        ImGui::BeginChild("##algostep", ImVec2(0, ImGui::GetFontSize() * 16), ImGuiChildFlags_Borders);
        if (ImGui::BeginTable("##algo3", 3, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV)) {
            ImGui::TableSetupColumn("伪代码", ImGuiTableColumnFlags_WidthStretch, 0.42f);
            ImGui::TableSetupColumn("公式 / 监视", ImGuiTableColumnFlags_WidthStretch, 0.33f);
            ImGui::TableSetupColumn("变量", ImGuiTableColumnFlags_WidthStretch, 0.25f);
            ImGui::TableHeadersRow();
            ImGui::TableNextColumn();
            if (sc) {
                for (int i = 0; i < sc->n_lines; i++) {
                    ImVec4 col = (i == line) ? ImVec4(1.f, 0.9f, 0.4f, 1.f) : ImVec4(0.75f, 0.75f, 0.75f, 1.f);
                    ImGui::TextColored(col, "%d  %s", i, sc->lines[i]);
                }
                if (sc->pitfall && line >= 0) {
                    ImGui::Spacing();
                    ImGui::TextWrapped("常见误解: %s", sc->pitfall);
                }
            } else ImGui::TextDisabled("本动画未登记伪代码");
            ImGui::TableNextColumn();
            ImGui::Text("锚点 %s   it=%d  i=%d", em3d_trace_anchor(tr, t->cur), em3d_trace_iter(tr, t->cur), em3d_trace_idx(tr, t->cur));
            char form[512];
            algo_formula(tr, t->cur, form, sizeof form);
            ImGui::TextWrapped("%s", form);
            if (div >= 0 && t->cur >= div) {
                const char *vn = (dvar >= 0) ? em3d_trace_var_name(tr, dvar) : "?";
                ImGui::TextColored(ImVec4(1.f, 0.4f, 0.35f, 1.f), "已越过第一处分叉: 第 %ld 步 %s[%d]", div, vn ? vn : "?", delem);
            }
            ImGui::TableNextColumn();
            Em3dTrace *ref = algo_trace_ref(g_anim.bus);
            for (int v = 0; v < em3d_trace_nvars(tr); v++) {
                int L = em3d_trace_var_len(tr, v);
                if (L <= 0) continue;
                double buf[32];
                int got = em3d_trace_get(tr, t->cur, v, buf, L < 32 ? L : 32);
                if (got <= 0) continue;
                int ch = em3d_trace_changed(tr, t->cur, v);
                const char *nm = em3d_trace_var_name(tr, v);
                if (got == 1) {
                    if (ch) ImGui::TextColored(ImVec4(0.55f, 0.95f, 0.6f, 1.f), "%s = %.6g", nm, buf[0]);
                    else ImGui::Text("%s = %.6g", nm, buf[0]);
                } else {
                    ImGui::Text("%s%s [%d]", ch ? "* " : "", nm, got);
                    int show = got < 8 ? got : 8;
                    for (int e = 0; e < show; e++) {
                        int mark = (div >= 0 && t->cur >= div && dvar == v && delem == e);
                        if (mark) ImGui::TextColored(ImVec4(1.f, 0.4f, 0.35f, 1.f), "  [%d] %.5g", e, buf[e]);
                        else ImGui::Text("  [%d] %.5g", e, buf[e]);
                    }
                    if (got > 8) ImGui::TextDisabled("  … 共 %d 个", got);
                }
                if (ref && dvar == v && t->cur >= 0) {
                    int vr = em3d_trace_var_find(ref, nm);
                    double rb[32];
                    int gr = vr >= 0 ? em3d_trace_get(ref, t->cur < em3d_trace_nsteps(ref) ? t->cur : em3d_trace_nsteps(ref) - 1, vr, rb, got) : 0;
                    if (gr == got && got == 1) ImGui::TextDisabled("  参考 %.6g", rb[0]);
                }
            }
            ImGui::EndTable();
        }
        ImGui::EndChild();
    }

    ImGui::Separator();
    ImGui::BeginChild("##animplots");
    int nt = anim_bus_ntracks(g_anim.bus);
    for (int k = 0; k < nt; k++) {
        const char *tn = anim_bus_track_name(g_anim.bus, k);
        if (tn && !strncmp(tn, "step.", 5) && tr) continue;   /* 步进元数据已在上方三栏展示 */
        ImGui::PushID(k); anim_plot_track(k, t->cur); ImGui::PopID();
    }
    ImGui::EndChild();
    ImGui::End();
}

/* 帧渲染完后调用: 录制时读回时间轴窗口区域写 PNG, 然后前进一帧 (每个动画帧恰好一张, 与屏幕刷新率无关) */
static void anim_gui_capture(int fb_w, int fb_h) {
    if (!g_anim.rec || g_anim.def < 0) return;
    if (g_anim.rec == 1) { g_anim.rec = 2; return; }   /* 第一帧先让窗口布局稳定 */
    ImVec2 sc = ImGui::GetIO().DisplayFramebufferScale;
    int x0 = (int)(g_anim.win_x * sc.x), y0 = (int)(g_anim.win_y * sc.y), w = (int)(g_anim.win_w * sc.x), h = (int)(g_anim.win_h * sc.y);
    if (x0 < 0) { w += x0; x0 = 0; }
    if (y0 < 0) { h += y0; y0 = 0; }
    if (x0 + w > fb_w) w = fb_w - x0;
    if (y0 + h > fb_h) h = fb_h - y0;
    w &= ~1; h &= ~1;   /* H.264 要求偶数尺寸 */
    if (w <= 0 || h <= 0) { g_anim.rec = 0; snprintf(g_anim.msg, sizeof g_anim.msg, "录制失败: 时间轴窗口不在屏幕内"); return; }
    std::vector<unsigned char> px((size_t)w * h * 4);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(x0, fb_h - y0 - h, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    char path[600]; snprintf(path, sizeof path, "%s/frame_%05ld.png", g_anim.rec_dir, g_anim.tl.cur);
    if (anim_write_png(path, w, h, px.data(), 1)) { g_anim.rec = 0; snprintf(g_anim.msg, sizeof g_anim.msg, "录制失败: 写 %s", path); return; }
    g_anim.rec_n++;
    if (g_anim.tl.cur + 1 >= g_anim.tl.n) {
        g_anim.rec = 0;
        snprintf(g_anim.msg, sizeof g_anim.msg, "已录制 %ld 帧到 %s/ ; 合成视频: sh tools/anim_record.sh %s out.mp4", g_anim.rec_n, g_anim.rec_dir, g_anim.rec_dir);
        if (g_anim.rec_exit) g_anim.rec_exit = 2;   /* 通知入口退出 */
    } else anim_tl_seek(&g_anim.tl, g_anim.tl.cur + 1);
}

/* ---------- P7 教学平台: 课程模块 (六段模板) / 排障题 (隐藏故障, 测症状, 提交根因) / 一键评分 ----------
 * 与 CLI "em3d_cli edu ..." 共用 src/core/edu.c; 自测题与排障答案在 GUI 里作答, 评分输出同一份成绩 JSON */
static void draw_edu_course_lab(void) {
    static int s_mod = 0, s_prob = 0, s_cause = 0, s_ntb = 10;
    static int s_quiz_sel[64][EDU_MAX_QUIZ];
    static char s_quiz_num[64][EDU_MAX_QUIZ][24];
    static int s_fault_ans[32];             /* 每题提交的根因 (0 = 未答) */
    static bool s_init = false;
    static bool s_have_sym = false;
    static EduSymptom s_sym[2];
    static int s_sym_prob = -1;
    static double s_score = -1, s_max = 0;
    static char s_grade_msg[160] = "";
    if (!s_init) { memset(s_quiz_sel, -1, sizeof(s_quiz_sel)); memset(s_quiz_num, 0, sizeof(s_quiz_num)); memset(s_fault_ans, 0, sizeof(s_fault_ans)); s_init = true; }
    const int nm = edu_module_count() < 64 ? edu_module_count() : 64;
    const int np = edu_problem_count() < 32 ? edu_problem_count() : 32;

    /* 课程模块 */
    ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f), "课程模块 (%d 个, 六段: 原理 / 公式 / 代码 / 可视化 / 实验 / 自测)", nm);
    char lbl[160];
    const EduModule *m = edu_module(s_mod);
    snprintf(lbl, sizeof(lbl), "%s [%s] %s", m->id, m->level, m->title);
    if (ImGui::BeginCombo("模块##edumod", lbl)) {
        for (int i = 0; i < nm; i++) {
            const EduModule *mi = edu_module(i);
            snprintf(lbl, sizeof(lbl), "%s [%s] %s", mi->id, mi->level, mi->title);
            if (ImGui::Selectable(lbl, i == s_mod)) s_mod = i;
        }
        ImGui::EndCombo();
    }
    m = edu_module(s_mod);
    ImGui::TextWrapped("原理: %s", m->principle);
    ImGui::TextWrapped("公式: %s", m->formula);
    ImGui::TextWrapped("代码: %s", m->code);
    ImGui::TextWrapped("可视化: %s", m->visual);
    ImGui::TextWrapped("实验: %s", m->lab_cmd);
    ImGui::SameLine(); if (ImGui::SmallButton("复制命令##edulab")) ImGui::SetClipboardText(m->lab_cmd);
    ImGui::TextWrapped("预期: %s", m->lab_expect);
    for (int q = 0; q < m->n_quiz; q++) {
        const EduQuiz *z = &m->quiz[q];
        ImGui::PushID(s_mod * 8 + q);
        ImGui::TextWrapped("自测 %s: %s", z->id, z->question);
        if (z->options) {
            char opts[512]; snprintf(opts, sizeof(opts), "%s", z->options);
            const char *items[8]; int n = 0;
            for (char *t = strtok(opts, "|"); t && n < 8; t = strtok(NULL, "|")) items[n++] = t;
            ImGui::Combo("##q", &s_quiz_sel[s_mod][q], items, n);
        } else {
            ImGui::InputText("数值##qn", s_quiz_num[s_mod][q], sizeof(s_quiz_num[0][0]));
        }
        ImGui::PopID();
    }
    ImGui::Separator();
    draw_anim_module_section(m->id);

    /* 排障题 */
    ImGui::Separator();
    ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.35f, 1.0f), "排障题 (%d 道, 隐藏故障注入接收端)", np);
    const EduProblem *p = edu_problem(s_prob);
    snprintf(lbl, sizeof(lbl), "%s [%s] %s", p->id, p->level, p->title);
    if (ImGui::BeginCombo("题目##eduprob", lbl)) {
        for (int i = 0; i < np; i++) {
            const EduProblem *pi = edu_problem(i);
            snprintf(lbl, sizeof(lbl), "%s [%s] %s", pi->id, pi->level, pi->title);
            if (ImGui::Selectable(lbl, i == s_prob)) s_prob = i;
        }
        ImGui::EndCombo();
    }
    p = edu_problem(s_prob);
    ImGui::TextWrapped("现象: %s", p->symptom);
    ImGui::TextWrapped("场景: %s", p->setup);
    ImGui::SliderInt("TB 数##eduntb", &s_ntb, 4, 60);
    if (ImGui::Button("测量症状 (故障 vs 参考)##edumeas")) {
        s_have_sym = edu_problem_measure(p, 1, s_ntb, &s_sym[0]) == 0 && edu_problem_measure(p, 0, s_ntb, &s_sym[1]) == 0;
        s_sym_prob = s_prob;
    }
    if (s_have_sym && s_sym_prob == s_prob && ImGui::BeginTable("##edusym", 3, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingStretchSame)) {
        ImGui::TableSetupColumn("指标"); ImGui::TableSetupColumn("带故障"); ImGui::TableSetupColumn("参考");
        ImGui::TableHeadersRow();
        const char *names[] = { "BLER", "首传 BLER", "EVM (%)", "后均衡 SINR (dB)", "CE MSE (dB)", "噪声估计", "|LLR| 均值" };
        for (int r = 0; r < 7; r++) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted(names[r]);
            for (int k = 0; k < 2; k++) {
                const EduSymptom &s = s_sym[k];
                const double v[] = { s.bler, s.bler_first_tx, s.evm_pct, s.post_sinr_db, s.ce_mse_db, s.ne_est_var, s.llr_mean_abs };
                ImGui::TableNextColumn(); ImGui::Text("%.4g", v[r]);
            }
        }
        ImGui::EndTable();
    }
    if (ImGui::TreeNode("提示##eduhint")) { ImGui::TextWrapped("%s", p->hint); ImGui::TreePop(); }
    const char *causes[NR_FAULT_COUNT];
    causes[0] = "(未作答)";
    for (int f = 1; f < NR_FAULT_COUNT; f++) causes[f] = nr_fault_name(f);
    s_cause = s_fault_ans[s_prob];
    if (ImGui::Combo("根因##educause", &s_cause, causes, NR_FAULT_COUNT)) s_fault_ans[s_prob] = s_cause;
    if (s_cause > 0) {
        if (s_cause == p->fault) ImGui::TextColored(ImVec4(0.32f, 0.96f, 0.62f, 1.0f), "✓ 正确。%s", p->fix);
        else ImGui::TextColored(ImVec4(0.98f, 0.45f, 0.45f, 1.0f), "✗ 不对, 对比带故障/参考两列再找找");
    }

    /* 一键评分: 学员插槽 (未注册 = 参考实现) + 排障 + 自测, 写 edu_grade.json */
    ImGui::Separator();
    if (ImGui::Button("一键评分 → edu_grade.json##edugrade")) {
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
    if (s_grade_msg[0]) { ImGui::SameLine(); ImGui::TextUnformatted(s_grade_msg); }
    ImGui::TextDisabled("学员插槽: 用 em3d_cli edu grade --slot-lib 或 Python 绑定注册 student_<slot> 后评分");
}


/* ==================== ④ 系统级网规仿真 (SLS 宽屏主舞台) ==================== */
static void draw_sls_workspace() {
    ImGui::BeginChild("##SlsWorkspace", ImVec2(-1, -1), true);
    ImGui::TextColored(ImVec4(0.28f, 0.92f, 0.96f, 1.0f), "[SLS] 5G NR 系统级多小区网规仿真 (7/19 站 Wrap-Around / 38.901 / RR·PF·Max-C/I / 电下倾闭环)");
    ImGui::Separator();
    draw_sls_lab();
    ImGui::Separator();
    draw_anim_module_section("M13");
    ImGui::EndChild();
}

/* ==================== ⑤ 数字IC与RTL工作台 — 定点/PPA/RTL 统一标签页 ==================== */
static void draw_ic_fxp_tab_body() {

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
                ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f), "#13 CTP-MIMO 逐 RB 块浮点指数追踪 (shift_r 偶数右移 & n_exp_hw)");
                int nrb = std::min(24, std::max(1, g_nr.n_rb_vis));
                float rbx[24], shf[24], exph[24];
                for (int i = 0; i < nrb; i++) { rbx[i] = (float)i; shf[i] = (float)g_nr.ctp_rb_shift_r[i]; exph[i] = (float)g_nr.ctp_rb_exp_hw[i]; }
                if (ImPlot::BeginPlot("##CtpExp", ImVec2(-1, std::max(S(150.0f), ImGui::GetContentRegionAvail().y * 0.38f)))) {
                    ImPlot::SetupAxes("PRB 索引", "位移/指数");
                    ImPlot::PlotStairs("shift_r (偶数右移)", rbx, shf, nrb);
                    ImPlot::PlotStairs("n_exp_hw (公共指数)", rbx, exph, nrb);
                    ImPlot::EndPlot();
                }
                ImGui::Separator();
                int mac_ce = (g_nrcfg.ce_mode == NR_CE_LMMSE) ? 48 : ((g_nrcfg.ce_mode == NR_CE_DFT) ? 18 : 4);
                int mac_eq = (g_nrcfg.eq_mode == MIMO_ALG_RML) ? 96 : ((g_nrcfg.mrc_en) ? 12 : 36);
                int sram_kb = (g_nrcfg.ldpc_q_bits > 0 ? g_nrcfg.ldpc_q_bits : 16) * 12;
                ImGui::TextColored(ImVec4(0.95f, 0.8f, 0.35f, 1.0f),
                                   "#16 硬件帕累托估算: 算力 ≈ %d MAC/RE (CE:%d + EQ:%d) | HARQ SRAM ≈ %d KB | 实测吞吐 = %.2f Mbps (BLER=%.2f)",
                                   mac_ce + mac_eq, mac_ce, mac_eq, sram_kb, g_nr.throughput_mbps, g_nr.bler);
                draw_fx_budget_section();
                    ImGui::Separator();
    draw_anim_module_section("M12");
}

static void draw_ic_ppa_rtl_tab_body() {

                NrHwPpa ppa;
                nr_estimate_hw_ppa(&g_nrcfg, &g_nr, &ppa);
                ImGui::TextColored(ImVec4(0.32f, 0.94f, 0.72f, 1.0f), "[芯片] 实时基带 ASIC PPA 硬件开销评估:");
                ImGui::TextWrapped("%s", ppa.summary);
                ImGui::TextDisabled("每时隙 MAC=%lld | 比较器=%lld | SRAM明细: HARQ=%.1f KB, 译码=%.1f KB, FFT/CE=%.1f KB",
                                    ppa.mac_per_slot, ppa.cmp_per_slot,
                                    ppa.sram_kb_harq, ppa.sram_kb_dec, ppa.sram_kb_fft_ce);
                static const char *mod_lbl[5] = { "FFT", "CE", "NE+Chol", "MIMO", "Decoder" };
                double mod_gops[5] = { ppa.gops_fft, ppa.gops_ce, ppa.gops_ne_chol, ppa.gops_mimo, ppa.gops_dec };
                if (ImPlot::BeginPlot("##PpaGops", ImVec2(-1, S(130.0f)), ImPlotFlags_NoLegend)) {
                    ImPlot::SetupAxes("硬件模块", "算力 (GOPS)", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                    ImPlot::SetupAxisTicks(ImAxis_X1, 0, 4, 5, mod_lbl);
                    ImPlot::PlotBars("GOPS", mod_gops, 5, 0.55);
                    ImPlot::EndPlot();
                }
                draw_chart_note(
                    "按当前制式、MIMO 维度与检测/译码算法拆解 5 大基带硬件核的实时算力需求（十亿次运算/秒 GOPS）。",
                    "4x4 高阶 QAM 下，MIMO 树搜索 (RML/MLD) 与 LDPC/Turbo 多轮迭代译码占据绝大部分算力与片上 SRAM；商用芯片正是通过分层 OMS、固定宽度 K-Best 与 RB 级共享 Cholesky 压低功耗。"
                );
                ImGui::Separator();
                ImGui::SetNextItemWidth(S(110.0f));
                ImGui::SliderInt("ADC位宽##fxp", &g_fxp_adc_b, 4, 12);
                ImGui::SameLine();
                ImGui::SetNextItemWidth(S(110.0f));
                ImGui::SliderInt("LLR位宽##fxp", &g_fxp_llr_b, 4, 8);
                ImGui::SameLine();
                if (ImGui::Button("运行浮点 vs 定点实现损失扫频")) {
                    nr_sweep_fxp_loss(&g_nrcfg, g_has_probe ? &g_probe : nullptr, g_fxp_adc_b, g_fxp_llr_b, &g_fxp_sweep);
                }
                ImGui::SameLine();
                if (ImGui::Button("导出 Verilog/SV 测试向量 (.hex)")) {
                    if (nr_export_rtl_vectors(&g_nrcfg, &g_nr, ".") == 0)
                        snprintf(g_rtl_msg, sizeof(g_rtl_msg), "✓ 已导出 rtl_adc_in.hex / rtl_dmrs_est.hex / rtl_llr_out.hex / rtl_manifest.txt");
                    else
                        snprintf(g_rtl_msg, sizeof(g_rtl_msg), "✗ 导出失败");
                }
                if (g_rtl_msg[0]) ImGui::TextColored(ImVec4(0.35f, 0.95f, 0.72f, 1.0f), "%s", g_rtl_msg);
                if (g_fxp_sweep.valid) {
                    ImGui::TextColored(ImVec4(0.98f, 0.78f, 0.30f, 1.0f),
                        "实测定点实现损失 (Implementation Loss @ BLER=0.1, ADC %db / LLR %db): %.2f dB",
                        g_fxp_sweep.adc_bits, g_fxp_sweep.llr_bits, g_fxp_sweep.impl_loss_db);
                    if (ImPlot::BeginPlot("##FxpLossPlot", ImVec2(-1, std::max(S(165.0f), ImGui::GetContentRegionAvail().y - S(8.0f))))) {
                        ImPlot::SetupAxes("SNR (dB)", "BLER");
                        ImPlot::SetupAxisLimits(ImAxis_Y1, -0.05, 1.05);
                        ImPlot::PlotLine("浮点参考 (Float64)", g_fxp_sweep.snr_db, g_fxp_sweep.bler_float, NR_SWEEP_PTS);
                        ImPlot::PlotLine("芯片定点 (ADC+RAWCE+LLR)", g_fxp_sweep.snr_db, g_fxp_sweep.bler_fixed, NR_SWEEP_PTS);
                        ImPlot::EndPlot();
                    }
                    draw_chart_note(
                        "对比 64 位浮点黄金基准与指定 ADC/LLR 定点位宽的 BLER 曲线，两线在 BLER=0.1 处的水平间距即为芯片实现损失 (Implementation Loss)。",
                        "位宽过窄会同时引入 ADC 量化底噪（每少 1 bit 损失 6.02 dB SQNR）与 LLR 饱和截断误差，导致译码器误判；工程目标通常是将实现损失控制在 0.2~0.5 dB 内同时最小化 SRAM 面积。"
                    );
                }
                }

#endif /* EM3D_TEACHING_PANELS_HPP */
