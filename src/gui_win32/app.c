#include <windows.h>
#include <commdlg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "glcore.h"
#include "gfx.h"
#include "em3d/scene.h"
#include "em3d/rt3.h"
#include "render.h"
#include "ui.h"
#include "em3d/channel.h"
#include "em3d/interf.h"
#include "em3d/nr_phy.h"
#include "em3d/pdcch_rx.h"

#define WM_APP_DONE (WM_APP + 1)
#define WM_APP_SINR (WM_APP + 2)
#define WM_APP_NR   (WM_APP + 3)

/* ---------------- 全局状态 ---------------- */
static HWND  g_hw;
static HDC   g_dc;
static HGLRC g_rc;
static int   g_w = 1600, g_h = 950;
static int   g_running = 1;

static Scene   g_sc;
static Rt3    *g_sim;
static Rt3    *g_work;
static em3d_atomic_int g_cancel;
static volatile LONG g_busy;
static HANDLE  g_sim_th, g_sinr_th, g_nr_th;  /* 后台线程句柄, 退出时等待其结束 */
static Rt3Cfg  g_cfg;

/* 6 种传播机制任意组合独立开关 (映射至 g_cfg.prop_mask) */
static int g_p_los = 1, g_p_ref1 = 1, g_p_ref2 = 1, g_p_trans = 1, g_p_diff = 1, g_p_scat = 1;
static int g_pdcch_yp = 39827, g_pdcch_uniq = 7, g_pdcch_saved = 1;
static unsigned char g_nr_grid_vis[64 * 14];
static float g_nr_spec_vis[128];

static void sync_prop_mask(void) {
    unsigned m = 0;
    if (g_p_los)   m |= RT3_PROP_LOS;
    if (g_p_ref1)  m |= RT3_PROP_REFL1;
    if (g_p_ref2)  m |= RT3_PROP_REFL2;
    if (g_p_trans) m |= RT3_PROP_TRANS;
    if (g_p_diff)  m |= RT3_PROP_DIFF;
    if (g_p_scat)  m |= RT3_PROP_SCAT;
    g_cfg.prop_mask = m;
    g_cfg.diffraction = g_p_diff ? 1 : 0;
}

static Camera  g_cam;
static ViewOpts g_view;
static Ui     *g_ui;

static int    g_rxmode = 0;      /* 0=路径 1=网格 */
static int    g_res = 110;
static int    g_model = 1;       /* ModelId: 默认 3GPP UMa */
static int    g_model_los = 0;   /* 0 = NLOS */
static int    g_show_model = 1;
static PathList g_probe;
static ChanStats g_cst;
static int    g_has_probe;
static float  g_cir_tau[128], g_cir_pdb[128];
static int    g_cir_n;

/* ---------------- 物理层 BER / OFDM 状态 ---------------- */
#define BER_MC_N     9          /* 0..20 dB 每 2.5 dB 一点 */
#define BER_MC_BITS  200000     /* 每点仿真比特数 */
static int    g_phy_mod = MOD_QPSK;
static float  g_ber_hi = 20.0f;         /* Eb/N0 上限, 下限固定 0 dB */
static float  g_mcx[BER_MC_N], g_mcy[BER_MC_N];
static int    g_nmc;
static int    g_show_phy = 1;           /* B 键开关 */
static OfdmResult g_ofdm;               /* 探针驱动的 OFDM 结果 (含堆内存) */
static int    g_ofdm_ok;
static int    g_ofdm_mod = -1;
static int    g_ofdm_gen = -1;
static float  g_ofdm_tx = 1e30f;
static int    g_probe_gen;              /* 探针版本号, 变化时 OFDM 重算 */

static V3     g_ra, g_rb;
static float  g_time;
static wchar_t g_status[256] = L"就绪";

static void sinr_invalidate(void);
static void sync_heat(void);

/* ---------------- 干扰 / SINR 状态 ---------------- */
#define SINR_MAXSITE 4
static int    g_page = 0;               /* 中左面板: 0=物理层 BER 1=干扰 */
static int    g_fold_scene, g_fold_em, g_fold_sim, g_fold_view;  /* 右侧面板折叠状态 */
static int    g_fold_probe;             /* 信道探针面板折叠状态 */
static int    g_fold_pl;                /* 路径损耗面板折叠状态 */
static int    g_fold_phy;               /* 物理层 BER/干扰面板折叠状态 */
static int    g_fold_nr;                /* NR 接收链路面板折叠状态 */
/* 各面板的拖动偏移 (相对默认布局) */
static float  g_off_scene_x, g_off_scene_y;
static float  g_off_em_x, g_off_em_y;
static float  g_off_sim_x, g_off_sim_y;
static float  g_off_view_x, g_off_view_y;
static float  g_off_probe_x, g_off_probe_y;
static float  g_off_pl_x, g_off_pl_y;
static float  g_off_phy_x, g_off_phy_y;
static float  g_off_nr_x, g_off_nr_y;
static int    g_density_dirty;          /* 密度滑块改动待应用 */
static int     g_nsite = 3;              /* 同频基站数 (含主站) */
static float   g_site_off = 20.0f;       /* 邻站功率回退 dB */
static InterfCfg g_icfg = { 20.0f, 7.0f, 0.0f, 2000, 2, 1, 1 };
static int     g_isres = 48;             /* SINR 网格分辨率 */
static int     g_sinr_heat = 1;
static em3d_atomic_int g_ib;               /* SINR 计算进行中 */
static int     g_sinr_dirty;             /* 计算期间参数/场景变过 → 结果丢弃 */
static InterfResult g_int;
static unsigned g_sinr_hash;              /* 结果对应的参数指纹 */
static int     g_sinr_ok, g_sinr_stale, g_sinr_res;
static float  *g_sinr_sorted;
static int     g_sinr_n;
static float   g_sinr_lo = -10.0f, g_sinr_hi = 30.0f;


/* ---------------- 5G NR 下行链路 (PDSCH) 状态 ---------------- */
/* 配置只在用户改动时重建; 结果由后台线程算好后整体接管,
   draw_nr_page 只读 g_nr, 因此绘图帧不会被仿真阻塞。 */
static NrCfg  g_nrcfg;
static int    g_nrcfg_inited;
static NrResult g_nr;
static int    g_nr_ok;
static int    g_nr_has_probe;
static int    g_nr_stale;
static int    g_nr_ntb = 4;
static float  g_nr_bler, g_nr_ber, g_nr_thr;
static volatile LONG g_nr_busy;

typedef struct {
    NrCfg    cfg;
    PathList pl;
    int      n_tb;
    NrResult res;
    int      ok;
    int      yp, uniq_cce, saved_cce;
} NrJob;

static void nrjob_free(NrJob *j) { free(j); }

static DWORD WINAPI nr_worker(LPVOID p) {
    NrJob *j = (NrJob *)p;
    j->ok = (nr_run_avg(&j->cfg, j->pl.n > 0 ? &j->pl : NULL, j->n_tb, &j->res) == 0);
    /* 同步执行同 Slot PDCCH 盲检与 Non-ovlp CCE 去重 */
    j->yp = pdcch_hash_y(0, 1, 0);
    PdcchCoreset cst = { 0, 48, 1, 2, 0, 2, 0 };
    PdcchCandi cands[4];
    memset(cands, 0, sizeof(cands));
    int als[4] = { 1, 1, 2, 4 };
    for (int i = 0; i < 4; i++) {
        cands[i].al = als[i]; cands[i].m_idx = i % 2; cands[i].m_max = 2;
        cands[i].cce_start = pdcch_candi_cce_start(cst.n_cce, als[i], cands[i].m_idx, cands[i].m_max, j->yp, 0);
    }
    PdcchCceEntry tbl[PDCCH_MAX_CCE];
    j->saved_cce = 0;
    j->uniq_cce = pdcch_build_non_ovlp_cce(&cst, cands, 4, tbl, &j->saved_cce);
    PostMessageW(g_hw, WM_APP_NR, (WPARAM)j, 0);
    return 0;
}

static void start_nr(void) {
    if (!g_nrcfg_inited) { nr_default_cfg(&g_nrcfg); g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 1; g_nrcfg.ce_mode = NR_CE_DFT; g_nrcfg.ne_mode = NR_NE_NR_BB; g_nrcfg.harq_mode = NR_HARQ_IR; g_nrcfg.max_retx = 4; g_nrcfg.ldpc_q_bits = 6; g_nrcfg_inited = 1; }
    if (g_nr_busy) return;
    if (!g_has_probe) wcscpy(g_status, L"NR 链路: 无探针, 按 P 放置探针后重算");
    NrJob *j = (NrJob *)calloc(1, sizeof *j);
    if (!j) return;
    j->cfg = g_nrcfg;
    j->n_tb = g_nr_ntb;
    j->pl.rx = g_probe.rx;
    j->pl.total_dbm = g_probe.total_dbm;
    if (g_probe.n > 0) j->pl = g_probe;
    g_nr_busy = 1;
    g_nr_stale = 0;
    wcscpy(g_status, L"NR 链路仿真中...");
    if (g_nr_th) { CloseHandle(g_nr_th); g_nr_th = NULL; }
    g_nr_th = CreateThread(NULL, 0, nr_worker, j, 0, NULL);
    if (!g_nr_th) { g_nr_busy = 0; nrjob_free(j); }
}

/* 输入 */
static int g_mx, g_my, g_down, g_pressed, g_released, g_wheel;
static int g_px_prev, g_py_prev;
static int g_rdown;
static int g_orbit, g_pan, g_drawroute;
static int g_shift, g_ctrl;
static wchar_t g_typed;
static int g_keydel, g_keyback;

/* ---------------- 字体字符集 ---------------- */
static const wchar_t *CHARSET =
    L"电磁波射线追踪模拟器场景城市街区随机建筑室内户型园区生成地图种子密度边长频率功率"
    L"最大反射透射极化垂直水平叠加方式相干非相干接收路径网格分辨率运行停止导出捕获系数"
    L"可视化显示射线热图描边阴影太阳方位高度角曝光自由空间参考拟合分箱均值路径损耗距离"
    L"覆盖率有效点附加损耗阴影衰落指数耗时节点命中结果统计参数设置视图重置相机俯视"
    L"发射机接收采样点无信号运行中已完成部分就绪请先仿真无法写入文件提示错误确定取消"
    L"米秒毫秒万千百十一二三四五六七八九零正负对数球面柱面扩展模型频段带宽增益天线"
    L"拖拽旋转滚轮缩放平移放置绘制左键右键中键切换视角保存打开配置关于帮助退出全屏"
    L"粗糙度金属度混凝土砖玻璃木材金属沥青草地石膏板材质建筑高度层数街道空地广场"
    L"信道冲激响应时延扩展多径衰落菲涅尔绕射散射地形植被标准对比验证测试基准性能"
    L"·σ…。「」个体依侧击初在墙失始字抽曲染查栋渲看稀算类败赖"
    L"下任双域外宏峡微想意照理界短站端终谷超郊都钳"
    L"°因处强总按探针鼠"
    L"深（）"
    L"×上不动卡口后吐吞围据洛物特用窄窗范蒙藏论调载过限隐驱"
    L"—与丢主前变同周噪回圆声布底弃当心或扰改新期缘谱邻门"
    L"情详"
    L"代估伴块坦尚座待敛星更未栅每源码符衡译资迭量链";

/* ---------------- WGL 初始化 ---------------- */
static HGLRC make_context(HDC dc, HGLRC share, int major, int minor) {
    if (p_wglCreateContextAttribsARB) {
        int at[] = {
            WGL_CONTEXT_MAJOR_VERSION_ARB, major,
            WGL_CONTEXT_MINOR_VERSION_ARB, minor,
            WGL_CONTEXT_PROFILE_MASK_ARB, WGL_CONTEXT_CORE_PROFILE_BIT_ARB,
            0
        };
        return p_wglCreateContextAttribsARB(dc, share, at);
    }
    return wglCreateContext(dc);
}

static int init_gl(HWND hw) {
    /* 1. 临时窗口 +  legacy context, 用于加载 WGL 扩展 */
    WNDCLASSA wc; memset(&wc, 0, sizeof wc);
    wc.lpfnWndProc = DefWindowProcA;
    wc.hInstance = GetModuleHandleA(NULL);
    wc.lpszClassName = "gl_dummy";
    RegisterClassA(&wc);
    HWND dummy = CreateWindowA("gl_dummy", "", WS_OVERLAPPEDWINDOW, 0, 0, 64, 64,
                               NULL, NULL, wc.hInstance, NULL);
    HDC ddc = GetDC(dummy);
    PIXELFORMATDESCRIPTOR pfd; memset(&pfd, 0, sizeof pfd);
    pfd.nSize = sizeof pfd; pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA; pfd.cColorBits = 32; pfd.cDepthBits = 24;
    int pf = ChoosePixelFormat(ddc, &pfd);
    SetPixelFormat(ddc, pf, &pfd);
    HGLRC drc = wglCreateContext(ddc);
    wglMakeCurrent(ddc, drc);
    gl_load_wgl(ddc);

    /* 2. 真实窗口的像素格式 (尽量 MSAA) */
    g_dc = GetDC(hw);
    int chosen = 0;
    UINT nfmt = 0;
    if (p_wglChoosePixelFormatARB) {
        int ia[] = {
            WGL_DRAW_TO_WINDOW_ARB, GL_TRUE,
            WGL_SUPPORT_OPENGL_ARB, GL_TRUE,
            WGL_DOUBLE_BUFFER_ARB, GL_TRUE,
            WGL_PIXEL_TYPE_ARB, WGL_TYPE_RGBA_ARB,
            WGL_COLOR_BITS_ARB, 32,
            WGL_DEPTH_BITS_ARB, 24,
            WGL_STENCIL_BITS_ARB, 8,
            WGL_SAMPLE_BUFFERS_ARB, 1,
            WGL_SAMPLES_ARB, 4,
            0
        };
        if (p_wglChoosePixelFormatARB(g_dc, ia, NULL, 1, &chosen, &nfmt) && nfmt) {
            DescribePixelFormat(g_dc, chosen, sizeof pfd, &pfd);
            SetPixelFormat(g_dc, chosen, &pfd);
        } else chosen = 0;
    }
    if (!chosen) {
        pf = ChoosePixelFormat(g_dc, &pfd);
        DescribePixelFormat(g_dc, pf, sizeof pfd, &pfd);
        SetPixelFormat(g_dc, pf, &pfd);
    }

    g_rc = make_context(g_dc, drc, 3, 3);
    if (!g_rc) g_rc = make_context(g_dc, drc, 4, 5);
    wglMakeCurrent(g_dc, g_rc);

    wglDeleteContext(drc);
    ReleaseDC(dummy, ddc);
    DestroyWindow(dummy);
    UnregisterClassA("gl_dummy", wc.hInstance);

    if (!g_rc) return -1;
    if (gl_load() != 0) return -1;
    if (p_wglSwapIntervalEXT) p_wglSwapIntervalEXT(1);
    return 0;
}

/* ---------------- 场景 / 仿真 ---------------- */
static void regen(int newseed) {
    /* 干扰计算在工作线程里只读场景, 期间禁止重建几何 */
    if (g_busy || g_ib) return;
    static float prev_size = -1.0f;
    unsigned seed = g_sc.seed;
    if (newseed) seed = (unsigned)(GetTickCount64() ^ (unsigned)(rand() << 7));
    scene_generate(&g_sc, g_sc.mode, seed, g_sc.density);
    render_upload(&g_sc);
    g_cfg.tx = v3(g_sc.size * 0.16f, g_sc.size * 0.5f, 12.0f);
    g_ra = v3(g_sc.size * 0.10f, g_sc.size * 0.5f, g_cfg.rx_h);
    g_rb = v3(g_sc.size * 0.92f, g_sc.size * 0.5f, g_cfg.rx_h);
    if (prev_size != g_sc.size) {
        g_cam.target = v3(g_sc.size * 0.5f, g_sc.size * 0.5f, 8.0f);
        g_cam.dist = g_sc.size * 1.25f;
        prev_size = g_sc.size;
    }
    if (g_sim) { rt3_destroy(g_sim); g_sim = NULL; }
    /* 场景变了, 旧探针/OFDM 结果失效 */
    if (g_has_probe) {
        memset(&g_probe, 0, sizeof(g_probe));
        g_has_probe = 0; g_cir_n = 0;
        memset(&g_cst, 0, sizeof g_cst);
        g_probe_gen++;
    }
    if (g_ofdm.nsc > 0 || g_ofdm.snr_db) phy_ofdm_free(&g_ofdm);
    g_ofdm_ok = 0; g_ofdm_mod = -1; g_ofdm_gen = -1;
    /* 场景变了, SINR 结果失效 */
    sinr_invalidate();
    sync_heat();
    swprintf(g_status, 256, L"场景已生成: %d 栋建筑 / %d 三角形, 种子 %u",
             g_sc.nbld, g_sc.ntri, seed);
}

static DWORD WINAPI worker(LPVOID p) {
    Rt3 *r = (Rt3 *)p;
    rt3_run(r, &g_cancel);
    PostMessageW(g_hw, WM_APP_DONE, (WPARAM)r, 0);
    return 0;
}

static void start_sim(void) {
    if (g_busy) return;
    if (g_sim_th) { CloseHandle(g_sim_th); g_sim_th = NULL; }
    Rt3 *r = rt3_create(&g_sc, &g_cfg);
    if (!r) return;
    if (g_rxmode == 0) rt3_rx_route(r, g_ra, g_rb, 260);
    else rt3_rx_grid(r, g_res, g_cfg.rx_h);
    g_cancel = 0;
    g_busy = 1;
    g_work = r;
    wcscpy(g_status, L"仿真运行中...");
    g_sim_th = CreateThread(NULL, 0, worker, r, 0, NULL);
    if (!g_sim_th) { g_busy = 0; g_work = NULL; rt3_destroy(r); }
}

static void export_csv(void) {
    if (!g_sim) { swprintf(g_status, 256, L"请先运行仿真"); return; }
    wchar_t fn[MAX_PATH] = L"path_loss_3d.csv";
    OPENFILENAMEW of; memset(&of, 0, sizeof of);
    of.lStructSize = sizeof of;
    of.hwndOwner = g_hw;
    of.lpstrFilter = L"CSV (*.csv)\0*.csv\0\0";
    of.lpstrFile = fn; of.nMaxFile = MAX_PATH;
    of.lpstrDefExt = L"csv";
    of.Flags = OFN_OVERWRITEPROMPT;
    if (!GetSaveFileNameW(&of)) return;
    FILE *f = _wfopen(fn, L"w");
    if (!f) { swprintf(g_status, 256, L"无法写入文件"); return; }
    Rx3 *rx = rt3_rx(g_sim);
    fprintf(f, "index,x_m,y_m,z_m,distance_m,PL_dB,Prx_dBm,FSPL_dB,n_rays\n");
    for (int i = 0; i < rx->n; i++) {
        fprintf(f, "%d,%.4f,%.4f,%.4f,%.4f,", i, rx->pt[i].x, rx->pt[i].y, rx->pt[i].z, rx->dist[i]);
        if (rx->pl[i] == rx->pl[i]) fprintf(f, "%.4f,%.4f", rx->pl[i], rx->prx[i]);
        else fprintf(f, "NaN,NaN");
        fprintf(f, ",%.4f,%d\n", rt3_fspl(g_sim, rx->dist[i]), rx->nray[i]);
    }
    fclose(f);
    swprintf(g_status, 256, L"已导出 %d 个采样点", rx->n);
}

/* ---------------- 物理层: 蒙特卡洛 / OFDM ---------------- */
/* 只在点击按钮时调用; 结果缓存在 g_mcx/g_mcy, 每帧仅读取 */
static void ber_run_mc(void) {
    PhyMcCfg c;
    c.mod = g_phy_mod;
    c.nbits = BER_MC_BITS;
    c.seed = 20261201u;              /* 固定种子: 结果可复现 */
    c.fading = 0;
    float hi = g_ber_hi;
    if (!(hi > 0.0f)) hi = 20.0f;
    g_nmc = 0;
    for (int i = 0; i < BER_MC_N; i++) {
        float e = hi * (float)i / (float)(BER_MC_N - 1);
        float b = phy_ber_mc(&c, e);
        g_mcx[g_nmc] = e;
        g_mcy[g_nmc] = b;
        g_nmc++;
    }
    swprintf(g_status, 256, L"蒙特卡洛完成: %s, %d 点 × %d 比特",
             phy_mod_name(g_phy_mod), g_nmc, BER_MC_BITS);
}

/* 每子载波噪声功率: kTB + 噪声系数. B = nsc*scs, NF = 7 dB */
static float ofdm_noise_dbm(const OfdmCfg *c) {
    double bw = (double)c->nsc * (double)c->scs_khz * 1e3;
    if (!(bw > 0.0)) bw = 1e6;
    return (float)(-174.0 + 10.0 * log10(bw) + 7.0);
}

/* 由探针 PathList 驱动 OFDM; 仅在探针 / 调制 / 发射功率变化时重算 */
static void ofdm_rebuild(void) {
    if (!g_has_probe || g_probe.n <= 0) {
        if (g_ofdm_ok || g_ofdm.nsc > 0) phy_ofdm_free(&g_ofdm);
        g_ofdm_ok = 0;
        g_ofdm_gen = -1;
        g_ofdm_mod = -1;
        return;
    }
    if (g_ofdm_ok && g_ofdm_gen == g_probe_gen &&
        g_ofdm_mod == g_phy_mod && g_ofdm_tx == g_cfg.tx_dbm)
        return;                                  /* 无变化, 不重算 */
    OfdmCfg c;
    c.nsc = 64;
    c.scs_khz = 15.0f;
    c.cp_us = 4.7f;
    c.mod = g_phy_mod;
    c.noise_dbm = ofdm_noise_dbm(&c);
    g_ofdm_ok = (phy_ofdm(&g_probe, &c, g_cfg.tx_dbm, &g_ofdm) == 0);
    g_ofdm_mod = g_phy_mod;
    g_ofdm_gen = g_probe_gen;
    g_ofdm_tx = g_cfg.tx_dbm;
}

/* ---------------- 干扰 / SINR: 站点布局与后台计算 ---------------- */
/* 主站 = g_cfg.tx; 邻站均布在以场景中心为圆心的圆周上, 等功率回退
   g_site_off dB。位置同时用于追踪与 3D 标记, 保证两者一致。 */
static int site_positions(V3 *out) {
    if (!out) return 0;
    int n = g_nsite;
    if (n < 1) n = 1;
    if (n > SINR_MAXSITE) n = SINR_MAXSITE;
    out[0] = g_cfg.tx;
    float R = g_sc.size * 0.34f;
    float cx = g_sc.size * 0.5f, cy = g_sc.size * 0.5f;
    for (int i = 1; i < n; i++) {
        float a = 2.0f * PI3 * (float)i / (float)n + 0.4f;
        V3 p = v3(cx + R * cosf(a), cy + R * sinf(a), g_cfg.tx.z);
        /* 落在楼里会把射线困住: 抬到楼顶之上 */
        for (int k = 0; k < 8 && scene_inside(&g_sc, p); k++) p.z += 6.0f;
        out[i] = p;
    }
    return n;
}

/* 结果与场景/参数绑定, 任一变化都应丢弃 */
static void sinr_invalidate(void) {
    if (g_ib) { g_sinr_dirty = 1; return; }   /* 计算中: 回调里丢弃 */
    interf_free(&g_int);
    g_sinr_ok = 0; g_sinr_stale = 1; g_sinr_res = 0; g_sinr_n = 0;
    g_sinr_dirty = 0;
    render_heat_src(NULL, 0, 0.0f, 0.0f, 0);  /* 立即摘掉悬垂的热图数据源 */
    sync_heat();
}

typedef struct {
    TxSite       sites[SINR_MAXSITE];
    int          nsites;
    V3          *pts;
    int          n;
    InterfCfg    cfg;
    InterfResult res;
} SinrJob;

/* 计算期间场景只读: regen() 会因 g_ib 提前返回, 因此直接引用 g_sc 安全。 */
static DWORD WINAPI sinr_worker(LPVOID p) {
    SinrJob *j = (SinrJob *)p;
    Rx3 rx; memset(&rx, 0, sizeof rx);
    rx.pt = j->pts; rx.n = j->n;
    if (interf_compute(&g_sc, j->sites, j->nsites, &rx, &j->cfg, &j->res) != 0)
        interf_free(&j->res);
    PostMessageW(g_hw, WM_APP_SINR, (WPARAM)j, 0);
    return 0;
}

static void start_sinr(void) {
    if (g_ib || g_busy) return;
    int res = g_isres;
    if (res < 16) res = 16;
    if (res > 120) res = 120;
    SinrJob *j = (SinrJob *)calloc(1, sizeof *j);
    if (!j) return;
    j->pts = (V3 *)malloc((size_t)(res * res) * sizeof(V3));
    if (!j->pts) { free(j); return; }
    float step = g_sc.size / (float)res;
    int k = 0;
    for (int b = 0; b < res; b++)
        for (int a = 0; a < res; a++)
            j->pts[k++] = v3(((float)a + 0.5f) * step, ((float)b + 0.5f) * step, g_cfg.rx_h);
    j->n = res * res;
    V3 sp[SINR_MAXSITE];
    j->nsites = site_positions(sp);
    for (int i = 0; i < j->nsites; i++) {
        j->sites[i].pos = sp[i];
        j->sites[i].freq_ghz = g_cfg.freq_ghz;
        j->sites[i].tx_dbm = (i == 0) ? g_cfg.tx_dbm : g_cfg.tx_dbm - g_site_off;
        j->sites[i].tx_gain = 0.0f;
        j->sites[i].id = i;
    }
    j->cfg = g_icfg;
    g_ib = 1;
    g_sinr_dirty = 0;
    wcscpy(g_status, L"干扰计算中...");
    if (g_sinr_th) { CloseHandle(g_sinr_th); g_sinr_th = NULL; }
    g_sinr_th = CreateThread(NULL, 0, sinr_worker, j, 0, NULL);
    if (!g_sinr_th) { g_ib = 0; free(j->pts); free(j); }
}

/* 热图数据源同步: 仅在"指针/分辨率/色标范围"变化时才重传。
   不能只比较布尔状态: 重新计算 SINR 时 sinr_adopt() 会先释放旧的 g_int,
   若仍以布尔值判重就会跳过登记, 热图源依旧指向已释放内存 → 下一帧崩溃。 */
static const float *g_heat_src_prev = NULL;
static int   g_heat_res_prev = 0;
static float g_heat_lo_prev = 0.0f, g_heat_hi_prev = 0.0f;
static void sync_heat(void) {
    const float *src = (g_sinr_heat && g_sinr_ok && g_sinr_res > 0 && g_int.sinr_db)
                       ? g_int.sinr_db : NULL;
    int res = src ? g_sinr_res : 0;
    float lo = src ? g_sinr_lo : 0.0f, hi = src ? g_sinr_hi : 0.0f;
    if (src == g_heat_src_prev && res == g_heat_res_prev &&
        (!src || (lo == g_heat_lo_prev && hi == g_heat_hi_prev)))
        return;
    render_heat_src(src, res, lo, hi, src ? 1 : 0);
    g_heat_src_prev = src; g_heat_res_prev = res;
    g_heat_lo_prev = lo; g_heat_hi_prev = hi;
}


static void cam_clamp(void) {
    if (g_cam.pitch < 0.06f) g_cam.pitch = 0.06f;
    if (g_cam.pitch > 1.50f) g_cam.pitch = 1.50f;
    if (g_cam.dist < 8.0f) g_cam.dist = 8.0f;
    if (g_cam.dist > g_sc.size * 6.0f) g_cam.dist = g_sc.size * 6.0f;
}

static V3 ground_pick(int mx, int my, float z) {
    V3 o, d;
    render_screen_ray(&g_cam, g_w, g_h, mx, my, &o, &d);
    if (fabsf(d.z) > 1e-6f) {
        float t = (z - o.z) / d.z;
        if (t > 0) return ad(o, ml(d, t));
    }
    return v3(g_sc.size * 0.5f, g_sc.size * 0.5f, z);
}

/* ---------------- 中左面板第 1 页: 物理层 BER ---------------- */
static void draw_phy_page(float bx, float by, float bw, float bh) {
    /* 标题不与上方页签重名, 折叠时只剩这一条标题栏; 标题栏可拖动 */
    float fpx = bx + g_off_phy_x, fpy = by + g_off_phy_y;
    ui_panel_fold_move(g_ui, &fpx, &fpy, bw, bh, L"BER 与 OFDM 详情", &g_fold_phy);
    g_off_phy_x = fpx - bx; g_off_phy_y = fpy - by;
    if (g_fold_phy) return;
    float ix = fpx + 12.0f, iw = bw - 24.0f;
    float yy = fpy + 34.0f;
    int compact = (iw < 400.0f);
    /* 调制下拉 + 蒙特卡洛按钮 (同一行) */
    const wchar_t *mods[MOD_COUNT];
    static const wchar_t *MOD_W[4] = { L"BPSK", L"QPSK", L"16-QAM", L"64-QAM" };
    for (int i = 0; i < MOD_COUNT && i < 4; i++) mods[i] = MOD_W[i];
    float cw2 = iw * 0.56f;
    if (cw2 > 260.0f) cw2 = 260.0f;
    int mod = g_phy_mod;
    if (ui_combo(g_ui, L"调制", ix, yy, cw2, &mod, mods, MOD_COUNT)) {
        g_phy_mod = mod;
        g_nmc = 0;                        /* 理论曲线变了, 散点作废 */
    }
    if (ui_button_ex(g_ui, L"蒙特卡洛", L"蒙特卡洛", ix + cw2 + 8.0f, yy + 12.0f,
                     iw - cw2 - 8.0f, 24.0f, 1, (iw - cw2 - 8.0f) >= 56.0f))
        ber_run_mc();
    yy += 34.0f;

    /* Eb/N0 上限 (下限固定 0 dB) */
    ui_slider(g_ui, L"Eb/N0 上限", ix, yy, iw, &g_ber_hi, 4.0f, 30.0f, L"%.0f dB");
    yy += 34.0f;

    /* 理论曲线开关: 面板太窄放不下两个勾选框时, 只隐藏控件而不改行为 —— 与显隐一致 */
    static int show_awgn = 1, show_ray = 1;
    if (!compact) {
        ui_check(g_ui, L"AWGN", ix, yy, &show_awgn);
        ui_check(g_ui, L"Rayleigh", ix + 84.0f, yy, &show_ray);
        yy += 24.0f;
    } else {
        show_awgn = 1; show_ray = 1;   /* 无控件可切换 → 固定显示两条理论曲线 */
    }

    /* 指标/提示文字 (两行, 图表下方留 30) */
    wchar_t l1[160], l2[160];
    if (g_ofdm_ok && g_ofdm.nsc > 0) {
        swprintf(l1, 160, L"OFDM %d 子载波: BER %.2e   EVM %.1f%%   吞吐 %.2f Mbps",
                 g_ofdm.nsc, (double)g_ofdm.ber, (double)g_ofdm.evm_pct,
                 (double)g_ofdm.throughput_mbps);
        swprintf(l2, 160, L"SNR均 %.1f dB   时延扩展 %.1f ns   CP 4.7us  %s",
                 (double)g_ofdm.snr_mean_db, (double)g_ofdm.delay_spread_ns,
                 g_ofdm.isi_free ? L"无 ISI" : L"有 ISI");
    } else if (g_has_probe) {
        wcscpy(l1, L"探针处无有效径, OFDM 不可用");
        l2[0] = 0;
    } else {
        wcscpy(l1, L"按 P 放置探针, 由多径 CIR 驱动 OFDM");
        l2[0] = 0;
    }
    l1[159] = 0; l2[159] = 0;

    const float mh = 30.0f;
    float chh = fpy + bh - 8.0f - mh - yy;
    if (chh < 78.0f) chh = 78.0f;
    int side = (iw >= 300.0f);            /* 并排(较宽) / 上下叠放(极窄) */
    if (side) {
        float gap = 10.0f;
        float cwid = (iw - gap) * 0.5f;
        ui_ber(g_ui, ix, yy, cwid, chh, g_phy_mod, 0.0f, g_ber_hi,
               g_mcx, g_mcy, g_nmc, show_awgn, show_ray);
        float ox = ix + cwid + gap;
        ui_ofdm(g_ui, ox, yy, cwid, chh, g_ofdm_ok ? &g_ofdm : NULL);
        ui_label(g_ui, ox, yy + chh + 3.0f, l1, 11.0f, 0.72f);
        if (l2[0]) ui_label(g_ui, ox, yy + chh + 16.0f, l2, 11.0f, 0.72f);
    } else {
        float h1 = chh * 0.52f;
        if (h1 < 78.0f) h1 = 78.0f;
        float h2 = chh - h1 - 10.0f;
        if (h2 < 74.0f) { h2 = 74.0f; h1 = chh - h2 - 10.0f; }
        ui_ber(g_ui, ix, yy, iw, h1, g_phy_mod, 0.0f, g_ber_hi,
               g_mcx, g_mcy, g_nmc, show_awgn, show_ray);
        float oy = yy + h1 + 10.0f;
        ui_ofdm(g_ui, ix, oy, iw, h2, g_ofdm_ok ? &g_ofdm : NULL);
        ui_label(g_ui, ix, oy + h2 + 3.0f, l1, 11.0f, 0.72f);
        if (l2[0]) ui_label(g_ui, ix, oy + h2 + 16.0f, l2, 11.0f, 0.72f);
    }
}

/* ---------------- 中左面板第 3 页: 5G NR 下行接收机链路 ---------------- */
/* 真接收机口径: TB→CRC→分段→LDPC→速率匹配→加扰→调制→DM-RS 信道估计
   →均衡→LLR→解扰→解速率匹配→译码→CRC 判决。每个环节的中间量都画出来。 */
static void draw_nr_page(float bx, float by, float bw, float bh) {
    if (!g_nrcfg_inited) {
        nr_default_cfg(&g_nrcfg);
        g_nrcfg.n_rx = 2; g_nrcfg.n_layers = 1;
        g_nrcfg.ce_mode = NR_CE_DFT; g_nrcfg.ne_mode = NR_NE_NR_BB;
        g_nrcfg.harq_mode = NR_HARQ_IR; g_nrcfg.max_retx = 4; g_nrcfg.ldpc_q_bits = 6;
        g_nrcfg_inited = 1;
    }
    float fpx = bx + g_off_nr_x, fpy = by + g_off_nr_y;
    ui_panel_fold_move(g_ui, &fpx, &fpy, bw, bh, L"5G NR 融合基带全链路 (实时射线驱动)", &g_fold_nr);
    g_off_nr_x = fpx - bx; g_off_nr_y = fpy - by;
    if (g_fold_nr) return;

    float ix = fpx + 12.0f, iw = bw - 24.0f;
    float yy = fpy + 34.0f;

    /* ---- 行 1: MCS / PRB / SNR / INR ---- */
    float cw4 = (iw - 24.0f) * 0.25f;
    int mcs = g_nrcfg.mcs;
    if (ui_slideri(g_ui, L"MCS", ix, yy, cw4, &mcs, 0, 27) && mcs != g_nrcfg.mcs) { g_nrcfg.mcs = mcs; g_nr_stale = 1; }
    int prb = g_nrcfg.n_prb;
    if (ui_slideri(g_ui, L"PRB", ix + (cw4 + 8.0f), yy, cw4, &prb, 4, 24) && prb != g_nrcfg.n_prb) { g_nrcfg.n_prb = prb; g_nr_stale = 1; }
    float snr = (float)g_nrcfg.snr_db;
    if (ui_slider(g_ui, L"SNR", ix + (cw4 + 8.0f) * 2.0f, yy, cw4, &snr, -4.0f, 28.0f, L"%.0fdB")) { g_nrcfg.snr_db = snr; g_nr_stale = 1; }
    float inr = (g_nrcfg.interf_inr_db > -50.0) ? (float)g_nrcfg.interf_inr_db : 0.0f;
    if (ui_slider(g_ui, L"色噪INR", ix + (cw4 + 8.0f) * 3.0f, yy, cw4, &inr, 0.0f, 16.0f, L"%.0fdB")) {
        g_nrcfg.interf_inr_db = (inr > 0.5f) ? (double)inr : -100.0;
        g_nr_stale = 1;
    }
    yy += 32.0f;

    /* ---- 行 2: CE / NE / MIMO / LDPC位宽 / HARQ ---- */
    float cw5 = (iw - 32.0f) * 0.20f;
    const wchar_t *ce_items[]   = { L"Ideal", L"LS", L"DFT-RAWCE", L"LMMSE" };
    const wchar_t *ne_items[]   = { L"Fused IRC", L"传统 MRC" };
    const wchar_t *mimo_items[] = { L"ZF", L"MMSE", L"PDS-RML" };
    const wchar_t *q_items[]    = { L"Float", L"Q8", L"Q6", L"Q4" };
    const wchar_t *hq_items[]   = { L"无HARQ", L"HARQ-CC", L"HARQ-IR" };

    int ce = g_nrcfg.ce_mode;
    if (ui_combo(g_ui, L"CE", ix, yy, cw5, &ce, ce_items, 4)) { g_nrcfg.ce_mode = ce; g_nr_stale = 1; }
    int mrc = g_nrcfg.mrc_en ? 1 : 0;
    if (ui_combo(g_ui, L"NE", ix + (cw5 + 8.0f), yy, cw5, &mrc, ne_items, 2)) { g_nrcfg.mrc_en = mrc; g_nr_stale = 1; }
    int eq = g_nrcfg.eq_mode;
    if (ui_combo(g_ui, L"MIMO", ix + (cw5 + 8.0f) * 2.0f, yy, cw5, &eq, mimo_items, 3)) { g_nrcfg.eq_mode = eq; g_nr_stale = 1; }
    int qi = (g_nrcfg.ldpc_q_bits == 0) ? 0 : (g_nrcfg.ldpc_q_bits == 8 ? 1 : (g_nrcfg.ldpc_q_bits == 6 ? 2 : 3));
    if (ui_combo(g_ui, L"LDPC", ix + (cw5 + 8.0f) * 3.0f, yy, cw5, &qi, q_items, 4)) {
        int qmap[4] = { 0, 8, 6, 4 };
        g_nrcfg.ldpc_q_bits = qmap[qi]; g_nr_stale = 1;
    }
    int hq = g_nrcfg.harq_mode;
    if (ui_combo(g_ui, L"HARQ", ix + (cw5 + 8.0f) * 4.0f, yy, cw5, &hq, hq_items, 3)) {
        g_nrcfg.harq_mode = hq; g_nrcfg.max_retx = (hq == NR_HARQ_NONE) ? 1 : 4; g_nr_stale = 1;
    }
    yy += 32.0f;

    /* ---- 行 3: 定时同步 + 2x2 MIMO + 运行按钮 ---- */
    int t0 = g_nrcfg.remove_tau0;
    if (ui_check(g_ui, L"首径同步(tau0)", ix, yy + 3.0f, &t0)) { g_nrcfg.remove_tau0 = t0; g_nr_stale = 1; }
    int lay2 = (g_nrcfg.n_layers == 2);
    if (ui_check(g_ui, L"2x2双流", ix + 130.0f, yy + 3.0f, &lay2)) { g_nrcfg.n_layers = lay2 ? 2 : 1; g_nrcfg.n_rx = 2; g_nr_stale = 1; }
    float rbw = 112.0f;
    if (ui_button_ex(g_ui, L"运行链路", g_nr_busy ? L"实算中..." : L"运行全链路",
                     ix + iw - rbw, yy, rbw, 24.0f, 1, !g_nr_busy))
        start_nr();
    yy += 29.0f;

    /* ---- 汇总行: 全链路实测指标 + PDCCH ---- */
    wchar_t sum[256];
    if (g_nr_ok) {
        swprintf(sum, 256,
                 L"TBS %d BG%d Zc%d | NMSE %.1fdB | EVM %.1f%% SINR %.1fdB | BLER %.2f 吞吐 %.2fMbps | PDCCH Yp=%d 省%dCCE",
                 g_nr.tbs, g_nr.bg, g_nr.zc, g_nr.ce_mse_db, g_nr.evm_pct, g_nr.post_sinr_db,
                 (double)g_nr_bler, (double)g_nr_thr, g_pdcch_yp, g_pdcch_saved);
    } else {
        swprintf(sum, 256, L"点击「运行全链路」由 3D 射线追踪真实多径直接驱动 5G NR 融合基带");
    }
    sum[255] = 0;
    gfx_text_clip(ix, yy, iw, sum, 11.0f, 0.58f, 0.78f, 0.90f, 1);
    yy += 16.0f;

    /* ---- 6 大算法环节实时图表 (3 列 x 2 行) ---- */
    float gap = 8.0f;
    float cw3 = (iw - gap * 2.0f) / 3.0f;
    float chh = fpy + bh - 8.0f - yy;
    if (chh < 96.0f) chh = 96.0f;
    float rh = (chh - gap) * 0.5f;
    if (rh < 88.0f) rh = 88.0f;

    const NrResult *r = g_nr_ok ? &g_nr : NULL;
    float x0 = ix, y0 = yy;
    float x1 = ix + cw3 + gap, x2 = ix + (cw3 + gap) * 2.0f;

    ui_gridmap(g_ui, x0, y0, cw3, rh, r ? g_nr_grid_vis : NULL, 64, 14);
    ui_hest(g_ui, x1, y0, cw3, rh, r ? r->h_true_mag : NULL, r ? r->h_est_mag : NULL,
            r ? r->n_sc_vis : 0, NULL, NULL, 0);
    ui_scatter(g_ui, x2, y0, cw3, rh, r ? r->const_i : NULL, r ? r->const_q : NULL,
               r ? r->const_err : NULL, r ? r->n_const : 0);

    float y1b = y0 + rh + gap;
    ui_spectrum(g_ui, x0, y1b, cw3, rh, r ? g_nr_spec_vis : NULL,
                r ? r->h_true_mag : NULL, r ? r->n_sc_vis : 0);
    ui_llrhist(g_ui, x1, y1b, cw3, rh, r ? r->llr_hist_x : NULL,
               r ? r->llr_hist_y : NULL, r ? 24 : 0);
    ui_conv(g_ui, x2, y1b, cw3, rh, r ? r->conv_wts : NULL,
            r ? r->conv_n : 0, r ? r->crc_ok : 0);
}

/* ---------------- 中左面板第 2 页: 同频干扰 SINR ---------------- */
/* 影响 SINR 结果的全部输入 (场景 + 站点 + 信道). 变化即判定结果过期。 */
static unsigned sinr_params_hash(void) {
    unsigned h = 2166136261u;
    float f[10];
    f[0] = g_cfg.freq_ghz;   f[1] = g_cfg.tx_dbm;  f[2] = g_cfg.rx_h;
    f[3] = g_cfg.tx.x;       f[4] = g_cfg.tx.y;    f[5] = g_cfg.tx.z;
    f[6] = g_site_off;       f[7] = g_icfg.bw_mhz;
    f[8] = g_icfg.noise_fig_db; f[9] = g_icfg.sinr_thresh_db;
    for (int i = 0; i < 10; i++) {
        unsigned b; memcpy(&b, &f[i], sizeof b);
        h = (h ^ b) * 16777619u;
    }
    unsigned g[4] = { (unsigned)g_nsite, (unsigned)g_sc.seed,
                      (unsigned)g_sc.mode, (unsigned)g_sc.size };
    for (int i = 0; i < 4; i++) h = (h ^ g[i]) * 16777619u;
    return h;
}

/* 结果接管: 排序样本 + 色标范围 */
static void sinr_adopt(SinrJob *j) {
    interf_free(&g_int);
    sync_heat();          /* 先摘掉指向旧缓冲的热图源, 再接管新结果 */
    g_int = j->res;
    memset(&j->res, 0, sizeof j->res);
    g_sinr_ok = (g_int.sinr_db != NULL);
    g_sinr_res = g_int.n > 0 ? (int)(sqrtf((float)g_int.n) + 0.5f) : 0;
    if (g_sinr_res * g_sinr_res != g_int.n) g_sinr_res = 0;
    g_sinr_n = 0;
    if (g_sinr_ok) {
        float *s = (float *)realloc(g_sinr_sorted, (size_t)g_int.n * sizeof(float));
        if (s) {
            g_sinr_sorted = s;
            g_sinr_n = ui_sorted_finite(g_int.sinr_db, g_int.n, s, g_int.n);
        }
    }
    g_sinr_lo = -10.0f; g_sinr_hi = 30.0f;
    if (g_sinr_n > 0) {
        float a = isfinite(g_int.sinr_p5) ? g_int.sinr_p5 : g_sinr_sorted[0];
        float b = isfinite(g_int.sinr_p95) ? g_int.sinr_p95 : g_sinr_sorted[g_sinr_n - 1];
        if (b - a < 10.0f) { float c = (a + b) * 0.5f; a = c - 5.0f; b = c + 5.0f; }
        g_sinr_lo = a - 2.0f;
        g_sinr_hi = b + 2.0f;
    }
    g_sinr_stale = 0;
    g_sinr_hash = sinr_params_hash();
    sync_heat();
}

static void draw_interf_page(float bx, float by, float bw, float bh) {
    float fpx = bx + g_off_phy_x, fpy = by + g_off_phy_y;
    ui_panel_fold_move(g_ui, &fpx, &fpy, bw, bh, L"SINR 覆盖详情", &g_fold_phy);
    g_off_phy_x = fpx - bx; g_off_phy_y = fpy - by;
    if (g_fold_phy) return;
    float ix = fpx + 12.0f, iw = bw - 24.0f;
    float yy = fpy + 34.0f;
    float half = iw * 0.5f - 4.0f;

    if (ui_slideri(g_ui, L"基站数", ix, yy, half, &g_nsite, 1, SINR_MAXSITE)) { }
    if (ui_slider(g_ui, L"邻站回退", ix + half + 8.0f, yy, half, &g_site_off,
                  0.0f, 40.0f, L"%.0f dB")) { }
    yy += 32.0f;
    if (ui_slider(g_ui, L"带宽", ix, yy, half, &g_icfg.bw_mhz, 1.0f, 100.0f, L"%.0f MHz")) { }
    if (ui_slider(g_ui, L"噪声系数", ix + half + 8.0f, yy, half, &g_icfg.noise_fig_db,
                  0.0f, 15.0f, L"%.1f dB")) { }
    yy += 32.0f;
    if (ui_slider(g_ui, L"SINR 门限", ix, yy, half, &g_icfg.sinr_thresh_db,
                  -10.0f, 20.0f, L"%.0f dB")) { }
    float rs = (float)g_isres;
    if (ui_slider(g_ui, L"网格", ix + half + 8.0f, yy, half, &rs, 24.0f, 96.0f, L"%.0f")) {
        int nr = (int)rs;
        if (nr != g_isres) { g_isres = nr; }
    }
    yy += 34.0f;

    /* 计算按钮 + 热图开关 */
    int busy = (g_ib != 0);
    float btnw = iw * 0.46f;
    if (btnw > iw - 140.0f) btnw = iw - 140.0f;   /* 给右侧勾选框留出位置 */
    if (btnw < 84.0f) btnw = 84.0f;
    if (ui_button_ex(g_ui, L"计算 SINR", busy ? L"计算中..." : L"计算 SINR",
                     ix, yy, btnw, 28, 1, !busy && !g_busy))
        start_sinr();
    ui_check(g_ui, L"SINR 热图", ix + btnw + 10.0f, yy + 4.0f, &g_sinr_heat);
    yy += 36.0f;

    /* 统计文字 */
    wchar_t l1[192], l2[192], l3[192];
    int stale = g_sinr_ok && g_sinr_hash != sinr_params_hash();
    if (g_sinr_ok) {
        swprintf(l1, 192, L"覆盖 %.1f%%   均值 %.1f dB   边缘 P5 %.1f dB   中位 %.1f dB",
                 (double)g_int.coverage * 100, (double)g_int.sinr_mean,
                 (double)g_int.sinr_p5, (double)g_int.sinr_p50);
        swprintf(l2, 192, L"P95 %.1f dB   频谱效率 %.2f bps/Hz   有效点 %d/%d   %d 基站",
                 (double)g_int.sinr_p95, (double)g_int.se_mean,
                 g_int.nvalid, g_int.n, g_nsite);
        if (stale)
            swprintf(l3, 192, L"参数已变, 结果已过期 — 请重新计算 (噪声底 %.1f dBm)",
                     (double)g_int.noise_dbm);
        else
            swprintf(l3, 192, L"噪声底 %.1f dBm   网格 %dx%d   SINR 热图 %s",
                     (double)g_int.noise_dbm, g_sinr_res, g_sinr_res,
                     g_sinr_heat ? L"开" : L"关");
    } else {
        wcscpy(l1, L"按「计算 SINR」在同频多基站下合成干扰与覆盖");
        wcscpy(l2, L"主站 = 当前 Tx (Ctrl+左键改位置), 邻站均布于场景中心圆周");
        swprintf(l3, 192, L"噪声底 %.1f dBm (带宽 %.0f MHz / NF %.1f dB)",
                 (double)interf_noise_dbm(&g_icfg), (double)g_icfg.bw_mhz,
                 (double)g_icfg.noise_fig_db);
    }
    l1[191] = l2[191] = l3[191] = 0;
    ui_label(g_ui, ix, yy, l1, 11.0f, 0.74f);
    ui_label(g_ui, ix, yy + 15.0f, l2, 11.0f, 0.58f);
    ui_label(g_ui, ix, yy + 30.0f, l3, 11.0f, stale ? 0.95f : 0.46f);
    yy += 46.0f;

    float chh = fpy + bh - 10.0f - yy;
    if (chh < 90.0f) chh = 90.0f;
    ui_cdf(g_ui, ix, yy, iw, chh,
           g_sinr_ok ? g_sinr_sorted : NULL, g_sinr_n, g_icfg.sinr_thresh_db);
}

/* ---------------- UI 布局 ---------------- */
static void draw_ui(void) {
    UiInput in; memset(&in, 0, sizeof in);
    in.mx = g_mx; in.my = g_my;
    in.down = g_down; in.pressed = g_pressed; in.released = g_released;
    in.wheel = g_wheel; in.typed = g_typed;
    in.key_back = g_keyback; in.key_del = g_keydel;
    ui_begin(g_ui, g_w, g_h, &in);

    const float PW = 336.0f;
    float px = (float)g_w - PW - 12.0f;
    float y = 12.0f;
    const float LW = PW - 24.0f;
    float x = px + 12.0f;

    /* --- 场景 --- */
    {
        float sxp = px + g_off_scene_x, syp = y + g_off_scene_y;
        float ph = ui_panel_fold_move(g_ui, &sxp, &syp, PW, 204, L"场景与任意几何体", &g_fold_scene);
        g_off_scene_x = sxp - px;
        g_off_scene_y = syp - y;
        if (!g_fold_scene) {
            float yy = syp + 34;
            x = sxp + 12.0f;
            const wchar_t *modes[] = { L"城市街区", L"随机建筑", L"室内户型", L"园区", L"曲面园区" };
            int m = (int)g_sc.mode;
            if (ui_combo(g_ui, L"类型", x, yy, LW, &m, modes, 5)) {
                g_sc.mode = (SceneMode)m; regen(0);
            }
            yy += 34;
            if (ui_slider(g_ui, L"建筑密度", x, yy, LW, &g_sc.density, 0.1f, 1.0f, L"%.2f"))
                g_density_dirty = 1;
            /* 拖动过程不重建几何, 松手后一次性应用, 保证"改了就能看到" */
            if (g_density_dirty && !g_down && !g_busy && !g_ib) {
                g_density_dirty = 0;
                regen(0);
            }
            yy += 34;
            float sz = g_sc.size;
            if (ui_slider(g_ui, L"地图边长", x, yy, LW, &sz, 60.0f, 600.0f, L"%.0f m")) {
                g_sc.size = sz; regen(0);
            }
            yy += 36;
            /* 仿真/干扰计算进行中禁止重建几何 (regen 会直接返回, 用禁用态如实反馈) */
            int busy = (g_busy != 0 || g_ib != 0);
            if (ui_button_ex(g_ui, L"生成地图", L"生成地图", x, yy, LW * 0.5f - 4, 28, 1, !busy))
                regen(0);
            if (ui_button_ex(g_ui, L"随机种子", L"随机种子", x + LW * 0.5f + 4, yy,
                             LW * 0.5f - 4, 28, 0, !busy))
                regen(1);
            yy += 34;
            float bw4 = (LW - 12.0f) * 0.25f;
            if (ui_button_ex(g_ui, L"+圆柱", L"+圆柱", x, yy, bw4, 24, 0, !busy)) {
                scene_add_cylinder(&g_sc, g_sc.size * 0.48f, g_sc.size * 0.45f, 8.0f, 26.0f, 20, M_GLASS);
                render_upload(&g_sc); sinr_invalidate();
            }
            if (ui_button_ex(g_ui, L"+球体", L"+球体", x + (bw4 + 4), yy, bw4, 24, 0, !busy)) {
                scene_add_sphere(&g_sc, g_sc.size * 0.58f, g_sc.size * 0.52f, 10.0f, 9.0f, 10, 16, M_METAL);
                render_upload(&g_sc); sinr_invalidate();
            }
            if (ui_button_ex(g_ui, L"+棱锥", L"+棱锥", x + (bw4 + 4) * 2, yy, bw4, 24, 0, !busy)) {
                scene_add_cone(&g_sc, g_sc.size * 0.36f, g_sc.size * 0.58f, 9.0f, 22.0f, 12, M_CONCRETE);
                render_upload(&g_sc); sinr_invalidate();
            }
            if (ui_button_ex(g_ui, L"导入OBJ", L"导入OBJ", x + (bw4 + 4) * 3, yy, bw4, 24, 1, !busy)) {
                char fn[MAX_PATH] = {0};
                OPENFILENAMEA ofn; memset(&ofn, 0, sizeof(ofn));
                ofn.lStructSize = sizeof(ofn); ofn.hwndOwner = g_hw;
                ofn.lpstrFilter = "Wavefront OBJ (*.obj)\0*.obj\0All (*.*)\0*.*\0";
                ofn.lpstrFile = fn; ofn.nMaxFile = MAX_PATH;
                ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST;
                if (GetOpenFileNameA(&ofn)) {
                    int ntri = scene_load_obj(&g_sc, fn, M_CONCRETE, 1.0f, v3(g_sc.size * 0.5f, g_sc.size * 0.5f, 0.0f));
                    if (ntri > 0) { render_upload(&g_sc); sinr_invalidate(); swprintf(g_status, 256, L"已导入 OBJ 网格 (%d 三角面)", ntri); }
                }
            }
        }
        y += ph + 12;
    }

    /* --- 电磁参数 --- */
    {
        float sxp = px + g_off_em_x, syp = y + g_off_em_y;
        float ph = ui_panel_fold_move(g_ui, &sxp, &syp, PW, 326, L"电磁参数与传播组合", &g_fold_em);
        g_off_em_x = sxp - px; g_off_em_y = syp - y;
        x = sxp + 12.0f;
        if (!g_fold_em) {
            float yy = syp + 34;
            ui_slider(g_ui, L"频率", x, yy, LW, &g_cfg.freq_ghz, 0.4f, 60.0f, L"%.2f GHz"); yy += 32;
            ui_slider(g_ui, L"发射功率", x, yy, LW, &g_cfg.tx_dbm, -10.0f, 50.0f, L"%.0f dBm"); yy += 32;
            float nr = (float)g_cfg.nrays;
            if (ui_slider(g_ui, L"射线数", x, yy, LW, &nr, 500.0f, 60000.0f, L"%.0f"))
                g_cfg.nrays = (int)nr;
            yy += 32;
            ui_slideri(g_ui, L"最大反射", x, yy, LW, &g_cfg.max_ref, 0, 8); yy += 32;
            ui_slideri(g_ui, L"最大透射", x, yy, LW, &g_cfg.max_trans, 0, 6); yy += 32;
            const wchar_t *pols[] = { L"垂直极化 (TE)", L"水平极化 (TM)" };
            ui_combo(g_ui, L"极化", x, yy, LW * 0.48f, &g_cfg.pol, pols, 2);
            const wchar_t *sums[] = { L"功率叠加", L"相干叠加" };
            ui_combo(g_ui, L"叠加", x + LW * 0.52f, yy, LW * 0.48f, &g_cfg.coherent, sums, 2);
            yy += 34;
            ui_slider(g_ui, L"Tx 高度", x, yy, LW, &g_cfg.tx.z, 0.5f, 80.0f, L"%.1f m");
            yy += 30;
            float cw3p = LW * 0.33f;
            int chg = 0;
            chg |= ui_check(g_ui, L"LOS", x, yy, &g_p_los);
            chg |= ui_check(g_ui, L"1阶反", x + cw3p, yy, &g_p_ref1);
            chg |= ui_check(g_ui, L"2阶反", x + cw3p * 2, yy, &g_p_ref2);
            yy += 24;
            chg |= ui_check(g_ui, L"穿透", x, yy, &g_p_trans);
            chg |= ui_check(g_ui, L"绕射", x + cw3p, yy, &g_p_diff);
            chg |= ui_check(g_ui, L"散射", x + cw3p * 2, yy, &g_p_scat);
            if (chg) sync_prop_mask();
        }
        y += ph + 12;
    }

    /* --- 仿真 --- */
    {
        float sxp = px + g_off_sim_x, syp = y + g_off_sim_y;
        float ph = ui_panel_fold_move(g_ui, &sxp, &syp, PW, 152, L"仿真", &g_fold_sim);
        g_off_sim_x = sxp - px; g_off_sim_y = syp - y;
        x = sxp + 12.0f;
        if (!g_fold_sim) {
            float yy = syp + 34;
            const wchar_t *rm[] = { L"路径采样", L"网格热图" };
            ui_combo(g_ui, L"接收", x, yy, LW * 0.48f, &g_rxmode, rm, 2);
            float rs = (float)g_res;
            if (ui_slider(g_ui, L"分辨率", x + LW * 0.52f, yy, LW * 0.48f, &rs, 24.0f, 200.0f, L"%.0f"))
                g_res = (int)rs;
            yy += 36;
            ui_slider(g_ui, L"Rx 高度", x, yy, LW, &g_cfg.rx_h, 0.5f, 30.0f, L"%.1f m"); yy += 36;
            /* "运行仿真" 忙碌时仅改文案, 身份保持 L"运行仿真" 不变, 按下-松开才会命中 */
            if (ui_button_ex(g_ui, L"运行仿真", g_busy ? L"计算中..." : L"运行仿真",
                             x, yy, LW * 0.5f - 4, 30, 1, !g_busy))
                start_sim();
            if (ui_button_ex(g_ui, L"停止", L"停止", x + LW * 0.5f + 4, yy,
                             LW * 0.25f - 4, 30, 0, g_busy)) {
                g_cancel = 1; wcscpy(g_status, L"正在停止...");
            }
            if (ui_button_ex(g_ui, L"导出", L"导出", x + LW * 0.75f + 4, yy,
                             LW * 0.25f - 8, 30, 0, g_sim != NULL))
                export_csv();
        }
        y += ph + 12;
    }

    /* --- 可视化 --- */
    {
        float vh = (float)g_h - y - 12.0f;
        if (vh < 120) vh = 120;
        float sxp = px + g_off_view_x, syp = y + g_off_view_y;
        float ph = ui_panel_fold_move(g_ui, &sxp, &syp, PW, vh, L"可视化", &g_fold_view);
        g_off_view_x = sxp - px; g_off_view_y = syp - y;
        x = sxp + 12.0f;
        if (!g_fold_view) {
            float yy = syp + 34;
            float half = LW * 0.5f - 4;
            ui_check(g_ui, L"射线", x, yy, &g_view.show_rays);
            ui_check(g_ui, L"热图", x + half + 8, yy, &g_view.show_heat);
            yy += 26;
            ui_check(g_ui, L"网格", x, yy, &g_view.show_grid);
            ui_check(g_ui, L"描边", x + half + 8, yy, &g_view.show_edges);
            yy += 26;
            ui_check(g_ui, L"阴影", x, yy, &g_view.shadows);
            ui_check(g_ui, L"绕射", x + half + 8, yy, &g_cfg.diffraction);
            yy += 28;
            /* 四个滑块两列排布, 960 高以下窗口也能完整放进面板 */
            ui_slider(g_ui, L"太阳方位", x, yy, half, &g_view.sun_az, 0.0f, 6.283f, L"%.2f");
            ui_slider(g_ui, L"太阳高度", x + half + 8, yy, half, &g_view.sun_el, 0.12f, 1.5f, L"%.2f");
            yy += 32;
            ui_slider(g_ui, L"曝光", x, yy, half, &g_view.exposure, 0.3f, 2.5f, L"%.2f");
            float st = (float)g_view.ray_stride;
            if (ui_slider(g_ui, L"射线抽稀", x + half + 8, yy, half, &st, 1.0f, 40.0f, L"%.0f"))
                g_view.ray_stride = (int)st;
            yy += 32;
            if (ui_button(g_ui, L"重置视角", x, yy, LW * 0.5f - 4, 26, 0)) {
                g_cam.yaw = 0.7f; g_cam.pitch = 0.34f;
                g_cam.dist = g_sc.size * 1.25f;
                g_cam.target = v3(g_sc.size * 0.5f, g_sc.size * 0.5f, 8.0f);
            }
            if (ui_button(g_ui, L"俯视", x + LW * 0.5f + 4, yy, LW * 0.5f - 4, 26, 0)) {
                g_cam.pitch = 1.45f; g_cam.dist = g_sc.size * 1.1f;
            }
        }
        y += ph + 12;
    }

    /* --- 左上角标题 --- */
    gfx2_round(12, 12, 372, 62, 10, 0.055f, 0.07f, 0.095f, 0.88f);
    gfx2_round_border(12, 12, 372, 62, 10, 1, 0.16f, 0.2f, 0.26f, 1);
    gfx_text(26, 22, L"电磁波射线追踪模拟器", 19, 0.90f, 0.94f, 0.98f, 1);
    gfx_text(26, 48, L"3D Ray Tracing · OpenGL · 零依赖", 12, 0.45f, 0.55f, 0.65f, 1);

    /* --- 信道探针面板 --- */
    if (g_has_probe) {
        float ppx = 12.0f + g_off_probe_x, ppy = 86.0f + g_off_probe_y;
        ui_panel_fold_move(g_ui, &ppx, &ppy, 400, 262, L"信道探针", &g_fold_probe);
        g_off_probe_x = ppx - 12.0f; g_off_probe_y = ppy - 86.0f;
        if (!g_fold_probe) {
            if (g_cst.npath > 0) {
                ui_cir(g_ui, 12, 118, 400, 152, g_cir_tau, g_cir_pdb, g_cir_n, g_probe.total_dbm);
            } else {
                gfx2_rect(24, 128, 376, 132, 0.04f, 0.05f, 0.07f, 0.9f);
                gfx_text(48, 180, L"探针处无信号（深度阴影区）", 14, 0.85f, 0.55f, 0.35f, 1);
                gfx_text(48, 206, L"换个位置按 P 重试", 12, 0.5f, 0.58f, 0.66f, 1);
            }
            wchar_t pb[160];
            swprintf(pb, 160, L"RMS 时延扩展 %.2f ns   平均附加 %.2f ns",
                     g_cst.rms_delay_ns, g_cst.mean_excess_ns);
            gfx_text(24, 276, pb, 12, 0.62f, 0.72f, 0.82f, 1);
            swprintf(pb, 160, L"K 因子 %.1f dB   方位扩展 %.1f°   相干带宽 %.2f MHz",
                     g_cst.k_factor_db, g_cst.ang_spread_deg, g_cst.coh_bw_mhz);
            gfx_text(24, 294, pb, 12, 0.62f, 0.72f, 0.82f, 1);
            swprintf(pb, 160, L"最强径 %.1f dBm   最大附加时延 %.1f ns",
                     g_cst.strongest_dbm, g_cst.max_excess_ns);
            gfx_text(24, 312, pb, 12, 0.62f, 0.72f, 0.82f, 1);
        }
    }

    /* --- 中左面板: 物理层 BER / 同频干扰 双页 --- */
    ofdm_rebuild();
    /* PL 面板顶: 折叠时只剩标题栏, 中间面板可顺势变高 */
    float cw = 620, ch = 340;
    if (cw > g_w - PW - 60) cw = (float)g_w - PW - 60;
    if (cw < 320) cw = 320;
    float pl_top = g_fold_pl ? ((float)g_h - UI_PANEL_HDR - 12) : ((float)g_h - ch - 12);
    /* 中间面板底边: 面板被拖动后跟随其实际顶边, 但不被拖到上半屏时挤压 */
    if (!g_fold_pl) {
        float real_top = (float)g_h - ch - 12.0f + g_off_pl_y;
        if (real_top > pl_top) pl_top = real_top;
    }
    if (g_show_phy) {
        float bx = 424.0f;                       /* 探针面板右缘 412 + 12 */
        float bw = px - 12.0f - bx;
        float by = 12.0f;                        /* 与标题框错开 (标题框止于 x=384) */
        float bh = pl_top - 10.0f - by - 10.0f;
        if (bw < 230.0f || bh < 170.0f) {
            /* 空间不足: 只画一条提示, 不挤压既有面板 */
            gfx_text(bx, by + 6.0f, L"窗口过窄, 按 B 隐藏中间面板", 11,
                     0.55f, 0.62f, 0.70f, 1);
        } else {
            /* 页签: 三页共享同一块面板区域 */
            const wchar_t *tabs[3] = { L"NR 接收链路", L"物理层 BER", L"同频干扰 SINR" };
            float tw = (bw - 12.0f) / 3.0f;
            if (tw > 170.0f) tw = 170.0f;
            for (int i = 0; i < 3; i++) {
                if (ui_button(g_ui, tabs[i], bx + (float)i * (tw + 6.0f), by, tw, 26,
                              g_page == i))
                    g_page = i;
            }
            by += 32.0f;
            bh -= 32.0f;
            if (g_page == 0)      draw_nr_page(bx, by, bw, bh);
            else if (g_page == 1) draw_phy_page(bx, by, bw, bh);
            else                  draw_interf_page(bx, by, bw, bh);
        }
    }

    /* --- 左下角图表 --- */
    {
    /* 拖动偏移以展开态位置为基准, 折叠/展开不会让面板跳位 */
    float pl_base = (float)g_h - ch - 12.0f;
    float plx = 12.0f + g_off_pl_x, ply = pl_base + g_off_pl_y;
    ui_panel_fold_move(g_ui, &plx, &ply, cw, ch, L"路径损耗曲线", &g_fold_pl);
    g_off_pl_x = plx - 12.0f; g_off_pl_y = ply - pl_base;
    if (!g_fold_pl) {
        /* 标准模型对照控件 (面板内容首行, 不再压住标题栏的折叠热区) */
        float ry = ply + 36;
        static const wchar_t *MDL_W[4] = { L"3GPP UMi", L"3GPP UMa", L"ITU-R P.1411", L"COST-231" };
        ui_combo(g_ui, L"模型", plx + 12, ry, 168, &g_model, MDL_W, 4);
        ui_check(g_ui, L"LOS", plx + 192, ry + 4, &g_model_los);
        ui_check(g_ui, L"对照", plx + 260, ry + 4, &g_show_model);

        ModelCtx mc;
        mc.freq_ghz = g_cfg.freq_ghz;
        mc.hb_m = g_cfg.tx.z;
        mc.hm_m = g_cfg.rx_h;
        mc.scenario = SC_URBAN_MACRO;

        if (g_sim) {
            const Rt3Stats *st = rt3_stats(g_sim);
            float fspl_k = 20.0f * log10f(4.0f * PI3 / (C0 / (g_cfg.freq_ghz * 1e9f)));
            ui_chart(g_ui, plx, ply + 70, cw, ch - 102, rt3_rx(g_sim), st,
                     g_sc.size * 1.45f, fspl_k, 1, 1,
                     &mc, g_model, g_model_los, g_show_model);
            wchar_t b[256];
            swprintf(b, 256, L"覆盖 %.1f%%   平均 PL %.1f dB   n=%.2f   σ=%.2f dB   %.0f ms",
                     st->coverage * 100, st->pl_mean, st->fit_n, st->fit_sigma, st->elapsed_ms);
            gfx_text(plx + 12, ply + ch - 20, b, 12, 0.55f, 0.65f, 0.75f, 1);
        } else {
            gfx_text(plx + 24, ply + 170, L"点击右侧「运行仿真」生成 PL 曲线", 14, 0.45f, 0.52f, 0.60f, 1);
        }
    }
    }

    /* --- 状态栏 --- */
    gfx2_rect(0, (float)g_h - 26, (float)g_w, 26, 0.05f, 0.065f, 0.085f, 0.95f);
    gfx2_line(0, (float)g_h - 26, (float)g_w, (float)g_h - 26, 1, 0.16f, 0.2f, 0.26f, 1);
    gfx_text_clip(12, (float)g_h - 21, (float)g_w - 260, g_status, 13, 0.72f, 0.79f, 0.86f, 1);
    gfx_text((float)g_w - 430, (float)g_h - 21,
             L"左键旋转 · 滚轮缩放 · 右键平移 · Ctrl+左键放Tx · P探针 · G接收 · H热图 · I干扰",
             11, 0.42f, 0.50f, 0.58f, 1);

    ui_end(g_ui);
}

/* ---------------- 窗口过程 ---------------- */
static LRESULT CALLBACK wndproc(HWND hw, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
        case WM_SIZE:
            g_w = LOWORD(lp); g_h = HIWORD(lp);
            if (g_w < 1) g_w = 1;
            if (g_h < 1) g_h = 1;
            return 0;

        case WM_GETMINMAXINFO: {
            MINMAXINFO *mm = (MINMAXINFO *)lp;
            mm->ptMinTrackSize.x = 1100;
            mm->ptMinTrackSize.y = 720;
            return 0;
        }

        case WM_ERASEBKGND: return 1;

        case WM_MOUSEMOVE:
            g_mx = (short)LOWORD(lp); g_my = (short)HIWORD(lp);
            if (g_orbit) {
                g_cam.yaw -= (g_mx - g_px_prev) * 0.006f;
                g_cam.pitch += (g_my - g_py_prev) * 0.006f;
                cam_clamp();
            } else if (g_pan) {
                M4 vp = render_viewproj(g_w, g_h, &g_cam);
                (void)vp;
                V3 eye = render_campos(&g_cam);
                V3 f = nm(sb(g_cam.target, eye));
                V3 right = nm(cr(f, v3(0, 0, 1)));
                V3 up = cr(right, f);
                float k = g_cam.dist * 0.0016f;
                g_cam.target = ad(g_cam.target,
                    ad(ml(right, -(g_mx - g_px_prev) * k), ml(up, (g_my - g_py_prev) * k)));
            } else if (g_drawroute) {
                g_rb = ground_pick(g_mx, g_my, g_cfg.rx_h);
            }
            g_px_prev = g_mx; g_py_prev = g_my;
            return 0;

        case WM_LBUTTONDOWN:
            g_down = 1; g_pressed = 1;
            g_shift = (GetKeyState(VK_SHIFT) & 0x8000) != 0;
            g_ctrl = (GetKeyState(VK_CONTROL) & 0x8000) != 0;
            g_px_prev = g_mx = (short)LOWORD(lp);
            g_py_prev = g_my = (short)HIWORD(lp);
            SetCapture(hw);
            if (!ui_wants_mouse(g_ui)) {
                if (g_ctrl) {
                    V3 o, d;
                    render_screen_ray(&g_cam, g_w, g_h, g_mx, g_my, &o, &d);
                    float t; int ti; V3 n;
                    if (scene_hit(&g_sc, o, d, 1e6f, -1, &t, &ti, &n))
                        g_cfg.tx = ad(ad(o, ml(d, t)), ml(n, 0.6f));
                    else
                        g_cfg.tx = ground_pick(g_mx, g_my, 2.0f);
                } else if (g_shift) {
                    g_drawroute = 1;
                    g_ra = ground_pick(g_mx, g_my, g_cfg.rx_h);
                    g_rb = g_ra;
                } else g_orbit = 1;
            }
            return 0;

        case WM_LBUTTONUP:
            g_down = 0; g_released = 1;
            g_orbit = g_pan = g_drawroute = 0;
            ReleaseCapture();
            return 0;

        case WM_RBUTTONDOWN:
            g_rdown = 1;
            g_px_prev = (short)LOWORD(lp); g_py_prev = (short)HIWORD(lp);
            if (!ui_wants_mouse(g_ui)) g_pan = 1;
            SetCapture(hw);
            return 0;

        case WM_RBUTTONUP:
            g_rdown = 0; g_pan = 0;
            ReleaseCapture();
            return 0;

        case WM_MOUSEWHEEL: {
            int d = GET_WHEEL_DELTA_WPARAM(wp);
            g_cam.dist *= (d > 0) ? 0.88f : 1.136f;
            cam_clamp();
            return 0;
        }

        case WM_KEYDOWN:
            g_shift = (GetKeyState(VK_SHIFT) & 0x8000) != 0;
            g_ctrl = (GetKeyState(VK_CONTROL) & 0x8000) != 0;
            if (wp == VK_BACK) g_keyback = 1;
            if (wp == VK_DELETE) g_keydel = 1;
            if (wp == VK_ESCAPE) g_running = 0;
            if (wp == 'R' && !g_ctrl) regen(1);
            if (wp == 'M' && !g_ctrl) {
                g_sc.mode = (SceneMode)(((int)g_sc.mode + 1) % 5);
                regen(0);
            }
            if (wp == 'G' && !g_ctrl) {
                g_rxmode = !g_rxmode;
                swprintf(g_status, 256, L"接收模式: %s", g_rxmode ? L"网格热图" : L"路径采样");
            }
            if (wp == 'H' && !g_ctrl) g_view.show_heat = !g_view.show_heat;
            if (wp == 'B' && !g_ctrl) g_show_phy = !g_show_phy;
            if (wp == 'I' && !g_ctrl) { g_show_phy = 1; g_page = 2; }
            if (wp == 'V' && !g_ctrl) g_view.show_rays = !g_view.show_rays;
            if (wp == 'P' && !g_ctrl) {
                V3 pp = ground_pick(g_mx, g_my, g_cfg.rx_h);
                memset(&g_probe, 0, sizeof(g_probe));
                rt3_probe(&g_sc, &g_cfg, pp, &g_probe);
                chan_stats(&g_probe, &g_cst);
                g_cir_n = chan_cir_bins(&g_probe, 0.0f, g_cir_tau, g_cir_pdb, 128);
                g_has_probe = 1;
                g_probe_gen++;              /* 通知 OFDM 重算 */
                g_nr_stale = 1;             /* 探针变了, NR 链路结果过期 */
                swprintf(g_status, 256,
                    L"探针 (%.0f, %.0f): %d 径  RMS时延扩展 %.1f ns  K=%.1f dB  相干带宽 %.2f MHz",
                    pp.x, pp.y, g_cst.npath, g_cst.rms_delay_ns,
                    g_cst.k_factor_db, g_cst.coh_bw_mhz);
            }
            if (wp == VK_SPACE) { if (!g_busy) start_sim(); }
            return 0;

        case WM_KEYUP:
            g_shift = (GetKeyState(VK_SHIFT) & 0x8000) != 0;
            g_ctrl = (GetKeyState(VK_CONTROL) & 0x8000) != 0;
            return 0;

        case WM_CHAR:
            if (wp >= 32) g_typed = (wchar_t)wp;
            return 0;

        case WM_APP_DONE: {
            Rt3 *r = (Rt3 *)wp;
            if (g_sim) rt3_destroy(g_sim);
            g_sim = r; g_work = NULL; g_busy = 0;
            const Rt3Stats *st = rt3_stats(r);
            if (g_cancel) swprintf(g_status, 256, L"已停止 (部分结果)");
            else swprintf(g_status, 256,
                L"完成: 覆盖率 %.1f%%  平均 PL %.1f dB  n=%.2f  σ=%.2f dB  耗时 %.0f ms",
                st->coverage * 100, st->pl_mean, st->fit_n, st->fit_sigma, st->elapsed_ms);
            return 0;
        }

        case WM_APP_NR: {
            NrJob *j = (NrJob *)wp;
            g_nr_busy = 0;
            if (j && j->ok) {
                g_nr = j->res;
                g_nr_ok = 1;
                g_nr_has_probe = (j->pl.n > 0);
                g_nr_bler = (float)j->res.bler;
                g_nr_ber  = (float)j->res.ber;
                g_nr_thr  = (float)j->res.throughput_mbps;
                g_pdcch_yp    = j->yp;
                g_pdcch_uniq  = j->uniq_cce;
                g_pdcch_saved = j->saved_cce;
                for (int sc = 0; sc < g_nr.n_sc_vis && sc < 128; sc++) {
                    float m = g_nr.h_true_mag[sc];
                    g_nr_spec_vis[sc] = 20.0f * log10f(m > 1e-4f ? m : 1e-4f);
                }
                for (int r = 0; r < 64; r++) {
                    for (int s = 0; s < 14; s++) {
                        g_nr_grid_vis[r * 14 + s] = (s == 2 && (r % 2 == 0)) ? 1u : 2u;
                    }
                }
            }
            nrjob_free(j);
            return 0;
        }
        case WM_APP_SINR: {
            SinrJob *j = (SinrJob *)wp;
            g_ib = 0;
            if (j) {
                if (j->res.sinr_db && !g_sinr_dirty) {
                    sinr_adopt(j);
                    swprintf(g_status, 256,
                        L"SINR 完成: 覆盖 %.1f%%  P50 %.1f dB  频谱效率 %.2f bps/Hz  %d 基站 / %d 点",
                        (double)g_int.coverage * 100, (double)g_int.sinr_p50,
                        (double)g_int.se_mean, j->nsites, j->n);
                } else {
                    swprintf(g_status, 256, L"SINR 计算失败或参数已变, 结果丢弃");
                }
                interf_free(&j->res);
                free(j->pts);
                free(j);
            }
            g_sinr_dirty = 0;
            return 0;
        }

        case WM_DESTROY:
            g_running = 0;
            return 0;
    }
    return DefWindowProcW(hw, msg, wp, lp);
}

/* ---------------- 入口 ---------------- */
int app_run(HINSTANCE hi) {
    /* Per-Monitor V2 DPI 感知, 避免高缩放屏下画面被拉伸模糊 */
    HMODULE u32 = GetModuleHandleW(L"user32.dll");
    typedef BOOL (WINAPI *PF_SetCtx)(HANDLE);
    PF_SetCtx setctx = (PF_SetCtx)(void *)GetProcAddress(u32, "SetProcessDpiAwarenessContext");
    if (setctx) setctx((HANDLE)-4);   /* DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2 */
    else SetProcessDPIAware();
    srand((unsigned)GetTickCount64());

    WNDCLASSW wc; memset(&wc, 0, sizeof wc);
    wc.lpfnWndProc = wndproc;
    wc.hInstance = hi;
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.lpszClassName = L"EM3D";
    wc.style = CS_OWNDC;
    RegisterClassW(&wc);

    RECT wa;
    SystemParametersInfoW(SPI_GETWORKAREA, 0, &wa, 0);
    int ww = wa.right - wa.left, wh = wa.bottom - wa.top;
    int winw = ww < 1600 ? ww : 1600;
    int winh = wh < 950 ? wh : 950;
    if (winw < 1100) winw = 1100;
    if (winh < 720) winh = 720;

    g_hw = CreateWindowW(L"EM3D", L"电磁波射线追踪模拟器 3D",
                         WS_OVERLAPPEDWINDOW,
                         wa.left + (ww - winw) / 2, wa.top + (wh - winh) / 2,
                         winw, winh,
                         NULL, NULL, hi, NULL);
    if (!g_hw) return 1;

    if (init_gl(g_hw) != 0) {
        MessageBoxW(g_hw, L"OpenGL 3.3 初始化失败。", L"错误", MB_OK);
        return 1;
    }

    if (gfx_font_init(CHARSET) != 0) {
        MessageBoxW(g_hw, L"字体初始化失败。", L"错误", MB_OK);
        return 1;
    }
    if (render_init() != 0) {
        MessageBoxW(g_hw, L"渲染器初始化失败 (查看 stderr)。", L"错误", MB_OK);
        return 1;
    }
    g_ui = ui_create();

    /* 默认配置 */
    memset(&g_cfg, 0, sizeof g_cfg);
    g_cfg.freq_ghz = 2.4f;
    g_cfg.tx_dbm = 30.0f;
    g_cfg.nrays = 12000;
    g_cfg.max_ref = 3;
    g_cfg.max_trans = 2;
    g_cfg.pol = 0;
    g_cfg.coherent = 0;
    g_cfg.capture = 1.0f;
    g_cfg.thresh_db = -70.0f;
    g_cfg.rx_h = 1.5f;
    g_cfg.diffraction = 1;
    g_cfg.tx = v3(32, 100, 12);

    g_view.show_rays = 1;
    g_view.show_heat = 1;
    g_view.show_grid = 1;
    g_view.show_edges = 1;
    g_view.shadows = 1;
    g_view.sun_az = 0.9f;
    g_view.sun_el = 0.85f;
    g_view.ray_stride = 3;
    g_view.exposure = 1.0f;

    g_cam.yaw = 0.7f; g_cam.pitch = 0.34f; g_cam.fov = 1.00f;
    scene_init(&g_sc, 200.0f);
    g_sc.mode = SC_CITY;
    g_sc.density = 0.78f;
    g_sc.seed = 20261130u;
    regen(0);

    ShowWindow(g_hw, SW_SHOW);
    UpdateWindow(g_hw);

    LARGE_INTEGER freq, t0, t1;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&t0);

    while (g_running) {
        MSG m;
        g_pressed = g_released = g_wheel = 0;
        g_typed = 0; g_keyback = g_keydel = 0;
        while (PeekMessageW(&m, NULL, 0, 0, PM_REMOVE)) {
            if (m.message == WM_QUIT) { g_running = 0; break; }
            TranslateMessage(&m);
            DispatchMessageW(&m);
        }
        if (!g_running) break;

        QueryPerformanceCounter(&t1);
        g_time = (float)((double)(t1.QuadPart - t0.QuadPart) / (double)freq.QuadPart);

        glViewport(0, 0, g_w, g_h);
        const Viz3 *viz = g_busy ? rt3_viz(g_work) : (g_sim ? rt3_viz(g_sim) : NULL);
        const Rx3 *rx = g_sim ? rt3_rx(g_sim) : NULL;
        /* 站点标记: 主站 + 干扰邻站 (与 SINR 计算所用位置一致) */
        V3 txmarks[SINR_MAXSITE];
        int ntxm = site_positions(txmarks);
        sync_heat();
        render_frame(g_w, g_h, &g_cam, &g_sc, viz, rx, g_rxmode, &g_view,
                     txmarks, ntxm, g_ra, g_rb, g_time);

        gfx2_begin(g_w, g_h);
        draw_ui();
        gfx2_end();

        SwapBuffers(g_dc);
    }

    /* 后台线程必须先真正退出并排空结果消息, 否则释放场景后线程仍在读写 g_sc */
    if (g_sim_th) {
        if (g_busy) g_cancel = 1;
        WaitForSingleObject(g_sim_th, 5000);
        CloseHandle(g_sim_th);
        g_sim_th = NULL;
    }
    if (g_sinr_th) {
        WaitForSingleObject(g_sinr_th, 5000);
        CloseHandle(g_sinr_th);
        g_sinr_th = NULL;
    }
    if (g_nr_th) {
        WaitForSingleObject(g_nr_th, 10000);
        CloseHandle(g_nr_th);
        g_nr_th = NULL;
    }
    {
        MSG m;
        while (PeekMessageW(&m, NULL, WM_APP_DONE, WM_APP_NR, PM_REMOVE))
            DispatchMessageW(&m);      /* 让回调完成资源接管或释放 */
    }
    g_busy = 0; g_ib = 0; g_work = NULL;
    sync_heat();
    render_heat_src(NULL, 0, 0.0f, 0.0f, 0);
    interf_free(&g_int);
    free(g_sinr_sorted);
    memset(&g_probe, 0, sizeof(g_probe));
    /* flat struct */
    phy_ofdm_free(&g_ofdm);
    if (g_sim) rt3_destroy(g_sim);
    if (g_work) rt3_destroy(g_work);
    ui_destroy(g_ui);
    render_free();
    gfx_font_free();
    scene_free(&g_sc);
    wglMakeCurrent(NULL, NULL);
    wglDeleteContext(g_rc);
    ReleaseDC(g_hw, g_dc);
    DestroyWindow(g_hw);
    return 0;
}