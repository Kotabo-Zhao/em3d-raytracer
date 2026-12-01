#ifndef UI_H
#define UI_H

#include "gfx.h"
#include "em3d/rt3.h"
#include "em3d/models.h"
#include "em3d/phy_legacy.h"

/* 每帧输入快照 (由 app 填充) */
typedef struct {
    int mx, my;          /* 鼠标像素坐标, 原点左上 */
    int down;            /* 左键当前按下 */
    int pressed;         /* 本帧按下 */
    int released;        /* 本帧释放 */
    int wheel;           /* 本帧滚轮增量 */
    int key_del, key_back;
    wchar_t typed;       /* 本帧输入字符, 0 表示无 */
} UiInput;

typedef struct Ui Ui;

Ui  *ui_create(void);
void ui_destroy(Ui *u);
void ui_begin(Ui *u, int w, int h, const UiInput *in);
void ui_end(Ui *u);
/* 鼠标是否被 UI 占用(相机不应响应) */
int  ui_wants_mouse(const Ui *u);
int  ui_wants_key(const Ui *u);

/* 容器 */
void ui_panel(Ui *u, float x, float y, float w, float h, const wchar_t *title);
/* 可折叠面板: 点击标题栏切换 *collapsed。返回面板实际高度 (折叠时为标题栏高度)。
   *collapsed 为 NULL 时等同于 ui_panel 并返回 h。
   调用方应在展开时才绘制内容, 并把下一个面板下移 返回高度 + 间距。 */
float ui_panel_fold(Ui *u, float x, float y, float w, float h,
                    const wchar_t *title, int *collapsed);
/* 同上, 但标题栏可拖动: 拖动会改写 px/py; 原地按下-松开(未移动)才切换折叠。
   调用方用返回高度排版内容, 内容坐标应使用调用后的 px/py。 */
float ui_panel_fold_move(Ui *u, float *x, float *y, float w, float h,
                         const wchar_t *title, int *collapsed);
/* 折叠面板的标题栏高度 (供布局计算) */
#define UI_PANEL_HDR 34.0f
void ui_label(Ui *u, float x, float y, const wchar_t *s, float size, float bright);
void ui_sep(Ui *u, float x, float y, float w);

/* 控件: 返回 1 表示本帧值被改变 / 被点击 */
int  ui_button(Ui *u, const wchar_t *label, float x, float y, float w, float h, int accent);
/* key 固定控件身份 (不随动态文本变化), label 为显示文本; enabled=0 时置灰且点击无效 */
int  ui_button_ex(Ui *u, const wchar_t *key, const wchar_t *label,
                  float x, float y, float w, float h, int accent, int enabled);
int  ui_slider(Ui *u, const wchar_t *label, float x, float y, float w,
               float *val, float lo, float hi, const wchar_t *fmt);
int  ui_slideri(Ui *u, const wchar_t *label, float x, float y, float w,
                int *val, int lo, int hi);
int  ui_check(Ui *u, const wchar_t *label, float x, float y, int *val);
int  ui_combo(Ui *u, const wchar_t *label, float x, float y, float w,
              int *sel, const wchar_t *const *items, int n);
int  ui_textbox(Ui *u, const wchar_t *label, float x, float y, float w,
                wchar_t *buf, int cap);

/* PL 曲线图: 散点 + 分箱均值 + 自由空间参考 + 拟合线 + 标准模型对照。
   mc/model_id/model_flag/show_model 用于叠加标准传播模型曲线 (绿色)。 */
void ui_chart(Ui *u, float x, float y, float w, float h,
              const Rx3 *rx, const Rt3Stats *st, float dmax,
              float fspl_k, int show_fit, int show_fspl,
              const ModelCtx *mc, int model_id, int model_flag, int show_model);

/* 小型色标 */
void ui_colorbar(Ui *u, float x, float y, float w, float h, float lo, float hi);

/* 信道冲激响应 CIR: 时延(ns) vs 功率(dBm) 茎状图 */
void ui_cir(Ui *u, float x, float y, float w, float h,
            const float *tau, const float *pdb, int n, float total_dbm);

/* BER 曲线: x = Eb/N0 dB (线性轴), y = BER (以 10 为底对数轴)。
   理论 AWGN / Rayleigh 曲线内部用 phy_ber_awgn / phy_ber_rayleigh 计算。
   蒙特卡洛点由调用方预先算好传入 (避免每帧重算)。nmc 可为 0。 */
void ui_ber(Ui *u, float x, float y, float w, float h,
            int mod, float ebn0_lo, float ebn0_hi,
            const float *mc_x, const float *mc_y, int nmc,
            int show_awgn, int show_rayleigh);

/* OFDM 子载波图: 上带 |H(f)| 幅度, 下带每子载波 SNR dB。
   r 为 NULL 或 nsc<=0 时画占位提示。 */
void ui_ofdm(Ui *u, float x, float y, float w, float h, const OfdmResult *r);

/* 有限值提取 + 升序排序 (跳过 NAN/inf)。返回写入 out 的个数 (<= cap)。
   纯计算, 可在无 GL 环境下单测。 */
int ui_sorted_finite(const float *v, int n, float *out, int cap);

/* ---------------- NR 下行接收机各环节图表 ----------------
   全部只吃数组, 不依赖 nr.h, 便于单独排版与单测。 */

/* 资源栅格: x = OFDM 符号, y = 子载波。grid[i*nsym+sym] 取值
   0 空 / 1 DM-RS / 2 数据。nsc 很大时按行块聚合。 */
void ui_gridmap(Ui *u, float x, float y, float w, float h,
                const unsigned char *grid, int nsc, int nsym);

/* 信道估计: 真值 |H(f)| (细线) 与 DM-RS 最小二乘估计 + 线性插值结果 (粗线),
   并在抽样点上标出估计值散点。 */
void ui_hest(Ui *u, float x, float y, float w, float h,
             const float *h_true, const float *h_est, int n_sc,
             const int *dm_sc, const float *dm_ls, int n_dmrs);

/* 均衡后星座散点: I/Q 平面, err[i] 非 0 的点用红色标出 (该 RE 存在硬判错误)。 */
void ui_scatter(Ui *u, float x, float y, float w, float h,
                const float *I, const float *Q, const unsigned char *err, int n);

/* 译码迭代 LLR 直方图: hist_x 为每个柱中心, hist_y 为计数。 */
void ui_llrhist(Ui *u, float x, float y, float w, float h,
                const float *hist_x, const int *hist_y, int nbins);

/* 译码收敛: 每轮迭代结束后的伴随式重量 (0 表示该轮已收敛)。 */
void ui_conv(Ui *u, float x, float y, float w, float h,
             const int *wts, int n, int ok);

/* 接收频谱: 每子载波平均功率 dB, 叠加信道 |H| 幅度 (相对值) 便于对照。 */
void ui_spectrum(Ui *u, float x, float y, float w, float h,
                 const float *spec_db, const float *h_mag, int n_sc);

/* SINR 累积分布图: sorted 为 ui_sorted_finite 的结果 (升序)。
   x 轴 SINR dB, y 轴 CDF 0..100%; thresh_db 画门限竖线并标注覆盖率。
   sorted 为 NULL / n<=0 时画占位提示。 */
void ui_cdf(Ui *u, float x, float y, float w, float h,
            const float *sorted, int n, float thresh_db);

#endif