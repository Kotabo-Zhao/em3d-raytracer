/* anim.h — 动画引擎 (P10): 探针总线 + 时间轴 + 转储/回放 + VCD 导入 + Web 播放器导出 + 动画登记表
 *
 * 原则: 动画只由仿真引擎实时数据或 RTL 波形驱动, 不做预制帧。每个动画是一个 run 函数,
 * 它调用 em3d 核心函数 (nr_run_probe / nrldpc_decode_ex / nr_cell_search / c38_* / nr_olla_* ...),
 * 把每一帧的结果推上探针总线; GUI、CLI (JSON / HTML) 和测试读同一条总线, 同一 seed 逐帧一致。
 *
 * 数据模型: 总线上有若干命名轨道 (track), 每个轨道每帧一个定长数组 (double 存储, 复数交错 re/im);
 * 帧带时间 t (单位由时间基决定) 和一行解说文字。某帧没写的轨道沿用上一帧的值 (采样保持)。
 * 帧存在环形缓冲里, 超过容量时丢最旧的帧 (anim_bus_first 返回最旧帧的绝对序号)。
 */
#ifndef EM3D_ANIM_H
#define EM3D_ANIM_H

#include <stdint.h>
#include <stdio.h>
#include "em3d/nr_phy.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {   /* 三种时间基 + 参数扫描 */
    ANIM_TB_SAMPLE = 0, /* 物理时间: 样点 / 比特 */
    ANIM_TB_SYMBOL,     /* 物理时间: OFDM 符号 */
    ANIM_TB_SLOT,       /* 物理时间: slot / TB */
    ANIM_TB_ITER,       /* 算法步: 迭代 / 层 / 节点 */
    ANIM_TB_CYCLE,      /* 时钟周期 (RTL 波形) */
    ANIM_TB_PARAM       /* 参数扫描 (SNR、距离 ...) */
} AnimTimeBase;

typedef enum {   /* 轨道的默认画法 (播放器据此选图) */
    ANIM_VIEW_LINE = 0, /* 实数数组画折线 */
    ANIM_VIEW_SCATTER,  /* 复数数组画星座/散点 */
    ANIM_VIEW_BITS,     /* 0/1 数组画比特格 */
    ANIM_VIEW_BAR,      /* 实数数组画柱状图 */
    ANIM_VIEW_HEAT,     /* 实数数组按 rows 折成矩阵画热图 */
    ANIM_VIEW_SCALAR,   /* 单值: 画随帧变化的曲线, 当前帧打点 */
    ANIM_VIEW_COUNT
} AnimView;

typedef enum { ANIM_REAL = 0, ANIM_COMPLEX = 1 } AnimKind;

typedef struct AnimBus AnimBus;

AnimBus    *anim_bus_new(int max_frames);                /* 环形缓冲容量 (帧) */
void        anim_bus_free(AnimBus *b);
void        anim_bus_clear(AnimBus *b);                  /* 清空帧与轨道 */
void        anim_bus_set_timebase(AnimBus *b, AnimTimeBase tb, const char *unit);
AnimTimeBase anim_bus_timebase(const AnimBus *b);
const char *anim_bus_unit(const AnimBus *b);
/* 登记轨道: n = 每帧元素数 (复数算 1 个), rows > 0 时 HEAT 按 rows 行折叠; 重名返回已有序号; 失败 -1 */
int         anim_bus_track(AnimBus *b, const char *name, AnimKind kind, int n, AnimView view, int rows, const char *unit);
int         anim_bus_find(const AnimBus *b, const char *name);
int         anim_bus_set_view(AnimBus *b, int tr, AnimView view, int rows);   /* 改画法 (探针适配器自动登记的轨道用) */
int         anim_bus_ntracks(const AnimBus *b);
const char *anim_bus_track_name(const AnimBus *b, int tr);
int         anim_bus_track_info(const AnimBus *b, int tr, AnimKind *kind, int *n, AnimView *view, int *rows, const char **unit);
/* 开新帧 (时间 t, 解说 caption 可为 NULL), 返回绝对帧序号 */
long        anim_bus_frame(AnimBus *b, double t, const char *caption);
/* 写当前帧的轨道数据; 复数 data 为 2n 个交错值。n 小于轨道长度时只写前 n 个。0 = 成功 */
int         anim_bus_put(AnimBus *b, int tr, const double *data, int n);
int         anim_bus_put_f(AnimBus *b, int tr, const float *data, int n);
int         anim_bus_put1(AnimBus *b, int tr, double v);
long        anim_bus_nframes(const AnimBus *b);          /* 当前缓冲内帧数 */
long        anim_bus_first(const AnimBus *b);            /* 最旧帧的绝对序号 */
long        anim_bus_dropped(const AnimBus *b);          /* 因环形缓冲溢出丢掉的帧数 */
/* 按缓冲内下标 (0..nframes-1) 取帧数据; 返回 double 指针 (复数交错), *n 为元素数 */
const double *anim_bus_get(const AnimBus *b, long i, int tr, int *n);
double      anim_bus_time(const AnimBus *b, long i);
const char *anim_bus_caption(const AnimBus *b, long i);
int         anim_bus_set_caption(AnimBus *b, long i, const char *caption);   /* 改写缓冲内第 i 帧的解说 */
/* 全部帧 (时间、解说、每轨数据) 的 FNV-1a 64 校验和: 回放一致性与回归测试共用 */
uint64_t    anim_bus_hash(const AnimBus *b);
/* 引擎探针适配: nr_run_probe 的每次回调变成同名轨道 (prefix + name) 上的一帧数据 (不开新帧) */
NrProbeSink anim_bus_nr_sink(AnimBus *b);

/* ---- 转储 / 离线回放: JSON {"header":{...}, "timebase", "unit", "tracks":[...], "frames":[...]} ----
 * 数值用 %.17g 写出, 回放后 anim_bus_hash 与原总线相同。header_json 是一个 JSON object 文本 (可 NULL)。 */
int         anim_bus_write_json(const AnimBus *b, FILE *f, const char *header_json);
int         anim_bus_save_json(const AnimBus *b, const char *path, const char *header_json);
int         anim_bus_load_json(AnimBus *b, const char *path, char *err, size_t err_cap);

/* ---- VCD 导入 (RTL 波形 → 时钟周期时间基) ----
 * 在 clk 的每个上升沿采样所有信号 (clk 为 NULL 时在每个时间戳采样), 每个信号一条轨道 (名称 scope.signal)。
 * 位宽 ≤ 53 的向量按无符号整数存; signed_names 中列出的信号 (逗号分隔, 只比对末级名) 按补码解释。x/z 记为 NaN。
 * filter 非 NULL 时只导入名称含该子串的信号。返回导入的周期数, 失败 -1。 */
long        anim_vcd_load(AnimBus *b, const char *path, const char *clk, const char *filter, const char *signed_names,
                          char *err, size_t err_cap);

/* ---- Web 导出: 单文件 HTML (内嵌 JSON + Canvas 2D 播放器: 播放/暂停/单步/回退/拖动/倍速/断点) ---- */
int         anim_export_html(const AnimBus *b, const char *path, const char *title, const char *header_json);

/* ---- 录屏: 帧缓冲 → PNG (无压缩 deflate 块, 零依赖); PNG 序列再由 ffmpeg 合成 MP4/GIF (tools/anim_record.sh) ----
 * rgba: w*h*4 字节; flip_y = 1 表示输入是 OpenGL 自下而上的行序。0 = 成功 */
int         anim_write_png(const char *path, int w, int h, const unsigned char *rgba, int flip_y);

/* ---- 时间轴 ---- */
#define ANIM_TL_MAX_BP 16
typedef struct {
    long   n;          /* 总帧数 */
    long   cur;        /* 当前帧 (0..n-1) */
    int    playing;
    int    loop;
    double speed;      /* 倍速 (0.25 .. 16) */
    double fps;        /* 1 倍速下每秒帧数 */
    double acc;        /* 未消化的帧小数 */
    int    n_bp;
    long   bp[ANIM_TL_MAX_BP];   /* 帧断点: 播放经过时停下 */
} AnimTimeline;
void anim_tl_init(AnimTimeline *t, long n, double fps);
void anim_tl_seek(AnimTimeline *t, long frame);
void anim_tl_step(AnimTimeline *t, long delta);            /* 单步 (+1) / 回退 (-1), 停止播放 */
int  anim_tl_toggle_bp(AnimTimeline *t, long frame);       /* 1 = 加上, 0 = 移除, -1 = 已满 */
/* 推进 dt 秒; 返回本次前进的帧数。命中断点时停在断点帧并暂停 */
long anim_tl_tick(AnimTimeline *t, double dt);

/* ---- 动画登记表 ---- */
#define ANIM_MAX_PARAMS 4
typedef struct {
    const char *name;   /* 参数名, 如 "snr_db" */
    double      def, lo, hi;
    const char *desc;
} AnimParam;
typedef struct {
    uint64_t seed;
    double   p[ANIM_MAX_PARAMS];   /* 与 AnimDef.params 一一对应 */
} AnimArgs;
typedef struct AnimDef {
    const char  *id;        /* 如 "a01.constellation" */
    const char  *title;
    const char  *module;    /* 课程模块 id (edu.h), 如 "M01" */
    const char  *level;     /* L1 / L2 / L3 */
    const char  *priority;  /* 高 / 中 */
    AnimTimeBase timebase;
    const char  *source;    /* 驱动它的 em3d 函数 (供文档与课件) */
    const char  *probes;    /* 输出的轨道名, 逗号分隔 */
    int          n_params;
    AnimParam    params[ANIM_MAX_PARAMS];
    const char  *script;    /* 关键帧解说: "帧号:文字|帧号:文字|..." (帧号可为负, 表示倒数) */
    int        (*run)(const AnimArgs *a, AnimBus *b);
} AnimDef;

int            anim_count(void);
const AnimDef *anim_get(int i);
const AnimDef *anim_find(const char *id);   /* 完整 id 或前缀 (如 "a01") */
void           anim_args_default(const AnimDef *d, AnimArgs *a, uint64_t seed);
int            anim_args_set(const AnimDef *d, AnimArgs *a, const char *name, double v);   /* 0 = 成功 */
/* 清空总线 → 调 run → 套用关键帧解说; 返回帧数, 失败 -1 */
long           anim_run(const AnimDef *d, const AnimArgs *a, AnimBus *b);
/* 写动画头 JSON (id/title/module/seed/params/git/hash) 到 buf, 返回长度 */
int            anim_header_json(const AnimDef *d, const AnimArgs *a, const AnimBus *b, char *buf, size_t cap);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_ANIM_H */
