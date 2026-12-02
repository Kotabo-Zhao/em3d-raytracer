#ifndef RENDER_H
#define RENDER_H

#include "gfx.h"
#include "em3d/scene.h"
#include "em3d/rt3.h"

typedef struct {
    float yaw, pitch;      /* 弧度; pitch 限制在 (0.05, 1.5) */
    float dist;            /* 到 target 的距离 m */
    V3    target;
    float fov;             /* 弧度 */
} Camera;

typedef struct {
    int   show_rays;
    int   show_heat;
    int   show_grid;
    int   show_edges;
    int   shadows;
    float sun_az, sun_el;  /* 弧度 */
    int   ray_stride;      /* 射线抽稀, >=1 */
    float exposure;
} ViewOpts;

int  render_init(void);
void render_free(void);

/* 场景变化后上传网格 */
void render_upload(const Scene *sc);

/* 覆盖热图数据源切换: vals 为 res*res 个逐点数值 (与 rt3_rx_grid 同序),
   传 NULL 恢复为按 Rx3 的路径损耗着色。lo/hi 为固定色标范围; invert=1 表示
   数值越大越好 (如 SINR dB), 映射到冷色。调用方负责 vals 生命周期;
   每次调用都会强制重传纹理。 */
void render_heat_src(const float *vals, int res, float lo, float hi, int invert);
int  render_heat_active(void);

/* 主绘制: 天空 / 地面 / 建筑 / 阴影 / 射线 / 热图 / 标记。
   rxmode: 0=路径 1=网格。viz/rx 可为 NULL。txs 为全部发射机 (ntx 个)。t 为秒(动画用)。 */
void render_frame_rect(int vx, int vy, int vw, int vh, const Camera *cam, const Scene *sc,
                       const Viz3 *viz, const Rx3 *rx, int rxmode,
                       const ViewOpts *opt, const V3 *txs, int ntx,
                       V3 ra, V3 rb, float t);
void render_frame(int w, int h, const Camera *cam, const Scene *sc,
                  const Viz3 *viz, const Rx3 *rx, int rxmode,
                  const ViewOpts *opt, const V3 *txs, int ntx,
                  V3 ra, V3 rb, float t);

M4   render_viewproj(int w, int h, const Camera *cam);
V3   render_campos(const Camera *cam);
void render_screen_ray(const Camera *cam, int w, int h, int mx, int my, V3 *o, V3 *d);

/* 绑定精确 TX->RX 探测多径列表: only_tx_rx=1 时屏蔽全场景杂散背景射线，仅绘制到达 RX 的精确 3D 多径折线与反射/绕射/散射交互点标记 */
void render_set_probe_paths(const PathList *pl, int only_tx_rx, int sel_idx);

/* 供 UI 使用的颜色映射: t∈[0,1] → 蓝→青→绿→黄→红 */
void render_heatcolor(float t, float *r, float *g, float *b);

#endif