#ifndef CURVED_H
#define CURVED_H

#include "math3.h"
#include "scene.h"

/* 解析曲面图元。射线求交用解析解 (非细分近似), 保证 Fresnel 入射角与
 * 法线在真实曲面上精确。渲染网格由 curved_mesh 细分生成。 */

typedef enum {
    CURV_SPHERE = 0,   /* 球: c, r */
    CURV_ELLIPSOID,    /* 椭球: c, rx/ry/rz (世界轴对齐) */
    CURV_CYLINDER,     /* 有限圆柱: c 为底面中心, axis 轴向, r 半径, h 高 */
    CURV_CONE,         /* 有限圆台: c 底面中心, axis, r 底半径, r2 顶半径, h 高 */
    CURV_COUNT
} CurvKind;

typedef struct {
    int   kind;
    V3    c;            /* 中心 / 底面中心 */
    V3    axis;         /* 轴向 (需归一化; 球/椭球忽略) */
    float r;            /* 半径 / 底半径 */
    float r2;           /* 圆台顶半径 */
    float h;            /* 沿轴高度 (圆柱/圆台) */
    float rx, ry, rz;   /* 椭球三半轴 */
    int   mat;          /* 材质索引 (MAT3) */
    int   capped;       /* 圆柱/圆台是否封端 (球/椭球忽略) */
} Curved;

/* 解析最近命中。返回 1 命中, t 为最小正根 (> 1e-4), n 为单位外法线。
 * 射线起点在曲面内部时应返回出射面命中。未命中返回 0。
 * tmax 为上限。退化参数 (半径<=0 等) 返回 0, 不崩溃。 */
int curved_hit(const Curved *s, V3 o, V3 d, float tmax, float *t, V3 *n);

/* 点是否严格在曲面内部 */
int curved_inside(const Curved *s, V3 p);

/* 曲面表面积 (解析; 圆台/圆柱含端面若 capped)。用于采样与校验。 */
float curved_area(const Curved *s);

/* 细分生成渲染网格。seg 为周向分段数 (>=3, 钳制)。
 * verts/idx 由调用方分配, 容量 vcap/icap。
 * 输出实际数量到 nv 与 ni。容量不足返回 -1 (不写越界)。
 * 法线必须解析精确 (不要用面法线平均), 保证曲面着色平滑。
 * 顶点绕序: 从外部看逆时针 (CCW), 与 scene.c 现有约定一致。 */
int curved_mesh(const Curved *s, int seg, Vert3 *verts, int vcap,
                unsigned *idx, int icap, int *nv, int *ni);

/* 把曲面细分并追加进 Scene 的 tri/vtx/idx (供 BVH 求交与渲染)。
 * 返回追加的三角形数; 失败返回 0。不构建 BVH (由调用方 scene 侧重建)。 */
int curved_append(Scene *sc, const Curved *s, int seg);

#endif