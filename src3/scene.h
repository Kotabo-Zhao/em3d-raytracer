#ifndef SCENE_H
#define SCENE_H

#include <windows.h>
#include "math3.h"

/* 材质: 电磁参数 + 外观参数 */
typedef struct {
    const wchar_t *name;
    float er, sigma, thickness;   /* 相对介电常数 / 电导率 S/m / 厚度 m */
    float r, g, b;                /* 基础色 (线性空间近似) */
    float rough, metal;           /* 粗糙度 / 金属度 */
    int   opaque;                 /* 1 = 不透射(地面), 只反射 */
} Mat3;

extern const Mat3 MAT3[];
extern const int MAT3_COUNT;
enum { M_CONCRETE = 0, M_BRICK, M_GLASS, M_METAL, M_WOOD, M_ASPHALT, M_GRASS, M_DRYWALL };

/* 建筑: 底面矩形 + 高度 */
typedef struct {
    float x0, y0, x1, y1, h;
    int mat;
    int kind;      /* 0 = 实心楼体, 1 = 房间(仅墙体) */
} Bld3;

/* 渲染顶点 */
typedef struct {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b;
    float rough, metal;
} Vert3;

/* 求交三角形 (世界坐标) */
typedef struct {
    float p[9];      /* 3 顶点 */
    float n[3];      /* 面法线 */
    int mat;
    int bld;         /* 所属建筑, -1 = 地面 */
} Tri;

typedef struct {
    float bmin[3], bmax[3];
    int left, right;     /* 内部节点: 子节点索引; 叶节点: left = -1 */
    int start, count;    /* 叶节点: 三角形索引区间 */
} BVHNode;

typedef enum { SC_CITY = 0, SC_RANDOM = 1, SC_INDOOR = 2, SC_CAMPUS = 3, SC_CURVED = 4 } SceneMode;

typedef struct {
    float size;                 /* 世界边长 m (正方形, 原点 0..size) */
    SceneMode mode;
    unsigned seed;
    float density;

    Bld3 *bld; int nbld, bcap;
    Tri  *tri; int ntri, tcap;
    int  *order;                /* BVH 重排后的三角形索引 */

    Vert3 *vtx; int nvtx, vcap;
    unsigned *idx; int nidx, icap;

    BVHNode *bvh; int nbvh, bvhcap;
    int bvh_root;

    float max_h;                /* 最高建筑, 供相机/阴影使用 */
} Scene;

void scene_init(Scene *s, float size);
void scene_free(Scene *s);
/* 生成几何并构建三角形/渲染网格/BVH。可重复调用。 */
void scene_generate(Scene *s, SceneMode mode, unsigned seed, float density);

/* 最近命中。skip = 要忽略的三角形索引(-1 表示无)。返回 1 表示命中。 */
int scene_hit(const Scene *s, V3 o, V3 d, float tmax, int skip,
              float *t_out, int *tri_out, V3 *n_out);

/* 地面高度恒为 0。判断点是否在建筑内部(用于放置 Tx) */
int scene_inside(const Scene *s, V3 p);

#endif