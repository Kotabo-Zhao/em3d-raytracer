/* scene.h — 3D 场景几何、材质与 BVH 加速结构 (纯 C11, 零 Win32 依赖) */
#ifndef EM3D_SCENE_H
#define EM3D_SCENE_H

#include "em3d/math3.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *name;             /* UTF-8 材质名 */
    float er, sigma, thickness;   /* 相对介电常数 / 电导率 S/m / 厚度 m */
    float r, g, b;                /* 基础色 */
    float rough, metal;           /* 粗糙度 / 金属度 */
    int   opaque;                 /* 1 = 不透射(地面), 只反射 */
} Mat3;

extern const Mat3 MAT3[];
extern const int MAT3_COUNT;
enum { M_CONCRETE = 0, M_BRICK, M_GLASS, M_METAL, M_WOOD, M_ASPHALT, M_GRASS, M_DRYWALL, M_FOLIAGE, M_HUMAN, M_LAMP };

typedef struct {
    float x0, y0, x1, y1, h;
    int mat;
    int kind;      /* 0 = 实心楼体, 1 = 房间(仅墙体) */
} Bld3;

typedef struct {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b;
    float rough, metal;
} Vert3;

typedef struct {
    float p[9];      /* 3 顶点 */
    float n[3];      /* 面法线 */
    int mat;
    int bld;         /* 所属建筑, -1 = 地面 */
} Tri;

typedef struct {
    float bmin[3], bmax[3];
    int left, right;
    int start, count;   /* 叶节点: 三角形编号为 order[start .. start+count-1] (不是 idx[]) */
} BVHNode;

/* BVH 最大深度 (根为 0)。遍历栈 (CPU scene_hit / GPU compute shader) 至少需要
   SCENE_BVH_MAX_DEPTH + 1 个槽位, 见 em3d/gpu_pack.h 的 EM3D_GPU_BVH_STACK。 */
#define SCENE_BVH_MAX_DEPTH 48

typedef enum { SC_CITY = 0, SC_RANDOM = 1, SC_INDOOR = 2, SC_CAMPUS = 3, SC_CURVED = 4 } SceneMode;

typedef struct {
    float size;
    SceneMode mode;
    unsigned seed;
    float density;

    Bld3 *bld; int nbld, bcap;
    Tri  *tri; int ntri, tcap;
    int  *order;

    Vert3 *vtx; int nvtx, vcap;
    unsigned *idx; int nidx, icap;

    BVHNode *bvh; int nbvh, bvhcap;
    int bvh_root;

    float max_h;
} Scene;

void scene_init(Scene *s, float size);
void scene_free(Scene *s);
void scene_generate(Scene *s, SceneMode mode, unsigned seed, float density);
int  scene_hit(const Scene *s, V3 o, V3 d, float tmax, int skip,
               float *t_out, int *tri_out, V3 *n_out);
int  scene_occluded(const Scene *s, V3 o, V3 d, float tmax, int skip);
int  scene_inside(const Scene *s, V3 p);

/* 任意三维几何体与通用网格导入 (自动重建 BVH 加速结构) */
void scene_rebuild_bvh(Scene *s);
void scene_add_cylinder(Scene *s, float cx, float cy, float r, float h, int segs, int mat);
void scene_add_sphere(Scene *s, float cx, float cy, float cz, float r, int stacks, int slices, int mat);
void scene_add_cone(Scene *s, float cx, float cy, float r, float h, int segs, int mat);
int  scene_load_obj(Scene *s, const char *path, int mat, float scale, V3 offset);
void scene_add_poly_building(Scene *s, float cx, float cy, float r, float h, int sides, int mat);
void scene_add_tree(Scene *s, float cx, float cy, float scale);
void scene_add_streetlight(Scene *s, float cx, float cy, float h, float dir_x, float dir_y);
void scene_add_human(Scene *s, float cx, float cy, float yaw);
void scene_reset_empty(Scene *s, float size, int ground_mat);
void scene_add_box_building(Scene *s, float x0, float y0, float x1, float y1, float h, int mat, int style);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_SCENE_H */
