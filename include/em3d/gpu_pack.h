/* gpu_pack.h — GPU (OpenGL 4.3 compute) 射线追踪后端的数据打包与 CPU 参考实现 (纯 C11, 零 GL 依赖)
 *
 * 把场景三角形与 SAH-BVH 打包成 std430 布局, 供 src/gui_win32/gpu_compute.hpp 上传。
 * 放在核心库里是为了让打包逻辑和 shader 的遍历算法能在没有 GPU 的 CI 上被单元测试
 * (tests/test_gpu_pack.c)。 */
#ifndef EM3D_GPU_PACK_H
#define EM3D_GPU_PACK_H

#include "em3d/scene.h"

#ifdef __cplusplus
extern "C" {
#endif

/* GPU 遍历栈深度。shader 源码通过 #define 注入同一个值 (gpu_compute.hpp)。
   每层最多留 1 个兄弟节点在栈上, 所以需要 >= SCENE_BVH_MAX_DEPTH + 1。 */
#define EM3D_GPU_BVH_STACK 64

/* 与 GLSL 中 struct BvhNode { vec3 bmin; int left; vec3 bmax; int right;
   int start; int count; int pad0; int pad1; } 的 std430 布局一致 (48 字节)。 */
typedef struct {
    float bmin[3]; int left;
    float bmax[3]; int right;
    int start, count, pad0, pad1;
} Em3dGpuBvhNode;

/* 与 GLSL struct Tri { vec4 a; vec4 b; vec4 c; } 一致 (a.w = 材质编号) */
typedef struct {
    float a[4], b[4], c[4];
} Em3dGpuTri;

/* BVH 最大深度 (根为 0); 无 BVH 时返回 -1。 */
int em3d_bvh_max_depth(const Scene *s);

/* 打包三角形。返回写入数量, cap 不足返回 -1。 */
int em3d_gpu_pack_tris(const Scene *s, Em3dGpuTri *out, int cap);

/* 打包 BVH 节点与叶节点三角形索引表。
   leaf_tri 写入的是 s->order[] (叶节点 start/count 指向它), 长度 s->ntri。
   返回节点数; 场景没有 BVH 时返回 0 (调用方应走暴力遍历);
   容量不足、或 BVH 深度超出 EM3D_GPU_BVH_STACK 时返回 -1。 */
int em3d_gpu_pack_bvh(const Scene *s, Em3dGpuBvhNode *nodes, int node_cap,
                      int *leaf_tri, int tri_cap, int *root_out);

/* shader count_occlusions() 的逐行 CPU 镜像 (相同容差、相同 4 次封顶、相同栈深)。
   nbvh <= 0 时暴力遍历。overflow 非空时, 若遍历栈溢出置 1 (正常情况下不会发生)。 */
int em3d_gpu_ref_count_occlusions(const Em3dGpuTri *tris, int ntri,
                                  const Em3dGpuBvhNode *nodes, int nbvh, int root,
                                  const int *leaf_tri, V3 a, V3 b, int *overflow);

#ifdef __cplusplus
}
#endif
#endif /* EM3D_GPU_PACK_H */
