/* gpu_pack.c — GPU 后端数据打包与 shader 遍历的 CPU 参考实现 (见 em3d/gpu_pack.h) */
#include "em3d/gpu_pack.h"
#include <math.h>
#include <stddef.h>

_Static_assert(sizeof(Em3dGpuBvhNode) == 48, "Em3dGpuBvhNode must match std430 BvhNode (48 bytes)");
_Static_assert(offsetof(Em3dGpuBvhNode, bmax) == 16, "std430: bmax at offset 16");
_Static_assert(offsetof(Em3dGpuBvhNode, start) == 32, "std430: start at offset 32");
_Static_assert(sizeof(Em3dGpuTri) == 48, "Em3dGpuTri must match std430 Tri (3 x vec4)");
_Static_assert(EM3D_GPU_BVH_STACK >= SCENE_BVH_MAX_DEPTH + 1, "GPU BVH stack must cover max BVH depth");

static int has_bvh(const Scene *s) {
    return s && s->ntri > 0 && s->bvh && s->order && s->nbvh > 0 &&
           s->bvh_root >= 0 && s->bvh_root < s->nbvh;
}

int em3d_bvh_max_depth(const Scene *s) {
    if (!has_bvh(s)) return -1;
    int stack[2 * (SCENE_BVH_MAX_DEPTH + 2)], dstk[2 * (SCENE_BVH_MAX_DEPTH + 2)];
    int sp = 0, maxd = 0;
    const int cap = (int)(sizeof(stack) / sizeof(stack[0]));
    stack[sp] = s->bvh_root; dstk[sp] = 0; sp++;
    while (sp > 0) {
        sp--;
        int ni = stack[sp], d = dstk[sp];
        if (d > maxd) maxd = d;
        const BVHNode *n = &s->bvh[ni];
        if (n->left >= 0 && n->right >= 0) {
            if (sp + 2 > cap) return d + 1000;   /* 深度异常: 远超上限, 让调用方判失败 */
            stack[sp] = n->right; dstk[sp] = d + 1; sp++;
            stack[sp] = n->left;  dstk[sp] = d + 1; sp++;
        }
    }
    return maxd;
}

int em3d_gpu_pack_tris(const Scene *s, Em3dGpuTri *out, int cap) {
    if (!s || !out || cap < s->ntri) return -1;
    for (int i = 0; i < s->ntri; i++) {
        const Tri *t = &s->tri[i];
        for (int k = 0; k < 3; k++) {
            out[i].a[k] = t->p[k];
            out[i].b[k] = t->p[3 + k];
            out[i].c[k] = t->p[6 + k];
        }
        out[i].a[3] = (float)t->mat;
        out[i].b[3] = 0.0f;
        out[i].c[3] = 0.0f;
    }
    return s->ntri;
}

int em3d_gpu_pack_bvh(const Scene *s, Em3dGpuBvhNode *nodes, int node_cap,
                      int *leaf_tri, int tri_cap, int *root_out) {
    if (root_out) *root_out = 0;
    if (!has_bvh(s)) return 0;
    if (!nodes || !leaf_tri || node_cap < s->nbvh || tri_cap < s->ntri) return -1;
    if (em3d_bvh_max_depth(s) + 1 > EM3D_GPU_BVH_STACK) return -1;
    for (int i = 0; i < s->nbvh; i++) {
        const BVHNode *b = &s->bvh[i];
        Em3dGpuBvhNode *g = &nodes[i];
        for (int k = 0; k < 3; k++) { g->bmin[k] = b->bmin[k]; g->bmax[k] = b->bmax[k]; }
        g->left = b->left; g->right = b->right;
        g->start = b->start; g->count = b->count;
        g->pad0 = 0; g->pad1 = 0;
    }
    /* 叶节点 start/count 指向 order[] —— 旧版误传渲染网格的 idx[] (顶点索引, 恒等序列) */
    for (int i = 0; i < s->ntri; i++) leaf_tri[i] = s->order[i];
    if (root_out) *root_out = s->bvh_root;
    return s->nbvh;
}

/* ---- 以下与 gpu_compute.hpp 中 GLSL 的 ray_tri_hit / aabb_hit / count_occlusions 一一对应 ---- */
static int ref_tri_hit(V3 o, V3 d, float tmax, const Em3dGpuTri *t) {
    float e1x = t->b[0] - t->a[0], e1y = t->b[1] - t->a[1], e1z = t->b[2] - t->a[2];
    float e2x = t->c[0] - t->a[0], e2y = t->c[1] - t->a[1], e2z = t->c[2] - t->a[2];
    float px = d.y * e2z - d.z * e2y, py = d.z * e2x - d.x * e2z, pz = d.x * e2y - d.y * e2x;
    float det = e1x * px + e1y * py + e1z * pz;
    if (fabsf(det) < 1e-7f) return 0;
    float inv = 1.0f / det;
    float sx = o.x - t->a[0], sy = o.y - t->a[1], sz = o.z - t->a[2];
    float u = (sx * px + sy * py + sz * pz) * inv;
    if (u < 0.0f || u > 1.0f) return 0;
    float qx = sy * e1z - sz * e1y, qy = sz * e1x - sx * e1z, qz = sx * e1y - sy * e1x;
    float v = (d.x * qx + d.y * qy + d.z * qz) * inv;
    if (v < 0.0f || u + v > 1.0f) return 0;
    float tt = (e2x * qx + e2y * qy + e2z * qz) * inv;
    return (tt > 0.08f && tt < tmax - 0.08f);
}

static int ref_aabb_hit(V3 o, V3 invd, float tmax, const float *bmin, const float *bmax) {
    float ov[3] = { o.x, o.y, o.z }, iv[3] = { invd.x, invd.y, invd.z };
    float tn = 0.0f, tf = tmax;
    for (int k = 0; k < 3; k++) {
        float t0 = (bmin[k] - ov[k]) * iv[k], t1 = (bmax[k] - ov[k]) * iv[k];
        float lo = t0 < t1 ? t0 : t1, hi = t0 < t1 ? t1 : t0;
        if (lo > tn) tn = lo;
        if (hi < tf) tf = hi;
    }
    return tf >= tn;
}

int em3d_gpu_ref_count_occlusions(const Em3dGpuTri *tris, int ntri,
                                  const Em3dGpuBvhNode *nodes, int nbvh, int root,
                                  const int *leaf_tri, V3 a, V3 b, int *overflow) {
    V3 dv = v3(b.x - a.x, b.y - a.y, b.z - a.z);
    float len = sqrtf(dv.x * dv.x + dv.y * dv.y + dv.z * dv.z);
    if (len < 0.2f) return 0;
    V3 dir = v3(dv.x / len, dv.y / len, dv.z / len);
    int cnt = 0;
    if (nbvh <= 0) {
        for (int i = 0; i < ntri; i++)
            if (ref_tri_hit(a, dir, len, &tris[i]) && ++cnt >= 4) break;
        return cnt;
    }
    V3 invd = v3(fabsf(dir.x) > 1e-8f ? 1.0f / dir.x : 1e8f,
                 fabsf(dir.y) > 1e-8f ? 1.0f / dir.y : 1e8f,
                 fabsf(dir.z) > 1e-8f ? 1.0f / dir.z : 1e8f);
    int stk[EM3D_GPU_BVH_STACK];
    int sp = 0;
    stk[sp++] = root;
    while (sp > 0 && cnt < 4) {
        const Em3dGpuBvhNode *nd = &nodes[stk[--sp]];
        if (!ref_aabb_hit(a, invd, len, nd->bmin, nd->bmax)) continue;
        if (nd->count > 0) {
            for (int k = 0; k < nd->count; k++) {
                int ti = leaf_tri[nd->start + k];
                if (ref_tri_hit(a, dir, len, &tris[ti]) && ++cnt >= 4) break;
            }
        } else {
            if (sp + 2 > EM3D_GPU_BVH_STACK) { if (overflow) *overflow = 1; break; }
            if (nd->right >= 0) stk[sp++] = nd->right;
            if (nd->left  >= 0) stk[sp++] = nd->left;
        }
    }
    return cnt;
}
