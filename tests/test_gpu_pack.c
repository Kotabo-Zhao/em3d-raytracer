/* test_gpu_pack.c — GPU 后端上传数据的 CPU 侧校验 (无需 GPU)
   1) 叶节点索引表 = scene.order[], 且是 0..ntri-1 的排列;
   2) 每个叶节点引用的三角形都落在该叶节点包围盒内 (旧实现上传 idx[] 恒等序列时会违反);
   3) BVH 实际深度 + 1 <= EM3D_GPU_BVH_STACK, 包括退化/病态场景;
   4) shader 遍历的 CPU 镜像 em3d_gpu_ref_count_occlusions: BVH 路径与暴力路径计数一致,
      且栈从不溢出; 用旧的恒等索引则会出现不一致 (证明测试能抓到该缺陷)。
   注意: 这里验证的是打包数据与遍历算法的 C 镜像, 不是在真实 GPU 上执行 GLSL。 */
#include "test_harness.h"
#include "em3d/scene.h"
#include "em3d/gpu_pack.h"
#include "em3d/math3.h"
#include <stdlib.h>
#include <string.h>

typedef struct {
    Em3dGpuTri *tris; Em3dGpuBvhNode *nodes; int *leaf; int *ident;
    int nbvh, root, ntri;
} Packed;

static int pack(const Scene *s, Packed *p) {
    memset(p, 0, sizeof(*p));
    p->ntri = s->ntri;
    p->tris  = (Em3dGpuTri *)malloc((size_t)s->ntri * sizeof(Em3dGpuTri));
    p->nodes = (Em3dGpuBvhNode *)malloc((size_t)s->nbvh * sizeof(Em3dGpuBvhNode));
    p->leaf  = (int *)malloc((size_t)s->ntri * sizeof(int));
    p->ident = (int *)malloc((size_t)s->ntri * sizeof(int));
    if (!p->tris || !p->nodes || !p->leaf || !p->ident) return -1;
    for (int i = 0; i < s->ntri; i++) p->ident[i] = i;   /* 旧实现的等效映射 (idx[3i]/3 == i) */
    if (em3d_gpu_pack_tris(s, p->tris, s->ntri) != s->ntri) return -1;
    p->nbvh = em3d_gpu_pack_bvh(s, p->nodes, s->nbvh, p->leaf, s->ntri, &p->root);
    return p->nbvh;
}
static void unpack(Packed *p) { free(p->tris); free(p->nodes); free(p->leaf); free(p->ident); }

/* 叶节点包含性: 返回违反的叶节点个数 */
static int leaf_violations(const Packed *p, const int *map) {
    int bad = 0;
    for (int i = 0; i < p->nbvh; i++) {
        const Em3dGpuBvhNode *n = &p->nodes[i];
        if (n->count <= 0) continue;
        for (int k = 0; k < n->count; k++) {
            const Em3dGpuTri *t = &p->tris[map[n->start + k]];
            const float *v[3] = { t->a, t->b, t->c };
            int ok = 1;
            for (int j = 0; j < 3 && ok; j++)
                for (int a = 0; a < 3; a++)
                    if (v[j][a] < n->bmin[a] - 1e-3f || v[j][a] > n->bmax[a] + 1e-3f) { ok = 0; break; }
            if (!ok) { bad++; break; }
        }
    }
    return bad;
}

static int is_perm(const int *a, int n) {
    unsigned char *seen = (unsigned char *)calloc((size_t)n, 1);
    int ok = seen != NULL;
    for (int i = 0; ok && i < n; i++) {
        if (a[i] < 0 || a[i] >= n || seen[a[i]]) ok = 0; else seen[a[i]] = 1;
    }
    free(seen);
    return ok;
}

/* 随机线段: BVH 遍历 vs 暴力遍历 (两者都走 shader 镜像) */
static void compare_traversal(const Scene *s, const Packed *p, unsigned long long seed, int nseg,
                              int *mism, int *mism_old, int *overflow, int *nonzero) {
    Em3dRng rng = { seed };
    float S = s->size;
    for (int i = 0; i < nseg; i++) {
        V3 a = v3((float)(em3d_rng_u01(&rng) * S), (float)(em3d_rng_u01(&rng) * S),
                  (float)(em3d_rng_u01(&rng) * 40.0 + 0.5));
        V3 b = v3((float)(em3d_rng_u01(&rng) * S), (float)(em3d_rng_u01(&rng) * S),
                  (float)(em3d_rng_u01(&rng) * 3.0 + 0.5));
        int ref = em3d_gpu_ref_count_occlusions(p->tris, p->ntri, NULL, 0, 0, NULL, a, b, NULL);
        int ov = 0;
        int got = em3d_gpu_ref_count_occlusions(p->tris, p->ntri, p->nodes, p->nbvh, p->root, p->leaf, a, b, &ov);
        int old = em3d_gpu_ref_count_occlusions(p->tris, p->ntri, p->nodes, p->nbvh, p->root, p->ident, a, b, NULL);
        if (ref != got) (*mism)++;
        if (ref != old) (*mism_old)++;
        if (ov) (*overflow)++;
        if (ref > 0) (*nonzero)++;
    }
}

int main(void) {
    const SceneMode modes[5] = { SC_CITY, SC_RANDOM, SC_INDOOR, SC_CAMPUS, SC_CURVED };
    const char *names[5] = { "city", "random", "indoor", "campus", "curved" };
    const unsigned seeds[3] = { 1u, 7u, 42u };

    int pack_ok = 1, perm_ok = 1, order_eq = 1, depth_ok = 1, contain_ok = 1;
    int old_bad_scenes = 0, nscenes = 0;
    int mism = 0, mism_old = 0, overflow = 0, nonzero = 0, nseg_total = 0, maxdepth = 0;
    for (int m = 0; m < 5; m++)
        for (int k = 0; k < 3; k++) {
            Scene sc; scene_init(&sc, 200.0f);
            scene_generate(&sc, modes[m], seeds[k], 0.5f);
            Packed p;
            int nb = pack(&sc, &p);
            nscenes++;
            if (nb <= 0 || nb != sc.nbvh) { pack_ok = 0; printf("    pack failed: %s seed %u\n", names[m], seeds[k]); unpack(&p); scene_free(&sc); continue; }
            if (!is_perm(p.leaf, sc.ntri)) perm_ok = 0;
            if (memcmp(p.leaf, sc.order, (size_t)sc.ntri * sizeof(int)) != 0) order_eq = 0;
            int d = em3d_bvh_max_depth(&sc);
            if (d > maxdepth) maxdepth = d;
            if (d < 0 || d > SCENE_BVH_MAX_DEPTH || d + 1 > EM3D_GPU_BVH_STACK) depth_ok = 0;
            if (leaf_violations(&p, p.leaf) != 0) contain_ok = 0;
            if (leaf_violations(&p, p.ident) > 0) old_bad_scenes++;
            compare_traversal(&sc, &p, 0x9E37ULL * (m + 1) + seeds[k], 300, &mism, &mism_old, &overflow, &nonzero);
            nseg_total += 300;
            unpack(&p);
            scene_free(&sc);
        }
    printf("    %d scenes, max BVH depth %d (limit %d, GPU stack %d), %d segments (%d occluded)\n",
           nscenes, maxdepth, SCENE_BVH_MAX_DEPTH, EM3D_GPU_BVH_STACK, nseg_total, nonzero);
    printf("    old idx-identity mapping: %d/%d scenes violate leaf bounds, %d/%d segments miscounted\n",
           old_bad_scenes, nscenes, mism_old, nseg_total);
    CHECK("G1. em3d_gpu_pack_bvh succeeds on 5 scene modes x 3 seeds", pack_ok);
    CHECK("G2. Uploaded leaf index table equals scene.order[] and is a permutation of 0..ntri-1", perm_ok && order_eq);
    CHECK("G3. Every BVH leaf's referenced triangles lie inside the leaf AABB (all 15 scenes)", contain_ok);
    CHECK("G4. Old idx[]-identity upload is detected as wrong (violates leaf bounds in >= 1 scene)", old_bad_scenes > 0);
    CHECK("G5. BVH depth <= SCENE_BVH_MAX_DEPTH and depth + 1 <= EM3D_GPU_BVH_STACK", depth_ok);
    CHECK("G6. Shader-mirror BVH occlusion counts == brute force on 4500 segments, no stack overflow",
          mism == 0 && overflow == 0 && nonzero > 0);
    CHECK("G7. Old idx[]-identity mapping produces occlusion miscounts (test is sensitive to the bug)", mism_old > 0);

    /* 病态场景 1: 大量完全重合的三角形 (质心退化, 走中点强制二分) */
    {
        Scene sc; scene_init(&sc, 100.0f);
        scene_reset_empty(&sc, 100.0f, M_ASPHALT);
        for (int i = 0; i < 400; i++) scene_add_box_building(&sc, 40.0f, 40.0f, 50.0f, 50.0f, 12.0f, M_CONCRETE, 0);
        scene_rebuild_bvh(&sc);
        int d = em3d_bvh_max_depth(&sc);
        Packed p; int nb = pack(&sc, &p);
        int ms = 0, mo = 0, ov = 0, nz = 0;
        if (nb > 0) compare_traversal(&sc, &p, 77ULL, 300, &ms, &mo, &ov, &nz);
        printf("    coincident scene: ntri=%d depth=%d\n", sc.ntri, d);
        CHECK("G8. 400 coincident boxes: depth within limit, pack OK, traversal == brute, no overflow",
              d >= 0 && d <= SCENE_BVH_MAX_DEPTH && nb > 0 && ms == 0 && ov == 0);
        unpack(&p); scene_free(&sc);
    }
    /* 病态场景 2: 几何级数间距的小盒子 (诱导深而偏的树) */
    {
        Scene sc; scene_init(&sc, 1000.0f);
        scene_reset_empty(&sc, 1000.0f, M_ASPHALT);
        float x = 900.0f;
        for (int i = 0; i < 60; i++) {
            scene_add_box_building(&sc, x, 10.0f, x + 0.25f + x * 0.001f, 10.25f + x * 0.001f, 3.0f, M_CONCRETE, 0);
            x *= 0.85f;
        }
        scene_rebuild_bvh(&sc);
        int d = em3d_bvh_max_depth(&sc);
        Packed p; int nb = pack(&sc, &p);
        int ms = 0, mo = 0, ov = 0, nz = 0;
        if (nb > 0) compare_traversal(&sc, &p, 99ULL, 300, &ms, &mo, &ov, &nz);
        printf("    geometric-spacing scene: ntri=%d depth=%d\n", sc.ntri, d);
        CHECK("G9. Geometric-spacing boxes: depth within limit, pack OK, traversal == brute, no overflow",
              d >= 0 && d <= SCENE_BVH_MAX_DEPTH && nb > 0 && ms == 0 && ov == 0);
        unpack(&p); scene_free(&sc);
    }
    /* 边界: 无 BVH 的场景返回 0 (调用方走暴力路径); 容量不足返回 -1 */
    {
        Scene sc; scene_init(&sc, 100.0f);
        scene_generate(&sc, SC_CITY, 3u, 0.3f);
        Em3dGpuBvhNode one; int leaf1 = 0, root = -1;
        int small = em3d_gpu_pack_bvh(&sc, &one, 1, &leaf1, 1, &root);
        int saved = sc.bvh_root; sc.bvh_root = -1;
        int none = em3d_gpu_pack_bvh(&sc, &one, 1, &leaf1, 1, &root);
        sc.bvh_root = saved;
        CHECK("G10. Too-small buffers return -1; scene without BVH returns 0 (brute-force fallback)",
              small == -1 && none == 0);
        scene_free(&sc);
    }
    TEST_SUMMARY("test_gpu_pack");
}
