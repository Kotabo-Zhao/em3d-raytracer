/* test_bvh_brute.c — SAH-BVH 求交与暴力遍历的大规模对拍 (固定种子, 可重复)
   对拍对象:
     A) scene_hit (BVH) vs 同一 Scene 关闭 BVH (bvh_root = -1) 后库内暴力路径:
        命中与否、三角形编号必须完全一致, t 误差 <= 1e-5 * (1 + t);
     B) scene_hit (BVH) vs 测试内独立实现的 Möller–Trumbore 暴力 (仅随机射线, 容差 1e-3 m);
     C) scene_occluded (BVH Any-Hit) vs 暴力命中标志。
   覆盖: 5 种场景模式 x 3 个种子 x 2 种密度, 加上程序化几何体、重合三角形 (并列命中)、
   单三角形、只有地面的场景; 射线类别包括随机方向、坐标轴方向 (invd 退化)、水平掠射屋顶与地面、
   瞄准三角形共享边/顶点、场景外射入与射出、tmax 截断 (命中点前/后)、skip 跳过首个命中面。 */
#include "test_harness.h"
#include "em3d/scene.h"
#include "em3d/math3.h"
#include <string.h>

typedef struct {
    long rays, hits, mism_lib, mism_ind, mism_occ, ind_checked;
    long by_cat[10], mism_by_cat[10];
} Stats;

static const char *CAT_NAME[10] = {
    "random", "axis", "graze-roof", "graze-ground", "edge/vertex", "outside-in",
    "outside-away", "tmax-cut", "skip", "occluded-seg"
};

static int indep_brute(const Scene *s, V3 o, V3 d, float tmax, int skip, float *out_t) {
    float bt = tmax; int bti = -1;
    for (int i = 0; i < s->ntri; i++) {
        if (i == skip) continue;
        const Tri *tr = &s->tri[i];
        V3 v0 = v3(tr->p[0], tr->p[1], tr->p[2]);
        V3 e1 = v3(tr->p[3] - tr->p[0], tr->p[4] - tr->p[1], tr->p[5] - tr->p[2]);
        V3 e2 = v3(tr->p[6] - tr->p[0], tr->p[7] - tr->p[1], tr->p[8] - tr->p[2]);
        V3 pv = v3cross(d, e2);
        float det = dt(e1, pv);
        if (fabsf(det) < 1e-8f) continue;
        float inv = 1.0f / det;
        V3 tv = sb(o, v0);
        float u = dt(tv, pv) * inv;
        if (u < 0.0f || u > 1.0f) continue;
        V3 qv = v3cross(tv, e1);
        float v = dt(d, qv) * inv;
        if (v < 0.0f || u + v > 1.0f) continue;
        float t = dt(e2, qv) * inv;
        if (t > 1e-4f && t < bt) { bt = t; bti = i; }
    }
    if (bti >= 0) { *out_t = bt; return 1; }
    return 0;
}

static V3 unit(V3 d) {
    float l = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
    return l > 0.0f ? v3(d.x / l, d.y / l, d.z / l) : v3(0, 0, 1);
}

/* 一条射线的完整对拍; 返回是否一致 */
static int check_ray(const Scene *s, const Scene *nb, V3 o, V3 d, float tmax, int skip,
                     int cat, int indep, Stats *st) {
    float t1 = 0, t2 = 0; int i1 = -1, i2 = -1; V3 n1, n2;
    int h1 = scene_hit(s, o, d, tmax, skip, &t1, &i1, &n1);
    int h2 = scene_hit(nb, o, d, tmax, skip, &t2, &i2, &n2);
    int ok = (h1 == h2) && (!h1 || (i1 == i2 && fabsf(t1 - t2) <= 1e-5f * (1.0f + t2)));
    st->rays++; st->by_cat[cat]++;
    if (h1) st->hits++;
    if (!ok) { st->mism_lib++; st->mism_by_cat[cat]++; }
    int occ = scene_occluded(s, o, d, tmax, skip);
    if (occ != h2) { st->mism_occ++; if (ok) st->mism_by_cat[cat]++; ok = 0; }
    if (indep) {
        float t3 = 0;
        int h3 = indep_brute(s, o, d, tmax, skip, &t3);
        st->ind_checked++;
        if (h3 != h1 || (h1 && fabsf(t3 - t1) > 1e-3f)) st->mism_ind++;
    }
    return ok;
}

static void run_scene(const Scene *s, unsigned long long seed, int nrand, Stats *st) {
    Scene nb = *s; nb.bvh_root = -1;            /* 同一几何, 关闭 BVH => 库内暴力路径 */
    Em3dRng g = { seed };
    float S = s->size, H = s->max_h > 1.0f ? s->max_h : 10.0f;
    /* 1. 随机 */
    for (int i = 0; i < nrand; i++) {
        V3 o = v3((float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * H * 1.2 + 0.3));
        double z = 2.0 * em3d_rng_u01(&g) - 1.0, ph = 2.0 * PI3 * em3d_rng_u01(&g), rr = sqrt(fmax(0.0, 1.0 - z * z));
        check_ray(s, &nb, o, v3((float)(rr * cos(ph)), (float)(rr * sin(ph)), (float)z), 3.0f * S, -1, 0, 1, st);
    }
    /* 2. 坐标轴方向 (含分量恰为 0 的方向, slab 测试的 invd 退化分支) */
    const V3 axes[6] = { {1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,1}, {0,0,-1} };
    for (int i = 0; i < nrand / 4; i++) {
        V3 o = v3((float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * H + 0.3));
        check_ray(s, &nb, o, axes[i % 6], 3.0f * S, -1, 1, 0, st);
    }
    /* 3/4. 水平掠射: 高度取某个三角形顶点的 z (屋顶/楼层边), 以及贴地 z = 1e-3 */
    for (int i = 0; i < nrand / 4; i++) {
        const Tri *t = &s->tri[(int)(em3d_rng_u01(&g) * s->ntri) % s->ntri];
        float zh = t->p[2 + 3 * (i % 3)];
        double ph = 2.0 * PI3 * em3d_rng_u01(&g);
        V3 d = v3((float)cos(ph), (float)sin(ph), 0.0f);
        V3 o = v3((float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * S), zh);
        check_ray(s, &nb, o, d, 3.0f * S, -1, 2, 0, st);
        o.z = 1e-3f;
        check_ray(s, &nb, o, d, 3.0f * S, -1, 3, 0, st);
    }
    /* 5. 瞄准随机三角形的顶点或边中点 (相邻三角形并列命中, 检验并列判定与遍历顺序无关) */
    for (int i = 0; i < nrand / 2; i++) {
        const Tri *t = &s->tri[(int)(em3d_rng_u01(&g) * s->ntri) % s->ntri];
        int a = i % 3, b = (i + 1) % 3;
        V3 pa = v3(t->p[3 * a], t->p[3 * a + 1], t->p[3 * a + 2]);
        V3 pb = v3(t->p[3 * b], t->p[3 * b + 1], t->p[3 * b + 2]);
        V3 target = (i & 1) ? pa : v3(0.5f * (pa.x + pb.x), 0.5f * (pa.y + pb.y), 0.5f * (pa.z + pb.z));
        V3 o = v3((float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * H * 1.5 + 0.5));
        check_ray(s, &nb, o, unit(sb(target, o)), 3.0f * S, -1, 4, 0, st);
    }
    /* 6/7. 场景外: 射入与射出 */
    for (int i = 0; i < nrand / 4; i++) {
        double ph = 2.0 * PI3 * em3d_rng_u01(&g);
        V3 o = v3((float)(0.5 * S + 1.2 * S * cos(ph)), (float)(0.5 * S + 1.2 * S * sin(ph)), (float)(em3d_rng_u01(&g) * H * 2.0 + 0.2));
        V3 c = v3((float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * H));
        V3 din = unit(sb(c, o));
        check_ray(s, &nb, o, din, 4.0f * S, -1, 5, 0, st);
        check_ray(s, &nb, o, v3(-din.x, -din.y, -din.z), 4.0f * S, -1, 6, 0, st);
    }
    /* 8/9. tmax 截断 (命中点前 / 刚过命中点) 与 skip 跳过首个命中面 */
    for (int i = 0; i < nrand / 2; i++) {
        V3 o = v3((float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * H + 0.5));
        double z = 2.0 * em3d_rng_u01(&g) - 1.0, ph = 2.0 * PI3 * em3d_rng_u01(&g), rr = sqrt(fmax(0.0, 1.0 - z * z));
        V3 d = v3((float)(rr * cos(ph)), (float)(rr * sin(ph)), (float)z);
        float th; int ti; V3 n;
        if (!scene_hit(&nb, o, d, 3.0f * S, -1, &th, &ti, &n)) continue;
        check_ray(s, &nb, o, d, th * (float)(0.2 + 0.79 * em3d_rng_u01(&g)), -1, 7, 0, st);
        check_ray(s, &nb, o, d, th * 1.0001f + 1e-3f, -1, 7, 0, st);
        check_ray(s, &nb, o, d, 3.0f * S, ti, 8, 0, st);
    }
    /* 10. 两点线段遮挡 (LOS 判定的典型用法) */
    for (int i = 0; i < nrand / 2; i++) {
        V3 a = v3((float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * H * 1.5 + 0.5));
        V3 b = v3((float)(em3d_rng_u01(&g) * S), (float)(em3d_rng_u01(&g) * S), 1.5f);
        V3 ab = sb(b, a);
        float L = sqrtf(dt(ab, ab));
        if (L < 1e-2f) continue;
        check_ray(s, &nb, a, unit(ab), L, -1, 9, 0, st);
    }
}

int main(void) {
    const SceneMode modes[5] = { SC_CITY, SC_RANDOM, SC_INDOOR, SC_CAMPUS, SC_CURVED };
    const unsigned seeds[3] = { 3u, 11u, 2024u };
    const float dens[2] = { 0.3f, 0.8f };
    Stats st; memset(&st, 0, sizeof(st));
    int nscene = 0; long tri_total = 0;
    for (int m = 0; m < 5; m++)
        for (int k = 0; k < 3; k++)
            for (int q = 0; q < 2; q++) {
                Scene sc; scene_init(&sc, 150.0f);
                scene_generate(&sc, modes[m], seeds[k], dens[q]);
                run_scene(&sc, 0xC0FFEEULL + (unsigned long long)(m * 100 + k * 10 + q), 200, &st);
                tri_total += sc.ntri; nscene++;
                scene_free(&sc);
            }
    Stats gen = st;
    printf("    generated scenes: %d (avg %ld tris), rays %ld, hits %ld, independent-brute checked %ld\n",
           nscene, tri_total / nscene, gen.rays, gen.hits, gen.ind_checked);
    for (int c = 0; c < 10; c++)
        printf("      %-13s rays %6ld  mismatches %ld\n", CAT_NAME[c], gen.by_cat[c], gen.mism_by_cat[c]);
    CHECK("B1. 30 generated scenes (5 modes x 3 seeds x 2 densities): BVH scene_hit == library brute force (hit, tri id, t)",
          gen.mism_lib == 0 && gen.rays > 20000);
    CHECK("B2. BVH scene_hit == independent Möller–Trumbore brute force on random rays (< 1 mm)", gen.mism_ind == 0);
    CHECK("B3. BVH scene_occluded (any-hit) == brute-force hit flag on all ray categories", gen.mism_occ == 0);
    int cats_ok = 1;
    for (int c = 0; c < 10; c++) if (gen.by_cat[c] == 0) cats_ok = 0;
    CHECK("B4. Every ray category (axis, grazing, edge/vertex, outside, tmax-cut, skip, segment) was exercised", cats_ok);

    /* 特殊场景 */
    memset(&st, 0, sizeof(st));
    {   /* 程序化几何体: 圆柱/球/圆锥/多边形楼/树/路灯/人 */
        Scene sc; scene_init(&sc, 120.0f);
        scene_reset_empty(&sc, 120.0f, M_ASPHALT);
        scene_add_cylinder(&sc, 30, 30, 6, 20, 24, M_CONCRETE);
        scene_add_sphere(&sc, 80, 40, 10, 8, 12, 18, M_METAL);
        scene_add_cone(&sc, 60, 90, 7, 15, 20, M_BRICK);
        scene_add_poly_building(&sc, 95, 95, 9, 25, 7, M_GLASS);
        scene_add_tree(&sc, 20, 90, 1.0f);
        scene_add_streetlight(&sc, 50, 60, 8, 1, 0);
        scene_add_human(&sc, 70, 70, 0.5f);
        run_scene(&sc, 0xABCULL, 400, &st);
        scene_free(&sc);
    }
    {   /* 50 个完全重合的盒子: 大量并列命中, 必须选同一个 (最小编号) 三角形 */
        Scene sc; scene_init(&sc, 100.0f);
        scene_reset_empty(&sc, 100.0f, M_ASPHALT);
        for (int i = 0; i < 50; i++) scene_add_box_building(&sc, 40, 40, 60, 60, 15, M_CONCRETE, 0);
        run_scene(&sc, 0xDEFULL, 400, &st);
        scene_free(&sc);
    }
    {   /* 只有地面 */
        Scene sc; scene_init(&sc, 100.0f);
        scene_reset_empty(&sc, 100.0f, M_ASPHALT);
        if (sc.ntri > 0) run_scene(&sc, 0x123ULL, 200, &st);
        scene_free(&sc);
    }
    printf("    special scenes: rays %ld, hits %ld, mismatches lib %ld / occ %ld\n",
           st.rays, st.hits, st.mism_lib, st.mism_occ);
    CHECK("B5. Primitive, coincident-box and ground-only scenes: BVH == brute force (incl. tie-breaking)",
          st.mism_lib == 0 && st.mism_occ == 0 && st.rays > 3000);

    {   /* 单三角形 + 边界参数 */
        Scene sc; scene_init(&sc, 50.0f);
        scene_reset_empty(&sc, 50.0f, M_ASPHALT);
        int ok = 1;
        float t; int ti; V3 n;
        ok &= scene_hit(&sc, v3(10, 10, 5), v3(0, 0, -1), 100.0f, -1, &t, &ti, &n) == 1 && fabsf(t - 5.0f) < 1e-4f;
        ok &= scene_hit(&sc, v3(10, 10, 5), v3(0, 0, -1), 4.99f, -1, &t, &ti, &n) == 0;      /* tmax 截断 */
        ok &= scene_hit(&sc, v3(10, 10, 5), v3(0, 0, 1), 100.0f, -1, &t, &ti, &n) == 0;      /* 背离 */
        ok &= scene_hit(&sc, v3(10, 10, 5), v3(0, 0, -1), 1e-5f, -1, &t, &ti, &n) == 0;      /* tmax <= 1e-4 */
        ok &= scene_occluded(&sc, v3(10, 10, 5), v3(0, 0, -1), 1e-5f, -1) == 0;
        ok &= scene_hit(NULL, v3(0, 0, 0), v3(0, 0, 1), 1.0f, -1, &t, &ti, &n) == 0;        /* 空指针 */
        ok &= scene_occluded(NULL, v3(0, 0, 0), v3(0, 0, 1), 1.0f, -1) == 0;
        CHECK("B6. Boundary inputs: exact ground hit t, tmax cut-off, ray away, tmax <= 1e-4, NULL scene", ok);
        scene_free(&sc);
    }
    TEST_SUMMARY("test_bvh_brute");
}
