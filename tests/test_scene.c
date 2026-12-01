/* src3/scene.c 自检: 生成 / 法线 / 网格 / BVH 一致性 / skip / 内存 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "scene.h"

/* ---- 分配计数: 需 -DSCENE_ALLOC_WRAP 且链接 -Wl,--wrap=malloc,--wrap=realloc,--wrap=free ----
   未开启时测试仍可编译运行, 只是不做精确计数。 */
#ifdef SCENE_ALLOC_WRAP
#define ALLOC_TRACKED 1
static long live_allocs = 0;
void *__real_malloc(size_t n);
void *__real_realloc(void *p, size_t n);
void __real_free(void *p);
void *__wrap_malloc(size_t n) { void *p = __real_malloc(n); if (p) live_allocs++; return p; }
void *__wrap_realloc(void *p, size_t n) {
    void *q = __real_realloc(p, n);
    if (q) { if (!p) live_allocs++; }
    else if (p && n == 0) live_allocs--;
    return q;
}
void __wrap_free(void *p) { if (p) live_allocs--; __real_free(p); }
#else
#define ALLOC_TRACKED 0
static long live_allocs = 0;
#endif

static int fails = 0, checks = 0;
static void chk(const char *name, int ok, const char *detail) {
    printf("[%s] %-40s %s\n", ok ? "PASS" : "FAIL", name, detail);
    checks++;
    if (!ok) fails++;
}

/* ---- 测试用 PRNG ---- */
typedef struct { unsigned long long s; } TRng;
static unsigned long long tnxt(TRng *r) {
    unsigned long long x = r->s;
    x ^= x >> 12; x ^= x << 25; x ^= x >> 27;
    r->s = x;
    return x * 2685821657736338717ULL;
}
static float trnd(TRng *r) { return (float)((double)(tnxt(r) >> 11) * (1.0 / 9007199254740992.0)); }
static float trr(TRng *r, float a, float b) { return a + (b - a) * trnd(r); }

/* ---- 暴力求交 (独立实现, 与 scene.c 相同的并列裁决规则) ---- */
static int brute_hit(const Scene *s, V3 o, V3 d, float tmax, int skip,
                     float *tout, int *idout) {
    float best = tmax; int bid = -1;
    *tout = tmax; *idout = -1;
    for (int i = 0; i < s->ntri; i++) {
        if (i == skip) continue;
        const Tri *t = &s->tri[i];
        V3 p0 = v3(t->p[0], t->p[1], t->p[2]);
        V3 p1 = v3(t->p[3], t->p[4], t->p[5]);
        V3 p2 = v3(t->p[6], t->p[7], t->p[8]);
        V3 e1 = sb(p1, p0), e2 = sb(p2, p0);
        V3 pv = cr(d, e2);
        float det = dt(e1, pv);
        if (det > -1e-12f && det < 1e-12f) continue;
        float inv = 1.0f / det;
        V3 tv = sb(o, p0);
        float u = dt(tv, pv) * inv;
        if (u < 0.0f || u > 1.0f) continue;
        V3 qv = cr(tv, e1);
        float v = dt(d, qv) * inv;
        if (v < 0.0f || u + v > 1.0f) continue;
        float tt = dt(e2, qv) * inv;
        if (tt <= 1e-4f || tt >= tmax) continue;
        float tol = 1e-5f * (1.0f + best);
        int take = (bid < 0) || (tt < best - tol) || (tt <= best + tol && i < bid);
        if (take) { best = tt; bid = i; }
    }
    if (bid < 0) return 0;
    *tout = best; *idout = bid;
    return 1;
}

static V3 tri_centroid(const Tri *t) {
    return v3((t->p[0] + t->p[3] + t->p[6]) / 3.0f,
              (t->p[1] + t->p[4] + t->p[7]) / 3.0f,
              (t->p[2] + t->p[5] + t->p[8]) / 3.0f);
}

static const char *MODE_NAME[4] = { "CITY", "RANDOM", "INDOOR", "CAMPUS" };

/* ================= 1. 生成 / 网格 / 材质 ================= */
static void test_generate(Scene *s, SceneMode mode, float size, float den) {
    char buf[256], nm[64];
    scene_generate(s, mode, 20261130u, den);
    snprintf(nm, sizeof nm, "%s 生成非空", MODE_NAME[mode]);
    snprintf(buf, sizeof buf, "nbld=%d ntri=%d nvtx=%d nidx=%d nbvh=%d max_h=%.1f",
             s->nbld, s->ntri, s->nvtx, s->nidx, s->nbvh, (double)s->max_h);
    chk(nm, s->nbld > 0 && s->ntri > 2 && s->max_h > 0.5f, buf);

    snprintf(nm, sizeof nm, "%s 网格展开一致", MODE_NAME[mode]);
    int ok = (s->nvtx == s->ntri * 3) && (s->nidx == s->ntri * 3);
    for (int i = 0; i < s->ntri && ok; i++) {
        const Tri *t = &s->tri[i];
        const Mat3 *m = &MAT3[t->mat];
        if (t->mat < 0 || t->mat >= MAT3_COUNT) { ok = 0; break; }
        for (int j = 0; j < 3 && ok; j++) {
            const Vert3 *v = &s->vtx[i * 3 + j];
            if (s->idx[i * 3 + j] != (unsigned)(i * 3 + j)) ok = 0;
            if (v->px != t->p[j * 3] || v->py != t->p[j * 3 + 1] || v->pz != t->p[j * 3 + 2]) ok = 0;
            if (v->nx != t->n[0] || v->ny != t->n[1] || v->nz != t->n[2]) ok = 0;
            if (v->rough != m->rough || v->metal != m->metal) ok = 0;
            /* 颜色 = 基色 * 明暗系数 (可能被 clamp 到 1), 系数应在合理区间 */
            float bc[3] = { m->r, m->g, m->b };
            float vc[3] = { v->r, v->g, v->b };
            float k = -1.0f;
            for (int c = 0; c < 3; c++)
                if (bc[c] > 0.05f && vc[c] < 0.999f) { k = vc[c] / bc[c]; break; }
            if (k < 0.0f) k = 1.0f;
            if (k < 0.55f || k > 1.40f) ok = 0;
            for (int c = 0; c < 3; c++)
                if (fabsf(vc[c] - clampf(bc[c] * k, 0.0f, 1.0f)) > 0.02f) ok = 0;
        }
    }
    chk(nm, ok, "vtx/idx 位置法线颜色 rough metal 全部对齐");

    /* 地面: 前两个三角形, bld=-1, +Z, 覆盖 0..size */
    snprintf(nm, sizeof nm, "%s 地面四边形", MODE_NAME[mode]);
    ok = s->tri[0].bld == -1 && s->tri[1].bld == -1;
    float lo[3] = { 1e9f, 1e9f, 1e9f }, hi[3] = { -1e9f, -1e9f, -1e9f };
    for (int i = 0; i < 2; i++) {
        if (s->tri[i].n[2] < 0.999f) ok = 0;
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++) {
                float q = s->tri[i].p[j * 3 + k];
                if (q < lo[k]) lo[k] = q;
                if (q > hi[k]) hi[k] = q;
            }
    }
    if (fabsf(lo[0]) > 1e-4f || fabsf(lo[1]) > 1e-4f || fabsf(lo[2]) > 1e-4f) ok = 0;
    if (fabsf(hi[0] - size) > 1e-3f || fabsf(hi[1] - size) > 1e-3f) ok = 0;
    int gmat = s->tri[0].mat;
    if (mode == SC_CAMPUS || mode == SC_INDOOR) { if (gmat != M_GRASS) ok = 0; }
    else if (gmat != M_ASPHALT) ok = 0;
    if (!MAT3[gmat].opaque) ok = 0;
    snprintf(buf, sizeof buf, "mat=%d opaque=1 覆盖 [0,%.0f]^2", gmat, (double)size);
    chk(nm, ok, buf);

    /* 每栋楼 10 个三角形 (4 侧面 + 顶面) */
    snprintf(nm, sizeof nm, "%s 每栋楼 5 面 10 三角", MODE_NAME[mode]);
    int *cnt = (int *)calloc((size_t)s->nbld, sizeof(int));
    int badbld = 0;
    for (int i = 0; i < s->ntri; i++) {
        int b = s->tri[i].bld;
        if (b < -1 || b >= s->nbld) { badbld++; continue; }
        if (b >= 0) cnt[b]++;
    }
    int nbad = 0;
    for (int i = 0; i < s->nbld; i++) if (cnt[i] != 10) nbad++;
    snprintf(buf, sizeof buf, "异常楼体 %d / %d, 非法 bld 引用 %d", nbad, s->nbld, badbld);
    chk(nm, nbad == 0 && badbld == 0, buf);
    free(cnt);

    /* 建筑高度范围 */
    snprintf(nm, sizeof nm, "%s 高度范围", MODE_NAME[mode]);
    float hmin = 1e9f, hmax = 0.0f;
    for (int i = 0; i < s->nbld; i++) {
        if (s->bld[i].h < hmin) hmin = s->bld[i].h;
        if (s->bld[i].h > hmax) hmax = s->bld[i].h;
    }
    if (mode == SC_CITY)        ok = (hmin >= 7.9f && hmax <= 60.01f && hmax - hmin > 20.0f);
    else if (mode == SC_RANDOM) ok = (hmin >= 5.9f && hmax <= 45.01f && hmax - hmin > 10.0f);
    else if (mode == SC_INDOOR) ok = (fabsf(hmin - 3.2f) < 1e-3f && fabsf(hmax - 3.2f) < 1e-3f);
    else                        ok = (hmin >= 9.0f && hmax <= 45.0f);
    snprintf(buf, sizeof buf, "h ∈ [%.2f, %.2f]", (double)hmin, (double)hmax);
    chk(nm, ok, buf);
}

/* ================= 2. 法线 ================= */
static void test_normals(Scene *s, SceneMode mode) {
    char label[64], buf[128];
    int badunit = 0, badccw = 0, badout = 0;
    float worst_out = 1e9f;
    for (int i = 0; i < s->ntri; i++) {
        const Tri *t = &s->tri[i];
        V3 n = v3(t->n[0], t->n[1], t->n[2]);
        if (fabsf(ln(n) - 1.0f) > 1e-5f) badunit++;
        V3 p0 = v3(t->p[0], t->p[1], t->p[2]);
        V3 p1 = v3(t->p[3], t->p[4], t->p[5]);
        V3 p2 = v3(t->p[6], t->p[7], t->p[8]);
        V3 g = nm(cr(sb(p1, p0), sb(p2, p0)));
        if (dt(g, n) < 0.9999f) badccw++;          /* 绕序 CCW => 几何法线 == 存储法线 */
        if (t->bld >= 0) {
            const Bld3 *b = &s->bld[t->bld];
            V3 c = v3((b->x0 + b->x1) * 0.5f, (b->y0 + b->y1) * 0.5f, b->h * 0.5f);
            float d = dt(n, sb(tri_centroid(t), c));   /* 朝外 => 与"中心->面中心"同向 */
            if (d <= 0.0f) badout++;
            if (d < worst_out) worst_out = d;
        }
    }
    snprintf(label, sizeof label, "%s 法线单位化", MODE_NAME[mode]);
    snprintf(buf, sizeof buf, "非单位 %d / %d", badunit, s->ntri);
    chk(label, badunit == 0, buf);
    snprintf(label, sizeof label, "%s 绕序 CCW", MODE_NAME[mode]);
    snprintf(buf, sizeof buf, "cross(p1-p0,p2-p0)·n 不符 %d", badccw);
    chk(label, badccw == 0, buf);
    snprintf(label, sizeof label, "%s 法线朝外", MODE_NAME[mode]);
    snprintf(buf, sizeof buf, "朝内 %d, 最小点积 %.3f", badout, (double)worst_out);
    chk(label, badout == 0, buf);
}

/* ================= 3. 垂直向下射线 ================= */
static void test_vertical(Scene *s, SceneMode mode) {
    char nm[64], buf[160];
    float oz = s->max_h + 60.0f;
    int n = 0, bad = 0, roofs = 0, grounds = 0;
    float worst_t = 0.0f;
    for (int j = 0; j < 24; j++) {
        for (int i = 0; i < 24; i++) {
            float x = s->size * ((float)i + 0.5f) / 24.0f;
            float y = s->size * ((float)j + 0.5f) / 24.0f;
            V3 o = v3(x, y, oz), d = v3(0, 0, -1);
            float t; int id; V3 nn;
            if (!scene_hit(s, o, d, 1e6f, -1, &t, &id, &nn)) { bad++; n++; continue; }
            n++;
            float hz = oz - t;
            if (nn.z < 0.999f) bad++;                       /* 必须是水平面 */
            if (fabsf(hz - s->tri[id].p[2]) > 2e-3f) bad++;  /* t 与命中高度自洽 */
            /* 命中高度必须是"该点正下方最高的面": 屋顶 / 路面 / 地面 */
            float expect = 0.0f;
            for (int k = 0; k < s->ntri; k++) {
                const Tri *q = &s->tri[k];
                if (q->n[2] < 0.99f) continue;
                float ax = q->p[0], ay = q->p[1], bx = q->p[3], by = q->p[4];
                float cx2 = q->p[6], cy2 = q->p[7];
                float d0 = (bx - ax) * (y - ay) - (by - ay) * (x - ax);
                float d1 = (cx2 - bx) * (y - by) - (cy2 - by) * (x - bx);
                float d2 = (ax - cx2) * (y - cy2) - (ay - cy2) * (x - cx2);
                int in = (d0 >= -1e-3f && d1 >= -1e-3f && d2 >= -1e-3f) ||
                         (d0 <= 1e-3f && d1 <= 1e-3f && d2 <= 1e-3f);
                if (in && q->p[2] > expect) expect = q->p[2];
            }
            if (fabsf(hz - expect) > 2e-3f) bad++;
            if (fabsf(t - (oz - expect)) > worst_t) worst_t = fabsf(t - (oz - expect));
            if (s->tri[id].bld >= 0) roofs++; else grounds++;
        }
    }
    snprintf(nm, sizeof nm, "%s 高空垂直向下", MODE_NAME[mode]);
    snprintf(buf, sizeof buf, "%d 条, 异常 %d, 屋顶 %d 地面 %d, t 最大误差 %.2e",
             n, bad, roofs, grounds, (double)worst_t);
    chk(nm, bad == 0 && roofs + grounds == n && (roofs > 0 || mode == SC_INDOOR), buf);
}

/* ================= 4. 水平侧向射线 ================= */
static void test_horizontal(Scene *s, SceneMode mode) {
    char nm[64], buf[192];
    const V3 dirs[4] = { { 0, -1, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { -1, 0, 0 } };
    int total = 0, direct = 0, mismatch = 0, skipped = 0, bld_ok = 0, bld_all = 0;
    for (int b = 0; b < s->nbld; b++) {
        int hit4 = 0;
        for (int k = 0; k < 4; k++) {
            /* 该朝向整张面的中心 (由两张三角形的顶点范围求得) */
            float lo[3] = { 1e9f, 1e9f, 1e9f }, hi[3] = { -1e9f, -1e9f, -1e9f };
            int nface = 0;
            for (int i = 0; i < s->ntri; i++) {
                const Tri *t = &s->tri[i];
                if (t->bld != b) continue;
                if (fabsf(t->n[0] - dirs[k].x) > 1e-6f ||
                    fabsf(t->n[1] - dirs[k].y) > 1e-6f ||
                    fabsf(t->n[2] - dirs[k].z) > 1e-6f) continue;
                nface++;
                for (int j = 0; j < 3; j++)
                    for (int c = 0; c < 3; c++) {
                        float q = t->p[j * 3 + c];
                        if (q < lo[c]) lo[c] = q;
                        if (q > hi[c]) hi[c] = q;
                    }
            }
            if (nface != 2) continue;
            V3 n = dirs[k];
            V3 c = v3((lo[0] + hi[0]) * 0.5f, (lo[1] + hi[1]) * 0.5f, (lo[2] + hi[2]) * 0.5f);
            V3 o = ad(c, ml(n, 0.05f)), d = ng(n);
            /* 起点若嵌进别的墙体 (T 形搭接处) 则跳过该样本 */
            if (scene_inside(s, o)) { skipped++; continue; }
            float t, tb; int id, idb; V3 nn;
            int h1 = scene_hit(s, o, d, 1e6f, -1, &t, &id, &nn);
            int h2 = brute_hit(s, o, d, 1e6f, -1, &tb, &idb);
            total++;
            if (h1 != h2 || id != idb) { mismatch++; continue; }
            if (h1 && s->tri[id].bld == b &&
                fabsf(s->tri[id].n[0] - n.x) < 1e-6f &&
                fabsf(s->tri[id].n[1] - n.y) < 1e-6f &&
                fabsf(s->tri[id].n[2] - n.z) < 1e-6f &&
                fabsf(t - 0.05f) < 1e-4f) { direct++; hit4++; }
        }
        bld_all++;
        int need = (s->bld[b].kind == 0) ? 4 : 2;
        if (hit4 >= need) bld_ok++;
    }
    snprintf(nm, sizeof nm, "%s 水平命中墙面", MODE_NAME[mode]);
    snprintf(buf, sizeof buf, "%d 条(跳过嵌入 %d), 精确命中 %d, BVH/暴力不符 %d, 楼体达标 %d/%d",
             total, skipped, direct, mismatch, bld_ok, bld_all);
    chk(nm, mismatch == 0 && bld_ok == bld_all && direct == total && total > 0, buf);
}

/* ================= 5. BVH vs 暴力 (核心) ================= */
static void test_bvh_brute(Scene *s, SceneMode mode, int nrays) {
    char nm[64], buf[192];
    TRng r; r.s = 0x12345678ULL + (unsigned long long)mode * 7717ULL;
    tnxt(&r); tnxt(&r);
    int mismatch = 0, hits = 0, worst_id = -1;
    float worst_dt = 0.0f;
    int nbad_n = 0;
    for (int i = 0; i < nrays; i++) {
        V3 o, d;
        int kind = i % 10;
        if (kind < 5) {                       /* 世界内部随机 */
            o = v3(trr(&r, -20.0f, s->size + 20.0f), trr(&r, -20.0f, s->size + 20.0f),
                   trr(&r, -5.0f, s->max_h + 40.0f));
        } else if (kind < 7) {                /* 高空 */
            o = v3(trr(&r, 0.0f, s->size), trr(&r, 0.0f, s->size), s->max_h + trr(&r, 5.0f, 120.0f));
        } else if (kind == 7) {               /* 恰在表面上 */
            int id = (int)(trnd(&r) * (float)s->ntri) % s->ntri;
            V3 n = v3(s->tri[id].n[0], s->tri[id].n[1], s->tri[id].n[2]);
            o = ad(tri_centroid(&s->tri[id]), ml(n, (i % 2) ? 0.0f : 1e-3f));
        } else if (kind == 8 && s->nbld > 0) { /* 楼体内部 */
            int b = (int)(trnd(&r) * (float)s->nbld) % s->nbld;
            const Bld3 *bb = &s->bld[b];
            o = v3((bb->x0 + bb->x1) * 0.5f, (bb->y0 + bb->y1) * 0.5f, bb->h * 0.5f);
        } else {                              /* 世界外 */
            o = v3(trr(&r, -80.0f, s->size + 80.0f), trr(&r, -80.0f, s->size + 80.0f),
                   trr(&r, 0.0f, s->max_h + 60.0f));
        }
        if (i % 5 == 0) {                     /* 轴对齐 */
            int ax = (int)(trnd(&r) * 3.0f) % 3;
            float sg = (trnd(&r) < 0.5f) ? -1.0f : 1.0f;
            d = v3(ax == 0 ? sg : 0.0f, ax == 1 ? sg : 0.0f, ax == 2 ? sg : 0.0f);
        } else {                              /* 球面均匀 */
            float z = trr(&r, -1.0f, 1.0f), ph = trr(&r, 0.0f, 6.2831853f);
            float sr = sqrtf(1.0f - z * z);
            d = v3(sr * cosf(ph), sr * sinf(ph), z);
        }
        float tmax = (i % 7 == 0) ? trr(&r, 0.5f, 60.0f) : ((i % 7 == 1) ? 1e6f : trr(&r, 60.0f, 600.0f));
        float t1, t2; int id1, id2; V3 n1;
        int h1 = scene_hit(s, o, d, tmax, -1, &t1, &id1, &n1);
        int h2 = brute_hit(s, o, d, tmax, -1, &t2, &id2);
        if (h1) hits++;
        int ok = (h1 == h2);
        if (ok && h1) {
            if (id1 != id2) ok = 0;
            float dd = fabsf(t1 - t2);
            if (dd > worst_dt) worst_dt = dd;
            if (dd > 1e-5f * (1.0f + t2)) ok = 0;
            if (fabsf(n1.x - s->tri[id2].n[0]) > 1e-6f ||
                fabsf(n1.y - s->tri[id2].n[1]) > 1e-6f ||
                fabsf(n1.z - s->tri[id2].n[2]) > 1e-6f) nbad_n++;
            if (t1 <= 1e-4f || t1 >= tmax) ok = 0;
        }
        if (!ok) { mismatch++; if (worst_id < 0) worst_id = i; }
    }
    snprintf(nm, sizeof nm, "%s BVH==暴力 %d 射线", MODE_NAME[mode], nrays);
    snprintf(buf, sizeof buf, "命中 %d, 不符 %d (首个 #%d), t 最大差 %.3e, 法线错 %d",
             hits, mismatch, worst_id, (double)worst_dt, nbad_n);
    chk(nm, mismatch == 0 && nbad_n == 0 && hits > nrays / 4, buf);
}

/* ================= 6. skip 参数 ================= */
static void test_skip(Scene *s, SceneMode mode) {
    char nm[64], buf[192];
    TRng r; r.s = 999ULL + (unsigned long long)mode;
    tnxt(&r);
    int tested = 0, bad = 0, changed = 0, badbrute = 0;
    for (int i = 0; i < 300; i++) {
        V3 o = v3(trr(&r, 0.0f, s->size), trr(&r, 0.0f, s->size), s->max_h + trr(&r, 5.0f, 80.0f));
        float z = trr(&r, -1.0f, -0.15f), ph = trr(&r, 0.0f, 6.2831853f);
        float sr = sqrtf(1.0f - z * z);
        V3 d = v3(sr * cosf(ph), sr * sinf(ph), z);
        float t1, t2, t3; int id1, id2, id3; V3 n1;
        if (!scene_hit(s, o, d, 1e6f, -1, &t1, &id1, &n1)) continue;
        tested++;
        int h2 = scene_hit(s, o, d, 1e6f, id1, &t2, &id2, &n1);
        int h3 = brute_hit(s, o, d, 1e6f, id1, &t3, &id3);
        if (h2 != h3 || (h2 && id2 != id3)) badbrute++;
        if (h2 && id2 == id1) bad++;                 /* skip 必须生效 */
        if (!h2 || id2 != id1) changed++;
        if (h2) {
            if (t2 < t1 - 1e-2f) bad++;              /* 跳过最近面后不可能更近 */
            /* 被跳过的三角形之外的最近命中, 应与"暴力排除 id1"一致 */
            float tb; int idb;
            brute_hit(s, o, d, 1e6f, -1, &tb, &idb);
            if (idb != id1) bad++;
        }
        /* 跳过不存在索引应无影响 */
        float t4; int id4; V3 n4;
        int h4 = scene_hit(s, o, d, 1e6f, s->ntri + 12345, &t4, &id4, &n4);
        if (h4 != 1 || id4 != id1 || t4 != t1) bad++;
    }
    snprintf(nm, sizeof nm, "%s skip 生效", MODE_NAME[mode]);
    snprintf(buf, sizeof buf, "测试 %d, 异常 %d, 与暴力不符 %d, 结果改变 %d",
             tested, bad, badbrute, changed);
    chk(nm, bad == 0 && badbrute == 0 && tested > 50 && changed > 0, buf);
}

/* ================= 7. scene_inside ================= */
/* 参考判定: 落在任一建筑底面矩形内且 0 <= z < h */
static int inside_ref(const Scene *s, V3 p) {
    for (int i = 0; i < s->nbld; i++) {
        const Bld3 *b = &s->bld[i];
        if (p.x >= b->x0 && p.x <= b->x1 && p.y >= b->y0 && p.y <= b->y1 &&
            p.z >= 0.0f && p.z < b->h) return 1;
    }
    return 0;
}

static void test_inside(Scene *s, SceneMode mode) {
    char nm[64], buf[160];
    int bad = 0, ncenter = 0;
    TRng r; r.s = 4242ULL + (unsigned long long)mode;
    tnxt(&r);
    /* 每栋楼自身中心必在内部 */
    for (int i = 0; i < s->nbld; i++) {
        const Bld3 *b = &s->bld[i];
        V3 c = v3((b->x0 + b->x1) * 0.5f, (b->y0 + b->y1) * 0.5f, b->h * 0.5f);
        if (!scene_inside(s, c)) bad++;
        ncenter++;
        /* 紧贴自身矩形外侧、且不被其它楼覆盖的点 */
        V3 probe[4] = { v3(b->x0 - 0.5f, c.y, c.z), v3(b->x1 + 0.5f, c.y, c.z),
                        v3(c.x, b->y0 - 0.5f, c.z), v3(c.x, b->y1 + 0.5f, c.z) };
        for (int k = 0; k < 4; k++)
            if (scene_inside(s, probe[k]) != inside_ref(s, probe[k])) bad++;
        V3 up = v3(c.x, c.y, b->h + 0.5f);
        if (scene_inside(s, up) != inside_ref(s, up)) bad++;
    }
    /* 随机点与参考判定逐一对比 */
    int nrand = 0;
    for (int i = 0; i < 3000; i++) {
        V3 p = v3(trr(&r, -10.0f, s->size + 10.0f), trr(&r, -10.0f, s->size + 10.0f),
                  trr(&r, -2.0f, s->max_h + 5.0f));
        if (scene_inside(s, p) != inside_ref(s, p)) bad++;
        nrand++;
    }
    if (scene_inside(s, v3(s->size * 0.5f, s->size * 0.5f, s->max_h + 100.0f))) bad++;
    if (scene_inside(s, v3(-50.0f, -50.0f, 1.0f))) bad++;
    snprintf(nm, sizeof nm, "%s scene_inside", MODE_NAME[mode]);
    snprintf(buf, sizeof buf, "楼心 %d + 随机 %d, 与参考判定不符 %d", ncenter, nrand, bad);
    chk(nm, bad == 0, buf);
}

/* ================= 8. BVH 结构 ================= */
static void test_bvh_struct(Scene *s, SceneMode mode) {
    char nm[64], buf[160];
    int ok = (s->bvh_root == 0) && (s->nbvh > 0) && (s->nbvh <= 2 * s->ntri + 1);
    /* order 是 0..ntri-1 的排列 */
    unsigned char *seen = (unsigned char *)calloc((size_t)s->ntri, 1);
    int leaves = 0, covered = 0, badrange = 0, badbounds = 0, maxdepth = 0;
    for (int i = 0; i < s->ntri; i++) {
        int id = s->order[i];
        if (id < 0 || id >= s->ntri || seen[id]) badrange++;
        else seen[id] = 1;
    }
    for (int i = 0; i < s->ntri; i++) if (!seen[i]) badrange++;
    free(seen);
    /* 叶区间划分 + 包围盒包含关系 */
    int *stack = (int *)malloc((size_t)s->nbvh * sizeof(int));
    int *depth = (int *)malloc((size_t)s->nbvh * sizeof(int));
    int sp = 0;
    stack[sp] = s->bvh_root; depth[sp] = 0; sp++;
    while (sp > 0) {
        sp--;
        int ni = stack[sp], dp = depth[sp];
        if (dp > maxdepth) maxdepth = dp;
        const BVHNode *n = &s->bvh[ni];
        if (n->left < 0) {
            leaves++;
            if (n->start < 0 || n->count <= 0 || n->start + n->count > s->ntri) badrange++;
            covered += n->count;
            for (int i = n->start; i < n->start + n->count; i++) {
                const Tri *t = &s->tri[s->order[i]];
                for (int j = 0; j < 3; j++)
                    for (int k = 0; k < 3; k++) {
                        float q = t->p[j * 3 + k];
                        if (q < n->bmin[k] - 1e-3f || q > n->bmax[k] + 1e-3f) badbounds++;
                    }
            }
        } else {
            if (n->left <= ni || n->right <= ni || n->left >= s->nbvh || n->right >= s->nbvh) badrange++;
            else {
                for (int c = 0; c < 2; c++) {
                    const BVHNode *ch = &s->bvh[c ? n->right : n->left];
                    for (int k = 0; k < 3; k++)
                        if (ch->bmin[k] < n->bmin[k] - 1e-3f || ch->bmax[k] > n->bmax[k] + 1e-3f) badbounds++;
                }
                stack[sp] = n->left; depth[sp] = dp + 1; sp++;
                stack[sp] = n->right; depth[sp] = dp + 1; sp++;
            }
        }
    }
    free(stack); free(depth);
    if (covered != s->ntri) badrange++;
    snprintf(nm, sizeof nm, "%s BVH 结构", MODE_NAME[mode]);
    snprintf(buf, sizeof buf, "节点 %d 叶 %d 深度 %d 覆盖 %d/%d 排列错 %d 包围盒错 %d",
             s->nbvh, leaves, maxdepth, covered, s->ntri, badrange, badbounds);
    chk(nm, ok && badrange == 0 && badbounds == 0, buf);
}

/* ================= 9. 可复现 ================= */
static int scene_same(const Scene *a, const Scene *b) {
    if (a->nbld != b->nbld || a->ntri != b->ntri || a->nvtx != b->nvtx ||
        a->nidx != b->nidx || a->nbvh != b->nbvh || a->bvh_root != b->bvh_root) return 0;
    if (a->max_h != b->max_h) return 0;
    if (memcmp(a->bld, b->bld, (size_t)a->nbld * sizeof(Bld3))) return 0;
    if (memcmp(a->tri, b->tri, (size_t)a->ntri * sizeof(Tri))) return 0;
    if (memcmp(a->vtx, b->vtx, (size_t)a->nvtx * sizeof(Vert3))) return 0;
    if (memcmp(a->idx, b->idx, (size_t)a->nidx * sizeof(unsigned))) return 0;
    if (memcmp(a->order, b->order, (size_t)a->ntri * sizeof(int))) return 0;
    if (memcmp(a->bvh, b->bvh, (size_t)a->nbvh * sizeof(BVHNode))) return 0;
    return 1;
}

static void test_reproducible(void) {
    Scene a, b;
    scene_init(&a, 200.0f); scene_init(&b, 200.0f);
    int same_all = 1, diff_all = 1;
    for (int m = 0; m < 4; m++) {
        scene_generate(&a, (SceneMode)m, 777u, 0.6f);
        scene_generate(&b, (SceneMode)m, 777u, 0.6f);
        if (!scene_same(&a, &b)) same_all = 0;
        scene_generate(&b, (SceneMode)m, 778u, 0.6f);
        if (scene_same(&a, &b)) diff_all = 0;
    }
    chk("同 seed 完全可复现", same_all, "bld/tri/vtx/idx/order/bvh 逐字节相同");
    chk("异 seed 几何不同", diff_all, "四种模式均不同");
    /* 密度影响 */
    scene_generate(&a, SC_CITY, 42u, 0.15f);
    int lo = a.nbld;
    scene_generate(&a, SC_CITY, 42u, 0.95f);
    int hi = a.nbld;
    char buf[96];
    snprintf(buf, sizeof buf, "CITY nbld: den0.15=%d den0.95=%d", lo, hi);
    chk("density 控制建筑数量", hi > lo, buf);
    scene_generate(&a, SC_RANDOM, 42u, 0.15f); lo = a.nbld;
    scene_generate(&a, SC_RANDOM, 42u, 0.95f); hi = a.nbld;
    snprintf(buf, sizeof buf, "RANDOM nbld: den0.15=%d den0.95=%d", lo, hi);
    chk("density 控制 RANDOM 数量", hi > lo, buf);
    scene_free(&a); scene_free(&b);
}

/* ================= 10. 城市天际线 / 室内门洞 / 不重叠 ================= */
static void test_city_skyline(void) {
    Scene s; scene_init(&s, 200.0f);
    scene_generate(&s, SC_CITY, 31415u, 0.85f);
    float cin = 0.0f, cout = 0.0f; int nin = 0, nout = 0, nset = 0;
    for (int i = 0; i < s.nbld; i++) {
        const Bld3 *b = &s.bld[i];
        float cx = (b->x0 + b->x1) * 0.5f - 100.0f, cy = (b->y0 + b->y1) * 0.5f - 100.0f;
        float rr2 = sqrtf(cx * cx + cy * cy);
        if (rr2 < 40.0f) { cin += b->h; nin++; }
        else if (rr2 > 85.0f) { cout += b->h; nout++; }
    }
    /* 退台: 存在两栋楼底面包含关系且高度不同 */
    for (int i = 0; i < s.nbld; i++)
        for (int j = 0; j < s.nbld; j++) {
            if (i == j) continue;
            const Bld3 *a = &s.bld[i], *b = &s.bld[j];
            if (a->x0 >= b->x0 - 1e-3f && a->x1 <= b->x1 + 1e-3f &&
                a->y0 >= b->y0 - 1e-3f && a->y1 <= b->y1 + 1e-3f && a->h > b->h + 0.5f) nset++;
        }
    float mi = nin ? cin / (float)nin : 0.0f, mo = nout ? cout / (float)nout : 0.0f;
    char buf[160];
    snprintf(buf, sizeof buf, "中心均高 %.1f (n=%d), 边缘均高 %.1f (n=%d), 退台 %d",
             (double)mi, nin, (double)mo, nout, nset);
    chk("城市中心高边缘低 + 退台", nin > 0 && nout > 0 && mi > mo + 5.0f && nset > 0, buf);
    scene_free(&s);
}

static void test_indoor_doors(void) {
    Scene s; scene_init(&s, 200.0f);
    scene_generate(&s, SC_INDOOR, 2718u, 0.7f);
    /* 找共线墙段之间的门洞缺口 */
    int gaps = 0, walls = 0;
    float bestgap = 0.0f;
    for (int i = 0; i < s.nbld; i++) {
        const Bld3 *a = &s.bld[i];
        if (a->kind != 1) continue;
        walls++;
        int horiz = (a->x1 - a->x0) > (a->y1 - a->y0);
        for (int j = 0; j < s.nbld; j++) {
            if (i == j) continue;
            const Bld3 *b = &s.bld[j];
            if (b->kind != 1) continue;
            if (horiz) {
                if (fabsf(a->y0 - b->y0) > 1e-3f || fabsf(a->y1 - b->y1) > 1e-3f) continue;
                float g = b->x0 - a->x1;
                if (g > 1.5f && g < 3.2f) { gaps++; if (g > bestgap) bestgap = g; }
            } else {
                if (fabsf(a->x0 - b->x0) > 1e-3f || fabsf(a->x1 - b->x1) > 1e-3f) continue;
                float g = b->y0 - a->y1;
                if (g > 1.5f && g < 3.2f) { gaps++; if (g > bestgap) bestgap = g; }
            }
        }
    }
    /* 门洞可穿过: 在缺口中心高度 1.6 m 水平发射, 不应命中相邻两段的端面之间 */
    int pass = 0;
    for (int i = 0; i < s.nbld && pass < 1; i++) {
        const Bld3 *a = &s.bld[i];
        if (a->kind != 1) continue;
        int horiz = (a->x1 - a->x0) > (a->y1 - a->y0);
        for (int j = 0; j < s.nbld; j++) {
            if (i == j) continue;
            const Bld3 *b = &s.bld[j];
            if (b->kind != 1) continue;
            float g;
            V3 o, d;
            if (horiz) {
                if (fabsf(a->y0 - b->y0) > 1e-3f) continue;
                g = b->x0 - a->x1;
                if (g < 1.5f || g > 3.2f) continue;
                float yc = (a->y0 + a->y1) * 0.5f;
                o = v3(a->x1 + g * 0.5f, yc - 6.0f, 1.6f);
                d = v3(0, 1, 0);
            } else {
                if (fabsf(a->x0 - b->x0) > 1e-3f) continue;
                g = b->y0 - a->y1;
                if (g < 1.5f || g > 3.2f) continue;
                float xc = (a->x0 + a->x1) * 0.5f;
                o = v3(xc - 6.0f, a->y1 + g * 0.5f, 1.6f);
                d = v3(1, 0, 0);
            }
            float t; int id; V3 n;
            /* 穿过门洞: 最近命中必须在该墙平面之后 (或无命中) */
            if (scene_hit(&s, o, d, 40.0f, -1, &t, &id, &n) && t < 6.20f) continue;
            pass++;
            break;
        }
    }
    char buf[160];
    snprintf(buf, sizeof buf, "墙段 %d, 门洞缺口 %d (最大 %.2f m), 射线可穿过 %d",
             walls, gaps, (double)bestgap, pass);
    chk("室内 BSP 墙 + 门洞", walls > 10 && gaps > 0 && pass > 0, buf);
    /* 墙两侧都能反射: 从内外两侧命中同一堵墙, 法线相反 */
    int two_sided = 0;
    for (int i = 0; i < s.nbld; i++) {
        const Bld3 *b = &s.bld[i];
        if (b->kind != 1) continue;
        int horiz = (b->x1 - b->x0) > (b->y1 - b->y0);
        V3 nrm = horiz ? v3(0, 1, 0) : v3(1, 0, 0);
        V3 c = v3((b->x0 + b->x1) * 0.5f, (b->y0 + b->y1) * 0.5f, 1.6f);
        float t1, t2; int id1, id2; V3 n1, n2;
        int h1 = scene_hit(&s, ad(c, ml(nrm, 2.0f)), ng(nrm), 10.0f, -1, &t1, &id1, &n1);
        int h2 = scene_hit(&s, sb(c, ml(nrm, 2.0f)), nrm, 10.0f, -1, &t2, &id2, &n2);
        if (h1 && h2 && s.tri[id1].bld == i && s.tri[id2].bld == i && dt(n1, n2) < -0.99f) two_sided++;
    }
    snprintf(buf, sizeof buf, "两侧法线相反的墙 %d / %d", two_sided, walls);
    chk("薄墙两侧均可正确反射", two_sided > walls / 2, buf);
    scene_free(&s);
}

static void test_no_overlap(void) {
    Scene s; scene_init(&s, 200.0f);
    int bad_total = 0;
    for (int m = 0; m < 4; m++) {
        if (m == SC_INDOOR) continue;      /* 墙体在转角处允许搭接 */
        scene_generate(&s, (SceneMode)m, 555u, 0.7f);
        int bad = 0;
        for (int i = 0; i < s.nbld; i++)
            for (int j = i + 1; j < s.nbld; j++) {
                const Bld3 *a = &s.bld[i], *b = &s.bld[j];
                int nested = (a->x0 >= b->x0 - 1e-3f && a->x1 <= b->x1 + 1e-3f &&
                              a->y0 >= b->y0 - 1e-3f && a->y1 <= b->y1 + 1e-3f) ||
                             (b->x0 >= a->x0 - 1e-3f && b->x1 <= a->x1 + 1e-3f &&
                              b->y0 >= a->y0 - 1e-3f && b->y1 <= a->y1 + 1e-3f);
                if (nested) continue;      /* 退台上层 */
                if (a->x0 < b->x1 - 1e-3f && a->x1 > b->x0 + 1e-3f &&
                    a->y0 < b->y1 - 1e-3f && a->y1 > b->y0 + 1e-3f) bad++;
            }
        bad_total += bad;
    }
    char buf[96];
    snprintf(buf, sizeof buf, "CITY/RANDOM/CAMPUS 非退台重叠 %d", bad_total);
    chk("建筑底面互不重叠", bad_total == 0, buf);
    scene_free(&s);
}

/* ================= 11. 材质表 ================= */
static void test_materials(void) {
    char buf[160];
    int ok = (MAT3_COUNT == 8);
    snprintf(buf, sizeof buf, "MAT3_COUNT=%d", MAT3_COUNT);
    chk("材质表 8 项", ok, buf);
    struct { int m; float er, sg, th; } ref[] = {
        { M_CONCRETE, 6.5f, 0.060f, 0.30f },
        { M_BRICK,    4.6f, 0.030f, 0.25f },
        { M_GLASS,    6.0f, 0.006f, 0.02f },
        { M_METAL,    1.0f, 1.0e7f, 0.05f },
        { M_WOOD,     2.1f, 0.008f, 0.15f },
    };
    int bad = 0;
    for (int i = 0; i < 5; i++) {
        const Mat3 *m = &MAT3[ref[i].m];
        if (fabsf(m->er - ref[i].er) > 1e-4f) bad++;
        if (fabsf(m->sigma - ref[i].sg) > 1e-6f * (1.0f + ref[i].sg)) bad++;
        if (fabsf(m->thickness - ref[i].th) > 1e-5f) bad++;
    }
    chk("电磁参数匹配 2D 版本", bad == 0, "混凝土/砖/玻璃/金属/木材 er σ 厚度");
    ok = MAT3[M_ASPHALT].opaque == 1 && MAT3[M_GRASS].opaque == 1;
    for (int i = 0; i < 5; i++) if (MAT3[i].opaque != 0) ok = 0;
    if (MAT3[M_DRYWALL].opaque != 0) ok = 0;
    chk("地面材质 opaque=1 其余 0", ok, "M_ASPHALT / M_GRASS");
    ok = MAT3[M_GLASS].rough < 0.2f && MAT3[M_METAL].metal > 0.8f &&
         MAT3[M_CONCRETE].rough > 0.6f;
    for (int i = 0; i < MAT3_COUNT; i++) {
        const Mat3 *m = &MAT3[i];
        if (!m->name || m->r < 0 || m->r > 1 || m->g < 0 || m->g > 1 || m->b < 0 || m->b > 1) ok = 0;
        if (m->rough < 0 || m->rough > 1 || m->metal < 0 || m->metal > 1) ok = 0;
    }
    chk("外观参数合理", ok, "玻璃低粗糙 / 金属高金属度 / 颜色归一");
}

/* ================= 12. 内存 / 重复生成 ================= */
static void test_memory(void) {
    Scene s; scene_init(&s, 180.0f);
    long base = live_allocs;
    char buf[160];
    int leak = 0;
    for (int it = 0; it < 40; it++) {
        scene_generate(&s, (SceneMode)(it % 4), (unsigned)(it * 37 + 5), 0.2f + 0.7f * (float)(it % 5) / 4.0f);
        if (s.ntri <= 0) leak++;
    }
    long during = live_allocs;
    scene_free(&s);
    long after = live_allocs;
    snprintf(buf, sizeof buf, "40 次重生成: 基线 %ld 峰值 %ld 释放后 %ld (计数%s)",
             base, during, after, ALLOC_TRACKED ? "开" : "关");
    chk("重复 generate 不泄漏", after == base && (!ALLOC_TRACKED || during > base) && leak == 0, buf);

    /* free 后再生成仍可用 */
    scene_generate(&s, SC_CITY, 9u, 0.6f);
    float t; int id; V3 n;
    int h = scene_hit(&s, v3(100, 100, 200), v3(0, 0, -1), 1e6f, -1, &t, &id, &n);
    chk("free 后重新生成可用", h == 1 && s.ntri > 0, "命中正常");
    scene_free(&s);
    scene_free(&s);            /* 二次 free 应安全 */
    chk("二次 scene_free 安全", live_allocs == base, "无双重释放");

    /* 极端尺寸 / 密度不崩溃 */
    float sizes[5] = { 20.0f, 60.0f, 200.0f, 600.0f, 1500.0f };
    int ok = 1;
    char fail[96] = "无";
    for (int i = 0; i < 5; i++) {
        scene_init(&s, sizes[i]);
        for (int m = 0; m < 4; m++) {
            scene_generate(&s, (SceneMode)m, 1u, (m % 2) ? 0.0f : 1.0f);
            if (s.ntri < 3 || s.nbld < 1 || s.bvh_root != 0) {
                ok = 0;
                snprintf(fail, sizeof fail, "size=%.0f %s nbld=%d ntri=%d",
                         (double)sizes[i], MODE_NAME[m], s.nbld, s.ntri);
            }
            float tt; int ii; V3 nn;
            int hh = scene_hit(&s, v3(sizes[i] * 0.5f, sizes[i] * 0.5f, s.max_h + 50.0f),
                               v3(0, 0, -1), 1e6f, -1, &tt, &ii, &nn);
            if (!hh) { ok = 0; snprintf(fail, sizeof fail, "size=%.0f %s 垂直无命中",
                                        (double)sizes[i], MODE_NAME[m]); }
            /* 几何必须留在世界内 (室内户型尤其) */
            for (int k = 0; k < s.ntri; k++)
                for (int j = 0; j < 3; j++)
                    for (int c = 0; c < 2; c++) {
                        float q = s.tri[k].p[j * 3 + c];
                        if (q < -1e-3f || q > sizes[i] + 1e-3f) {
                            ok = 0;
                            snprintf(fail, sizeof fail, "size=%.0f %s 越界 %.2f",
                                     (double)sizes[i], MODE_NAME[m], (double)q);
                        }
                    }
        }
        scene_free(&s);
    }
    snprintf(buf, sizeof buf, "size 20..1500, density 0/1, 四模式; 失败: %s", fail);
    chk("极端参数稳健", ok && live_allocs == base, buf);
}

/* ================= 13. 多种子/多尺寸压力对比 ================= */
static void test_stress(void) {
    Scene s;
    TRng r; r.s = 0xC0FFEEULL;
    tnxt(&r); tnxt(&r);
    float sizes[4] = { 45.0f, 120.0f, 320.0f, 800.0f };
    int rays = 0, mismatch = 0, hits = 0, cases = 0, badnorm = 0;
    float worst_dt = 0.0f;
    for (int it = 0; it < 48; it++) {
        float size = sizes[it % 4];
        SceneMode mode = (SceneMode)((it / 4) % 4);
        unsigned seed = (unsigned)(it * 2654435761u + 17u);
        float den = 0.05f + 0.95f * trnd(&r);
        scene_init(&s, size);
        scene_generate(&s, mode, seed, den);
        cases++;
        for (int i = 0; i < s.ntri; i++) {
            V3 n = v3(s.tri[i].n[0], s.tri[i].n[1], s.tri[i].n[2]);
            if (fabsf(ln(n) - 1.0f) > 1e-5f) badnorm++;
        }
        for (int k = 0; k < 250; k++) {
            V3 o = v3(trr(&r, -0.2f * size, 1.2f * size), trr(&r, -0.2f * size, 1.2f * size),
                      trr(&r, -1.0f, s.max_h * 1.5f + 10.0f));
            float z = trr(&r, -1.0f, 1.0f), ph = trr(&r, 0.0f, 6.2831853f);
            float sr = sqrtf(1.0f - z * z);
            V3 d = v3(sr * cosf(ph), sr * sinf(ph), z);
            if (k % 2 == 0) {           /* 半数射线瞄准世界内随机点, 提高有效覆盖 */
                V3 tgt = v3(trr(&r, 0.0f, size), trr(&r, 0.0f, size), trr(&r, 0.0f, s.max_h + 2.0f));
                V3 dd = sb(tgt, o);
                if (ln(dd) > 1e-3f) d = nm(dd);
            }
            if (k % 6 == 0) d = v3(0, 0, -1);
            if (k % 6 == 1) d = v3(1, 0, 0);
            if (k % 6 == 2) d = v3(0, -1, 0);
            float tmax = (k % 3 == 0) ? trr(&r, 1.0f, size) : 1e6f;
            int skip = (k % 11 == 0) ? (int)(trnd(&r) * (float)s.ntri) % s.ntri : -1;
            float t1, t2; int id1, id2; V3 n1;
            int h1 = scene_hit(&s, o, d, tmax, skip, &t1, &id1, &n1);
            int h2 = brute_hit(&s, o, d, tmax, skip, &t2, &id2);
            rays++;
            if (h1) hits++;
            int ok = (h1 == h2);
            if (ok && h1) {
                if (id1 != id2) ok = 0;
                if (id1 == skip) ok = 0;
                float dd = fabsf(t1 - t2);
                if (dd > worst_dt) worst_dt = dd;
                if (dd > 1e-5f * (1.0f + t2)) ok = 0;
            }
            if (!ok) mismatch++;
        }
        scene_free(&s);
    }
    char buf[192];
    snprintf(buf, sizeof buf, "%d 组(size 45..800, 四模式, 随机密度), %d 射线, 命中 %d, 不符 %d, t 最大差 %.2e, 非单位法线 %d",
             cases, rays, hits, mismatch, (double)worst_dt, badnorm);
    chk("多种子压力 BVH==暴力", mismatch == 0 && badnorm == 0 && hits > rays / 5, buf);
}

/* ================= 14. 无 BVH 时退化为暴力 (外部手工填 tri[]) ================= */
static void push_tri(Scene *s, V3 a, V3 b, V3 c, int mat) {
    if (s->ntri + 1 > s->tcap) {
        int nc = s->tcap ? s->tcap * 2 : 64;
        while (nc < s->ntri + 1) nc *= 2;
        s->tri = (Tri *)realloc(s->tri, (size_t)nc * sizeof(Tri));
        s->tcap = nc;
    }
    Tri *t = &s->tri[s->ntri++];
    t->p[0] = a.x; t->p[1] = a.y; t->p[2] = a.z;
    t->p[3] = b.x; t->p[4] = b.y; t->p[5] = b.z;
    t->p[6] = c.x; t->p[7] = c.y; t->p[8] = c.z;
    V3 n = nm(cr(sb(b, a), sb(c, a)));
    t->n[0] = n.x; t->n[1] = n.y; t->n[2] = n.z;
    t->mat = mat; t->bld = -1;
}

static void test_no_bvh_fallback(void) {
    Scene s; scene_init(&s, 200.0f);
    /* x=100 处的世界尺度介质板 (两个三角形), 不建 BVH */
    push_tri(&s, v3(100, 0, 0), v3(100, 200, 0), v3(100, 200, 60), M_CONCRETE);
    push_tri(&s, v3(100, 0, 0), v3(100, 200, 60), v3(100, 0, 60), M_CONCRETE);
    int ok = (s.bvh_root < 0 && s.order == NULL && s.ntri == 2);
    float t; int id; V3 n;
    int h = scene_hit(&s, v3(50, 100, 1.5f), v3(1, 0, 0), 1e6f, -1, &t, &id, &n);
    /* 该绕序的几何法线为 +X; scene_hit 返回存储法线, 由调用方按需翻转 */
    ok = ok && h && fabsf(t - 50.0f) < 1e-3f && fabsf(n.x - 1.0f) < 1e-6f;
    /* 反向命中另一侧 */
    h = scene_hit(&s, v3(150, 100, 1.5f), v3(-1, 0, 0), 1e6f, -1, &t, &id, &n);
    ok = ok && h && fabsf(t - 50.0f) < 1e-3f;
    /* 两个三角形沿对角线分割: z=1.5 只落在 tri0, z=50 只落在 tri1 */
    h = scene_hit(&s, v3(50, 100, 1.5f), v3(1, 0, 0), 1e6f, -1, &t, &id, &n);
    ok = ok && h && id == 0;
    h = scene_hit(&s, v3(50, 100, 50.0f), v3(1, 0, 0), 1e6f, -1, &t, &id, &n);
    ok = ok && h && id == 1;
    /* skip 掉唯一覆盖该点的三角形 => 无命中 */
    h = scene_hit(&s, v3(50, 100, 1.5f), v3(1, 0, 0), 1e6f, 0, &t, &id, &n);
    ok = ok && !h;
    h = scene_hit(&s, v3(50, 100, 50.0f), v3(1, 0, 0), 1e6f, 1, &t, &id, &n);
    ok = ok && !h;
    /* skip 不覆盖该点的三角形 => 结果不变 */
    h = scene_hit(&s, v3(50, 100, 1.5f), v3(1, 0, 0), 1e6f, 1, &t, &id, &n);
    ok = ok && h && id == 0 && fabsf(t - 50.0f) < 1e-3f;
    /* tmax 上限 */
    h = scene_hit(&s, v3(50, 100, 1.5f), v3(1, 0, 0), 40.0f, -1, &t, &id, &n);
    ok = ok && !h;
    /* 与暴力逐条对比 */
    TRng r; r.s = 777ULL; tnxt(&r);
    int bad = 0;
    for (int i = 0; i < 500; i++) {
        V3 o = v3(trr(&r, -50, 250), trr(&r, -50, 250), trr(&r, -10, 80));
        V3 d = nm(v3(trr(&r, -1, 1), trr(&r, -1, 1), trr(&r, -1, 1)));
        float t1, t2; int i1, i2; V3 nn;
        int h1 = scene_hit(&s, o, d, 1e6f, -1, &t1, &i1, &nn);
        int h2 = brute_hit(&s, o, d, 1e6f, -1, &t2, &i2);
        if (h1 != h2 || (h1 && (i1 != i2 || fabsf(t1 - t2) > 1e-5f))) bad++;
    }
    char buf[128];
    snprintf(buf, sizeof buf, "手工 tri[] 无 BVH: 求交/skip/tmax %s, 500 射线不符 %d",
             ok ? "正确" : "错误", bad);
    chk("无 BVH 退化暴力路径", ok && bad == 0, buf);
    scene_free(&s);
}

int main(void) {
    printf("=== src3/scene.c 自检 ===\n");
    test_materials();

    Scene s;
    scene_init(&s, 200.0f);
    for (int m = 0; m < 4; m++) {
        SceneMode mode = (SceneMode)m;
        printf("--- %s ---\n", MODE_NAME[m]);
        test_generate(&s, mode, 200.0f, 0.65f);
        test_normals(&s, mode);
        test_bvh_struct(&s, mode);
        test_vertical(&s, mode);
        test_horizontal(&s, mode);
        test_bvh_brute(&s, mode, 1000);
        test_skip(&s, mode);
        test_inside(&s, mode);
    }
    scene_free(&s);

    printf("--- 专项 ---\n");
    test_reproducible();
    test_city_skyline();
    test_indoor_doors();
    test_no_overlap();
    test_memory();
    test_stress();
    test_no_bvh_fallback();

    printf("\n=== %d 项检查, %d 失败 ===\n", checks, fails);
    return fails ? 1 : 0;
}