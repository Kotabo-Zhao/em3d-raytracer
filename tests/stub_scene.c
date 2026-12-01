/* 测试桩: 提供 scene.h 的最小自足实现 (暴力三角形求交, 无 BVH)。
   仅用于 tests/test_rt3.c, 不参与产品构建。 */
#include "scene.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

const Mat3 MAT3[] = {
    { L"混凝土", 6.5f, 0.060f, 0.30f, 0.36f, 0.38f, 0.41f, 0.85f, 0.0f, 0 },
    { L"砖墙",   4.6f, 0.030f, 0.25f, 0.54f, 0.35f, 0.27f, 0.90f, 0.0f, 0 },
    { L"玻璃",   6.0f, 0.006f, 0.02f, 0.38f, 0.59f, 0.67f, 0.05f, 0.0f, 0 },
    { L"金属",   1.0f, 1.0e7f, 0.05f, 0.59f, 0.61f, 0.65f, 0.25f, 1.0f, 0 },
    { L"木材",   2.1f, 0.008f, 0.15f, 0.59f, 0.45f, 0.30f, 0.70f, 0.0f, 0 },
    { L"沥青",   5.0f, 0.020f, 0.10f, 0.16f, 0.16f, 0.17f, 0.95f, 0.0f, 1 },
    { L"草地",   4.0f, 0.010f, 0.10f, 0.20f, 0.38f, 0.16f, 0.95f, 0.0f, 1 },
    { L"石膏板", 2.4f, 0.010f, 0.10f, 0.66f, 0.63f, 0.55f, 0.80f, 0.0f, 0 },
};
const int MAT3_COUNT = (int)(sizeof(MAT3) / sizeof(MAT3[0]));

/* ---------------- 动态数组 ---------------- */
static void tri_reserve(Scene *s, int need) {
    if (need <= s->tcap) return;
    int nc = s->tcap ? s->tcap * 2 : 256;
    while (nc < need) nc *= 2;
    s->tri = (Tri *)realloc(s->tri, (size_t)nc * sizeof(Tri));
    s->tcap = nc;
}

static void bld_reserve(Scene *s, int need) {
    if (need <= s->bcap) return;
    int nc = s->bcap ? s->bcap * 2 : 64;
    while (nc < need) nc *= 2;
    s->bld = (Bld3 *)realloc(s->bld, (size_t)nc * sizeof(Bld3));
    s->bcap = nc;
}

static void vtx_reserve(Scene *s, int nv, int ni) {
    if (nv > s->vcap) {
        int nc = s->vcap ? s->vcap * 2 : 1024;
        while (nc < nv) nc *= 2;
        s->vtx = (Vert3 *)realloc(s->vtx, (size_t)nc * sizeof(Vert3));
        s->vcap = nc;
    }
    if (ni > s->icap) {
        int nc = s->icap ? s->icap * 2 : 2048;
        while (nc < ni) nc *= 2;
        s->idx = (unsigned *)realloc(s->idx, (size_t)nc * sizeof(unsigned));
        s->icap = nc;
    }
}

static void add_tri(Scene *s, V3 a, V3 b, V3 c, V3 n, int mat, int bld) {
    tri_reserve(s, s->ntri + 1);
    Tri *t = &s->tri[s->ntri++];
    t->p[0] = a.x; t->p[1] = a.y; t->p[2] = a.z;
    t->p[3] = b.x; t->p[4] = b.y; t->p[5] = b.z;
    t->p[6] = c.x; t->p[7] = c.y; t->p[8] = c.z;
    t->n[0] = n.x; t->n[1] = n.y; t->n[2] = n.z;
    t->mat = mat; t->bld = bld;

    const Mat3 *m = &MAT3[mat];
    vtx_reserve(s, s->nvtx + 3, s->nidx + 3);
    V3 p[3] = { a, b, c };
    for (int i = 0; i < 3; i++) {
        Vert3 *v = &s->vtx[s->nvtx];
        v->px = p[i].x; v->py = p[i].y; v->pz = p[i].z;
        v->nx = n.x; v->ny = n.y; v->nz = n.z;
        v->r = m->r; v->g = m->g; v->b = m->b;
        v->rough = m->rough; v->metal = m->metal;
        s->idx[s->nidx++] = (unsigned)s->nvtx++;
    }
}

static void add_quad(Scene *s, V3 a, V3 b, V3 c, V3 d, int mat, int bld) {
    V3 n = nm(cr(sb(b, a), sb(c, a)));
    add_tri(s, a, b, c, n, mat, bld);
    add_tri(s, a, c, d, n, mat, bld);
}

/* ---------------- 生命周期 ---------------- */
void scene_init(Scene *s, float size) {
    memset(s, 0, sizeof(*s));
    s->size = size > 1.0f ? size : 1.0f;
    s->bvh_root = 0;
}

void scene_free(Scene *s) {
    if (!s) return;
    free(s->bld); free(s->tri); free(s->order);
    free(s->vtx); free(s->idx); free(s->bvh);
    memset(s, 0, sizeof(*s));
}

/* ---------------- 可复现随机数 ---------------- */
typedef struct { unsigned st; } Rng;
static unsigned rng_u(Rng *r) {
    unsigned x = r->st;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    r->st = x ? x : 1u;
    return r->st;
}
static float rng_f(Rng *r) { return (float)(rng_u(r) >> 8) * (1.0f / 16777216.0f); }
static float rng_range(Rng *r, float a, float b) { return a + (b - a) * rng_f(r); }

static void add_box(Scene *s, float x0, float y0, float x1, float y1, float h,
                    int mat, int kind) {
    bld_reserve(s, s->nbld + 1);
    Bld3 *b = &s->bld[s->nbld];
    b->x0 = x0; b->y0 = y0; b->x1 = x1; b->y1 = y1; b->h = h;
    b->mat = mat; b->kind = kind;
    int bi = s->nbld++;
    if (h > s->max_h) s->max_h = h;

    add_quad(s, v3(x0, y0, 0), v3(x1, y0, 0), v3(x1, y0, h), v3(x0, y0, h), mat, bi);
    add_quad(s, v3(x1, y0, 0), v3(x1, y1, 0), v3(x1, y1, h), v3(x1, y0, h), mat, bi);
    add_quad(s, v3(x1, y1, 0), v3(x0, y1, 0), v3(x0, y1, h), v3(x1, y1, h), mat, bi);
    add_quad(s, v3(x0, y1, 0), v3(x0, y0, 0), v3(x0, y0, h), v3(x0, y1, h), mat, bi);
    add_quad(s, v3(x0, y0, h), v3(x1, y0, h), v3(x1, y1, h), v3(x0, y1, h), mat, bi);
}

void scene_generate(Scene *s, SceneMode mode, unsigned seed, float density) {
    free(s->bld); free(s->tri); free(s->order);
    free(s->vtx); free(s->idx); free(s->bvh);
    s->bld = NULL; s->tri = NULL; s->order = NULL;
    s->vtx = NULL; s->idx = NULL; s->bvh = NULL;
    s->nbld = s->bcap = s->ntri = s->tcap = 0;
    s->nvtx = s->vcap = s->nidx = s->icap = 0;
    s->nbvh = s->bvhcap = s->bvh_root = 0;
    s->max_h = 0.0f;
    s->mode = mode; s->seed = seed; s->density = density;
    if (density < 0.0f) density = 0.0f;
    if (density > 1.0f) density = 1.0f;

    float sz = s->size;
    /* 地面 (不透射) */
    add_quad(s, v3(0, 0, 0), v3(sz, 0, 0), v3(sz, sz, 0), v3(0, sz, 0), M_ASPHALT, -1);

    Rng rng; rng.st = seed ? seed : 1u;
    int nc = mode == SC_CITY ? 5 : mode == SC_RANDOM ? 6 : mode == SC_INDOOR ? 3 : 4;
    float hmin = mode == SC_CAMPUS ? 4.0f : 8.0f;
    float hmax = mode == SC_CAMPUS ? 14.0f : mode == SC_INDOOR ? 6.0f : 32.0f;
    float cell = sz / (float)nc;
    int mats[] = { M_CONCRETE, M_BRICK, M_GLASS, M_DRYWALL, M_WOOD };

    for (int j = 0; j < nc; j++) {
        for (int i = 0; i < nc; i++) {
            if (rng_f(&rng) > density) continue;
            float fx = mode == SC_CITY ? 0.70f : rng_range(&rng, 0.45f, 0.80f);
            float fy = mode == SC_CITY ? 0.70f : rng_range(&rng, 0.45f, 0.80f);
            float w = cell * fx, d = cell * fy;
            float x0 = (float)i * cell + (cell - w) * (mode == SC_CITY ? 0.5f : rng_f(&rng));
            float y0 = (float)j * cell + (cell - d) * (mode == SC_CITY ? 0.5f : rng_f(&rng));
            float h = rng_range(&rng, hmin, hmax);
            int mat = mats[rng_u(&rng) % 5u];
            add_box(s, x0, y0, x0 + w, y0 + d, h, mat, 0);
        }
    }
}

/* ---------------- 暴力求交 (Moller-Trumbore, 双面) ---------------- */
static int tri_hit(const Tri *t, const double o[3], const double d[3],
                   double tmax, double *tout) {
    double e1[3], e2[3];
    for (int i = 0; i < 3; i++) {
        e1[i] = (double)t->p[3 + i] - (double)t->p[i];
        e2[i] = (double)t->p[6 + i] - (double)t->p[i];
    }
    double pv[3] = { d[1] * e2[2] - d[2] * e2[1],
                     d[2] * e2[0] - d[0] * e2[2],
                     d[0] * e2[1] - d[1] * e2[0] };
    double det = e1[0] * pv[0] + e1[1] * pv[1] + e1[2] * pv[2];
    if (fabs(det) < 1e-12) return 0;
    double inv = 1.0 / det;
    double tv[3] = { o[0] - t->p[0], o[1] - t->p[1], o[2] - t->p[2] };
    double u = (tv[0] * pv[0] + tv[1] * pv[1] + tv[2] * pv[2]) * inv;
    if (u < -1e-9 || u > 1.0 + 1e-9) return 0;
    double qv[3] = { tv[1] * e1[2] - tv[2] * e1[1],
                     tv[2] * e1[0] - tv[0] * e1[2],
                     tv[0] * e1[1] - tv[1] * e1[0] };
    double v = (d[0] * qv[0] + d[1] * qv[1] + d[2] * qv[2]) * inv;
    if (v < -1e-9 || u + v > 1.0 + 1e-9) return 0;
    double tt = (e2[0] * qv[0] + e2[1] * qv[1] + e2[2] * qv[2]) * inv;
    if (tt <= 1e-6 || tt >= tmax) return 0;
    *tout = tt;
    return 1;
}

int scene_hit(const Scene *s, V3 o, V3 d, float tmax, int skip,
              float *t_out, int *tri_out, V3 *n_out) {
    if (!s || s->ntri <= 0) return 0;
    double oo[3] = { o.x, o.y, o.z };
    double dd[3] = { d.x, d.y, d.z };
    double best = tmax > 0.0f ? (double)tmax : 1e30;
    int bi = -1;
    for (int i = 0; i < s->ntri; i++) {
        if (i == skip) continue;
        double tt;
        if (tri_hit(&s->tri[i], oo, dd, best, &tt)) { best = tt; bi = i; }
    }
    if (bi < 0) return 0;
    if (t_out) *t_out = (float)best;
    if (tri_out) *tri_out = bi;
    if (n_out) *n_out = v3(s->tri[bi].n[0], s->tri[bi].n[1], s->tri[bi].n[2]);
    return 1;
}

int scene_inside(const Scene *s, V3 p) {
    if (!s) return 0;
    for (int i = 0; i < s->nbld; i++) {
        const Bld3 *b = &s->bld[i];
        if (p.x >= b->x0 && p.x <= b->x1 && p.y >= b->y0 && p.y <= b->y1 &&
            p.z >= 0.0f && p.z <= b->h)
            return 1;
    }
    return 0;
}