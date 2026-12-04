/* 3D 场景几何: 材质表 / 四种场景生成 / 三角形化 / 渲染网格 / BVH 求交 */
#include "em3d/trace.h"
#include "em3d/scene.h"
#include "em3d/curved.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* ---------- 材质表 (顺序必须匹配 scene.h 的 enum) ----------
   电磁参数沿用已验证的 2D 版本; 外观为现代城市风格。 */
const Mat3 MAT3[] = {
    /* name        er    sigma   thick    r      g      b     rough  metal  opaque */
    { "混凝土",   6.5f, 0.060f, 0.30f, 0.545f, 0.565f, 0.605f, 0.82f, 0.02f, 0 },
    { "砖墙",     4.6f, 0.030f, 0.25f, 0.585f, 0.365f, 0.270f, 0.88f, 0.02f, 0 },
    { "玻璃",     6.0f, 0.006f, 0.02f, 0.400f, 0.660f, 0.760f, 0.08f, 0.55f, 0 },
    { "金属",     1.0f, 1.0e7f, 0.05f, 0.720f, 0.745f, 0.780f, 0.22f, 0.95f, 0 },
    { "木材",     2.1f, 0.008f, 0.15f, 0.580f, 0.440f, 0.290f, 0.72f, 0.03f, 0 },
    { "沥青",     3.0f, 0.001f, 0.10f, 0.145f, 0.150f, 0.165f, 0.95f, 0.00f, 1 },
    { "草地",     3.0f, 0.001f, 0.10f, 0.235f, 0.420f, 0.215f, 0.98f, 0.00f, 1 },
    { "石膏板",   2.4f, 0.010f, 0.10f, 0.755f, 0.730f, 0.675f, 0.90f, 0.00f, 0 },
    { "植物树冠", 1.5f, 0.020f, 0.40f, 0.165f, 0.455f, 0.185f, 0.92f, 0.00f, 0 },
    { "人体行人", 40.0f,1.800f, 0.25f, 0.280f, 0.420f, 0.660f, 0.78f, 0.02f, 0 },
    { "路灯发光", 4.5f, 0.005f, 0.05f, 1.000f, 0.880f, 0.560f, 0.15f, 0.10f, 0 },
};
const int MAT3_COUNT = (int)(sizeof(MAT3) / sizeof(MAT3[0]));

/* ---------- 可复现 PRNG (xorshift64*, 与 src/map.c 一致) ---------- */
typedef struct { unsigned long long s; } Rng;

static unsigned long long rng_next(Rng *r) {
    unsigned long long x = r->s;
    x ^= x >> 12; x ^= x << 25; x ^= x >> 27;
    r->s = x;
    return x * 2685821657736338717ULL;
}
static float rnd(Rng *r) { return (float)((double)(rng_next(r) >> 11) * (1.0 / 9007199254740992.0)); }
static float rr(Rng *r, float a, float b) { return a + (b - a) * rnd(r); }

/* ---------- 动态数组 ---------- */
#define RESERVE(ptr, n, cap, need, T)                                        \
    do {                                                                     \
        if ((need) > (cap)) {                                                \
            int nc_ = (cap) > 0 ? (cap) : 64;                                \
            while (nc_ < (need)) nc_ *= 2;                                   \
            void *p_ = realloc((ptr), (size_t)nc_ * sizeof(T));              \
            if (!p_) { fprintf(stderr, "scene: out of memory\n"); exit(1); } \
            (ptr) = (T *)p_; (cap) = nc_;                                    \
        }                                                                    \
    } while (0)

static Bld3 *push_bld(Scene *s, float x0, float y0, float x1, float y1,
                      float h, int mat, int kind) {
    RESERVE(s->bld, s->nbld, s->bcap, s->nbld + 1, Bld3);
    Bld3 *b = &s->bld[s->nbld++];
    b->x0 = x0; b->y0 = y0; b->x1 = x1; b->y1 = y1;
    b->h = h; b->mat = mat; b->kind = kind;
    if (h > s->max_h) s->max_h = h;
    return b;
}

/* 四边形 p0..p3 从法线正向看为 CCW, 拆成两个三角形 */
static void quad(Scene *s, V3 p0, V3 p1, V3 p2, V3 p3, V3 n, int mat, int bld) {
    RESERVE(s->tri, s->ntri, s->tcap, s->ntri + 2, Tri);
    V3 pp[4] = { p0, p1, p2, p3 };
    int ix[6] = { 0, 1, 2, 0, 2, 3 };
    for (int k = 0; k < 2; k++) {
        Tri *t = &s->tri[s->ntri++];
        for (int j = 0; j < 3; j++) {
            t->p[j * 3 + 0] = pp[ix[k * 3 + j]].x;
            t->p[j * 3 + 1] = pp[ix[k * 3 + j]].y;
            t->p[j * 3 + 2] = pp[ix[k * 3 + j]].z;
        }
        t->n[0] = n.x; t->n[1] = n.y; t->n[2] = n.z;
        t->mat = mat; t->bld = bld;
    }
}

/* 实心盒: 注册建筑 + 4 侧面 + 顶面 (底面贴地不生成), 法线朝外、外部看 CCW */
static int add_box(Scene *s, float x0, float y0, float x1, float y1,
                   float z0, float z1, int mat, int kind) {
    if (x1 - x0 < 0.05f || y1 - y0 < 0.05f || z1 - z0 < 0.05f) return -1;
    int id = s->nbld;
    push_bld(s, x0, y0, x1, y1, z1, mat, kind);
    quad(s, v3(x0, y0, z0), v3(x1, y0, z0), v3(x1, y0, z1), v3(x0, y0, z1), v3(0, -1, 0), mat, id);
    quad(s, v3(x1, y0, z0), v3(x1, y1, z0), v3(x1, y1, z1), v3(x1, y0, z1), v3(1, 0, 0), mat, id);
    quad(s, v3(x1, y1, z0), v3(x0, y1, z0), v3(x0, y1, z1), v3(x1, y1, z1), v3(0, 1, 0), mat, id);
    quad(s, v3(x0, y1, z0), v3(x0, y0, z0), v3(x0, y0, z1), v3(x0, y1, z1), v3(-1, 0, 0), mat, id);
    quad(s, v3(x0, y0, z1), v3(x1, y0, z1), v3(x1, y1, z1), v3(x0, y1, z1), v3(0, 0, 1), mat, id);
    return id;
}

/* 道路/铺装: 只有顶面的薄板, 不注册建筑 */
static void add_slab(Scene *s, float x0, float y0, float x1, float y1, float z, int mat) {
    if (x1 - x0 < 0.05f || y1 - y0 < 0.05f) return;
    quad(s, v3(x0, y0, z), v3(x1, y0, z), v3(x1, y1, z), v3(x0, y1, z), v3(0, 0, 1), mat, -1);
}

/* 单三角形写入 s->tri[] (供场景生成时构建任意异形建筑/屋顶/树木/路灯/行人) */
static void tri_raw(Scene *s, V3 a, V3 b, V3 c, int mat, int bld) {
    V3 n = nm(cr(sb(b, a), sb(c, a)));
    if (ln(n) < 1e-6f) return;
    RESERVE(s->tri, s->ntri, s->tcap, s->ntri + 1, Tri);
    Tri *t = &s->tri[s->ntri++];
    t->p[0] = a.x; t->p[1] = a.y; t->p[2] = a.z;
    t->p[3] = b.x; t->p[4] = b.y; t->p[5] = b.z;
    t->p[6] = c.x; t->p[7] = c.y; t->p[8] = c.z;
    t->n[0] = n.x; t->n[1] = n.y; t->n[2] = n.z;
    t->mat = mat; t->bld = bld;
}

/* 建筑尖顶/坡屋顶装饰 (四坡攒尖顶) */
static void add_pitched_roof(Scene *s, float x0, float y0, float x1, float y1, float z0, float rh, int mat, int bld) {
    float cx = 0.5f * (x0 + x1), cy = 0.5f * (y0 + y1);
    V3 p0 = v3(x0, y0, z0), p1 = v3(x1, y0, z0), p2 = v3(x1, y1, z0), p3 = v3(x0, y1, z0);
    V3 ap = v3(cx, cy, z0 + rh);
    tri_raw(s, p0, p1, ap, mat, bld);
    tri_raw(s, p1, p2, ap, mat, bld);
    tri_raw(s, p2, p3, ap, mat, bld);
    tri_raw(s, p3, p0, ap, mat, bld);
}

/* 任意 N 边形棱柱建筑 (支持六边形/八边形/异形塔楼) */
static void add_poly_prism_raw(Scene *s, float cx, float cy, float r, float z0, float z1, int sides, int mat) {
    if (sides < 3) sides = 6;
    int bid = s->nbld;
    push_bld(s, cx - r, cy - r, cx + r, cy + r, z1, mat, 0);
    V3 top_c = v3(cx, cy, z1);
    for (int i = 0; i < sides; i++) {
        float a0 = (float)i * 6.2831853f / (float)sides + 0.3927f;
        float a1 = (float)(i + 1) * 6.2831853f / (float)sides + 0.3927f;
        V3 b0 = v3(cx + r * cosf(a0), cy + r * sinf(a0), z0);
        V3 b1 = v3(cx + r * cosf(a1), cy + r * sinf(a1), z0);
        V3 t0 = v3(b0.x, b0.y, z1), t1 = v3(b1.x, b1.y, z1);
        tri_raw(s, b0, b1, t1, mat, bid);
        tri_raw(s, b0, t1, t0, mat, bid);
        tri_raw(s, top_c, t0, t1, mat, bid);
    }
}

/* ==================== AAA 级高精度程序化 3D 资产 (参与真实 SAH-BVH 电磁传播) ==================== */
static void add_tapered_cyl(Scene *s, V3 a, V3 b, float r0, float r1, int segs, int mat, int bid) {
    V3 axis = sb(b, a);
    float len = ln(axis);
    if (len < 1e-4f) return;
    V3 w = ml(axis, 1.0f / len);
    V3 up = (fabsf(w.z) < 0.9f) ? v3(0, 0, 1) : v3(1, 0, 0);
    V3 u = nm(v3cross(up, w));
    V3 v = v3cross(w, u);
    for (int i = 0; i < segs; i++) {
        float t0 = (float)i * 6.2831853f / (float)segs;
        float t1 = (float)(i + 1) * 6.2831853f / (float)segs;
        float c0 = cosf(t0), s0 = sinf(t0), c1 = cosf(t1), s1 = sinf(t1);
        V3 d0 = ad(ml(u, c0), ml(v, s0));
        V3 d1 = ad(ml(u, c1), ml(v, s1));
        V3 p00 = ad(a, ml(d0, r0)), p01 = ad(a, ml(d1, r0));
        V3 p10 = ad(b, ml(d0, r1)), p11 = ad(b, ml(d1, r1));
        tri_raw(s, p00, p01, p11, mat, bid);
        tri_raw(s, p00, p11, p10, mat, bid);
    }
}

static void add_octa_sphere(Scene *s, float cx, float cy, float cz, float rx, float ry, float rz,
                            int stacks, int slices, int mat, int bid) {
    for (int i = 0; i < stacks; i++) {
        float p0 = -1.5707963f + 3.1415926f * (float)i / (float)stacks;
        float p1 = -1.5707963f + 3.1415926f * (float)(i + 1) / (float)stacks;
        float cp0 = cosf(p0), sp0 = sinf(p0), cp1 = cosf(p1), sp1 = sinf(p1);
        for (int j = 0; j < slices; j++) {
            float t0 = 6.2831853f * (float)j / (float)slices;
            float t1 = 6.2831853f * (float)(j + 1) / (float)slices;
            V3 v00 = v3(cx + rx*cp0*cosf(t0), cy + ry*cp0*sinf(t0), cz + rz*sp0);
            V3 v10 = v3(cx + rx*cp0*cosf(t1), cy + ry*cp0*sinf(t1), cz + rz*sp0);
            V3 v11 = v3(cx + rx*cp1*cosf(t1), cy + ry*cp1*sinf(t1), cz + rz*sp1);
            V3 v01 = v3(cx + rx*cp1*cosf(t0), cy + ry*cp1*sinf(t0), cz + rz*sp1);
            if (i > 0)          tri_raw(s, v00, v10, v11, mat, bid);
            if (i < stacks - 1) tri_raw(s, v00, v11, v01, mat, bid);
        }
    }
}

static void add_rot_box(Scene *s, float cx, float cy, float z0, float z1,
                        float hx, float hy, float yaw, int mat, int bid) {
    float c = cosf(yaw), sn = sinf(yaw);
    V3 b[4], t[4];
    float lx[4] = { -hx, hx, hx, -hx };
    float ly[4] = { -hy, -hy, hy, hy };
    for (int i = 0; i < 4; i++) {
        float wx = cx + lx[i]*c - ly[i]*sn;
        float wy = cy + lx[i]*sn + ly[i]*c;
        b[i] = v3(wx, wy, z0);
        t[i] = v3(wx, wy, z1);
    }
    for (int i = 0; i < 4; i++) {
        int j = (i + 1) & 3;
        tri_raw(s, b[i], b[j], t[j], mat, bid);
        tri_raw(s, b[i], t[j], t[i], mat, bid);
    }
    tri_raw(s, t[0], t[1], t[2], mat, bid);
    tri_raw(s, t[0], t[2], t[3], mat, bid);
}

/* AAA 级自然行道树: 粗根收分树干 + 3 根自然斜枝 + 5 团不对称蓬松球冠 (M_WOOD + M_FOLIAGE) */
static void add_tree_raw(Scene *s, float cx, float cy, float sc) {
    float th = 2.35f * sc;
    /* 树池石沿 */
    add_tapered_cyl(s, v3(cx, cy, 0.0f), v3(cx, cy, 0.22f), 0.72f*sc, 0.68f*sc, 8, M_CONCRETE, -1);
    /* 根部微膨、上部收分树干 */
    add_tapered_cyl(s, v3(cx, cy, 0.0f), v3(cx + 0.06f*sc, cy - 0.04f*sc, th), 0.25f*sc, 0.13f*sc, 8, M_WOOD, -1);
    /* 3 根自然分叉主枝 */
    V3 top = v3(cx + 0.06f*sc, cy - 0.04f*sc, th * 0.88f);
    V3 b1 = v3(cx + 0.95f*sc, cy + 0.35f*sc, th + 1.15f*sc);
    V3 b2 = v3(cx - 0.85f*sc, cy + 0.55f*sc, th + 1.25f*sc);
    V3 b3 = v3(cx - 0.15f*sc, cy - 0.95f*sc, th + 1.05f*sc);
    add_tapered_cyl(s, top, b1, 0.11f*sc, 0.05f*sc, 5, M_WOOD, -1);
    add_tapered_cyl(s, top, b2, 0.11f*sc, 0.05f*sc, 5, M_WOOD, -1);
    add_tapered_cyl(s, top, b3, 0.10f*sc, 0.05f*sc, 5, M_WOOD, -1);
    /* 5 团重叠丰满树冠 (低面数平滑椭球簇, 避免生硬圆锥感) */
    add_octa_sphere(s, cx,            cy,            th + 1.75f*sc, 1.55f*sc, 1.48f*sc, 1.35f*sc, 5, 8, M_FOLIAGE, -1);
    add_octa_sphere(s, b1.x + 0.2f*sc, b1.y,         b1.z + 0.45f*sc, 1.18f*sc, 1.12f*sc, 0.95f*sc, 4, 7, M_FOLIAGE, -1);
    add_octa_sphere(s, b2.x - 0.15f*sc, b2.y + 0.1f*sc, b2.z + 0.40f*sc, 1.15f*sc, 1.08f*sc, 0.98f*sc, 4, 7, M_FOLIAGE, -1);
    add_octa_sphere(s, b3.x,          b3.y - 0.15f*sc, b3.z + 0.35f*sc, 1.10f*sc, 1.15f*sc, 0.90f*sc, 4, 7, M_FOLIAGE, -1);
    add_octa_sphere(s, cx + 0.1f*sc,  cy + 0.08f*sc, th + 2.85f*sc, 1.05f*sc, 0.98f*sc, 0.85f*sc, 4, 7, M_FOLIAGE, -1);
}

/* AAA 级现代弧形鹅颈路灯: 铸铁八角底座 + 收分钢杆 + 5段平滑弧形悬臂 + 流线型LED灯壳 */
static void add_streetlight_raw(Scene *s, float cx, float cy, float h, float dx, float dy) {
    float dlen = sqrtf(dx*dx + dy*dy);
    if (dlen < 1e-4f) { dx = 1.0f; dy = 0.0f; } else { dx /= dlen; dy /= dlen; }
    float yaw = atan2f(dy, dx);
    /* 铸铁底座与收分主灯杆 */
    add_tapered_cyl(s, v3(cx, cy, 0.0f), v3(cx, cy, 0.55f), 0.24f, 0.16f, 8, M_METAL, -1);
    add_tapered_cyl(s, v3(cx, cy, 0.55f), v3(cx, cy, h - 0.65f), 0.11f, 0.065f, 8, M_METAL, -1);
    /* 5 段平滑鹅颈弧形悬臂 */
    V3 prev = v3(cx, cy, h - 0.65f);
    for (int k = 1; k <= 5; k++) {
        float t = (float)k / 5.0f;
        float ang = t * 1.45f; /* 0 -> ~83 deg */
        float rad = 1.55f * (1.0f - cosf(ang));
        float zz  = (h - 0.65f) + 0.95f * sinf(ang);
        V3 cur = v3(cx + dx * rad, cy + dy * rad, zz);
        add_tapered_cyl(s, prev, cur, 0.060f - 0.015f*t, 0.055f - 0.015f*t, 6, M_METAL, -1);
        prev = cur;
    }
    /* 流线型金属灯罩 + 底部高亮发光 LED 面板 */
    add_rot_box(s, prev.x + dx*0.18f, prev.y + dy*0.18f, prev.z - 0.05f, prev.z + 0.11f, 0.36f, 0.16f, yaw, M_METAL, -1);
    add_rot_box(s, prev.x + dx*0.20f, prev.y + dy*0.20f, prev.z - 0.10f, prev.z - 0.04f, 0.28f, 0.12f, yaw, M_LAMP, -1);
}

/* AAA 级自然行走姿态行人: 球形头颈 + 收分夹克躯干 + 摆动双臂 + 迈步双腿 + 鞋履 (1.76m) */
static void add_human_raw(Scene *s, float cx, float cy) {
    /* 迈步双腿 (左前右后自然步态) */
    add_tapered_cyl(s, v3(cx - 0.10f, cy + 0.12f, 0.06f), v3(cx - 0.09f, cy + 0.02f, 0.84f), 0.058f, 0.082f, 6, M_ASPHALT, -1);
    add_tapered_cyl(s, v3(cx + 0.10f, cy - 0.12f, 0.06f), v3(cx + 0.09f, cy - 0.02f, 0.84f), 0.058f, 0.082f, 6, M_ASPHALT, -1);
    /* 双鞋 */
    add_rot_box(s, cx - 0.10f, cy + 0.16f, 0.0f, 0.07f, 0.06f, 0.11f, 0.0f, M_METAL, -1);
    add_rot_box(s, cx + 0.10f, cy - 0.08f, 0.0f, 0.07f, 0.06f, 0.11f, 0.0f, M_METAL, -1);
    /* 雕塑感躯干与肩部 (M_HUMAN 高含水介电体) */
    add_tapered_cyl(s, v3(cx, cy, 0.82f), v3(cx, cy, 1.44f), 0.14f, 0.19f, 8, M_HUMAN, -1);
    add_octa_sphere(s, cx, cy, 1.41f, 0.23f, 0.13f, 0.09f, 3, 7, M_HUMAN, -1);
    /* 左右摆动双臂 */
    add_tapered_cyl(s, v3(cx - 0.22f, cy, 1.38f), v3(cx - 0.25f, cy - 0.14f, 0.86f), 0.052f, 0.038f, 5, M_HUMAN, -1);
    add_tapered_cyl(s, v3(cx + 0.22f, cy, 1.38f), v3(cx + 0.25f, cy + 0.14f, 0.86f), 0.052f, 0.038f, 5, M_HUMAN, -1);
    /* 颈部与圆润头部 */
    add_tapered_cyl(s, v3(cx, cy, 1.44f), v3(cx, cy, 1.54f), 0.055f, 0.052f, 6, M_WOOD, -1);
    add_octa_sphere(s, cx, cy, 1.64f, 0.105f, 0.115f, 0.125f, 4, 8, M_WOOD, -1);
}

/* AAA 级城市现代轿车: 流线车身 + 玻璃座舱 + 4 车轮 + 发光前大灯 (参与金属车身反射与遮挡) */
static void add_car_raw(Scene *s, float cx, float cy, float yaw, int body_mat) {
    float c = cosf(yaw), sn = sinf(yaw);
    /* 底盘与流线主车身 (长 4.4m, 宽 1.85m, 离地 0.22m~0.88m) */
    add_rot_box(s, cx, cy, 0.22f, 0.86f, 2.20f, 0.92f, yaw, body_mat, -1);
    /* 玻璃乘员舱 (0.86m ~ 1.46m, 前后收分) */
    add_rot_box(s, cx - 0.18f*c, cy - 0.18f*sn, 0.86f, 1.44f, 1.12f, 0.78f, yaw, M_GLASS, -1);
    /* 车顶金属盖 */
    add_rot_box(s, cx - 0.18f*c, cy - 0.18f*sn, 1.44f, 1.50f, 0.96f, 0.72f, yaw, body_mat, -1);
    /* 四个深色轮胎 */
    float wx[4] = { 1.35f, 1.35f, -1.35f, -1.35f };
    float wy[4] = { 0.88f, -0.88f, 0.88f, -0.88f };
    for (int k = 0; k < 4; k++) {
        float px = cx + wx[k]*c - wy[k]*sn;
        float py = cy + wx[k]*sn + wy[k]*c;
        add_rot_box(s, px, py, 0.0f, 0.58f, 0.30f, 0.14f, yaw, M_ASPHALT, -1);
    }
    /* 发光 LED 前大灯 */
    for (int side = -1; side <= 1; side += 2) {
        float lx = cx + 2.22f*c - (side * 0.65f)*sn;
        float ly = cy + 2.22f*sn + (side * 0.65f)*c;
        add_rot_box(s, lx, ly, 0.50f, 0.68f, 0.06f, 0.16f, yaw, M_LAMP, -1);
    }
}

/* 屋顶 5G Massive MIMO 基站抱杆与三扇区天线阵 + HVAC 空调机组 */
static void add_rooftop_details(Scene *s, float x0, float y0, float x1, float y1, float h, int has_5g, int bid) {
    float wx = x1 - x0, wy = y1 - y0;
    float cx = 0.5f * (x0 + x1), cy = 0.5f * (y0 + y1);
    if (wx > 6.5f && wy > 6.5f) {
        /* 屋顶女儿墙装饰框与 HVAC 冷却机组 */
        add_rot_box(s, x0 + wx*0.28f, y0 + wy*0.28f, h, h + 1.35f, 1.25f, 0.85f, 0.0f, M_METAL, bid);
        add_rot_box(s, x0 + wx*0.28f, y0 + wy*0.56f, h, h + 1.15f, 0.95f, 0.75f, 0.0f, M_CONCRETE, bid);
    }
    if (has_5g && wx > 5.0f && wy > 5.0f) {
        /* 5G 基站钢抱杆 + 3 面相控阵天线面板 + 顶部航空警示红灯 */
        float mx = cx + wx * 0.18f, my = cy + wy * 0.18f;
        add_tapered_cyl(s, v3(mx, my, h), v3(mx, my, h + 4.8f), 0.14f, 0.09f, 6, M_METAL, bid);
        for (int a = 0; a < 3; a++) {
            float ang = (float)a * 2.0943951f;
            float px = mx + cosf(ang) * 0.42f, py = my + sinf(ang) * 0.42f;
            add_rot_box(s, px, py, h + 3.1f, h + 4.5f, 0.09f, 0.24f, ang, M_CONCRETE, bid);
        }
        add_octa_sphere(s, mx, my, h + 4.95f, 0.16f, 0.16f, 0.16f, 3, 6, M_LAMP, bid);
    }
}

static int pick_mat(Rng *r) {
    float u = rnd(r);
    if (u < 0.40f) return M_CONCRETE;
    if (u < 0.66f) return M_BRICK;
    if (u < 0.82f) return M_GLASS;
    if (u < 0.92f) return M_WOOD;
    return M_METAL;
}

/* 低密度/极小世界时保证至少有一栋楼, 避免空场景 */
static void fallback_box(Scene *s) {
    float S = s->size;
    float w = clampf(S * 0.20f, 4.0f, 40.0f);
    float c = S * 0.5f;
    add_box(s, c - w * 0.5f, c - w * 0.5f, c + w * 0.5f, c + w * 0.5f,
            0.0f, clampf(S * 0.10f, 8.0f, 30.0f), M_CONCRETE, 0);
}

/* ---------- 场景 1: 城市街区 ---------- */
static void gen_city(Scene *s, Rng *r, float den) {
    float S = s->size;
    float street = rr(r, 0.050f, 0.075f) * S;
    float block = clampf(0.155f * S, 14.0f, 44.0f);
    float pitch = block + street;
    int nx = (int)((S - street) / pitch); if (nx < 1) nx = 1;
    int ny = (int)((S - street) / pitch); if (ny < 1) ny = 1;
    float ox = (S - ((float)nx * pitch - street)) * 0.5f;
    float oy = (S - ((float)ny * pitch - street)) * 0.5f;
    float cx = S * 0.5f, cy = S * 0.5f;
    float rad = S * 0.5f;

    for (int j = 0; j < ny; j++) {
        for (int i = 0; i < nx; i++) {
            float bx = ox + (float)i * pitch, by = oy + (float)j * pitch;
            if (rnd(r) > den) continue;                       /* 空地/广场 */
            float bcx = bx + block * 0.5f, bcy = by + block * 0.5f;
            float dx = (bcx - cx) / rad, dy = (bcy - cy) / rad;
            float central = clampf(1.0f - sqrtf(dx * dx + dy * dy), 0.0f, 1.0f);

            int nb = 1 + (int)(den * 3.0f);                   /* 1..4 栋/街区 */
            if (nb > 4) nb = 4;
            if (nb >= 2 && rnd(r) < 0.30f) nb--;
            float inset = clampf(block * 0.05f, 1.0f, 3.0f);
            float gap = clampf(block * 0.07f, 1.5f, 3.5f);
            float x0 = bx + inset, y0 = by + inset;
            float x1 = bx + block - inset, y1 = by + block - inset;

            /* 分隔线必须在 k 循环外抽一次: 否则各栋用不同分隔线会互相重叠 */
            float f2 = rr(r, 0.40f, 0.60f);
            int vert2 = rnd(r) < 0.5f;
            float sx2 = x0 + (x1 - x0) * f2, sy2 = y0 + (y1 - y0) * f2;
            float fx = rr(r, 0.38f, 0.62f), fy = rr(r, 0.38f, 0.62f);
            float sx4 = x0 + (x1 - x0) * fx, sy4 = y0 + (y1 - y0) * fy;

            for (int k = 0; k < nb; k++) {
                float fx0 = x0, fy0 = y0, fx1 = x1, fy1 = y1;
                if (nb == 2) {
                    if (vert2) { if (k == 0) fx1 = sx2 - gap; else fx0 = sx2 + gap; }
                    else       { if (k == 0) fy1 = sy2 - gap; else fy0 = sy2 + gap; }
                } else if (nb >= 3) {
                    fx0 = (k & 1) ? sx4 + gap : x0;
                    fx1 = (k & 1) ? x1 : sx4 - gap;
                    fy0 = (k & 2) ? sy4 + gap : y0;
                    fy1 = (k & 2) ? y1 : sy4 - gap;
                }
                if (fx1 - fx0 < 4.0f || fy1 - fy0 < 4.0f) continue;

                /* 市中心高、边缘低 */
                float hmax = 14.0f + 46.0f * central;
                float h = clampf(8.0f + (hmax - 8.0f) * (0.30f + 0.70f * rnd(r)), 8.0f, 60.0f);
                int mat = pick_mat(r);
                if (h > 34.0f && rnd(r) < 0.65f) mat = (rnd(r) < 0.5f) ? M_GLASS : M_METAL;
                if (central > 0.55f && rnd(r) < 0.26f) {
                    /* 市中心地标: 八边形异形玻璃幕墙塔楼 + 顶部收分冠顶 */
                    float pr = 0.45f * fminf(fx1 - fx0, fy1 - fy0);
                    float pcx = 0.5f * (fx0 + fx1), pcy = 0.5f * (fy0 + fy1);
                    add_poly_prism_raw(s, pcx, pcy, pr, 0.0f, h, 8, M_GLASS);
                    if (pr > 3.2f) {
                        add_poly_prism_raw(s, pcx, pcy, pr * 0.62f, h, h + 6.5f, 8, M_METAL);
                        add_tapered_cyl(s, v3(pcx, pcy, h + 6.5f), v3(pcx, pcy, h + 15.5f), 0.38f, 0.06f, 6, M_METAL, -1);
                        add_octa_sphere(s, pcx, pcy, h + 15.6f, 0.24f, 0.24f, 0.24f, 3, 6, M_LAMP, -1);
                    }
                } else {
                    int bid0 = add_box(s, fx0, fy0, fx1, fy1, 0.0f, h, mat, 0);
                    /* 退台塔身 / 屋顶设备间 / 坡屋顶装饰，让城市天际线富有建筑层次感 */
                    if (h > 18.0f && rnd(r) < 0.45f) {
                        float sw = (fx1 - fx0) * rr(r, 0.14f, 0.28f);
                        float sd = (fy1 - fy0) * rr(r, 0.14f, 0.28f);
                        float ux0 = fx0 + sw, uy0 = fy0 + sd, ux1 = fx1 - sw, uy1 = fy1 - sd;
                        float h2 = clampf(h + rr(r, 5.0f, 16.0f), 8.0f, 60.0f);
                        if (ux1 - ux0 > 3.0f && uy1 - uy0 > 3.0f && h2 > h + 1.0f) {
                            add_box(s, ux0, uy0, ux1, uy1, h, h2, mat == M_GLASS ? M_METAL : mat, 0);
                            if (ux1 - ux0 > 5.0f && uy1 - uy0 > 5.0f)
                                add_box(s, ux0 + 1.2f, uy0 + 1.2f, ux1 - 1.2f, uy1 - 1.2f, h2, h2 + 2.6f, M_METAL, 0);
                            add_rooftop_details(s, ux0, uy0, ux1, uy1, h2, rnd(r) < 0.45f, bid0);
                        }
                    } else if (h < 18.0f && rnd(r) < 0.40f && bid0 >= 0) {
                        add_pitched_roof(s, fx0, fy0, fx1, fy1, h, rr(r, 2.2f, 4.5f), M_BRICK, bid0);
                    } else if (bid0 >= 0) {
                        add_rooftop_details(s, fx0, fy0, fx1, fy1, h, rnd(r) < 0.35f, bid0);
                    }
                }
            }
        }
    }
    /* 沿城市街道两侧布置行道树、发光路灯与行人障碍物 (参与真实 3D 遮挡/透射/散射) */
    for (int j = 0; j < ny; j++) {
        for (int i = 0; i < nx; i++) {
            float bx = ox + (float)i * pitch, by = oy + (float)j * pitch;
            float sx_edge = bx + block + street * 0.22f;
            float sy_edge = by + block + street * 0.22f;
            /* 抬升式混凝土人行道基座 (0.16m 路缘石层次感) */
            add_rot_box(s, bx + block * 0.5f, by + block * 0.5f, 0.0f, 0.16f,
                        block * 0.5f + 0.6f, block * 0.5f + 0.6f, 0.0f, M_CONCRETE, -1);
            if (i + 1 < nx && sx_edge < S - 2.0f) {
                add_tree_raw(s, sx_edge, by + block * 0.28f, rr(r, 0.88f, 1.22f));
                add_streetlight_raw(s, sx_edge, by + block * 0.65f, 6.4f, 1.0f, 0.0f);
                if (rnd(r) < 0.72f) add_human_raw(s, sx_edge + 0.85f, by + block * 0.48f);
                /* 城市干道行驶车辆 (沿 Y 轴方向) */
                if (rnd(r) < 0.55f) {
                    float car_x = bx + block + street * 0.58f;
                    int cmat = (rnd(r) < 0.5f) ? M_METAL : M_HUMAN;
                    add_car_raw(s, car_x, by + block * rr(r, 0.20f, 0.82f), 1.5707963f, cmat);
                }
            }
            if (j + 1 < ny && sy_edge < S - 2.0f) {
                add_tree_raw(s, bx + block * 0.72f, sy_edge, rr(r, 0.88f, 1.18f));
                if (rnd(r) < 0.65f) add_human_raw(s, bx + block * 0.35f, sy_edge + 0.85f);
                if (rnd(r) < 0.45f) {
                    float car_y = by + block + street * 0.56f;
                    add_car_raw(s, bx + block * rr(r, 0.20f, 0.80f), car_y, 0.0f, M_METAL);
                }
            }
        }
    }
    if (s->nbld == 0) fallback_box(s);
}

/* ---------- 场景 2: 随机散布 (拒绝采样保证不重叠) ---------- */
static void gen_random(Scene *s, Rng *r, float den) {
    float S = s->size;
    float area = S * S;
    int target = (int)(den * 70.0f * (area / 40000.0f)) + 6;
    if (target < 4) target = 4;
    if (target > 600) target = 600;      /* 超大世界时封顶, 拒绝采样不至于空转 */
    int tries = target * 60;
    float margin = clampf(0.02f * S, 2.0f, 8.0f);
    float pad = clampf(0.025f * S, 3.0f, 8.0f);
    for (int t = 0; t < tries && s->nbld < target; t++) {
        float bw = rr(r, 0.04f, 0.15f) * S;
        float bh = rr(r, 0.04f, 0.15f) * S;
        if (bw < 6.0f) bw = 6.0f;
        if (bh < 6.0f) bh = 6.0f;
        if (bw > S - 2.0f * margin || bh > S - 2.0f * margin) continue;
        float x = rr(r, margin, S - bw - margin);
        float y = rr(r, margin, S - bh - margin);
        int ok = 1;
        for (int i = 0; i < s->nbld; i++) {
            const Bld3 *b = &s->bld[i];
            if (x < b->x1 + pad && x + bw > b->x0 - pad &&
                y < b->y1 + pad && y + bh > b->y0 - pad) { ok = 0; break; }
        }
        if (!ok) continue;
        float h = rr(r, 6.0f, 45.0f);
        add_box(s, x, y, x + bw, y + bh, 0.0f, h, pick_mat(r), 0);
    }
    if (s->nbld == 0) fallback_box(s);
}

/* ---------- 场景 4: 园区 (大体量建筑 + 草地 + 规则道路) ---------- */
static void gen_campus(Scene *s, Rng *r, float den) {
    float S = s->size;
    float rw = clampf(0.045f * S, 2.0f, 12.0f);
    float ring = clampf(0.10f * S, 3.0f, 26.0f);
    if (ring + rw > S * 0.30f) {                 /* 小世界: 等比压缩路网 */
        float k = S * 0.30f / (ring + rw);
        ring *= k; rw *= k;
    }
    float z = 0.06f;                       /* 略高于地面, 避免共面闪烁 */
    /* 环形路 */
    add_slab(s, ring, ring, S - ring, ring + rw, z, M_ASPHALT);
    add_slab(s, ring, S - ring - rw, S - ring, S - ring, z, M_ASPHALT);
    add_slab(s, ring, ring, ring + rw, S - ring, z, M_ASPHALT);
    add_slab(s, S - ring - rw, ring, S - ring, S - ring, z, M_ASPHALT);
    /* 十字路 */
    add_slab(s, ring, S * 0.5f - rw * 0.5f, S - ring, S * 0.5f + rw * 0.5f, z, M_ASPHALT);
    add_slab(s, S * 0.5f - rw * 0.5f, ring, S * 0.5f + rw * 0.5f, S - ring, z, M_ASPHALT);

    int grid = den > 0.66f ? 3 : (den > 0.33f ? 2 : 1);
    float inner = S - 2.0f * (ring + rw);
    float cell = inner / (float)grid;
    for (int j = 0; j < grid; j++) {
        for (int i = 0; i < grid; i++) {
            if (rnd(r) > 0.30f + 0.60f * den) continue;       /* 稀疏: 留出开阔草地 */
            float cx = ring + rw + ((float)i + 0.5f) * cell;
            float cy = ring + rw + ((float)j + 0.5f) * cell;
            float bw = cell * rr(r, 0.42f, 0.68f);
            float bh = cell * rr(r, 0.42f, 0.68f);
            float x0 = clampf(cx - bw * 0.5f + rr(r, -0.10f, 0.10f) * cell, ring + rw + 2.0f, S - ring - rw - 2.0f);
            float y0 = clampf(cy - bh * 0.5f + rr(r, -0.10f, 0.10f) * cell, ring + rw + 2.0f, S - ring - rw - 2.0f);
            float x1 = x0 + bw, y1 = y0 + bh;
            if (x1 > S - ring - rw - 2.0f) x1 = S - ring - rw - 2.0f;
            if (y1 > S - ring - rw - 2.0f) y1 = S - ring - rw - 2.0f;
            if (x1 - x0 < 8.0f || y1 - y0 < 8.0f) continue;
            float h = rr(r, 10.0f, 34.0f);
            int mat = (rnd(r) < 0.45f) ? M_CONCRETE : ((rnd(r) < 0.5f) ? M_BRICK : M_GLASS);
            add_box(s, x0, y0, x1, y1, 0.0f, h, mat, 0);
            if (rnd(r) < 0.40f) {
                float sw = (x1 - x0) * rr(r, 0.15f, 0.25f);
                float sd = (y1 - y0) * rr(r, 0.15f, 0.25f);
                float h2 = h + rr(r, 4.0f, 10.0f);
                if (x1 - x0 - 2.0f * sw > 6.0f && y1 - y0 - 2.0f * sd > 6.0f)
                    add_box(s, x0 + sw, y0 + sd, x1 - sw, y1 - sd, h, h2, mat, 0);
            }
        }
    }
    if (s->nbld == 0) fallback_box(s);
}

/* ---------- 场景 3: 室内户型 ----------
   墙是薄板: 用有厚度的盒体表示, 内外两个面各自朝外,
   射线从任一侧命中都能拿到指向该侧的正确法线。 */
static void wall_seg(Scene *s, float ax, float ay, float bx, float by,
                     float th, float h, int mat) {
    float dx = bx - ax, dy = by - ay;
    float L = sqrtf(dx * dx + dy * dy);
    if (L < 0.30f) return;
    float t = th * 0.5f;
    float x0, y0, x1, y1;
    if (fabsf(dx) >= fabsf(dy)) {
        x0 = ax; x1 = bx; y0 = ay - t; y1 = ay + t;
    } else {
        x0 = ax - t; x1 = ax + t; y0 = ay; y1 = by;
    }
    add_box(s, x0, y0, x1, y1, 0.0f, h, mat, 1);
}

/* 带门洞的墙: 中间留 1.6~3 m 缺口 */
static void wall_door(Scene *s, Rng *r, float ax, float ay, float bx, float by,
                      float th, float h, int mat) {
    float dx = bx - ax, dy = by - ay;
    float L = sqrtf(dx * dx + dy * dy);
    float dw = rr(r, 1.6f, 3.0f);
    if (L < dw + 2.0f) { wall_seg(s, ax, ay, bx, by, th, h, mat); return; }
    float c = rr(r, 0.25f, 0.75f) * L;
    float ux = dx / L, uy = dy / L;
    wall_seg(s, ax, ay, ax + ux * (c - dw * 0.5f), ay + uy * (c - dw * 0.5f), th, h, mat);
    wall_seg(s, ax + ux * (c + dw * 0.5f), ay + uy * (c + dw * 0.5f), bx, by, th, h, mat);
}

static void bsp3(Scene *s, Rng *r, float x0, float y0, float x1, float y1, int depth, float th) {
    float w = x1 - x0, h = y1 - y0;
    if (depth <= 0 || (w < 16.0f && h < 16.0f)) return;
    int vert = (w > h) ? 1 : ((h > w) ? 0 : (rnd(r) < 0.5f));
    if (vert && w < 12.0f) vert = 0;
    if (!vert && h < 12.0f) vert = 1;
    float f = rr(r, 0.38f, 0.62f);
    int mat = (rnd(r) < 0.60f) ? M_DRYWALL : M_BRICK;
    float wh = 3.2f;
    if (vert) {
        float sx = x0 + w * f;
        wall_door(s, r, sx, y0, sx, y1, th, wh, mat);
        bsp3(s, r, x0, y0, sx, y1, depth - 1, th);
        bsp3(s, r, sx, y0, x1, y1, depth - 1, th);
    } else {
        float sy = y0 + h * f;
        wall_door(s, r, x0, sy, x1, sy, th, wh, mat);
        bsp3(s, r, x0, y0, x1, sy, depth - 1, th);
        bsp3(s, r, x0, sy, x1, y1, depth - 1, th);
    }
}

static void gen_indoor(Scene *s, Rng *r, float den) {
    float S = s->size;
    float fw = clampf(0.62f * S, 12.0f, 150.0f);
    if (fw > S - 4.0f) fw = S - 4.0f;        /* 户型必须留在世界内 */
    if (fw < 8.0f) fw = 8.0f;
    float fh = fw * rr(r, 0.72f, 1.0f);
    float x0 = (S - fw) * 0.5f, y0 = (S - fh) * 0.5f;
    float x1 = x0 + fw, y1 = y0 + fh;
    float th = 0.24f, ith = 0.12f, wh = 3.2f;
    /* 外墙 (南墙留入口) */
    wall_door(s, r, x0, y0, x1, y0, th, wh, M_CONCRETE);
    wall_seg(s, x1, y0, x1, y1, th, wh, M_CONCRETE);
    wall_seg(s, x1, y1, x0, y1, th, wh, M_CONCRETE);
    wall_seg(s, x0, y1, x0, y0, th, wh, M_CONCRETE);
    int depth = 3 + (int)(den * 2.99f);          /* 3..5 层递归 */
    if (depth > 5) depth = 5;
    bsp3(s, r, x0, y0, x1, y1, depth, ith);
}

/* ---------- 场景 5: 曲面园区 ----------
   只生成盒体上下文并输出曲面规格; 曲面必须在 build_mesh 之后追加,
   因为 build_mesh 按「每三角形 3 顶点」顺序写索引, 先追加会错位。 */
static int gen_curved(Scene *s, Rng *r, float den, Curved *cv, int cap) {
    float S = s->size;
    int n = 0;
    #define PUSH_CV() do { if (n < cap) cv[n++] = c; } while (0)
    Curved c;

    /* 中央玻璃穹顶: 椭球下半埋入地面 */
    c = (Curved){0};
    c.kind = CURV_ELLIPSOID;
    c.c = v3(S * 0.5f, S * 0.5f, 0.0f);
    c.rx = S * 0.14f; c.ry = S * 0.14f; c.rz = S * 0.11f;
    c.mat = M_GLASS;
    PUSH_CV();

    /* 四座圆柱塔 + 圆锥顶 */
    int nt = 3 + (int)(den * 2.99f);
    if (nt > 5) nt = 5;
    for (int i = 0; i < nt; i++) {
        float a = 2.0f * PI3 * (float)i / (float)nt + 0.4f;
        float rad = S * 0.30f;
        float x = S * 0.5f + cosf(a) * rad, y = S * 0.5f + sinf(a) * rad;
        float rr = S * (0.035f + 0.015f * rnd(r));
        float hh = S * (0.16f + 0.14f * rnd(r));
        c = (Curved){0};
        c.kind = CURV_CYLINDER; c.c = v3(x, y, 0); c.axis = v3(0, 0, 1);
        c.r = rr; c.h = hh; c.mat = (i & 1) ? M_CONCRETE : M_GLASS; c.capped = 1;
        PUSH_CV();
        c = (Curved){0};
        c.kind = CURV_CONE; c.c = v3(x, y, hh); c.axis = v3(0, 0, 1);
        c.r = rr * 1.08f; c.r2 = 0.0f; c.h = S * 0.05f; c.mat = M_METAL; c.capped = 1;
        PUSH_CV();
        if (hh + S * 0.05f > s->max_h) s->max_h = hh + S * 0.05f;
    }

    /* 金属球地标 */
    for (int i = 0; i < 2; i++) {
        float rr = S * (0.035f + 0.02f * rnd(r));
        float x = S * (0.18f + 0.64f * rnd(r)), y = S * (0.18f + 0.64f * rnd(r));
        c = (Curved){0};
        c.kind = CURV_SPHERE; c.c = v3(x, y, rr); c.r = rr; c.mat = M_METAL;
        PUSH_CV();
    }

    /* 少量盒体做上下文 */
    int nb = 2 + (int)(den * 3.99f);
    for (int i = 0; i < nb; i++) {
        float w = S * (0.06f + 0.05f * rnd(r));
        float x = S * (0.08f + 0.80f * rnd(r)), y = S * (0.08f + 0.80f * rnd(r));
        float hh = S * (0.05f + 0.10f * rnd(r));
        add_box(s, x, y, x + w, y + w, 0.0f, hh, pick_mat(r), 0);
        if (hh > s->max_h) s->max_h = hh;
    }
    if (s->max_h < S * 0.11f) s->max_h = S * 0.11f;
    #undef PUSH_CV
    return n;
}

/* ---------- 渲染网格 ---------- */
static void build_mesh(Scene *s) {
    RESERVE(s->vtx, s->nvtx, s->vcap, s->ntri * 3, Vert3);
    RESERVE(s->idx, s->nidx, s->icap, s->ntri * 3, unsigned);
    for (int i = 0; i < s->ntri; i++) {
        const Tri *t = &s->tri[i];
        const Mat3 *m = &MAT3[t->mat];
        float cx = (t->p[0] + t->p[3] + t->p[6]) / 3.0f;
        float cy = (t->p[1] + t->p[4] + t->p[7]) / 3.0f;
        float cz = (t->p[2] + t->p[5] + t->p[8]) / 3.0f;
        float shade = 1.0f;
        if (t->bld >= 0) {
            if (t->n[2] > 0.5f) shade = 1.16f;                 /* 顶面略亮 */
            else {
                shade = 0.86f + 0.16f * t->n[0] + 0.10f * t->n[1];  /* 侧面按朝向明暗 */
                shade *= 0.96f + 0.08f * clampf(cz / (s->max_h > 1.0f ? s->max_h : 1.0f), 0.0f, 1.0f);
            }
            /* 每栋楼轻微色差, 避免整片同色 */
            unsigned hsh = (unsigned)(t->bld * 2654435761u);
            hsh ^= hsh >> 13; hsh *= 1274126177u; hsh ^= hsh >> 16;
            shade *= 0.95f + 0.10f * (float)(hsh & 1023u) / 1023.0f;
        } else if (t->n[2] > 0.5f && t->mat == M_ASPHALT) {
            /* 地面棋盘微变化, 增加尺度感 */
            int gx = (int)floorf(cx * 0.25f), gy = (int)floorf(cy * 0.25f);
            shade = ((gx + gy) & 1) ? 1.06f : 0.94f;
        }
        for (int j = 0; j < 3; j++) {
            Vert3 *v = &s->vtx[s->nvtx++];
            v->px = t->p[j * 3 + 0]; v->py = t->p[j * 3 + 1]; v->pz = t->p[j * 3 + 2];
            v->nx = t->n[0]; v->ny = t->n[1]; v->nz = t->n[2];
            v->r = clampf(m->r * shade, 0.0f, 1.0f);
            v->g = clampf(m->g * shade, 0.0f, 1.0f);
            v->b = clampf(m->b * shade, 0.0f, 1.0f);
            v->rough = m->rough; v->metal = m->metal;
        }
        for (int j = 0; j < 3; j++) s->idx[s->nidx++] = (unsigned)(i * 3 + j);
    }
}

/* ---------- BVH (binned SAH, 叶节点存 order[] 区间) ---------- */
#define BVH_LEAF 4
#define BVH_BINS 12
#define BVH_DEPTH SCENE_BVH_MAX_DEPTH
#define BVH_STACK 64   /* 遍历栈: 每层最多留 1 个兄弟节点, 需要 >= 深度上限 + 1 */
_Static_assert(BVH_STACK >= SCENE_BVH_MAX_DEPTH + 1, "BVH traversal stack must cover max BVH depth");

typedef struct { float bmin[3], bmax[3]; } Bounds;

static Bounds bounds_empty(void) {
    Bounds b;
    for (int k = 0; k < 3; k++) { b.bmin[k] = 1e30f; b.bmax[k] = -1e30f; }
    return b;
}
static void bounds_grow(Bounds *b, float x, float y, float z) {
    if (x < b->bmin[0]) b->bmin[0] = x;
    if (y < b->bmin[1]) b->bmin[1] = y;
    if (z < b->bmin[2]) b->bmin[2] = z;
    if (x > b->bmax[0]) b->bmax[0] = x;
    if (y > b->bmax[1]) b->bmax[1] = y;
    if (z > b->bmax[2]) b->bmax[2] = z;
}
static void bounds_union(Bounds *a, const Bounds *b) {
    for (int k = 0; k < 3; k++) {
        if (b->bmin[k] < a->bmin[k]) a->bmin[k] = b->bmin[k];
        if (b->bmax[k] > a->bmax[k]) a->bmax[k] = b->bmax[k];
    }
}
static float bounds_area(const Bounds *b) {
    float dx = b->bmax[0] - b->bmin[0];
    float dy = b->bmax[1] - b->bmin[1];
    float dz = b->bmax[2] - b->bmin[2];
    if (dx < 0.0f || dy < 0.0f || dz < 0.0f) return 0.0f;
    return 2.0f * (dx * dy + dy * dz + dz * dx);
}
static void tri_bounds(const Tri *t, Bounds *out) {
    Bounds b = bounds_empty();
    for (int j = 0; j < 3; j++) bounds_grow(&b, t->p[j * 3], t->p[j * 3 + 1], t->p[j * 3 + 2]);
    /* 微膨胀: 退化(平面)包围盒在 slab 测试里更稳健 */
    for (int k = 0; k < 3; k++) { b.bmin[k] -= 1e-4f; b.bmax[k] += 1e-4f; }
    *out = b;
}

static int bvh_push(Scene *s, Bounds b, int left, int right, int start, int count) {
    RESERVE(s->bvh, s->nbvh, s->bvhcap, s->nbvh + 1, BVHNode);
    BVHNode *n = &s->bvh[s->nbvh];
    for (int k = 0; k < 3; k++) { n->bmin[k] = b.bmin[k]; n->bmax[k] = b.bmax[k]; }
    n->left = left; n->right = right; n->start = start; n->count = count;
    return s->nbvh++;
}

static float tri_centroid(const Tri *t, int axis) {
    return (t->p[axis] + t->p[3 + axis] + t->p[6 + axis]) / 3.0f;
}

static int bvh_build(Scene *s, int start, int count, int depth) {
    Bounds b = bounds_empty();
    Bounds cb = bounds_empty();
    for (int i = start; i < start + count; i++) {
        const Tri *t = &s->tri[s->order[i]];
        Bounds tb; tri_bounds(t, &tb);
        bounds_union(&b, &tb);
        bounds_grow(&cb, tri_centroid(t, 0), tri_centroid(t, 1), tri_centroid(t, 2));
    }
    int node = bvh_push(s, b, -1, -1, start, count);
    if (depth == 0) EM3D_WATCH("order", s->order, EM3D_TV_I32, s->ntri);
    EM3D_SCALAR("start", start); EM3D_SCALAR("count", count);
    EM3D_STEP("bvh.bounds", depth, node); /* @step bvh.bounds */
    if (count <= BVH_LEAF || depth >= BVH_DEPTH) { if (depth == 0) EM3D_WATCH("order", NULL, EM3D_TV_I32, s->ntri); return node; }

    float ext[3] = { cb.bmax[0] - cb.bmin[0], cb.bmax[1] - cb.bmin[1], cb.bmax[2] - cb.bmin[2] };
    float p_area = fmaxf(bounds_area(&b), 1e-9f);
    int axis = 0, best = -1;
    float bestcost = (float)count; /* 归一化叶节点代价 (C_trav=0.5, C_isect=1.0) */
    for (int ax = 0; ax < 3; ax++) {
        if (ext[ax] <= 1e-6f) continue;
        Bounds lb[BVH_BINS], rb[BVH_BINS];
        int lc[BVH_BINS], rc[BVH_BINS];
        for (int i = 0; i < BVH_BINS; i++) { lb[i] = rb[i] = bounds_empty(); lc[i] = rc[i] = 0; }
        float scale = (float)BVH_BINS / ext[ax];
        for (int i = start; i < start + count; i++) {
            const Tri *t = &s->tri[s->order[i]];
            int bi = (int)((tri_centroid(t, ax) - cb.bmin[ax]) * scale);
            if (bi < 0) bi = 0;
            if (bi >= BVH_BINS) bi = BVH_BINS - 1;
            lc[bi]++;
            Bounds tb; tri_bounds(t, &tb);
            bounds_union(&lb[bi], &tb);
        }
        Bounds r_acc = bounds_empty();
        int r_n = 0;
        for (int i = BVH_BINS - 1; i >= 0; i--) {
            r_n += lc[i];
            bounds_union(&r_acc, &lb[i]);
            rc[i] = r_n; rb[i] = r_acc;
        }
        Bounds acc = bounds_empty();
        int accn = 0;
        for (int i = 0; i < BVH_BINS - 1; i++) {
            accn += lc[i];
            bounds_union(&acc, &lb[i]);
            if (accn == 0 || rc[i + 1] == 0) continue;
            float cost = 0.5f + (bounds_area(&acc) * (float)accn + bounds_area(&rb[i + 1]) * (float)rc[i + 1]) / p_area;
            if (cost < bestcost) { bestcost = cost; best = i; axis = ax; }
        }
    }

    EM3D_SCALAR("axis", axis); EM3D_SCALAR("bin", best); EM3D_SCALAR("cost", bestcost);
    EM3D_STEP("bvh.sah", depth, node); /* @step bvh.sah */
    int mid;
    if (best >= 0) {
        float scale = (float)BVH_BINS / ext[axis];
        float split = cb.bmin[axis] + ((float)best + 1.0f) / scale;
        mid = start;
        for (int i = start; i < start + count; i++) {
            if (tri_centroid(&s->tri[s->order[i]], axis) < split) {
                int tmp = s->order[i]; s->order[i] = s->order[mid]; s->order[mid] = tmp;
                mid++;
            }
        }
    } else {
        mid = start + count / 2;      /* 质心退化时按中点强行二分, 保证递归收敛 */
    }
    if (mid <= start || mid >= start + count) mid = start + count / 2;
    if (mid <= start || mid >= start + count) { if (depth == 0) EM3D_WATCH("order", NULL, EM3D_TV_I32, s->ntri); return node; }   /* count==1 兜底 */
    EM3D_SCALAR("mid", mid);
    EM3D_STEP("bvh.partition", depth, node); /* @step bvh.partition */

    int l = bvh_build(s, start, mid - start, depth + 1);
    int r = bvh_build(s, mid, start + count - mid, depth + 1);
    s->bvh[node].left = l;
    s->bvh[node].right = r;
    s->bvh[node].start = -1;
    s->bvh[node].count = 0;
    if (depth == 0) EM3D_WATCH("order", NULL, EM3D_TV_I32, s->ntri);
    return node;
}

/* ---------- 求交 ---------- */
static int slab_hit(const BVHNode *n, V3 o, V3 invd, float tmax, float *tenter) {
    float t0 = 0.0f, t1 = tmax;
    for (int k = 0; k < 3; k++) {
        float ov = (k == 0) ? o.x : ((k == 1) ? o.y : o.z);
        float iv = (k == 0) ? invd.x : ((k == 1) ? invd.y : invd.z);
        float a = (n->bmin[k] - ov) * iv;
        float bb = (n->bmax[k] - ov) * iv;
        if (a > bb) { float tmp = a; a = bb; bb = tmp; }
        if (a > t0) t0 = a;
        if (bb < t1) t1 = bb;
        if (t0 > t1) return 0;
    }
    *tenter = t0;
    return 1;
}

/* Möller–Trumbore, 双面命中 (薄墙两侧都要能反射) */
static int tri_hit(const Tri *t, V3 o, V3 d, float tmax, float *tout) {
    V3 p0 = v3(t->p[0], t->p[1], t->p[2]);
    V3 p1 = v3(t->p[3], t->p[4], t->p[5]);
    V3 p2 = v3(t->p[6], t->p[7], t->p[8]);
    V3 e1 = sb(p1, p0), e2 = sb(p2, p0);
    V3 pv = cr(d, e2);
    float det = dt(e1, pv);
    EM3D_SCALAR("det", det);
    EM3D_STEP("tri.det", 0, 0); /* @step tri.det */
    if (det > -1e-12f && det < 1e-12f) return 0;
    float inv = 1.0f / det;
    V3 tv = sb(o, p0);
    float u = dt(tv, pv) * inv;
    EM3D_SCALAR("u", u);
    EM3D_STEP("tri.u", 1, 0); /* @step tri.u */
    if (u < 0.0f || u > 1.0f) return 0;
    V3 qv = cr(tv, e1);
    float v = dt(d, qv) * inv;
    EM3D_SCALAR("v", v);
    EM3D_STEP("tri.v", 2, 0); /* @step tri.v */
    if (v < 0.0f || u + v > 1.0f) return 0;
    float tt = dt(e2, qv) * inv;
    EM3D_SCALAR("t", tt);
    EM3D_STEP("tri.t", 3, 0); /* @step tri.t */
    if (tt <= 1e-4f || tt >= tmax) return 0;
    *tout = tt;
    return 1;
}

/* 共面相邻三角形在共享边上的 t 会有浮点抖动;
   容差内视为并列, 取原始索引更小者 —— 使结果与遍历顺序无关, BVH 与暴力一致。 */
#define HIT_TOL(bt) (1e-5f * (1.0f + (bt)))
static int better_hit(float t, int id, float bt, int bid) {
    if (bid < 0) return 1;
    if (t < bt - HIT_TOL(bt)) return 1;
    if (t <= bt + HIT_TOL(bt) && id < bid) return 1;
    return 0;
}

int scene_hit(const Scene *s, V3 o, V3 d, float tmax, int skip,
              float *t_out, int *tri_out, V3 *n_out) {
    float best = tmax;
    int bid = -1;
    float tn = 0.0f;
    int dummy_i = -1;
    V3 dummy_n = v3(0, 0, 1);
    if (!t_out) t_out = &tn;
    if (!tri_out) tri_out = &dummy_i;
    if (!n_out) n_out = &dummy_n;
    *t_out = tmax; *tri_out = -1; *n_out = v3(0, 0, 0);
    if (!s || s->ntri <= 0 || tmax <= 1e-4f) return 0;

    /* 外部手工填充 tri[] 而未建 BVH 时退化为暴力遍历, 结果与 BVH 路径一致 */
    if (s->bvh_root < 0 || !s->bvh || !s->order) {
        for (int id = 0; id < s->ntri; id++) {
            if (id == skip) continue;
            float t;
            if (tri_hit(&s->tri[id], o, d, tmax, &t) && better_hit(t, id, best, bid)) {
                best = t; bid = id;
            }
        }
        if (bid < 0) return 0;
        *t_out = best;
        *tri_out = bid;
        *n_out = v3(s->tri[bid].n[0], s->tri[bid].n[1], s->tri[bid].n[2]);
        return 1;
    }

    V3 invd = v3(fabsf(d.x) > 1e-20f ? 1.0f / d.x : 1e20f,
                 fabsf(d.y) > 1e-20f ? 1.0f / d.y : 1e20f,
                 fabsf(d.z) > 1e-20f ? 1.0f / d.z : 1e20f);
    float te = 0.0f;
    if (!slab_hit(&s->bvh[s->bvh_root], o, invd, tmax, &te)) return 0;

    int stack[BVH_STACK];
    float stack_t[BVH_STACK];
    int sp = 0;
    stack[sp] = s->bvh_root; stack_t[sp] = te; sp++;
    while (sp > 0) {
        sp--;
        int ni = stack[sp];
        float nt = stack_t[sp];
        /* 放宽到容差带: 并列命中可能落在 best 之外一点点 */
        float lim = best + HIT_TOL(best);
        if (lim > tmax) lim = tmax;
        if (nt > lim) continue;
        const BVHNode *n = &s->bvh[ni];
        EM3D_SCALAR("node", ni); EM3D_SCALAR("t_enter", nt); EM3D_SCALAR("sp", sp);
        EM3D_STEP("bvh.pop", 0, ni); /* @step bvh.pop */
        if (n->left < 0) {
            for (int i = n->start; i < n->start + n->count; i++) {
                int id = s->order[i];
                if (id == skip) continue;
                float t;
                if (tri_hit(&s->tri[id], o, d, lim, &t) && better_hit(t, id, best, bid)) {
                    best = t; bid = id;
                }
            }
            EM3D_SCALAR("best_t", best); EM3D_SCALAR("best_id", bid);
            EM3D_STEP("bvh.leaf", 1, ni); /* @step bvh.leaf */
        } else {
            float tl = 0.0f, tr = 0.0f;
            int hl = slab_hit(&s->bvh[n->left], o, invd, lim, &tl);
            int hr = slab_hit(&s->bvh[n->right], o, invd, lim, &tr);
            if (hl && hr) {
                if (tl <= tr) {
                    stack[sp] = n->right; stack_t[sp] = tr; sp++;
                    stack[sp] = n->left;  stack_t[sp] = tl; sp++;
                } else {
                    stack[sp] = n->left;  stack_t[sp] = tl; sp++;
                    stack[sp] = n->right; stack_t[sp] = tr; sp++;
                }
            } else if (hl) {
                stack[sp] = n->left; stack_t[sp] = tl; sp++;
            } else if (hr) {
                stack[sp] = n->right; stack_t[sp] = tr; sp++;
            }
            EM3D_SCALAR("hit_l", hl); EM3D_SCALAR("hit_r", hr); EM3D_SCALAR("sp", sp);
            EM3D_STEP("bvh.push", 2, ni); /* @step bvh.push */
        }
    }
    if (bid < 0) return 0;
    *t_out = best;
    *tri_out = bid;
    *n_out = v3(s->tri[bid].n[0], s->tri[bid].n[1], s->tri[bid].n[2]);
    return 1;
}

/* 极速任意命中遮挡查询 (Any-Hit Shadow Ray): 命中首个三角面即立刻返回 1，加速 LOS/绕射可见性判定 2~4× */
int scene_occluded(const Scene *s, V3 o, V3 d, float tmax, int skip) {
    if (!s || s->ntri <= 0 || tmax <= 1e-4f) return 0;
    if (s->bvh_root < 0 || !s->bvh || !s->order) {
        for (int id = 0; id < s->ntri; id++) {
            if (id == skip) continue;
            float t;
            if (tri_hit(&s->tri[id], o, d, tmax, &t)) return 1;
        }
        return 0;
    }
    V3 invd = v3(fabsf(d.x) > 1e-20f ? 1.0f / d.x : 1e20f,
                 fabsf(d.y) > 1e-20f ? 1.0f / d.y : 1e20f,
                 fabsf(d.z) > 1e-20f ? 1.0f / d.z : 1e20f);
    float te = 0.0f;
    if (!slab_hit(&s->bvh[s->bvh_root], o, invd, tmax, &te)) return 0;
    int stack[BVH_STACK], sp = 0;
    stack[sp++] = s->bvh_root;
    while (sp > 0) {
        const BVHNode *n = &s->bvh[stack[--sp]];
        if (n->left < 0) {
            for (int i = n->start; i < n->start + n->count; i++) {
                int id = s->order[i];
                if (id == skip) continue;
                float t;
                if (tri_hit(&s->tri[id], o, d, tmax, &t)) return 1;
            }
        } else {
            float tl = 0.0f, tr = 0.0f;
            int hl = slab_hit(&s->bvh[n->left],  o, invd, tmax, &tl);
            int hr = slab_hit(&s->bvh[n->right], o, invd, tmax, &tr);
            if (hl && hr) {
                if (tl <= tr) { stack[sp++] = n->right; stack[sp++] = n->left; }
                else          { stack[sp++] = n->left;  stack[sp++] = n->right; }
            } else if (hl) stack[sp++] = n->left;
            else if (hr)   stack[sp++] = n->right;
        }
    }
    return 0;
}

/* ---------- 生命周期 ---------- */
void scene_init(Scene *s, float size) {
    memset(s, 0, sizeof(*s));
    s->size = size > 1.0f ? size : 1.0f;
    s->bvh_root = -1;
}

void scene_free(Scene *s) {
    if (!s) return;
    free(s->bld); free(s->tri); free(s->order);
    free(s->vtx); free(s->idx); free(s->bvh);
    float size = s->size;
    memset(s, 0, sizeof(*s));
    s->size = size;
    s->bvh_root = -1;
}

void scene_generate(Scene *s, SceneMode mode, unsigned seed, float density) {
    float size = s->size;
    scene_free(s);
    s->size = size > 1.0f ? size : 1.0f;
    s->mode = mode;
    s->seed = seed;
    s->density = density;

    Rng r;
    r.s = (unsigned long long)seed * 6364136223846793005ULL + 1442695040888963407ULL;
    if (r.s == 0) r.s = 0x9E3779B97F4A7C15ULL;
    rng_next(&r); rng_next(&r);

    float den = clampf(density, 0.05f, 1.0f);
    s->density = den;

    /* 地面: 覆盖 0..size 的大四边形, 法线 +Z, bld = -1 */
    float S = s->size;
    int gmat = (mode == SC_CAMPUS || mode == SC_INDOOR) ? M_GRASS : M_ASPHALT;
    quad(s, v3(0, 0, 0), v3(S, 0, 0), v3(S, S, 0), v3(0, S, 0), v3(0, 0, 1), gmat, -1);

    Curved cv[32];
    int ncv = 0;
    switch (mode) {
        case SC_CITY:   gen_city(s, &r, den);   break;
        case SC_RANDOM: gen_random(s, &r, den); break;
        case SC_INDOOR: gen_indoor(s, &r, den); break;
        case SC_CAMPUS: gen_campus(s, &r, den); break;
        case SC_CURVED: ncv = gen_curved(s, &r, den, cv, 32); break;
    }

    build_mesh(s);

    /* 曲面在 build_mesh 之后追加: 顶点/索引带正确偏移, 法线为解析值 */
    for (int i = 0; i < ncv; i++) curved_append(s, &cv[i], 96);

    if (s->ntri > 0) {
        /* order 无独立 cap 字段, 按三角形数精确分配 */
        s->order = (int *)malloc((size_t)s->ntri * sizeof(int));
        if (!s->order) { fprintf(stderr, "scene: out of memory\n"); exit(1); }
        for (int i = 0; i < s->ntri; i++) s->order[i] = i;
        RESERVE(s->bvh, s->nbvh, s->bvhcap, 2 * s->ntri + 1, BVHNode);
        s->bvh_root = bvh_build(s, 0, s->ntri, 0);
    }
}

/* ==================== 任意三维几何体与通用 OBJ 网格导入 ==================== */
static void push_tri_mesh(Scene *s, V3 a, V3 b, V3 c, int mat, int bld) {
    if (mat < 0 || mat >= MAT3_COUNT) mat = M_CONCRETE;
    V3 e1 = sb(b, a), e2 = sb(c, a);
    V3 cr = v3(e1.y * e2.z - e1.z * e2.y,
               e1.z * e2.x - e1.x * e2.z,
               e1.x * e2.y - e1.y * e2.x);
    float len = ln(cr);
    if (len < 1e-7f) return;
    V3 n = ml(cr, 1.0f / len);

    RESERVE(s->tri, s->ntri, s->tcap, s->ntri + 1, Tri);
    Tri *t = &s->tri[s->ntri++];
    t->p[0] = a.x; t->p[1] = a.y; t->p[2] = a.z;
    t->p[3] = b.x; t->p[4] = b.y; t->p[5] = b.z;
    t->p[6] = c.x; t->p[7] = c.y; t->p[8] = c.z;
    t->n[0] = n.x; t->n[1] = n.y; t->n[2] = n.z;
    t->mat = mat;
    t->bld = bld;

    /* 同步追加 OpenGL 渲染顶点与索引 */
    const Mat3 *m = &MAT3[mat];
    int base = s->nvtx;
    RESERVE(s->vtx, s->nvtx, s->vcap, s->nvtx + 3, Vert3);
    RESERVE(s->idx, s->nidx, s->icap, s->nidx + 3, unsigned);
    V3 pts[3] = { a, b, c };
    for (int j = 0; j < 3; j++) {
        Vert3 *v = &s->vtx[s->nvtx++];
        v->px = pts[j].x; v->py = pts[j].y; v->pz = pts[j].z;
        v->nx = n.x;      v->ny = n.y;      v->nz = n.z;
        v->r = m->r; v->g = m->g; v->b = m->b;
        v->rough = m->rough; v->metal = m->metal;
        s->idx[s->nidx++] = (unsigned)(base + j);
        if (pts[j].z > s->max_h) s->max_h = pts[j].z;
    }
}

void scene_rebuild_bvh(Scene *s) {
    if (!s || s->ntri <= 0) return;
    free(s->order);
    s->order = (int *)malloc((size_t)s->ntri * sizeof(int));
    if (!s->order) return;
    for (int i = 0; i < s->ntri; i++) s->order[i] = i;
    s->nbvh = 0;
    RESERVE(s->bvh, s->nbvh, s->bvhcap, 2 * s->ntri + 1, BVHNode);
    s->bvh_root = bvh_build(s, 0, s->ntri, 0);
}

void scene_add_cylinder(Scene *s, float cx, float cy, float r, float h, int segs, int mat) {
    if (!s || r <= 0.05f || h <= 0.05f) return;
    if (segs < 8) segs = 8;
    if (segs > 64) segs = 64;
    int bid = s->nbld;
    push_bld(s, cx - r, cy - r, cx + r, cy + r, h, mat, 0);
    V3 top_c = v3(cx, cy, h);
    for (int i = 0; i < segs; i++) {
        float a0 = (float)i * 6.2831853f / (float)segs;
        float a1 = (float)(i + 1) * 6.2831853f / (float)segs;
        V3 b0 = v3(cx + r * cosf(a0), cy + r * sinf(a0), 0.0f);
        V3 b1 = v3(cx + r * cosf(a1), cy + r * sinf(a1), 0.0f);
        V3 t0 = v3(b0.x, b0.y, h);
        V3 t1 = v3(b1.x, b1.y, h);
        push_tri_mesh(s, b0, b1, t1, mat, bid);
        push_tri_mesh(s, b0, t1, t0, mat, bid);
        push_tri_mesh(s, top_c, t0, t1, mat, bid);
    }
    scene_rebuild_bvh(s);
}

void scene_add_sphere(Scene *s, float cx, float cy, float cz, float r, int stacks, int slices, int mat) {
    if (!s || r <= 0.05f) return;
    if (stacks < 6) stacks = 6;
    if (slices < 8) slices = 8;
    int bid = s->nbld;
    push_bld(s, cx - r, cy - r, cx + r, cy + r, cz + r, mat, 0);
    for (int i = 0; i < stacks; i++) {
        float p0 = -1.5707963f + 3.1415926f * (float)i / (float)stacks;
        float p1 = -1.5707963f + 3.1415926f * (float)(i + 1) / (float)stacks;
        for (int j = 0; j < slices; j++) {
            float t0 = 6.2831853f * (float)j / (float)slices;
            float t1 = 6.2831853f * (float)(j + 1) / (float)slices;
            V3 v00 = v3(cx + r * cosf(p0) * cosf(t0), cy + r * cosf(p0) * sinf(t0), cz + r * sinf(p0));
            V3 v10 = v3(cx + r * cosf(p0) * cosf(t1), cy + r * cosf(p0) * sinf(t1), cz + r * sinf(p0));
            V3 v11 = v3(cx + r * cosf(p1) * cosf(t1), cy + r * cosf(p1) * sinf(t1), cz + r * sinf(p1));
            V3 v01 = v3(cx + r * cosf(p1) * cosf(t0), cy + r * cosf(p1) * sinf(t0), cz + r * sinf(p1));
            if (i > 0) push_tri_mesh(s, v00, v10, v11, mat, bid);
            if (i < stacks - 1) push_tri_mesh(s, v00, v11, v01, mat, bid);
        }
    }
    scene_rebuild_bvh(s);
}

void scene_add_cone(Scene *s, float cx, float cy, float r, float h, int segs, int mat) {
    if (!s || r <= 0.05f || h <= 0.05f) return;
    if (segs < 6) segs = 6;
    int bid = s->nbld;
    push_bld(s, cx - r, cy - r, cx + r, cy + r, h, mat, 0);
    V3 apex = v3(cx, cy, h);
    for (int i = 0; i < segs; i++) {
        float a0 = (float)i * 6.2831853f / (float)segs;
        float a1 = (float)(i + 1) * 6.2831853f / (float)segs;
        V3 b0 = v3(cx + r * cosf(a0), cy + r * sinf(a0), 0.0f);
        V3 b1 = v3(cx + r * cosf(a1), cy + r * sinf(a1), 0.0f);
        push_tri_mesh(s, b0, b1, apex, mat, bid);
    }
    scene_rebuild_bvh(s);
}

int scene_load_obj(Scene *s, const char *path, int mat, float scale, V3 offset) {
    if (!s || !path) return -1;
    FILE *fp = fopen(path, "r");
    if (!fp) return -1;
    if (scale <= 0.0f) scale = 1.0f;
    V3 *verts = NULL;
    int nv = 0, vcap = 0;
    int added = 0;
    int bid = s->nbld;
    float minx = 1e9f, miny = 1e9f, maxx = -1e9f, maxy = -1e9f, maxz = 0.0f;
    char line[512];
    while (fgets(line, sizeof(line), fp)) {
        if (line[0] == 'v' && (line[1] == ' ' || line[1] == '\t')) {
            float x, y, z;
            if (sscanf(line + 2, "%f %f %f", &x, &y, &z) == 3) {
                if (nv >= vcap) {
                    vcap = vcap ? vcap * 2 : 256;
                    verts = (V3 *)realloc(verts, (size_t)vcap * sizeof(V3));
                }
                V3 p = v3(x * scale + offset.x, y * scale + offset.y, z * scale + offset.z);
                verts[nv++] = p;
                if (p.x < minx) minx = p.x;
                if (p.x > maxx) maxx = p.x;
                if (p.y < miny) miny = p.y;
                if (p.y > maxy) maxy = p.y;
                if (p.z > maxz) maxz = p.z;
            }
        } else if (line[0] == 'f' && (line[1] == ' ' || line[1] == '\t')) {
            int idx[16], cnt = 0;
            char *tok = strtok(line + 2, " \t\r\n");
            while (tok && cnt < 16) {
                int vi = atoi(tok);
                if (vi < 0) vi = nv + vi + 1;
                if (vi >= 1 && vi <= nv) idx[cnt++] = vi - 1;
                tok = strtok(NULL, " \t\r\n");
            }
            for (int k = 1; k + 1 < cnt; k++) {
                push_tri_mesh(s, verts[idx[0]], verts[idx[k]], verts[idx[k + 1]], mat, bid);
                added++;
            }
        }
    }
    fclose(fp);
    free(verts);
    if (added > 0) {
        push_bld(s, minx, miny, maxx, maxy, maxz > 1.0f ? maxz : 5.0f, mat, 0);
        scene_rebuild_bvh(s);
    }
    return added;
}

static void sync_new_tris_to_mesh(Scene *s, int old_ntri) {
    for (int i = old_ntri; i < s->ntri; i++) {
        const Tri *t = &s->tri[i];
        int mat = t->mat;
        const Mat3 *m = &MAT3[(mat >= 0 && mat < MAT3_COUNT) ? mat : 0];
        RESERVE(s->vtx, s->nvtx, s->vcap, s->nvtx + 3, Vert3);
        RESERVE(s->idx, s->nidx, s->icap, s->nidx + 3, unsigned);
        int base = s->nvtx;
        for (int j = 0; j < 3; j++) {
            Vert3 *v = &s->vtx[s->nvtx++];
            v->px = t->p[j*3+0]; v->py = t->p[j*3+1]; v->pz = t->p[j*3+2];
            v->nx = t->n[0];     v->ny = t->n[1];     v->nz = t->n[2];
            v->r = m->r; v->g = m->g; v->b = m->b;
            v->rough = m->rough; v->metal = m->metal;
            s->idx[s->nidx++] = (unsigned)(base + j);
            if (v->pz > s->max_h) s->max_h = v->pz;
        }
    }
    scene_rebuild_bvh(s);
}

void scene_add_poly_building(Scene *s, float cx, float cy, float r, float h, int sides, int mat) {
    if (!s || r <= 0.1f || h <= 0.1f) return;
    int old_n = s->ntri;
    add_poly_prism_raw(s, cx, cy, r, 0.0f, h, sides, mat);
    sync_new_tris_to_mesh(s, old_n);
}

void scene_add_tree(Scene *s, float cx, float cy, float scale) {
    if (!s) return;
    int old_n = s->ntri;
    add_tree_raw(s, cx, cy, scale > 0.2f ? scale : 1.0f);
    sync_new_tris_to_mesh(s, old_n);
}

void scene_add_streetlight(Scene *s, float cx, float cy, float h, float dir_x, float dir_y) {
    if (!s) return;
    int old_n = s->ntri;
    add_streetlight_raw(s, cx, cy, h > 1.0f ? h : 6.2f, dir_x, dir_y);
    sync_new_tris_to_mesh(s, old_n);
}

void scene_add_human(Scene *s, float cx, float cy, float yaw) {
    (void)yaw;
    if (!s) return;
    int old_n = s->ntri;
    add_human_raw(s, cx, cy);
    sync_new_tris_to_mesh(s, old_n);
}

static void push_box_mesh(Scene *s, float x0, float y0, float z0,
                          float x1, float y1, float z1, int mat, int bid) {
    V3 p000 = v3(x0, y0, z0), p100 = v3(x1, y0, z0), p110 = v3(x1, y1, z0), p010 = v3(x0, y1, z0);
    V3 p001 = v3(x0, y0, z1), p101 = v3(x1, y0, z1), p111 = v3(x1, y1, z1), p011 = v3(x0, y1, z1);
    /* 4 sides + roof (outward CCW normals) */
    push_tri_mesh(s, p000, p100, p101, mat, bid); push_tri_mesh(s, p000, p101, p001, mat, bid); /* -Y */
    push_tri_mesh(s, p100, p110, p111, mat, bid); push_tri_mesh(s, p100, p111, p101, mat, bid); /* +X */
    push_tri_mesh(s, p110, p010, p011, mat, bid); push_tri_mesh(s, p110, p011, p111, mat, bid); /* +Y */
    push_tri_mesh(s, p010, p000, p001, mat, bid); push_tri_mesh(s, p010, p001, p011, mat, bid); /* -X */
    push_tri_mesh(s, p001, p101, p111, mat, bid); push_tri_mesh(s, p001, p111, p011, mat, bid); /* +Z */
}

void scene_reset_empty(Scene *s, float size, int ground_mat) {
    if (!s) return;
    if (size < 20.0f) size = 100.0f;
    s->size = size;
    s->nbld = 0; s->ntri = 0; s->nvtx = 0; s->nidx = 0;
    s->nbvh = 0; s->bvh_root = -1; s->max_h = 1.0f;
    if (ground_mat < 0 || ground_mat >= MAT3_COUNT) ground_mat = M_ASPHALT;
    float lo = -size * 0.6f, hi = size * 1.6f;
    V3 g0 = v3(lo, lo, 0.0f), g1 = v3(hi, lo, 0.0f), g2 = v3(hi, hi, 0.0f), g3 = v3(lo, hi, 0.0f);
    push_tri_mesh(s, g0, g1, g2, ground_mat, -1);
    push_tri_mesh(s, g0, g2, g3, ground_mat, -1);
    scene_rebuild_bvh(s);
}

void scene_add_box_building(Scene *s, float x0, float y0, float x1, float y1,
                            float h, int mat, int style) {
    if (!s || h < 0.2f) return;
    if (x0 > x1) { float t = x0; x0 = x1; x1 = t; }
    if (y0 > y1) { float t = y0; y0 = y1; y1 = t; }
    if (x1 - x0 < 0.2f || y1 - y0 < 0.2f) return;
    if (mat < 0 || mat >= MAT3_COUNT) mat = M_CONCRETE;
    int bid = s->nbld;
    push_bld(s, x0, y0, x1, y1, h, mat, 0);
    if (style == 1 && h >= 10.0f) {
        /* 现代阶梯退台塔楼 + 屋顶机房 */
        float h1 = h * 0.72f;
        push_box_mesh(s, x0, y0, 0.0f, x1, y1, h1, mat, bid);
        float dx = (x1 - x0) * 0.14f, dy = (y1 - y0) * 0.14f;
        push_box_mesh(s, x0 + dx, y0 + dy, h1, x1 - dx, y1 - dy, h, M_GLASS, bid);
        float px = (x1 - x0) * 0.30f, py = (y1 - y0) * 0.30f;
        push_box_mesh(s, x0 + px, y0 + py, h, x1 - px, y1 - py, h + 2.2f, M_METAL, bid);
    } else if (style == 2) {
        /* 坡屋顶住宅建筑 */
        float rh = fminf(4.5f, 0.35f * fminf(x1 - x0, y1 - y0));
        float h_wall = h > rh + 1.5f ? (h - rh) : h * 0.75f;
        push_box_mesh(s, x0, y0, 0.0f, x1, y1, h_wall, mat, bid);
        float my = 0.5f * (y0 + y1);
        V3 a0 = v3(x0, y0, h_wall), a1 = v3(x1, y0, h_wall);
        V3 b0 = v3(x0, y1, h_wall), b1 = v3(x1, y1, h_wall);
        V3 r0 = v3(x0, my, h),      r1 = v3(x1, my, h);
        push_tri_mesh(s, a0, a1, r1, M_BRICK, bid); push_tri_mesh(s, a0, r1, r0, M_BRICK, bid);
        push_tri_mesh(s, b1, b0, r0, M_BRICK, bid); push_tri_mesh(s, b1, r0, r1, M_BRICK, bid);
        push_tri_mesh(s, b0, a0, r0, mat, bid);
        push_tri_mesh(s, a1, b1, r1, mat, bid);
    } else {
        push_box_mesh(s, x0, y0, 0.0f, x1, y1, h, mat, bid);
    }
    scene_rebuild_bvh(s);
}
