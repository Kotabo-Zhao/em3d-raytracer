#include "map.h"
#include <stdlib.h>
#include <string.h>

const Material MATERIALS[] = {
    { L"混凝土", 6.5,  0.060, 0.30,  92,  96, 104 },
    { L"砖墙",   4.6,  0.030, 0.25, 138,  90,  70 },
    { L"玻璃",   6.0,  0.006, 0.02,  96, 150, 170 },
    { L"石膏板", 2.4,  0.010, 0.10, 168, 160, 140 },
    { L"金属",   1.0,  1.0e7, 0.05, 150, 155, 165 },
    { L"木材",   2.1,  0.008, 0.15, 150, 116,  76 },
};
const int MATERIAL_COUNT = (int)(sizeof(MATERIALS) / sizeof(MATERIALS[0]));

/* ---------- 可复现随机数 (PCG-ish xorshift) ---------- */
typedef struct { unsigned long long s; } Rng;

static unsigned long long rng_next(Rng *r) {
    unsigned long long x = r->s;
    x ^= x >> 12; x ^= x << 25; x ^= x >> 27;
    r->s = x;
    return x * 2685821657736338717ULL;
}
static double rnd(Rng *r) { return (double)(rng_next(r) >> 11) * (1.0 / 9007199254740992.0); }
static double rrange(Rng *r, double a, double b) { return a + (b - a) * rnd(r); }
static int rint_range(Rng *r, int a, int b) { return a + (int)(rnd(r) * (double)(b - a + 1)) % (b - a + 1); }

/* ---------- 动态数组 ---------- */
static void add_wall(World *wd, V2 a, V2 b, int mat) {
    if (vlen(vsub(b, a)) < 0.05) return;
    if (wd->nwall == wd->capwall) {
        wd->capwall = wd->capwall ? wd->capwall * 2 : 256;
        wd->wall = (Wall *)realloc(wd->wall, (size_t)wd->capwall * sizeof(Wall));
    }
    wd->wall[wd->nwall].a = a;
    wd->wall[wd->nwall].b = b;
    wd->wall[wd->nwall].mat = mat;
    wd->nwall++;
}

static void add_bld(World *wd, V2 lo, V2 hi, int mat, int room) {
    if (wd->nbld == wd->capbld) {
        wd->capbld = wd->capbld ? wd->capbld * 2 : 128;
        wd->bld = (Building *)realloc(wd->bld, (size_t)wd->capbld * sizeof(Building));
    }
    Building *b = &wd->bld[wd->nbld++];
    b->p[0] = lo;
    b->p[1] = v2(hi.x, lo.y);
    b->p[2] = hi;
    b->p[3] = v2(lo.x, hi.y);
    b->n = 4;
    b->mat = mat;
    b->room = room;
}

/* 矩形建筑：四面墙 */
static void add_box(World *wd, V2 lo, V2 hi, int mat) {
    add_bld(wd, lo, hi, mat, 0);
    add_wall(wd, lo, v2(hi.x, lo.y), mat);
    add_wall(wd, v2(hi.x, lo.y), hi, mat);
    add_wall(wd, hi, v2(lo.x, hi.y), mat);
    add_wall(wd, v2(lo.x, hi.y), lo, mat);
}

/* 带门洞的墙：gap 为门中心位置比例与宽度(m) */
static void add_wall_door(World *wd, V2 a, V2 b, int mat, double door_w, Rng *r) {
    double L = vlen(vsub(b, a));
    if (L < door_w + 1.0) { add_wall(wd, a, b, mat); return; }
    double c = rrange(r, 0.25, 0.75) * L;
    double t0 = (c - door_w * 0.5) / L;
    double t1 = (c + door_w * 0.5) / L;
    add_wall(wd, a, vlerp(a, b, t0), mat);
    add_wall(wd, vlerp(a, b, t1), b, mat);
}

static int pick_mat(Rng *r) {
    double u = rnd(r);
    if (u < 0.42) return MAT_CONCRETE;
    if (u < 0.70) return MAT_BRICK;
    if (u < 0.85) return MAT_GLASS;
    if (u < 0.94) return MAT_WOOD;
    return MAT_METAL;
}

void world_init(World *wd, double w, double h) {
    memset(wd, 0, sizeof(*wd));
    wd->w = w; wd->h = h;
}

void world_free(World *wd) {
    free(wd->wall); free(wd->bld);
    memset(wd, 0, sizeof(*wd));
}

/* ---------- 场景 1: 城市街区 ---------- */
static void gen_grid(World *wd, Rng *r, double density) {
    double street = rrange(r, 9.0, 15.0);
    double block = rrange(r, 26.0, 40.0);
    double pitch = block + street;
    int nx = (int)((wd->w - street) / pitch);
    int ny = (int)((wd->h - street) / pitch);
    if (nx < 1) nx = 1;
    if (ny < 1) ny = 1;
    double ox = (wd->w - (nx * pitch - street)) * 0.5;
    double oy = (wd->h - (ny * pitch - street)) * 0.5;

    for (int j = 0; j < ny; j++) {
        for (int i = 0; i < nx; i++) {
            double bx = ox + i * pitch, by = oy + j * pitch;
            if (rnd(r) > density) continue;              /* 空地/广场 */
            int split = rint_range(r, 1, 3);
            if (split == 1) {
                double m = rrange(r, 1.0, 4.0);
                add_box(wd, v2(bx + m, by + m), v2(bx + block - m, by + block - m), pick_mat(r));
            } else if (split == 2) {
                double f = rrange(r, 0.35, 0.65), g = rrange(r, 2.0, 4.0);
                int vert = rnd(r) < 0.5;
                if (vert) {
                    double sx = bx + block * f;
                    add_box(wd, v2(bx + 1.5, by + 1.5), v2(sx - g, by + block - 1.5), pick_mat(r));
                    add_box(wd, v2(sx + g, by + 1.5), v2(bx + block - 1.5, by + block - 1.5), pick_mat(r));
                } else {
                    double sy = by + block * f;
                    add_box(wd, v2(bx + 1.5, by + 1.5), v2(bx + block - 1.5, sy - g), pick_mat(r));
                    add_box(wd, v2(bx + 1.5, sy + g), v2(bx + block - 1.5, by + block - 1.5), pick_mat(r));
                }
            } else {
                double fx = rrange(r, 0.35, 0.65), fy = rrange(r, 0.35, 0.65), g = rrange(r, 2.0, 3.5);
                double sx = bx + block * fx, sy = by + block * fy;
                for (int q = 0; q < 4; q++) {
                    if (rnd(r) < 0.15) continue;
                    double x0 = (q & 1) ? sx + g : bx + 1.5;
                    double x1 = (q & 1) ? bx + block - 1.5 : sx - g;
                    double y0 = (q & 2) ? sy + g : by + 1.5;
                    double y1 = (q & 2) ? by + block - 1.5 : sy - g;
                    if (x1 - x0 > 4.0 && y1 - y0 > 4.0) add_box(wd, v2(x0, y0), v2(x1, y1), pick_mat(r));
                }
            }
        }
    }
}

/* ---------- 场景 2: 随机散布建筑 ---------- */
static void gen_random(World *wd, Rng *r, double density) {
    int target = (int)(density * 90.0) + 8;
    int tries = target * 40;
    for (int t = 0; t < tries && wd->nbld < target; t++) {
        double bw = rrange(r, 8.0, 30.0);
        double bh = rrange(r, 8.0, 30.0);
        double x = rrange(r, 4.0, wd->w - bw - 4.0);
        double y = rrange(r, 4.0, wd->h - bh - 4.0);
        V2 lo = v2(x, y), hi = v2(x + bw, y + bh);
        int ok = 1;
        for (int i = 0; i < wd->nbld; i++) {
            Building *b = &wd->bld[i];
            double pad = 5.0;
            if (lo.x < b->p[2].x + pad && hi.x > b->p[0].x - pad &&
                lo.y < b->p[2].y + pad && hi.y > b->p[0].y - pad) { ok = 0; break; }
        }
        if (ok) add_box(wd, lo, hi, pick_mat(r));
    }
}

/* ---------- 场景 3: 室内户型 (BSP 递归分隔) ---------- */
static void bsp(World *wd, V2 lo, V2 hi, int depth, Rng *r) {
    double w = hi.x - lo.x, h = hi.y - lo.y;
    if (depth <= 0 || (w < 22.0 && h < 22.0)) {
        add_bld(wd, lo, hi, MAT_DRYWALL, 1);
        return;
    }
    int vert = (w > h) ? 1 : (h > w ? 0 : (rnd(r) < 0.5));
    if (vert && w < 16.0) vert = 0;
    if (!vert && h < 16.0) vert = 1;
    double f = rrange(r, 0.38, 0.62);
    int mat = (rnd(r) < 0.55) ? MAT_DRYWALL : MAT_BRICK;
    if (vert) {
        double sx = lo.x + w * f;
        add_wall_door(wd, v2(sx, lo.y), v2(sx, hi.y), mat, rrange(r, 1.6, 3.0), r);
        bsp(wd, lo, v2(sx, hi.y), depth - 1, r);
        bsp(wd, v2(sx, lo.y), hi, depth - 1, r);
    } else {
        double sy = lo.y + h * f;
        add_wall_door(wd, v2(lo.x, sy), v2(hi.x, sy), mat, rrange(r, 1.6, 3.0), r);
        bsp(wd, lo, v2(hi.x, sy), depth - 1, r);
        bsp(wd, v2(lo.x, sy), hi, depth - 1, r);
    }
}

static void gen_indoor(World *wd, Rng *r, double density) {
    (void)density;
    double m = 6.0;
    V2 lo = v2(m, m), hi = v2(wd->w - m, wd->h - m);
    add_wall(wd, lo, v2(hi.x, lo.y), MAT_CONCRETE);
    add_wall(wd, v2(hi.x, lo.y), hi, MAT_CONCRETE);
    add_wall(wd, hi, v2(lo.x, hi.y), MAT_CONCRETE);
    add_wall(wd, v2(lo.x, hi.y), lo, MAT_CONCRETE);
    bsp(wd, lo, hi, 4, r);
}

void world_generate(World *wd, MapMode mode, unsigned seed, double density) {
    double w = wd->w, h = wd->h;
    world_free(wd);
    world_init(wd, w, h);
    wd->mode = mode;
    wd->seed = seed;
    wd->density = density;
    Rng r;
    r.s = (unsigned long long)seed * 6364136223846793005ULL + 1442695040888963407ULL;
    if (r.s == 0) r.s = 0x9E3779B97F4A7C15ULL;
    rng_next(&r); rng_next(&r);
    if (density < 0.05) density = 0.05;
    if (density > 1.0) density = 1.0;
    switch (mode) {
        case MAP_GRID:   gen_grid(wd, &r, density);   break;
        case MAP_RANDOM: gen_random(wd, &r, density); break;
        default:         gen_indoor(wd, &r, density); break;
    }
}