/* math3.h — 3D 向量、复数 (防高电导率溢出) 与统一 SplitMix64/Box-Muller RNG */
#ifndef EM3D_MATH3_H
#define EM3D_MATH3_H

#include <math.h>
#include <stdint.h>

#define PI3 3.14159265358979323846
#define C0  299792458.0

typedef struct { float x, y, z; } V3;
typedef struct { double re, im; } C2; /* 升级为 double 防止金属低频下 ec.im^2 float 溢出 */

static inline V3 v3(float x, float y, float z) { V3 v = {x, y, z}; return v; }
static inline V3 v3add(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V3 v3sub(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V3 v3mul(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline float v3dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 v3cross(V3 a, V3 b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline float v3len2(V3 a) { return v3dot(a, a); }
static inline float v3len(V3 a) { return sqrtf(v3len2(a)); }
static inline V3 v3norm(V3 a) {
    float l = v3len(a);
    return l > 1e-12f ? v3mul(a, 1.0f / l) : v3(0, 0, 0);
}
static inline V3 v3min(V3 a, V3 b) {
    return v3(a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z);
}
static inline V3 v3max(V3 a, V3 b) {
    return v3(a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z);
}

static inline C2 c2(double r, double i) { C2 z = {r, i}; return z; }
static inline C2 c2add(C2 a, C2 b) { return c2(a.re + b.re, a.im + b.im); }
static inline C2 c2sub(C2 a, C2 b) { return c2(a.re - b.re, a.im - b.im); }
static inline C2 c2mul(C2 a, C2 b) { return c2(a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re); }
static inline C2 c2scale(C2 a, double s) { return c2(a.re * s, a.im * s); }
static inline C2 c2conj(C2 a) { return c2(a.re, -a.im); }
static inline double c2abs2(C2 a) { return a.re * a.re + a.im * a.im; }
static inline double c2abs(C2 a) { return hypot(a.re, a.im); }
static inline C2 c2div(C2 a, C2 b) {
    /* Smith 算法避免大数平方溢出 */
    if (fabs(b.re) >= fabs(b.im)) {
        double r = b.im / b.re;
        double d = b.re + b.im * r;
        if (d == 0.0) return c2(0.0, 0.0);
        return c2((a.re + a.im * r) / d, (a.im - a.re * r) / d);
    } else {
        double r = b.re / b.im;
        double d = b.im + b.re * r;
        if (d == 0.0) return c2(0.0, 0.0);
        return c2((a.re * r + a.im) / d, (a.im * r - a.re) / d);
    }
}
static inline C2 c2sqrt(C2 z) {
    double r = hypot(z.re, z.im);
    double re = sqrt(0.5 * (r + z.re));
    double im = sqrt(0.5 * (r - z.re));
    if (z.im < 0.0) im = -im;
    return c2(re, im);
}

/* 统一确定性伪随机数生成器 (消除 phy.c 与 nr.c 的重复实现) */
typedef struct { uint64_t s; } Em3dRng;

static inline uint64_t em3d_rng_u64(Em3dRng *g) {
    uint64_t z = (g->s += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}
static inline double em3d_rng_u01(Em3dRng *g) {
    return ((double)(em3d_rng_u64(g) >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}
static inline void em3d_rng_gauss2(Em3dRng *g, double *g0, double *g1) {
    double u1 = em3d_rng_u01(g);
    double u2 = em3d_rng_u01(g);
    double r = sqrt(-2.0 * log(u1 > 1e-300 ? u1 : 1e-300));
    double th = 2.0 * PI3 * u2;
    *g0 = r * cos(th);
    *g1 = r * sin(th);
}


#define EP0 8.8541878128e-12

/* 兼容原 scene.c / curved.c / rt3.c 的简写向量与复数算子 (内部使用 double 安全精度) */
static inline V3 ad(V3 a, V3 b) { return v3add(a, b); }
static inline V3 sb(V3 a, V3 b) { return v3sub(a, b); }
static inline V3 ml(V3 a, float s) { return v3mul(a, s); }
static inline V3 ng(V3 a) { return v3(-a.x, -a.y, -a.z); }
static inline float dt(V3 a, V3 b) { return v3dot(a, b); }
static inline V3 cr(V3 a, V3 b) { return v3cross(a, b); }
static inline float ln(V3 a) { return v3len(a); }
static inline V3 nm(V3 a) { return v3norm(a); }
static inline V3 refl(V3 d, V3 n) { return v3sub(d, v3mul(n, 2.0f * v3dot(d, n))); }
static inline V3 lerp3(V3 a, V3 b, float t) { return v3(a.x + (b.x - a.x)*t, a.y + (b.y - a.y)*t, a.z + (b.z - a.z)*t); }
static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static inline C2 ca(C2 a, C2 b) { return c2add(a, b); }
static inline C2 cs(C2 a, C2 b) { return c2sub(a, b); }
static inline C2 cm(C2 a, C2 b) { return c2mul(a, b); }
static inline C2 cd(C2 a, C2 b) { return c2div(a, b); }
static inline C2 ck(C2 a, double s) { return c2scale(a, s); }
static inline C2 c2exp(C2 z) { double e = exp(z.re); return c2(e * cos(z.im), e * sin(z.im)); }


/* ---------------- 4x4 列主序矩阵 (OpenGL 3D 视图/投影) ---------------- */
typedef struct { float m[16]; } M4;

static inline M4 m4mul(M4 a, M4 b) {
    M4 r;
    for (int c = 0; c < 4; c++)
        for (int row = 0; row < 4; row++) {
            float s = 0.0f;
            for (int k = 0; k < 4; k++) s += a.m[k * 4 + row] * b.m[c * 4 + k];
            r.m[c * 4 + row] = s;
        }
    return r;
}

static inline M4 m4persp(float fovy, float asp, float zn, float zf) {
    M4 r = {{0}};
    float f = 1.0f / tanf(fovy * 0.5f);
    r.m[0] = f / asp;
    r.m[5] = f;
    r.m[10] = (zf + zn) / (zn - zf);
    r.m[11] = -1.0f;
    r.m[14] = (2.0f * zf * zn) / (zn - zf);
    return r;
}

static inline M4 m4ortho(float l, float r_, float b, float t, float zn, float zf) {
    M4 r = {{0}};
    r.m[0] = 2.0f / (r_ - l);
    r.m[5] = 2.0f / (t - b);
    r.m[10] = -2.0f / (zf - zn);
    r.m[12] = -(r_ + l) / (r_ - l);
    r.m[13] = -(t + b) / (t - b);
    r.m[14] = -(zf + zn) / (zf - zn);
    r.m[15] = 1.0f;
    return r;
}

static inline M4 m4look(V3 eye, V3 center, V3 up) {
    V3 f = nm(sb(center, eye));
    V3 s = nm(cr(f, up));
    V3 u = cr(s, f);
    M4 r = {{0}};
    r.m[0] = s.x;  r.m[4] = s.y;  r.m[8]  = s.z;  r.m[12] = -dt(s, eye);
    r.m[1] = u.x;  r.m[5] = u.y;  r.m[9]  = u.z;  r.m[13] = -dt(u, eye);
    r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z; r.m[14] = dt(f, eye);
    r.m[15] = 1.0f;
    return r;
}

#endif /* EM3D_MATH3_H */
