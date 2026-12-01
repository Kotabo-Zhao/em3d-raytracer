#ifndef MATH3_H
#define MATH3_H

#include <math.h>
#include <string.h>

#define PI3 3.14159265358979323846
#define C0  299792458.0
#define EP0 8.8541878128e-12

typedef struct { float x, y, z; } V3;
typedef struct { float re, im; } C2;
typedef struct { float m[16]; } M4;   /* 列主序 */

static inline V3 v3(float x, float y, float z) { V3 r = { x, y, z }; return r; }
static inline V3 ad(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V3 sb(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V3 ml(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline V3 ng(V3 a) { return ml(a, -1.0f); }
static inline float dt(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 cr(V3 a, V3 b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline float ln(V3 a) { return sqrtf(dt(a, a)); }
static inline V3 nm(V3 a) { float l = ln(a); return l > 1e-12f ? ml(a, 1.0f / l) : v3(0, 0, 1); }
static inline V3 lerp3(V3 a, V3 b, float t) { return ad(a, ml(sb(b, a), t)); }
static inline V3 refl(V3 d, V3 n) { return sb(d, ml(n, 2.0f * dt(d, n))); }
static inline float clampf(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }

/* ---------- 复数 ---------- */
static inline C2 c2(float re, float im) { C2 z = { re, im }; return z; }
static inline C2 ca(C2 a, C2 b) { return c2(a.re + b.re, a.im + b.im); }
static inline C2 cs(C2 a, C2 b) { return c2(a.re - b.re, a.im - b.im); }
static inline C2 cm(C2 a, C2 b) { return c2(a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re); }
static inline C2 ck(C2 a, float s) { return c2(a.re * s, a.im * s); }
static inline C2 cd(C2 a, C2 b) {
    float d = b.re * b.re + b.im * b.im;
    if (d < 1e-30f) return c2(0, 0);
    return c2((a.re * b.re + a.im * b.im) / d, (a.im * b.re - a.re * b.im) / d);
}
static inline float c2abs(C2 a) { return sqrtf(a.re * a.re + a.im * a.im); }
static inline float c2abs2(C2 a) { return a.re * a.re + a.im * a.im; }
static inline C2 c2sqrt(C2 z) {
    float m = sqrtf(z.re * z.re + z.im * z.im);
    float r = sqrtf(0.5f * (m + z.re));
    float i = sqrtf(0.5f * (m - z.re));
    if (z.im < 0) i = -i;
    return c2(r, i);
}
static inline C2 c2exp(C2 z) { float e = expf(z.re); return c2(e * cosf(z.im), e * sinf(z.im)); }
static inline C2 c2ej(float t) { return c2(cosf(t), sinf(t)); }

/* ---------- 矩阵 ---------- */
static inline M4 m4id(void) {
    M4 r; memset(r.m, 0, sizeof r.m);
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}
static inline M4 m4mul(M4 a, M4 b) {
    M4 r;
    for (int c = 0; c < 4; c++)
        for (int i = 0; i < 4; i++) {
            float s = 0;
            for (int k = 0; k < 4; k++) s += a.m[k * 4 + i] * b.m[c * 4 + k];
            r.m[c * 4 + i] = s;
        }
    return r;
}
static inline M4 m4persp(float fovy, float asp, float zn, float zf) {
    float f = 1.0f / tanf(fovy * 0.5f);
    M4 r; memset(r.m, 0, sizeof r.m);
    r.m[0] = f / asp; r.m[5] = f;
    r.m[10] = (zf + zn) / (zn - zf); r.m[11] = -1.0f;
    r.m[14] = 2.0f * zf * zn / (zn - zf);
    return r;
}
static inline M4 m4ortho(float l, float r, float b, float t, float n, float f) {
    M4 o; memset(o.m, 0, sizeof o.m);
    o.m[0] = 2.0f / (r - l); o.m[5] = 2.0f / (t - b); o.m[10] = -2.0f / (f - n);
    o.m[12] = -(r + l) / (r - l); o.m[13] = -(t + b) / (t - b); o.m[14] = -(f + n) / (f - n);
    o.m[15] = 1.0f;
    return o;
}
static inline M4 m4look(V3 eye, V3 at, V3 up) {
    V3 f = nm(sb(at, eye));
    V3 s = nm(cr(f, up));
    V3 u = cr(s, f);
    M4 r = m4id();
    r.m[0] = s.x; r.m[4] = s.y; r.m[8] = s.z;
    r.m[1] = u.x; r.m[5] = u.y; r.m[9] = u.z;
    r.m[2] = -f.x; r.m[6] = -f.y; r.m[10] = -f.z;
    r.m[12] = -dt(s, eye); r.m[13] = -dt(u, eye); r.m[14] = dt(f, eye);
    return r;
}
static inline M4 m4trans(V3 t) {
    M4 r = m4id(); r.m[12] = t.x; r.m[13] = t.y; r.m[14] = t.z; return r;
}
static inline M4 m4scale(V3 s) {
    M4 r = m4id(); r.m[0] = s.x; r.m[5] = s.y; r.m[10] = s.z; return r;
}
static inline V3 m4pt(M4 a, V3 p) {
    return v3(a.m[0] * p.x + a.m[4] * p.y + a.m[8] * p.z + a.m[12],
              a.m[1] * p.x + a.m[5] * p.y + a.m[9] * p.z + a.m[13],
              a.m[2] * p.x + a.m[6] * p.y + a.m[10] * p.z + a.m[14]);
}
static inline V3 m4dir(M4 a, V3 p) {
    return v3(a.m[0] * p.x + a.m[4] * p.y + a.m[8] * p.z,
              a.m[1] * p.x + a.m[5] * p.y + a.m[9] * p.z,
              a.m[2] * p.x + a.m[6] * p.y + a.m[10] * p.z);
}

#endif