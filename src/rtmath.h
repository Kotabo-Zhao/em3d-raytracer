#ifndef RTMATH_H
#define RTMATH_H

#include <math.h>

#define RT_PI   3.14159265358979323846
#define RT_C0   299792458.0
#define RT_EPS0 8.8541878128e-12

typedef struct { double x, y; } V2;
typedef struct { double re, im; } C2;

static inline V2 v2(double x, double y) { V2 r; r.x = x; r.y = y; return r; }
static inline V2 vadd(V2 a, V2 b) { return v2(a.x + b.x, a.y + b.y); }
static inline V2 vsub(V2 a, V2 b) { return v2(a.x - b.x, a.y - b.y); }
static inline V2 vmul(V2 a, double s) { return v2(a.x * s, a.y * s); }
static inline double vdot(V2 a, V2 b) { return a.x * b.x + a.y * b.y; }
static inline double vcrs(V2 a, V2 b) { return a.x * b.y - a.y * b.x; }
static inline double vlen(V2 a) { return sqrt(a.x * a.x + a.y * a.y); }
static inline V2 vnorm(V2 a) { double l = vlen(a); return l > 1e-15 ? vmul(a, 1.0 / l) : v2(1.0, 0.0); }
static inline V2 vperp(V2 a) { return v2(-a.y, a.x); }
static inline V2 vlerp(V2 a, V2 b, double t) { return v2(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t); }
static inline V2 vrefl(V2 d, V2 n) { return vsub(d, vmul(n, 2.0 * vdot(d, n))); }

static inline C2 c2(double re, double im) { C2 z; z.re = re; z.im = im; return z; }
static inline C2 cadd(C2 a, C2 b) { return c2(a.re + b.re, a.im + b.im); }
static inline C2 csub(C2 a, C2 b) { return c2(a.re - b.re, a.im - b.im); }
static inline C2 cexpv(C2 z) { double e = exp(z.re); return c2(e * cos(z.im), e * sin(z.im)); }
static inline C2 cmul(C2 a, C2 b) { return c2(a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re); }
static inline C2 cscale(C2 a, double s) { return c2(a.re * s, a.im * s); }

static inline C2 cdiv(C2 a, C2 b) {
    double d = b.re * b.re + b.im * b.im;
    if (d < 1e-300) return c2(0.0, 0.0);
    return c2((a.re * b.re + a.im * b.im) / d, (a.im * b.re - a.re * b.im) / d);
}

static inline double cabs2(C2 a) { return a.re * a.re + a.im * a.im; }
static inline double cabsv(C2 a) { return sqrt(cabs2(a)); }

static inline C2 csqrtv(C2 z) {
    double m = hypot(z.re, z.im);
    double r = sqrt(0.5 * (m + z.re));
    double i = sqrt(0.5 * (m - z.re));
    if (z.im < 0.0) i = -i;
    return c2(r, i);
}

static inline C2 cexpj(double th) { return c2(cos(th), sin(th)); }

static inline double db10(double x) { return 10.0 * log10(x > 1e-300 ? x : 1e-300); }
static inline double undb(double x) { return pow(10.0, x / 10.0); }

#endif