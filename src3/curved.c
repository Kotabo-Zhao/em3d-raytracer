/* 解析曲面图元: 球 / 椭球 / 有限圆柱 / 有限圆台。
 *
 * 射线求交全部走解析二次方程, 不做细分近似 —— Fresnel 反射系数对入射角
 * 与曲面法线极其敏感, 细分网格会引入角度误差。法线统一取隐式曲面
 * F(p) = 0 的梯度方向并归一化 (朝外)。
 * 渲染网格 curved_mesh 用同一套解析法线公式, 因此曲面着色平滑。
 *
 * 二次方程在 double 下求解, 判别式接近 0 (相切/掠射) 时按重根兜底。 */
/* curved.h 是冻结的接口契约, 其中一处注释含斜杠星号字面量 (被 GCC 判为
 * -Wcomment)。不改头文件, 只在本编译单元局部屏蔽该诊断。 */
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcomment"
#endif
#include "curved.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
#include <stdlib.h>

#define CT_TMIN 1e-4   /* 有效命中的最小 t (与 scene.c 一致) */
#define CT_EPS  1e-12

/* ---------- 二次方程 a t^2 + b t + c = 0 (a != 0) ---------- */
/* 返回根个数 (0/1/2), 根写入 r0 <= r1。b 的符号做稳定化, 避免灾难性抵消。 */
static int quad_roots(double a, double b, double c, double *r0, double *r1)
{
    double disc = b * b - 4.0 * a * c;
    if (disc < 0.0) {
        /* 掠射: 判别式的浮点负漂移按重根处理, 不判为未命中 */
        double tol = 1e-6 * (b * b + fabs(4.0 * a * c) + 1.0);
        if (disc < -tol) return 0;
        disc = 0.0;
    }
    double sq = sqrt(disc);
    double q = (b >= 0.0) ? -0.5 * (b + sq) : -0.5 * (b - sq);
    double x0, x1;
    if (q != 0.0) { x0 = q / a; x1 = c / q; }
    else          { x0 = x1 = 0.0; }   /* b = disc = 0 -> 唯一根 0 */
    if (x0 > x1) { double t = x0; x0 = x1; x1 = t; }
    *r0 = x0;
    *r1 = x1;
    return (disc > 0.0) ? 2 : 1;
}

/* ---------- 轴的正交基: u × v = a (右手系) ---------- */
static void axis_basis(V3 ax, V3 *u, V3 *v)
{
    V3 a = nm(ax);
    V3 t = (fabsf(a.x) < 0.9f) ? v3(1.0f, 0.0f, 0.0f) : v3(0.0f, 1.0f, 0.0f);
    *u = nm(cr(t, a));
    *v = cr(a, *u);
}

/* ---------- 参数合法性 (退化参数一律视为无效图元) ---------- */
static int shape_valid(const Curved *s)
{
    if (!s) return 0;
    switch (s->kind) {
    case CURV_SPHERE:    return s->r > 0.0f;
    case CURV_ELLIPSOID: return s->rx > 0.0f && s->ry > 0.0f && s->rz > 0.0f;
    case CURV_CYLINDER:  return s->r > 0.0f && s->h > 0.0f && ln(s->axis) > 1e-6f;
    case CURV_CONE:      return s->r > 0.0f && s->r2 >= 0.0f && s->h > 0.0f &&
                                ln(s->axis) > 1e-6f;
    default:             return 0;
    }
}

/* ---------- 球 / 椭球求交 ----------
 * 椭球: 射线变换到单位球空间 (仿射变换保持 t 不变), 命中点变换回世界;
 * 法线 = 世界梯度 (X/rx^2, Y/ry^2, Z/rz^2) 归一化。 */
static int ball_hit(const Curved *s, V3 o, V3 d, float tmax, float *tout, V3 *nout)
{
    int ell = (s->kind == CURV_ELLIPSOID);
    double ax, ay, az;
    if (ell) {
        if (!(s->rx > 0.0f) || !(s->ry > 0.0f) || !(s->rz > 0.0f)) return 0;
        ax = (double)s->rx; ay = (double)s->ry; az = (double)s->rz;
    } else {
        if (!(s->r > 0.0f)) return 0;
        ax = ay = az = (double)s->r;
    }
    double ox = ((double)o.x - (double)s->c.x) / ax;
    double oy = ((double)o.y - (double)s->c.y) / ay;
    double oz = ((double)o.z - (double)s->c.z) / az;
    double dx = (double)d.x / ax;
    double dy = (double)d.y / ay;
    double dz = (double)d.z / az;

    double a = dx * dx + dy * dy + dz * dz;
    if (!(a > 0.0)) return 0;                       /* 方向退化 */
    double b = 2.0 * (ox * dx + oy * dy + oz * dz);
    double c = ox * ox + oy * oy + oz * oz - 1.0;

    double r0, r1;
    if (!quad_roots(a, b, c, &r0, &r1)) return 0;
    double t = r0;
    if (t <= CT_TMIN) t = r1;                       /* 起点在内 -> 出射面 */
    if (t <= CT_TMIN || t > (double)tmax) return 0;

    double hx = (double)o.x + t * (double)d.x;
    double hy = (double)o.y + t * (double)d.y;
    double hz = (double)o.z + t * (double)d.z;
    V3 n;
    if (ell) {
        double gx = (hx - (double)s->c.x) / (ax * ax);
        double gy = (hy - (double)s->c.y) / (ay * ay);
        double gz = (hz - (double)s->c.z) / (az * az);
        n = nm(v3((float)gx, (float)gy, (float)gz));
    } else {
        n = nm(v3((float)(hx - (double)s->c.x), (float)(hy - (double)s->c.y),
                  (float)(hz - (double)s->c.z)));
    }
    *tout = (float)t;
    *nout = n;
    return 1;
}

/* ---------- 有限圆柱 / 有限圆台求交 ----------
 * 沿轴分解: 侧面解 |w_perp + t d_perp|^2 = R(s)^2, 其中
 * 圆柱 R(s) = r 为常数, 圆台 R(s) = r + (r2-r) s/h 关于 s 线性 -> 展开后
 * 仍是 t 的二次方程。s = dot(o-c,t轴) + t dot(d,t轴) 必须落在 [0,h]。
 * 端面为 s = 0 / s = h 的平面圆盘。取所有有效命中中最小正 t。
 * 侧面法线 = 梯度 = (p_perp - R(s) R'(s) 轴) 归一化; 圆柱 R'=0 退化为径向。 */
static int tube_hit(const Curved *s, V3 o, V3 d, float tmax, float *tout, V3 *nout)
{
    int cone = (s->kind == CURV_CONE);
    if (!(s->r > 0.0f) || !(s->h > 0.0f)) return 0;
    if (cone && !(s->r2 >= 0.0f)) return 0;
    float alen = ln(s->axis);
    if (!(alen > 1e-6f)) return 0;
    V3 A = ml(s->axis, 1.0f / alen);

    double h  = (double)s->h;
    double k  = cone ? ((double)s->r2 - (double)s->r) / h : 0.0;
    double tmaxd = (double)tmax;

    V3 w  = sb(o, s->c);
    double wa = (double)dt(w, A);
    double da = (double)dt(d, A);
    V3 wp = sb(w, ml(A, (float)wa));
    V3 dp = sb(d, ml(A, (float)da));

    double R0 = (double)s->r + k * wa;
    double a  = (double)dt(dp, dp) - k * k * da * da;
    double b  = 2.0 * ((double)dt(wp, dp) - R0 * k * da);
    double cq = (double)dt(wp, wp) - R0 * R0;

    double best = -1.0;
    V3 bn = v3(0.0f, 0.0f, 1.0f);
    double s_tol = 1e-5 * (1.0 + h);

    double r0 = 0.0, r1 = 0.0;
    int nr = (fabs(a) > 1e-12) ? quad_roots(a, b, cq, &r0, &r1) : 0;
    double roots[2] = { r0, r1 };
    for (int i = 0; i < nr; i++) {
        double t = roots[i];
        if (t <= CT_TMIN || t > tmaxd) continue;
        double sa = wa + t * da;
        if (sa < -s_tol || sa > h + s_tol) continue;
        double rx = (double)wp.x + t * (double)dp.x;
        double ry = (double)wp.y + t * (double)dp.y;
        double rz = (double)wp.z + t * (double)dp.z;
        V3 rad = v3((float)rx, (float)ry, (float)rz);
        double R = R0 + k * da * t;                 /* 命中处半径 */
        /* 梯度: 2 (p_perp - R R' A); 归一化后可直接用 rad - R k A */
        V3 nn = nm(sb(rad, ml(A, (float)(R * k))));
        if (best < 0.0 || t < best) { best = t; bn = nn; }
    }

    /* 端面 */
    if (s->capped && fabs(da) > 1e-12) {
        for (int ci = 0; ci < 2; ci++) {
            double sc = ci ? h : 0.0;
            double rr = ci ? (cone ? (double)s->r2 : (double)s->r) : (double)s->r;
            if (!(rr > 0.0)) continue;              /* 圆锥尖端无端面 */
            double t = (sc - wa) / da;
            if (t <= CT_TMIN || t > tmaxd) continue;
            double vx = (double)wp.x + t * (double)dp.x;
            double vy = (double)wp.y + t * (double)dp.y;
            double vz = (double)wp.z + t * (double)dp.z;
            double d2 = vx * vx + vy * vy + vz * vz;
            if (d2 > rr * rr * (1.0 + 1e-6) + 1e-12) continue;
            if (best < 0.0 || t < best) {
                best = t;
                bn = ci ? A : ng(A);                /* 顶面 +axis, 底面 -axis */
            }
        }
    }

    if (best < 0.0) return 0;
    *tout = (float)best;
    *nout = bn;
    return 1;
}

int curved_hit(const Curved *s, V3 o, V3 d, float tmax, float *t, V3 *n)
{
    float tt = 0.0f;
    V3 nn = v3(0.0f, 0.0f, 1.0f);
    if (!s || tmax <= CT_TMIN) return 0;
    switch (s->kind) {
    case CURV_SPHERE:
    case CURV_ELLIPSOID:
        if (!ball_hit(s, o, d, tmax, &tt, &nn)) return 0;
        break;
    case CURV_CYLINDER:
    case CURV_CONE:
        if (!tube_hit(s, o, d, tmax, &tt, &nn)) return 0;
        break;
    default:
        return 0;
    }
    if (t) *t = tt;
    if (n) *n = nn;
    return 1;
}

/* ---------- 严格内部判定 ---------- */
int curved_inside(const Curved *s, V3 p)
{
    if (!shape_valid(s)) return 0;
    switch (s->kind) {
    case CURV_SPHERE: {
        V3 q = sb(p, s->c);
        return dt(q, q) < s->r * s->r;
    }
    case CURV_ELLIPSOID: {
        double x = ((double)p.x - (double)s->c.x) / (double)s->rx;
        double y = ((double)p.y - (double)s->c.y) / (double)s->ry;
        double z = ((double)p.z - (double)s->c.z) / (double)s->rz;
        return x * x + y * y + z * z < 1.0;
    }
    case CURV_CYLINDER:
    case CURV_CONE: {
        int cone = (s->kind == CURV_CONE);
        V3 A = nm(s->axis);
        V3 w = sb(p, s->c);
        double sa = (double)dt(w, A);
        if (!(sa > 0.0) || !(sa < (double)s->h)) return 0;
        V3 wp = sb(w, ml(A, (float)sa));
        double rr2 = (double)dt(wp, wp);
        double R = (double)s->r +
                   (cone ? ((double)s->r2 - (double)s->r) * sa / (double)s->h : 0.0);
        if (!(R > 0.0)) return 0;
        return rr2 < R * R;
    }
    default:
        return 0;
    }
}

/* ---------- 解析表面积 ---------- */
float curved_area(const Curved *s)
{
    if (!shape_valid(s)) return 0.0f;
    switch (s->kind) {
    case CURV_SPHERE:
        return (float)(4.0 * PI3 * (double)s->r * (double)s->r);
    case CURV_ELLIPSOID: {
        /* Knud Thomsen 近似 (p = 1.6075), 误差 ~1% 以内; 椭球无初等闭式解 */
        const double p = 1.6075;
        double a = (double)s->rx, b = (double)s->ry, c = (double)s->rz;
        double t = (pow(a * b, p) + pow(a * c, p) + pow(b * c, p)) / 3.0;
        return (float)(4.0 * PI3 * pow(t, 1.0 / p));
    }
    case CURV_CYLINDER: {
        double r = (double)s->r, h = (double)s->h;
        double a = 2.0 * PI3 * r * h;
        if (s->capped) a += 2.0 * PI3 * r * r;
        return (float)a;
    }
    case CURV_CONE: {
        double r = (double)s->r, r2 = (double)s->r2, h = (double)s->h;
        double ds = r - r2;
        double slant = sqrt(h * h + ds * ds);
        double a = PI3 * (r + r2) * slant;
        if (s->capped) a += PI3 * (r * r + r2 * r2);
        return (float)a;
    }
    default:
        return 0.0f;
    }
}

/* ================= 细分网格 ================= */

typedef struct {
    Vert3 *v;
    unsigned *ix;
    int nv, ni, vcap, icap;
    int over;
    const Mat3 *m;
} MeshOut;

static void put_vert(MeshOut *o, V3 p, V3 n)
{
    if (o->nv >= o->vcap || o->ni >= o->icap) { o->over = 1; return; }
    Vert3 *v = &o->v[o->nv];
    v->px = p.x; v->py = p.y; v->pz = p.z;
    v->nx = n.x; v->ny = n.y; v->nz = n.z;
    v->r = o->m->r; v->g = o->m->g; v->b = o->m->b;
    v->rough = o->m->rough; v->metal = o->m->metal;
    o->ix[o->ni++] = (unsigned)o->nv++;
}

static void put_tri(MeshOut *o, V3 p0, V3 n0, V3 p1, V3 n1, V3 p2, V3 n2)
{
    put_vert(o, p0, n0);
    put_vert(o, p1, n1);
    put_vert(o, p2, n2);
}

/* 球 / 椭球: 纬度环数随周向分段增加 (极点单独三角化, 不产生退化三角形) */
static int mesh_bands(int seg) { return (seg + 1) / 2 < 2 ? 2 : ((seg + 1) / 2 > 128 ? 128 : (seg + 1) / 2); }

static V3 ball_world(const Curved *s, int ell, double u, double v, double w)
{
    double ax = ell ? (double)s->rx : (double)s->r;
    double ay = ell ? (double)s->ry : (double)s->r;
    double az = ell ? (double)s->rz : (double)s->r;
    return v3((float)((double)s->c.x + ax * u),
              (float)((double)s->c.y + ay * v),
              (float)((double)s->c.z + az * w));
}

static V3 ball_norm(const Curved *s, int ell, double u, double v, double w)
{
    double ax = ell ? (double)s->rx : (double)s->r;
    double ay = ell ? (double)s->ry : (double)s->r;
    double az = ell ? (double)s->rz : (double)s->r;
    return nm(v3((float)(u / ax), (float)(v / ay), (float)(w / az)));
}

static void gen_ball(const Curved *s, int seg, int rings, MeshOut *o)
{
    int ell = (s->kind == CURV_ELLIPSOID);
    for (int i = 0; i < rings; i++) {
        double p0 = PI3 * (double)i / (double)rings;
        double p1 = PI3 * (double)(i + 1) / (double)rings;
        double sp0 = sin(p0), cp0 = cos(p0), sp1 = sin(p1), cp1 = cos(p1);
        for (int j = 0; j < seg; j++) {
            double a0 = 2.0 * PI3 * (double)j / (double)seg;
            double a1 = 2.0 * PI3 * (double)(j + 1) / (double)seg;
            double c0 = cos(a0), s0 = sin(a0), c1 = cos(a1), s1 = sin(a1);
            double u00 = sp0 * c0, v00 = sp0 * s0, w00 = cp0;
            double u01 = sp0 * c1, v01 = sp0 * s1, w01 = cp0;
            double u10 = sp1 * c0, v10 = sp1 * s0, w10 = cp1;
            double u11 = sp1 * c1, v11 = sp1 * s1, w11 = cp1;
            V3 P00 = ball_world(s, ell, u00, v00, w00);
            V3 P01 = ball_world(s, ell, u01, v01, w01);
            V3 P10 = ball_world(s, ell, u10, v10, w10);
            V3 P11 = ball_world(s, ell, u11, v11, w11);
            V3 N00 = ball_norm(s, ell, u00, v00, w00);
            V3 N01 = ball_norm(s, ell, u01, v01, w01);
            V3 N10 = ball_norm(s, ell, u10, v10, w10);
            V3 N11 = ball_norm(s, ell, u11, v11, w11);
            if (i == 0) {
                /* 北极: 极点 + 首环 */
                put_tri(o, P00, N00, P10, N10, P11, N11);
            } else if (i == rings - 1) {
                /* 南极: 末环 + 极点(P10) */
                put_tri(o, P00, N00, P10, N10, P01, N01);
            } else {
                put_tri(o, P00, N00, P10, N10, P11, N11);
                put_tri(o, P00, N00, P11, N11, P01, N01);
            }
        }
    }
}

/* 圆柱 / 圆台: 侧面按高度分 nz 段 (直纹面, 每段为平面四边形),
 * 端面用扇形三角化。 */
static int tube_bands(int seg) { return seg >= 128 ? 4 : (seg >= 32 ? 2 : 1); }

static void gen_tube(const Curved *s, int seg, int nz, MeshOut *o)
{
    int cone = (s->kind == CURV_CONE);
    V3 A = nm(s->axis);
    V3 u, v;
    axis_basis(A, &u, &v);
    double h = (double)s->h;
    double k = cone ? ((double)s->r2 - (double)s->r) / h : 0.0;
    double rtop = cone ? (double)s->r2 : (double)s->r;

    for (int bi = 0; bi < nz; bi++) {
        double s0 = h * (double)bi / (double)nz;
        double s1 = h * (double)(bi + 1) / (double)nz;
        double rs0 = (double)s->r + k * s0;
        double rs1 = (double)s->r + k * s1;
        int apex = (cone && bi == nz - 1 && s->r2 == 0.0f);
        for (int j = 0; j < seg; j++) {
            double a0 = 2.0 * PI3 * (double)j / (double)seg;
            double a1 = 2.0 * PI3 * (double)(j + 1) / (double)seg;
            double c0 = cos(a0), s0n = sin(a0), c1 = cos(a1), s1n = sin(a1);
            V3 rd0 = v3((float)(u.x * c0 + v.x * s0n),
                         (float)(u.y * c0 + v.y * s0n),
                         (float)(u.z * c0 + v.z * s0n));
            V3 rd1 = v3((float)(u.x * c1 + v.x * s1n),
                         (float)(u.y * c1 + v.y * s1n),
                         (float)(u.z * c1 + v.z * s1n));
            /* 圆台侧面法线 (rad - R' A 归一化), 沿母线不变; 圆柱 R'=0 -> 径向 */
            V3 n0 = nm(sb(rd0, ml(A, (float)k)));
            V3 n1 = nm(sb(rd1, ml(A, (float)k)));
            V3 B0 = ad(s->c, ad(ml(A, (float)s0), ml(rd0, (float)rs0)));
            V3 B1 = ad(s->c, ad(ml(A, (float)s0), ml(rd1, (float)rs0)));
            if (apex) {
                V3 ap = ad(s->c, ml(A, (float)s1));
                V3 nap = nm(ad(n0, n1));
                put_tri(o, B0, n0, B1, n1, ap, nap);
            } else {
                V3 T0 = ad(s->c, ad(ml(A, (float)s1), ml(rd0, (float)rs1)));
                V3 T1 = ad(s->c, ad(ml(A, (float)s1), ml(rd1, (float)rs1)));
                put_tri(o, B0, n0, B1, n1, T1, n1);
                put_tri(o, B0, n0, T1, n1, T0, n0);
            }
        }
    }

    if (!s->capped) return;
    /* 底面: 外法线 -A */
    {
        V3 nb = ng(A);
        for (int j = 0; j < seg; j++) {
            double a0 = 2.0 * PI3 * (double)j / (double)seg;
            double a1 = 2.0 * PI3 * (double)(j + 1) / (double)seg;
            V3 q0 = ad(s->c, ml(v3((float)(u.x * cos(a0) + v.x * sin(a0)),
                                   (float)(u.y * cos(a0) + v.y * sin(a0)),
                                   (float)(u.z * cos(a0) + v.z * sin(a0))),
                             (float)s->r));
            V3 q1 = ad(s->c, ml(v3((float)(u.x * cos(a1) + v.x * sin(a1)),
                                   (float)(u.y * cos(a1) + v.y * sin(a1)),
                                   (float)(u.z * cos(a1) + v.z * sin(a1))),
                             (float)s->r));
            put_tri(o, s->c, nb, q1, nb, q0, nb);
        }
    }
    /* 顶面: 外法线 +A (尖端半径 0 时不存在) */
    if (rtop > 0.0) {
        V3 ct = ad(s->c, ml(A, (float)h));
        for (int j = 0; j < seg; j++) {
            double a0 = 2.0 * PI3 * (double)j / (double)seg;
            double a1 = 2.0 * PI3 * (double)(j + 1) / (double)seg;
            V3 q0 = ad(ct, ml(v3((float)(u.x * cos(a0) + v.x * sin(a0)),
                                 (float)(u.y * cos(a0) + v.y * sin(a0)),
                                 (float)(u.z * cos(a0) + v.z * sin(a0))),
                           (float)rtop));
            V3 q1 = ad(ct, ml(v3((float)(u.x * cos(a1) + v.x * sin(a1)),
                                 (float)(u.y * cos(a1) + v.y * sin(a1)),
                                 (float)(u.z * cos(a1) + v.z * sin(a1))),
                           (float)rtop));
            put_tri(o, ct, A, q0, A, q1, A);
        }
    }
}

int curved_mesh(const Curved *s, int seg, Vert3 *verts, int vcap,
                unsigned *idx, int icap, int *nv, int *ni)
{
    if (nv) *nv = 0;
    if (ni) *ni = 0;
    if (!shape_valid(s)) return -1;
    if (seg < 3) seg = 3;
    if (seg > 256) seg = 256;

    int nz = tube_bands(seg);
    int rings = mesh_bands(seg);
    int tris;
    switch (s->kind) {
    case CURV_SPHERE:
    case CURV_ELLIPSOID:
        tris = 2 * seg * (rings - 1);
        break;
    case CURV_CYLINDER:
        tris = nz * 2 * seg + (s->capped ? 2 * seg : 0);
        break;
    case CURV_CONE: {
        int top = (s->r2 > 0.0f);
        tris = (nz - 1) * 2 * seg + (top ? 2 * seg : seg);
        if (s->capped) tris += seg + (top ? seg : 0);
    } break;
    default:
        return -1;
    }
    int need = 3 * tris;
    if (nv) *nv = need;
    if (ni) *ni = need;
    if (!verts || !idx || vcap < need || icap < need) return -1;

    MeshOut o;
    o.v = verts; o.ix = idx;
    o.nv = 0; o.ni = 0;
    o.vcap = vcap; o.icap = icap;
    o.over = 0;
    o.m = &MAT3[(s->mat >= 0 && s->mat < MAT3_COUNT) ? s->mat : 0];

    if (s->kind == CURV_SPHERE || s->kind == CURV_ELLIPSOID)
        gen_ball(s, seg, rings, &o);
    else
        gen_tube(s, seg, nz, &o);

    if (o.over) return -1;
    if (nv) *nv = o.nv;
    if (ni) *ni = o.ni;
    return 0;
}

/* ---------- 追加进 Scene (不建 BVH) ---------- */
static int scene_reserve(Scene *sc, int need_tri, int need_vtx, int need_idx)
{
    if (need_tri > sc->tcap) {
        int nc = sc->tcap > 0 ? sc->tcap : 64;
        while (nc < need_tri) nc *= 2;
        Tri *p = (Tri *)realloc(sc->tri, (size_t)nc * sizeof(Tri));
        if (!p) return 0;
        sc->tri = p; sc->tcap = nc;
    }
    if (need_vtx > sc->vcap) {
        int nc = sc->vcap > 0 ? sc->vcap : 256;
        while (nc < need_vtx) nc *= 2;
        Vert3 *p = (Vert3 *)realloc(sc->vtx, (size_t)nc * sizeof(Vert3));
        if (!p) return 0;
        sc->vtx = p; sc->vcap = nc;
    }
    if (need_idx > sc->icap) {
        int nc = sc->icap > 0 ? sc->icap : 512;
        while (nc < need_idx) nc *= 2;
        unsigned *p = (unsigned *)realloc(sc->idx, (size_t)nc * sizeof(unsigned));
        if (!p) return 0;
        sc->idx = p; sc->icap = nc;
    }
    return 1;
}

int curved_append(Scene *sc, const Curved *s, int seg)
{
    if (!sc || !shape_valid(s)) return 0;
    int nv = 0, ni = 0;
    /* 空容量试算: 只为拿到顶点与索引总数 (实现会在容量检查前写好计数) */
    if (curved_mesh(s, seg, NULL, 0, NULL, 0, &nv, &ni) == 0) return 0;
    if (nv <= 0 || ni <= 0) return 0;

    if (!scene_reserve(sc, sc->ntri + ni / 3, sc->nvtx + nv, sc->nidx + ni)) return 0;

    int vbase = sc->nvtx, ibase = sc->nidx, tbase = sc->ntri;
    if (curved_mesh(s, seg, sc->vtx + vbase, sc->vcap - vbase,
                    sc->idx + ibase, sc->icap - ibase, &nv, &ni) != 0) return 0;

    for (int k = 0; k < ni; k++) sc->idx[ibase + k] += (unsigned)vbase;
    sc->nvtx += nv;
    sc->nidx += ni;

    int mat = (s->mat >= 0 && s->mat < MAT3_COUNT) ? s->mat : 0;
    int nt = ni / 3;
    for (int k = 0; k < nt; k++) {
        Tri *tr = &sc->tri[tbase + k];
        const unsigned *I = &sc->idx[ibase + k * 3];
        V3 sn = v3(0.0f, 0.0f, 0.0f);
        for (int j = 0; j < 3; j++) {
            const Vert3 *v = &sc->vtx[I[j]];
            tr->p[j * 3 + 0] = v->px;
            tr->p[j * 3 + 1] = v->py;
            tr->p[j * 3 + 2] = v->pz;
            sn = ad(sn, v3(v->nx, v->ny, v->nz));
        }
        /* 三角形法线取三个顶点解析法线的平均 (曲面平滑, 优于面法线) */
        V3 fn = nm(sn);
        tr->n[0] = fn.x; tr->n[1] = fn.y; tr->n[2] = fn.z;
        tr->mat = mat;
        tr->bld = -1;
    }
    sc->ntri += nt;
    return nt;
}
