/* tests/test_curved.c —— 解析曲面图元自检
 * 链接真实的 src3/scene.c (材质表 + 动态数组), 因此 curved_append 走生产路径。
 * 参考值均为手算 (double), 与实现逐点对照。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
/* curved.h 是冻结契约, 其注释含斜杠星号字面量会触发 -Wcomment; 局部屏蔽 */
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcomment"
#endif
#include "curved.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

static int fails, checks;

static void chk(const char *name, int ok, const char *detail)
{
    printf("[%s] %-42s %s\n", ok ? "PASS" : "FAIL", name, detail);
    checks++;
    if (!ok) fails++;
}

static Curved mk(int kind)
{
    Curved s;
    memset(&s, 0, sizeof s);
    s.kind = kind;
    s.mat = M_CONCRETE;
    return s;
}

/* ---------- xorshift32, 与场景生成器同族 ---------- */
static unsigned rng_s = 0x12345678u;
static unsigned ru(void)
{
    unsigned x = rng_s;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    rng_s = x;
    return x;
}
static float rf(void) { return (float)(ru() >> 8) * (1.0f / 16777216.0f); }
static float frange(float a, float b) { return a + (b - a) * rf(); }
static V3 rnd_dir(void)
{
    float z = frange(-1.0f, 1.0f);
    float a = frange(0.0f, 2.0f * (float)PI3);
    float s = sqrtf(fmaxf(0.0f, 1.0f - z * z));
    return v3(s * cosf(a), s * sinf(a), z);
}

/* ---------- 三角网格暴力求交 (Möller–Trumbore, double) ---------- */
static int mesh_hit(const Vert3 *v, const unsigned *ix, int ni, V3 o, V3 d,
                    float tmax, float *tout)
{
    double best = (double)tmax;
    int hit = 0;
    for (int i = 0; i + 2 < ni; i += 3) {
        const Vert3 *a = &v[ix[i]];
        const Vert3 *b = &v[ix[i + 1]];
        const Vert3 *c = &v[ix[i + 2]];
        double e1[3] = { (double)b->px - a->px, (double)b->py - a->py,
                         (double)b->pz - a->pz };
        double e2[3] = { (double)c->px - a->px, (double)c->py - a->py,
                         (double)c->pz - a->pz };
        double pv[3] = { (double)d.y * e2[2] - (double)d.z * e2[1],
                         (double)d.z * e2[0] - (double)d.x * e2[2],
                         (double)d.x * e2[1] - (double)d.y * e2[0] };
        double det = e1[0] * pv[0] + e1[1] * pv[1] + e1[2] * pv[2];
        if (fabs(det) < 1e-12) continue;
        double inv = 1.0 / det;
        double tv[3] = { (double)o.x - a->px, (double)o.y - a->py,
                         (double)o.z - a->pz };
        double u = (tv[0] * pv[0] + tv[1] * pv[1] + tv[2] * pv[2]) * inv;
        if (u < -1e-9 || u > 1.0 + 1e-9) continue;
        double qv[3] = { tv[1] * e1[2] - tv[2] * e1[1],
                         tv[2] * e1[0] - tv[0] * e1[2],
                         tv[0] * e1[1] - tv[1] * e1[0] };
        double w = ((double)d.x * qv[0] + (double)d.y * qv[1] +
                    (double)d.z * qv[2]) * inv;
        if (w < -1e-9 || u + w > 1.0 + 1e-9) continue;
        double tt = (e2[0] * qv[0] + e2[1] * qv[1] + e2[2] * qv[2]) * inv;
        if (tt <= 1e-6 || tt >= best) continue;
        best = tt;
        hit = 1;
    }
    if (hit && tout) *tout = (float)best;
    return hit;
}

/* 探测数量后按精确容量生成; 返回 1 成功 */
static int build_mesh(const Curved *s, int seg, Vert3 **vout,
                      unsigned **iout, int *nvv, int *nii)
{
    int nv = 0, ni = 0;
    if (curved_mesh(s, seg, NULL, 0, NULL, 0, &nv, &ni) != -1) return 0;
    if (nv <= 0 || ni <= 0) return 0;
    Vert3 *v = (Vert3 *)malloc((size_t)nv * sizeof(Vert3));
    unsigned *ix = (unsigned *)malloc((size_t)ni * sizeof(unsigned));
    if (!v || !ix) { free(v); free(ix); return 0; }
    if (curved_mesh(s, seg, v, nv, ix, ni, &nv, &ni) != 0) {
        free(v); free(ix);
        return 0;
    }
    *vout = v; *iout = ix; *nvv = nv; *nii = ni;
    return 1;
}

int main(void)
{
    char d[256];

    /* ================= 1. 球: 解析核对 ================= */
    {
        Curved sp = mk(CURV_SPHERE);
        sp.c = v3(0, 0, 0);
        sp.r = 2.0f;
        float t = 0; V3 n = v3(0, 0, 0);
        int ok = curved_hit(&sp, v3(0, 0, -10), v3(0, 0, 1), 1e9f, &t, &n);
        int good = ok && fabsf(t - 8.0f) < 1e-4f &&
                   fabsf(n.x) < 1e-5f && fabsf(n.y) < 1e-5f &&
                   fabsf(n.z + 1.0f) < 1e-5f;
        snprintf(d, sizeof d, "t=%.6f n=(%.4f,%.4f,%.4f)", t, n.x, n.y, n.z);
        chk("sphere 外部命中 t=8, n=-z", good, d);

        t = 0; n = v3(0, 0, 0);
        ok = curved_hit(&sp, v3(0, 0, 0), v3(0, 0, 1), 1e9f, &t, &n);
        good = ok && fabsf(t - 2.0f) < 1e-4f &&
               fabsf(n.z - 1.0f) < 1e-5f;
        snprintf(d, sizeof d, "t=%.6f n=(%.4f,%.4f,%.4f)", t, n.x, n.y, n.z);
        chk("sphere 起点在内 t=2 (出射), n=+z", good, d);

        /* tmax 上限 */
        t = 0; n = v3(0, 0, 0);
        int lim = curved_hit(&sp, v3(0, 0, -10), v3(0, 0, 1), 7.9f, &t, &n);
        chk("sphere tmax=7.9 拒绝 t=8", lim == 0, "");
    }

    /* ================= 2. 球: 掠射 / 相切 ================= */
    {
        Curved sp = mk(CURV_SPHERE);
        sp.c = v3(0, 0, 0);
        sp.r = 2.0f;
        float t = 0; V3 n = v3(0, 0, 0);

        /* 精确相切: 判别式 = 0, 允许命中或拒绝, 关键是不崩溃且结果有限 */
        int ok = curved_hit(&sp, v3(-10, 2, 0), v3(1, 0, 0), 1e9f, &t, &n);
        int good;
        if (ok)
            good = fabsf(t - 10.0f) < 1e-2f && fabsf(ln(n) - 1.0f) < 1e-4f &&
                   fabsf(n.y - 1.0f) < 1e-2f;
        else
            good = 1;                        /* 判为相切未命中也可接受 */
        snprintf(d, sizeof d, "相切: hit=%d t=%.4f |n|=%.6f", ok, t, ln(n));
        chk("sphere 相切 (disc=0) 数值稳定", good, d);

        t = 0; n = v3(0, 0, 0);
        int miss = curved_hit(&sp, v3(-10, 2.001f, 0), v3(1, 0, 0), 1e9f, &t, &n);
        chk("sphere 完全错过 y=2.001", miss == 0, "");

        t = 0; n = v3(0, 0, 0);
        int near_hit = curved_hit(&sp, v3(-10, 1.999f, 0), v3(1, 0, 0), 1e9f, &t, &n);
        good = near_hit && fabsf(n.y - 1.0f) < 1e-2f;
        snprintf(d, sizeof d, "t=%.4f n.y=%.4f", t, n.y);
        chk("sphere 近切 (y=1.999) 命中", good, d);
    }

    /* ================= 3. 椭球: 退化为球 ================= */
    {
        Curved sp = mk(CURV_SPHERE);
        sp.r = 2.0f;
        Curved el = mk(CURV_ELLIPSOID);
        el.rx = el.ry = el.rz = 2.0f;
        float dtmax = 0, dnmax = 0;
        int mism = 0, hits = 0;
        for (int i = 0; i < 200; i++) {
            V3 o = ml(rnd_dir(), frange(6.0f, 16.0f));
            V3 tgt = ml(rnd_dir(), frange(0.0f, 1.5f));
            V3 dir = nm(sb(tgt, o));
            float t1 = 0, t2 = 0;
            V3 n1 = v3(0, 0, 0), n2 = v3(0, 0, 0);
            int h1 = curved_hit(&sp, o, dir, 1e9f, &t1, &n1);
            int h2 = curved_hit(&el, o, dir, 1e9f, &t2, &n2);
            if (h1 != h2) { mism++; continue; }
            if (!h1) continue;
            hits++;
            float e = fabsf(t1 - t2);
            if (e > dtmax) dtmax = e;
            V3 dn = sb(n1, n2);
            if (fabsf(dn.x) > dnmax) dnmax = fabsf(dn.x);
            if (fabsf(dn.y) > dnmax) dnmax = fabsf(dn.y);
            if (fabsf(dn.z) > dnmax) dnmax = fabsf(dn.z);
        }
        snprintf(d, sizeof d, "%d 条命中, 失配 %d, max|dt|=%.2e max|dn|=%.2e",
                 hits, mism, dtmax, dnmax);
        chk("ellipsoid(rx=ry=rz=r) 与球逐点一致", mism == 0 && hits > 150 &&
            dtmax < 1e-4f && dnmax < 1e-4f, d);
    }

    /* ================= 4. 椭球: 法线 ∥ 梯度 ================= */
    {
        Curved el = mk(CURV_ELLIPSOID);
        el.c = v3(1, -2, 0.5f);
        el.rx = 3.0f; el.ry = 1.5f; el.rz = 2.0f;
        V3 o = v3(-12, 0.3f, 0.2f);
        V3 dir = nm(sb(v3(1, -2, 0.5f), o));
        float t = 0; V3 n = v3(0, 0, 0);
        int ok = curved_hit(&el, o, dir, 1e9f, &t, &n);
        V3 hp = ad(o, ml(dir, t));
        V3 rel = sb(hp, el.c);
        V3 g = nm(v3((rel.x) / (el.rx * el.rx), (rel.y) / (el.ry * el.ry),
                     (rel.z) / (el.rz * el.rz)));
        double f = (double)rel.x * rel.x / (el.rx * el.rx) +
                   (double)rel.y * rel.y / (el.ry * el.ry) +
                   (double)rel.z * rel.z / (el.rz * el.rz);
        int good = ok && fabsf(1.0f - dt(n, g)) < 1e-5f &&
                   fabsf(ln(n) - 1.0f) < 1e-5f && fabs(f - 1.0) < 1e-5;
        snprintf(d, sizeof d, "n·g=%.7f |n|=%.6f, 隐式值=%.7f",
                 dt(n, g), ln(n), f);
        chk("ellipsoid 法线平行于梯度", good, d);
    }

    /* ================= 5. 圆柱: 侧面 / 轴向越界 ================= */
    {
        Curved cy = mk(CURV_CYLINDER);
        cy.c = v3(0, 0, 0);
        cy.axis = v3(0, 0, 1);
        cy.r = 2.0f; cy.h = 5.0f; cy.capped = 0;
        float t = 0; V3 n = v3(0, 0, 0);
        int ok = curved_hit(&cy, v3(-10, 0, 2.5f), v3(1, 0, 0), 1e9f, &t, &n);
        int good = ok && fabsf(t - 8.0f) < 1e-4f &&
                   fabsf(n.x + 1.0f) < 1e-5f && fabsf(n.y) < 1e-5f &&
                   fabsf(n.z) < 1e-5f;
        snprintf(d, sizeof d, "t=%.6f n=(%.4f,%.4f,%.4f)", t, n.x, n.y, n.z);
        chk("cylinder 侧面命中 t=8, n=-x", good, d);

        t = 0; n = v3(0, 0, 0);
        int above = curved_hit(&cy, v3(-10, 0, 7.0f), v3(1, 0, 0), 1e9f, &t, &n);
        t = 0; n = v3(0, 0, 0);
        int below = curved_hit(&cy, v3(-10, 0, -1.0f), v3(1, 0, 0), 1e9f, &t, &n);
        snprintf(d, sizeof d, "s=7 -> %d, s=-1 -> %d", above, below);
        chk("cylinder 轴向范围外不命中", above == 0 && below == 0, d);

        /* 斜轴: 沿轴中点水平打, 法线应垂直于轴且指向外 */
        Curved cy2 = mk(CURV_CYLINDER);
        cy2.c = v3(3, 4, 0);
        cy2.axis = nm(v3(0.3f, 0.2f, 1.0f));
        cy2.r = 1.0f; cy2.h = 4.0f; cy2.capped = 1;
        V3 mid = ad(cy2.c, ml(cy2.axis, cy2.h * 0.5f));
        V3 side = nm(cr(cy2.axis, v3(0, 0, 1)));
        V3 o2 = sb(mid, ml(side, 8.0f));
        t = 0; n = v3(0, 0, 0);
        ok = curved_hit(&cy2, o2, side, 1e9f, &t, &n);
        good = ok && fabsf(t - 7.0f) < 1e-3f && fabsf(dt(n, cy2.axis)) < 1e-4f &&
               dt(n, side) < -0.9f && fabsf(ln(n) - 1.0f) < 1e-5f;
        snprintf(d, sizeof d, "t=%.5f n·axis=%.2e n·ray=%.4f", t,
                 dt(n, cy2.axis), dt(n, side));
        chk("cylinder 斜轴侧壁 t/法线", good, d);
    }

    /* ================= 6. 圆柱: 端面 / capped=0 ================= */
    {
        Curved cy = mk(CURV_CYLINDER);
        cy.c = v3(0, 0, 0);
        cy.axis = v3(0, 0, 1);
        cy.r = 2.0f; cy.h = 5.0f; cy.capped = 1;
        float t = 0; V3 n = v3(0, 0, 0);
        int ok = curved_hit(&cy, v3(0, 0, -3), v3(0, 0, 1), 1e9f, &t, &n);
        int good = ok && fabsf(t - 3.0f) < 1e-4f && fabsf(n.z + 1.0f) < 1e-5f;
        snprintf(d, sizeof d, "底面 t=%.6f n=(%.3f,%.3f,%.3f)", t, n.x, n.y, n.z);
        chk("cylinder 底面命中 t=3, n=-axis", good, d);

        t = 0; n = v3(0, 0, 0);
        ok = curved_hit(&cy, v3(0, 0, 10), v3(0, 0, -1), 1e9f, &t, &n);
        good = ok && fabsf(t - 5.0f) < 1e-4f && fabsf(n.z - 1.0f) < 1e-5f;
        snprintf(d, sizeof d, "顶面 t=%.6f n.z=%.4f", t, n.z);
        chk("cylinder 顶面命中 t=5, n=+axis", good, d);

        cy.capped = 0;
        t = 0; n = v3(0, 0, 0);
        int open = curved_hit(&cy, v3(0, 0, -3), v3(0, 0, 1), 1e9f, &t, &n);
        chk("cylinder capped=0 时不命中端面", open == 0, "");
    }

    /* ================= 7. 圆台: r2=r 退化为圆柱 ================= */
    {
        Curved cy = mk(CURV_CYLINDER);
        cy.c = v3(-1, 2, 0);
        cy.axis = nm(v3(0.2f, -0.1f, 1.0f));
        cy.r = 1.5f; cy.h = 3.0f; cy.capped = 1;
        Curved cn = mk(CURV_CONE);
        cn.c = cy.c; cn.axis = cy.axis;
        cn.r = 1.5f; cn.r2 = 1.5f; cn.h = 3.0f; cn.capped = 1;
        float dtmax = 0, dnmax = 0;
        int mism = 0, hits = 0;
        V3 ref = ad(cn.c, ml(nm(cn.axis), cn.h * 0.5f));
        for (int i = 0; i < 200; i++) {
            V3 o = ad(ref, ml(rnd_dir(), frange(5.0f, 12.0f)));
            V3 dir = nm(sb(ad(ref, ml(rnd_dir(), 0.4f)), o));
            float t1 = 0, t2 = 0;
            V3 n1 = v3(0, 0, 0), n2 = v3(0, 0, 0);
            int h1 = curved_hit(&cy, o, dir, 1e9f, &t1, &n1);
            int h2 = curved_hit(&cn, o, dir, 1e9f, &t2, &n2);
            if (h1 != h2) { mism++; continue; }
            if (!h1) continue;
            hits++;
            if (fabsf(t1 - t2) > dtmax) dtmax = fabsf(t1 - t2);
            V3 dn = sb(n1, n2);
            if (fabsf(dn.x) > dnmax) dnmax = fabsf(dn.x);
            if (fabsf(dn.y) > dnmax) dnmax = fabsf(dn.y);
            if (fabsf(dn.z) > dnmax) dnmax = fabsf(dn.z);
        }
        snprintf(d, sizeof d, "%d 条命中, 失配 %d, max|dt|=%.2e max|dn|=%.2e",
                 hits, mism, dtmax, dnmax);
        chk("cone(r2=r) 退化为圆柱一致", mism == 0 && hits > 150 &&
            dtmax < 1e-4f && dnmax < 1e-4f, d);
    }

    /* ================= 8. 圆台: r2=0 圆锥解析 ================= */
    {
        Curved cn = mk(CURV_CONE);
        cn.c = v3(0, 0, 0);
        cn.axis = v3(0, 0, 1);
        cn.r = 2.0f; cn.r2 = 0.0f; cn.h = 4.0f; cn.capped = 0;
        /* s=1 处半径 R=1.5; 射线 (-10,0,1)+x 命中 x=-1.5, t=8.5 */
        float t = 0; V3 n = v3(0, 0, 0);
        int ok = curved_hit(&cn, v3(-10, 0, 1), v3(1, 0, 0), 1e9f, &t, &n);
        float ex = -0.89442719f, ez = 0.44721360f;
        int good = ok && fabsf(t - 8.5f) < 1e-4f &&
                   fabsf(n.x - ex) < 1e-5f && fabsf(n.y) < 1e-5f &&
                   fabsf(n.z - ez) < 1e-5f;
        snprintf(d, sizeof d, "t=%.6f n=(%.5f,%.5f,%.5f) 期望 (%.5f,0,%.5f)",
                 t, n.x, n.y, n.z, ex, ez);
        chk("cone(r2=0) 侧壁 t=8.5, 斜法线", good, d);

        /* 锥顶之上水平射线不命中 (s>h) */
        t = 0; n = v3(0, 0, 0);
        int above = curved_hit(&cn, v3(-10, 0, 4.5f), v3(1, 0, 0), 1e9f, &t, &n);
        chk("cone 锥顶之上不命中", above == 0, "");

        /* capped 时沿轴从下方打: 命中底面 t=3, n=-axis */
        cn.capped = 1;
        t = 0; n = v3(0, 0, 0);
        ok = curved_hit(&cn, v3(0, 0, -3), v3(0, 0, 1), 1e9f, &t, &n);
        good = ok && fabsf(t - 3.0f) < 1e-4f && fabsf(n.z + 1.0f) < 1e-5f;
        snprintf(d, sizeof d, "底面 t=%.6f n.z=%.4f", t, n.z);
        chk("cone capped 底面命中 t=3", good, d);
    }

    /* ================= 9. 法线单位性 + 朝外 (随机 1000) ================= */
    {
        Curved sp = mk(CURV_SPHERE);
        sp.c = v3(0, 0, 0); sp.r = 2.0f;
        Curved el = mk(CURV_ELLIPSOID);
        el.c = v3(0, 0, 0); el.rx = 3.0f; el.ry = 1.5f; el.rz = 2.0f;
        Curved cy = mk(CURV_CYLINDER);
        cy.c = v3(0, 0, 0); cy.axis = nm(v3(0.3f, 0.2f, 1.0f));
        cy.r = 1.5f; cy.h = 4.0f; cy.capped = 1;
        Curved cn = mk(CURV_CONE);
        cn.c = v3(0, 0, 0); cn.axis = nm(v3(-0.2f, 0.1f, 1.0f));
        cn.r = 2.0f; cn.r2 = 0.5f; cn.h = 3.0f; cn.capped = 1;
        const Curved *arr[4] = { &sp, &el, &cy, &cn };
        V3 ref[4];
        ref[0] = sp.c;
        ref[1] = el.c;
        ref[2] = ad(cy.c, ml(nm(cy.axis), cy.h * 0.5f));
        ref[3] = ad(cn.c, ml(nm(cn.axis), cn.h * 0.5f));

        float emax = 0, dotmin = 1e9f;
        int hits = 0, bad = 0;
        for (int i = 0; i < 1000; i++) {
            const Curved *s = arr[i & 3];
            V3 r = ref[i & 3];
            V3 o = ad(r, ml(rnd_dir(), frange(5.0f, 20.0f)));
            V3 dir = nm(sb(ad(r, ml(rnd_dir(), 0.5f)), o));
            float t = 0; V3 n = v3(0, 0, 0);
            if (!curved_hit(s, o, dir, 1e9f, &t, &n)) continue;
            hits++;
            float e = fabsf(ln(n) - 1.0f);
            if (e > emax) emax = e;
            V3 hp = ad(o, ml(dir, t));
            float dd = dt(n, sb(hp, r));
            if (dd < dotmin) dotmin = dd;
            if (e > 1e-5f || dd <= 0.0f) bad++;
        }
        snprintf(d, sizeof d, "%d 命中, 越界 %d, max||n|-1|=%.2e, min n·(h-ref)=%.3f",
                 hits, bad, emax, dotmin);
        chk("法线单位且朝外 (随机 1000)", hits == 1000 && bad == 0, d);
    }

    /* ================= 10. 解析 vs 细分收敛 ================= */
    {
        Curved sp = mk(CURV_SPHERE);
        sp.c = v3(0, 0, 0);
        sp.r = 2.0f;
        const int segs[4] = { 8, 16, 32, 64 };
        float err[4] = { 0, 0, 0, 0 };
        int allhit = 1;
        V3 rays_o[6], rays_d[6];
        for (int i = 0; i < 6; i++) {
            rays_o[i] = v3(-10.0f, frange(-1.4f, 1.4f), frange(-1.4f, 1.4f));
            rays_d[i] = nm(sb(v3(frange(-0.4f, 0.4f), frange(-0.4f, 0.4f),
                                frange(-0.4f, 0.4f)), rays_o[i]));
        }
        for (int si = 0; si < 4; si++) {
            Vert3 *v = NULL;
            unsigned *ix = NULL;
            int nv = 0, ni = 0;
            if (!build_mesh(&sp, segs[si], &v, &ix, &nv, &ni)) {
                allhit = 0;
                continue;
            }
            for (int i = 0; i < 6; i++) {
                float ta = 0, tm = 0;
                if (!curved_hit(&sp, rays_o[i], rays_d[i], 1e9f, &ta, NULL)) {
                    allhit = 0;
                    continue;
                }
                if (!mesh_hit(v, ix, ni, rays_o[i], rays_d[i], 1e9f, &tm)) {
                    allhit = 0;
                    continue;
                }
                float e = fabsf(tm - ta) / ta;
                if (e > err[si]) err[si] = e;
            }
            free(v);
            free(ix);
        }
        snprintf(d, sizeof d, "max rel err: seg8=%.3f%% seg16=%.3f%% seg32=%.3f%% seg64=%.3f%%",
                 err[0] * 100.0f, err[1] * 100.0f, err[2] * 100.0f, err[3] * 100.0f);
        chk("解析 vs 细分收敛 (seg64 < 2%)",
            allhit && err[3] < 0.02f && err[3] < err[2] && err[2] < err[1] &&
            err[1] < err[0] + 1e-6f, d);

        /* 柱面同样验证一次 */
        Curved cy = mk(CURV_CYLINDER);
        cy.c = v3(0, 0, 0);
        cy.axis = v3(0, 0, 1);
        cy.r = 1.5f; cy.h = 4.0f; cy.capped = 1;
        float ce = 0;
        Vert3 *v = NULL;
        unsigned *ix = NULL;
        int nv = 0, ni = 0;
        int okb = build_mesh(&cy, 64, &v, &ix, &nv, &ni);
        if (okb) {
            for (int i = 0; i < 6; i++) {
                V3 o = v3(-9.0f, frange(-0.5f, 0.5f), frange(0.3f, 3.7f));
                V3 dir = nm(sb(v3(frange(-0.4f, 0.4f), frange(-0.4f, 0.4f),
                                  frange(0.3f, 3.7f)), o));
                float ta = 0, tm = 0;
                if (curved_hit(&cy, o, dir, 1e9f, &ta, NULL) &&
                    mesh_hit(v, ix, ni, o, dir, 1e9f, &tm)) {
                    float e = fabsf(tm - ta) / ta;
                    if (e > ce) ce = e;
                }
            }
        }
        free(v);
        free(ix);
        snprintf(d, sizeof d, "seg64 max rel err=%.3f%%", ce * 100.0f);
        chk("cylinder 解析 vs 细分 (seg64 < 2%)", okb && ce < 0.02f, d);
    }

    /* ================= 11. 网格法线 / 绕序 ================= */
    {
        Curved sh[4];
        sh[0] = mk(CURV_SPHERE);
        sh[0].c = v3(0.5f, -0.5f, 1.0f); sh[0].r = 2.0f;
        sh[1] = mk(CURV_ELLIPSOID);
        sh[1].c = v3(0, 0, 0); sh[1].rx = 2.0f; sh[1].ry = 1.2f; sh[1].rz = 1.6f;
        sh[2] = mk(CURV_CYLINDER);
        sh[2].c = v3(0, 0, 0); sh[2].axis = nm(v3(0.2f, 0.1f, 1.0f));
        sh[2].r = 1.2f; sh[2].h = 3.0f; sh[2].capped = 1;
        sh[3] = mk(CURV_CONE);
        sh[3].c = v3(0, 0, 0); sh[3].axis = v3(0, 0, 1);
        sh[3].r = 1.5f; sh[3].r2 = 0.4f; sh[3].h = 2.5f; sh[3].capped = 1;

        float nmax = 0, wmin = 1e9f;
        int badn = 0, nverts = 0;
        for (int k = 0; k < 4; k++) {
            Vert3 *v = NULL;
            unsigned *ix = NULL;
            int nv = 0, ni = 0;
            if (!build_mesh(&sh[k], 16, &v, &ix, &nv, &ni)) {
                badn++;
                continue;
            }
            nverts += nv;
            for (int i = 0; i < nv; i++) {
                float e = fabsf(ln(v3(v[i].nx, v[i].ny, v[i].nz)) - 1.0f);
                if (e > nmax) nmax = e;
                if (e > 1e-5f) badn++;
            }
            for (int i = 0; i + 2 < ni; i += 3) {
                const Vert3 *a = &v[ix[i]];
                const Vert3 *b = &v[ix[i + 1]];
                const Vert3 *c = &v[ix[i + 2]];
                V3 e1 = v3((float)((double)b->px - a->px),
                           (float)((double)b->py - a->py),
                           (float)((double)b->pz - a->pz));
                V3 e2 = v3((float)((double)c->px - a->px),
                           (float)((double)c->py - a->py),
                           (float)((double)c->pz - a->pz));
                V3 fn = cr(e1, e2);
                V3 na = ad(ad(v3(a->nx, a->ny, a->nz), v3(b->nx, b->ny, b->nz)),
                           v3(c->nx, c->ny, c->nz));
                double w = (double)dt(fn, na);
                if (w <= 0.0) badn++;
                if ((float)w < wmin) wmin = (float)w;
            }
            free(v);
            free(ix);
        }
        snprintf(d, sizeof d, "%d 顶点, 异常 %d, max||n|-1|=%.2e, min 绕序点积=%.3e",
                 nverts, badn, nmax, wmin);
        chk("网格解析法线 + 外部看 CCW", badn == 0 && nverts > 0, d);

        /* 球面顶点法线必须精确 = normalize(p-c) */
        Vert3 *v = NULL;
        unsigned *ix = NULL;
        int nv = 0, ni = 0;
        float fmax = 0;
        if (build_mesh(&sh[0], 24, &v, &ix, &nv, &ni)) {
            for (int i = 0; i < nv; i++) {
                V3 p = v3(v[i].px, v[i].py, v[i].pz);
                V3 g = nm(sb(p, sh[0].c));
                V3 nn = v3(v[i].nx, v[i].ny, v[i].nz);
                V3 e = sb(nn, g);
                float m = fmaxf(fabsf(e.x), fmaxf(fabsf(e.y), fabsf(e.z)));
                if (m > fmax) fmax = m;
            }
        }
        free(v);
        free(ix);
        snprintf(d, sizeof d, "max|n - normalize(p-c)| = %.2e", fmax);
        chk("sphere 网格法线 = 解析球面法线", fmax < 1e-5f, d);
    }

    /* ================= 12. curved_inside ================= */
    {
        Curved sp = mk(CURV_SPHERE);
        sp.r = 2.0f;
        Curved el = mk(CURV_ELLIPSOID);
        el.rx = 3.0f; el.ry = 1.5f; el.rz = 2.0f;
        Curved cy = mk(CURV_CYLINDER);
        cy.axis = v3(0, 0, 1); cy.r = 2.0f; cy.h = 5.0f;
        Curved cn = mk(CURV_CONE);
        cn.axis = v3(0, 0, 1); cn.r = 2.0f; cn.r2 = 0.0f; cn.h = 4.0f;
        int good = 1;
        good &= curved_inside(&sp, v3(0, 0, 1.9f)) == 1;
        good &= curved_inside(&sp, v3(0, 0, 2.1f)) == 0;
        good &= curved_inside(&sp, v3(2.0f, 0, 0)) == 0;      /* 严格内部 */
        good &= curved_inside(&el, v3(2.9f, 0, 0)) == 1;
        good &= curved_inside(&el, v3(3.1f, 0, 0)) == 0;
        good &= curved_inside(&el, v3(0, 0, -1.9f)) == 1;
        good &= curved_inside(&cy, v3(1.5f, 0, 2.5f)) == 1;
        good &= curved_inside(&cy, v3(3.0f, 0, 2.5f)) == 0;
        good &= curved_inside(&cy, v3(0, 0, 5.5f)) == 0;
        good &= curved_inside(&cy, v3(0, 0, -0.5f)) == 0;
        good &= curved_inside(&cy, v3(0, 0, 0)) == 0;          /* 底面边界 */
        good &= curved_inside(&cn, v3(1.4f, 0, 1.0f)) == 1;   /* R(1)=1.5 */
        good &= curved_inside(&cn, v3(1.6f, 0, 1.0f)) == 0;
        good &= curved_inside(&cn, v3(0, 0, 4.1f)) == 0;
        snprintf(d, sizeof d, "球/椭球/柱/锥 内外 14 点");
        chk("curved_inside 严格内外判定", good, d);
    }

    /* ================= 13. curved_area ================= */
    {
        Curved sp = mk(CURV_SPHERE);
        sp.r = 2.0f;
        float a1 = curved_area(&sp);
        float ref1 = 4.0f * (float)PI3 * 4.0f;

        Curved el = mk(CURV_ELLIPSOID);
        el.rx = el.ry = el.rz = 2.0f;
        float a2 = curved_area(&el);

        Curved cy = mk(CURV_CYLINDER);
        cy.axis = v3(0, 0, 1); cy.r = 2.0f; cy.h = 5.0f; cy.capped = 0;
        float a3 = curved_area(&cy);
        float ref3 = 2.0f * (float)PI3 * 2.0f * 5.0f;
        cy.capped = 1;
        float a4 = curved_area(&cy);
        float ref4 = ref3 + 2.0f * (float)PI3 * 4.0f;

        Curved cn = mk(CURV_CONE);
        cn.axis = v3(0, 0, 1); cn.r = 2.0f; cn.r2 = 0.0f; cn.h = 4.0f;
        cn.capped = 0;
        float a5 = curved_area(&cn);
        float ref5 = (float)PI3 * 2.0f * sqrtf(16.0f + 4.0f);
        cn.capped = 1;
        float a6 = curved_area(&cn);
        float ref6 = ref5 + (float)PI3 * 4.0f;

        int good = fabsf(a1 - ref1) < 1e-3f && fabsf(a2 - ref1) < 1e-2f &&
                   fabsf(a3 - ref3) < 1e-3f && fabsf(a4 - ref4) < 1e-3f &&
                   fabsf(a5 - ref5) < 1e-3f && fabsf(a6 - ref6) < 1e-3f;
        snprintf(d, sizeof d, "球 %.3f/%.3f 椭球 %.3f 柱 %.3f/%.3f 锥 %.3f/%.3f",
                 a1, ref1, a2, a3, ref3, a5, ref5);
        chk("curved_area 解析值", good, d);
    }

    /* ================= 14. curved_append ================= */
    {
        Scene sc;
        scene_init(&sc, 100.0f);
        Curved sp = mk(CURV_SPHERE);
        sp.c = v3(10, 10, 5); sp.r = 2.0f; sp.mat = M_GLASS;
        Curved cy = mk(CURV_CYLINDER);
        cy.c = v3(30, 30, 0); cy.axis = v3(0, 0, 1);
        cy.r = 1.5f; cy.h = 6.0f; cy.capped = 1; cy.mat = M_METAL;
        Curved cn = mk(CURV_CONE);
        cn.c = v3(50, 50, 0); cn.axis = v3(0, 0, 1);
        cn.r = 2.0f; cn.r2 = 0.5f; cn.h = 4.0f; cn.capped = 1; cn.mat = M_BRICK;

        int a1 = curved_append(&sc, &sp, 16);
        int a2 = curved_append(&sc, &cy, 16);
        int a3 = curved_append(&sc, &cn, 16);
        int good = a1 > 0 && a2 > 0 && a3 > 0 &&
                   sc.ntri == a1 + a2 + a3 &&
                   sc.nidx == sc.ntri * 3 &&
                   sc.nvtx == sc.nidx &&               /* 本实现每三角形 3 顶点 */
                   sc.vcap >= sc.nvtx && sc.icap >= sc.nidx &&
                   sc.tcap >= sc.ntri;
        unsigned imax = 0;
        int badmat = 0, badbld = 0;
        for (int i = 0; i < sc.nidx; i++) if (sc.idx[i] > imax) imax = sc.idx[i];
        if (sc.nidx > 0 && imax >= (unsigned)sc.nvtx) good = 0;
        for (int i = 0; i < sc.ntri; i++) {
            if (sc.tri[i].mat < 0 || sc.tri[i].mat >= MAT3_COUNT) badmat++;
            if (sc.tri[i].bld != -1) badbld++;
        }
        good = good && badmat == 0 && badbld == 0;
        /* 不构建 BVH */
        good = good && sc.nbvh == 0 && sc.bvh_root == -1;
        snprintf(d, sizeof d, "追加 %d/%d/%d 三角形, ntri=%d nvtx=%d nidx=%d, idx<%.0f",
                 a1, a2, a3, sc.ntri, sc.nvtx, sc.nidx, (double)(imax + 1));
        chk("curved_append 计数/索引/材质/无 BVH", good, d);

        /* 追加的三角形可被 scene_hit 暴力路径直接命中 (bvh_root=-1) */
        float th = 0; int tri = -1; V3 nh = v3(0, 0, 0);
        int hit = scene_hit(&sc, v3(10, 10, 0), v3(0, 0, 1), 1e9f, -1,
                            &th, &tri, &nh);
        /* Tri.n 是三角形三顶点解析法线的平均 (球顶极点带在 seg=16 时与
         * 精确法线差 ~15°, 属细分固有误差), 这里只要求 t 准、法线朝外且单位 */
        int ok2 = hit && fabsf(th - 3.0f) < 0.02f && fabsf(ln(nh) - 1.0f) < 1e-5f &&
                  dt(nh, v3(0, 0, 1)) < -0.9f;
        snprintf(d, sizeof d, "t=%.4f n=(%.3f,%.3f,%.3f)", th, nh.x, nh.y, nh.z);
        chk("append 后 scene_hit 命中球面 t=3", ok2, d);

        /* 三角形 Tri.n 随 seg 增大收敛到精确法线 -z */
        Scene sc2;
        scene_init(&sc2, 100.0f);
        Curved sp2 = sp;
        curved_append(&sc2, &sp2, 128);
        V3 n2 = v3(0, 0, 0);
        float t2 = 0;
        int hit2 = scene_hit(&sc2, v3(10, 10, 0), v3(0, 0, 1), 1e9f, -1,
                             &t2, &tri, &n2);
        int ok3 = hit2 && fabsf(t2 - 3.0f) < 0.005f && n2.z < -0.995f &&
                  fabsf(ln(n2) - 1.0f) < 1e-5f;
        snprintf(d, sizeof d, "t=%.4f n.z=%.5f (seg=128)", t2, n2.z);
        chk("seg=128 时 Tri.n 收敛到 -z", ok3, d);
        scene_free(&sc2);
        scene_free(&sc);
    }

    /* ================= 15. 退化参数 ================= */
    {
        Curved bad[6];
        for (int i = 0; i < 6; i++) bad[i] = mk(CURV_SPHERE);
        bad[0].r = 0.0f;                                  /* 球 r=0 */
        bad[1] = mk(CURV_ELLIPSOID); bad[1].rx = 0; bad[1].ry = 1; bad[1].rz = 1;
        bad[2] = mk(CURV_CYLINDER);
        bad[2].axis = v3(0, 0, 1); bad[2].r = 1; bad[2].h = 0;      /* h=0 */
        bad[3] = mk(CURV_CYLINDER);
        bad[3].axis = v3(0, 0, 0); bad[3].r = 1; bad[3].h = 2;      /* 零轴 */
        bad[4] = mk(CURV_CONE);
        bad[4].axis = v3(0, 0, 1); bad[4].r = 1; bad[4].r2 = -1; bad[4].h = 2;
        bad[5] = mk(CURV_CONE);
        bad[5].axis = v3(0, 0, 0); bad[5].r = 0; bad[5].r2 = 0; bad[5].h = 0;

        int badcount = 0;
        for (int i = 0; i < 6; i++) {
            float t = 0; V3 n = v3(0, 0, 0);
            if (curved_hit(&bad[i], v3(-10, 0, 0), v3(1, 0, 0), 1e9f, &t, &n)) badcount++;
            if (curved_hit(&bad[i], v3(0, 0, 0), v3(0, 0, 1), 1e9f, &t, &n)) badcount++;
            if (curved_inside(&bad[i], v3(0, 0, 0))) badcount++;
            if (curved_area(&bad[i]) != 0.0f) badcount++;
            if (curved_mesh(&bad[i], 8, NULL, 0, NULL, 0, NULL, NULL) != -1) badcount++;
        }
        snprintf(d, sizeof d, "6 组退化参数, %d 处异常", badcount);
        chk("退化参数全部安全返回 0/-1", badcount == 0, d);
    }

    /* ================= 16. 容量不足: 返回 -1 且不越界写 ================= */
    {
        Curved sp = mk(CURV_SPHERE);
        sp.r = 2.0f;
        int nv = 0, ni = 0;
        curved_mesh(&sp, 8, NULL, 0, NULL, 0, &nv, &ni);
        int good = nv > 0 && ni > 0 && ni == 3 * nv / 3 && ni == nv;
        Vert3 *v = (Vert3 *)malloc((size_t)nv * sizeof(Vert3));
        unsigned *ix = (unsigned *)malloc((size_t)ni * sizeof(unsigned));
        int untouched = 1;
        if (v && ix) {
            memset(v, 0xA5, (size_t)nv * sizeof(Vert3));
            memset(ix, 0xA5, (size_t)ni * sizeof(unsigned));
            int rc = curved_mesh(&sp, 8, v, nv - 1, ix, ni - 1, &nv, &ni);
            if (rc != -1) untouched = 0;
            const unsigned char *pb = (const unsigned char *)v;
            for (size_t i = 0; i < (size_t)nv * sizeof(Vert3); i++)
                if (pb[i] != 0xA5) { untouched = 0; break; }
            const unsigned char *pi = (const unsigned char *)ix;
            for (size_t i = 0; i < (size_t)ni * sizeof(unsigned); i++)
                if (pi[i] != 0xA5) { untouched = 0; break; }
        }
        free(v);
        free(ix);
        snprintf(d, sizeof d, "需要 nv=ni=%d, 少给 1 时未写任何字节", nv);
        chk("curved_mesh 容量不足 -1 且不越界", good && untouched, d);
    }

    printf("\n%d/%d checks passed, %d failed\n", checks - fails, checks, fails);
    return fails ? 1 : 0;
}