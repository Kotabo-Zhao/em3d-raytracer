#include "engine.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#define EPS_T   1e-6
#define MAXNODE 4000000LL

typedef struct {
    V2 a, b, e, n;
    double len;
    int mat;
    C2 ec;          /* 复相对介电常数 */
    double thick;
} WGeom;

/* 接收点空间哈希 (CSR) */
typedef struct {
    int nx, ny;
    double cs, inv;
    int *off, *idx;
} RxHash;

struct Sim {
    const World *wd;
    RtConfig cfg;
    RxSet rx;
    VizBuf viz;
    RtStats st;
    WGeom *wg;
    int nwg;
    RxHash h;
    double lambda, k0, dphi, sf_k;
    C2 *sumE;
    double *sumP;
    int cur_ray;
    int viz_n;
    long long nodes;
    volatile LONG *cancel;
    int viz_on;
};

/* ---------------- 接收点 ---------------- */
static void rx_alloc(RxSet *r, int n) {
    if (n > r->cap) {
        free(r->pt); free(r->pl); free(r->dist); free(r->prx); free(r->nray);
        r->cap = n;
        r->pt   = (V2 *)malloc((size_t)n * sizeof(V2));
        r->pl   = (double *)malloc((size_t)n * sizeof(double));
        r->dist = (double *)malloc((size_t)n * sizeof(double));
        r->prx  = (double *)malloc((size_t)n * sizeof(double));
        r->nray = (int *)malloc((size_t)n * sizeof(int));
    }
    r->n = n;
}

void sim_set_rx_route(Sim *s, V2 a, V2 b, int ns) {
    if (ns < 2) ns = 2;
    rx_alloc(&s->rx, ns);
    for (int i = 0; i < ns; i++)
        s->rx.pt[i] = vlerp(a, b, (double)i / (double)(ns - 1));
}

void sim_set_rx_grid(Sim *s, int res) {
    if (res < 8) res = 8;
    if (res > 220) res = 220;
    rx_alloc(&s->rx, res * res);
    int k = 0;
    for (int j = 0; j < res; j++)
        for (int i = 0; i < res; i++)
            s->rx.pt[k++] = v2((i + 0.5) * s->wd->w / res, (j + 0.5) * s->wd->h / res);
}

RxSet *sim_rx(Sim *s) { return &s->rx; }
VizBuf *sim_viz(Sim *s) { return &s->viz; }
const RtStats *sim_stats(Sim *s) { return &s->st; }

double sim_fspl(const Sim *s, double d) {
    if (d < 0.05) d = 0.05;
    double base = 20.0 * log10(4.0 * RT_PI / s->lambda);
    return s->cfg.spread3d ? base + 20.0 * log10(d) : base + 10.0 * log10(d);
}

/* ---------------- 哈希 ---------------- */
static void hash_build(Sim *s) {
    RxHash *h = &s->h;
    free(h->off); free(h->idx);
    h->cs = s->wd->w / 60.0;
    if (h->cs < 1.0) h->cs = 1.0;
    h->inv = 1.0 / h->cs;
    h->nx = (int)(s->wd->w * h->inv) + 1;
    h->ny = (int)(s->wd->h * h->inv) + 1;
    int nc = h->nx * h->ny;
    h->off = (int *)calloc((size_t)nc + 1, sizeof(int));
    h->idx = (int *)malloc((size_t)(s->rx.n ? s->rx.n : 1) * sizeof(int));
    for (int i = 0; i < s->rx.n; i++) {
        int cx = (int)(s->rx.pt[i].x * h->inv);
        int cy = (int)(s->rx.pt[i].y * h->inv);
        if (cx < 0) cx = 0;
        if (cx >= h->nx) cx = h->nx - 1;
        if (cy < 0) cy = 0;
        if (cy >= h->ny) cy = h->ny - 1;
        h->off[cy * h->nx + cx + 1]++;
    }
    for (int i = 0; i < nc; i++) h->off[i + 1] += h->off[i];
    int *cur = (int *)malloc((size_t)nc * sizeof(int));
    memcpy(cur, h->off, (size_t)nc * sizeof(int));
    for (int i = 0; i < s->rx.n; i++) {
        int cx = (int)(s->rx.pt[i].x * h->inv);
        int cy = (int)(s->rx.pt[i].y * h->inv);
        if (cx < 0) cx = 0;
        if (cx >= h->nx) cx = h->nx - 1;
        if (cy < 0) cy = 0;
        if (cy >= h->ny) cy = h->ny - 1;
        h->idx[cur[cy * h->nx + cx]++] = i;
    }
    free(cur);
}

/* ---------------- 创建 / 销毁 ---------------- */
Sim *sim_create(const World *wd, const RtConfig *cfg) {
    Sim *s = (Sim *)calloc(1, sizeof(Sim));
    s->wd = wd;
    s->cfg = *cfg;
    s->viz.cap = 300000;
    s->viz.seg = (VizSeg *)malloc((size_t)s->viz.cap * sizeof(VizSeg));
    s->viz.nseg = 0;
    s->viz_on = 1;

    double f = cfg->freq_ghz * 1e9;
    s->lambda = RT_C0 / f;
    s->k0 = 2.0 * RT_PI / s->lambda;
    s->dphi = 2.0 * RT_PI / (double)cfg->nrays;
    s->sf_k = (s->lambda / (4.0 * RT_PI)) * (s->lambda / (4.0 * RT_PI));

    double omega = 2.0 * RT_PI * f;
    s->nwg = wd->nwall;
    s->wg = (WGeom *)malloc((size_t)(s->nwg ? s->nwg : 1) * sizeof(WGeom));
    for (int i = 0; i < s->nwg; i++) {
        WGeom *g = &s->wg[i];
        const Wall *w = &wd->wall[i];
        g->a = w->a; g->b = w->b;
        g->e = vsub(w->b, w->a);
        g->len = vlen(g->e);
        g->n = vnorm(vperp(g->e));
        g->mat = w->mat;
        const Material *m = &MATERIALS[w->mat];
        g->ec = c2(m->er, -m->sigma / (omega * RT_EPS0));
        g->thick = m->thickness;
    }
    s->sumE = NULL; s->sumP = NULL;
    return s;
}

void sim_destroy(Sim *s) {
    if (!s) return;
    free(s->rx.pt); free(s->rx.pl); free(s->rx.dist); free(s->rx.prx); free(s->rx.nray);
    free(s->viz.seg); free(s->wg);
    free(s->h.off); free(s->h.idx);
    free(s->sumE); free(s->sumP);
    free(s);
}

/* ---------------- Fresnel ---------------- */
/* 半空间反射系数 */
static C2 fresnel_gamma(const WGeom *g, double cos_i, int pol) {
    double sin2 = 1.0 - cos_i * cos_i;
    if (sin2 < 0.0) sin2 = 0.0;
    C2 q = csqrtv(csub(g->ec, c2(sin2, 0.0)));
    C2 ci = c2(cos_i, 0.0);
    if (pol == 0) {                       /* TE: E 垂直入射面 */
        return cdiv(csub(ci, q), cadd(ci, q));
    } else {                              /* TM */
        C2 ec_ci = cmul(g->ec, ci);
        return cdiv(csub(ec_ci, q), cadd(ec_ci, q));
    }
}

/* 有限厚度介质板透射系数 (含内部多次反射) */
static C2 slab_transmit(const WGeom *g, double cos_i, int pol, double k0) {
    double sin2 = 1.0 - cos_i * cos_i;
    if (sin2 < 0.0) sin2 = 0.0;
    C2 q = csqrtv(csub(g->ec, c2(sin2, 0.0)));
    C2 ci = c2(cos_i, 0.0);
    C2 gam;
    if (pol == 0) gam = cdiv(csub(ci, q), cadd(ci, q));
    else { C2 e = cmul(g->ec, ci); gam = cdiv(csub(e, q), cadd(e, q)); }

    C2 kz = cscale(q, k0);
    /* exp(-j * kz * t) */
    C2 ph = cexpv(c2(kz.im * g->thick, -kz.re * g->thick));
    C2 g2 = cmul(gam, gam);
    C2 num = cmul(csub(c2(1, 0), g2), ph);
    C2 den = csub(c2(1, 0), cmul(g2, cmul(ph, ph)));
    return cdiv(num, den);
}

/* ---------------- 射线求交 ---------------- */
static int nearest_hit(Sim *s, V2 p, V2 d, int skip, double *t_out, int *idx_out) {
    double best = 1e30;
    int bi = -1;
    for (int i = 0; i < s->nwg; i++) {
        if (i == skip) continue;
        const WGeom *g = &s->wg[i];
        double den = vcrs(d, g->e);
        if (fabs(den) < 1e-12) continue;
        V2 ap = vsub(g->a, p);
        double t = vcrs(ap, g->e) / den;
        if (t <= EPS_T || t >= best) continue;
        double u = vcrs(ap, d) / den;
        if (u < -1e-9 || u > 1.0 + 1e-9) continue;
        best = t; bi = i;
    }
    if (bi < 0) return 0;
    *t_out = best; *idx_out = bi;
    return 1;
}

/* 射线离开矩形世界的距离 */
static double exit_dist(const World *wd, V2 p, V2 d) {
    double t = 1e30;
    if (d.x > 1e-12)  { double v = (wd->w - p.x) / d.x; if (v > 0 && v < t) t = v; }
    if (d.x < -1e-12) { double v = (0.0 - p.x) / d.x;    if (v > 0 && v < t) t = v; }
    if (d.y > 1e-12)  { double v = (wd->h - p.y) / d.y; if (v > 0 && v < t) t = v; }
    if (d.y < -1e-12) { double v = (0.0 - p.y) / d.y;    if (v > 0 && v < t) t = v; }
    if (t > 1e29) t = 2.0 * (wd->w + wd->h);
    return t;
}

/* ---------------- 接收判定 ---------------- */
static void deposit(Sim *s, V2 a, V2 b, double L0, C2 amp, int depth) {
    double seglen = vlen(vsub(b, a));
    if (seglen < 1e-9) return;

    if (s->viz_on && s->viz_n < s->viz.cap) {
        VizSeg *v = &s->viz.seg[s->viz_n];
        v->ax = (float)a.x; v->ay = (float)a.y;
        v->bx = (float)b.x; v->by = (float)b.y;
        double m = cabsv(amp);
        v->db = (float)(20.0 * log10(m > 1e-12 ? m : 1e-12));
        v->depth = (unsigned char)(depth > 255 ? 255 : depth);
        s->viz_n++;
        InterlockedExchange(&s->viz.nseg, s->viz_n);
    }

    V2 d = vmul(vsub(b, a), 1.0 / seglen);
    double Lend = L0 + seglen;
    double rmax = s->cfg.capture * Lend * s->dphi;
    if (rmax < 1e-9) rmax = 1e-9;

    double xlo = (a.x < b.x ? a.x : b.x) - rmax;
    double xhi = (a.x > b.x ? a.x : b.x) + rmax;
    double ylo = (a.y < b.y ? a.y : b.y) - rmax;
    double yhi = (a.y > b.y ? a.y : b.y) + rmax;
    RxHash *h = &s->h;
    int i0 = (int)(xlo * h->inv), i1 = (int)(xhi * h->inv);
    int j0 = (int)(ylo * h->inv), j1 = (int)(yhi * h->inv);
    if (i0 < 0) i0 = 0;
    if (i1 >= h->nx) i1 = h->nx - 1;
    if (j0 < 0) j0 = 0;
    if (j1 >= h->ny) j1 = h->ny - 1;

    double amp2 = cabs2(amp);
    if (amp2 < 1e-30) return;

    for (int j = j0; j <= j1; j++) {
        for (int i = i0; i <= i1; i++) {
            int c = j * h->nx + i;
            for (int k = h->off[c]; k < h->off[c + 1]; k++) {
                int ri = h->idx[k];
                V2 rp = vsub(s->rx.pt[ri], a);
                double t = vdot(rp, d);
                if (t < 0.0) t = 0.0;
                if (t > seglen) t = seglen;
                V2 cp = vadd(a, vmul(d, t));
                double perp = vlen(vsub(s->rx.pt[ri], cp));
                double L = L0 + t;
                /* 射线管宽度 = L * dphi。线性权重使相邻射线权重和恒为 1,
                   既避免管边界漏检, 也不会重复计入能量。 */
                double tube = s->cfg.capture * L * s->dphi;
                if (tube < 1e-12) continue;
                double w = 1.0 - perp / tube;
                if (w <= 0.0) continue;

                double sf = s->cfg.spread3d ? s->sf_k / (L * L) : s->sf_k / L;
                if (s->cfg.coherent) {
                    C2 ph = cexpj(-s->k0 * L);
                    s->sumE[ri] = cadd(s->sumE[ri], cmul(cscale(amp, w * sqrt(sf)), ph));
                } else {
                    s->sumP[ri] += amp2 * sf * w;
                }
                s->rx.nray[ri]++;
                s->st.hits++;
            }
        }
    }
}

/* ---------------- 递归追踪 ---------------- */
static void trace(Sim *s, V2 p, V2 d, double L, C2 amp, int nref, int ntrans, int skip, int depth) {
    if (s->nodes > MAXNODE) return;
    if (s->cancel && *s->cancel) return;
    s->nodes++;

    double thresh = undb(s->cfg.thresh_db);
    if (cabsv(amp) < thresh) return;

    double t; int wi;
    V2 end;
    if (!nearest_hit(s, p, d, skip, &t, &wi)) {
        double te = exit_dist(s->wd, p, d);
        end = vadd(p, vmul(d, te));
        deposit(s, p, end, L, amp, depth);
        return;
    }
    V2 hit = vadd(p, vmul(d, t));
    deposit(s, p, hit, L, amp, depth);

    const WGeom *g = &s->wg[wi];
    V2 n = g->n;
    if (vdot(n, d) > 0.0) n = vmul(n, -1.0);
    double cos_i = -vdot(n, d);
    if (cos_i < 1e-6) cos_i = 1e-6;
    if (cos_i > 1.0) cos_i = 1.0;

    double L2 = L + t;

    if (nref < s->cfg.max_ref) {
        C2 gam = fresnel_gamma(g, cos_i, s->cfg.pol);
        C2 ar = cmul(amp, gam);
        if (cabsv(ar) >= thresh) {
            V2 rd = vrefl(d, n);
            trace(s, vadd(hit, vmul(rd, EPS_T)), rd, L2, ar, nref + 1, ntrans, wi, depth + 1);
        }
    }
    if (ntrans < s->cfg.max_trans) {
        C2 tr = slab_transmit(g, cos_i, s->cfg.pol, s->k0);
        C2 at = cmul(amp, tr);
        if (cabsv(at) >= thresh) {
            trace(s, vadd(hit, vmul(d, EPS_T)), d, L2, at, nref, ntrans + 1, wi, depth + 1);
        }
    }
}

/* ---------------- 统计 ---------------- */
static void compute_stats(Sim *s) {
    RtStats *st = &s->st;
    int nv = 0;
    double sp = 0, sf = 0, mn = 1e30, mx = -1e30;
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int i = 0; i < s->rx.n; i++) {
        double p = s->rx.pl[i];
        if (!(p == p)) continue;
        nv++;
        sp += p; sf += sim_fspl(s, s->rx.dist[i]);
        if (p < mn) mn = p;
        if (p > mx) mx = p;
        double d = s->rx.dist[i];
        if (d > 1.0) {
            double x = 10.0 * log10(d);
            sx += x; sy += p; sxx += x * x; sxy += x * p;
        }
    }
    st->nvalid = nv;
    st->coverage = s->rx.n ? (double)nv / (double)s->rx.n : 0.0;
    st->pl_mean = nv ? sp / nv : 0.0;
    st->fspl_mean = nv ? sf / nv : 0.0;
    st->pl_min = nv ? mn : 0.0;
    st->pl_max = nv ? mx : 0.0;

    /* PL = PL0 + n * (10 log10 d) 最小二乘 */
    int m = 0;
    for (int i = 0; i < s->rx.n; i++)
        if (s->rx.pl[i] == s->rx.pl[i] && s->rx.dist[i] > 1.0) m++;
    st->fit_n = 2.0; st->fit_pl0 = 0.0; st->fit_sigma = 0.0;
    if (m > 2) {
        double den = m * sxx - sx * sx;
        if (fabs(den) > 1e-9) {
            double n = (m * sxy - sx * sy) / den;
            double b = (sy - n * sx) / m;
            st->fit_n = n; st->fit_pl0 = b;
            double acc = 0;
            for (int i = 0; i < s->rx.n; i++) {
                double p = s->rx.pl[i];
                if (!(p == p) || s->rx.dist[i] <= 1.0) continue;
                double r = p - (b + n * 10.0 * log10(s->rx.dist[i]));
                acc += r * r;
            }
            st->fit_sigma = sqrt(acc / m);
        }
    }
}

/* ---------------- 主流程 ---------------- */
void sim_run(Sim *s, volatile LONG *cancel) {
    LARGE_INTEGER t0, t1, freq;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&t0);
    s->cancel = cancel;
    s->nodes = 0;
    memset(&s->st, 0, sizeof(s->st));
    s->viz_n = 0;
    InterlockedExchange(&s->viz.nseg, 0);

    V2 txp = s->cfg.tx;

    if (s->rx.n == 0) return;
    hash_build(s);

    free(s->sumE); free(s->sumP);
    s->sumE = (C2 *)calloc((size_t)s->rx.n, sizeof(C2));
    s->sumP = (double *)calloc((size_t)s->rx.n, sizeof(double));
    for (int i = 0; i < s->rx.n; i++) {
        s->rx.nray[i] = 0;
        s->rx.dist[i] = vlen(vsub(s->rx.pt[i], txp));
    }

    for (int k = 0; k < s->cfg.nrays; k++) {
        if (cancel && *cancel) break;
        double ang = (k + 0.5) * s->dphi;
        V2 d = v2(cos(ang), sin(ang));
        trace(s, txp, d, 0.0, c2(1.0, 0.0), 0, 0, -1, 0);
    }

    double gt = undb(s->cfg.tx_gain);
    double gr = undb(s->cfg.rx_gain);
    double pt = undb(s->cfg.tx_dbm) * 1e-3;
    for (int i = 0; i < s->rx.n; i++) {
        double p = s->cfg.coherent ? cabs2(s->sumE[i]) : s->sumP[i];
        if (p <= 0.0 || s->rx.nray[i] == 0) {
            s->rx.pl[i] = NAN;
            s->rx.prx[i] = NAN;
            continue;
        }
        double prx = pt * gt * gr * p;
        s->rx.prx[i] = 10.0 * log10(prx * 1e3);
        s->rx.pl[i] = -10.0 * log10(p);
    }
    compute_stats(s);
    s->st.nodes = s->nodes;
    QueryPerformanceCounter(&t1);
    s->st.elapsed_ms = (double)(t1.QuadPart - t0.QuadPart) * 1000.0 / (double)freq.QuadPart;
}