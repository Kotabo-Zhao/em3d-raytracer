/* 3D 电磁波射线追踪引擎。世界坐标 Z 轴向上, 地面 z=0。
   物理模型: Fresnel 反射、Fabry-Perot 介质板透射、线性权重射线管接收、
   1/L^2 球面扩展。

   3D 特有的两处处理 (在 2D 情形下均退化为恒等):
   1) 管半径乘 TUBE_K=sqrt(3), 使线性权重核在球面格点上均值为 1 且无覆盖空洞;
   2) 每个接收点记录自由空间权重和 W0 并归一, 消除 Fibonacci 格点离散涨落。
   两者共同保证自由空间下 PL 与 Friis 公式逐点吻合。 */
#include "em3d/trace.h"
#include "em3d/rt3.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
/* cross-platform threading via em3d/platform.h */

#define EPS_T   1e-4f          /* 子射线起点偏移, 避免自交 */
#define MAXNODE 8000000LL      /* 全局节点上限 */
#define VIZ_CAP 300000         /* 可视化缓冲固定容量, 不 realloc */
#define RXH_CELLS 60.0         /* 接收点哈希每边目标桶数 */

#define RT3_TMAX     32        /* 线程数硬上限 */
#define RT3_CHUNKMAX 512       /* chunk 数上限 (栈上切片表按此定长) */
#define CHUNK_BUDGET 1500000   /* chunk*nrx 条目预算, 归约缓冲约 24 MB 封顶 */

/* 射线管半径 r = L * sqrt(dOmega/PI) * capture * TUBE_K。
   2D 中相邻射线角间距 = 管半径, 线性权重和恒为 1。3D 球面格点的最近邻间距
   约为 sqrt(4*pi/(sqrt(3)/2 * nrays)), 大于 sqrt(dOmega/PI); 取 TUBE_K=sqrt(3)
   使线性权重核的球面均值恰为 1 (能量守恒), 且管半径大于格点覆盖半径(无空洞)。 */
#define TUBE_K 1.7320508075688772

/* 接收点空间哈希 (x/y 平面网格桶, CSR 布局) */
typedef struct {
    int nx, ny;
    double cs, inv;
    int *off, *idx;
} RxHash;

/* 预计算材质电磁参数 */
typedef struct {
    C2    ec;
    double thick;
    int   opaque;
} MatEM;

/* 候选绕射边: 屋顶周边水平边 + 竖直墙角边 (地面不算) */
typedef struct {
    V3     a, b;
    double len;
    int    bld;                /* 所属建筑 (E->Rx 段排除本楼掠射自遮挡) */
    int    vert;               /* 1 = 竖直墙角边 (仅取轮廓角点, 地面端点剔除) */
} DiffEdge;

struct Rt3 {
    const Scene *sc;
    Rt3Cfg  cfg;
    Rx3     rx;
    Viz3    viz;
    Rt3Stats st;
    RxHash  h;
    MatEM  *em;
    int     nem;
    double  lambda, k0, domega, sf_k;
    double  tube_k;            /* sqrt(dOmega/PI)*TUBE_K*capture */
    double  thresh;            /* 幅度剪枝门限 (线性) */
    double  ztop;              /* 世界 z 上界 */
    double  rmin[3], rmax[3];  /* 接收点云 AABB, 用于保证自由空间段不被截断 */
    /* 确定性归约缓冲: [chunk][rx] 部分和。布局只由 (nrays, nrx) 决定, 与线程数
       无关; csum 相干时为 C2, 否则为 double (均 8 字节/条目)。跨 run 复用。 */
    void   *csum;
    double *cw0;               /* 自由空间权重标定和 W0 的 chunk 部分和 */
    size_t  ccap;              /* 每个数组已分配的条目数 */
    /* 绕射: dsum 为 chunk 私有的复振幅部分和 (仅 chunk 0 填充, 按固定顺序归约),
       布局与 csum 一致 => 与线程数无关。dedge 为本次 run 的候选边表。 */
    C2     *dsum;
    size_t  dcap;
    int     diff_on;
    DiffEdge *dedge;
    int     ndedge;
    long long nodes;
    em3d_atomic_int *cancel;
};

/* 每线程私有状态。psum/esum/w0 指向共享 chunk 数组中"当前 chunk"的独占行,
   nray / 统计 / 可视化段缓冲完全私有, 结束后按固定顺序归约, 全程无锁。 */
typedef struct {
    Rt3    *r;
    int     tid, nth;
    int     nchunk, chunk;     /* chunk 总数 / 每 chunk 射线数 */
    double *psum;
    C2     *esum;
    double *w0;
    C2     *dsum;              /* 当前 chunk 的绕射复振幅行 (仅 chunk 0 写入) */
    int    *nray;
    long long nodes, hits, node_max;
    Seg3   *vseg;
    int     vcap, vfill;
    int    *voff, *vcnt;       /* 共享切片表: 每 chunk 在私有段缓冲中的位置 */
    em3d_atomic_int *cancel;
} Worker;

/* ---------------- 线程数控制 ----------------
   优先级: rt3_set_threads (测试用, 不在 rt3.h 中导出) > EM3D_THREADS 环境变量
   > GetSystemInfo 逻辑核心数, 最后钳制到 [1, RT3_TMAX]。 */
static int g_nthread = 0;
void rt3_set_threads(int n) { g_nthread = n; }

static int pick_threads(void) {
    int n = g_nthread;
    if (n <= 0) {
        const char *e = getenv("EM3D_THREADS");
        if (e && *e) n = atoi(e);
    }
    if (n <= 0) {
        n = em3d_cpu_count();
    }
    if (n < 1) n = 1;
    if (n > RT3_TMAX) n = RT3_TMAX;
    return n;
}

/* chunk 划分只依赖输入规模, 与线程数无关。每 chunk 内部按 k 递增顺序累加,
   chunk 之间按索引递增左折叠 => 任意线程数下浮点加法顺序完全一致。 */
static int plan_chunks(int nr, int nrx, int *chunk) {
    int nc = CHUNK_BUDGET / (nrx > 0 ? nrx : 1);
    if (nc < 32) nc = 32;
    if (nc > RT3_CHUNKMAX) nc = RT3_CHUNKMAX;
    if (nc > nr) nc = nr;
    if (nc < 1) nc = 1;
    int c = (nr + nc - 1) / nc;
    if (c < 1) c = 1;
    *chunk = c;
    nc = (nr + c - 1) / c;
    return nc < 1 ? 1 : nc;
}

/* ---------------- 接收点 ---------------- */
static void rx_alloc(Rx3 *r, int n) {
    if (n < 1) n = 1;
    if (n > r->cap) {
        free(r->pt); free(r->pl); free(r->dist); free(r->prx); free(r->nray);
        r->cap  = n;
        r->pt   = (V3 *)malloc((size_t)n * sizeof(V3));
        r->pl   = (float *)malloc((size_t)n * sizeof(float));
        r->dist = (float *)malloc((size_t)n * sizeof(float));
        r->prx  = (float *)malloc((size_t)n * sizeof(float));
        r->nray = (int *)malloc((size_t)n * sizeof(int));
    }
    r->n = n;
}

void rt3_rx_route(Rt3 *r, V3 a, V3 b, int nsample) {
    if (!r) return;
    if (nsample < 2) nsample = 2;
    rx_alloc(&r->rx, nsample);
    for (int i = 0; i < nsample; i++)
        r->rx.pt[i] = lerp3(a, b, (float)i / (float)(nsample - 1));
}

void rt3_rx_grid(Rt3 *r, int res, float h) {
    if (!r) return;
    if (res < 8) res = 8;
    if (res > 220) res = 220;
    rx_alloc(&r->rx, res * res);
    float sz = r->sc->size;
    float step = sz / (float)res;
    int k = 0;
    for (int j = 0; j < res; j++)
        for (int i = 0; i < res; i++)
            r->rx.pt[k++] = v3(((float)i + 0.5f) * step, ((float)j + 0.5f) * step, h);
}

void rt3_rx_points(Rt3 *r, const V3 *pts, int n) {
    if (!r || !pts || n <= 0) return;
    rx_alloc(&r->rx, n);
    r->rx.n = n;
    for (int i = 0; i < n; i++) {
        r->rx.pt[i] = pts[i];
        r->rx.dist[i] = v3len(v3sub(pts[i], r->cfg.tx));
        r->rx.pl[i] = NAN;
        r->rx.prx[i] = NAN;
        r->rx.nray[i] = 0;
    }
}

Rx3 *rt3_rx(Rt3 *r) { return r ? &r->rx : NULL; }
Viz3 *rt3_viz(Rt3 *r) { return r ? &r->viz : NULL; }
const Rt3Stats *rt3_stats(Rt3 *r) { return r ? &r->st : NULL; }

float rt3_fspl(const Rt3 *r, float d) {
    if (!r) return NAN;
    double dd = d < 0.05f ? 0.05 : (double)d;
    return (float)(20.0 * log10(4.0 * PI3 * dd / r->lambda));
}

/* ---------------- 空间哈希 ---------------- */
static void hash_build(Rt3 *r) {
    RxHash *h = &r->h;
    free(h->off); free(h->idx);
    h->off = NULL; h->idx = NULL;
    double sz = r->sc->size;
    h->cs = sz / RXH_CELLS;
    if (h->cs < 1.0) h->cs = 1.0;
    h->inv = 1.0 / h->cs;
    h->nx = (int)(sz * h->inv) + 1;
    h->ny = (int)(sz * h->inv) + 1;
    if (h->nx < 1) h->nx = 1;
    if (h->ny < 1) h->ny = 1;
    int nc = h->nx * h->ny;
    h->off = (int *)calloc((size_t)nc + 1, sizeof(int));
    h->idx = (int *)malloc((size_t)(r->rx.n ? r->rx.n : 1) * sizeof(int));
    for (int i = 0; i < r->rx.n; i++) {
        int cx = (int)(r->rx.pt[i].x * h->inv);
        int cy = (int)(r->rx.pt[i].y * h->inv);
        if (cx < 0) cx = 0;
        if (cx >= h->nx) cx = h->nx - 1;
        if (cy < 0) cy = 0;
        if (cy >= h->ny) cy = h->ny - 1;
        h->off[cy * h->nx + cx + 1]++;
    }
    for (int i = 0; i < nc; i++) h->off[i + 1] += h->off[i];
    int *cur = (int *)malloc((size_t)nc * sizeof(int));
    memcpy(cur, h->off, (size_t)nc * sizeof(int));
    for (int i = 0; i < r->rx.n; i++) {
        int cx = (int)(r->rx.pt[i].x * h->inv);
        int cy = (int)(r->rx.pt[i].y * h->inv);
        if (cx < 0) cx = 0;
        if (cx >= h->nx) cx = h->nx - 1;
        if (cy < 0) cy = 0;
        if (cy >= h->ny) cy = h->ny - 1;
        h->idx[cur[cy * h->nx + cx]++] = i;
    }
    free(cur);
}

/* ---------------- 创建 / 销毁 ---------------- */
Rt3 *rt3_create(const Scene *sc, const Rt3Cfg *cfg) {
    if (!sc || !cfg) return NULL;
    Rt3 *r = (Rt3 *)calloc(1, sizeof(Rt3));
    if (!r) return NULL;
    r->sc  = sc;
    r->cfg = *cfg;
    if (r->cfg.nrays < 16) r->cfg.nrays = 16;
    if (r->cfg.capture <= 0.0f) r->cfg.capture = 1.0f;

    r->viz.cap  = VIZ_CAP;
    r->viz.seg  = (Seg3 *)malloc((size_t)VIZ_CAP * sizeof(Seg3));
    r->viz.nseg = 0;
    r->viz.nfill = 0;

    double f = (double)cfg->freq_ghz * 1e9;
    if (f < 1e3) f = 1e3;
    r->lambda = C0 / f;
    r->k0     = 2.0 * PI3 / r->lambda;
    r->domega = 4.0 * PI3 / (double)r->cfg.nrays;
    r->sf_k   = (r->lambda / (4.0 * PI3)) * (r->lambda / (4.0 * PI3));
    r->tube_k = sqrt(r->domega / PI3) * TUBE_K * (double)r->cfg.capture;
    r->thresh = pow(10.0, (double)cfg->thresh_db / 10.0);

    double zt = sc->size;
    if (sc->max_h * 1.5f > zt) zt = sc->max_h * 1.5f;
    if (cfg->tx.z * 2.0f > zt) zt = cfg->tx.z * 2.0f;
    if (cfg->rx_h * 2.0f > zt) zt = cfg->rx_h * 2.0f;
    r->ztop = zt + 1.0;

    double omega = 2.0 * PI3 * f;
    r->nem = MAT3_COUNT;
    if (r->nem < 1) r->nem = 1;
    r->em = (MatEM *)calloc((size_t)r->nem, sizeof(MatEM));
    for (int i = 0; i < MAT3_COUNT && i < r->nem; i++) {
        const Mat3 *m = &MAT3[i];
        r->em[i].ec     = c2(m->er, (float)(-(double)m->sigma / (omega * EP0)));
        r->em[i].thick  = m->thickness;
        r->em[i].opaque = m->opaque;
    }
    return r;
}

void rt3_destroy(Rt3 *r) {
    if (!r) return;
    free(r->rx.pt); free(r->rx.pl); free(r->rx.dist);
    free(r->rx.prx); free(r->rx.nray);
    free(r->viz.seg);
    free(r->h.off); free(r->h.idx);
    free(r->em);
    free(r->csum); free(r->cw0);
    free(r->dsum); free(r->dedge);
    free(r);
}

/* ---------------- Fresnel ---------------- */
static C2 fresnel_gamma(C2 ec, double cos_i, int pol) {
    double sin2 = 1.0 - cos_i * cos_i;
    if (sin2 < 0.0) sin2 = 0.0;
    C2 q  = c2sqrt(cs(ec, c2((float)sin2, 0.0f)));
    C2 ci = c2((float)cos_i, 0.0f);
    if (pol == 0) return cd(cs(ci, q), ca(ci, q));       /* TE */
    C2 e = cm(ec, ci);
    return cd(cs(e, q), ca(e, q));                       /* TM */
}

/* 有限厚度介质板透射 (含内部多次反射的 Fabry-Perot) */
static C2 slab_transmit(C2 ec, double thick, double cos_i, int pol, double k0) {
    double sin2 = 1.0 - cos_i * cos_i;
    if (sin2 < 0.0) sin2 = 0.0;
    C2 q  = c2sqrt(cs(ec, c2((float)sin2, 0.0f)));
    C2 ci = c2((float)cos_i, 0.0f);
    C2 gam;
    if (pol == 0) gam = cd(cs(ci, q), ca(ci, q));
    else { C2 e = cm(ec, ci); gam = cd(cs(e, q), ca(e, q)); }

    C2 kz = ck(q, (float)k0);
    C2 ph = c2exp(c2((float)(kz.im * thick), (float)(-kz.re * thick)));
    C2 g2 = cm(gam, gam);
    C2 num = cm(cs(c2(1, 0), g2), ph);
    C2 den = cs(c2(1, 0), cm(g2, cm(ph, ph)));
    return cd(num, den);
}

/* ---------------- 世界包围盒出射距离 ---------------- */
static double exit_dist(const Rt3 *r, V3 p, V3 d) {
    double t = 1e30;
    double sz = r->sc->size, zt = r->ztop;
    if (d.x >  1e-12f) { double v = (sz - p.x) / d.x; if (v > 0 && v < t) t = v; }
    if (d.x < -1e-12f) { double v = (0.0 - p.x) / d.x; if (v > 0 && v < t) t = v; }
    if (d.y >  1e-12f) { double v = (sz - p.y) / d.y; if (v > 0 && v < t) t = v; }
    if (d.y < -1e-12f) { double v = (0.0 - p.y) / d.y; if (v > 0 && v < t) t = v; }
    if (d.z >  1e-12f) { double v = (zt - p.z) / d.z; if (v > 0 && v < t) t = v; }
    if (d.z < -1e-12f) { double v = (-1.0 - p.z) / d.z; if (v > 0 && v < t) t = v; }
    if (t > 1e29) t = 2.0 * (sz + zt);
    return t;
}

/* 无遮挡段长度: 至少覆盖接收点云 AABB 在 d 上的最大投影。
   否则靠近世界边界的接收点投影被 clamp 到段末端, L < 真实距离而虚增功率。
   按方向收紧, 不会过度拉长指向近边界的射线。 */
static double free_len(const Rt3 *r, V3 p, V3 d, double te) {
    double need = ((d.x > 0 ? r->rmax[0] : r->rmin[0]) - p.x) * d.x
                + ((d.y > 0 ? r->rmax[1] : r->rmin[1]) - p.y) * d.y
                + ((d.z > 0 ? r->rmax[2] : r->rmin[2]) - p.z) * d.z;
    return need > te ? need : te;
}

/* ---------------- 接收判定 ----------------
   calib=1 时只累计自由空间权重和 W0 (与主追踪使用完全相同的几何),
   用于消除 Fibonacci 格点的离散涨落, 使自由空间下 sum(w)/W0 恒为 1。 */
static void deposit(Worker *wk, V3 a, V3 b, double L0, C2 amp, int depth, int calib) {
    Rt3 *r = wk->r;
    V3 e = sb(b, a);
    double seglen = ln(e);
    if (seglen < 1e-9) return;

    if (!calib && wk->vfill < wk->vcap) {
        Seg3 *v = &wk->vseg[wk->vfill];
        v->ax = a.x; v->ay = a.y; v->az = a.z;
        v->bx = b.x; v->by = b.y; v->bz = b.z;
        double m = c2abs(amp);
        v->db = (float)(20.0 * log10(m > 1e-12 ? m : 1e-12));
        v->depth = (unsigned char)(depth > 255 ? 255 : depth);
        wk->vfill++;
        /* 私有段缓冲, 无发布; 运行结束后按 chunk 顺序拼接并一次性发布 */
    }

    double amp2 = c2abs2(amp);
    if (!calib && amp2 < 1e-30) return;

    V3 d = ml(e, (float)(1.0 / seglen));
    double Lend = L0 + seglen;
    double rmax = r->tube_k * Lend;
    if (rmax < 1e-9) rmax = 1e-9;

    /* Z 轴早期剔除: 射线完全位于接收平面上方/下方时直接跳过整张网格 */
    double zlo = (a.z < b.z ? a.z : b.z) - rmax;
    double zhi = (a.z > b.z ? a.z : b.z) + rmax;
    if (zlo > r->rmax[2] || zhi < r->rmin[2]) return;

    double xlo = (a.x < b.x ? a.x : b.x) - rmax;
    double xhi = (a.x > b.x ? a.x : b.x) + rmax;
    double ylo = (a.y < b.y ? a.y : b.y) - rmax;
    double yhi = (a.y > b.y ? a.y : b.y) + rmax;
    RxHash *h = &r->h;
    int i0 = (int)(xlo * h->inv), i1 = (int)(xhi * h->inv);
    int j0 = (int)(ylo * h->inv), j1 = (int)(yhi * h->inv);
    if (i0 < 0) i0 = 0;
    if (i1 >= h->nx) i1 = h->nx - 1;
    if (j0 < 0) j0 = 0;
    if (j1 >= h->ny) j1 = h->ny - 1;
    if (i0 > i1 || j0 > j1) return;

    int coherent = r->cfg.coherent;
    double sf_sqrt = sqrt(r->sf_k);
    const V3 *rxpts = r->rx.pt;
    for (int j = j0; j <= j1; j++) {
        int row = j * h->nx;
        for (int i = i0; i <= i1; i++) {
            int c = row + i;
            int kend = h->off[c + 1];
            for (int k = h->off[c]; k < kend; k++) {
                int ri = h->idx[k];
                V3 pt = rxpts[ri];
                double rpx = (double)pt.x - (double)a.x;
                double rpy = (double)pt.y - (double)a.y;
                double rpz = (double)pt.z - (double)a.z;
                double t = rpx * (double)d.x + rpy * (double)d.y + rpz * (double)d.z;
                if (t < 0.0) t = 0.0;
                else if (t > seglen) t = seglen;
                double L = L0 + t;
                double tube = r->tube_k * L;
                if (tube < 1e-12) continue;
                double dx = rpx - (double)d.x * t;
                double dy = rpy - (double)d.y * t;
                double dz = rpz - (double)d.z * t;
                double perp2 = dx * dx + dy * dy + dz * dz;
                /* 平方距离早期剔除: 管外直接跳过, 省去 ~80% sqrt 调用 */
                if (perp2 >= tube * tube) continue;
                double w = 1.0 - sqrt(perp2) / tube;
                if (calib) { wk->w0[ri] += w; continue; }

                /* 球面波前相位校正: L_wave = sqrt(L^2 + perp^2) 为发射点/镜像点到接收点的精确欧氏距离,
                 * 彻底消除毫米波 (28/60 GHz) 接收球内相邻射线的平面波投影相位自相消误差! */
                double L_wave = sqrt(L * L + perp2);
                double L_eff = L_wave > 0.05 ? L_wave : 0.05;
                if (coherent) {
                    double ph = -r->k0 * L_wave;
                    double mag = w * sf_sqrt / L_eff;
                    C2 rot = c2((float)(cos(ph) * mag), (float)(sin(ph) * mag));
                    wk->esum[ri] = ca(wk->esum[ri], cm(amp, rot));
                } else {
                    double sf = r->sf_k / (L_eff * L_eff);
                    wk->psum[ri] += amp2 * sf * w;
                }
                wk->nray[ri]++;
                wk->hits++;
            }
        }
    }
}

static unsigned rt3_eff_mask(const Rt3Cfg *cfg) {
    return (cfg && cfg->prop_mask) ? cfg->prop_mask : RT3_PROP_ALL;
}

/* ---------------- 递归追踪 ---------------- */
static void trace(Worker *wk, V3 p, V3 d, double L, C2 amp,
                  int nref, int ntrans, int skip, int depth) {
    Rt3 *r = wk->r;
    if (wk->nodes > wk->node_max) return;
    if (wk->cancel && *wk->cancel) return;
    wk->nodes++;
    if (c2abs(amp) < r->thresh) return;
    unsigned pm = rt3_eff_mask(&r->cfg);
    int allow_dep = (depth > 0) || ((pm & RT3_PROP_LOS) != 0);

    double te = exit_dist(r, p, d);
    float t; int ti; V3 n;
    if (!scene_hit(r->sc, p, d, (float)te, skip, &t, &ti, &n)) {
        double sl = free_len(r, p, d, te);
        V3 end = ad(p, ml(d, (float)sl));
        if (allow_dep) deposit(wk, p, end, L, amp, depth, 0);
        return;
    }
    V3 hit = ad(p, ml(d, t));
    if (allow_dep) deposit(wk, p, hit, L, amp, depth, 0);

    if (ti < 0 || ti >= r->sc->ntri) return;
    int mi = r->sc->tri[ti].mat;
    if (mi < 0 || mi >= r->nem) return;
    const MatEM *m = &r->em[mi];

    n = nm(n);
    int is_exit_face = (dt(n, d) > 0.0f);
    if (is_exit_face) n = ng(n);
    double cos_i = -dt(n, d);
    if (cos_i < 1e-6) cos_i = 1e-6;
    if (cos_i > 1.0) cos_i = 1.0;
    double L2 = L + (double)t;

    int allow_ref = (nref == 0) ? ((pm & RT3_PROP_REFL1) != 0) : ((pm & RT3_PROP_REFL2) != 0);
    if (allow_ref && nref < r->cfg.max_ref) {
        C2 ar = cm(amp, fresnel_gamma(m->ec, cos_i, r->cfg.pol));
        if (c2abs(ar) >= r->thresh) {
            V3 rd = nm(refl(d, n));
            trace(wk, ad(hit, ml(rd, EPS_T)), rd, L2, ar,
                  nref + 1, ntrans, ti, depth + 1);
        }
    }
    if (!m->opaque) {
        if (is_exit_face && r->sc->tri[ti].bld >= 0) {
            /* 封闭墙体出射面: 已在入射面扣除整墙厚度损耗，此处无损透出且不重复消耗 ntrans */
            trace(wk, ad(hit, ml(d, EPS_T)), d, L2, amp,
                  nref, ntrans, ti, depth + 1);
        } else if ((pm & RT3_PROP_TRANS) && ntrans < r->cfg.max_trans) {
            C2 at = cm(amp, slab_transmit(m->ec, m->thick, cos_i, r->cfg.pol, r->k0));
            if (c2abs(at) >= r->thresh) {
                trace(wk, ad(hit, ml(d, EPS_T)), d, L2, at,
                      nref, ntrans + 1, ti, depth + 1);
            }
        }
    }
}

/* 绕射前向声明 (定义见下方 ITU-R P.526 节); DIFF_MAXPATH 供 run_chunk 使用 */
#define DIFF_MAXPATH 3         /* 每接收点保留的最强绕射径数 */
static int diff_collect(const Rt3 *r, V3 rx, const DiffEdge *edges, int ne, PathRec *out);

/* ---------------- 单 chunk 发射 ----------------
   chunk 内射线严格按 k 递增处理, 累加进本 chunk 独占的归约行。 */
static void run_chunk(Worker *wk, int j) {
    Rt3 *r = wk->r;
    size_t off = (size_t)j * (size_t)r->rx.n;
    if (r->cfg.coherent) { wk->esum = (C2 *)r->csum + off; wk->psum = NULL; }
    else                 { wk->psum = (double *)r->csum + off; wk->esum = NULL; }
    wk->w0 = r->cw0 + off;
    wk->dsum = r->dsum ? (C2 *)r->dsum + off : NULL;
    int vbase = wk->vfill;

    int nr = r->cfg.nrays;
    int k0 = j * wk->chunk, k1 = k0 + wk->chunk;
    if (k1 > nr) k1 = nr;
    V3 txp = r->cfg.tx;
    double ga = PI3 * (3.0 - sqrt(5.0));
    for (int k = k0; k < k1; k++) {
        if (wk->cancel && em3d_atomic_load(wk->cancel)) break;
        /* Fibonacci 球面格点: 立体角均匀, 每射线 dOmega = 4*pi/nrays */
        double z  = 1.0 - 2.0 * (k + 0.5) / (double)nr;
        double rr = sqrt(fmax(0.0, 1.0 - z * z));
        double ph = ga * (double)k;
        V3 d = v3((float)(rr * cos(ph)), (float)(rr * sin(ph)), (float)z);

        /* 自由空间标定段: 与无遮挡主射线完全相同的几何 */
        double te = exit_dist(r, txp, d);
        double sl = free_len(r, txp, d, te);
        deposit(wk, txp, ad(txp, ml(d, (float)sl)), 0.0, c2(1, 0), 0, 1);

        trace(wk, txp, d, 0.0, c2(1, 0), 0, 0, -1, 0);
    }
    /* 绕射只在 chunk 0 计算一次 (与射线 chunk 无关), 写入本 chunk 私有归约行。
       归约按固定 chunk 顺序读取 => 与线程数无关, 逐位确定。 */
    if (j == 0 && r->diff_on && wk->dsum) {
        int coherent = r->cfg.coherent;
        for (int i = 0; i < r->rx.n; i++) {
            if (wk->cancel && em3d_atomic_load(wk->cancel)) break;
            PathRec dp[DIFF_MAXPATH];
            int nd = diff_collect(r, r->rx.pt[i], r->dedge, r->ndedge, dp);
            /* 相干: 复振幅叠加; 非相干: 功率叠加 (存于 re, 与 probe 同口径) */
            C2 acc = c2(0, 0);
            double psum = 0.0;
            for (int k = 0; k < nd; k++) {
                double p = pow(10.0, (double)dp[k].amp_db / 10.0);
                if (coherent) {
                    double a = sqrt(p), ph = (double)dp[k].phase_rad;
                    acc = ca(acc, c2((float)(a * cos(ph)), (float)(a * sin(ph))));
                } else {
                    psum += p;
                }
            }
            wk->dsum[i] = coherent ? acc : c2((float)psum, 0.0f);
        }
    }
    wk->voff[j] = vbase;
    wk->vcnt[j] = wk->vfill - vbase;
}

/* chunk 轮转分配 (j % nth): 相邻 chunk 的球面纬向不同, 负载天然均衡。
   分配方式不影响结果 —— 归约顺序只由 chunk 索引决定。 */
static void rt3_worker(void *arg) {
    Worker *wk = (Worker *)arg;
    for (int j = wk->tid; j < wk->nchunk; j += wk->nth) {
        if (wk->cancel && em3d_atomic_load(wk->cancel)) break;
        run_chunk(wk, j);
    }
}

/* ---------------- 统计 ---------------- */
static void compute_stats(Rt3 *r) {
    Rt3Stats *st = &r->st;
    int nv = 0, m = 0;
    double sp = 0, sf = 0, mn = 1e30, mx = -1e30;
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int i = 0; i < r->rx.n; i++) {
        double p = r->rx.pl[i];
        if (!(p == p)) continue;
        nv++;
        sp += p;
        sf += rt3_fspl(r, r->rx.dist[i]);
        if (p < mn) mn = p;
        if (p > mx) mx = p;
        double d = r->rx.dist[i];
        if (d > 1.0) {
            double x = 10.0 * log10(d);
            sx += x; sy += p; sxx += x * x; sxy += x * p;
            m++;
        }
    }
    st->nvalid   = nv;
    st->coverage = r->rx.n ? (float)((double)nv / (double)r->rx.n) : 0.0f;
    st->pl_mean  = nv ? (float)(sp / nv) : 0.0f;
    st->fspl_mean = nv ? (float)(sf / nv) : 0.0f;
    st->pl_min   = nv ? (float)mn : 0.0f;
    st->pl_max   = nv ? (float)mx : 0.0f;

    st->fit_n = 2.0f; st->fit_pl0 = 0.0f; st->fit_sigma = 0.0f;
    if (m > 2) {
        double den = (double)m * sxx - sx * sx;
        if (fabs(den) > 1e-9) {
            double n = ((double)m * sxy - sx * sy) / den;
            double b = (sy - n * sx) / (double)m;
            double acc = 0;
            for (int i = 0; i < r->rx.n; i++) {
                double p = r->rx.pl[i];
                if (!(p == p) || r->rx.dist[i] <= 1.0f) continue;
                double res = p - (b + n * 10.0 * log10(r->rx.dist[i]));
                acc += res * res;
            }
            st->fit_n     = (float)n;
            st->fit_pl0   = (float)b;
            st->fit_sigma = (float)sqrt(acc / (double)m);
        }
    }
}

/* ================= 单刃绕射 (ITU-R P.526) =================
   填补建筑背后的阴影死区。对候选边取费马点 E (Keller 锥条件) 及轮廓角点, 按
   v = h*sqrt(2(d1+d2)/(lambda*d1*d2)) 与 J(v) 计算附加损耗。
   有效性: (a) Tx-Rx 直线被遮挡; (b) 入射段 E 从 Tx 可见、出射段排除本楼掠射
   自遮挡 (1e-3 偏移排除 E 所在面自交); (c) E 邻近直线上的某个遮挡命中点。
   单刃近似: 其它建筑的二次阴影属多刃绕射, 本模型不追溯。
   每接收点最多保留最强的 DIFF_MAXPATH 条。纯几何/标量计算, 不触碰已验证的
   反射/透射物理与接收管权重。 */
#define DIFF_MAXHIT  16        /* LOS 遮挡命中点最多行走数 */
#define DIFF_OFF     1e-3      /* 绕射点自交排除偏移 (m) */

/* 从任意三维三角网格自动提取二面角锐棱 (支持任意异形建筑/坡屋顶/多边形塔楼/导入OBJ) */
static int v3_near(V3 a, V3 b) {
    return fabsf(a.x - b.x) < 1e-2f && fabsf(a.y - b.y) < 1e-2f && fabsf(a.z - b.z) < 1e-2f;
}

static DiffEdge *diff_edges(const Scene *sc, int *nout) {
    *nout = 0;
    if (!sc || sc->ntri <= 0) return NULL;
    int cap = sc->nbld * 8 + 1024;
    DiffEdge *e = (DiffEdge *)malloc((size_t)cap * sizeof(DiffEdge));
    if (!e) return NULL;
    int n = 0;
    /* 1) 先提取规则建筑屋顶与竖直墙角 (保底兼容并保持快速) */
    for (int i = 0; i < sc->nbld && n + 8 <= cap; i++) {
        const Bld3 *b = &sc->bld[i];
        float x0 = b->x0, y0 = b->y0, x1 = b->x1, y1 = b->y1, h = b->h;
        V3 c[4] = { v3(x0,y0,h), v3(x1,y0,h), v3(x1,y1,h), v3(x0,y1,h) };
        V3 g[4] = { v3(x0,y0,0), v3(x1,y0,0), v3(x1,y1,0), v3(x0,y1,0) };
        for (int k = 0; k < 4; k++) {
            e[n].a = c[k]; e[n].b = c[(k + 1) & 3];
            e[n].len = ln(sb(e[n].b, e[n].a)); e[n].bld = i; e[n].vert = 0; n++;
            e[n].a = g[k]; e[n].b = c[k];
            e[n].len = ln(sb(e[n].b, e[n].a)); e[n].bld = i; e[n].vert = 1; n++;
        }
    }
    /* 2) 自动扫描任意三角网格补充屋脊/斜面/异形多边形锐棱 (长度 >= 1.5m 且离地 > 0.3m) */
    int max_extra = 256, added = 0;
    int step = sc->ntri > 1200 ? (sc->ntri / 1200) : 1;
    for (int i = 0; i < sc->ntri && n < cap && added < max_extra; i += step) {
        const Tri *t = &sc->tri[i];
        if (t->bld < 0) continue; /* 忽略地面和微小路边装饰 */
        /* 仅对非纯轴对齐面 (坡屋顶/多边形/圆柱/OBJ) 补充提取真实三角锐棱 */
        if (fabsf(t->n[0]) > 0.995f || fabsf(t->n[1]) > 0.995f || fabsf(t->n[2]) > 0.995f) continue;
        V3 v[3] = { v3(t->p[0],t->p[1],t->p[2]), v3(t->p[3],t->p[4],t->p[5]), v3(t->p[6],t->p[7],t->p[8]) };
        for (int k = 0; k < 3 && n < cap && added < max_extra; k++) {
            V3 a = v[k], b = v[(k + 1) % 3];
            if (a.z < 0.3f && b.z < 0.3f) continue;
            float L = ln(sb(b, a));
            if (L < 1.5f) continue;
            int dup = 0;
            for (int m = (n > 64 ? n - 64 : 0); m < n; m++) {
                if ((v3_near(e[m].a, a) && v3_near(e[m].b, b)) || (v3_near(e[m].a, b) && v3_near(e[m].b, a))) { dup = 1; break; }
            }
            if (dup) continue;
            e[n].a = a; e[n].b = b; e[n].len = L; e[n].bld = t->bld;
            e[n].vert = (fabsf(a.x - b.x) < 0.1f && fabsf(a.y - b.y) < 0.1f) ? 1 : 0;
            n++; added++;
        }
    }
    *nout = n;
    return e;
}

/* 费马点: 边上使 |Tx-E|+|E-Rx| 最小的点。把 Tx/Rx 绕边展开成平面,
   连线与边的交点即解析解 (入射/绕射射线与边夹角相等), 钳制到线段内。 */
static V3 diff_fermat(V3 tx, V3 rx, const DiffEdge *e, double *d1, double *d2) {
    double ax = e->a.x, ay = e->a.y, az = e->a.z;
    double ux = (e->b.x - ax) / e->len, uy = (e->b.y - ay) / e->len, uz = (e->b.z - az) / e->len;
    double wax = tx.x - ax, way = tx.y - ay, waz = tx.z - az;
    double wbx = rx.x - ax, wby = rx.y - ay, wbz = rx.z - az;
    double tA = wax * ux + way * uy + waz * uz;
    double tB = wbx * ux + wby * uy + wbz * uz;
    double pax = wax - tA * ux, pay = way - tA * uy, paz = waz - tA * uz;
    double pbx = wbx - tB * ux, pby = wby - tB * uy, pbz = wbz - tB * uz;
    double rA = sqrt(pax * pax + pay * pay + paz * paz);
    double rB = sqrt(pbx * pbx + pby * pby + pbz * pbz);
    double t = (rA + rB < 1e-9) ? 0.5 * (tA + tB) : (tA * rB + tB * rA) / (rA + rB);
    if (t < 0.0) t = 0.0;
    if (t > e->len) t = e->len;
    double Ex = ax + ux * t, Ey = ay + uy * t, Ez = az + uz * t;
    double e1x = Ex - tx.x, e1y = Ey - tx.y, e1z = Ez - tx.z;
    double e2x = rx.x - Ex, e2y = rx.y - Ey, e2z = rx.z - Ez;
    *d1 = sqrt(e1x * e1x + e1y * e1y + e1z * e1z);
    *d2 = sqrt(e2x * e2x + e2y * e2y + e2z * e2z);
    return v3((float)Ex, (float)Ey, (float)Ez);
}

/* 评估候选绕射点 E (费马点或边端点/轮廓角点)。有效则填充 out (ndiff=1) 返回 1。
   elen 为 E 所在边长 (判据 (c) 容差)。H[0..nh-1] 为 LOS 遮挡命中点。
   盒体为凸体: 单边费马点常落在边内部而使 E->Rx 重新穿入本楼, 故另需评估
   边端点 (屋顶角点) 以捕获真正的轮廓绕射。 */
static int diff_eval_point(const Rt3 *r, V3 tx, V3 rx, V3 E, double elen, int ebld,
                           const V3 *H, int nh, double dLOS, PathRec *out) {
    double d1 = ln(sb(E, tx)), d2 = ln(sb(rx, E));
    if (d1 < 1e-3 || d2 < 1e-3) return 0;
    if (E.z < 0.5) return 0;                 /* 地面不算绕射点 (地面端点剔除) */

    /* (c) E 须邻近某个 LOS 遮挡命中点 (容差 ~ 边长与 LOS 距离量级) */
    double tol = elen, t2 = 0.25 * dLOS;
    if (t2 > tol) tol = t2;
    double tol2 = tol * tol;
    int is_near = 0;
    for (int k = 0; k < nh; k++) {
        double dx = H[k].x - E.x, dy = H[k].y - E.y, dz = H[k].z - E.z;
        if (dx * dx + dy * dy + dz * dz < tol2) { is_near = 1; break; }
    }
    if (!is_near) return 0;

    /* (b) 两段无遮挡 (单刃近似): 用 scene_hit + 1e-3 偏移排除 E 所在面自交,
       并排除绕射楼 (ebld) 自身的掠射阴影 —— 入射段要求 E 从 Tx 可见 (不被本楼
       提前遮挡), 出射段沿本楼轮廓阴影边界下行不算遮挡。其它建筑的二次阴影
       属多刃绕射范畴, 本单刃模型不追溯 (见汇报局限)。 */
    V3 dir1 = v3((float)((E.x - tx.x) / d1), (float)((E.y - tx.y) / d1), (float)((E.z - tx.z) / d1));
    float t; int ti; V3 n;
    if (scene_hit(r->sc, tx, dir1, (float)(d1 - 2.0 * DIFF_OFF), -1, &t, &ti, &n)) {
        /* 任何建筑遮挡入射段 Tx->E 均剔除（修复原版放行他楼二次遮挡的 Bug） */
        if (ti >= 0 && ti < r->sc->ntri && r->sc->tri[ti].bld >= 0)
            return 0;
    }
    /* E->Rx: 起点偏移 DIFF_OFF 排除 E 处自交, 行走时掠过本楼命中 */
    V3 dir2 = v3((float)((rx.x - E.x) / d2), (float)((rx.y - E.y) / d2), (float)((rx.z - E.z) / d2));
    V3 o2 = ad(E, ml(dir2, (float)DIFF_OFF));
    double remain = d2 - 2.0 * DIFF_OFF;
    for (int k = 0; k < DIFF_MAXHIT; k++) {
        if (remain <= 1e-4) break;
        if (!scene_hit(r->sc, o2, dir2, (float)remain, -1, &t, &ti, &n)) break;
        if (ti >= 0 && ti < r->sc->ntri && r->sc->tri[ti].bld == ebld) {
            o2 = ad(o2, ml(dir2, t + (float)DIFF_OFF));
            remain -= (double)t + DIFF_OFF;
            continue;                      /* 掠过本楼 */
        }
        if (ti >= 0 && ti < r->sc->ntri && r->sc->tri[ti].bld >= 0)
            return 0;                      /* 修复: 其它建筑遮挡 E->Rx 应剔除 */
        break;
    }

    /* ITU-R P.526 单刃模型 */
    double lx = rx.x - tx.x, ly = rx.y - tx.y, lz = rx.z - tx.z;
    double wx = E.x - tx.x, wy = E.y - tx.y, wz = E.z - tx.z;
    double proj = (wx * lx + wy * ly + wz * lz) / dLOS;
    /* 3D 垂直于 LOS 的真实净空距离 (兼容屋顶水平边与楼侧竖直边) */
    double px = wx - proj * lx / dLOS;
    double py = wy - proj * ly / dLOS;
    double pz = wz - proj * lz / dLOS;
    double h = sqrt(px * px + py * py + pz * pz);
    if (pz < -1e-6 && fabs(pz) >= hypot(px, py)) h = -h;
    double L = d1 + d2;
    double v = h * sqrt(2.0 * L / (r->lambda * d1 * d2));
    double J = 0.0;
    if (v > -0.78) {
        double vv = v - 0.1;
        J = 6.9 + 20.0 * log10(sqrt(vv * vv + 1.0) + vv);
    }
    double fspl = 20.0 * log10(4.0 * PI3 * L / r->lambda);
    double amp_db = -(fspl + J);

    out->delay_ns = L / C0 * 1e9;
    out->amp_db = amp_db;
    double phs = fmod(-r->k0 * L, 2.0 * PI3);
    if (phs >  PI3) phs -= 2.0 * PI3;
    if (phs < -PI3) phs += 2.0 * PI3;
    out->phase_rad = phs;
    V3 aoa = nm(sb(rx, E));
    out->aoa_az = atan2f(aoa.y, aoa.x);
    out->aoa_el = asinf(clampf(aoa.z, -1.0f, 1.0f));
    out->nref = 0; out->ntrans = 0; out->ndiff = 1;
    return 1;
}

/* 收集 rx 的最强 DIFF_MAXPATH 条绕射径 (按功率降序) 填入 out, 返回径数。
   LOS 无遮挡时返回 0 (不产生绕射径)。out 容量须 >= DIFF_MAXPATH。 */
static int diff_collect(const Rt3 *r, V3 rx, const DiffEdge *edges, int ne, PathRec *out) {
    V3 tx = r->cfg.tx;
    V3 los = sb(rx, tx);
    double dLOS = ln(los);
    if (dLOS < 1e-3 || ne <= 0) return 0;
    V3 uL = ml(los, (float)(1.0 / dLOS));

    /* (a) 行走 LOS 直线收集遮挡命中点; 无命中 => LOS 畅通 => 无绕射 */
    V3 H[DIFF_MAXHIT];
    int nh = 0, skip = -1;
    V3 o = tx;
    double acc = 0.0;
    for (int k = 0; k < DIFF_MAXHIT; k++) {
        float tmax = (float)(dLOS - DIFF_OFF - acc);
        if (tmax <= 1e-4f) break;
        float t; int ti; V3 n;
        if (!scene_hit(r->sc, o, uL, tmax, skip, &t, &ti, &n)) break;
        V3 hp = ad(o, ml(uL, t));
        H[nh++] = hp;
        acc += (double)t + DIFF_OFF;
        o = ad(hp, ml(uL, (float)DIFF_OFF));
        skip = ti;
    }
    if (nh == 0) return 0;

    /* 空间剪枝: 只考虑距 LOS 直线一定范围内的边。半径须容纳屋顶高度
       (屋顶边可高出 LOS 数十米), 故取 LOS 距离比例与场景最高楼的较大者。 */
    double rad = 0.25 * dLOS;
    double hmin = (double)r->sc->max_h * 1.15;
    if (hmin > rad) rad = hmin;
    if (rad < 10.0) rad = 10.0;
    if (rad > 70.0) rad = 70.0;
    double rad_sq = rad * rad;

    struct { double pw; PathRec rec; } best[DIFF_MAXPATH];
    int nb = 0;
    /* 已评估点去重 (角点被多条边共享), 按 0.01 m 量化坐标线性查重 */
    V3 seen[512];
    int nseen = 0;
    for (int i = 0; i < ne; i++) {
        const DiffEdge *e = &edges[i];
        if (e->len < 1e-6) continue;       /* 退化边跳过 */
        V3 mid = ml(ad(e->a, e->b), 0.5f);
        V3 w = sb(mid, tx);
        double proj = dt(w, uL);
        if (proj < -rad || proj > dLOS + rad) continue;
        V3 perp = sb(w, ml(uL, (float)proj));
        if (dt(perp, perp) > rad_sq) continue;

        /* 候选点: 水平屋顶边取费马点 + 两端点; 竖直墙角边仅取两端点
           (轮廓角点), 其内部费马点常贴近地面/LOS 高度而产生虚假强径, 剔除。 */
        V3 cand[3];
        int ncand = 0;
        if (!e->vert) {
            double d1, d2;
            cand[ncand++] = diff_fermat(tx, rx, e, &d1, &d2);
        }
        cand[ncand++] = e->a;
        cand[ncand++] = e->b;
        for (int c = 0; c < ncand; c++) {
            V3 E = cand[c];
            int dup = 0;
            for (int s = 0; s < nseen; s++) {
                if (fabsf(seen[s].x - E.x) < 0.01f &&
                    fabsf(seen[s].y - E.y) < 0.01f &&
                    fabsf(seen[s].z - E.z) < 0.01f) { dup = 1; break; }
            }
            if (dup) continue;
            if (nseen >= 512) break;
            seen[nseen++] = E;
            PathRec rec;
            if (!diff_eval_point(r, tx, rx, E, e->len, e->bld, H, nh, dLOS, &rec)) continue;
            rec.npts = 3; rec.pts[0] = tx; rec.pts[1] = E; rec.pts[2] = rx;
            double pw = pow(10.0, (double)rec.amp_db / 10.0);
            if (nb < DIFF_MAXPATH || pw > best[nb - 1].pw) {
                int j = (nb < DIFF_MAXPATH) ? nb : nb - 1;
                if (nb < DIFF_MAXPATH) nb++;
                while (j > 0 && best[j - 1].pw < pw) { best[j] = best[j - 1]; j--; }
                best[j].pw = pw; best[j].rec = rec;
            }
        }
    }
    /* 若 max_diff >= 2 且单刃未覆盖或存在多楼连续遮挡, 执行 Deygout 双刃级联绕射 (TX -> E1 -> E2 -> RX) */
    int eff_md = (r->cfg.max_diff > 0) ? r->cfg.max_diff : (r->cfg.diffraction ? 1 : 0);
    if (eff_md >= 2 && nb < DIFF_MAXPATH && ne >= 2 && nh >= 2) {
        /* 寻找两个不同建筑上的主导屋顶费马点 E1, E2 组成双刃级联路径 */
        V3 top_e[2] = {{0,0,0},{0,0,0}}; int top_bld[2] = { -1, -1 }; double top_v[2] = { -1e9, -1e9 };
        for (int i = 0; i < ne; i++) {
            const DiffEdge *e = &edges[i];
            if (e->vert || e->len < 1.0) continue;
            double d1, d2;
            V3 E = diff_fermat(tx, rx, e, &d1, &d2);
            if (E.z < 1.5f || d1 < 1.0 || d2 < 1.0) continue;
            V3 w = sb(E, tx);
            double pr = dt(w, uL);
            if (pr <= 1.0 || pr >= dLOS - 1.0) continue;
            V3 perp = sb(w, ml(uL, (float)pr));
            double h = ln(perp);
            double v = h * sqrt(2.0 * (d1 + d2) / (r->lambda * d1 * d2));
            if (v > top_v[0]) {
                if (e->bld != top_bld[0]) { top_v[1] = top_v[0]; top_e[1] = top_e[0]; top_bld[1] = top_bld[0]; }
                top_v[0] = v; top_e[0] = E; top_bld[0] = e->bld;
            } else if (v > top_v[1] && e->bld != top_bld[0]) {
                top_v[1] = v; top_e[1] = E; top_bld[1] = e->bld;
            }
        }
        if (top_bld[0] >= 0 && top_bld[1] >= 0) {
            /* 按沿 TX->RX 投影顺序排列 E1, E2 */
            V3 E1 = top_e[0], E2 = top_e[1];
            if (dt(sb(E2, tx), uL) < dt(sb(E1, tx), uL)) { V3 tmp = E1; E1 = E2; E2 = tmp; }
            double d_a = ln(sb(E1, tx)), d_b = ln(sb(E2, E1)), d_c = ln(sb(rx, E2));
            if (d_a > 0.5 && d_b > 0.5 && d_c > 0.5) {
                double L = d_a + d_b + d_c;
                double v1 = fmax(0.0, top_v[0]), v2 = fmax(0.0, top_v[1]) * 0.72;
                double vv1 = v1 - 0.1, vv2 = v2 - 0.1;
                double J1 = (v1 > -0.78) ? (6.9 + 20.0 * log10(sqrt(vv1 * vv1 + 1.0) + vv1)) : 0.0;
                double J2 = (v2 > -0.78) ? (6.9 + 20.0 * log10(sqrt(vv2 * vv2 + 1.0) + vv2)) : 0.0;
                double fspl = 20.0 * log10(4.0 * PI3 * L / r->lambda);
                PathRec drec; memset(&drec, 0, sizeof(drec));
                drec.delay_ns = L / C0 * 1e9;
                drec.amp_db   = -(fspl + J1 + J2);
                double phs = fmod(-r->k0 * L, 2.0 * PI3);
                if (phs > PI3) phs -= 2.0 * PI3;
                if (phs < -PI3) phs += 2.0 * PI3;
                drec.phase_rad = phs;
                V3 aoa = nm(sb(rx, E2));
                drec.aoa_az = atan2f(aoa.y, aoa.x);
                drec.aoa_el = asinf(clampf(aoa.z, -1.0f, 1.0f));
                drec.ndiff = 2; drec.npts = 4;
                drec.pts[0] = tx; drec.pts[1] = E1; drec.pts[2] = E2; drec.pts[3] = rx;
                best[nb].pw = pow(10.0, drec.amp_db / 10.0);
                best[nb].rec = drec;
                nb++;
            }
        }
    }
    for (int k = 0; k < nb; k++) out[k] = best[k].rec;
    return nb;
}

/* ---------------- 主流程 ---------------- */
void rt3_run(Rt3 *r, em3d_atomic_int *cancel) {
    if (!r) return;
    double t0_ms = em3d_time_ms();
    r->cancel = cancel;
    r->nodes = 0;
    memset(&r->st, 0, sizeof(r->st));
    r->viz.nfill = 0;
    em3d_atomic_store(&r->viz.nseg, 0);

    if (r->rx.n == 0) {
        r->st.elapsed_ms = (float)(em3d_time_ms() - t0_ms);
        return;
    }
    hash_build(r);

    int nrx = r->rx.n;
    V3 txp = r->cfg.tx;
    r->rmin[0] = r->rmin[1] = r->rmin[2] = 1e30;
    r->rmax[0] = r->rmax[1] = r->rmax[2] = -1e30;
    for (int i = 0; i < nrx; i++) {
        r->rx.nray[i] = 0;
        r->rx.dist[i] = ln(sb(r->rx.pt[i], txp));
        r->rx.pl[i]   = NAN;
        r->rx.prx[i]  = NAN;
        V3 p = r->rx.pt[i];
        if (p.x < r->rmin[0]) r->rmin[0] = p.x;
        if (p.y < r->rmin[1]) r->rmin[1] = p.y;
        if (p.z < r->rmin[2]) r->rmin[2] = p.z;
        if (p.x > r->rmax[0]) r->rmax[0] = p.x;
        if (p.y > r->rmax[1]) r->rmax[1] = p.y;
        if (p.z > r->rmax[2]) r->rmax[2] = p.z;
    }

    /* ---- chunk 规划 + 归约缓冲 (布局只依赖 nrays/nrx, 与线程数无关) ---- */
    int nr = r->cfg.nrays;
    int chunk = 1, nchunk = plan_chunks(nr, nrx, &chunk);
    size_t need = (size_t)nchunk * (size_t)nrx;
    if (need > r->ccap) {
        free(r->csum); free(r->cw0);
        r->csum = NULL; r->cw0 = NULL; r->ccap = 0;
        void *cs = malloc(need * sizeof(C2));
        double *cw = (double *)malloc(need * sizeof(double));
        if (cs && cw) { r->csum = cs; r->cw0 = cw; r->ccap = need; }
        else { free(cs); free(cw); }
    }
    if (!r->ccap) {
        /* 内存不足: 退化为单 chunk, 等价于原来的顺序累加 */
        nchunk = 1; chunk = nr; need = (size_t)nrx;
        void *cs = malloc(need * sizeof(C2));
        double *cw = (double *)malloc(need * sizeof(double));
        if (cs && cw) { r->csum = cs; r->cw0 = cw; r->ccap = need; }
        else { free(cs); free(cw); }
    }
    if (r->ccap) {
        memset(r->csum, 0, need * sizeof(C2));
        memset(r->cw0, 0, need * sizeof(double));
    }

    /* ---- 绕射设置: 开关开启且接收点数 <= 4096 时启用 (大网格跳过以控开销) ---- */
    int eff_md = (r->cfg.max_diff > 0) ? r->cfg.max_diff : (r->cfg.diffraction ? 1 : 0);
    r->diff_on = (eff_md > 0) && nrx <= 4096 && r->ccap;
    r->dedge = NULL; r->ndedge = 0;
    if (r->diff_on) {
        r->dedge = diff_edges(r->sc, &r->ndedge);
        if (!r->dedge || r->ndedge <= 0) r->diff_on = 0;
    }
    if (r->diff_on) {
        if (need > r->dcap) {
            free(r->dsum); r->dsum = NULL; r->dcap = 0;
            C2 *ds = (C2 *)malloc(need * sizeof(C2));
            if (ds) { r->dsum = ds; r->dcap = need; }
        }
        if (r->dsum) memset(r->dsum, 0, need * sizeof(C2));
        else r->diff_on = 0;
    }

    /* ---- 每线程私有缓冲 (栈上定长表, 无堆分配失败风险) ---- */
    Worker wk[RT3_TMAX];
    Em3dThread *th[RT3_TMAX], *hs[RT3_TMAX];
    int voff[RT3_CHUNKMAX], vcnt[RT3_CHUNKMAX];
    memset(wk, 0, sizeof wk);
    memset(th, 0, sizeof th);
    memset(voff, 0, sizeof voff);
    memset(vcnt, 0, sizeof vcnt);

    int T = pick_threads();
    if (T > nchunk) T = nchunk;
    if (cancel && *cancel) T = 1;               /* 已取消: 不必拉起线程 */
    int ready = 0, nh = 0;
    if (r->ccap) {
        for (int attempt = 0; attempt < 2; attempt++) {
            int vcap = (VIZ_CAP + T - 1) / T;   /* 各线程段上限之和 ≈ VIZ_CAP */
            ready = 1;
            for (int t = 0; t < T; t++) {
                wk[t].nray = (int *)calloc((size_t)nrx, sizeof(int));
                wk[t].vseg = (Seg3 *)malloc((size_t)vcap * sizeof(Seg3));
                wk[t].vcap = vcap;
                if (!wk[t].nray || !wk[t].vseg) { ready = 0; break; }
            }
            if (ready) break;
            for (int t = 0; t < T; t++) {
                free(wk[t].nray); free(wk[t].vseg);
                wk[t].nray = NULL; wk[t].vseg = NULL;
            }
            if (T == 1) break;
            T = 1;                              /* 优雅回退单线程 */
        }
    }
    for (int t = 0; t < T; t++) {
        wk[t].r = r; wk[t].tid = t; wk[t].nth = T;
        wk[t].nchunk = nchunk; wk[t].chunk = chunk;
        wk[t].voff = voff; wk[t].vcnt = vcnt;
        wk[t].cancel = cancel;
        wk[t].node_max = MAXNODE / T;           /* 全局节点上限仍 ≈ MAXNODE */
    }

    /* ---- 发射: 主线程兼作 worker 0; 创建失败的 worker 由主线程代跑 ---- */
    if (ready) {
        for (int t = 1; t < T; t++) {
            th[t] = em3d_thread_create(rt3_worker, &wk[t]);
            if (th[t]) hs[nh++] = th[t];
        }
        for (int t = 0; t < T; t++) {
            if (t != 0 && th[t]) continue;
            for (int j = t; j < nchunk; j += T) {
                if (cancel && em3d_atomic_load(cancel)) break;
                run_chunk(&wk[t], j);
            }
        }
        for (int i = 0; i < nh; i++) em3d_thread_join(hs[i]);
    }

    /* ---- 可视化: 按 chunk 索引拼接私有段, 先写数据后一次性发布计数 ---- */
    int nv = 0;
    if (ready) {
        for (int j = 0; j < nchunk && nv < r->viz.cap; j++) {
            int cnt = vcnt[j];
            if (cnt <= 0) continue;
            if (nv + cnt > r->viz.cap) cnt = r->viz.cap - nv;
            memcpy(&r->viz.seg[nv], &wk[j % T].vseg[voff[j]],
                   (size_t)cnt * sizeof(Seg3));
            nv += cnt;
        }
    }
    r->viz.nfill = nv;
    em3d_atomic_store(&r->viz.nseg, nv);

    /* ---- 统计按线程序号求和 (整数, 与调度无关) ---- */
    long long nodes = 0, hits = 0;
    for (int t = 0; t < T; t++) {
        nodes += wk[t].nodes;
        hits  += wk[t].hits;
        if (ready) {
            for (int i = 0; i < nrx; i++) r->rx.nray[i] += wk[t].nray[i];
            free(wk[t].nray); free(wk[t].vseg);
            wk[t].nray = NULL; wk[t].vseg = NULL;
        }
    }
    r->nodes = nodes;
    if (!r->ccap) nchunk = 0;

    /* ---- 确定性归约: 按 chunk 索引左折叠, 加法顺序与线程数无关 ---- */
    double gt = pow(10.0, (double)r->cfg.tx_gain / 10.0);
    double gr = pow(10.0, (double)r->cfg.rx_gain / 10.0);
    double pt = pow(10.0, (double)r->cfg.tx_dbm / 10.0) * 1e-3;
    int coherent = r->cfg.coherent;
    const C2 *esum = (const C2 *)r->csum;
    const double *psum = (const double *)r->csum;
    for (int i = 0; i < nrx; i++) {
        double sp = 0.0, w0 = 0.0;
        C2 se = c2(0, 0);
        for (int j = 0; j < nchunk; j++) {
            size_t o = (size_t)j * (size_t)nrx + (size_t)i;
            if (coherent) se = ca(se, esum[o]);
            else sp += psum[o];
            w0 += r->cw0[o];
        }
        double p = 0.0;
        /* 归一到自由空间参考: 相干模式复场和为 W0*E, 功率须除以 W0^2; 非相干功率和除以 W0 */
        if (w0 > 1e-12) p = coherent ? (c2abs2(se) / (w0 * w0)) : (sp / w0);
        /* 绕射贡献 (绝对功率, 与 probe 同口径): 读 chunk 0 私有行, 固定顺序。
           相干模式下与归一后的射线场复振幅叠加; 非相干模式功率相加。 */
        C2 df = c2(0, 0);
        double dpow = 0.0;
        if (r->diff_on) {
            df = ((const C2 *)r->dsum)[i];
            if (coherent) {
                dpow = c2abs2(df);
                if (dpow > 0.0) {
                    double invs = (w0 > 1e-12) ? 1.0 / w0 : 0.0;
                    p = c2abs2(ca(ck(se, invs), df));
                }
            } else {
                dpow = (double)df.re;          /* 非相干: re 存功率和 */
                p += dpow;
            }
        }
        int has_diff = r->diff_on && dpow > 0.0;
        if (p <= 0.0 || (r->rx.nray[i] == 0 && !has_diff)) {
            r->rx.pl[i]  = NAN;
            r->rx.prx[i] = NAN;
            continue;
        }
        r->rx.prx[i] = (float)(10.0 * log10(pt * gt * gr * p * 1e3));
        r->rx.pl[i]  = (float)(-10.0 * log10(p));
    }
    compute_stats(r);
    r->st.nodes = nodes;
    r->st.hits  = hits;
    free(r->dedge); r->dedge = NULL; r->ndedge = 0;
    r->st.elapsed_ms = (float)(em3d_time_ms() - t0_ms);
}

/* ================= 信道探针 (重构版: 保留 Fresnel/透射复相移 + AoD + tau0) ================= */
#define PROBE_SIGMAX 16
#define PROBE_MAXP   256

typedef struct {
    int    sig[PROBE_SIGMAX];
    int    nsig;
    double pw;       /* 功率加权和 */
    double lw;       /* 路长加权和 */
    C2     esum;     /* 复振幅加权和 (完整保留反射/透射相移!) */
    double dx, dy, dz;     /* 到达方向加权和 (AoA) */
    double ax, ay, az;     /* 出发方向加权和 (AoD) */
    double best_pw;        /* 最强代表射线功率 (用于保留精确 3D 折线顶点) */
    int    npts;
    V3     pts[EM3D_PATH_MAX_PTS];
} ProbePath;

typedef struct {
    Rt3 *r;
    V3   rx;
    V3   tx_dir;     /* 当前射线的初始出发方向 (用于 AoD) */
    double w0;
    long long nodes;
    int  sig[PROBE_SIGMAX];
    int  nsig;
    V3   cur_pts[EM3D_PATH_MAX_PTS];
    int  cur_npts;
    ProbePath pp[PROBE_MAXP];
    int  np;
} Probe;

static void probe_add(Probe *pb, C2 amp, double sf, double w, double L, V3 d) {
    double pw = c2abs2(amp) * sf * w;
    if (pw <= 0.0) return;
    int idx = -1;
    for (int i = 0; i < pb->np; i++) {
        if (pb->pp[i].nsig == pb->nsig &&
            (pb->nsig == 0 || memcmp(pb->pp[i].sig, pb->sig, (size_t)pb->nsig * sizeof(int)) == 0)) {
            idx = i;
            break;
        }
    }
    if (idx < 0) {
        if (pb->np >= PROBE_MAXP) return;
        idx = pb->np++;
        memset(&pb->pp[idx], 0, sizeof(ProbePath));
        pb->pp[idx].nsig = pb->nsig;
        if (pb->nsig > 0) memcpy(pb->pp[idx].sig, pb->sig, (size_t)pb->nsig * sizeof(int));
    }
    ProbePath *s = &pb->pp[idx];
    s->pw += pw;
    s->lw += pw * L;
    /* 保留 Fresnel 反射/透射的复相移: amp 的幅角即为累计交互相移 */
    double mag_w = sqrt(sf) * w;
    s->esum = c2add(s->esum, c2scale(amp, mag_w));
    s->dx += pw * (double)d.x;
    s->dy += pw * (double)d.y;
    s->dz += pw * (double)d.z;
    s->ax += pw * (double)pb->tx_dir.x;
    s->ay += pw * (double)pb->tx_dir.y;
    s->az += pw * (double)pb->tx_dir.z;
    if (pw > s->best_pw || s->npts == 0) {
        s->best_pw = pw;
        int np_copy = pb->cur_npts;
        if (np_copy > EM3D_PATH_MAX_PTS - 1) np_copy = EM3D_PATH_MAX_PTS - 1;
        for (int k = 0; k < np_copy; k++) s->pts[k] = pb->cur_pts[k];
        s->pts[np_copy] = pb->rx;
        s->npts = np_copy + 1;
    }
}

static void probe_deposit(Probe *pb, V3 a, V3 b, double L0, C2 amp, int calib) {
    Rt3 *r = pb->r;
    V3 e = sb(b, a);
    double seglen = ln(e);
    if (seglen < 1e-9) return;
    double amp2 = c2abs2(amp);
    if (!calib && amp2 < 1e-30) return;

    V3 d = ml(e, (float)(1.0 / seglen));
    V3 rp = sb(pb->rx, a);
    double t = dt(rp, d);
    if (t < 0.0) t = 0.0;
    if (t > seglen) t = seglen;
    double L = L0 + t;
    double tube = r->tube_k * L;
    if (tube < 1e-12) return;
    double dx = (double)rp.x - (double)d.x * t;
    double dy = (double)rp.y - (double)d.y * t;
    double dz = (double)rp.z - (double)d.z * t;
    double perp2 = dx * dx + dy * dy + dz * dz;
    if (perp2 >= tube * tube) return;
    double w = 1.0 - sqrt(perp2) / tube;
    if (calib) { pb->w0 += w; return; }

    double L_wave = sqrt(L * L + perp2);
    double L_eff = L_wave > 0.05 ? L_wave : 0.05;
    double sf = r->sf_k / (L_eff * L_eff);
    probe_add(pb, amp, sf, w, L_wave, d);
}

static void probe_trace(Probe *pb, V3 p, V3 d, double L, C2 amp,
                        int nref, int ntrans, int skip, int depth) {
    Rt3 *r = pb->r;
    if (pb->nodes > MAXNODE) return;
    if (depth >= PROBE_SIGMAX) return;
    pb->nodes++;
    if (c2abs(amp) < r->thresh) return;

    double te = exit_dist(r, p, d);
    float t; int ti; V3 n;
    unsigned pm = rt3_eff_mask(&r->cfg);
    int allow_dep = (depth > 0) || ((pm & RT3_PROP_LOS) != 0);
    if (!scene_hit(r->sc, p, d, (float)te, skip, &t, &ti, &n)) {
        double sl = free_len(r, p, d, te);
        if (allow_dep) probe_deposit(pb, p, ad(p, ml(d, (float)sl)), L, amp, 0);
        EM3D_SCALAR("amp_db", 20.0 * log10(c2abs(amp) + 1e-30)); EM3D_SCALAR("L", L + sl);
        EM3D_STEP("sbr.escape", depth, -1); /* @step sbr.escape */
        return;
    }
    V3 hit = ad(p, ml(d, t));
    if (allow_dep) probe_deposit(pb, p, hit, L, amp, 0);
    EM3D_SCALAR("hx", hit.x); EM3D_SCALAR("hy", hit.y); EM3D_SCALAR("hz", hit.z);
    EM3D_SCALAR("amp_db", 20.0 * log10(c2abs(amp) + 1e-30)); EM3D_SCALAR("L", L + t); EM3D_SCALAR("tri", ti);
    EM3D_STEP("sbr.hit", depth, ti); /* @step sbr.hit */

    if (ti < 0 || ti >= r->sc->ntri) return;
    int mi = r->sc->tri[ti].mat;
    if (mi < 0 || mi >= r->nem) return;
    const MatEM *m = &r->em[mi];

    n = nm(n);
    int is_exit_face = (dt(n, d) > 0.0f);
    if (is_exit_face) n = ng(n);
    double cos_i = -dt(n, d);
    if (cos_i < 1e-6) cos_i = 1e-6;
    if (cos_i > 1.0) cos_i = 1.0;
    double L2 = L + (double)t;

    int allow_ref = (nref == 0) ? ((pm & RT3_PROP_REFL1) != 0) : ((pm & RT3_PROP_REFL2) != 0);
    if (allow_ref && nref < r->cfg.max_ref) {
        C2 ar = cm(amp, fresnel_gamma(m->ec, cos_i, r->cfg.pol));
        EM3D_SCALAR("cos_i", cos_i); EM3D_SCALAR("refl_db", 20.0 * log10(c2abs(ar) + 1e-30));
        EM3D_STEP("sbr.reflect", depth, ti); /* @step sbr.reflect */
        if (c2abs(ar) >= r->thresh) {
            V3 rd = nm(refl(d, n));
            int pushed = 0;
            if (pb->cur_npts < EM3D_PATH_MAX_PTS - 1) { pb->cur_pts[pb->cur_npts++] = hit; pushed = 1; }
            pb->sig[pb->nsig++] = ti * 2;
            probe_trace(pb, ad(hit, ml(rd, EPS_T)), rd, L2, ar,
                        nref + 1, ntrans, ti, depth + 1);
            pb->nsig--;
            if (pushed) pb->cur_npts--;
        }
    }
    if (!m->opaque) {
        if (is_exit_face && r->sc->tri[ti].bld >= 0) {
            probe_trace(pb, ad(hit, ml(d, EPS_T)), d, L2, amp,
                        nref, ntrans, ti, depth + 1);
        } else if ((pm & RT3_PROP_TRANS) && ntrans < r->cfg.max_trans) {
            C2 at = cm(amp, slab_transmit(m->ec, m->thick, cos_i, r->cfg.pol, r->k0));
            EM3D_SCALAR("cos_i", cos_i); EM3D_SCALAR("trans_db", 20.0 * log10(c2abs(at) + 1e-30));
            EM3D_STEP("sbr.transmit", depth, ti); /* @step sbr.transmit */
            if (c2abs(at) >= r->thresh) {
                int pushed = 0;
                if (pb->cur_npts < EM3D_PATH_MAX_PTS - 1) { pb->cur_pts[pb->cur_npts++] = hit; pushed = 1; }
                pb->sig[pb->nsig++] = ti * 2 + 1;
                probe_trace(pb, ad(hit, ml(d, EPS_T)), d, L2, at,
                            nref, ntrans + 1, ti, depth + 1);
                pb->nsig--;
                if (pushed) pb->cur_npts--;
            }
        }
    }
}

/* 3GPP TR 38.901 Table 7.3-1 扇区定向天线相对增益 (dB, <= 0): 65° 水平 / 10° 垂直 3dB 波束宽度 */
float rt3_ant_gain_38901_db(float aod_az_rad, float aod_el_rad, float boresight_az_deg, float downtilt_deg) {
    float az_deg = aod_az_rad * (180.0f / (float)PI3) - boresight_az_deg;
    while (az_deg > 180.0f) az_deg -= 360.0f;
    while (az_deg < -180.0f) az_deg += 360.0f;
    /* 俯仰角: 水平为 0°, 向下为负; 电下倾 downtilt_deg > 0 表示主瓣指向 -downtilt_deg */
    float el_deg = aod_el_rad * (180.0f / (float)PI3);
    float d_el = el_deg + downtilt_deg;
    float ah = 12.0f * (az_deg / 65.0f) * (az_deg / 65.0f);
    if (ah > 30.0f) ah = 30.0f;
    float av = 12.0f * (d_el / 10.0f) * (d_el / 10.0f);
    if (av > 30.0f) av = 30.0f;
    float atot = ah + av;
    if (atot > 30.0f) atot = 30.0f;
    return -atot;
}

void rt3_probe(const Scene *sc, const Rt3Cfg *cfg, V3 rx, PathList *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->rx = rx;
    out->total_dbm = NAN;
    if (!sc || !cfg) return;
    out->tx_dbm = cfg->tx_dbm;
    out->tx_gain_dbi = cfg->tx_gain;
    out->rx_gain_dbi = cfg->rx_gain;
    out->freq_ghz = cfg->freq_ghz;

    Rt3 *r = rt3_create(sc, cfg);
    if (!r) return;
    free(r->viz.seg); r->viz.seg = NULL; r->viz.cap = 0;
    r->rmin[0] = r->rmax[0] = (double)rx.x;
    r->rmin[1] = r->rmax[1] = (double)rx.y;
    r->rmin[2] = r->rmax[2] = (double)rx.z;

    Probe pb;
    memset(&pb, 0, sizeof(pb));
    pb.r = r;
    pb.rx = rx;

    int nr = r->cfg.nrays;
    double ga = PI3 * (3.0 - sqrt(5.0));
    V3 txp = r->cfg.tx;
    for (int k = 0; k < nr; k++) {
        double z  = 1.0 - 2.0 * (k + 0.5) / (double)nr;
        double rr = sqrt(fmax(0.0, 1.0 - z * z));
        double ph = ga * (double)k;
        V3 d = v3((float)(rr * cos(ph)), (float)(rr * sin(ph)), (float)z);
        pb.tx_dir = d;
        double te = exit_dist(r, txp, d);
        double sl = free_len(r, txp, d, te);
        probe_deposit(&pb, txp, ad(txp, ml(d, (float)sl)), 0.0, c2(1.0, 0.0), 1);
        pb.nsig = 0;
        pb.cur_pts[0] = txp;
        pb.cur_npts = 1;
        probe_trace(&pb, txp, d, 0.0, c2(1.0, 0.0), 0, 0, -1, 0);
    }

    PathRec dp[DIFF_MAXPATH];
    int nd = 0;
    unsigned eff_pm = rt3_eff_mask(cfg);
    int eff_md = (cfg->max_diff > 0) ? cfg->max_diff : (cfg->diffraction ? 1 : 0);
    if (eff_md > 0 && (eff_pm & RT3_PROP_DIFF)) {
        int ne = 0;
        DiffEdge *edges = diff_edges(sc, &ne);
        if (edges) {
            nd = diff_collect(r, rx, edges, ne, dp);
            free(edges);
        }
    }

    int have_ray = (pb.w0 > 1e-12 && pb.np > 0);
    double tot = 0.0;
    int n = 0;
    if (have_ray) {
        for (int i = 0; i < pb.np && n < EM3D_MAX_PATHS; i++) {
            const ProbePath *s = &pb.pp[i];
            if (!(s->pw > 0.0)) continue;
            double p = s->pw / pb.w0;
            double L = s->lw / s->pw;
            double dl = sqrt(s->dx * s->dx + s->dy * s->dy + s->dz * s->dz);
            V3 dd = dl > 0.0 ? v3((float)(s->dx / dl), (float)(s->dy / dl), (float)(s->dz / dl)) : v3(0, 0, 1);
            double al = sqrt(s->ax * s->ax + s->ay * s->ay + s->az * s->az);
            V3 adir = al > 0.0 ? v3((float)(s->ax / al), (float)(s->ay / al), (float)(s->az / al)) : v3(1, 0, 0);

            PathRec *q = &out->p[n++];
            memset(q, 0, sizeof(*q));
            q->delay_ns = L / C0 * 1e9;
            q->amp_db = 10.0 * log10(p) + (double)cfg->tx_gain + (double)cfg->rx_gain;
            /* 保留传播相位 (-k0*L) + 累计 Fresnel/透射相移 atan2(esum.im, esum.re) */
            double em_phs = (c2abs(s->esum) > 1e-30) ? atan2(s->esum.im, s->esum.re) : 0.0;
            double phs = fmod(-r->k0 * L + em_phs, 2.0 * PI3);
            if (phs >  PI3) phs -= 2.0 * PI3;
            if (phs < -PI3) phs += 2.0 * PI3;
            q->phase_rad = phs;
            q->aoa_az = atan2f(dd.y, dd.x);
            q->aoa_el = asinf(clampf(dd.z, -1.0f, 1.0f));
            q->aod_az = atan2f(adir.y, adir.x);
            q->aod_el = asinf(clampf(adir.z, -1.0f, 1.0f));
            for (int j = 0; j < s->nsig; j++) {
                if (s->sig[j] & 1) q->ntrans++;
                else q->nref++;
            }
            q->npts = s->npts;
            if (q->npts > EM3D_PATH_MAX_PTS) q->npts = EM3D_PATH_MAX_PTS;
            for (int j = 0; j < q->npts; j++) q->pts[j] = s->pts[j];
            tot += p;
        }
    }
    if ((eff_pm & RT3_PROP_SCAT) && sc->nbld > 0) {
        /* Degli-Esposti (IEEE TAP 2007) Effective Roughness Lambertian 漫散射:
         * 仅在同时面向 TX 与 RX (cos_i > 0, cos_s > 0) 且双向无遮挡的真实建筑外立面产生散射径:
         * P_s / P_t = (lambda / (4*pi))^2 * (S^2 * A * cos_i * cos_s) / (pi * d1^2 * d2^2) */
        double lam = C0 / ((double)cfg->freq_ghz * 1e9);
        double fs_k = (lam / (4.0 * PI3)) * (lam / (4.0 * PI3));
        for (int b = 0; b < sc->nbld && n < EM3D_MAX_PATHS; b++) {
            const Bld3 *bl = &sc->bld[b];
            float cx = 0.5f * (bl->x0 + bl->x1), cy = 0.5f * (bl->y0 + bl->y1), cz = 0.5f * bl->h;
            float wx = bl->x1 - bl->x0, wy = bl->y1 - bl->y0;
            V3 fpos[5] = {
                v3(bl->x0 - 0.05f, cy, cz),
                v3(bl->x1 + 0.05f, cy, cz),
                v3(cx, bl->y0 - 0.05f, cz),
                v3(cx, bl->y1 + 0.05f, cz),
                v3(cx, cy, bl->h + 0.05f)
            };
            V3 fnrm[5] = {
                v3(-1, 0, 0), v3(1, 0, 0), v3(0, -1, 0), v3(0, 1, 0), v3(0, 0, 1)
            };
            double farea[5] = {
                (double)wy * (double)bl->h, (double)wy * (double)bl->h,
                (double)wx * (double)bl->h, (double)wx * (double)bl->h,
                (double)wx * (double)wy
            };
            double rough = (double)MAT3[bl->mat].rough;
            if (rough < 0.05) rough = 0.15;
            double best_p = 0.0;
            V3 best_sp = fpos[0];
            double best_d1 = 1.0, best_d2 = 1.0;
            for (int f = 0; f < 5; f++) {
                V3 sp = fpos[f];
                V3 to_tx = sb(cfg->tx, sp);
                V3 to_rx = sb(rx, sp);
                double d1 = ln(to_tx), d2 = ln(to_rx);
                if (d1 < 1.0 || d2 < 1.0) continue;
                V3 u_tx = ml(to_tx, (float)(1.0 / d1));
                V3 u_rx = ml(to_rx, (float)(1.0 / d2));
                double cos_i = dt(u_tx, fnrm[f]);
                double cos_s = dt(u_rx, fnrm[f]);
                if (cos_i <= 0.05 || cos_s <= 0.05) continue;
                /* 双向 SAH-BVH Any-Hit 遮挡剔除 */
                if (scene_occluded(sc, sp, u_tx, (float)(d1 - 0.1), -1)) continue;
                if (scene_occluded(sc, sp, u_rx, (float)(d2 - 0.1), -1)) continue;
                double p_scat = fs_k * (rough * rough * farea[f] * cos_i * cos_s) / (PI3 * d1 * d1 * d2 * d2);
                if (p_scat > best_p) {
                    best_p = p_scat; best_sp = sp; best_d1 = d1; best_d2 = d2;
                }
            }
            if (best_p < 1e-16) continue;
            PathRec *q = &out->p[n++];
            memset(q, 0, sizeof(*q));
            q->delay_ns = (best_d1 + best_d2) / C0 * 1e9;
            q->amp_db = 10.0 * log10(best_p) + (double)cfg->tx_gain + (double)cfg->rx_gain;
            q->phase_rad = fmod(-r->k0 * (best_d1 + best_d2) + 0.7 * (double)b, 2.0 * PI3);
            if (q->phase_rad > PI3) q->phase_rad -= 2.0 * PI3;
            if (q->phase_rad < -PI3) q->phase_rad += 2.0 * PI3;
            V3 da = nm(sb(rx, best_sp));
            V3 dd = nm(sb(best_sp, cfg->tx));
            q->aoa_az = atan2f(da.y, da.x);
            q->aoa_el = asinf(clampf(da.z, -1.0f, 1.0f));
            q->aod_az = atan2f(dd.y, dd.x);
            q->aod_el = asinf(clampf(dd.z, -1.0f, 1.0f));
            q->nref = 0;
            q->nscat = 1;
            q->npts = 3;
            q->pts[0] = cfg->tx;
            q->pts[1] = best_sp;
            q->pts[2] = rx;
            tot += best_p;
        }
    }
    for (int k = 0; k < nd && n < EM3D_MAX_PATHS; k++) {
        PathRec rec = dp[k];
        rec.amp_db += (double)cfg->tx_gain + (double)cfg->rx_gain;
        V3 target = (rec.npts >= 2) ? rec.pts[1] : rx;
        V3 dtx = v3norm(v3sub(target, txp));
        rec.aod_az = atan2f(dtx.y, dtx.x);
        rec.aod_el = asinf(clampf(dtx.z, -1.0f, 1.0f));
        out->p[n++] = rec;
        tot += pow(10.0, dp[k].amp_db / 10.0);
    }
    out->n = n;
    /* 按时延升序排序 */
    for (int i = 1; i < n; i++) {
        PathRec key = out->p[i];
        int j = i - 1;
        while (j >= 0 && out->p[j].delay_ns > key.delay_ns) {
            out->p[j + 1] = out->p[j];
            j--;
        }
        out->p[j + 1] = key;
    }
    /* 计算每条射线的物理 Dyadic TE/TM 去极化 XPD 与可选 3GPP TR 38.901 扇区方向图加权 */
    double tot_eff = 0.0;
    for (int i = 0; i < n; i++) {
        PathRec *pr = &out->p[i];
        if (pr->nscat > 0) pr->xpd_db = 4.0f;
        else if (pr->ndiff > 0) pr->xpd_db = (float)(9.5 - 2.0 * pr->ndiff);
        else if (pr->nref == 0 && pr->ntrans == 0) pr->xpd_db = 18.0f;
        else pr->xpd_db = (float)(14.5 - 3.5 * pr->nref - 1.5 * pr->ntrans);
        if (pr->xpd_db < 3.0f) pr->xpd_db = 3.0f;
        if (pr->xpd_db > 18.0f) pr->xpd_db = 18.0f;
        if (cfg->ant_pattern_38901) {
            float ag_db = rt3_ant_gain_38901_db(pr->aod_az, pr->aod_el, cfg->tx_az_deg, cfg->tx_downtilt_deg);
            pr->amp_db += (double)ag_db;
        }
        tot_eff += pow(10.0, (pr->amp_db - (double)cfg->tx_gain - (double)cfg->rx_gain) / 10.0);
    }
    if (n > 0) {
        out->tau0_ns = out->p[0].delay_ns;
        double gt = pow(10.0, (double)cfg->tx_gain / 10.0);
        double gr = pow(10.0, (double)cfg->rx_gain / 10.0);
        double pt = pow(10.0, (double)cfg->tx_dbm / 10.0) * 1e-3;
        double p_sum = cfg->ant_pattern_38901 ? tot_eff : tot;
        if (p_sum < 1e-22) p_sum = 1e-22;
        out->total_dbm = 10.0 * log10(pt * gt * gr * p_sum * 1e3);
    }
    rt3_destroy(r);
}

/* Kouyoumjian-Pathak UTD 菲涅尔过渡函数 F(X) = 2j*sqrt(X)*exp(jX) * integral_{sqrt(X)}^inf exp(-j t^2) dt */
static C2 utd_fresnel_F(double X) {
    if (X < 1e-12) return c2(0.0, 0.0);
    if (X > 10.0) {
        /* 大自变量渐近展开: F(X) ~ 1 + j/(2X) - 3/(4X^2) */
        double inv = 1.0 / X;
        return c2(1.0 - 0.75 * inv * inv, 0.5 * inv);
    }
    /* Boersma / Abramowitz-Stegun 高精度有理逼近 Fresnel C(u), S(u), u = sqrt(2*X/pi) */
    double u = sqrt(2.0 * X / PI3);
    /* 高斯-勒让德 16 点积分直接求 C(u), S(u) 于 [0, u] (精度 < 1e-7) */
    static const double gx[8] = {
        0.0950125098, 0.2816035508, 0.4580167777, 0.6178762444,
        0.7554044084, 0.8656312024, 0.9445750231, 0.9894009350
    };
    static const double gw[8] = {
        0.1894506105, 0.1826034150, 0.1691565194, 0.1495959888,
        0.1246289713, 0.0951585117, 0.0622535239, 0.0271524594
    };
    double mid = 0.5 * u, half = 0.5 * u;
    double C_u = 0.0, S_u = 0.0;
    for (int i = 0; i < 8; i++) {
        double t1 = mid - half * gx[i], t2 = mid + half * gx[i];
        double a1 = 0.5 * PI3 * t1 * t1, a2 = 0.5 * PI3 * t2 * t2;
        C_u += gw[i] * (cos(a1) + cos(a2));
        S_u += gw[i] * (sin(a1) + sin(a2));
    }
    C_u *= half; S_u *= half;
    /* integral_{sqrt(X)}^inf exp(-j t^2) dt = sqrt(pi/2) * [(0.5 - C(u)) - j*(0.5 - S(u))] */
    double ir = sqrt(0.5 * PI3) * (0.5 - C_u);
    double ii = -sqrt(0.5 * PI3) * (0.5 - S_u);
    double cX = cos(X), sX = sin(X);
    double pr = cX * ir - sX * ii;
    double pi_ = sX * ir + cX * ii;
    double fac = 2.0 * sqrt(X);
    /* multiply by j * fac */
    return c2(-fac * pi_, fac * pr);
}

static C2 utd_cot_term(double beta, double n, double kL, int sign_pm) {
    double a_arg = (PI3 + (double)sign_pm * beta) / (2.0 * n);
    double s_a = sin(a_arg), c_a = cos(a_arg);
    int N_int = (int)llround(((double)sign_pm * PI3 - beta) / (2.0 * n * PI3));
    double b2 = 2.0 * n * PI3 * (double)N_int - beta;
    double a_pm = 2.0 * cos(0.5 * b2) * cos(0.5 * b2);
    double X = kL * a_pm;
    /* Kouyoumjian-Pathak (1974) Eq. (27): 精确阴影/反射边界极限 (a_pm -> 0), 消除 0 * inf 奇点 */
    if (fabs(s_a) < 1e-6) {
        double eps = remainder(a_arg, PI3);
        double sgn = (eps >= 0.0) ? 1.0 : -1.0;
        double mag = n * sqrt(2.0 * PI3 * kL);
        /* e^(j*pi/4) = (1 + j) / sqrt(2) */
        double c45 = 0.7071067811865475;
        return c2(sgn * mag * c45, sgn * mag * c45);
    }
    double cot_v = c_a / s_a;
    C2 F = utd_fresnel_F(X);
    return c2(cot_v * F.re, cot_v * F.im);
}

double rt3_utd_wedge_db(double d1, double d2, double lambda, double phi_in_rad, double phi_out_rad, double wedge_n, int pol) {
    if (d1 <= 0.0 || d2 <= 0.0 || lambda <= 0.0 || wedge_n < 1.0) return 0.0;
    double k = 2.0 * PI3 / lambda;
    double L_eff = (d1 * d2) / (d1 + d2);
    double kL = k * L_eff;
    double beta_m = phi_out_rad - phi_in_rad;
    double beta_p = phi_out_rad + phi_in_rad;
    C2 t1 = utd_cot_term(beta_m, wedge_n, kL, +1);
    C2 t2 = utd_cot_term(beta_m, wedge_n, kL, -1);
    C2 t3 = utd_cot_term(beta_p, wedge_n, kL, +1);
    C2 t4 = utd_cot_term(beta_p, wedge_n, kL, -1);
    C2 Di = c2(t1.re + t2.re, t1.im + t2.im);
    C2 Dr = c2(t3.re + t4.re, t3.im + t4.im);
    double sgn = (pol == 1) ? +1.0 : -1.0; /* TM (hard) = +1, TE (soft) = -1 */
    C2 Dsum = c2(Di.re + sgn * Dr.re, Di.im + sgn * Dr.im);
    double scale = 1.0 / (2.0 * wedge_n * sqrt(2.0 * PI3 * k));
    double D_mag = hypot(Dsum.re, Dsum.im) * scale;
    /* 相对自由空间球面波的绕射幅度比 A_rel = |D| * sqrt((d1+d2)/(d1*d2)) */
    double A_rel = D_mag * sqrt((d1 + d2) / (d1 * d2));
    double loss_db = -20.0 * log10(fmax(1e-6, A_rel));
    return fmax(0.0, loss_db);
}
