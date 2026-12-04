/* trace.c — 算法级 trace (见 em3d/trace.h): 差量存储 + 周期快照、条件断点表达式、逐步对拍、JSON 导出 */
#include "em3d/trace.h"
#include "em3d/nr_phy.h"   /* em3d_fmt_double */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

volatile int em3d_trace_on = 0;
static _Thread_local Em3dTrace *g_cur = NULL;

typedef struct {
    char        name[48];
    const void *ptr;
    Em3dTvType  type;
    int         n, L, exact, cplx, present, is_scalar, pending;
    double      pend_v;
    double     *last, *prev;   /* last: 本步读到的值; prev: 上次记录的值 */
} Var;
typedef struct { int anchor, iter, idx; long d0, nd; long snap; } Step;   /* snap: 快照表下标, -1 = 无 */
typedef struct { int var; int cnt; long off; } Diff;                     /* cnt < 0: 全量 L 个值; 否则 cnt 对 (下标, 值) */
typedef struct { long step; long *off; int nvar; } Snap;                  /* off[v] = -1: 该变量当时还没出现 */

struct Em3dTrace {
    char    algo[64];
    char   *cfg;
    uint64_t seed;
    Var    *v; int nv, cv;
    char  **anc; int na, ca;
    Step   *s; long ns, cs;
    Diff   *d; long nd, cd;
    double *pool; long np, cp;
    Snap   *sn; long nsn, csn;
    size_t  limit, bytes;
    int     degraded, last_iter;
    int     bound;
    char    filter[256];
};

#define GROW(p, n, c, T) do { if ((n) >= (c)) { long nc_ = (c) ? (c) * 2 : 64; T *q_ = (T *)realloc((p), (size_t)nc_ * sizeof(T)); if (!q_) return; (p) = q_; (c) = nc_; } } while (0)

Em3dTrace *em3d_trace_open(const char *algo_id, const char *cfg_json, uint64_t seed) {
    Em3dTrace *t = (Em3dTrace *)calloc(1, sizeof *t);
    if (!t) return NULL;
    snprintf(t->algo, sizeof t->algo, "%s", algo_id ? algo_id : "");
    if (cfg_json) { size_t L = strlen(cfg_json); t->cfg = (char *)malloc(L + 1); if (t->cfg) memcpy(t->cfg, cfg_json, L + 1); }
    t->seed = seed;
    t->limit = (size_t)256 << 20;
    t->last_iter = -2147483647;
    return t;
}
void em3d_trace_free(Em3dTrace *t) {
    if (!t) return;
    if (t->bound && g_cur == t) em3d_trace_begin(NULL);
    for (int i = 0; i < t->nv; i++) { free(t->v[i].last); free(t->v[i].prev); }
    for (int i = 0; i < t->na; i++) free(t->anc[i]);
    for (long i = 0; i < t->nsn; i++) free(t->sn[i].off);
    free(t->v); free(t->anc); free(t->s); free(t->d); free(t->pool); free(t->sn); free(t->cfg); free(t);
}
void em3d_trace_set_limit(Em3dTrace *t, size_t max_bytes) { if (t) t->limit = max_bytes; }
void em3d_trace_set_filter(Em3dTrace *t, const char *prefixes) { if (t) snprintf(t->filter, sizeof t->filter, "%s", prefixes ? prefixes : ""); }
static int filter_ok(const Em3dTrace *t, const char *a) {
    if (!t->filter[0]) return 1;
    const char *p = t->filter;
    while (*p) {
        const char *e = strchr(p, ',');
        size_t n = e ? (size_t)(e - p) : strlen(p);
        if (n && !strncmp(a, p, n)) return 1;
        if (!e) break;
        p = e + 1;
    }
    return 0;
}

Em3dTrace *em3d_trace_begin(Em3dTrace *t) {
    Em3dTrace *old = g_cur;
    if (old == t) return old;
    if (old) { old->bound = 0; __atomic_sub_fetch(&em3d_trace_on, 1, __ATOMIC_SEQ_CST); }
    g_cur = t;
    if (t) { t->bound = 1; __atomic_add_fetch(&em3d_trace_on, 1, __ATOMIC_SEQ_CST); }
    return old;
}
Em3dTrace *em3d_trace_active(void) { return g_cur; }

static int var_find(const Em3dTrace *t, const char *name) {
    for (int i = 0; i < t->nv; i++) if (!strcmp(t->v[i].name, name)) return i;
    return -1;
}
static int var_add(Em3dTrace *t, const char *name, Em3dTvType type, int n) {
    if (t->nv >= t->cv) {
        int nc = t->cv ? t->cv * 2 : 16;
        Var *q = (Var *)realloc(t->v, (size_t)nc * sizeof(Var));
        if (!q) return -1;
        t->v = q; t->cv = nc;
    }
    Var *x = &t->v[t->nv];
    memset(x, 0, sizeof *x);
    snprintf(x->name, sizeof x->name, "%s", name);
    x->type = type; x->n = n;
    x->cplx = type == EM3D_TV_C32 || type == EM3D_TV_C64;
    x->L = n * (x->cplx ? 2 : 1);
    x->exact = !(type == EM3D_TV_F32 || type == EM3D_TV_F64 || x->cplx);
    x->last = (double *)calloc((size_t)(x->L > 0 ? x->L : 1), sizeof(double));
    x->prev = (double *)calloc((size_t)(x->L > 0 ? x->L : 1), sizeof(double));
    if (!x->last || !x->prev) { free(x->last); free(x->prev); return -1; }
    return t->nv++;
}
void em3d_trace_watch(Em3dTrace *t, const char *name, const void *ptr, Em3dTvType type, int n) {
    if (!t || !name || n < 0 || n > (1 << 24)) return;
    int k = var_find(t, name);
    if (k >= 0 && (t->v[k].n != n || t->v[k].type != type)) {
        /* 形状变了: 换个名字后缀登记成新变量, 避免与旧值混淆 */
        char nm[64]; int s = 2;
        do { snprintf(nm, sizeof nm, "%s#%d", name, s++); k = var_find(t, nm); } while (k >= 0 && (t->v[k].n != n || t->v[k].type != type));
        if (k < 0) k = var_add(t, nm, type, n);
    } else if (k < 0) k = var_add(t, name, type, n);
    if (k >= 0) t->v[k].ptr = ptr;
}
void em3d_trace_scalar(Em3dTrace *t, const char *name, double v) {
    if (!t || !name) return;
    int k = var_find(t, name);
    if (k < 0) { k = var_add(t, name, EM3D_TV_F64, 1); if (k < 0) return; t->v[k].is_scalar = 1; }
    t->v[k].pending = 1; t->v[k].pend_v = v;
}

static double load(const void *p, Em3dTvType ty, int i) {
    switch (ty) {
    case EM3D_TV_F32: case EM3D_TV_C32: return ((const float *)p)[i];
    case EM3D_TV_F64: case EM3D_TV_C64: return ((const double *)p)[i];
    case EM3D_TV_I32: return ((const int32_t *)p)[i];
    case EM3D_TV_U8:  return ((const uint8_t *)p)[i];
    case EM3D_TV_I8:  return ((const int8_t *)p)[i];
    case EM3D_TV_I16: return ((const int16_t *)p)[i];
    case EM3D_TV_U32: return ((const uint32_t *)p)[i];
    case EM3D_TV_I64: return (double)((const int64_t *)p)[i];
    }
    return 0;
}
static int same(double a, double b) { return a == b || (a != a && b != b); }

static long pool_put(Em3dTrace *t, const double *x, int L) {
    if (t->np + L > t->cp) {
        long nc = t->cp ? t->cp : 4096;
        while (nc < t->np + L) nc *= 2;
        double *q = (double *)realloc(t->pool, (size_t)nc * sizeof(double));
        if (!q) return -1;
        t->pool = q; t->cp = nc;
    }
    memcpy(t->pool + t->np, x, (size_t)L * sizeof(double));
    t->np += L;
    t->bytes += (size_t)L * sizeof(double);
    return t->np - L;
}
static int anchor_id(Em3dTrace *t, const char *a) {
    for (int i = t->na - 1; i >= 0; i--) if (!strcmp(t->anc[i], a)) return i;
    if (t->na >= t->ca) {
        int nc = t->ca ? t->ca * 2 : 32;
        char **q = (char **)realloc(t->anc, (size_t)nc * sizeof(char *));
        if (!q) return -1;
        t->anc = q; t->ca = nc;
    }
    size_t L = strlen(a);
    t->anc[t->na] = (char *)malloc(L + 1);
    if (!t->anc[t->na]) return -1;
    memcpy(t->anc[t->na], a, L + 1);
    return t->na++;
}

void em3d_trace_step(Em3dTrace *t, const char *anchor, int iter, int idx) {
    if (!t || !anchor) return;
    if (!filter_ok(t, anchor)) {   /* 被屏蔽的步: 丢弃其间设置的标量 */
        for (int i = 0; i < t->nv; i++) t->v[i].pending = 0;
        return;
    }
    if (t->bytes > t->limit) t->degraded = 1;
    if (t->degraded) {   /* 降级: 只记每轮迭代的第一步 */
        if (iter == t->last_iter) return;
    }
    t->last_iter = iter;
    int a = anchor_id(t, anchor);
    if (a < 0) return;
    GROW(t->s, t->ns, t->cs, Step);
    Step *st = &t->s[t->ns];
    st->anchor = a; st->iter = iter; st->idx = idx; st->d0 = t->nd; st->nd = 0; st->snap = -1;
    for (int i = 0; i < t->nv; i++) {
        Var *x = &t->v[i];
        int changed = 0;
        if (x->is_scalar) {
            if (!x->pending) continue;
            x->pending = 0;
            x->last[0] = x->pend_v;
            changed = !x->present || !same(x->last[0], x->prev[0]);
        } else {
            if (!x->ptr) continue;
            for (int j = 0; j < x->L; j++) {
                double v = load(x->ptr, x->type, j);
                if (!x->present || !same(v, x->prev[j])) changed = 1;
                x->last[j] = v;
            }
        }
        if (!changed) continue;
        long off;
        int cnt = -1;
        if (x->present && x->L >= 8) {   /* 稀疏差量: 改动元素少于一半时只存 (下标, 值) */
            int nch = 0;
            for (int j = 0; j < x->L; j++) if (!same(x->last[j], x->prev[j])) nch++;
            if (nch * 2 < x->L) cnt = nch;
        }
        if (cnt >= 0) {
            off = t->np;
            for (int j = 0; j < x->L; j++) if (!same(x->last[j], x->prev[j])) { double pr[2] = { (double)j, x->last[j] }; if (pool_put(t, pr, 2) < 0) { off = -1; break; } }
        } else off = pool_put(t, x->last, x->L);
        x->present = 1;
        memcpy(x->prev, x->last, (size_t)x->L * sizeof(double));
        if (off < 0) continue;
        if (t->nd >= t->cd) {
            long nc = t->cd ? t->cd * 2 : 256;
            Diff *q = (Diff *)realloc(t->d, (size_t)nc * sizeof(Diff));
            if (!q) continue;
            t->d = q; t->cd = nc;
        }
        t->d[t->nd].var = i; t->d[t->nd].cnt = cnt; t->d[t->nd].off = off; t->nd++; st->nd++;
        t->bytes += sizeof(Diff);
    }
    if (t->ns % EM3D_TRACE_SNAP == 0) {   /* 全量快照 */
        if (t->nsn >= t->csn) {
            long nc = t->csn ? t->csn * 2 : 16;
            Snap *q = (Snap *)realloc(t->sn, (size_t)nc * sizeof(Snap));
            if (q) { t->sn = q; t->csn = nc; }
        }
        if (t->nsn < t->csn) {
            Snap *sp = &t->sn[t->nsn];
            sp->step = t->ns; sp->nvar = t->nv;
            sp->off = (long *)malloc((size_t)(t->nv ? t->nv : 1) * sizeof(long));
            if (sp->off) {
                for (int i = 0; i < t->nv; i++) sp->off[i] = t->v[i].present ? pool_put(t, t->v[i].prev, t->v[i].L) : -1;
                st->snap = t->nsn++;
            }
        }
    }
    t->bytes += sizeof(Step);
    t->ns++;
}

const char *em3d_trace_algo(const Em3dTrace *t) { return t->algo; }
const char *em3d_trace_cfg(const Em3dTrace *t) { return t->cfg ? t->cfg : "{}"; }
uint64_t em3d_trace_seed(const Em3dTrace *t) { return t->seed; }
long em3d_trace_nsteps(const Em3dTrace *t) { return t ? t->ns : 0; }
int em3d_trace_degraded(const Em3dTrace *t) { return t->degraded; }
size_t em3d_trace_bytes(const Em3dTrace *t) { return t->bytes; }
const char *em3d_trace_anchor(const Em3dTrace *t, long k) { return (k >= 0 && k < t->ns) ? t->anc[t->s[k].anchor] : ""; }
int em3d_trace_iter(const Em3dTrace *t, long k) { return (k >= 0 && k < t->ns) ? t->s[k].iter : 0; }
int em3d_trace_idx(const Em3dTrace *t, long k) { return (k >= 0 && k < t->ns) ? t->s[k].idx : 0; }
int em3d_trace_nvars(const Em3dTrace *t) { return t->nv; }
const char *em3d_trace_var_name(const Em3dTrace *t, int v) { return (v >= 0 && v < t->nv) ? t->v[v].name : NULL; }
int em3d_trace_var_find(const Em3dTrace *t, const char *name) { return var_find(t, name); }
int em3d_trace_var_len(const Em3dTrace *t, int v) { return (v >= 0 && v < t->nv) ? t->v[v].L : 0; }
int em3d_trace_var_complex(const Em3dTrace *t, int v) { return (v >= 0 && v < t->nv) ? t->v[v].cplx : 0; }
int em3d_trace_var_exact(const Em3dTrace *t, int v) { return (v >= 0 && v < t->nv) ? t->v[v].exact : 0; }

int em3d_trace_changed(const Em3dTrace *t, long k, int v) {
    if (k < 0 || k >= t->ns) return 0;
    for (long j = 0; j < t->s[k].nd; j++) if (t->d[t->s[k].d0 + j].var == v) return 1;
    return 0;
}
/* 第 k 步时变量 v 的全值写进 buf (长度 L): 最近快照 + 之后各步差量; 返回 1 = 已出现 */
static int value_at(const Em3dTrace *t, long k, int v, double *buf) {
    if (k < 0 || k >= t->ns || v < 0 || v >= t->nv || t->nsn <= 0) return 0;
    long lo = 0, hi = t->nsn - 1;
    while (lo < hi) { long m = (lo + hi + 1) / 2; if (t->sn[m].step <= k) lo = m; else hi = m - 1; }
    const Snap *sp = &t->sn[lo];
    int L = t->v[v].L, present = 0;
    if (v < sp->nvar && sp->off[v] >= 0) { memcpy(buf, t->pool + sp->off[v], (size_t)L * sizeof(double)); present = 1; }
    else memset(buf, 0, (size_t)L * sizeof(double));
    for (long s = sp->step + 1; s <= k; s++) {
        const Step *st = &t->s[s];
        for (long j = 0; j < st->nd; j++) {
            const Diff *d = &t->d[st->d0 + j];
            if (d->var != v) continue;
            if (d->cnt < 0) memcpy(buf, t->pool + d->off, (size_t)L * sizeof(double));
            else for (int c = 0; c < d->cnt; c++) { int e = (int)t->pool[d->off + 2 * c]; if (e >= 0 && e < L) buf[e] = t->pool[d->off + 2 * c + 1]; }
            present = 1;
        }
    }
    return present;
}
static double *value_dup(const Em3dTrace *t, long k, int v) {
    if (v < 0 || v >= t->nv) return NULL;
    double *b = (double *)malloc((size_t)(t->v[v].L > 0 ? t->v[v].L : 1) * sizeof(double));
    if (b && !value_at(t, k, v, b)) { free(b); b = NULL; }
    return b;
}
int em3d_trace_get(const Em3dTrace *t, long k, int v, double *out, int cap) {
    double *p = value_dup(t, k, v);
    if (!p) return 0;
    int L = t->v[v].L < cap ? t->v[v].L : cap;
    memcpy(out, p, (size_t)L * sizeof(double));
    free(p);
    return L;
}

static uint64_t fnv(uint64_t h, const void *p, size_t n) {
    const unsigned char *s = (const unsigned char *)p;
    for (size_t i = 0; i < n; i++) { h ^= s[i]; h *= 1099511628211ULL; }
    return h;
}
uint64_t em3d_trace_hash(const Em3dTrace *t) {
    uint64_t h = 1469598103934665603ULL;
    for (long k = 0; k < t->ns; k++) {
        const Step *st = &t->s[k];
        h = fnv(h, t->anc[st->anchor], strlen(t->anc[st->anchor]) + 1);
        h = fnv(h, &st->iter, sizeof st->iter); h = fnv(h, &st->idx, sizeof st->idx);
        for (long j = 0; j < st->nd; j++) {
            const Diff *d = &t->d[st->d0 + j];
            h = fnv(h, t->v[d->var].name, strlen(t->v[d->var].name) + 1);
            int nn = d->cnt < 0 ? t->v[d->var].L : 2 * d->cnt;
            h = fnv(h, &d->cnt, sizeof d->cnt);
            for (int e = 0; e < nn; e++) { double x = t->pool[d->off + e]; if (x == 0) x = 0; h = fnv(h, &x, sizeof x); }
        }
    }
    return h;
}

/* ---- 条件断点表达式 ---- */
static const char *skip_ws(const char *p) { while (*p && isspace((unsigned char)*p)) p++; return p; }
static int term_value(const Em3dTrace *t, long k, const char **pp, double *out) {
    const char *p = skip_ws(*pp);
    char fn[48] = "", name[48] = "";
    int has_idx = 0; long ix = 0;
    size_t n = 0;
    while (isalnum((unsigned char)p[n]) || p[n] == '_' || p[n] == '.' || p[n] == '#') n++;
    if (!n || n >= sizeof name) return -1;
    memcpy(name, p, n); name[n] = 0; p += n;
    p = skip_ws(p);
    if (*p == '(') {   /* 函数 */
        snprintf(fn, sizeof fn, "%s", name);
        p = skip_ws(p + 1);
        n = 0;
        while (isalnum((unsigned char)p[n]) || p[n] == '_' || p[n] == '.' || p[n] == '#') n++;
        if (!n || n >= sizeof name) return -1;
        memcpy(name, p, n); name[n] = 0; p = skip_ws(p + n);
        if (*p == '[') { char *e; ix = strtol(p + 1, &e, 10); p = skip_ws(e); if (*p != ']') return -1; p = skip_ws(p + 1); has_idx = 1; }
        if (*p != ')') return -1;
        p++;
    } else if (*p == '[') {
        char *e; ix = strtol(p + 1, &e, 10); p = skip_ws(e);
        if (*p != ']') return -1;
        p++; has_idx = 1;
    }
    *pp = p;
    if (!fn[0] && !has_idx) {
        if (!strcmp(name, "iter")) { *out = em3d_trace_iter(t, k); return 1; }
        if (!strcmp(name, "idx")) { *out = em3d_trace_idx(t, k); return 1; }
        if (!strcmp(name, "step")) { *out = (double)k; return 1; }
    }
    if (fn[0] && strcmp(fn, "max_abs") && strcmp(fn, "sum") && strcmp(fn, "abs")) return -1;
    int v = var_find(t, name);
    double *val = value_dup(t, k, v);
    if (!val) return 0;
    int L = t->v[v].L, r = 1;
    if (!strcmp(fn, "max_abs") || !strcmp(fn, "sum")) {
        double acc = 0;
        for (int i = 0; i < L; i++) acc = !strcmp(fn, "sum") ? acc + val[i] : fmax(acc, fabs(val[i]));
        *out = acc;
    } else if (has_idx && (ix < 0 || ix >= L)) r = 0;
    else { double x = val[has_idx ? ix : 0]; *out = !strcmp(fn, "abs") ? fabs(x) : x; }
    free(val);
    return r;
}
static int cmp_eval(const Em3dTrace *t, long k, const char **pp) {
    double a, b;
    int r = term_value(t, k, pp, &a);
    if (r < 0) return -1;
    const char *p = skip_ws(*pp);
    int op = 0;
    if (!strncmp(p, "==", 2)) { op = 1; p += 2; } else if (!strncmp(p, "!=", 2)) { op = 2; p += 2; }
    else if (!strncmp(p, "<=", 2)) { op = 3; p += 2; } else if (!strncmp(p, ">=", 2)) { op = 4; p += 2; }
    else if (*p == '<') { op = 5; p++; } else if (*p == '>') { op = 6; p++; }
    else return -1;
    char *e; b = strtod(p, &e);
    if (e == p) return -1;
    *pp = e;
    if (r == 0) return 0;
    switch (op) { case 1: return a == b; case 2: return a != b; case 3: return a <= b; case 4: return a >= b; case 5: return a < b; default: return a > b; }
}
int em3d_trace_eval(const Em3dTrace *t, long k, const char *expr) {
    if (!t || !expr) return -1;
    const char *p = expr;
    int acc = cmp_eval(t, k, &p);
    if (acc < 0) return -1;
    for (;;) {
        p = skip_ws(p);
        if (!*p) return acc;
        int is_and;
        if (!strncmp(p, "&&", 2)) is_and = 1; else if (!strncmp(p, "||", 2)) is_and = 0; else return -1;
        p += 2;
        int r = cmp_eval(t, k, &p);
        if (r < 0) return -1;
        acc = is_and ? (acc && r) : (acc || r);
    }
}

/* ---- 逐步对拍 ---- */
long em3d_trace_diff(const Em3dTrace *a, const Em3dTrace *b, double atol, double rtol, int *var, int *elem) {
    if (var) *var = -1;
    if (elem) *elem = -1;
    long n = a->ns < b->ns ? a->ns : b->ns;
    for (long k = 0; k < n; k++) {
        if (strcmp(em3d_trace_anchor(a, k), em3d_trace_anchor(b, k)) || a->s[k].iter != b->s[k].iter || a->s[k].idx != b->s[k].idx)
            return k;
        /* 之前各步状态一致, 只需比较本步任一方改动过的变量 */
        for (int pass = 0; pass < 2; pass++) {
            const Em3dTrace *x = pass ? b : a;
            const Step *st = &x->s[k];
            for (long j = 0; j < st->nd; j++) {
                const char *nm = x->v[x->d[st->d0 + j].var].name;
                int va = var_find(a, nm), vb = var_find(b, nm);
                if (va < 0 || vb < 0) continue;
                double *pa = value_dup(a, k, va), *pb = value_dup(b, k, vb);
                if (!pa || !pb || a->v[va].L != b->v[vb].L) { free(pa); free(pb); if (var) *var = va; return k; }
                int exact = a->v[va].exact && b->v[vb].exact, bad = -1;
                for (int e = 0; e < a->v[va].L && bad < 0; e++) {
                    int ok = exact ? same(pa[e], pb[e]) : (same(pa[e], pb[e]) || fabs(pa[e] - pb[e]) <= atol + rtol * fabs(pb[e]));
                    if (!ok) bad = e;
                }
                free(pa); free(pb);
                if (bad >= 0) { if (var) *var = va; if (elem) *elem = bad; return k; }
            }
        }
    }
    return a->ns == b->ns ? -1 : n;
}

/* ---- JSON ---- */
static void jnum(FILE *f, double v) {
    if (v != v || isinf(v)) { fputs("null", f); return; }
    char b[40]; em3d_fmt_double(b, sizeof b, v); fputs(b, f);
}
int em3d_trace_save_json(const Em3dTrace *t, const char *path) {
    FILE *f = fopen(path, "wb");
    if (!f) return -1;
    fprintf(f, "{\"format\":\"em3d-trace-1\",\"algo\":\"%s\",\"seed\":%llu,\"hash\":\"%016llx\",\"degraded\":%d,\"cfg\":%s,\"vars\":[",
            t->algo, (unsigned long long)t->seed, (unsigned long long)em3d_trace_hash(t), t->degraded, t->cfg && *t->cfg ? t->cfg : "{}");
    for (int i = 0; i < t->nv; i++)
        fprintf(f, "%s{\"name\":\"%s\",\"len\":%d,\"complex\":%d,\"exact\":%d}", i ? "," : "", t->v[i].name, t->v[i].L, t->v[i].cplx, t->v[i].exact);
    fputs("],\"steps\":[", f);
    for (long k = 0; k < t->ns; k++) {
        const Step *st = &t->s[k];
        fprintf(f, "%s\n{\"a\":\"%s\",\"it\":%d,\"i\":%d", k ? "," : "", t->anc[st->anchor], st->iter, st->idx);
        for (int pass = 0; pass < 2; pass++) {   /* d: 全量值; p: 稀疏 [下标, 值, 下标, 值, ...] */
            fputs(pass ? ",\"p\":{" : ",\"d\":{", f);
            int first = 1;
            for (long j = 0; j < st->nd; j++) {
                const Diff *d = &t->d[st->d0 + j];
                if ((d->cnt >= 0) != pass) continue;
                fprintf(f, "%s\"%d\":[", first ? "" : ",", d->var);
                first = 0;
                int nn = d->cnt < 0 ? t->v[d->var].L : 2 * d->cnt;
                for (int e = 0; e < nn; e++) { if (e) fputc(',', f); jnum(f, t->pool[d->off + e]); }
                fputc(']', f);
            }
            fputc('}', f);
        }
        fputc('}', f);
    }
    fputs("\n]}\n", f);
    return fclose(f) ? -1 : 0;
}
