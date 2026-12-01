/* 3D 引擎并行化验证: 确定性 / 加速比 / 可视化 / 取消 / 内存。
   线程数由 rt3.c 内部 setter rt3_set_threads 控制 (不在 rt3.h 中导出),
   亦可用 EM3D_THREADS 环境变量; 本测试用 setter 精确指定 1/2/4/8。

   构建 (--wrap 用于统计 malloc/free 是否配平):
   gcc -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -Isrc3 -DUNICODE -D_UNICODE \
       tests/test_perf.c tests/stub_scene.c src3/rt3.c -o test_perf.exe \
       -lgdi32 -luser32 -Wl,--wrap=malloc,--wrap=free,--wrap=calloc,--wrap=realloc */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "rt3.h"

void rt3_set_threads(int n);
int  rt3_get_threads(void);

/* ---------------- malloc/free 计数 (--wrap) ---------------- */
extern void *__real_malloc(size_t);
extern void  __real_free(void *);
extern void *__real_calloc(size_t, size_t);
extern void *__real_realloc(void *, size_t);
static long g_live = 0, g_nalloc = 0, g_nfree = 0;

void *__wrap_malloc(size_t n) {
    void *p = __real_malloc(n);
    if (p) { g_live++; g_nalloc++; }
    return p;
}
void *__wrap_calloc(size_t a, size_t b) {
    void *p = __real_calloc(a, b);
    if (p) { g_live++; g_nalloc++; }
    return p;
}
void *__wrap_realloc(void *q, size_t n) {
    void *p = __real_realloc(q, n);
    if (!q) { if (p) { g_live++; g_nalloc++; } }
    else if (!p && n == 0) { g_live--; g_nfree++; }
    return p;
}
void __wrap_free(void *p) {
    if (p) { g_live--; g_nfree++; }
    __real_free(p);
}

/* ---------------- 断言 ---------------- */
static int fails = 0;
static void chk(const char *name, int ok, const char *detail) {
    printf("[%s] %-34s %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) fails++;
}

static Rt3Cfg base_cfg(void) {
    Rt3Cfg c;
    memset(&c, 0, sizeof c);
    c.tx        = v3(20.0f, 100.0f, 1.5f);
    c.freq_ghz  = 2.4f;
    c.tx_dbm    = 30.0f;
    c.nrays     = 8000;
    c.max_ref   = 4;
    c.max_trans = 3;
    c.pol       = 0;
    c.coherent  = 0;
    c.capture   = 1.0f;
    c.thresh_db = -70.0f;
    c.rx_h      = 1.5f;
    return c;
}

static V3 find_free(const Scene *s, float h) {
    V3 best = v3(s->size * 0.5f, s->size * 0.5f, h);
    float bd = 1e30f;
    for (int j = 0; j < 80; j++)
        for (int i = 0; i < 80; i++) {
            V3 p = v3(((float)i + 0.5f) * s->size / 80.0f,
                      ((float)j + 0.5f) * s->size / 80.0f, h);
            if (scene_inside(s, p)) continue;
            float dx = p.x - s->size * 0.5f, dy = p.y - s->size * 0.5f;
            float d = dx * dx + dy * dy;
            if (d < bd) { bd = d; best = p; }
        }
    return best;
}

/* ---------------- 结果快照 (逐位比较用) ---------------- */
typedef struct {
    int    n, nseg;
    float *pl, *prx;
    int   *nray;
    Seg3  *seg;
    long long hits, nodes;
    float  ms;
} Snap;

static Snap grab(Rt3 *r) {
    Snap s;
    memset(&s, 0, sizeof s);
    Rx3 *rx = rt3_rx(r);
    Viz3 *v = rt3_viz(r);
    const Rt3Stats *st = rt3_stats(r);
    s.n = rx->n;
    s.pl   = (float *)malloc((size_t)s.n * sizeof(float));
    s.prx  = (float *)malloc((size_t)s.n * sizeof(float));
    s.nray = (int *)malloc((size_t)s.n * sizeof(int));
    memcpy(s.pl, rx->pl, (size_t)s.n * sizeof(float));
    memcpy(s.prx, rx->prx, (size_t)s.n * sizeof(float));
    memcpy(s.nray, rx->nray, (size_t)s.n * sizeof(int));
    s.nseg = (int)v->nseg;
    s.seg  = (Seg3 *)malloc((size_t)(s.nseg ? s.nseg : 1) * sizeof(Seg3));
    memcpy(s.seg, v->seg, (size_t)s.nseg * sizeof(Seg3));
    s.hits = st->hits; s.nodes = st->nodes; s.ms = st->elapsed_ms;
    return s;
}

static void snap_free(Snap *s) {
    free(s->pl); free(s->prx); free(s->nray); free(s->seg);
    memset(s, 0, sizeof *s);
}

/* pl/prx 用 memcmp 做逐位比较 (含 NAN 位模式); Seg3 有尾部填充, 按字段比。 */
static int snap_eq(const Snap *a, const Snap *b, char *buf, size_t cap) {
    const char *why = NULL;
    if (a->n != b->n) why = "接收点数不同";
    else if (memcmp(a->pl, b->pl, (size_t)a->n * sizeof(float))) why = "pl[] 逐位不同";
    else if (memcmp(a->prx, b->prx, (size_t)a->n * sizeof(float))) why = "prx[] 逐位不同";
    else if (memcmp(a->nray, b->nray, (size_t)a->n * sizeof(int))) why = "nray[] 不同";
    else if (a->hits != b->hits) why = "hits 不同";
    else if (a->nodes != b->nodes) why = "nodes 不同";
    else if (a->nseg != b->nseg) why = "nseg 不同";
    else {
        for (int i = 0; i < a->nseg; i++) {
            const Seg3 *x = &a->seg[i], *y = &b->seg[i];
            if (x->ax != y->ax || x->ay != y->ay || x->az != y->az ||
                x->bx != y->bx || x->by != y->by || x->bz != y->bz ||
                x->db != y->db || x->depth != y->depth) { why = "可视化段不同"; break; }
        }
    }
    if (why) { snprintf(buf, cap, "%s", why); return 0; }
    snprintf(buf, cap, "%d 点 pl/prx/nray + hits=%lld + %d 段 全部逐位相同",
             a->n, a->hits, a->nseg);
    return 1;
}

/* 同一场景同一配置, 遍历线程数, 与 1 线程基准逐位比较; 返回最慢/最快耗时。 */
static void sweep(const char *name, const Scene *sc, const Rt3Cfg *c, int res,
                  const int *tl, int ntl, float *ms_out) {
    Snap base;
    memset(&base, 0, sizeof base);
    char buf[600], det[256];
    int ok = 1;
    float t1 = 0, tn = 0;
    for (int i = 0; i < ntl; i++) {
        rt3_set_threads(tl[i]);
        Rt3 *r = rt3_create(sc, c);
        rt3_rx_grid(r, res, c->rx_h);
        rt3_run(r, NULL);            /* 预热: 缓存/分配器 */
        rt3_run(r, NULL);
        Snap s = grab(r);
        if (i == 0) { base = s; t1 = s.ms; printf("       T=%d: %.0f ms (基准)\n", tl[i], s.ms); }
        else {
            if (!snap_eq(&base, &s, det, sizeof det)) ok = 0;
            if (i == ntl - 1) tn = s.ms;
            snprintf(buf, sizeof buf, "T=%d: %.0f ms, %s", tl[i], s.ms, det);
            printf("       %s\n", buf);
            snap_free(&s);
        }
        rt3_destroy(r);
    }
    snprintf(buf, sizeof buf, "T=%d %.0f ms -> T=%d %.0f ms, 加速 %.2fx, %s",
             tl[0], t1, tl[ntl - 1], tn, tn > 0 ? t1 / tn : 0.0,
             ok ? "逐位相同" : "存在差异");
    chk(name, ok, buf);
    if (ms_out) { ms_out[0] = t1; ms_out[1] = tn; }
    snap_free(&base);
}

/* ---------------- 取消辅助线程 ---------------- */
typedef struct { volatile LONG *flag; DWORD delay; } Canceller;
static DWORD WINAPI cancel_later(LPVOID p) {
    Canceller *c = (Canceller *)p;
    Sleep(c->delay);
    InterlockedExchange(c->flag, 1);
    return 0;
}

int main(void) {
    char buf[256], det[256];
    long live0 = g_live;
    Scene sc;
    const int tl[] = { 1, 2, 4, 8 };

    /* --- 1. 线程数控制: setter / 环境变量 / 钳制 --- */
    rt3_set_threads(4);
    int ok_set = rt3_get_threads() == 4;
    rt3_set_threads(1000);
    int ok_hi = rt3_get_threads() == 32;
    rt3_set_threads(-5);
    int ok_lo = rt3_get_threads() >= 1 && rt3_get_threads() <= 32;
    rt3_set_threads(0);
    _putenv("EM3D_THREADS=3");
    int ok_env = rt3_get_threads() == 3;
    _putenv("EM3D_THREADS=");
    rt3_set_threads(0);
    SYSTEM_INFO si; GetSystemInfo(&si);
    int want = (int)si.dwNumberOfProcessors;
    if (want < 1) want = 1;
    if (want > 32) want = 32;
    int ok_cpu = rt3_get_threads() == want;
    snprintf(buf, sizeof buf, "setter=4/钳制[1,32]/EM3D_THREADS=3/默认=%d 核", want);
    chk("线程数控制与钳制", ok_set && ok_hi && ok_lo && ok_env && ok_cpu, buf);

    /* --- 2. 确定性 + 加速比: 密集场景 功率叠加 --- */
    scene_init(&sc, 200.0f);
    scene_generate(&sc, SC_RANDOM, 99u, 1.0f);
    Rt3Cfg c = base_cfg();
    c.tx = find_free(&sc, 1.5f);
    float ms[2] = { 0, 0 };
    sweep("确定性 8000射线x10000点 功率", &sc, &c, 100, tl, 4, ms);
    snprintf(buf, sizeof buf, "1 线程 %.0f ms vs %d 线程 %.0f ms = %.2fx (%d 三角形)",
             ms[0], tl[3], ms[1], ms[0] > 0 ? ms[0] / ms[1] : 0.0, sc.ntri);
    chk("加速比 > 2x", ms[1] > 0 && ms[0] / ms[1] > 2.0f, buf);

    /* --- 2b. 默认逻辑核心数 (GetSystemInfo) 下的加速比 --- */
    rt3_set_threads(0);
    int ncpu = rt3_get_threads();
    float d1 = 0, dn = 0;
    rt3_set_threads(1);
    Rt3 *r1 = rt3_create(&sc, &c);
    rt3_rx_grid(r1, 100, 1.5f);
    rt3_run(r1, NULL); rt3_run(r1, NULL);
    d1 = rt3_stats(r1)->elapsed_ms;
    rt3_destroy(r1);
    rt3_set_threads(0);
    Rt3 *rn = rt3_create(&sc, &c);
    rt3_rx_grid(rn, 100, 1.5f);
    rt3_run(rn, NULL); rt3_run(rn, NULL);
    dn = rt3_stats(rn)->elapsed_ms;
    rt3_destroy(rn);
    snprintf(buf, sizeof buf, "1 线程 %.0f ms vs 默认 %d 线程 %.0f ms = %.2fx",
             d1, ncpu, dn, dn > 0 ? d1 / dn : 0.0);
    chk("默认核心数加速比", dn > 0 && d1 / dn > 2.0f, buf);

    /* --- 3. 确定性: 相干叠加 (复数加法顺序敏感) --- */
    c.coherent = 1;
    sweep("确定性 8000射线x10000点 相干", &sc, &c, 100, tl, 4, NULL);
    c.coherent = 0;

    /* --- 4. 确定性: 大网格 (chunk 数被内存预算压到 32) --- */
    Rt3Cfg c2 = base_cfg();
    c2.tx = c.tx;
    c2.nrays = 3000;
    sweep("确定性 3000射线x48400点", &sc, &c2, 220, tl, 4, NULL);

    /* --- 5. 确定性: 小网格 (chunk 数 500, 远多于线程) --- */
    Rt3Cfg c3 = base_cfg();
    c3.tx = c.tx;
    c3.nrays = 2000;
    c3.max_ref = 3; c3.max_trans = 2;
    sweep("确定性 2000射线x1600点", &sc, &c3, 40, tl, 4, NULL);

    /* --- 6. 线程数 > chunk 数 / 极小配置 --- */
    Rt3Cfg c4 = base_cfg();
    c4.tx = c.tx;
    c4.nrays = 16;
    const int tl2[] = { 1, 32 };
    sweep("确定性 nrays=16 (T 钳到 chunk)", &sc, &c4, 8, tl2, 2, NULL);

    /* --- 7. 可视化缓冲多线程不变量 --- */
    rt3_set_threads(8);
    Rt3 *r = rt3_create(&sc, &c);
    rt3_rx_grid(r, 100, 1.5f);
    rt3_run(r, NULL);
    Viz3 *vz = rt3_viz(r);
    int bad = 0, degen = 0;
    for (int i = 0; i < vz->nseg; i++) {
        const Seg3 *s = &vz->seg[i];
        if (s->depth > c.max_ref + c.max_trans) bad++;
        if (s->db > 0.01f) bad++;
        float dx = s->bx - s->ax, dy = s->by - s->ay, dz = s->bz - s->az;
        if (!(dx * dx + dy * dy + dz * dz > 0.0f)) degen++;
        if (!(s->db == s->db)) bad++;
    }
    int vok = vz->nseg > 0 && vz->nseg <= vz->cap && vz->nseg == vz->nfill;
    snprintf(buf, sizeof buf, "T=8 nseg=%d/%d nfill=%d 非法段=%d 退化段=%d",
             (int)vz->nseg, vz->cap, vz->nfill, bad, degen);
    chk("多线程可视化缓冲合法", vok && bad == 0 && degen == 0, buf);

    /* --- 8. 同一对象重复 run (缓冲复用) 逐位一致 --- */
    Snap a = grab(r);
    rt3_run(r, NULL);
    Snap b = grab(r);
    int same = snap_eq(&a, &b, det, sizeof det);
    chk("同对象重复 run 一致", same, det);
    snap_free(&a); snap_free(&b);
    rt3_destroy(r);

    /* --- 9. 取消: 预置标志 (多线程) --- */
    rt3_set_threads(8);
    r = rt3_create(&sc, &c);
    rt3_rx_grid(r, 100, 1.5f);
    volatile LONG cancel = 1;
    rt3_run(r, &cancel);
    const Rt3Stats *st = rt3_stats(r);
    snprintf(buf, sizeof buf, "T=8 预置取消 nodes=%lld, %.1f ms", st->nodes, st->elapsed_ms);
    chk("多线程预置取消立即生效", st->nodes < 2000 && st->elapsed_ms < 200.0f, buf);
    rt3_destroy(r);

    /* --- 10. 取消: 运行中由其它线程置位 --- */
    rt3_set_threads(4);
    r = rt3_create(&sc, &c);
    rt3_rx_grid(r, 100, 1.5f);
    volatile LONG cancel2 = 0;
    Canceller cc = { &cancel2, 60 };
    HANDLE hc = CreateThread(NULL, 0, cancel_later, &cc, 0, NULL);
    rt3_run(r, &cancel2);
    if (hc) { WaitForSingleObject(hc, INFINITE); CloseHandle(hc); }
    st = rt3_stats(r);
    snprintf(buf, sizeof buf, "T=4 运行中 60ms 置位: %.0f ms 返回, nodes=%lld",
             st->elapsed_ms, st->nodes);
    chk("多线程运行中取消及时退出", st->elapsed_ms < 500.0f && st->nodes > 0, buf);
    rt3_destroy(r);
    scene_free(&sc);

    /* --- 11. 内存: 反复 create/run/重设接收点/destroy, 计数配平 --- */
    long before = g_live;
    scene_init(&sc, 200.0f);
    scene_generate(&sc, SC_CITY, 7u, 0.8f);
    c = base_cfg();
    c.tx = find_free(&sc, 1.5f);
    c.nrays = 1500;
    const int tl3[] = { 1, 3, 8 };
    for (int rep = 0; rep < 3; rep++) {
        for (int i = 0; i < 3; i++) {
            rt3_set_threads(tl3[i]);
            r = rt3_create(&sc, &c);
            rt3_rx_grid(r, 20 + rep * 15, 1.5f);
            rt3_run(r, NULL);
            rt3_rx_route(r, v3(30, 100, 1.5f), v3(190, 100, 1.5f), 40 + rep);
            rt3_run(r, NULL);
            rt3_destroy(r);
        }
    }
    scene_free(&sc);
    rt3_set_threads(0);
    snprintf(buf, sizeof buf, "9 轮 create/run/destroy: 存活块 %ld -> %ld, alloc=%ld free=%ld",
             before, g_live, g_nalloc, g_nfree);
    chk("无内存泄漏 (malloc/free 配平)", g_live == before, buf);

    snprintf(buf, sizeof buf, "全程存活块 %ld (基线 %ld)", g_live, live0);
    chk("测试自身无泄漏", g_live == live0, buf);

    printf("\n%s (%d 项失败)\n", fails ? "存在失败" : "全部通过", fails);
    return fails ? 1 : 0;
}