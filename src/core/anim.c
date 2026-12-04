/* anim.c — 动画引擎: 探针总线、时间轴、JSON 转储/回放、VCD 导入、单文件 HTML 播放器 (见 em3d/anim.h) */
#include "em3d/anim.h"
#include "em3d/json.h"
#include "em3d/platform.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#define ANIM_NAME_MAX 64
#define ANIM_MAX_TRACKS 64

typedef struct {
    char     name[ANIM_NAME_MAX];
    char     unit[16];
    AnimKind kind;
    int      n, rows;
    AnimView view;
} Track;

typedef struct {
    double  t;
    char   *caption;
    double *data[ANIM_MAX_TRACKS];   /* NULL = 本帧未写 (取帧时会被采样保持填上) */
} Frame;

struct AnimBus {
    int    ntr;
    Track  tr[ANIM_MAX_TRACKS];
    int    cap;
    Frame *fr;          /* 环形 */
    long   head;        /* 最旧帧在环中的位置 */
    long   count;
    long   first_abs;   /* 最旧帧绝对序号 */
    long   dropped;
    AnimTimeBase tb;
    char   unit[16];
};

static void frame_free(Frame *f, int ntr) {
    free(f->caption); f->caption = NULL;
    for (int i = 0; i < ntr; i++) { free(f->data[i]); f->data[i] = NULL; }
}
static Frame *ring(const AnimBus *b, long i) { return &b->fr[(b->head + i) % b->cap]; }

AnimBus *anim_bus_new(int max_frames) {
    if (max_frames < 1) max_frames = 1;
    AnimBus *b = (AnimBus *)calloc(1, sizeof *b);
    if (!b) return NULL;
    b->fr = (Frame *)calloc((size_t)max_frames, sizeof(Frame));
    if (!b->fr) { free(b); return NULL; }
    b->cap = max_frames;
    strcpy(b->unit, "frame");
    return b;
}
void anim_bus_clear(AnimBus *b) {
    if (!b) return;
    for (long i = 0; i < b->count; i++) frame_free(ring(b, i), b->ntr);
    b->head = b->count = b->first_abs = b->dropped = 0;
    b->ntr = 0;
    b->tb = ANIM_TB_SAMPLE; strcpy(b->unit, "frame");
}
void anim_bus_free(AnimBus *b) {
    if (!b) return;
    anim_bus_clear(b);
    free(b->fr); free(b);
}
void anim_bus_set_timebase(AnimBus *b, AnimTimeBase tb, const char *unit) {
    b->tb = tb;
    snprintf(b->unit, sizeof b->unit, "%s", unit ? unit : "frame");
}
AnimTimeBase anim_bus_timebase(const AnimBus *b) { return b->tb; }
const char *anim_bus_unit(const AnimBus *b) { return b->unit; }

int anim_bus_find(const AnimBus *b, const char *name) {
    for (int i = 0; i < b->ntr; i++) if (!strcmp(b->tr[i].name, name)) return i;
    return -1;
}
int anim_bus_track(AnimBus *b, const char *name, AnimKind kind, int n, AnimView view, int rows, const char *unit) {
    if (!b || !name || !*name || n < 1 || n > (1 << 22) || (int)view < 0 || view >= ANIM_VIEW_COUNT) return -1;
    int k = anim_bus_find(b, name);
    if (k >= 0) return (b->tr[k].n == n && b->tr[k].kind == kind) ? k : -1;
    if (b->ntr >= ANIM_MAX_TRACKS || strlen(name) >= ANIM_NAME_MAX) return -1;
    Track *t = &b->tr[b->ntr];
    memset(t, 0, sizeof *t);
    snprintf(t->name, sizeof t->name, "%s", name);
    snprintf(t->unit, sizeof t->unit, "%s", unit ? unit : "");
    t->kind = kind; t->n = n; t->view = view; t->rows = rows > 0 ? rows : 0;
    return b->ntr++;
}
int anim_bus_set_view(AnimBus *b, int tr, AnimView view, int rows) {
    if (!b || tr < 0 || tr >= b->ntr || (int)view < 0 || view >= ANIM_VIEW_COUNT) return -1;
    b->tr[tr].view = view; b->tr[tr].rows = rows > 0 ? rows : 0;
    return 0;
}
int anim_bus_ntracks(const AnimBus *b) { return b->ntr; }
const char *anim_bus_track_name(const AnimBus *b, int tr) { return (tr >= 0 && tr < b->ntr) ? b->tr[tr].name : NULL; }
int anim_bus_track_info(const AnimBus *b, int tr, AnimKind *kind, int *n, AnimView *view, int *rows, const char **unit) {
    if (tr < 0 || tr >= b->ntr) return -1;
    const Track *t = &b->tr[tr];
    if (kind) *kind = t->kind;
    if (n) *n = t->n;
    if (view) *view = t->view;
    if (rows) *rows = t->rows;
    if (unit) *unit = t->unit;
    return 0;
}

static size_t track_len(const Track *t) { return (size_t)t->n * (t->kind == ANIM_COMPLEX ? 2u : 1u); }

long anim_bus_frame(AnimBus *b, double t, const char *caption) {
    if (b->count == b->cap) {   /* 丢最旧帧; 把它的数据补到下一帧缺失的轨道上, 保证采样保持语义不变 */
        Frame *old = ring(b, 0);
        if (b->count > 1) {
            Frame *nx = ring(b, 1);
            for (int i = 0; i < b->ntr; i++) if (!nx->data[i] && old->data[i]) { nx->data[i] = old->data[i]; old->data[i] = NULL; }
        }
        frame_free(old, b->ntr);
        b->head = (b->head + 1) % b->cap; b->count--; b->first_abs++; b->dropped++;
    }
    Frame *f = ring(b, b->count);
    memset(f, 0, sizeof *f);
    f->t = t;
    if (caption && *caption) {
        size_t L = strlen(caption);
        f->caption = (char *)malloc(L + 1);
        if (f->caption) memcpy(f->caption, caption, L + 1);
    }
    b->count++;
    return b->first_abs + b->count - 1;
}

static double *cur_slot(AnimBus *b, int tr) {
    if (!b->count || tr < 0 || tr >= b->ntr) return NULL;
    Frame *f = ring(b, b->count - 1);
    size_t L = track_len(&b->tr[tr]);
    if (!f->data[tr]) {
        f->data[tr] = (double *)calloc(L, sizeof(double));
        if (!f->data[tr]) return NULL;
        /* 先用上一帧的值填, 部分写入时其余元素保持 */
        if (b->count > 1) {
            int n; const double *p = anim_bus_get(b, b->count - 2, tr, &n);
            if (p) memcpy(f->data[tr], p, L * sizeof(double));
        }
    }
    return f->data[tr];
}
int anim_bus_put(AnimBus *b, int tr, const double *data, int n) {
    double *d = cur_slot(b, tr);
    if (!d || !data || n < 0) return -1;
    const Track *t = &b->tr[tr];
    if (n > t->n) n = t->n;
    memcpy(d, data, (size_t)n * (t->kind == ANIM_COMPLEX ? 2u : 1u) * sizeof(double));
    return 0;
}
int anim_bus_put_f(AnimBus *b, int tr, const float *data, int n) {
    double *d = cur_slot(b, tr);
    if (!d || !data || n < 0) return -1;
    const Track *t = &b->tr[tr];
    if (n > t->n) n = t->n;
    size_t L = (size_t)n * (t->kind == ANIM_COMPLEX ? 2u : 1u);
    for (size_t i = 0; i < L; i++) d[i] = data[i];
    return 0;
}
int anim_bus_put1(AnimBus *b, int tr, double v) { return anim_bus_put(b, tr, &v, 1); }

long anim_bus_nframes(const AnimBus *b) { return b->count; }
long anim_bus_first(const AnimBus *b) { return b->first_abs; }
long anim_bus_dropped(const AnimBus *b) { return b->dropped; }
const double *anim_bus_get(const AnimBus *b, long i, int tr, int *n) {
    if (n) *n = 0;
    if (i < 0 || i >= b->count || tr < 0 || tr >= b->ntr) return NULL;
    for (long k = i; k >= 0; k--) {   /* 采样保持: 向前找最近一次写入 */
        const Frame *f = ring(b, k);
        if (f->data[tr]) { if (n) *n = b->tr[tr].n; return f->data[tr]; }
    }
    return NULL;
}
double anim_bus_time(const AnimBus *b, long i) { return (i >= 0 && i < b->count) ? ring(b, i)->t : NAN; }
const char *anim_bus_caption(const AnimBus *b, long i) {
    return (i >= 0 && i < b->count && ring(b, i)->caption) ? ring(b, i)->caption : "";
}

int anim_bus_set_caption(AnimBus *b, long i, const char *caption) {
    if (i < 0 || i >= b->count) return -1;
    Frame *f = ring(b, i);
    free(f->caption); f->caption = NULL;
    if (caption && *caption) {
        size_t L = strlen(caption);
        f->caption = (char *)malloc(L + 1);
        if (!f->caption) return -1;
        memcpy(f->caption, caption, L + 1);
    }
    return 0;
}

static uint64_t fnv(uint64_t h, const void *p, size_t n) {
    const unsigned char *s = (const unsigned char *)p;
    for (size_t i = 0; i < n; i++) { h ^= s[i]; h *= 1099511628211ULL; }
    return h;
}
static uint64_t fnv_d(uint64_t h, double v) {
    if (v == 0) v = 0;              /* -0 与 +0 同哈希 */
    if (isnan(v)) v = NAN;          /* 规范化 NaN */
    return fnv(h, &v, sizeof v);
}
uint64_t anim_bus_hash(const AnimBus *b) {
    uint64_t h = 1469598103934665603ULL;
    for (int k = 0; k < b->ntr; k++) h = fnv(h, b->tr[k].name, strlen(b->tr[k].name) + 1);
    for (long i = 0; i < b->count; i++) {
        h = fnv_d(h, anim_bus_time(b, i));
        const char *c = anim_bus_caption(b, i);
        h = fnv(h, c, strlen(c) + 1);
        for (int k = 0; k < b->ntr; k++) {
            int n; const double *p = anim_bus_get(b, i, k, &n);
            size_t L = p ? track_len(&b->tr[k]) : 0;
            for (size_t j = 0; j < L; j++) h = fnv_d(h, p[j]);
        }
    }
    return h;
}

/* ---- 引擎探针适配 ---- */
static void nr_sink_fn(void *user, const char *name, int dtype, int ndim, const int *shape, const void *data) {
    AnimBus *b = (AnimBus *)user;
    long n = 1;
    for (int i = 0; i < ndim; i++) n *= shape[i];
    if (n < 1 || n > (1 << 22)) return;
    int cplx = (dtype == 4 || dtype == 5);
    int tr = anim_bus_track(b, name, cplx ? ANIM_COMPLEX : ANIM_REAL, (int)n,
                            cplx ? ANIM_VIEW_SCATTER : (dtype == 0 ? ANIM_VIEW_BITS : ANIM_VIEW_LINE), 0, "");
    if (tr < 0) return;
    double *d = cur_slot(b, tr);
    if (!d) return;
    size_t L = (size_t)n * (cplx ? 2u : 1u);
    for (size_t i = 0; i < L; i++) {
        switch (dtype) {
        case 0: d[i] = ((const uint8_t *)data)[i]; break;
        case 1: d[i] = ((const int32_t *)data)[i]; break;
        case 2: case 4: d[i] = ((const float *)data)[i]; break;
        default: d[i] = ((const double *)data)[i]; break;
        }
    }
}
NrProbeSink anim_bus_nr_sink(AnimBus *b) { NrProbeSink s; s.fn = nr_sink_fn; s.user = b; return s; }

/* ---- JSON ---- */
static const char *VIEW_NAMES[ANIM_VIEW_COUNT] = { "line", "scatter", "bits", "bar", "heat", "scalar" };
static const char *TB_NAMES[] = { "sample", "symbol", "slot", "iter", "cycle", "param" };

static void json_str(FILE *f, const char *s) {
    fputc('"', f);
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') { fputc('\\', f); fputc(c, f); }
        else if (c == '\n') fputs("\\n", f);
        else if (c < 0x20) fprintf(f, "\\u%04x", c);
        else if (c == '<') fputs("\\u003c", f);   /* 内嵌到 HTML <script> 时不会提前闭合 */
        else fputc(c, f);
    }
    fputc('"', f);
}
static void json_num(FILE *f, double v) {
    if (isnan(v) || isinf(v)) { fputs("null", f); return; }
    char buf[40];
    em3d_fmt_double(buf, sizeof buf, v);   /* 最短往返 */
    fputs(buf, f);
}
int anim_bus_write_json(const AnimBus *b, FILE *f, const char *header_json) {
    fprintf(f, "{\"format\":\"em3d-anim-1\",\"header\":%s,\"timebase\":\"%s\",\"unit\":",
            header_json && *header_json ? header_json : "{}", TB_NAMES[b->tb]);
    json_str(f, b->unit);
    fputs(",\"tracks\":[", f);
    for (int k = 0; k < b->ntr; k++) {
        const Track *t = &b->tr[k];
        fprintf(f, "%s{\"name\":", k ? "," : "");
        json_str(f, t->name);
        fprintf(f, ",\"kind\":\"%s\",\"n\":%d,\"view\":\"%s\",\"rows\":%d,\"unit\":",
                t->kind == ANIM_COMPLEX ? "complex" : "real", t->n, VIEW_NAMES[t->view], t->rows);
        json_str(f, t->unit);
        fputc('}', f);
    }
    fputs("],\"frames\":[", f);
    for (long i = 0; i < b->count; i++) {
        const Frame *fr = ring(b, i);
        fprintf(f, "%s\n{\"t\":", i ? "," : "");
        json_num(f, fr->t);
        if (fr->caption) { fputs(",\"c\":", f); json_str(f, fr->caption); }
        fputs(",\"d\":{", f);
        int first = 1;
        for (int k = 0; k < b->ntr; k++) {
            if (!fr->data[k] && i > 0) continue;   /* 只写本帧变化的轨道 (首帧写全) */
            int n; const double *p = anim_bus_get(b, i, k, &n);
            if (!p) continue;
            fprintf(f, "%s\"%d\":[", first ? "" : ",", k); first = 0;
            size_t L = track_len(&b->tr[k]);
            for (size_t j = 0; j < L; j++) { if (j) fputc(',', f); json_num(f, p[j]); }
            fputc(']', f);
        }
        fputs("}}", f);
    }
    fputs("\n]}\n", f);
    return ferror(f) ? -1 : 0;
}
int anim_bus_save_json(const AnimBus *b, const char *path, const char *header_json) {
    FILE *f = fopen(path, "wb");
    if (!f) return -1;
    int rc = anim_bus_write_json(b, f, header_json);
    if (fclose(f)) rc = -1;
    return rc;
}

static char *read_all(const char *path, size_t *len) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    size_t cap = 1 << 16, n = 0;
    char *s = (char *)malloc(cap);
    while (s) {
        if (n + 4096 > cap) { char *t = (char *)realloc(s, cap * 2); if (!t) { free(s); s = NULL; break; } s = t; cap *= 2; }
        size_t r = fread(s + n, 1, cap - n - 1, f);
        n += r;
        if (r == 0) break;
    }
    fclose(f);
    if (s) { s[n] = 0; *len = n; }
    return s;
}

int anim_bus_load_json(AnimBus *b, const char *path, char *err, size_t err_cap) {
    size_t len = 0;
    char *txt = read_all(path, &len);
    if (!txt) { snprintf(err, err_cap, "cannot read %s", path); return -1; }
    Em3dJson *doc = em3d_json_parse(txt, len, err, err_cap);
    free(txt);
    if (!doc) return -1;
    const Em3dJsonNode *r = em3d_json_root(doc), *tracks = em3d_json_get(r, "tracks"), *frames = em3d_json_get(r, "frames");
    int rc = -1;
    if (!tracks || tracks->type != EM3D_JSON_ARRAY || !frames || frames->type != EM3D_JSON_ARRAY) {
        snprintf(err, err_cap, "not an em3d-anim file"); goto done;
    }
    anim_bus_clear(b);
    const Em3dJsonNode *tb = em3d_json_get(r, "timebase"), *un = em3d_json_get(r, "unit");
    int tbi = 0;
    if (tb && tb->type == EM3D_JSON_STRING)
        for (int i = 0; i < 6; i++) if (!strcmp(tb->str, TB_NAMES[i])) tbi = i;
    anim_bus_set_timebase(b, (AnimTimeBase)tbi, un && un->type == EM3D_JSON_STRING ? un->str : "frame");
    for (const Em3dJsonNode *t = tracks->child; t; t = t->next) {
        const Em3dJsonNode *nm = em3d_json_get(t, "name"), *kd = em3d_json_get(t, "kind"), *n = em3d_json_get(t, "n"),
                           *vw = em3d_json_get(t, "view"), *rw = em3d_json_get(t, "rows"), *u = em3d_json_get(t, "unit");
        if (!nm || nm->type != EM3D_JSON_STRING || !n || n->type != EM3D_JSON_NUMBER) { snprintf(err, err_cap, "bad track"); goto done; }
        int v = 0;
        if (vw && vw->type == EM3D_JSON_STRING) for (int i = 0; i < ANIM_VIEW_COUNT; i++) if (!strcmp(vw->str, VIEW_NAMES[i])) v = i;
        AnimKind kind = (kd && kd->type == EM3D_JSON_STRING && !strcmp(kd->str, "complex")) ? ANIM_COMPLEX : ANIM_REAL;
        if (anim_bus_track(b, nm->str, kind, (int)n->num, (AnimView)v, rw ? (int)rw->num : 0,
                           u && u->type == EM3D_JSON_STRING ? u->str : "") < 0) { snprintf(err, err_cap, "bad track %s", nm->str); goto done; }
    }
    double *tmp = NULL; size_t tcap = 0;
    for (const Em3dJsonNode *fr = frames->child; fr; fr = fr->next) {
        const Em3dJsonNode *t = em3d_json_get(fr, "t"), *c = em3d_json_get(fr, "c"), *d = em3d_json_get(fr, "d");
        anim_bus_frame(b, t && t->type == EM3D_JSON_NUMBER ? t->num : NAN, c && c->type == EM3D_JSON_STRING ? c->str : NULL);
        if (!d) continue;
        for (const Em3dJsonNode *e = d->child; e; e = e->next) {
            int k = atoi(e->key);
            if (k < 0 || k >= b->ntr || e->type != EM3D_JSON_ARRAY) continue;
            size_t L = track_len(&b->tr[k]);
            if (L > tcap) { free(tmp); tmp = (double *)malloc(L * sizeof(double)); tcap = tmp ? L : 0; }
            if (!tmp) { snprintf(err, err_cap, "oom"); goto done; }
            size_t j = 0;
            for (const Em3dJsonNode *x = e->child; x && j < L; x = x->next, j++) tmp[j] = x->type == EM3D_JSON_NUMBER ? x->num : NAN;
            for (; j < L; j++) tmp[j] = 0;
            anim_bus_put(b, k, tmp, b->tr[k].n);
        }
    }
    free(tmp);
    rc = 0;
done:
    em3d_json_free(doc);
    return rc;
}

/* ---- VCD ---- */
typedef struct {
    char   id[16];
    char   name[ANIM_NAME_MAX];
    int    width, is_signed, track;
    double val;
} VcdSig;

static void copy_name(char *dst, const char *src) {
    size_t n = strlen(src);
    if (n >= ANIM_NAME_MAX) n = ANIM_NAME_MAX - 1;
    memcpy(dst, src, n); dst[n] = 0;
}
static int vcd_tok(FILE *f, char *buf, size_t cap) {
    int c;
    do { c = fgetc(f); } while (c != EOF && isspace(c));
    if (c == EOF) return 0;
    size_t n = 0;
    while (c != EOF && !isspace(c)) { if (n + 1 < cap) buf[n++] = (char)c; c = fgetc(f); }
    buf[n] = 0;
    return 1;
}
static int name_in_list(const char *name, const char *list) {
    if (!list) return 0;
    const char *leaf = strrchr(name, '.'); leaf = leaf ? leaf + 1 : name;
    size_t L = strlen(leaf);
    for (const char *p = list; *p;) {
        const char *q = strchr(p, ','); size_t n = q ? (size_t)(q - p) : strlen(p);
        if (n == L && !strncmp(p, leaf, L)) return 1;
        if (!q) break;
        p = q + 1;
    }
    return 0;
}
static double vcd_value(const char *bits, int width, int is_signed) {
    double v = 0;
    int n = (int)strlen(bits);
    for (int i = 0; i < n; i++) {
        if (bits[i] != '0' && bits[i] != '1') return NAN;
        v = v * 2 + (bits[i] == '1');
    }
    /* VCD 省略前导 0 (左侧以首位扩展 x/z, 以 0 扩展 0/1); 有符号时按完整位宽判断符号 */
    if (is_signed && n == width && n > 0 && bits[0] == '1') v -= ldexp(1.0, width);
    return v;
}

long anim_vcd_load(AnimBus *b, const char *path, const char *clk, const char *filter, const char *signed_names,
                   char *err, size_t err_cap) {
    FILE *f = fopen(path, "r");
    if (!f) { snprintf(err, err_cap, "cannot open %s", path); return -1; }
    VcdSig *sig = NULL; int ns = 0, cap = 0, clk_i = -1;
    char scope[8][ANIM_NAME_MAX]; int depth = 0;
    char tok[512], tok2[512];
    long cycles = -1;
    anim_bus_clear(b);
    anim_bus_set_timebase(b, ANIM_TB_CYCLE, "cycle");
    /* 头部 */
    while (vcd_tok(f, tok, sizeof tok)) {
        if (!strcmp(tok, "$scope")) {
            vcd_tok(f, tok, sizeof tok); vcd_tok(f, tok, sizeof tok);
            if (depth < 8) copy_name(scope[depth], tok);
            depth++;
            vcd_tok(f, tok, sizeof tok);   /* $end */
        } else if (!strcmp(tok, "$upscope")) {
            if (depth > 0) depth--;
            vcd_tok(f, tok, sizeof tok);
        } else if (!strcmp(tok, "$var")) {
            char type[32], width[16], id[16], ref[128];
            vcd_tok(f, type, sizeof type); vcd_tok(f, width, sizeof width); vcd_tok(f, id, sizeof id); vcd_tok(f, ref, sizeof ref);
            while (vcd_tok(f, tok, sizeof tok) && strcmp(tok, "$end")) {}   /* 跳过 [msb:lsb] */
            char full[256] = "";
            for (int i = 1; i < depth && i < 8; i++) { strncat(full, scope[i], sizeof full - strlen(full) - 2); strcat(full, "."); }
            strncat(full, ref, sizeof full - strlen(full) - 1);
            int w = atoi(width);
            int is_clk = clk && !strcmp(ref, clk) && clk_i < 0;
            if (!is_clk && (w > 53 || (filter && !strstr(full, filter)) || strlen(full) >= ANIM_NAME_MAX ||
                            !strcmp(type, "parameter") || strchr(full, '$'))) continue;   /* 参数常量与仿真器内部块不导入 */
            int dup = 0;
            for (int i = 0; i < ns; i++) if (!strcmp(sig[i].id, id)) dup = 1;   /* 同一网络在多个作用域出现, 只取第一次 */
            if (dup) continue;
            if (ns == cap) { cap = cap ? cap * 2 : 32; VcdSig *t = (VcdSig *)realloc(sig, (size_t)cap * sizeof *sig); if (!t) break; sig = t; }
            VcdSig *s = &sig[ns];
            memset(s, 0, sizeof *s);
            snprintf(s->id, sizeof s->id, "%s", id);
            copy_name(s->name, full);
            s->width = w; s->is_signed = name_in_list(full, signed_names); s->val = NAN; s->track = -1;
            if (is_clk) clk_i = ns;
            ns++;
        } else if (!strcmp(tok, "$enddefinitions")) {
            vcd_tok(f, tok, sizeof tok);
            break;
        } else if (tok[0] == '$') {
            while (vcd_tok(f, tok2, sizeof tok2) && strcmp(tok2, "$end")) {}
        }
    }
    if (clk && clk_i < 0) { snprintf(err, err_cap, "clock %s not found", clk); goto out; }
    for (int i = 0; i < ns; i++) {
        if (i == clk_i) continue;
        sig[i].track = anim_bus_track(b, sig[i].name, ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, sig[i].width > 1 ? "int" : "bit");
    }
    cycles = 0;
    {
        double now = 0, prev_clk = NAN;
        int have_time = 0;
        /* 在每个时间戳结束时 (读到下一个 #t 或 EOF) 判断是否采样 */
#define VCD_SAMPLE() do { \
            int edge = clk_i < 0 ? have_time : (sig[clk_i].val == 1 && prev_clk == 0); \
            if (clk_i >= 0) prev_clk = sig[clk_i].val; \
            if (edge) { \
                char cap_[64]; snprintf(cap_, sizeof cap_, "t=%.0f", now); \
                anim_bus_frame(b, (double)cycles, cap_); \
                for (int i_ = 0; i_ < ns; i_++) if (sig[i_].track >= 0) anim_bus_put1(b, sig[i_].track, sig[i_].val); \
                cycles++; \
            } } while (0)
        /* 上升沿采样取的是沿前一刻已稳定的值: 先采样, 再应用本时间戳的变化 (时钟除外) */
        double *nv = (double *)malloc((size_t)(ns ? ns : 1) * sizeof(double));
        unsigned char *dirty = (unsigned char *)calloc((size_t)(ns ? ns : 1), 1);
        if (!nv || !dirty) { free(nv); free(dirty); cycles = -1; snprintf(err, err_cap, "oom"); goto out; }
        while (vcd_tok(f, tok, sizeof tok)) {
            if (tok[0] == '#') {
                if (have_time) {
                    /* 有时钟: 先采样 (沿前值) 再应用; 无时钟: 先应用再采样 (每个时间戳结束时的值) */
                    if (clk_i >= 0) VCD_SAMPLE();
                    for (int k = 0; k < ns; k++) if (dirty[k]) { sig[k].val = nv[k]; dirty[k] = 0; }
                    if (clk_i < 0) VCD_SAMPLE();
                }
                now = atof(tok + 1); have_time = 1;
                continue;
            }
            if (tok[0] == '$') continue;   /* $dumpvars / $end 等 */
            int k = -1; double v;
            if (tok[0] == 'b' || tok[0] == 'B') {
                if (!vcd_tok(f, tok2, sizeof tok2)) break;
                for (int i = 0; i < ns; i++) if (!strcmp(sig[i].id, tok2)) { k = i; break; }
                if (k < 0) continue;
                v = vcd_value(tok + 1, sig[k].width, sig[k].is_signed);
            } else if (tok[0] == 'r' || tok[0] == 'R') {
                vcd_tok(f, tok2, sizeof tok2);
                continue;
            } else {
                char c = tok[0];
                v = c == '1' ? 1 : c == '0' ? 0 : NAN;
                for (int i = 0; i < ns; i++) if (!strcmp(sig[i].id, tok + 1)) { k = i; break; }
                if (k < 0) continue;
            }
            if (k == clk_i || !have_time) sig[k].val = v;   /* 时钟立即生效; 第一个时间戳之前的 $dumpvars 也是 */
            else { nv[k] = v; dirty[k] = 1; }
        }
        if (have_time) {
            if (clk_i >= 0) VCD_SAMPLE();
            for (int k = 0; k < ns; k++) if (dirty[k]) { sig[k].val = nv[k]; dirty[k] = 0; }
            if (clk_i < 0) VCD_SAMPLE();
        }
#undef VCD_SAMPLE
        free(nv); free(dirty);
    }
out:
    fclose(f);
    free(sig);
    return cycles;
}

/* ---- 时间轴 ---- */
void anim_tl_init(AnimTimeline *t, long n, double fps) {
    memset(t, 0, sizeof *t);
    t->n = n > 0 ? n : 0; t->speed = 1; t->fps = fps > 0 ? fps : 10;
}
void anim_tl_seek(AnimTimeline *t, long frame) {
    if (t->n <= 0) { t->cur = 0; return; }
    t->cur = frame < 0 ? 0 : frame >= t->n ? t->n - 1 : frame;
    t->acc = 0;
}
void anim_tl_step(AnimTimeline *t, long delta) { t->playing = 0; anim_tl_seek(t, t->cur + delta); }
int anim_tl_toggle_bp(AnimTimeline *t, long frame) {
    for (int i = 0; i < t->n_bp; i++) if (t->bp[i] == frame) { t->bp[i] = t->bp[--t->n_bp]; return 0; }
    if (t->n_bp >= ANIM_TL_MAX_BP) return -1;
    t->bp[t->n_bp++] = frame;
    return 1;
}
long anim_tl_tick(AnimTimeline *t, double dt) {
    if (!t->playing || t->n <= 0 || dt <= 0) return 0;
    double sp = t->speed < 0.25 ? 0.25 : t->speed > 16 ? 16 : t->speed;
    t->acc += dt * t->fps * sp;
    long adv = 0;
    while (t->acc >= 1.0) {
        t->acc -= 1.0;
        if (t->cur + 1 >= t->n) {
            if (t->loop) t->cur = 0; else { t->playing = 0; t->acc = 0; break; }
        } else t->cur++;
        adv++;
        for (int i = 0; i < t->n_bp; i++)
            if (t->bp[i] == t->cur) { t->playing = 0; t->acc = 0; return adv; }
    }
    return adv;
}

/* ---- 单文件 HTML 播放器 ---- */
static const char *HTML_HEAD =
"<!doctype html><html lang=\"zh\"><head><meta charset=\"utf-8\"><title>%TITLE%</title>\n"
"<style>body{font:14px system-ui,sans-serif;margin:16px;background:#fafafa;color:#222}"
"#bar{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin:8px 0}button{padding:4px 10px}"
"#grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(360px,1fr));gap:12px}"
".cell{background:#fff;border:1px solid #ddd;border-radius:6px;padding:6px}.cell h4{margin:2px 0 4px;font-size:13px}"
"canvas{width:100%;height:220px}#cap{min-height:1.4em;font-weight:600}input[type=range]{flex:1;min-width:200px}"
".bp{color:#c00}</style></head><body>\n<h2>%TITLE%</h2><div id=\"meta\"></div>\n"
"<div id=\"bar\"><button id=\"back\">&#x23EE; 回退</button><button id=\"play\">&#x25B6; 播放</button>"
"<button id=\"step\">单步 &#x23ED;</button><select id=\"spd\"><option>0.25</option><option>0.5</option>"
"<option selected>1</option><option>2</option><option>4</option><option>8</option></select>"
"<input id=\"pos\" type=\"range\" min=\"0\" value=\"0\"><span id=\"lbl\"></span>"
"<button id=\"bpb\">断点</button><span id=\"bps\" class=\"bp\"></span></div>\n"
"<div id=\"cap\"></div><div id=\"grid\"></div>\n<script id=\"anim\" type=\"application/json\">";
static const char *HTML_TAIL =
"</script>\n<script>\n"
"const A=JSON.parse(document.getElementById('anim').textContent);const T=A.tracks,F=A.frames,NF=F.length;\n"
"const S=[];/* 采样保持展开: S[k][i] = 第 i 帧轨道 k 的数组 */\n"
"for(let k=0;k<T.length;k++){S.push([]);let last=null;for(let i=0;i<NF;i++){const d=F[i].d[k];if(d!==undefined)last=d;S[k].push(last);}}\n"
"const H=A.header||{};document.getElementById('meta').textContent=[H.id,H.module&&('模块 '+H.module),H.seed!==undefined&&('seed '+H.seed),H.git&&('git '+H.git),H.hash&&('hash '+H.hash)].filter(Boolean).join(' · ');\n"
"const grid=document.getElementById('grid'),cv=[];\n"
"T.forEach((t,k)=>{const c=document.createElement('div');c.className='cell';c.innerHTML='<h4>'+t.name+(t.unit?' ['+t.unit+']':'')+' · '+t.view+'</h4>';const can=document.createElement('canvas');c.appendChild(can);grid.appendChild(c);cv.push(can);});\n"
"function rng(k){let lo=Infinity,hi=-Infinity;const t=T[k];for(const a of S[k]){if(!a)continue;for(const v of a){if(v===null)continue;if(v<lo)lo=v;if(v>hi)hi=v;}}if(!(hi>lo)){lo-=1;hi+=1;}if(t.kind==='complex'){const m=Math.max(Math.abs(lo),Math.abs(hi));lo=-m;hi=m;}return[lo,hi];}\n"
"const R=T.map((t,k)=>rng(k));\n"
"function draw(k,i){const can=cv[k],t=T[k],dpr=window.devicePixelRatio||1;can.width=can.clientWidth*dpr;can.height=can.clientHeight*dpr;\n"
" const g=can.getContext('2d');g.scale(dpr,dpr);const W=can.clientWidth,Hh=can.clientHeight;g.clearRect(0,0,W,Hh);const a=S[k][i];if(!a)return;const[lo,hi]=R[k];\n"
" const y=v=>Hh-4-(v-lo)/(hi-lo)*(Hh-8);g.strokeStyle='#ccc';g.beginPath();g.moveTo(0,y(0));g.lineTo(W,y(0));g.stroke();g.fillStyle=g.strokeStyle='#1565c0';\n"
" if(t.view==='scalar'){g.beginPath();for(let j=0;j<NF;j++){const v=S[k][j]?S[k][j][0]:null;if(v===null)continue;const x=j/(Math.max(1,NF-1))*W;j?g.lineTo(x,y(v)):g.moveTo(x,y(v));}g.stroke();const v=a[0];g.fillStyle='#d32f2f';g.beginPath();g.arc(i/Math.max(1,NF-1)*W,y(v===null?0:v),4,0,7);g.fill();g.fillText(String(v),4,12);return;}\n"
" if(t.kind==='complex'){const m=hi,s=Math.min(W,Hh)/2-6,cx=W/2,cy=Hh/2;g.strokeStyle='#ccc';g.beginPath();g.moveTo(cx-s,cy);g.lineTo(cx+s,cy);g.moveTo(cx,cy-s);g.lineTo(cx,cy+s);g.stroke();g.fillStyle='#1565c0';\n"
"  if(t.view==='scatter'){for(let j=0;j<a.length;j+=2)g.fillRect(cx+a[j]/m*s-1.5,cy-a[j+1]/m*s-1.5,3,3);}else{g.beginPath();for(let j=0;j<a.length;j+=2){const x=j/2/Math.max(1,a.length/2-1)*W,v=Math.hypot(a[j],a[j+1]);j?g.lineTo(x,y(v)):g.moveTo(x,y(v));}g.stroke();}return;}\n"
" const n=a.length;if(t.view==='bits'){const cw=W/n;for(let j=0;j<n;j++){g.fillStyle=a[j]?'#1565c0':'#e3f2fd';g.fillRect(j*cw,Hh/3,Math.max(1,cw-1),Hh/3);}return;}\n"
" if(t.view==='heat'){const rows=t.rows||1,cols=Math.ceil(n/rows),cw=W/cols,rh=Hh/rows;for(let j=0;j<n;j++){const v=a[j]===null?lo:a[j],q=(v-lo)/(hi-lo);g.fillStyle='hsl('+(240-240*q)+',80%,'+(30+40*q)+'%)';g.fillRect((j%cols)*cw,Math.floor(j/cols)*rh,Math.ceil(cw),Math.ceil(rh));}return;}\n"
" if(t.view==='bar'){const cw=W/n;for(let j=0;j<n;j++){const v=a[j]===null?0:a[j];g.fillRect(j*cw,Math.min(y(0),y(v)),Math.max(1,cw-1),Math.abs(y(v)-y(0)));}return;}\n"
" g.beginPath();for(let j=0;j<n;j++){const x=j/Math.max(1,n-1)*W,v=a[j]===null?0:a[j];j?g.lineTo(x,y(v)):g.moveTo(x,y(v));}g.stroke();}\n"
"let cur=0,playing=false,acc=0,last=0;const bps=new Set();const pos=document.getElementById('pos');pos.max=Math.max(0,NF-1);\n"
"function show(){pos.value=cur;document.getElementById('lbl').textContent=(cur+1)+' / '+NF+'  '+A.unit+' = '+F[cur].t+(bps.has(cur)?'  ●':'');document.getElementById('cap').textContent=F[cur].c||'';\n"
" for(let k=0;k<T.length;k++)draw(k,cur);document.getElementById('bps').textContent=bps.size?('断点: '+[...bps].sort((a,b)=>a-b).map(x=>x+1).join(', ')):'';}\n"
"function seek(i){cur=Math.max(0,Math.min(NF-1,i));show();}\n"
"document.getElementById('back').onclick=()=>{playing=false;seek(cur-1);};document.getElementById('step').onclick=()=>{playing=false;seek(cur+1);};\n"
"document.getElementById('play').onclick=()=>{playing=!playing;if(playing&&cur>=NF-1)cur=0;last=performance.now();acc=0;requestAnimationFrame(tick);};\n"
"document.getElementById('bpb').onclick=()=>{bps.has(cur)?bps.delete(cur):bps.add(cur);show();};pos.oninput=()=>{playing=false;seek(+pos.value);};\n"
"function tick(now){if(!playing)return;acc+=(now-last)/1000*10*(+document.getElementById('spd').value);last=now;\n"
" while(acc>=1){acc-=1;if(cur>=NF-1){playing=false;break;}cur++;if(bps.has(cur)){playing=false;break;}}show();if(playing)requestAnimationFrame(tick);}\n"
"document.addEventListener('keydown',e=>{if(e.key==='ArrowRight')seek(cur+1);else if(e.key==='ArrowLeft')seek(cur-1);else if(e.key===' '){e.preventDefault();document.getElementById('play').click();}});\n"
"window.onresize=show;show();\n</script></body></html>\n";

static void put_title(FILE *f, const char *tmpl, const char *title, size_t n) {
    for (size_t i = 0; i < n; i++) {
        if (!strncmp(tmpl + i, "%TITLE%", 7)) {
            for (const char *s = title; *s; s++) {
                if (*s == '<') fputs("&lt;", f); else if (*s == '&') fputs("&amp;", f); else fputc(*s, f);
            }
            i += 6;
        } else fputc(tmpl[i], f);
    }
}
int anim_export_html(const AnimBus *b, const char *path, const char *title, const char *header_json) {
    FILE *f = fopen(path, "wb");
    if (!f) return -1;
    put_title(f, HTML_HEAD, title ? title : "em3d animation", strlen(HTML_HEAD));
    int rc = anim_bus_write_json(b, f, header_json);
    fputs(HTML_TAIL, f);
    if (fclose(f)) rc = -1;
    return rc;
}

/* ---- PNG ---- */
static uint32_t crc_tab[256];
static void crc_init(void) {
    for (uint32_t n = 0; n < 256; n++) {
        uint32_t c = n;
        for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_tab[n] = c;
    }
}
static uint32_t crc_upd(uint32_t c, const unsigned char *p, size_t n) {
    for (size_t i = 0; i < n; i++) c = crc_tab[(c ^ p[i]) & 0xFF] ^ (c >> 8);
    return c;
}
static void be32(unsigned char *p, uint32_t v) { p[0] = (unsigned char)(v >> 24); p[1] = (unsigned char)(v >> 16); p[2] = (unsigned char)(v >> 8); p[3] = (unsigned char)v; }
static int png_chunk(FILE *f, const char *type, const unsigned char *data, size_t n) {
    unsigned char hd[8]; be32(hd, (uint32_t)n); memcpy(hd + 4, type, 4);
    uint32_t c = crc_upd(0xFFFFFFFFu, hd + 4, 4);
    if (n) c = crc_upd(c, data, n);
    unsigned char tl[4]; be32(tl, c ^ 0xFFFFFFFFu);
    return fwrite(hd, 1, 8, f) != 8 || (n && fwrite(data, 1, n, f) != n) || fwrite(tl, 1, 4, f) != 4;
}
int anim_write_png(const char *path, int w, int h, const unsigned char *rgba, int flip_y) {
    if (!path || !rgba || w <= 0 || h <= 0 || w > 16384 || h > 16384) return -1;
    static int inited = 0;
    if (!inited) { crc_init(); inited = 1; }
    size_t row = (size_t)w * 3 + 1, raw_n = row * (size_t)h;
    size_t nblk = (raw_n + 65534) / 65535, z_n = 2 + raw_n + 5 * nblk + 4;
    unsigned char *raw = (unsigned char *)malloc(raw_n), *z = (unsigned char *)malloc(z_n);
    if (!raw || !z) { free(raw); free(z); return -1; }
    for (int y = 0; y < h; y++) {
        const unsigned char *src = rgba + (size_t)(flip_y ? h - 1 - y : y) * (size_t)w * 4;
        unsigned char *dst = raw + (size_t)y * row;
        dst[0] = 0;   /* 滤波类型 None */
        for (int x = 0; x < w; x++) { dst[1 + 3 * x] = src[4 * x]; dst[2 + 3 * x] = src[4 * x + 1]; dst[3 + 3 * x] = src[4 * x + 2]; }
    }
    size_t o = 0; z[o++] = 0x78; z[o++] = 0x01;   /* zlib 头: deflate, 32K 窗口, 无预设字典 */
    uint32_t a1 = 1, a2 = 0;
    for (size_t i = 0; i < raw_n; i++) { a1 = (a1 + raw[i]) % 65521u; a2 = (a2 + a1) % 65521u; }
    for (size_t p = 0; p < raw_n; p += 65535) {
        size_t L = raw_n - p < 65535 ? raw_n - p : 65535;
        z[o++] = (unsigned char)(p + L >= raw_n);   /* BFINAL, BTYPE = 00 (存储) */
        z[o++] = (unsigned char)L; z[o++] = (unsigned char)(L >> 8);
        z[o++] = (unsigned char)~L; z[o++] = (unsigned char)(~L >> 8);
        memcpy(z + o, raw + p, L); o += L;
    }
    be32(z + o, (a2 << 16) | a1); o += 4;
    unsigned char ihdr[13]; be32(ihdr, (uint32_t)w); be32(ihdr + 4, (uint32_t)h);
    ihdr[8] = 8; ihdr[9] = 2; ihdr[10] = 0; ihdr[11] = 0; ihdr[12] = 0;   /* 8 位 RGB */
    FILE *f = fopen(path, "wb");
    int rc = -1;
    if (f) {
        static const unsigned char sig[8] = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n' };
        rc = (fwrite(sig, 1, 8, f) != 8 || png_chunk(f, "IHDR", ihdr, 13) || png_chunk(f, "IDAT", z, o) || png_chunk(f, "IEND", NULL, 0)) ? -1 : 0;
        if (fclose(f)) rc = -1;
    }
    free(raw); free(z);
    return rc;
}
