/* json.c — 零依赖最小 JSON 解析器, 见 include/em3d/json.h */
#include "em3d/json.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <errno.h>

#define JSON_MAX_DEPTH 64

/* 文档内存: 简单的链式 arena, 节点和字符串都从这里分配 */
typedef struct ArenaBlk { struct ArenaBlk *next; size_t used, cap; } ArenaBlk;

struct Em3dJson {
    ArenaBlk     *blk;
    Em3dJsonNode *root;
};

typedef struct {
    const char *s, *end, *p;
    int line;
    const char *line_start;
    Em3dJson *doc;
    char *err; size_t err_cap;
    int failed;
} Parser;

static void *arena_alloc(Em3dJson *doc, size_t n) {
    n = (n + 15u) & ~(size_t)15u;
    ArenaBlk *b = doc->blk;
    if (!b || b->used + n > b->cap) {
        size_t cap = n > 16384 ? n : 16384;
        b = (ArenaBlk *)malloc(sizeof(ArenaBlk) + 16 + cap);
        if (!b) return NULL;
        b->cap = cap; b->used = 0; b->next = doc->blk;
        doc->blk = b;
    }
    char *base = (char *)(b + 1);
    base += (16 - ((size_t)base & 15u)) & 15u;
    void *r = base + b->used;
    b->used += n;
    memset(r, 0, n);
    return r;
}

static void perr(Parser *ps, const char *fmt, ...) {
    if (ps->failed) return;
    ps->failed = 1;
    if (!ps->err || ps->err_cap == 0) return;
    int col = (int)(ps->p - ps->line_start) + 1;
    int n = snprintf(ps->err, ps->err_cap, "%d:%d: ", ps->line, col);
    if (n < 0 || (size_t)n >= ps->err_cap) return;
    va_list ap; va_start(ap, fmt);
    vsnprintf(ps->err + n, ps->err_cap - (size_t)n, fmt, ap);
    va_end(ap);
}

static void skip_ws(Parser *ps) {
    while (ps->p < ps->end) {
        char c = *ps->p;
        if (c == '\n') { ps->line++; ps->p++; ps->line_start = ps->p; }
        else if (c == ' ' || c == '\t' || c == '\r') ps->p++;
        else break;
    }
}

static Em3dJsonNode *new_node(Parser *ps, Em3dJsonType t) {
    Em3dJsonNode *n = (Em3dJsonNode *)arena_alloc(ps->doc, sizeof(Em3dJsonNode));
    if (!n) { perr(ps, "out of memory"); return NULL; }
    n->type = t;
    n->line = ps->line;
    n->col = (int)(ps->p - ps->line_start) + 1;
    return n;
}

static int hex4(Parser *ps, unsigned *out) {
    if (ps->end - ps->p < 4) { perr(ps, "truncated \\u escape"); return -1; }
    unsigned v = 0;
    for (int i = 0; i < 4; i++) {
        char c = ps->p[i]; v <<= 4;
        if (c >= '0' && c <= '9') v |= (unsigned)(c - '0');
        else if (c >= 'a' && c <= 'f') v |= (unsigned)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') v |= (unsigned)(c - 'A' + 10);
        else { perr(ps, "bad hex digit in \\u escape"); return -1; }
    }
    ps->p += 4; *out = v;
    return 0;
}

static char *parse_string_raw(Parser *ps) {
    /* 调用时 *p == '"' */
    ps->p++;
    const char *start = ps->p;
    size_t cap = 0;
    for (const char *q = start; q < ps->end && *q != '"'; q++) { if (*q == '\\') q++; cap++; }
    char *buf = (char *)arena_alloc(ps->doc, cap * 2 + 8); /* \u 转 UTF-8 最多 3 字节 / 6 源字节 */
    if (!buf) { perr(ps, "out of memory"); return NULL; }
    size_t o = 0;
    while (1) {
        if (ps->p >= ps->end) { perr(ps, "unterminated string"); return NULL; }
        unsigned char c = (unsigned char)*ps->p;
        if (c == '"') { ps->p++; break; }
        if (c < 0x20) { perr(ps, "control character in string"); return NULL; }
        if (c != '\\') { buf[o++] = (char)c; ps->p++; continue; }
        ps->p++;
        if (ps->p >= ps->end) { perr(ps, "unterminated escape"); return NULL; }
        char e = *ps->p++;
        switch (e) {
        case '"': buf[o++] = '"'; break;
        case '\\': buf[o++] = '\\'; break;
        case '/': buf[o++] = '/'; break;
        case 'b': buf[o++] = '\b'; break;
        case 'f': buf[o++] = '\f'; break;
        case 'n': buf[o++] = '\n'; break;
        case 'r': buf[o++] = '\r'; break;
        case 't': buf[o++] = '\t'; break;
        case 'u': {
            unsigned cp;
            if (hex4(ps, &cp)) return NULL;
            if (cp >= 0xD800 && cp <= 0xDBFF) {
                unsigned lo;
                if (ps->end - ps->p < 6 || ps->p[0] != '\\' || ps->p[1] != 'u') { perr(ps, "unpaired surrogate"); return NULL; }
                ps->p += 2;
                if (hex4(ps, &lo)) return NULL;
                if (lo < 0xDC00 || lo > 0xDFFF) { perr(ps, "bad low surrogate"); return NULL; }
                cp = 0x10000u + ((cp - 0xD800u) << 10) + (lo - 0xDC00u);
            } else if (cp >= 0xDC00 && cp <= 0xDFFF) { perr(ps, "unpaired surrogate"); return NULL; }
            if (cp == 0) { perr(ps, "\\u0000 not allowed"); return NULL; }
            if (cp < 0x80) buf[o++] = (char)cp;
            else if (cp < 0x800) { buf[o++] = (char)(0xC0 | (cp >> 6)); buf[o++] = (char)(0x80 | (cp & 0x3F)); }
            else if (cp < 0x10000) { buf[o++] = (char)(0xE0 | (cp >> 12)); buf[o++] = (char)(0x80 | ((cp >> 6) & 0x3F)); buf[o++] = (char)(0x80 | (cp & 0x3F)); }
            else { buf[o++] = (char)(0xF0 | (cp >> 18)); buf[o++] = (char)(0x80 | ((cp >> 12) & 0x3F)); buf[o++] = (char)(0x80 | ((cp >> 6) & 0x3F)); buf[o++] = (char)(0x80 | (cp & 0x3F)); }
            break;
        }
        default: perr(ps, "bad escape \\%c", e); return NULL;
        }
    }
    buf[o] = 0;
    return buf;
}

static Em3dJsonNode *parse_value(Parser *ps, int depth);

static Em3dJsonNode *parse_number(Parser *ps) {
    Em3dJsonNode *n = new_node(ps, EM3D_JSON_NUMBER);
    if (!n) return NULL;
    const char *q = ps->p;
    int is_int = 1;
    if (q < ps->end && *q == '-') q++;
    if (q >= ps->end || !(*q >= '0' && *q <= '9')) { perr(ps, "bad number"); return NULL; }
    if (*q == '0') { q++; if (q < ps->end && *q >= '0' && *q <= '9') { perr(ps, "leading zero in number"); return NULL; } }
    else while (q < ps->end && *q >= '0' && *q <= '9') q++;
    if (q < ps->end && *q == '.') {
        is_int = 0; q++;
        if (q >= ps->end || !(*q >= '0' && *q <= '9')) { perr(ps, "bad fraction"); return NULL; }
        while (q < ps->end && *q >= '0' && *q <= '9') q++;
    }
    if (q < ps->end && (*q == 'e' || *q == 'E')) {
        is_int = 0; q++;
        if (q < ps->end && (*q == '+' || *q == '-')) q++;
        if (q >= ps->end || !(*q >= '0' && *q <= '9')) { perr(ps, "bad exponent"); return NULL; }
        while (q < ps->end && *q >= '0' && *q <= '9') q++;
    }
    char tmp[64];
    size_t len = (size_t)(q - ps->p);
    if (len >= sizeof(tmp)) { perr(ps, "number too long"); return NULL; }
    memcpy(tmp, ps->p, len); tmp[len] = 0;
    n->num = strtod(tmp, NULL);
    if (is_int) {
        errno = 0;
        long long v = strtoll(tmp, NULL, 10);
        if (errno == ERANGE) {
            /* 超出 int64: 无符号 64 位种子仍可精确表示 */
            unsigned long long u;
            errno = 0;
            u = (tmp[0] != '-') ? strtoull(tmp, NULL, 10) : 0ULL;
            if (tmp[0] == '-' || errno == ERANGE) is_int = 0;
            else v = (long long)u;
        }
        n->ival = v;
    }
    n->is_int = is_int;
    ps->p = q;
    return n;
}

static int match_lit(Parser *ps, const char *lit) {
    size_t l = strlen(lit);
    if ((size_t)(ps->end - ps->p) >= l && memcmp(ps->p, lit, l) == 0) { ps->p += l; return 1; }
    return 0;
}

static Em3dJsonNode *parse_container(Parser *ps, int depth, int is_obj) {
    Em3dJsonNode *n = new_node(ps, is_obj ? EM3D_JSON_OBJECT : EM3D_JSON_ARRAY);
    if (!n) return NULL;
    ps->p++;
    Em3dJsonNode *tail = NULL;
    skip_ws(ps);
    if (ps->p < ps->end && *ps->p == (is_obj ? '}' : ']')) { ps->p++; return n; }
    while (1) {
        skip_ws(ps);
        const char *key = NULL;
        int key_line = ps->line, key_col = (int)(ps->p - ps->line_start) + 1;
        if (is_obj) {
            if (ps->p >= ps->end || *ps->p != '"') { perr(ps, "expected string key"); return NULL; }
            key = parse_string_raw(ps);
            if (!key) return NULL;
            for (Em3dJsonNode *c = n->child; c; c = c->next)
                if (!strcmp(c->key, key)) { perr(ps, "duplicate key \"%s\"", key); return NULL; }
            skip_ws(ps);
            if (ps->p >= ps->end || *ps->p != ':') { perr(ps, "expected ':'"); return NULL; }
            ps->p++;
        }
        Em3dJsonNode *v = parse_value(ps, depth + 1);
        if (!v) return NULL;
        v->key = key;
        if (is_obj) { v->line = key_line; v->col = key_col; }   /* 成员报错指向键名 */
        if (tail) tail->next = v; else n->child = v;
        tail = v;
        n->n_child++;
        skip_ws(ps);
        if (ps->p >= ps->end) { perr(ps, "unexpected end of input"); return NULL; }
        if (*ps->p == ',') { ps->p++; continue; }
        if (*ps->p == (is_obj ? '}' : ']')) { ps->p++; return n; }
        perr(ps, is_obj ? "expected ',' or '}'" : "expected ',' or ']'");
        return NULL;
    }
}

static Em3dJsonNode *parse_value(Parser *ps, int depth) {
    if (depth > JSON_MAX_DEPTH) { perr(ps, "nesting too deep"); return NULL; }
    skip_ws(ps);
    if (ps->p >= ps->end) { perr(ps, "unexpected end of input"); return NULL; }
    char c = *ps->p;
    if (c == '{') return parse_container(ps, depth, 1);
    if (c == '[') return parse_container(ps, depth, 0);
    if (c == '"') {
        Em3dJsonNode *n = new_node(ps, EM3D_JSON_STRING);
        if (!n) return NULL;
        n->str = parse_string_raw(ps);
        return n->str ? n : NULL;
    }
    if (c == '-' || (c >= '0' && c <= '9')) return parse_number(ps);
    Em3dJsonNode *n = new_node(ps, EM3D_JSON_NULL);
    if (!n) return NULL;
    if (match_lit(ps, "true"))  { n->type = EM3D_JSON_BOOL; n->num = 1.0; return n; }
    if (match_lit(ps, "false")) { n->type = EM3D_JSON_BOOL; n->num = 0.0; return n; }
    if (match_lit(ps, "null"))  return n;
    perr(ps, "unexpected character '%c'", c);
    return NULL;
}

Em3dJson *em3d_json_parse(const char *text, size_t len, char *err, size_t err_cap) {
    if (err && err_cap) err[0] = 0;
    Em3dJson *doc = (Em3dJson *)calloc(1, sizeof(Em3dJson));
    if (!doc) return NULL;
    Parser ps;
    memset(&ps, 0, sizeof(ps));
    ps.s = ps.p = ps.line_start = text; ps.end = text + len;
    ps.line = 1; ps.doc = doc; ps.err = err; ps.err_cap = err_cap;
    /* 允许 UTF-8 BOM (Windows 记事本保存的文件) */
    if (len >= 3 && (unsigned char)text[0] == 0xEF && (unsigned char)text[1] == 0xBB && (unsigned char)text[2] == 0xBF) {
        ps.p += 3; ps.line_start = ps.p;
    }
    doc->root = parse_value(&ps, 0);
    if (doc->root) {
        skip_ws(&ps);
        if (ps.p != ps.end) { perr(&ps, "trailing characters after JSON value"); doc->root = NULL; }
    }
    if (!doc->root || ps.failed) { em3d_json_free(doc); return NULL; }
    return doc;
}

Em3dJson *em3d_json_parse_file(const char *path, char *err, size_t err_cap) {
    FILE *f = fopen(path, "rb");
    if (!f) { if (err && err_cap) snprintf(err, err_cap, "cannot open %s", path); return NULL; }
    const size_t cap = 4u << 20;
    char *buf = (char *)malloc(cap + 1);
    if (!buf) { fclose(f); return NULL; }
    size_t n = fread(buf, 1, cap + 1, f);
    fclose(f);
    if (n > cap) { free(buf); if (err && err_cap) snprintf(err, err_cap, "%s: file too large", path); return NULL; }
    Em3dJson *doc = em3d_json_parse(buf, n, err, err_cap);
    free(buf);
    return doc;
}

const Em3dJsonNode *em3d_json_root(const Em3dJson *doc) { return doc ? doc->root : NULL; }

void em3d_json_free(Em3dJson *doc) {
    if (!doc) return;
    ArenaBlk *b = doc->blk;
    while (b) { ArenaBlk *nx = b->next; free(b); b = nx; }
    free(doc);
}

const Em3dJsonNode *em3d_json_get(const Em3dJsonNode *obj, const char *key) {
    if (!obj || obj->type != EM3D_JSON_OBJECT) return NULL;
    for (const Em3dJsonNode *c = obj->child; c; c = c->next)
        if (c->key && !strcmp(c->key, key)) return c;
    return NULL;
}

const char *em3d_json_type_name(Em3dJsonType t) {
    switch (t) {
    case EM3D_JSON_NULL: return "null";
    case EM3D_JSON_BOOL: return "bool";
    case EM3D_JSON_NUMBER: return "number";
    case EM3D_JSON_STRING: return "string";
    case EM3D_JSON_ARRAY: return "array";
    case EM3D_JSON_OBJECT: return "object";
    }
    return "?";
}
