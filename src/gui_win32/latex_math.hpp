/* latex_math.hpp — 完整递归 TeX Box-Model 2D 数学公式排版引擎
 * 支持:
 *   - 递归分组 {...}
 *   - 同步堆叠上下标 X_{sub}^{sup} / X^{sup}_{sub} (支持嵌套上下标)
 *   - 任意嵌套分式 \frac{num}{den}
 *   - 矢量根号 \sqrt{body} (含顶横线)
 *   - 矢量重音 \hat{x}, \tilde{x}, \bar{x}, \vec{x}
 *   - 大型算子 \sum_{a}^{b}, \prod_{a}^{b}
 *   - 自适应高度括号 \left( ... \right), \left[ ... \right], \left| ... \right|
 *   - 数学字体区分: 变量斜体 (Italic Serif) / 数字算符正体 (Roman Serif) / 矩阵粗体 (\mathbf) / 中文自动回退 UI 字体
 *   - 完整希腊字母与数学符号命令 (\alpha..\Omega, \times, \cdot, \approx, \le, \ge, \pm, \in, \to, \Rightarrow 等)
 */
#ifndef EM3D_LATEX_MATH_HPP
#define EM3D_LATEX_MATH_HPP

#include <string>
#include <vector>
#include <memory>
#include <algorithm>
#include <math.h>
#include <string.h>

/* 由 studio_app.cpp 提供的数学字体与缩放函数 */
extern ImFont *g_math_font;           /* 20px 高清正体衬线数学字体 */
extern ImFont *g_math_italic_font;    /* 20px 高清斜体衬线数学字体 */
extern ImFont *g_math_font_sm;        /* 14px 高清小号正体数学字体 (上下标专用，避免降采样发糊) */
extern ImFont *g_math_italic_font_sm; /* 14px 高清小号斜体数学字体 */

namespace latex_math {

enum class NodeKind {
    Row,
    Text,       /* 普通文本/符号/希腊字母 */
    SubSup,     /* base + optional sub + optional sup */
    Frac,       /* num / den */
    Sqrt,       /* radical + body */
    Accent,     /* hat / tilde / bar / vec */
    BigOp,      /* \sum / \prod + optional lower/upper */
    Delim,      /* \left( ... \right) */
    Space,      /* \, \; \quad */
    Matrix      /* \begin{bmatrix}...\end{bmatrix} / \begin{cases}...\end{cases} */
};

enum class FontStyle {
    Auto,       /* 单字母变量斜体，数字/符号正体 */
    Italic,
    Roman,
    BoldRoman,
    UI          /* 中文字符自动走主 UI 字体 */
};

struct Node {
    NodeKind  kind  = NodeKind::Row;
    FontStyle style = FontStyle::Auto;
    std::string text;
    char delim_l = '(';
    char delim_r = ')';
    float space_em = 0.0f;

    std::vector<std::unique_ptr<Node>> children;
    std::vector<std::vector<std::unique_ptr<Node>>> grid; /* Matrix cells */
    std::vector<float> col_w, row_asc, row_desc;
    std::unique_ptr<Node> a; /* base / num / body */
    std::unique_ptr<Node> b; /* sub / den / lower */
    std::unique_ptr<Node> c; /* sup / upper */

    /* 布局度量结果 (由 measure() 填充) */
    float w = 0.0f;
    float asc = 0.0f;   /* 基线(数学轴)以上高度 */
    float desc = 0.0f;  /* 基线(数学轴)以下深度 */
};

static inline bool is_cjk_utf8(const char *s) {
    unsigned char c = (unsigned char)s[0];
    return c >= 0xE2 && c <= 0xEF && !((c == 0xE2) && ((unsigned char)s[1] >= 0x80 && (unsigned char)s[1] <= 0x8B));
}

static inline int utf8_char_len(unsigned char c0) {
    if (c0 < 0x80) return 1;
    if ((c0 & 0xE0) == 0xC0) return 2;
    if ((c0 & 0xF0) == 0xE0) return 3;
    if ((c0 & 0xF8) == 0xF0) return 4;
    return 1;
}

static inline bool is_ascii_alpha(char c) {
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
}

struct CmdEntry {
    const char *cmd;
    const char *utf8;
    FontStyle   style;
};

static const CmdEntry kSymTable[] = {
    /* 希腊小写 (数学标准斜体) */
    { "alpha",      "α", FontStyle::Italic },
    { "beta",       "β", FontStyle::Italic },
    { "gamma",      "γ", FontStyle::Italic },
    { "delta",      "δ", FontStyle::Italic },
    { "epsilon",    "ε", FontStyle::Italic },
    { "varepsilon", "ε", FontStyle::Italic },
    { "zeta",       "ζ", FontStyle::Italic },
    { "eta",        "η", FontStyle::Italic },
    { "theta",      "θ", FontStyle::Italic },
    { "kappa",      "κ", FontStyle::Italic },
    { "lambda",     "λ", FontStyle::Italic },
    { "mu",         "μ", FontStyle::Italic },
    { "nu",         "ν", FontStyle::Italic },
    { "xi",         "ξ", FontStyle::Italic },
    { "pi",         "π", FontStyle::Italic },
    { "rho",        "ρ", FontStyle::Italic },
    { "sigma",      "σ", FontStyle::Italic },
    { "tau",        "τ", FontStyle::Italic },
    { "phi",        "φ", FontStyle::Italic },
    { "varphi",     "φ", FontStyle::Italic },
    { "chi",        "χ", FontStyle::Italic },
    { "psi",        "ψ", FontStyle::Italic },
    { "omega",      "ω", FontStyle::Italic },
    /* 希腊大写 (数学标准正体) */
    { "Gamma",      "Γ", FontStyle::Roman },
    { "Delta",      "Δ", FontStyle::Roman },
    { "Theta",      "Θ", FontStyle::Roman },
    { "Lambda",     "Λ", FontStyle::Roman },
    { "Pi",         "Π", FontStyle::Roman },
    { "Sigma",      "Σ", FontStyle::Roman },
    { "Phi",        "Φ", FontStyle::Roman },
    { "Psi",        "Ψ", FontStyle::Roman },
    { "Omega",      "Ω", FontStyle::Roman },
    /* 运算符与关系符 */
    { "times",      "×", FontStyle::Roman },
    { "cdot",       "·", FontStyle::Roman },
    { "pm",         "±", FontStyle::Roman },
    { "mp",         "∓", FontStyle::Roman },
    { "approx",     "≈", FontStyle::Roman },
    { "le",         "≤", FontStyle::Roman },
    { "leq",        "≤", FontStyle::Roman },
    { "ge",         "≥", FontStyle::Roman },
    { "geq",        "≥", FontStyle::Roman },
    { "gg",         "≫", FontStyle::Roman },
    { "ll",         "≪", FontStyle::Roman },
    { "ne",         "≠", FontStyle::Roman },
    { "neq",        "≠", FontStyle::Roman },
    { "equiv",      "≡", FontStyle::Roman },
    { "infty",      "∞", FontStyle::Roman },
    { "in",         "∈", FontStyle::Roman },
    { "oplus",      "⊕", FontStyle::Roman },
    { "circledast", "⊛", FontStyle::Roman },
    { "to",         "→", FontStyle::Roman },
    { "rightarrow", "→", FontStyle::Roman },
    { "leftarrow",  "←", FontStyle::Roman },
    { "gets",       "←", FontStyle::Roman },
    { "Rightarrow", "⇒", FontStyle::Roman },
    { "iff",        "⇔", FontStyle::Roman },
    { "Leftrightarrow", "⇔", FontStyle::Roman },
    { "partial",    "∂", FontStyle::Roman },
    { "nabla",      "∇", FontStyle::Roman },
    { "angle",      "∠", FontStyle::Roman },
    { "circ",       "°", FontStyle::Roman },
    { "degree",     "°", FontStyle::Roman },
    { "mid",        "|", FontStyle::Roman },
    { "parallel",   "‖", FontStyle::Roman },
    { "ldots",      "…", FontStyle::Roman },
    { "dots",       "…", FontStyle::Roman },
    { "propto",     "∝", FontStyle::Roman },
    { "xrightarrow","→", FontStyle::Roman },
    { "lceil",      "⌈", FontStyle::Roman },
    { "rceil",      "⌉", FontStyle::Roman },
    { "lfloor",     "⌊", FontStyle::Roman },
    { "rfloor",     "⌋", FontStyle::Roman },
    { "tanh",       "tanh", FontStyle::Roman },
    { "bmod",       "mod", FontStyle::Roman },
    { "arg",        "arg", FontStyle::Roman },
    { "floor",      "floor", FontStyle::Roman },
    { "ceil",       "ceil", FontStyle::Roman },
    { "cdots",      "···", FontStyle::Roman },
    { "prime",      "′", FontStyle::Roman },
    /* 正体函数名 */
    { "arg",        "arg",   FontStyle::Roman },
    { "min",        "min",   FontStyle::Roman },
    { "max",        "max",   FontStyle::Roman },
    { "log",        "log",   FontStyle::Roman },
    { "ln",         "ln",    FontStyle::Roman },
    { "lg",         "lg",    FontStyle::Roman },
    { "det",        "det",   FontStyle::Roman },
    { "exp",        "exp",   FontStyle::Roman },
    { "cos",        "cos",   FontStyle::Roman },
    { "sin",        "sin",   FontStyle::Roman },
    { "tan",        "tan",   FontStyle::Roman },
    { "bmod",       "mod",   FontStyle::Roman },
    { "mod",        "mod",   FontStyle::Roman },
    { "sgn",        "sgn",   FontStyle::Roman },
    { "Re",         "Re",    FontStyle::Roman },
    { "Im",         "Im",    FontStyle::Roman },
    { "clip",       "clip",  FontStyle::Roman },
    { "round",      "round", FontStyle::Roman },
    { "Sat",        "Sat",   FontStyle::Roman },
    { "FFT",        "FFT",   FontStyle::Roman },
    { "IFFT",       "IFFT",  FontStyle::Roman }
};

class Parser {
public:
    explicit Parser(const char *src) : s(src ? src : ""), pos(0) {}

    std::unique_ptr<Node> parse_all() {
        return parse_seq('\0', false);
    }

private:
    const char *s;
    size_t pos;

    bool eof() const { return s[pos] == '\0'; }
    char peek() const { return s[pos]; }

    void skip_spaces() {
        while (!eof() && (s[pos] == ' ' || s[pos] == '\t')) pos++;
    }

    bool match_str(const char *kw) {
        size_t len = strlen(kw);
        if (strncmp(s + pos, kw, len) == 0) {
            pos += len;
            return true;
        }
        return false;
    }

    std::unique_ptr<Node> parse_seq(char stop_char, bool stop_on_right, bool stop_on_cell = false) {
        auto row = std::make_unique<Node>();
        row->kind = NodeKind::Row;
        while (!eof()) {
            if (stop_char != '\0' && peek() == stop_char) {
                pos++;
                break;
            }
            if (stop_on_right && strncmp(s + pos, "\\right", 6) == 0) {
                break;
            }
            if (stop_on_cell && (peek() == '&' || strncmp(s + pos, "\\\\", 2) == 0 || strncmp(s + pos, "\\end", 4) == 0)) {
                break;
            }
            if (peek() == ' ' || peek() == '\t') {
                /* 保留适度空格用于自然词间距，合并连续空格 */
                bool prev_op = !row->children.empty();
                while (!eof() && (peek() == ' ' || peek() == '\t')) pos++;
                if (prev_op && !eof() && peek() != stop_char && !(stop_on_right && strncmp(s + pos, "\\right", 6) == 0)) {
                    auto sp = std::make_unique<Node>();
                    sp->kind = NodeKind::Space;
                    sp->space_em = 0.22f;
                    row->children.push_back(std::move(sp));
                }
                continue;
            }
            auto atom = parse_atom();
            if (!atom) break;

            /* 检查是否紧跟下标 _ 和/或上标 ^ (支持任意顺序、同时出现) */
            std::unique_ptr<Node> sub_n, sup_n;
            while (!eof()) {
                size_t saved = pos;
                skip_spaces();
                if (!eof() && peek() == '_' && !sub_n) {
                    pos++;
                    sub_n = parse_group_or_single();
                } else if (!eof() && peek() == '^' && !sup_n) {
                    pos++;
                    sup_n = parse_group_or_single();
                } else {
                    pos = saved;
                    break;
                }
            }
            if (sub_n || sup_n) {
                if (atom->kind == NodeKind::BigOp) {
                    atom->b = std::move(sub_n);
                    atom->c = std::move(sup_n);
                    row->children.push_back(std::move(atom));
                } else {
                    auto ss = std::make_unique<Node>();
                    ss->kind = NodeKind::SubSup;
                    ss->a = std::move(atom);
                    ss->b = std::move(sub_n);
                    ss->c = std::move(sup_n);
                    row->children.push_back(std::move(ss));
                }
            } else {
                row->children.push_back(std::move(atom));
            }
        }
        return row;
    }

    std::unique_ptr<Node> parse_group_or_single() {
        skip_spaces();
        if (eof()) {
            auto empty = std::make_unique<Node>();
            empty->kind = NodeKind::Row;
            return empty;
        }
        if (peek() == '{') {
            pos++;
            return parse_seq('}', false);
        }
        return parse_atom();
    }

    void apply_style_recursive(Node *n, FontStyle st) {
        if (!n) return;
        if (n->kind == NodeKind::Text && n->style != FontStyle::UI) n->style = st;
        for (auto &ch : n->children) apply_style_recursive(ch.get(), st);
        apply_style_recursive(n->a.get(), st);
        apply_style_recursive(n->b.get(), st);
        apply_style_recursive(n->c.get(), st);
    }

    std::unique_ptr<Node> parse_atom() {
        if (eof()) return nullptr;
        char ch = peek();

        if (ch == '{') {
            pos++;
            return parse_seq('}', false);
        }

        if (ch == '\\') {
            pos++;
            if (eof()) return nullptr;
            char c1 = peek();
            /* 单字符转义: \, \; \! \{ \} \| \  */
            if (!is_ascii_alpha(c1)) {
                pos++;
                if (c1 == ',' || c1 == ';' || c1 == ' ' || c1 == ':') {
                    auto sp = std::make_unique<Node>();
                    sp->kind = NodeKind::Space;
                    sp->space_em = (c1 == ',') ? 0.16f : ((c1 == ';') ? 0.28f : 0.24f);
                    return sp;
                }
                if (c1 == '{' || c1 == '}' || c1 == '|' || c1 == '%') {
                    auto t = std::make_unique<Node>();
                    t->kind = NodeKind::Text;
                    t->style = FontStyle::Roman;
                    t->text = (c1 == '|') ? "‖" : std::string(1, c1);
                    return t;
                }
                auto t = std::make_unique<Node>();
                t->kind = NodeKind::Text;
                t->style = FontStyle::Roman;
                t->text = std::string(1, c1);
                return t;
            }

            /* 读取命令名 */
            size_t st = pos;
            while (!eof() && is_ascii_alpha(peek())) pos++;
            std::string cmd(s + st, pos - st);

            if (cmd == "frac" || cmd == "dfrac" || cmd == "tfrac") {
                auto fn = std::make_unique<Node>();
                fn->kind = NodeKind::Frac;
                fn->a = parse_group_or_single();
                fn->b = parse_group_or_single();
                return fn;
            }
            if (cmd == "sqrt") {
                auto sq = std::make_unique<Node>();
                sq->kind = NodeKind::Sqrt;
                sq->a = parse_group_or_single();
                return sq;
            }
            if (cmd == "hat" || cmd == "tilde" || cmd == "bar" || cmd == "vec" || cmd == "widehat") {
                auto ac = std::make_unique<Node>();
                ac->kind = NodeKind::Accent;
                ac->text = (cmd == "widehat") ? "hat" : cmd;
                ac->a = parse_group_or_single();
                return ac;
            }
            if (cmd == "sum" || cmd == "prod") {
                auto bo = std::make_unique<Node>();
                bo->kind = NodeKind::BigOp;
                bo->text = (cmd == "sum") ? "Σ" : "Π";
                return bo;
            }
            if (cmd == "mathbf" || cmd == "boldsymbol" || cmd == "bm") {
                auto g = parse_group_or_single();
                apply_style_recursive(g.get(), FontStyle::BoldRoman);
                return g;
            }
            if (cmd == "mathcal") {
                auto g = parse_group_or_single();
                apply_style_recursive(g.get(), FontStyle::Italic);
                return g;
            }
            if (cmd == "pmod") {
                auto g = parse_group_or_single();
                auto row = std::make_unique<Node>();
                row->kind = NodeKind::Row;
                auto mk_t = [](const char *tx) { auto n = std::make_unique<Node>(); n->kind = NodeKind::Text; n->style = FontStyle::Roman; n->text = tx; return n; };
                row->children.push_back(mk_t("(mod "));
                row->children.push_back(std::move(g));
                row->children.push_back(mk_t(")"));
                return row;
            }
            if (cmd == "mathrm" || cmd == "text" || cmd == "operatorname") {
                auto g = parse_group_or_single();
                apply_style_recursive(g.get(), FontStyle::Roman);
                return g;
            }
            if (cmd == "mathbb") {
                auto g = parse_group_or_single();
                /* 常见黑板粗体替换 */
                if (g->kind == NodeKind::Row && g->children.size() == 1 && g->children[0]->kind == NodeKind::Text) {
                    std::string &tx = g->children[0]->text;
                    if (tx == "C") tx = "ℂ";
                    else if (tx == "R") tx = "ℝ";
                    else if (tx == "E") tx = "E";
                    g->children[0]->style = FontStyle::BoldRoman;
                } else {
                    apply_style_recursive(g.get(), FontStyle::BoldRoman);
                }
                return g;
            }
            if (cmd == "quad" || cmd == "qquad") {
                auto sp = std::make_unique<Node>();
                sp->kind = NodeKind::Space;
                sp->space_em = (cmd == "qquad") ? 1.4f : 0.75f;
                return sp;
            }
            if (cmd == "begin") {
                skip_spaces();
                std::string env;
                if (!eof() && peek() == '{') {
                    pos++;
                    while (!eof() && peek() != '}') env.push_back(s[pos++]);
                    if (!eof() && peek() == '}') pos++;
                }
                auto mn = std::make_unique<Node>();
                mn->kind = NodeKind::Matrix;
                if (env == "cases") { mn->delim_l = '{'; mn->delim_r = '.'; }
                else if (env == "pmatrix") { mn->delim_l = '('; mn->delim_r = ')'; }
                else { mn->delim_l = '['; mn->delim_r = ']'; }
                while (!eof()) {
                    std::vector<std::unique_ptr<Node>> row_cells;
                    while (!eof()) {
                        row_cells.push_back(parse_seq('\0', false, true));
                        if (!eof() && peek() == '&') { pos++; continue; }
                        break;
                    }
                    mn->grid.push_back(std::move(row_cells));
                    if (strncmp(s + pos, "\\\\", 2) == 0) { pos += 2; continue; }
                    if (strncmp(s + pos, "\\end", 4) == 0) {
                        pos += 4;
                        skip_spaces();
                        if (!eof() && peek() == '{') { while (!eof() && peek() != '}') pos++; if (!eof()) pos++; }
                        break;
                    }
                    break;
                }
                return mn;
            }
            if (cmd == "left") {
                skip_spaces();
                char dl_ch = '(';
                if (!eof()) {
                    if (peek() == '\\' && (s[pos + 1] == '{' || s[pos + 1] == '|')) {
                        dl_ch = s[pos + 1];
                        pos += 2;
                    } else {
                        dl_ch = s[pos++];
                    }
                }
                auto body = parse_seq('\0', true);
                char dr_ch = ')';
                if (match_str("\\right")) {
                    skip_spaces();
                    if (!eof()) {
                        if (peek() == '\\' && (s[pos + 1] == '}' || s[pos + 1] == '|')) {
                            dr_ch = s[pos + 1];
                            pos += 2;
                        } else {
                            dr_ch = s[pos++];
                        }
                    }
                }
                auto dn = std::make_unique<Node>();
                dn->kind = NodeKind::Delim;
                dn->delim_l = dl_ch;
                dn->delim_r = dr_ch;
                dn->a = std::move(body);
                return dn;
            }

            for (const auto &e : kSymTable) {
                if (cmd == e.cmd) {
                    auto t = std::make_unique<Node>();
                    t->kind = NodeKind::Text;
                    t->style = e.style;
                    t->text = e.utf8;
                    return t;
                }
            }
            /* 未知命令: 原样作为正体文本显示 */
            auto t = std::make_unique<Node>();
            t->kind = NodeKind::Text;
            t->style = FontStyle::Roman;
            t->text = cmd;
            return t;
        }

        /* 读取单个 UTF-8 字符 (或连续数字) */
        unsigned char c0 = (unsigned char)ch;
        int clen = utf8_char_len(c0);
        auto t = std::make_unique<Node>();
        t->kind = NodeKind::Text;

        if (c0 >= '0' && c0 <= '9') {
            size_t st = pos;
            while (!eof() && ((s[pos] >= '0' && s[pos] <= '9') || (s[pos] == '.' && s[pos + 1] >= '0' && s[pos + 1] <= '9')))
                pos++;
            t->text.assign(s + st, pos - st);
            t->style = FontStyle::Roman;
            return t;
        }

        t->text.assign(s + pos, (size_t)clen);
        pos += (size_t)clen;

        if (c0 >= 0x80) {
            if (is_cjk_utf8(t->text.c_str())) t->style = FontStyle::UI;
            else t->style = FontStyle::Roman;
        } else if (is_ascii_alpha((char)c0)) {
            t->style = FontStyle::Auto; /* 单变量默认为斜体 */
        } else {
            t->style = FontStyle::Roman;
        }
        return t;
    }
};

static inline ImFont *pick_font(FontStyle st, float sz = 20.0f) {
    ImFont *ui_f = ImGui::GetFont();
    if (st == FontStyle::UI) return ui_f;
    bool use_sm = (sz <= 15.2f);
    if (st == FontStyle::Italic || st == FontStyle::Auto) {
        if (use_sm && g_math_italic_font_sm) return g_math_italic_font_sm;
        if (g_math_italic_font) return g_math_italic_font;
        if (use_sm && g_math_font_sm) return g_math_font_sm;
        if (g_math_font) return g_math_font;
        return ui_f;
    }
    if (use_sm && g_math_font_sm) return g_math_font_sm;
    return g_math_font ? g_math_font : ui_f;
}

/* 测量节点宽度、基线上高度(asc)与基线下深度(desc) */
static void measure(Node *n, float sz, bool compact_ops) {
    if (!n) return;
    switch (n->kind) {
        case NodeKind::Space: {
            n->w = sz * n->space_em;
            n->asc = sz * 0.45f;
            n->desc = sz * 0.25f;
            break;
        }
        case NodeKind::Text: {
            ImFont *f = pick_font(n->style, sz);
            ImVec2 ts = f->CalcTextSizeA(sz, FLT_MAX, 0.0f, n->text.c_str());
            float extra = (n->style == FontStyle::BoldRoman) ? 0.8f : 0.0f;
            /* 二元运算符两侧留微距 */
            bool is_bin = (n->text == "=" || n->text == "+" || n->text == "-" || n->text == "≈" ||
                           n->text == "≤" || n->text == "≥" || n->text == "≠" || n->text == "→" ||
                           n->text == "⇒" || n->text == "←" || n->text == "∈" || n->text == "⊕");
            n->w = ts.x + extra + (is_bin ? sz * 0.22f : 0.0f);
            n->asc = sz * 0.54f;
            n->desc = sz * 0.34f;
            break;
        }
        case NodeKind::Row: {
            float w = 0.0f, asc = sz * 0.50f, desc = sz * 0.30f;
            for (auto &ch : n->children) {
                measure(ch.get(), sz, compact_ops);
                w += ch->w;
                if (ch->asc > asc) asc = ch->asc;
                if (ch->desc > desc) desc = ch->desc;
            }
            n->w = w; n->asc = asc; n->desc = desc;
            break;
        }
        case NodeKind::SubSup: {
            measure(n->a.get(), sz, compact_ops);
            float ssz = std::max(11.5f, sz * 0.73f);
            float sw = 0.0f;
            float asc = n->a ? n->a->asc : sz * 0.5f;
            float desc = n->a ? n->a->desc : sz * 0.3f;
            if (n->b) {
                measure(n->b.get(), ssz, true);
                sw = std::max(sw, n->b->w);
                desc = std::max(desc, sz * 0.24f + n->b->desc + n->b->asc * 0.35f);
            }
            if (n->c) {
                measure(n->c.get(), ssz, true);
                sw = std::max(sw, n->c->w);
                asc = std::max(asc, sz * 0.30f + n->c->asc + n->c->desc * 0.30f);
            }
            n->w = (n->a ? n->a->w : 0.0f) + sw + sz * 0.06f;
            n->asc = asc;
            n->desc = desc;
            break;
        }
        case NodeKind::Frac: {
            float fsz = std::max(12.5f, sz * 0.88f);
            measure(n->a.get(), fsz, true);
            measure(n->b.get(), fsz, true);
            float bw = std::max(n->a ? n->a->w : 0.0f, n->b ? n->b->w : 0.0f) + sz * 0.45f;
            float gap = sz * 0.14f;
            n->w = bw + sz * 0.16f;
            n->asc = gap + (n->a ? (n->a->asc + n->a->desc) : fsz);
            n->desc = gap + (n->b ? (n->b->asc + n->b->desc) : fsz);
            break;
        }
        case NodeKind::Sqrt: {
            measure(n->a.get(), sz, compact_ops);
            float hook_w = sz * 0.56f;
            float pad_top = sz * 0.16f;
            n->w = hook_w + (n->a ? n->a->w : 0.0f) + sz * 0.16f;
            n->asc = (n->a ? n->a->asc : sz * 0.5f) + pad_top;
            n->desc = (n->a ? n->a->desc : sz * 0.3f) + sz * 0.04f;
            break;
        }
        case NodeKind::Accent: {
            measure(n->a.get(), sz, compact_ops);
            n->w = n->a ? n->a->w : sz * 0.5f;
            n->asc = (n->a ? n->a->asc : sz * 0.5f) + sz * 0.24f;
            n->desc = n->a ? n->a->desc : sz * 0.3f;
            break;
        }
        case NodeKind::BigOp: {
            float osz = compact_ops ? (sz * 1.15f) : (sz * 1.38f);
            ImFont *f = pick_font(FontStyle::Roman, osz);
            ImVec2 os = f->CalcTextSizeA(osz, FLT_MAX, 0.0f, n->text.c_str());
            float lsz = std::max(11.0f, sz * 0.68f);
            if (n->b) measure(n->b.get(), lsz, true);
            if (n->c) measure(n->c.get(), lsz, true);
            if (compact_ops) {
                float sw = 0.0f;
                if (n->b) sw = std::max(sw, n->b->w);
                if (n->c) sw = std::max(sw, n->c->w);
                n->w = os.x + sw + sz * 0.14f;
                n->asc = osz * 0.55f + (n->c ? n->c->asc * 0.4f : 0.0f);
                n->desc = osz * 0.42f + (n->b ? n->b->desc * 0.4f : 0.0f);
            } else {
                float cw = os.x;
                if (n->b) cw = std::max(cw, n->b->w);
                if (n->c) cw = std::max(cw, n->c->w);
                n->w = cw + sz * 0.24f;
                n->asc = osz * 0.50f + (n->c ? (n->c->asc + n->c->desc + sz * 0.04f) : 0.0f);
                n->desc = osz * 0.46f + (n->b ? (n->b->asc + n->b->desc + sz * 0.04f) : 0.0f);
            }
            break;
        }
        case NodeKind::Matrix: {
            float csz = std::max(11.0f, sz * 0.86f);
            size_t nrows = n->grid.size(), ncols = 0;
            for (auto &r : n->grid) ncols = std::max(ncols, r.size());
            n->col_w.assign(ncols, 0.0f);
            n->row_asc.assign(nrows, csz * 0.52f);
            n->row_desc.assign(nrows, csz * 0.34f);
            for (size_t r = 0; r < nrows; r++) {
                for (size_t c = 0; c < n->grid[r].size(); c++) {
                    measure(n->grid[r][c].get(), csz, true);
                    n->col_w[c] = std::max(n->col_w[c], n->grid[r][c]->w);
                    n->row_asc[r] = std::max(n->row_asc[r], n->grid[r][c]->asc);
                    n->row_desc[r] = std::max(n->row_desc[r], n->grid[r][c]->desc);
                }
            }
            float tot_w = 0.0f;
            float col_gap = sz * 0.55f;
            for (size_t c = 0; c < ncols; c++) tot_w += n->col_w[c] + (c + 1 < ncols ? col_gap : 0.0f);
            float tot_h = 0.0f;
            float row_gap = sz * 0.24f;
            for (size_t r = 0; r < nrows; r++) tot_h += (n->row_asc[r] + n->row_desc[r]) + (r + 1 < nrows ? row_gap : 0.0f);
            float dw = sz * 0.34f;
            float lw = (n->delim_l == '.') ? 0.0f : dw;
            float rw = (n->delim_r == '.') ? 0.0f : dw;
            n->w = lw + tot_w + rw + sz * 0.28f;
            n->asc = tot_h * 0.5f + sz * 0.10f;
            n->desc = tot_h * 0.5f + sz * 0.10f;
            break;
        }
        case NodeKind::Delim: {
            measure(n->a.get(), sz, compact_ops);
            float dw = sz * 0.32f;
            float lw = (n->delim_l == '.') ? 0.0f : dw;
            float rw = (n->delim_r == '.') ? 0.0f : dw;
            n->w = lw + (n->a ? n->a->w : 0.0f) + rw + sz * 0.12f;
            n->asc = (n->a ? n->a->asc : sz * 0.5f) + sz * 0.08f;
            n->desc = (n->a ? n->a->desc : sz * 0.3f) + sz * 0.08f;
            break;
        }
    }
}

static void draw_delim_glyph(ImDrawList *dl, char ch, float x, float y_top, float y_bot, float w, ImU32 col) {
    if (ch == '.') return;
    float ym = 0.5f * (y_top + y_bot);
    float th = 1.45f;
    if (ch == '(') {
        ImVec2 p0(x + w * 0.85f, y_top);
        ImVec2 p1(x + w * 0.15f, y_top + (y_bot - y_top) * 0.28f);
        ImVec2 p2(x + w * 0.15f, y_bot - (y_bot - y_top) * 0.28f);
        ImVec2 p3(x + w * 0.85f, y_bot);
        dl->AddBezierCubic(p0, p1, p2, p3, col, th);
    } else if (ch == ')') {
        ImVec2 p0(x + w * 0.15f, y_top);
        ImVec2 p1(x + w * 0.85f, y_top + (y_bot - y_top) * 0.28f);
        ImVec2 p2(x + w * 0.85f, y_bot - (y_bot - y_top) * 0.28f);
        ImVec2 p3(x + w * 0.15f, y_bot);
        dl->AddBezierCubic(p0, p1, p2, p3, col, th);
    } else if (ch == '[') {
        float lx = x + w * 0.30f;
        dl->AddLine(ImVec2(lx, y_top), ImVec2(lx, y_bot), col, th);
        dl->AddLine(ImVec2(lx, y_top), ImVec2(x + w * 0.88f, y_top), col, th);
        dl->AddLine(ImVec2(lx, y_bot), ImVec2(x + w * 0.88f, y_bot), col, th);
    } else if (ch == ']') {
        float rx = x + w * 0.70f;
        dl->AddLine(ImVec2(rx, y_top), ImVec2(rx, y_bot), col, th);
        dl->AddLine(ImVec2(x + w * 0.12f, y_top), ImVec2(rx, y_top), col, th);
        dl->AddLine(ImVec2(x + w * 0.12f, y_bot), ImVec2(rx, y_bot), col, th);
    } else if (ch == '|') {
        float mx = x + w * 0.50f;
        dl->AddLine(ImVec2(mx, y_top), ImVec2(mx, y_bot), col, th);
    } else if (ch == '{') {
        float rx = x + w * 0.85f, mx = x + w * 0.45f, lx = x + w * 0.12f;
        dl->AddLine(ImVec2(rx, y_top), ImVec2(mx, y_top + 3.0f), col, th);
        dl->AddLine(ImVec2(mx, y_top + 3.0f), ImVec2(mx, ym - 2.5f), col, th);
        dl->AddLine(ImVec2(mx, ym - 2.5f), ImVec2(lx, ym), col, th);
        dl->AddLine(ImVec2(lx, ym), ImVec2(mx, ym + 2.5f), col, th);
        dl->AddLine(ImVec2(mx, ym + 2.5f), ImVec2(mx, y_bot - 3.0f), col, th);
        dl->AddLine(ImVec2(mx, y_bot - 3.0f), ImVec2(rx, y_bot), col, th);
    } else if (ch == '}') {
        float lx = x + w * 0.15f, mx = x + w * 0.55f, rx = x + w * 0.88f;
        dl->AddLine(ImVec2(lx, y_top), ImVec2(mx, y_top + 3.0f), col, th);
        dl->AddLine(ImVec2(mx, y_top + 3.0f), ImVec2(mx, ym - 2.5f), col, th);
        dl->AddLine(ImVec2(mx, ym - 2.5f), ImVec2(rx, ym), col, th);
        dl->AddLine(ImVec2(rx, ym), ImVec2(mx, ym + 2.5f), col, th);
        dl->AddLine(ImVec2(mx, ym + 2.5f), ImVec2(mx, y_bot - 3.0f), col, th);
        dl->AddLine(ImVec2(mx, y_bot - 3.0f), ImVec2(lx, y_bot), col, th);
    }
}

/* 绘制节点: axis_y 为数学中轴线(即等号与分数线所在水平线) */
static void render(ImDrawList *dl, const Node *n, float x, float axis_y, float sz, ImU32 col, bool compact_ops) {
    if (!n) return;
    switch (n->kind) {
        case NodeKind::Space:
            break;
        case NodeKind::Text: {
            ImFont *f = pick_font(n->style, sz);
            bool is_bin = (n->text == "=" || n->text == "+" || n->text == "-" || n->text == "≈" ||
                           n->text == "≤" || n->text == "≥" || n->text == "≠" || n->text == "→" ||
                           n->text == "⇒" || n->text == "←" || n->text == "∈" || n->text == "⊕");
            float pad = is_bin ? (sz * 0.11f) : 0.0f;
            float ty = axis_y - sz * 0.52f;
            float rx = floorf(x + pad + 0.5f), ry = floorf(ty + 0.5f);
            dl->AddText(f, sz, ImVec2(rx, ry), col, n->text.c_str());
            if (n->style == FontStyle::BoldRoman) {
                dl->AddText(f, sz, ImVec2(rx + 1.0f, ry), col, n->text.c_str());
            }
            break;
        }
        case NodeKind::Row: {
            float cx = x;
            for (const auto &ch : n->children) {
                render(dl, ch.get(), cx, axis_y, sz, col, compact_ops);
                cx += ch->w;
            }
            break;
        }
        case NodeKind::SubSup: {
            if (n->a) render(dl, n->a.get(), x, axis_y, sz, col, compact_ops);
            float sx = x + (n->a ? n->a->w : 0.0f) + sz * 0.02f;
            float ssz = std::max(11.5f, sz * 0.73f);
            if (n->b) {
                float sub_y = axis_y + sz * 0.28f;
                render(dl, n->b.get(), sx, sub_y, ssz, col, true);
            }
            if (n->c) {
                float sup_y = axis_y - sz * 0.34f;
                render(dl, n->c.get(), sx, sup_y, ssz, col, true);
            }
            break;
        }
        case NodeKind::Frac: {
            float fsz = std::max(12.5f, sz * 0.88f);
            float bar_w = n->w - sz * 0.16f;
            float bx = x + sz * 0.08f;
            float gap = sz * 0.14f;
            /* 分子居中 */
            if (n->a) {
                float nx = bx + (bar_w - n->a->w) * 0.5f;
                float ny = axis_y - gap - n->a->desc;
                render(dl, n->a.get(), nx, ny, fsz, col, true);
            }
            /* 水平分数线 */
            float by = floorf(axis_y) + 0.5f;
            dl->AddLine(ImVec2(floorf(bx), by), ImVec2(floorf(bx + bar_w), by), col, 1.6f);
            /* 分母居中 */
            if (n->b) {
                float dx = bx + (bar_w - n->b->w) * 0.5f;
                float dy = axis_y + gap + n->b->asc;
                render(dl, n->b.get(), dx, dy, fsz, col, true);
            }
            break;
        }
        case NodeKind::Sqrt: {
            float hook_w = sz * 0.56f;
            float y_top = axis_y - n->asc + sz * 0.04f;
            float y_bot = axis_y + n->desc - sz * 0.04f;
            float y_mid = axis_y + sz * 0.06f;
            float x0 = x + sz * 0.04f;
            float x1 = x0 + hook_w * 0.28f;
            float x2 = x0 + hook_w * 0.58f;
            float x3 = x + hook_w;
            float x_end = x + n->w - sz * 0.06f;
            dl->AddLine(ImVec2(x0, y_mid), ImVec2(x1, y_mid - sz * 0.06f), col, 1.35f);
            dl->AddLine(ImVec2(x1, y_mid - sz * 0.06f), ImVec2(x2, y_bot), col, 1.75f);
            dl->AddLine(ImVec2(x2, y_bot), ImVec2(x3, y_top), col, 1.45f);
            dl->AddLine(ImVec2(x3, y_top), ImVec2(x_end, y_top), col, 1.35f);
            if (n->a) render(dl, n->a.get(), x3 + sz * 0.04f, axis_y, sz, col, compact_ops);
            break;
        }
        case NodeKind::Accent: {
            if (n->a) render(dl, n->a.get(), x, axis_y, sz, col, compact_ops);
            float bw = n->a ? n->a->w : sz * 0.5f;
            float ay = axis_y - (n->a ? n->a->asc : sz * 0.5f) - sz * 0.03f;
            float xm = x + bw * 0.50f;
            float aw = std::max(sz * 0.34f, std::min(bw * 0.72f, sz * 0.65f));
            if (n->text == "hat") {
                dl->AddLine(ImVec2(xm - aw * 0.5f, ay), ImVec2(xm, ay - sz * 0.16f), col, 1.4f);
                dl->AddLine(ImVec2(xm, ay - sz * 0.16f), ImVec2(xm + aw * 0.5f, ay), col, 1.4f);
            } else if (n->text == "bar") {
                dl->AddLine(ImVec2(xm - aw * 0.5f, ay - sz * 0.07f), ImVec2(xm + aw * 0.5f, ay - sz * 0.07f), col, 1.4f);
            } else if (n->text == "tilde") {
                ImVec2 p0(xm - aw * 0.5f, ay - sz * 0.02f);
                ImVec2 p1(xm - aw * 0.16f, ay - sz * 0.18f);
                ImVec2 p2(xm + aw * 0.16f, ay + sz * 0.08f);
                ImVec2 p3(xm + aw * 0.5f, ay - sz * 0.08f);
                dl->AddBezierCubic(p0, p1, p2, p3, col, 1.35f);
            } else if (n->text == "vec") {
                float vy = ay - sz * 0.08f;
                dl->AddLine(ImVec2(xm - aw * 0.5f, vy), ImVec2(xm + aw * 0.5f, vy), col, 1.3f);
                dl->AddLine(ImVec2(xm + aw * 0.22f, vy - sz * 0.08f), ImVec2(xm + aw * 0.5f, vy), col, 1.3f);
                dl->AddLine(ImVec2(xm + aw * 0.22f, vy + sz * 0.08f), ImVec2(xm + aw * 0.5f, vy), col, 1.3f);
            }
            break;
        }
        case NodeKind::BigOp: {
            float osz = compact_ops ? (sz * 1.15f) : (sz * 1.38f);
            ImFont *f = pick_font(FontStyle::Roman, osz);
            ImVec2 os = f->CalcTextSizeA(osz, FLT_MAX, 0.0f, n->text.c_str());
            float lsz = std::max(11.0f, sz * 0.68f);
            if (compact_ops) {
                dl->AddText(f, osz, ImVec2(floorf(x + 0.5f), floorf(axis_y - osz * 0.54f + 0.5f)), col, n->text.c_str());
                float sx = x + os.x + sz * 0.04f;
                if (n->b) render(dl, n->b.get(), sx, axis_y + sz * 0.30f, lsz, col, true);
                if (n->c) render(dl, n->c.get(), sx, axis_y - sz * 0.32f, lsz, col, true);
            } else {
                float cx = x + n->w * 0.5f;
                dl->AddText(f, osz, ImVec2(floorf(cx - os.x * 0.5f + 0.5f), floorf(axis_y - osz * 0.52f + 0.5f)), col, n->text.c_str());
                if (n->c) render(dl, n->c.get(), cx - n->c->w * 0.5f, axis_y - osz * 0.50f - n->c->desc - sz * 0.02f, lsz, col, true);
                if (n->b) render(dl, n->b.get(), cx - n->b->w * 0.5f, axis_y + osz * 0.46f + n->b->asc + sz * 0.02f, lsz, col, true);
            }
            break;
        }
        case NodeKind::Matrix: {
            float csz = std::max(11.0f, sz * 0.86f);
            float dw = sz * 0.34f;
            float lw = (n->delim_l == '.') ? 0.0f : dw;
            float y_top = axis_y - n->asc + sz * 0.04f;
            float y_bot = axis_y + n->desc - sz * 0.04f;
            draw_delim_glyph(dl, n->delim_l, x + sz * 0.04f, y_top, y_bot, dw, col);
            float col_gap = sz * 0.55f, row_gap = sz * 0.24f;
            float tot_h = 0.0f;
            for (size_t r = 0; r < n->grid.size(); r++) tot_h += (n->row_asc[r] + n->row_desc[r]) + (r + 1 < n->grid.size() ? row_gap : 0.0f);
            float cur_y = axis_y - tot_h * 0.5f;
            for (size_t r = 0; r < n->grid.size(); r++) {
                float r_axis = cur_y + n->row_asc[r];
                float cx = x + sz * 0.12f + lw;
                for (size_t c = 0; c < n->grid[r].size(); c++) {
                    float cell_x = (n->delim_l == '{') ? cx : (cx + (n->col_w[c] - n->grid[r][c]->w) * 0.5f);
                    render(dl, n->grid[r][c].get(), cell_x, r_axis, csz, col, true);
                    cx += n->col_w[c] + col_gap;
                }
                cur_y += n->row_asc[r] + n->row_desc[r] + row_gap;
            }
            if (n->delim_r != '.') {
                draw_delim_glyph(dl, n->delim_r, x + n->w - dw - sz * 0.04f, y_top, y_bot, dw, col);
            }
            break;
        }
        case NodeKind::Delim: {
            float dw = sz * 0.32f;
            float lw = (n->delim_l == '.') ? 0.0f : dw;
            float y_top = axis_y - n->asc + sz * 0.04f;
            float y_bot = axis_y + n->desc - sz * 0.04f;
            draw_delim_glyph(dl, n->delim_l, x + sz * 0.04f, y_top, y_bot, dw, col);
            if (n->a) render(dl, n->a.get(), x + sz * 0.06f + lw, axis_y, sz, col, compact_ops);
            draw_delim_glyph(dl, n->delim_r, x + sz * 0.08f + lw + (n->a ? n->a->w : 0.0f), y_top, y_bot, dw, col);
            break;
        }
    }
}

struct Metrics {
    float w, asc, desc;
};

static inline Metrics measure_tex(const char *tex, float sz, bool compact_ops = true) {
    Parser p(tex);
    auto root = p.parse_all();
    measure(root.get(), sz, compact_ops);
    return { root->w, root->asc, root->desc };
}

/* 直接在指定屏幕坐标 (x, axis_y) 渲染标准 LaTeX 字符串 (不推进 ImGui 光标) */
static inline Metrics draw_tex_at(ImDrawList *dl, float x, float axis_y, float sz, ImU32 col, const char *tex, bool compact_ops = true) {
    Parser p(tex);
    auto root = p.parse_all();
    measure(root.get(), sz, compact_ops);
    render(dl, root.get(), x, axis_y, sz, col, compact_ops);
    return { root->w, root->asc, root->desc };
}

} /* namespace latex_math */

#endif /* EM3D_LATEX_MATH_HPP */
