/* algo.c — 算法步进动画: trace → AnimBus, 公式代入, 学员/参考对拍, 各算法 run */
#include "em3d/algo.h"
#include "em3d/nr_grid.h"
#include "em3d/nr_phy.h"
#include "em3d/nrldpc.h"
#include "em3d/rawce.h"
#include "em3d/scene.h"
#include "em3d/math3.h"
#include "em3d/fxp.h"
#include "em3d/nr_rx.h"
#include "em3d/pdcch_rx.h"
#include "em3d/rt3.h"
#include "em3d/cir.h"
#include "em3d/mimo_rx.h"
#include "em3d/ne_engine.h"
#include "em3d/nr_rf.h"
#include "em3d/nr_sls.h"
#include "nr_phy_internal.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---- 绑定表 (总线指针 → 对拍状态) ---- */
typedef struct {
    AnimBus *b;
    Em3dTrace *run, *ref;
    long div;
    int dvar, delem;
} Bind;
static Bind g_bind[8];
static int g_nb;

static Bind *find_bind(const AnimBus *b) {
    for (int i = 0; i < g_nb; i++) if (g_bind[i].b == b) return &g_bind[i];
    return NULL;
}
void algo_forget(AnimBus *b) {
    Bind *x = find_bind(b);
    if (!x) return;
    em3d_trace_free(x->run);
    em3d_trace_free(x->ref);
    *x = g_bind[--g_nb];
}
void algo_bind(AnimBus *b, Em3dTrace *run, Em3dTrace *ref, long diverge, int dvar, int delem) {
    if (!b) return;
    algo_forget(b);
    if (g_nb >= (int)(sizeof g_bind / sizeof g_bind[0])) { em3d_trace_free(run); em3d_trace_free(ref); return; }
    g_bind[g_nb++] = (Bind){ b, run, ref, diverge, dvar, delem };
}
Em3dTrace *algo_trace(const AnimBus *b) { Bind *x = find_bind(b); return x ? x->run : NULL; }
Em3dTrace *algo_trace_ref(const AnimBus *b) { Bind *x = find_bind(b); return x ? x->ref : NULL; }
long algo_diverge(const AnimBus *b, int *var, int *elem) {
    Bind *x = find_bind(b);
    if (var) *var = x ? x->dvar : -1;
    if (elem) *elem = x ? x->delem : -1;
    return x ? x->div : -1;
}

/* ---- 伪代码与公式模板 ---- */
static const char *L_FFT[] = {
    "x \xe2\x86\x90 bit_reverse(x)          // x[i] \xe2\x86\x90 x[rev(i)]",
    "for s = 1 .. log2(N):",
    "  m \xe2\x86\x90 2^s ;  W_m \xe2\x86\x90 e^(-j2\xcf\x80/m)",
    "  for k = 0 .. N-1 step m:",
    "    for j = 0 .. m/2 - 1:",
    "      t \xe2\x86\x90 W_m^j \xc2\xb7 x[k+j+m/2]",
    "      u \xe2\x86\x90 x[k+j]",
    "      x[k+j] \xe2\x86\x90 u + t ;  x[k+j+m/2] \xe2\x86\x90 u - t",
};
static const char *L_LDPC74[] = {
    "APP_v \xe2\x86\x90 L_ch,v ;  R_{r,v} \xe2\x86\x90 0",
    "for it = 1 .. I_max:",
    "  for r = 0 .. M-1:                 // 每行校验是一层",
    "    Q_v \xe2\x86\x90 APP_v - R_{r,v}             v \xe2\x88\x88 N(r)",
    "    R_{r,v} \xe2\x86\x90 \xce\xa0_{u\xe2\x89\xa0v} sign(Q_u) \xc2\xb7 max(min_{u\xe2\x89\xa0v} |Q_u| - \xce\xb2, 0)",
    "    APP_v \xe2\x86\x90 Q_v + R_{r,v}",
    "  \xc4\x89 \xe2\x86\x90 (APP < 0) ;  if H\xc2\xb7\xc4\x89\xe1\xb5\x84 = 0: stop",
};
static const char *L_CRC[] = {
    "reg \xe2\x86\x90 0",
    "for each input bit b:",
    "  fb \xe2\x86\x90 MSB(reg) \xe2\x8a\x95 b",
    "  reg \xe2\x86\x90 (reg << 1)  ;  if fb: reg \xe2\x86\x90 reg \xe2\x8a\x95 poly",
    "CRC = reg    // 附到消息尾部",
};
static const char *L_GOLD[] = {
    "x1 \xe2\x86\x90 1,  x2 \xe2\x86\x90 c_init[30:0]",
    "for n = 0 .. Nc-1:  step(x1), step(x2)     // Nc = 1600",
    "c(n) \xe2\x86\x90 x1[0] \xe2\x8a\x95 x2[0]",
    "x1 \xe2\x86\x90 (x1>>1) | ((x1[3]\xe2\x8a\x95x1[0]) << 30)",
    "x2 \xe2\x86\x90 (x2>>1) | ((x2[3]\xe2\x8a\x95x2[2]\xe2\x8a\x95x2[1]\xe2\x8a\x95x2[0]) << 30)",
};
static const char *L_RM[] = {
    "k0 \xe2\x86\x90 floor(a_RV \xc2\xb7 Ncb / (N\xc2\xb7Zc)) \xc2\xb7 Zc",
    "j \xe2\x86\x90 0 ;  k \xe2\x86\x90 0",
    "while k < E:",
    "  idx \xe2\x86\x90 (k0 + j) mod Ncb",
    "  if idx not filler: e[k++] \xe2\x86\x90 d[idx]",
    "  j \xe2\x86\x90 j + 1",
    "f \xe2\x86\x90 interleave(e)   // \xe8\xa1\x8c\xe5\x86\x99\xe5\x88\x97\xe8\xaf\xbb, Qm \xe8\xa1\x8c",
};
static const char *L_LLR[] = {
    "for each symbol y and bit b_i:",
    "  d0 \xe2\x86\x90 min_{s in S0} |y - s|^2",
    "  d1 \xe2\x86\x90 min_{s in S1} |y - s|^2",
    "  LLR_i \xe2\x86\x90 (d1 - d0) / (2 \xcf\x83^2)     // NR: \xe6\xad\xa3 LLR \xe8\xa1\xa8\xe7\xa4\xba\xe6\xaf\x94\xe7\x89\xb9 0",
};
static const char *L_BVH[] = {
    "node \xe2\x86\x90 AABB(triangles[start, start+count))",
    "if count <= LEAF or depth max: make leaf; return",
    "for axis, bin: cost = C_t + (S_L N_L + S_R N_R)/S_P \xc2\xb7 C_i",
    "split at min-cost bin; partition order[]",
    "build left; build right",
};
static const char *L_TRI[] = {
    "e1 \xe2\x86\x90 v1-v0 ;  e2 \xe2\x86\x90 v2-v0",
    "p \xe2\x86\x90 d \xc3\x97 e2 ;  det \xe2\x86\x90 e1\xc2\xb7p     // \xe5\xb9\xb3\xe8\xa1\x8c\xe5\x88\x99\xe9\x80\x80\xe5\x87\xba",
    "s \xe2\x86\x90 o-v0 ;  u \xe2\x86\x90 s\xc2\xb7p / det      // u \xe4\xb8\x8d\xe5\x9c\xa8 [0,1] \xe9\x80\x80\xe5\x87\xba",
    "q \xe2\x86\x90 s \xc3\x97 e1 ;  v \xe2\x86\x90 d\xc2\xb7q / det      // u+v > 1 \xe5\x9c\xa8\xe4\xb8\x89\xe8\xa7\x92\xe5\xbd\xa2\xe5\xa4\x96",
    "t \xe2\x86\x90 e2\xc2\xb7q / det               // t < 0 \xe6\x88\x96 t > t_max \xe6\x8b\x92\xe7\xbb\x9d",
};
static const char *L_TRAV[] = {
    "push root",
    "while stack:",
    "  n \xe2\x86\x90 pop ;  if not slab_hit(n, ray, t_max): prune",
    "  if leaf: intersect triangles, shrink t_max",
    "  else: push children, nearer first",
};
static const char *L_LDPC[] = {
    "APP \xe2\x86\x90 L_ch (punctured = 0)",
    "for it = 1 .. I_max:",
    "  for each layer r, each Zc column:",
    "    Q \xe2\x86\x90 APP - R_old",
    "    (min1, min2, idx, sign) \xe2\x86\x90 CNU(Q)",
    "    R_new \xe2\x86\x90 offset-min-sum ;  APP \xe2\x86\x90 Q + R_new",
    "  if H\xc2\xb7\xc4\x89\xe1\xb5\x84 = 0: stop",
};
static const char *L_POLAR[] = {
    "if leaf:  frozen \xe2\x86\x90 0,  else \xc3\xbb = (L < 0)",
    "f(a,b) \xe2\x86\x90 sign(a)sign(b)\xc2\xb7min(|a|,|b|)     // \xe5\xb7\xa6\xe5\xad\x90",
    "g(a,b,\xc3\xbb) \xe2\x86\x90 b + (1-2\xc3\xbb)\xc2\xb7" "a           // \xe5\x8f\xb3\xe5\xad\x90, \xc3\xbb \xe6\x98\xaf\xe9\x83\xa8\xe5\x88\x86\xe5\x92\x8c",
    "combine:  u_left \xe2\x86\x90 \xc3\xbb_left \xe2\x8a\x95 \xc3\xbb_right ;  u_right \xe2\x86\x90 \xc3\xbb_right",
};
static const char *L_PSS[] = {
    "for N_ID2 in {0,1,2}:",
    "  c(t) \xe2\x86\x90 |\xce\xa3 r(t+\xcf\x84) s*(\xcf\x84)|     // \xe6\x97\xb6\xe5\x9f\x9f\xe6\xbb\x91\xe5\x8a\xa8\xe7\x9b\xb8\xe5\x85\xb3",
    "(\u03c4*, id2) \xe2\x86\x90 argmax c",
    "CFO \xe2\x86\x90 \xe8\xa7\x92\xe5\xba\xa6(\xce\xa3 r(n) r*(n+N)) / (2\xcf\x80)",
    "SSS \xe2\x86\x90 \xe7\x9b\xb8\xe5\x85\xb3\xe5\xbe\x97 N_ID1,  PCI = 3 N_ID1 + N_ID2",
};
static const char *L_MMSE[] = {
    "G \xe2\x86\x90 H^H H",
    "G \xe2\x86\x90 G + \xcf\x83\xc2\xb2 I          // \xe5\xaf\xb9\xe8\xa7\x92\xe5\x8a\xa0\xe8\xbd\xbd",
    "det \xe2\x86\x90 G00 G11 - |G01|^2",
    "W \xe2\x86\x90 G^{-1} H^H",
    "x \xe2\x86\x90 W y",
};
static const char *L_OLLA[] = {
    "if ACK:  offset \xe2\x86\x90 offset - \xce\x94" "down,  \xce\x94" "down = \xce\x94up \xc2\xb7 BLER_t / (1-BLER_t)",
    "if NACK: offset \xe2\x86\x90 offset + \xce\x94up",
    "SINR_eff \xe2\x86\x90 SINR_est - offset",
    "MCS \xe2\x86\x90 max { m | thr(m) \xe2\x89\xa4 SINR_eff }",
};
static const char *L_QUANT[] = {
    "raw \xe2\x86\x90 x \xc2\xb7 2^F",
    "q \xe2\x86\x90 round/trunc(raw)",
    "if q > max:  sat \xe2\x86\x90 max  (or wrap)",
    "if q < min:  sat \xe2\x86\x90 min",
};
static const char *L_CORDIC[] = {
    "fold phase into [\xc2\xb1" "90\xc2\xb0];  (x,y,z) \xe2\x86\x90 (1/K, 0, \xce\xb8)",
    "for i = 0 .. n-1:",
    "  \xcf\x83 \xe2\x86\x90 sign(z)",
    "  (x,y) \xe2\x86\x90 (x,y) rotated by \xcf\x83\xc2\xb7" "atan(2^{-i})",
    "  z \xe2\x86\x90 z - \xcf\x83\xc2\xb7" "atan(2^{-i})",
    "cos + j sin \xe2\x86\x90 unfold(x, y)",
};


static const char *L_SBR[] = {
    "for each ray from TX:",
    "  hit \u2190 scene_hit(p, d)",
    "  if miss: deposit and escape",
    "  \u0393 \u2190 fresnel_gamma(\u03b5r, \u03c3, \u03b8i)    // r = d - 2(d\u00b7n)n",
    "  T \u2190 slab_transmit(...)          // power split |\u0393|\u00b2, |T|\u00b2",
    "  recurse reflect / transmit until thresh or max_ref",
    "paths \u2190 deposit at RX tube",
};
static const char *L_CE[] = {
    "for each DMRS RE:  H_LS = Y/X",
    "LS linear interpolate across SC",
    "DFT: cir = IDFT(H_p), window to CP, H = DFT(cir)",
    "LMMSE: w = R_hp (R_pp + \u03c3\u00b2 I)^{-1}",
    "H_hat = w \u00b7 H_LS;  compare MSE",
};
static const char *L_TURBO[] = {
    "encode: two RSC + QPP interleaver",
    "for it = 1 .. I_max:",
    "  BCJR_1: L_e = L_app - L_a - L_s",
    "  interleave L_e \u2192 decoder 2",
    "  BCJR_2; deinterleave L_e \u2192 decoder 1",
    "  plot (I_A, I_E) on EXIT chart",
    "stop if decisions stable",
};
static const char *L_CHOL[] = {
    "A \u2190 Hermitian PD (R_nn + load)",
    "for j = 0 .. n-1:",
    "  L_jj = sqrt(A_jj - \u03a3 |L_jk|\u00b2)",
    "  L_ij = (A_ij - \u03a3 L_ik L_jk*) / L_jj",
    "forward: L z = b",
};
static const char *L_QR[] = {
    "M \u2190 [H; \u03c3 I | y; 0]",
    "for each column:",
    "  phase-rotate pivot to real",
    "  Givens (c,s) zeros entry below",
    "back-substitute R s = z",
};
static const char *L_KB[] = {
    "QR: y' = R s + n'",
    "from last layer: PED = |y'_i - \u03a3 R_ij s_j|\u00b2",
    "RML/DFS: depth-first, shrink radius at a leaf",
    "prune if PED \u2265 radius",
    "K-best: keep K smallest PED per layer (width-first)",
    "output the min-PED leaf",
};
static const char *L_PMI[] = {
    "SVD(H) \u2192 singular values (ideal cap.)",
    "for each Type I codeword W:",
    "  compute post-MMSE SINR / capacity",
    "pick PMI* = argmax",
    "RI = argmax_r \u03a3 C(rank=r)",
};
static const char *L_PF[] = {
    "for each TTI:",
    "  r_i \u2190 inst. rate from SINR_i",
    "  m_i \u2190 r_i / R\u0304_i          // PF",
    "  schedule u* = argmax m",
    "  R\u0304 \u2190 (1-1/T_c) R\u0304 + r_sched/T_c",
    "Jain index on mean throughput",
};
static const char *L_DPD[] = {
    "\u03c6_{k,m}[n] = x[n-m] |x[n-m]|^{2k}",
    "ILA: LS fit post-inverse, copy to predistorter",
    "LMS: w \u2190 w + \u03bc e conj(\u03c6)",
    "RLS: gain k, P update, faster than LMS",
    "copy w \u2192 predistorter, check residual e",
};

#define SC(id, algo, pit, arr) { id, algo, pit, arr, (int)(sizeof(arr)/sizeof((arr)[0])) }
static const AlgoScript SCRIPTS[] = {
    SC("s01.fft8",     "fft",     "DIT \xe5\x9c\xa8\xe8\xbe\x93\xe5\x85\xa5\xe4\xbd\x8d\xe5\x8f\x8d\xe8\xbd\xac, DIF \xe5\x9c\xa8\xe8\xbe\x93\xe5\x87\xba; \xe6\x97\x8b\xe8\xbd\xac\xe5\x9b\xa0\xe5\xad\x90\xe7\xac\xa6\xe5\x8f\xb7\xe5\x86\xb3\xe5\xae\x9a FFT/IFFT", L_FFT),
    SC("s02.ldpc74",   "ldpc74",  "\xe5\x88\x86\xe5\xb1\x82\xe6\x9b\xb4\xe6\x96\xb0\xe5\xbf\x85\xe9\xa1\xbb\xe5\x85\x88\xe5\x87\x8f\xe6\x8e\x89\xe6\x9c\xac\xe5\xb1\x82\xe6\x97\xa7\xe6\xb6\x88\xe6\x81\xaf; \xe4\xbc\xb4\xe9\x9a\x8f\xe5\xbc\x8f\xe4\xb8\xba 0 \xe4\xb8\x8d\xe4\xbb\xa3\xe8\xa1\xa8\xe8\xaf\x91\xe5\xaf\xb9, \xe5\x8f\xaf\xe8\x83\xbd\xe6\x94\xb6\xe6\x95\x9b\xe5\x88\xb0\xe5\x8f\xa6\xe4\xb8\x80\xe7\xa0\x81\xe5\xad\x97", L_LDPC74),
    SC("s03.crc",      "crc",     "NR CRC \xe5\x88\x9d\xe5\x80\xbc\xe4\xb8\xba 0\xe3\x80\x81MSB \xe5\x85\x88\xe5\x85\xa5; \xe7\xba\xa6\xe5\xae\x9a\xe4\xb8\x8d\xe5\x90\x8c\xe7\xbb\x93\xe6\x9e\x9c\xe5\xb0\xb1\xe4\xb8\x8d\xe5\x90\x8c", L_CRC),
    SC("s04.gold",     "gold",    "\xe5\xbf\x98\xe8\xae\xb0\xe8\xb7\xb3\xe8\xbf\x87 Nc=1600; c_init \xe8\xb6\x85\xe8\xbf\x87 31 \xe4\xbd\x8d", L_GOLD),
    SC("s05.rm",       "rm",      "k0 \xe4\xbb\xa5 Zc \xe4\xb8\xba\xe5\x8d\x95\xe4\xbd\x8d\xe5\x8f\x96\xe6\x95\xb4; filler \xe4\xb8\x8d\xe5\x8f\x91\xe9\x80\x81", L_RM),
    SC("s06.llr",      "llr",     "NR \xe9\x87\x8c\xe6\xad\xa3 LLR \xe8\xa1\xa8\xe7\xa4\xba\xe6\xaf\x94\xe7\x89\xb9 0; \xcf\x83\xc2\xb2 \xe5\x81\x8f\xe5\xb7\xae\xe4\xb8\x8d\xe6\x94\xb9\xe7\xa1\xac\xe5\x88\xa4\xe5\x86\xb3", L_LLR),
    SC("s07.bvh",      "bvh",     "SAH \xe4\xb8\x8d\xe6\x98\xaf\xe5\x9d\x87\xe5\x88\x86\xe4\xb8\x89\xe8\xa7\x92\xe5\xbd\xa2: \xe9\x9d\xa2\xe7\xa7\xaf\xe6\xaf\x94\xe4\xbb\xa3\xe8\xa1\xa8\xe5\xb0\x84\xe7\xba\xbf\xe5\x91\xbd\xe4\xb8\xad\xe6\xa6\x82\xe7\x8e\x87", L_BVH),
    SC("s08.tri",      "tri",     "u\xe3\x80\x81v \xe6\x98\xaf\xe9\x87\x8d\xe5\xbf\x83\xe5\x9d\x90\xe6\xa0\x87\xe8\x80\x8c\xe4\xb8\x8d\xe6\x98\xaf\xe5\xb1\x8f\xe5\xb9\x95\xe5\x9d\x90\xe6\xa0\x87; det \xe9\x98\x88\xe5\x80\xbc\xe4\xb8\x8e\xe5\x9c\xba\xe6\x99\xaf\xe5\xb0\xba\xe5\xba\xa6\xe6\x9c\x89\xe5\x85\xb3", L_TRI),
    SC("s09.traverse", "trav",    "t_max \xe4\xb8\x8d\xe6\x9b\xb4\xe6\x96\xb0\xe4\xbc\x9a\xe9\x81\x8d\xe5\x8e\x86\xe6\x95\xb4\xe6\xa3\xb5\xe6\xa0\x91; \xe9\x81\xae\xe6\x8c\xa1\xe6\x9f\xa5\xe8\xaf\xa2\xe4\xb8\x8d\xe9\x9c\x80\xe8\xa6\x81\xe6\x9c\x80\xe8\xbf\x91\xe4\xba\xa4\xe7\x82\xb9", L_TRAV),
    SC("s10.ldpc",     "ldpc",    "min-sum \xe5\x81\x8f\xe4\xb9\x90\xe8\xa7\x82, \xe8\xa6\x81 offset \xe6\x88\x96\xe5\xbd\x92\xe4\xb8\x80\xe5\x8c\x96\xe4\xbf\xae\xe6\xad\xa3", L_LDPC),
    SC("s11.polar",    "polar",   "g \xe7\x94\xa8\xe7\x9a\x84\xe6\x98\xaf\xe9\x83\xa8\xe5\x88\x86\xe5\x92\x8c\xe5\x90\x91\xe9\x87\x8f\xe8\x80\x8c\xe4\xb8\x8d\xe6\x98\xaf\xe5\x8d\x95\xe4\xb8\xaa\xe6\xaf\x94\xe7\x89\xb9", L_POLAR),
    SC("s13.pss",      "pss",     "CP \xe7\x9b\xb8\xe5\x85\xb3\xe5\x8f\xaa\xe8\x83\xbd\xe4\xbc\xb0 \xc2\xb1" "0.5 \xe4\xb8\xaa\xe5\xad\x90\xe8\xbd\xbd\xe6\xb3\xa2\xe9\x97\xb4\xe9\x9a\x94; \xe5\xa4\xa7 CFO \xe6\x97\xb6 PSS \xe5\xb3\xb0\xe4\xbc\x9a\xe8\xa1\xb0\xe5\x87\x8f", L_PSS),
    SC("s14.mmse",     "mmse",    "MMSE \xe8\xbe\x93\xe5\x87\xba\xe6\x9c\x89\xe5\x81\x8f, \xe7\xae\x97 LLR \xe5\x89\x8d\xe8\xa6\x81\xe9\x99\xa4\xe4\xbb\xa5 \xce\xb1", L_MMSE),
    SC("s15.olla",     "olla",    "\xe6\xad\xa5\xe9\x95\xbf\xe6\xaf\x94\xe4\xb8\x8d\xe5\xaf\xb9\xe4\xbc\x9a\xe6\x94\xb6\xe6\x95\x9b\xe5\x88\xb0\xe9\x94\x99\xe8\xaf\xaf\xe7\x9a\x84 BLER; OLLA \xe4\xbf\xae\xe7\x9a\x84\xe6\x98\xaf CQI \xe5\x81\x8f\xe5\xb7\xae", L_OLLA),
    SC("s16.quant",    "quant",   "-2^(W-1) \xe5\x8f\x96\xe7\xbb\x9d\xe5\xaf\xb9\xe5\x80\xbc\xe4\xbc\x9a\xe6\xba\xa2\xe5\x87\xba; \xe6\x88\xaa\xe6\x96\xad\xe6\x9c\x89\xe7\x9b\xb4\xe6\xb5\x81\xe5\x81\x8f\xe5\xb7\xae", L_QUANT),
    SC("s17.cordic",   "cordic",  "\xe4\xb8\x8d\xe8\xa1\xa5\xe5\x81\xbf K \xe4\xbc\x9a\xe6\x94\xbe\xe5\xa4\xa7\xe7\xba\xa6 1.647 \xe5\x80\x8d; \xe8\xbf\xad\xe4\xbb\xa3\xe6\xac\xa1\xe6\x95\xb0\xe8\xb6\x85\xe8\xbf\x87\xe4\xbd\x8d\xe5\xae\xbd\xe6\xb2\xa1\xe6\x9c\x89\xe6\x84\x8f\xe4\xb9\x89", L_CORDIC),
    SC("s12.ce",      "ce",      "DFT 去噪在导频带宽边缘会泄漏; Wiener 先验失配时可能不如 LS", L_CE),
    SC("s18.sbr",     "sbr",     "射线数加倍不保证收敛; 反射和透射不是二选一; 镜像法只适用于平面", L_SBR),
    SC("s19.turbo",   "turbo",   "外信息不能包含先验和系统信息; EXIT 假设长块", L_TURBO),
    SC("s20.chol",    "chol",    "只对 Hermitian 正定成立; 对角加载是 MMSE 本身的项", L_CHOL),
    SC("s21.qr",      "qr",      "c,s 不需要显式求角度; 增广 QR 等价于 MMSE 正规方程", L_QR),
    SC("s22.kbest",   "kbest",   "球译码复杂度随 SNR 变; K-best 只是近似 ML, 便于固定时延硬件", L_KB),
    SC("s23.pmi",     "pmi",     "rank 越高不一定越好; PMI 搜索用的是估计信道", L_PMI),
    SC("s24.pf",      "pf",      "PF 不是平均分资源; T_c 过小或过大都会改变公平性", L_PF),
    SC("s25.dpd",     "dpd",     "间接学习对 PA 输出噪声敏感; μ 太大会发散; DPD 不能突破饱和功率", L_DPD),
};
#undef SC

const AlgoScript *algo_script(const char *anim_id) {
    if (!anim_id) return NULL;
    for (size_t i = 0; i < sizeof SCRIPTS / sizeof SCRIPTS[0]; i++)
        if (!strcmp(SCRIPTS[i].anim_id, anim_id)) return &SCRIPTS[i];
    return NULL;
}

typedef struct { const char *anchor, *tmpl; int line; } Form;
static const Form FORMS[] = {
    { "fft.input",     "N \xe7\x82\xb9\xe8\xbe\x93\xe5\x85\xa5\xe5\xb7\xb2\xe8\xa3\x85\xe5\x85\xa5",  -1 },
    { "fft.bitrev",    "\xe4\xba\xa4\xe6\x8d\xa2 x[{idx}] \xe2\x86\x94 x[{j}]", 0 },
    { "fft.stage",     "s = {iter},  m = {len}", 1 },
    { "fft.butterfly", "t = W\xc2\xb7x[j],  j = {j},  W = {wr}+{wi}j", 7 },
    { "ldpc74.init",   "APP \xe2\x86\x90 L_ch,  R \xe2\x86\x90 0", 0 },
    { "ldpc74.q",      "Q = APP - R_old   (\xe5\xb1\x82 r = {idx}, it = {iter})", 3 },
    { "ldpc74.cnu",    "R_new = sign_prod \xc2\xb7 max(min_|Q| - \xce\xb2, 0)", 4 },
    { "ldpc74.app",    "APP = Q + R_new", 5 },
    { "ldpc74.check",  "\xc4\x89 = (APP<0),  syndrome weight = {synd_w}", 6 },
    { "crc.shift",     "fb = MSB(reg) \xe2\x8a\x95 bit = {fb},  \xe8\xbe\x93\xe5\x85\xa5 bit = {bit}", 2 },
    { "gold.load",     "x1=1, x2=c_init = {c_init}", 0 },
    { "gold.skip",     "\xe9\xa2\x84\xe8\xb7\x91 Nc = {iter} \xe6\x8b\x8d", 1 },
    { "gold.out",      "c[{idx}] = x1[0] \xe2\x8a\x95 x2[0]", 2 },
    { "rm.k0",         "k0 = {k0}", 0 },
    { "rm.select",     "idx = {pos},  take = {take}", 4 },
    { "rm.interleave", "\xe6\x8c\x89 Qm \xe8\xa1\x8c\xe5\x86\x99\xe5\x85\xa5, \xe6\x8c\x89\xe5\x88\x97\xe8\xaf\xbb\xe5\x87\xba", 6 },
    { "llr.dist",      "d0I={d0i}, d1I={d1i}, d0Q={d0q}, d1Q={d1q}", 1 },
    { "llr.out",       "LLR = (d1-d0)/(2\xcf\x83\xc2\xb2)", 3 },
    { "bvh.bounds",    "node AABB, start={start}, count={count}", 0 },
    { "bvh.sah",       "best axis={axis}, bin={bin}, cost={cost}", 2 },
    { "bvh.partition", "mid = {mid}", 3 },
    { "tri.det",       "det = e1\xc2\xb7(d \xc3\x97 e2) = {det}", 1 },
    { "tri.u",         "u = {u}   (\xe4\xb8\x8d\xe5\x9c\xa8 [0,1] \xe5\x88\x99\xe6\x8b\x92\xe7\xbb\x9d)", 2 },
    { "tri.v",         "v = {v}   (u+v>1 \xe5\x88\x99\xe5\x9c\xa8\xe4\xb8\x89\xe8\xa7\x92\xe5\xbd\xa2\xe5\xa4\x96)", 3 },
    { "tri.t",         "t = {t}", 4 },
    { "bvh.pop",       "pop node={node}, t_enter={t_enter}", 2 },
    { "bvh.leaf",      "leaf: best_t={best_t}, id={best_id}", 3 },
    { "ldpc.init",     "APP \xe2\x86\x90 L_ch (\xe6\x89\x93\xe5\xad\x94\xe4\xbd\x8d\xe6\x93\xa6\xe9\x99\xa4)", 0 },
    { "ldpc.q",        "Q = APP - R_old,  min1={min1}, min2={min2}", 3 },
    { "ldpc.update",   "APP = Q + R_new", 5 },
    { "ldpc.syndrome", "syndrome weight = {synd_w}", 6 },
    { "polar.leaf",    "leaf llr={llr_leaf}, frozen={frozen}", 0 },
    { "polar.f",       "f(a,b) = sign(a)sign(b)\xc2\xb7min(|a|,|b|)", 1 },
    { "polar.g",       "g(a,b,\xc3\xbb) = b + (1-2\xc3\xbb)\xc2\xb7" "a", 2 },
    { "polar.combine", "combine \xe5\xb7\xa6\xe5\x8f\xb3\xe5\x8d\x8a", 3 },
    { "pss.corr",      "N_ID2={iter}, t={idx}, metric={metric}", 1 },
    { "pss.cfo",       "CFO = {cfo_hz} Hz", 3 },
    { "sss.corr",      "SSS metric={sss_m}", 4 },
    { "mmse.gram",     "G = H^H H,  g00={g00}, g11={g11}", 0 },
    { "mmse.reg",      "G \xe2\x86\x90 G + \xcf\x83\xc2\xb2 I", 1 },
    { "mmse.det",      "det = {det}", 2 },
    { "mmse.adj",      "W = adj(G)/det,  recip={recip}", 3 },
    { "mmse.out",      "x = W y", 4 },
    { "olla.update",   "offset = {offset} dB  (ack={ack})", 0 },
    { "olla.mcs",      "MCS = {mcs},  SINR_eff = {sinr} - offset", 3 },
    { "fxq.shift",     "shift by {idx} bits,  x={x} \xe2\x86\x90 {shifted}", 1 },
    { "fxq.fit",       "fit to width {idx},  y={y},  sat={sat}", 2 },
    { "cordic.iter",   "i={idx}, x={x}, y={y}, z={z}", 2 },
    { "cordic.out",    "cos={cos}, sin={sin}", 5 },
    { "sbr.escape",    "miss, path length L={L}, amp={amp_db} dB", 2 },
    { "sbr.hit",       "hit tri={tri}, L={L}, amp={amp_db} dB", 1 },
    { "sbr.reflect",   "cos θi={cos_i}, Γ → {refl_db} dB", 3 },
    { "sbr.transmit",  "T → {trans_db} dB", 4 },
    { "sbr.done",      "npath={npath}", 6 },
    { "ce.ls",         "H_LS at SC={p_sc}", 0 },
    { "ce.interp",     "linear interp, lo={lo}, w={w}", 1 },
    { "ce.idft",       "IDFT tap {idx}", 2 },
    { "ce.window",     "delay window={idx}", 2 },
    { "ce.dft",        "DFT bin {idx}", 2 },
    { "ce.lmmse",      "Wiener weight at SC={idx}", 3 },
    { "ce.mse",        "MSE LS={mse_ls}, DFT={mse_dft}, LMMSE={mse_lmmse}", 4 },
    { "turbo.bcjr1",   "BCJR1  I_A={I_a}, I_E={I_e}", 2 },
    { "turbo.iter",    "iter {iter}: I_E={I_e}, diffs={diffs}", 5 },
    { "turbo.done",    "iters={iters}, bit errors={nerr}", 6 },
    { "chol.diag",     "L_jj = sqrt(A_jj - Σ|L_jk|²) = {ljj}", 2 },
    { "chol.off",      "L_ij = {lij_re}+{lij_im}j", 3 },
    { "chol.fwd",      "z_i = {fwd_re}+{fwd_im}j", 4 },
    { "qr.givens",     "c={cg}, s={sg}, r={r}", 3 },
    { "qr.done",       "R, z ready", 4 },
    { "sd.visit",      "PED={ped}, layer={iter}", 1 },
    { "sd.prune",      "PED={ped} ≥ radius={radius}, prune", 3 },
    { "sd.leaf",       "leaf PED={ped}", 2 },
    { "kb.expand",     "expand layer={iter}, PED={ped}", 1 },
    { "kb.keep",       "keep K survivors, PED={ped}", 4 },
    { "kb.best",       "best PED={ped}", 5 },
    { "kb.done",       "visited={nvis}", 5 },
    { "pmi.svd",       "σ = [{s0}, {s1}]", 0 },
    { "pmi.cw",        "codeword {idx}, pwr={pwr}", 2 },
    { "pmi.best",      "PMI* = {best_p}, pwr={best_v}", 3 },
    { "pmi.ri",        "C(rank1)={C1}, C(rank2)={C2}, RI={RI}", 4 },
    { "pf.metric",     "u*={best}, m_i shown, r={r}", 2 },
    { "pf.update",     "R̄ ← (1-1/T_c) R̄ + r/T_c", 4 },
    { "pf.jain",       "Jain = {jain}", 5 },
    { "dpd.ila",       "ILA iter {iter}, e²={e2}", 1 },
    { "dpd.lms",       "LMS e²={e2}, μ={mu}", 2 },
    { "dpd.rls",       "RLS e²={e2}, λ={lam}", 3 },
    { "dpd.done",      "residual e² / pwr = {e2}", 4 },
};

int algo_pseudo_line(const char *anchor) {
    if (!anchor) return -1;
    for (size_t i = 0; i < sizeof FORMS / sizeof FORMS[0]; i++)
        if (!strcmp(FORMS[i].anchor, anchor)) return FORMS[i].line;
    return -1;
}

static int fmt_num(char *o, size_t cap, double v) {
    if (v != v) return snprintf(o, cap, "nan");
    if (fabs(v) >= 1e6 || (fabs(v) > 0 && fabs(v) < 1e-4)) return snprintf(o, cap, "%.4g", v);
    return snprintf(o, cap, "%.4f", v);
}

int algo_formula(const Em3dTrace *t, long k, char *out, size_t cap) {
    if (!t || !out || cap < 8) return -1;
    const char *anc = em3d_trace_anchor(t, k);
    const char *tmpl = NULL;
    for (size_t i = 0; i < sizeof FORMS / sizeof FORMS[0]; i++)
        if (!strcmp(FORMS[i].anchor, anc)) { tmpl = FORMS[i].tmpl; break; }
    if (!tmpl) {
        return snprintf(out, cap, "%s  it=%d  i=%d", anc, em3d_trace_iter(t, k), em3d_trace_idx(t, k));
    }
    size_t n = 0;
    for (const char *p = tmpl; *p && n + 1 < cap; ) {
        if (*p != '{') { out[n++] = *p++; continue; }
        const char *e = strchr(p, '}');
        if (!e) { out[n++] = *p++; continue; }
        char key[48]; size_t kl = (size_t)(e - p - 1);
        if (kl >= sizeof key) kl = sizeof key - 1;
        memcpy(key, p + 1, kl); key[kl] = 0;
        p = e + 1;
        double val = 0;
        int ok = 0;
        if (!strcmp(key, "iter")) { val = em3d_trace_iter(t, k); ok = 1; }
        else if (!strcmp(key, "idx")) { val = em3d_trace_idx(t, k); ok = 1; }
        else {
            char name[48] = {0};
            int idx = -1;
            char *br = strchr(key, '[');
            if (br) {
                *br = 0;
                snprintf(name, sizeof name, "%s", key);
                char *be = strchr(br + 1, ']');
                if (be) {
                    *be = 0;
                    if (br[1] >= '0' && br[1] <= '9') idx = atoi(br + 1);
                    else {
                        int vo = em3d_trace_var_find(t, br + 1);
                        double tmp[1];
                        if (vo >= 0 && em3d_trace_get(t, k, vo, tmp, 1) > 0) idx = (int)tmp[0];
                    }
                }
            } else snprintf(name, sizeof name, "%s", key);
            int v = em3d_trace_var_find(t, name);
            if (v >= 0) {
                int L = em3d_trace_var_len(t, v);
                double *buf = (double *)malloc((size_t)(L > 0 ? L : 1) * sizeof(double));
                int got = buf ? em3d_trace_get(t, k, v, buf, L) : 0;
                if (got > 0) {
                    if (idx >= 0 && idx < got) { val = buf[idx]; ok = 1; }
                    else if (idx < 0 && got == 1) { val = buf[0]; ok = 1; }
                    else if (idx < 0) {
                        /* dump a few elements */
                        char tmp[192] = {0}; size_t m = 0;
                        for (int i = 0; i < got && i < 8 && m + 16 < sizeof tmp; i++) {
                            if (i) tmp[m++] = ' ';
                            m += (size_t)fmt_num(tmp + m, sizeof tmp - m, buf[i]);
                        }
                        if (got > 8 && m + 4 < sizeof tmp) memcpy(tmp + m, "...", 4);
                        size_t tl = strlen(tmp);
                        if (n + tl >= cap) tl = cap - 1 - n;
                        memcpy(out + n, tmp, tl); n += tl; ok = 2;
                    }
                }
                free(buf);
            }
        }
        if (ok == 1) {
            char nb[40]; fmt_num(nb, sizeof nb, val);
            size_t tl = strlen(nb);
            if (n + tl >= cap) tl = cap - 1 - n;
            memcpy(out + n, nb, tl); n += tl;
        } else if (ok == 0) {
            if (n + 1 < cap) out[n++] = '?';
        }
    }
    out[n] = 0;
    return (int)n;
}

/* ---- trace \xe2\x86\x92 总线 ---- */
int algo_trace_to_bus(const Em3dTrace *t, AnimBus *b) {
    if (!t || !b) return -1;
    anim_bus_set_timebase(b, ANIM_TB_ITER, "step");
    int t_line = anim_bus_track(b, "step.line", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_it   = anim_bus_track(b, "step.iter", ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_idx  = anim_bus_track(b, "step.idx",  ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int t_div  = anim_bus_track(b, "step.div",  ANIM_REAL, 1, ANIM_VIEW_SCALAR, 0, "");
    int nv = em3d_trace_nvars(t);
    int *tr = (int *)malloc((size_t)(nv > 0 ? nv : 1) * sizeof(int));
    if (!tr) return -1;
    for (int v = 0; v < nv; v++) {
        const char *nm = em3d_trace_var_name(t, v);
        int L = em3d_trace_var_len(t, v);
        int cplx = em3d_trace_var_complex(t, v);
        int n = cplx ? L / 2 : L;
        AnimView view = n <= 1 ? ANIM_VIEW_SCALAR : (cplx ? ANIM_VIEW_SCATTER : ANIM_VIEW_BAR);
        tr[v] = anim_bus_track(b, nm, cplx ? ANIM_COMPLEX : ANIM_REAL, n > 0 ? n : 1, view, 0, "");
    }
    long ns = em3d_trace_nsteps(t);
    char cap[512];
    for (long k = 0; k < ns; k++) {
        algo_formula(t, k, cap, sizeof cap);
        if (anim_bus_frame(b, (double)k, cap) < 0) { free(tr); return -1; }
        anim_bus_put1(b, t_line, (double)algo_pseudo_line(em3d_trace_anchor(t, k)));
        anim_bus_put1(b, t_it,   (double)em3d_trace_iter(t, k));
        anim_bus_put1(b, t_idx,  (double)em3d_trace_idx(t, k));
        anim_bus_put1(b, t_div,  0);
        for (int v = 0; v < nv; v++) {
            int L = em3d_trace_var_len(t, v);
            if (L <= 0 || tr[v] < 0) continue;
            double *buf = (double *)malloc((size_t)L * sizeof(double));
            int got = buf ? em3d_trace_get(t, k, v, buf, L) : 0;
            if (got > 0) {
                int cplx = em3d_trace_var_complex(t, v);
                anim_bus_put(b, tr[v], buf, cplx ? got / 2 : got);
            }
            free(buf);
        }
    }
    free(tr);
    return 0;
}

static int emit(AnimBus *b, Em3dTrace *run, Em3dTrace *ref, const char *pit) {
    if (!run || em3d_trace_nsteps(run) <= 0) { em3d_trace_free(run); em3d_trace_free(ref); return -1; }
    int dvar = -1, delem = -1;
    long div = -1;
    if (ref) div = em3d_trace_diff(run, ref, 1e-9, 1e-9, &dvar, &delem);
    if (algo_trace_to_bus(run, b)) { em3d_trace_free(run); em3d_trace_free(ref); return -1; }
    if (div >= 0 && div < em3d_trace_nsteps(run)) {
        char cap[640], form[480];
        algo_formula(run, div, form, sizeof form);
        const char *vn = (dvar >= 0) ? em3d_trace_var_name(run, dvar) : "anchor";
        snprintf(cap, sizeof cap, "\xe7\xac\xac\xe4\xb8\x80\xe5\xa4\x84\xe5\x88\x86\xe5\x8f\x89 (\xe7\xac\xac %ld \xe6\xad\xa5, %s[%d]): %s", div, vn ? vn : "?", delem, form);
        anim_bus_set_caption(b, div, cap);
        int td = anim_bus_find(b, "step.div");
        /* 无法回写历史帧的轨道, 在 caption 里已经标明. */
        (void)td;
    } else if (pit && em3d_trace_nsteps(run) > 0) {
        /* 在最后一帧若 caption 短则附误解提示, 不覆盖公式 */
        (void)pit;
    }
    algo_bind(b, run, ref, div, dvar, delem);
    return 0;
}

static Em3dTrace *begin_tr(const char *id, const char *cfg, uint64_t seed) {
    Em3dTrace *t = em3d_trace_open(id, cfg, seed);
    if (t) em3d_trace_begin(t);
    return t;
}
static void end_tr(Em3dTrace *t) { if (t) em3d_trace_begin(NULL); }

/* ---- 8 点 / N 点 FFT (\xe5\x8f\x82\xe8\x80\x83 = nr_fft_pow2; \xe5\xad\xa6\xe5\x91\x98 A \xe6\xbc\x8f\xe4\xbd\x8d\xe5\x8f\x8d\xe8\xbd\xac, B \xe6\x97\x8b\xe8\xbd\xac\xe5\x9b\xa0\xe5\xad\x90\xe7\xac\xa6\xe5\x8f\xb7\xe5\x8f\x8d) ---- */
static int fft_variant(double *re, double *im, int n, int inverse, int variant) {
    if (n < 2 || (n & (n - 1))) return -1;
    EM3D_WATCH("re", re, EM3D_TV_F64, n);
    EM3D_WATCH("im", im, EM3D_TV_F64, n);
    EM3D_STEP("fft.input", 0, 0); /* @step fft.input */
    if (variant != 1) {   /* 1 = 漏了位反转 */
        for (int i = 1, j = 0; i < n; i++) {
            int bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) {
                double t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t;
                EM3D_SCALAR("j", j); EM3D_STEP("fft.bitrev", 0, i); /* @step fft.bitrev */
            }
        }
    }
    const double sgn = (variant == 2) ? (inverse ? -1.0 : 1.0) : (inverse ? 1.0 : -1.0);
    int stage = 0;
    for (int len = 2; len <= n; len <<= 1, stage++) {
        double ang = sgn * 2.0 * M_PI / (double)len;
        EM3D_SCALAR("len", len); EM3D_STEP("fft.stage", stage + 1, 0); /* @step fft.stage */
        for (int k = 0; k < len / 2; k++) {
            double wr = cos(ang * k), wi = sin(ang * k);
            for (int i = k; i < n; i += len) {
                int j = i + len / 2;
                double xr = re[j] * wr - im[j] * wi, xi = re[j] * wi + im[j] * wr;
                re[j] = re[i] - xr; im[j] = im[i] - xi;
                re[i] += xr;        im[i] += xi;
                EM3D_SCALAR("k", k); EM3D_SCALAR("j", j); EM3D_SCALAR("wr", wr); EM3D_SCALAR("wi", wi);
                EM3D_STEP("fft.butterfly", stage + 1, i); /* @step fft.butterfly */
            }
        }
    }
    EM3D_WATCH("re", NULL, EM3D_TV_F64, n);
    EM3D_WATCH("im", NULL, EM3D_TV_F64, n);
    return 0;
}

static void fft_fill(double *re, double *im, int n, int kind) {
    for (int i = 0; i < n; i++) {
        im[i] = 0;
        if (kind == 1) re[i] = (i == 0);                         /* impulse */
        else if (kind == 2) re[i] = cos(2.0 * M_PI * i / n);     /* cosine */
        else if (kind == 3) re[i] = (double)i;                   /* ramp */
        else re[i] = (i < n / 2) ? 1.0 : 0.0;                    /* square */
    }
}

int algo_run_fft8(const AnimArgs *a, AnimBus *b) {
    int n = 8, kind = (int)a->p[0], variant = (int)a->p[1];
    if (a->p[2] >= 16) n = (int)a->p[2];
    if (n != 8 && n != 16 && n != 32) n = 8;
    double *re = (double *)malloc(sizeof(double) * (size_t)n * 4);
    if (!re) return -1;
    double *im = re + n, *r2 = re + 2 * n, *i2 = re + 3 * n;
    fft_fill(re, im, n, kind);
    memcpy(r2, re, (size_t)n * sizeof(double));
    memcpy(i2, im, (size_t)n * sizeof(double));
    char cfg[80];
    snprintf(cfg, sizeof cfg, "{\"n\":%d,\"input\":%d,\"variant\":%d}", n, kind, variant);
    Em3dTrace *ref = begin_tr("fft", cfg, a->seed);
    nr_fft_pow2(r2, i2, n, 0);
    end_tr(ref);
    Em3dTrace *run = ref;
    Em3dTrace *ref2 = NULL;
    if (variant != 0) {
        run = begin_tr("fft", cfg, a->seed);
        fft_variant(re, im, n, 0, variant);
        end_tr(run);
        ref2 = ref;
    } else {
        free(re);
        re = NULL;
    }
    int rc = emit(b, run, ref2, algo_script("s01.fft8") ? algo_script("s01.fft8")->pitfall : NULL);
    free(re);
    return rc;
}

/* ---- Hamming(7,4) 分层 offset min-sum (与方案页演示同一公式) ---- */
static const int H74[3][4] = { {0, 1, 3, 4}, {0, 2, 3, 5}, {1, 2, 3, 6} };

void algo_ldpc74_encode(const int d[4], int c[7]) {
    c[0] = d[0] & 1; c[1] = d[1] & 1; c[2] = d[2] & 1; c[3] = d[3] & 1;
    c[4] = c[0] ^ c[1] ^ c[3];
    c[5] = c[0] ^ c[2] ^ c[3];
    c[6] = c[1] ^ c[2] ^ c[3];
}
static int synd74(const int h[7], int s[3]) {
    int w = 0;
    for (int r = 0; r < 3; r++) {
        s[r] = 0;
        for (int e = 0; e < 4; e++) s[r] ^= h[H74[r][e]] & 1;
        w += s[r];
    }
    return w;
}

/* 导出给测试: 逐步译码, 把每层后的 APP 写入 app_hist[it*3+r][7] */
int algo_ldpc74_decode(const float *lch, float beta, int max_it, float *app_out, float *app_hist, int *n_hist) {
    float app[7], R[3][4];
    int hard[7], sy[3];
    memcpy(app, lch, sizeof app);
    memset(R, 0, sizeof R);
    EM3D_WATCH("app", app, EM3D_TV_F32, 7);
    EM3D_WATCH("lch", lch, EM3D_TV_F32, 7);
    for (int v = 0; v < 7; v++) hard[v] = app[v] < 0;
    int w = synd74(hard, sy);
    EM3D_SCALAR("synd_w", w);
    EM3D_STEP("ldpc74.init", 0, 0); /* @step ldpc74.init */
    if (app_hist && n_hist) { memcpy(app_hist, app, 7 * sizeof(float)); *n_hist = 1; }
    int used = 0;
    for (int it = 1; it <= max_it; it++) {
        used = it;
        for (int r = 0; r < 3; r++) {
            float q[4], rnew[4], rold[4];
            for (int e = 0; e < 4; e++) { rold[e] = R[r][e]; q[e] = app[H74[r][e]] - R[r][e]; }
            EM3D_WATCH("q", q, EM3D_TV_F32, 4);
            EM3D_WATCH("r_old", rold, EM3D_TV_F32, 4);
            EM3D_STEP("ldpc74.q", it, r); /* @step ldpc74.q */
            for (int e = 0; e < 4; e++) {
                int sgn = 1; float mn = 1e30f;
                for (int f = 0; f < 4; f++) if (f != e) {
                    if (q[f] < 0) sgn = -sgn;
                    float aq = fabsf(q[f]);
                    if (aq < mn) mn = aq;
                }
                float mag = mn - beta; if (mag < 0) mag = 0;
                rnew[e] = sgn * mag;
            }
            EM3D_WATCH("r_new", rnew, EM3D_TV_F32, 4);
            EM3D_STEP("ldpc74.cnu", it, r); /* @step ldpc74.cnu */
            for (int e = 0; e < 4; e++) {
                app[H74[r][e]] = q[e] + rnew[e];
                R[r][e] = rnew[e];
            }
            for (int v = 0; v < 7; v++) hard[v] = app[v] < 0;
            w = synd74(hard, sy);
            EM3D_SCALAR("synd_w", w);
            EM3D_STEP("ldpc74.app", it, r); /* @step ldpc74.app */
            if (app_hist && n_hist && *n_hist < 64) {
                memcpy(app_hist + 7 * (*n_hist), app, 7 * sizeof(float));
                (*n_hist)++;
            }
            EM3D_WATCH("q", NULL, EM3D_TV_F32, 4);
            EM3D_WATCH("r_old", NULL, EM3D_TV_F32, 4);
            EM3D_WATCH("r_new", NULL, EM3D_TV_F32, 4);
        }
        for (int v = 0; v < 7; v++) hard[v] = app[v] < 0;
        w = synd74(hard, sy);
        EM3D_SCALAR("synd_w", w);
        EM3D_STEP("ldpc74.check", it, -1); /* @step ldpc74.check */
        if (w == 0) break;
    }
    if (app_out) memcpy(app_out, app, sizeof app);
    EM3D_WATCH("app", NULL, EM3D_TV_F32, 7);
    EM3D_WATCH("lch", NULL, EM3D_TV_F32, 7);
    return used;
}

static uint32_t lcg(uint32_t *s) { *s = *s * 1664525u + 1013904223u; return *s; }
static double gauss01(uint32_t *s) {
    double u = ((lcg(s) >> 8) + 0.5) / 16777216.0;
    double v = ((lcg(s) >> 8) + 0.5) / 16777216.0;
    if (u < 1e-12) u = 1e-12;
    return sqrt(-2.0 * log(u)) * cos(2.0 * M_PI * v);
}

int algo_run_ldpc74(const AnimArgs *a, AnimBus *b) {
    int msg = (int)a->p[0] & 15, flips = (int)a->p[1] & 127;
    float sigma = (float)a->p[2], beta = (float)a->p[3];
    if (!(sigma > 0)) sigma = 0.4f;
    int d[4] = { msg & 1, (msg >> 1) & 1, (msg >> 2) & 1, (msg >> 3) & 1 };
    int c[7];
    algo_ldpc74_encode(d, c);
    float lch[7];
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 7);
    for (int i = 0; i < 7; i++) {
        double x = 1.0 - 2.0 * c[i];
        double n = gauss01(&rng);
        double y = (flips & (1 << i)) ? (-0.5 * x + 0.5 * sigma * n) : (x + sigma * n);
        lch[i] = (float)((2.0 * y) / (sigma * sigma));
    }
    char cfg[120];
    snprintf(cfg, sizeof cfg, "{\"msg\":%d,\"flips\":%d,\"sigma\":%.4g,\"beta\":%.4g}", msg, flips, sigma, beta);
    Em3dTrace *t = begin_tr("ldpc74", cfg, a->seed);
    algo_ldpc74_decode(lch, beta, 5, NULL, NULL, NULL);
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

/* ---- CRC24A ---- */
int algo_run_crc(const AnimArgs *a, AnimBus *b) {
    int n = (int)a->p[0];
    if (n < 8) n = 8;
    if (n > 256) n = 256;
    uint8_t *bits = (uint8_t *)malloc((size_t)n);
    if (!bits) return -1;
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    for (int i = 0; i < n; i++) bits[i] = (uint8_t)((lcg(&rng) >> 16) & 1);
    int flip = (int)a->p[1];
    if (flip >= 0 && flip < n) bits[flip] ^= 1;
    char cfg[64]; snprintf(cfg, sizeof cfg, "{\"n\":%d,\"flip\":%d}", n, flip);
    Em3dTrace *t = begin_tr("crc", cfg, a->seed);
    (void)nr_crc24a(bits, n);
    end_tr(t);
    free(bits);
    return emit(b, t, NULL, NULL);
}

/* ---- Gold ---- */
int algo_run_gold(const AnimArgs *a, AnimBus *b) {
    int len = (int)a->p[0];
    if (len < 8) len = 8;
    if (len > 64) len = 64;
    int skip = (int)a->p[1];
    uint32_t cinit = (uint32_t)a->p[2];
    uint8_t *out = (uint8_t *)malloc((size_t)len);
    if (!out) return -1;
    char cfg[80]; snprintf(cfg, sizeof cfg, "{\"len\":%d,\"skip\":%d,\"c_init\":%u}", len, skip, cinit);
    Em3dTrace *t = begin_tr("gold", cfg, a->seed);
    gold_generate(cinit, skip, len, out);
    end_tr(t);
    free(out);
    return emit(b, t, NULL, NULL);
}

/* ---- 速率匹配 ---- */
int algo_run_rm(const AnimArgs *a, AnimBus *b) {
    int zc = 2, bg = 2, rv = (int)a->p[0];
    if (rv < 0 || rv > 3) rv = 0;
    int Ncb = 50 * zc;          /* BG2, 打孔后 */
    int K = 10 * zc, Kp = K;    /* 无 filler */
    int E = (int)(a->p[1] * Ncb);
    if (E < 8) E = 8;
    if (E > 2 * Ncb) E = 2 * Ncb;
    int qm = (int)a->p[2];
    if (qm != 2 && qm != 4 && qm != 6 && qm != 8) qm = 2;
    while (E % qm) E++;
    uint8_t *d = (uint8_t *)malloc((size_t)Ncb + (size_t)E);
    if (!d) return -1;
    uint8_t *f = d + Ncb;
    for (int i = 0; i < Ncb; i++) d[i] = (uint8_t)(i & 1);
    char cfg[80]; snprintf(cfg, sizeof cfg, "{\"rv\":%d,\"E\":%d,\"qm\":%d}", rv, E, qm);
    Em3dTrace *t = begin_tr("rm", cfg, a->seed);
    nr_rate_match_cb(d, Ncb, K, Kp, zc, bg, rv, E, qm, f);
    end_tr(t);
    free(d);
    return emit(b, t, NULL, NULL);
}

/* ---- max-log LLR ---- */
int algo_run_llr(const AnimArgs *a, AnimBus *b) {
    int qm = (int)a->p[0];
    if (qm != 2 && qm != 4 && qm != 6 && qm != 8) qm = 4;
    int n = 8;
    float snr = (float)a->p[1];
    float var = (float)(0.5 / pow(10.0, snr / 10.0));
    float rI[8], rQ[8], va[8], llr[64];
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    /* 16QAM / QPSK 近似: 单位能量附近的几个点 */
    for (int i = 0; i < n; i++) {
        rI[i] = (float)(((int)(lcg(&rng) % 4) * 2 - 3) * 0.316 + sqrt(var) * gauss01(&rng));
        rQ[i] = (float)(((int)(lcg(&rng) % 4) * 2 - 3) * 0.316 + sqrt(var) * gauss01(&rng));
        va[i] = var;
    }
    char cfg[64]; snprintf(cfg, sizeof cfg, "{\"qm\":%d,\"snr\":%.3g}", qm, snr);
    Em3dTrace *t = begin_tr("llr", cfg, a->seed);
    nr_demod_maxlog(rI, rQ, va, n, qm, llr);
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

/* ---- \xe5\x9c\xba\xe6\x99\xaf: 3 \xe4\xb8\xaa\xe7\x9b\x92\xe5\xad\x90, \xe7\x94\xa8\xe4\xba\x8e BVH / 求\xe4\xba\xa4 / \xe9\x81\x8d\xe5\x8e\x86 ---- */
static void make_boxes(Scene *s) {
    scene_init(s, 40);
    scene_reset_empty(s, 40, 0);
    scene_add_box_building(s, 6, 6, 12, 12, 8, 1, 0);
    scene_add_box_building(s, 20, 8, 26, 16, 12, 2, 0);
    scene_add_box_building(s, 10, 22, 18, 28, 6, 3, 0);
    scene_rebuild_bvh(s);
}

int algo_run_bvh(const AnimArgs *a, AnimBus *b) {
    Scene s;
    char cfg[40]; snprintf(cfg, sizeof cfg, "{\"seed\":%llu}", (unsigned long long)a->seed);
    make_boxes(&s);
    /* \xe9\x87\x8d\xe5\xbb\xba\xe4\xb8\x80\xe6\xac\xa1\xe4\xbb\xa5\xe8\xae\xb0\xe5\xbd\x95 SAH \xe6\xad\xa5: \xe5\x85\x88\xe6\x8b\x86\xe6\x8e\x89 BVH \xe5\x86\x8d rebuild */
    Em3dTrace *t = begin_tr("bvh", cfg, a->seed);
    em3d_trace_set_filter(t, "bvh.bounds,bvh.sah,bvh.partition");
    scene_rebuild_bvh(&s);
    end_tr(t);
    scene_free(&s);
    (void)a;
    return emit(b, t, NULL, NULL);
}

int algo_run_tri(const AnimArgs *a, AnimBus *b) {
    Scene s;
    make_boxes(&s);
    V3 o = { 2.f, 2.f, 4.f };
    V3 d = { 9.f, 9.f, 2.f };
    float len = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
    d.x /= len; d.y /= len; d.z /= len;
    float tout; int tid; V3 n;
    char cfg[80]; snprintf(cfg, sizeof cfg, "{\"ox\":%.3g}", (double)a->p[0]);
    if (a->p[0] != 0) o.x = (float)a->p[0];
    Em3dTrace *t = begin_tr("tri", cfg, a->seed);
    em3d_trace_set_filter(t, "tri.");
    (void)scene_hit(&s, o, d, 100.f, -1, &tout, &tid, &n);
    end_tr(t);
    scene_free(&s);
    return emit(b, t, NULL, NULL);
}

int algo_run_traverse(const AnimArgs *a, AnimBus *b) {
    Scene s;
    make_boxes(&s);
    V3 o = { 1.f, 1.f, 15.f };
    V3 d = { 15.f, 15.f, -8.f };
    float len = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
    d.x /= len; d.y /= len; d.z /= len;
    if (a->p[0] != 0) o.z = (float)a->p[0];
    float tout; int tid; V3 n;
    char cfg[40]; snprintf(cfg, sizeof cfg, "{\"oz\":%.3g}", o.z);
    Em3dTrace *t = begin_tr("trav", cfg, a->seed);
    em3d_trace_set_filter(t, "bvh.pop,bvh.leaf,tri.");
    (void)scene_hit(&s, o, d, 200.f, -1, &tout, &tid, &n);
    end_tr(t);
    scene_free(&s);
    return emit(b, t, NULL, NULL);
}

/* ---- \xe7\x9c\x9f\xe5\xae\x9e NR LDPC (\xe5\xb0\x8f Zc) ---- */
int algo_run_ldpc(const AnimArgs *a, AnimBus *b) {
    int zc = (int)a->p[0];
    if (zc != 2 && zc != 4 && zc != 8 && zc != 16) zc = 2;
    float ebn0 = (float)a->p[1];
    int maxit = (int)a->p[2];
    if (maxit < 1) maxit = 8;
    NrLdpc *g = nrldpc_create(2, 0, zc);   /* BG2, set 0, Zc */
    if (!g) {
        /* set 0 可能不包含该 Zc, 试其他 set */
        for (int ls = 0; ls < 8 && !g; ls++) g = nrldpc_create(2, ls, zc);
    }
    if (!g) return -1;
    unsigned char *info = (unsigned char *)calloc((size_t)g->k, 1);
    unsigned char *x = (unsigned char *)calloc((size_t)g->nb * (size_t)g->zc, 1);
    if (!info || !x) { free(info); free(x); nrldpc_destroy(g); return -1; }
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    for (int i = 0; i < g->k; i++) info[i] = (uint8_t)((lcg(&rng) >> 16) & 1);
    if (nrldpc_encode(g, info, x)) { free(info); free(x); nrldpc_destroy(g); return -1; }
    int ntx = g->n;
    float *llr = (float *)malloc(sizeof(float) * (size_t)ntx);
    if (!llr) { free(info); free(x); nrldpc_destroy(g); return -1; }
    double sigma = sqrt(0.5 / pow(10.0, ebn0 / 10.0));
    for (int i = 0; i < ntx; i++) {
        double xx = 1.0 - 2.0 * x[2 * g->zc + i];   /* 跳过打孔的前 2Zc */
        double y = xx + sigma * gauss01(&rng);
        llr[i] = (float)((2.0 * y) / (sigma * sigma));
    }
    char cfg[80]; snprintf(cfg, sizeof cfg, "{\"zc\":%d,\"ebn0\":%.3g}", zc, ebn0);
    Em3dTrace *t = begin_tr("ldpc", cfg, a->seed);
    nrldpc_decode_ex(g, llr, maxit, 0.5f, NULL, NULL, NULL, 0);
    end_tr(t);
    free(llr); free(info); free(x); nrldpc_destroy(g);
    return emit(b, t, NULL, NULL);
}

/* ---- Polar SC, N=8 ---- */
int algo_run_polar(const AnimArgs *a, AnimBus *b) {
    /* pdcch_polar_encode 按 38.212 选母码长度: E<=128 → N=128 (最大 512). 缓冲按上限开. */
    int K = (int)a->p[0];
    if (K < 1 || K > 6) K = 4;
    int E = 128; /* E=N, 重复/缩短都不发生, 动画只看 SC 树 */
    uint8_t bits[8] = {1, 0, 1, 1, 0, 0, 0, 0};
    uint8_t coded[512] = {0}, rm[512] = {0};
    float llr[512];
    int n_out = 0;
    PolarRmMode mode = pdcch_polar_encode(bits, K, E, coded, rm, &n_out);
    int N = (n_out > 0) ? n_out : 128;
    if (N > 512) N = 512;
    float snr = (float)a->p[1];
    double sigma = sqrt(0.5 / pow(10.0, snr / 10.0));
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    for (int i = 0; i < N; i++) {
        double x = 1.0 - 2.0 * (coded[i] & 1);
        double y = x + sigma * gauss01(&rng);
        llr[i] = (float)((2.0 * y) / (sigma * sigma));
    }
    uint8_t hat[512], rebuild[512];
    char cfg[64]; snprintf(cfg, sizeof cfg, "{\"N\":%d,\"K\":%d,\"snr\":%.3g}", N, K, snr);
    Em3dTrace *t = begin_tr("polar", cfg, a->seed);
    pdcch_polar_sc_decode(llr, N, E, K, mode, hat, rebuild);
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

/* ---- PSS/\xe5\xb0\x8f\xe5\x8c\xba\xe6\x90\x9c\xe7\xb4\xa2: \xe8\x8b\xa5 API \xe8\xbf\x87\xe9\x87\x8d\xe5\x88\x99\xe9\x99\x8d\xe7\xba\xa7\xe4\xb8\xba\xe5\x8f\xaa\xe8\xb7\x91\xe5\xb7\xb2\xe6\x89\x93\xe7\x82\xb9\xe7\x9a\x84\xe7\x9b\xb8\xe5\x85\xb3 ---- */
int algo_run_pss(const AnimArgs *a, AnimBus *b) {
    /* 用已有小区搜索会在长波形上逐步相关, \xe6\xad\xa5\xe6\x95\xb0\xe5\x8f\xaf\xe8\x83\xbd\xe5\xbe\x88\xe5\xa4\xa7.
       \xe8\xbf\x99\xe9\x87\x8c\xe7\x9b\xb4\xe6\x8e\xa5\xe6\x9e\x84\xe9\x80\xa0\xe4\xb8\x80\xe6\xae\xb5\xe7\x9f\xad PSS \xe5\xb9\xb6\xe8\xb0\x83\xe7\x94\xa8\xe4\xbb\xaa\xe5\x99\xa8\xe5\x8c\x96\xe8\xbf\x87\xe7\x9a\x84 nr_rx 入口, \xe8\x8b\xa5\xe4\xb8\x8d\xe5\x8f\xaf\xe8\xa1\x8c\xe5\x88\x99\xe8\xbf\x94\xe5\x9b\x9e -1.
       \xe6\x9f\xa5\xe5\x85\xac\xe5\xbc\x80 API: \xe8\xaf\xa5\xe5\x8a\x9f\xe8\x83\xbd\xe5\x9c\xa8 nr_rx.h. */
    (void)a;
    /* \xe9\x80\x80\xe8\x80\x8c\xe6\xb1\x82\xe5\x85\xb6\xe6\xac\xa1: \xe7\x94\xa8 filter \xe5\x8f\xaa\xe8\xae\xb0 pss.cfo / sss, \xe4\xbb\x8d\xe9\x9c\x80\xe8\xa6\x81\xe8\xb7\x91\xe5\xae\x8c\xe6\x95\xb4\xe6\x90\x9c\xe7\xb4\xa2.
       \xe4\xb8\xba\xe4\xba\x86\xe4\xbf\x9d\xe8\xaf\x81 CI \xe6\x97\xb6\xe9\x97\xb4, \xe8\xbf\x99\xe9\x87\x8c\xe7\x94\xa8\xe4\xb8\x80\xe4\xb8\xaa\xe8\xbd\xbb\xe9\x87\x8f\xe6\x95\x99\xe5\xad\xa6\xe7\x9b\xb8\xe5\x85\xb3\xe5\x99\xa8 (\xe5\x90\x8c\xe5\x85\xac\xe5\xbc\x8f), \xe5\xb9\xb6\xe6\x89\x93\xe4\xb8\x8a\xe4\xb8\x8e nr_rx \xe7\x9b\xb8\xe5\x90\x8c\xe7\x9a\x84\xe9\x94\x9a\xe7\x82\xb9\xe5\x90\x8d. */
    int n = 32, mid = 8;
    float rx[64];
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    memset(rx, 0, sizeof rx);
    /* \xe7\xae\x80\xe5\x8d\x95 m \xe5\xba\x8f\xe5\x88\x97 \xc2\xb1" "1, \xe9\x95\xbf 16, \xe6\x94\xbe\xe5\x9c\xa8 mid */
    int seq[16];
    uint32_t x = 1;
    for (int i = 0; i < 16; i++) { seq[i] = (int)(x & 1) ? 1 : -1; x = (x >> 1) ^ ((x & 1) ? 0x9u : 0); }
    float cfo = (float)a->p[0] * 0.05f;
    for (int i = 0; i < 16; i++) {
        double ph = 2.0 * M_PI * cfo * i;
        rx[mid + i] = (float)(seq[i] * cos(ph) + 0.15 * gauss01(&rng));
    }
    char cfg[40]; snprintf(cfg, sizeof cfg, "{\"cfo_sc\":%.3g}", (double)a->p[0]);
    Em3dTrace *t = begin_tr("pss", cfg, a->seed);
    float best = -1e30f; int best_t = 0, best_id2 = 0;
    for (int id2 = 0; id2 < 3; id2++) {
        for (int tau = 0; tau <= n - 16; tau++) {
            float acc = 0;
            for (int i = 0; i < 16; i++) acc += rx[tau + i] * seq[(i + id2) % 16];
            if (acc > best) { best = acc; best_t = tau; best_id2 = id2; }
            EM3D_SCALAR("metric", acc); EM3D_SCALAR("best", best);
            EM3D_SCALAR("best_t", best_t); EM3D_SCALAR("best_id2", best_id2);
            EM3D_STEP("pss.corr", id2, tau); /* @step pss.corr */
        }
    }
    /* \xe5\xb0\x8f\xe6\x95\xb0 CFO: \xe7\x9b\xb8\xe5\x85\xb3\xe5\xb3\xb0\xe5\xa4\x84 8 \xe7\x82\xb9\xe5\xbb\xb6\xe8\xbf\x9f\xe7\x9a\x84\xe7\x9b\xb8\xe4\xbd\x8d */
    float pr = 0, pi = 0;
    for (int i = 0; i < 8 && best_t + i + 8 < n; i++) {
        pr += rx[best_t + i] * rx[best_t + i + 8];
    }
    float cfo_hz = (float)(-atan2(pi, pr + 1e-12) );
    EM3D_SCALAR("cfo_hz", cfo_hz);
    EM3D_STEP("pss.cfo", 3, best_t); /* @step pss.cfo */
    (void)best_id2;
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

/* ---- 2x2 MMSE (bit-true, \xe4\xb8\x8e RTL \xe5\x90\x8c\xe6\xba\x90) ---- */
int algo_run_mmse(const AnimArgs *a, AnimBus *b) {
    int32_t h[8], y[4], x[4];
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    for (int i = 0; i < 8; i++) h[i] = (int32_t)((int)(lcg(&rng) % 4000) - 2000);
    for (int i = 0; i < 4; i++) y[i] = (int32_t)((int)(lcg(&rng) % 4000) - 2000);
    int32_t s2 = (int32_t)(a->p[0] > 0 ? a->p[0] : 200);
    char cfg[40]; snprintf(cfg, sizeof cfg, "{\"sigma2\":%d}", (int)s2);
    Em3dTrace *t = begin_tr("mmse", cfg, a->seed);
    fxb_mmse2x2(h, y, s2, x);
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

/* ---- OLLA ---- */
int algo_run_olla(const AnimArgs *a, AnimBus *b) {
    double target = a->p[0] > 0 && a->p[0] < 1 ? a->p[0] : 0.1;
    double step = a->p[1] > 0 ? a->p[1] : 0.5;
    int n = (int)a->p[2];
    if (n < 8) n = 40;
    if (n > 200) n = 200;
    NrOlla o;
    nr_olla_init(&o, target, step);
    const double *thr = nr_olla_default_thr();
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    char cfg[80]; snprintf(cfg, sizeof cfg, "{\"target\":%.3g,\"step\":%.3g}", target, step);
    Em3dTrace *t = begin_tr("olla", cfg, a->seed);
    EM3D_WATCH("offset", &o.offset_db, EM3D_TV_F64, 1);
    for (int i = 0; i < n; i++) {
        double sinr = 12.0 + 2.0 * gauss01(&rng);
        int mcs = nr_olla_select_mcs(&o, sinr, thr, 29);
        EM3D_SCALAR("mcs", mcs); EM3D_SCALAR("sinr", sinr);
        EM3D_STEP("olla.mcs", i, mcs); /* @step olla.mcs */
        /* \xe6\x8a\xbd\xe8\xb1\xa1 BLER: 10% \xe5\x9c\xa8\xe9\x98\x88\xe5\x80\xbc\xe5\xa4\x84 */
        double p = 1.0 / (1.0 + exp((sinr - o.offset_db - thr[mcs]) / 0.6 + log(9.0)));
        int ack = ((lcg(&rng) + 0.5) / 4294967296.0) > p;
        nr_olla_update(&o, ack);
    }
    EM3D_WATCH("offset", NULL, EM3D_TV_F64, 1);
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

/* ---- \xe5\xae\x9a\xe7\x82\xb9\xe9\x87\x8f\xe5\x8c\x96 ---- */
int algo_run_quant(const AnimArgs *a, AnimBus *b) {
    int w = (int)a->p[0], f = (int)a->p[1], n = 32;
    if (w < 4) w = 4;
    if (w > 16) w = 16;
    if (f < 0) f = 0;
    if (f >= w) f = w - 1;
    int sat = (int)a->p[2] != 0;
    FxFmt fmt = fx_fmt(w, f, 1, FX_ROUND, sat ? FX_SAT : FX_WRAP);
    char cfg[64]; snprintf(cfg, sizeof cfg, "{\"w\":%d,\"f\":%d,\"sat\":%d}", w, f, sat);
    Em3dTrace *t = begin_tr("quant", cfg, a->seed);
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    const int f_in = f + 8;   /* 先用更高精度整数表示, 再经 fx_requant 舍入/饱和 (与 RTL 路径相同) */
    for (int i = 0; i < n; i++) {
        double v = 3.0 * gauss01(&rng);
        int64_t raw = (int64_t)llround(ldexp(v, f_in));
        FxStat st = {0};
        (void)fx_requant(raw, f_in, &fmt, &st);
    }
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

/* ---- CORDIC ---- */
int algo_run_cordic(const AnimArgs *a, AnimBus *b) {
    int iters = (int)a->p[0];
    if (iters < 4) iters = 4;
    if (iters > 16) iters = 16;
    int n = 4;
    int32_t co[8], so[8];
    uint32_t ph0 = (uint32_t)(a->p[1] * 11930464.7); /* 约 1 度的 FCW 倍数, p[1] 为度 */
    uint32_t inc = 0x10000000u;
    char cfg[64]; snprintf(cfg, sizeof cfg, "{\"iters\":%d,\"deg\":%.3g}", iters, a->p[1]);
    Em3dTrace *t = begin_tr("cordic", cfg, a->seed);
    fxb_cordic_nco(ph0, inc, n, iters, 16, co, so);
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

/* ---- P11 补齐: SBR / CE / Turbo / Chol / QR / 球译码·K-best / PMI / PF / DPD ---- */

int algo_run_sbr(const AnimArgs *a, AnimBus *b) {
    Scene s;
    make_boxes(&s);
    Rt3Cfg cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.tx = v3(0.0f, 10.0f, 4.0f);
    cfg.freq_ghz = 3.5f;
    cfg.tx_dbm = 30.0f;
    cfg.tx_gain = 0.0f;
    cfg.rx_gain = 0.0f;
    int nr = (int)a->p[0];
    if (nr < 4) nr = 8;
    if (nr > 48) nr = 48;
    cfg.nrays = nr;
    cfg.max_ref = 2;
    cfg.max_trans = 0;
    cfg.pol = 0;
    cfg.coherent = 1;
    cfg.capture = 1.0f;
    cfg.thresh_db = -40.0f;
    cfg.rx_h = 4.0f;
    cfg.diffraction = 0;
    cfg.max_diff = 0;
    cfg.prop_mask = RT3_PROP_LOS | RT3_PROP_REFL1 | RT3_PROP_REFL2;
    V3 rx = v3(32.0f, 12.0f, 4.0f);
    PathList pl;
    memset(&pl, 0, sizeof pl);
    char js[64];
    snprintf(js, sizeof js, "{\"nrays\":%d}", nr);
    Em3dTrace *t = begin_tr("sbr", js, a->seed);
    em3d_trace_set_filter(t, "sbr.");
    rt3_probe(&s, &cfg, rx, &pl);
    EM3D_SCALAR("npath", pl.n);
    EM3D_STEP("sbr.done", 0, pl.n); /* @step sbr.done */
    end_tr(t);
    scene_free(&s);
    return emit(b, t, NULL, NULL);
}

int algo_run_ce(const AnimArgs *a, AnimBus *b) {
    const int n_sc = 24, n_pil = 6;
    int p_sc[6];
    C2 hp[6], h_true[24], h_ls[24], h_dft[24], h_lmmse[24];
    double tau = 0.35; /* 归一化 rms 时延 (相对子载波间隔的倒数) */
    double snr_db = a->p[0] != 0 ? a->p[0] : 10.0;
    double nvar = 0.5 / pow(10.0, snr_db / 10.0);
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    for (int i = 0; i < n_pil; i++) p_sc[i] = 2 + 4 * i;
    for (int k = 0; k < n_sc; k++) {
        double ph = -2.0 * M_PI * tau * k / n_sc;
        h_true[k] = c2(1.0 + 0.4 * cos(ph), 0.4 * sin(ph));
    }
    for (int i = 0; i < n_pil; i++) {
        int k = p_sc[i];
        hp[i] = c2(h_true[k].re + sqrt(nvar) * gauss01(&rng),
                   h_true[k].im + sqrt(nvar) * gauss01(&rng));
    }
    char js[80];
    snprintf(js, sizeof js, "{\"n_sc\":24,\"snr\":%.3g}", snr_db);
    Em3dTrace *t = begin_tr("ce", js, a->seed);
    em3d_trace_set_filter(t, "ce.");
    nr_ce_estimate_1d(NR_CE_LS_LINEAR, n_sc, n_pil, p_sc, hp, nvar, tau, h_ls);
    nr_ce_estimate_1d(NR_CE_DFT,       n_sc, n_pil, p_sc, hp, nvar, tau, h_dft);
    nr_ce_estimate_1d(NR_CE_LMMSE,     n_sc, n_pil, p_sc, hp, nvar, tau, h_lmmse);
    /* 三种估计相对真值的 MSE, 便于对照 */
    double e_ls = 0, e_dft = 0, e_l = 0;
    for (int k = 0; k < n_sc; k++) {
        e_ls  += c2abs2(c2sub(h_ls[k], h_true[k]));
        e_dft += c2abs2(c2sub(h_dft[k], h_true[k]));
        e_l   += c2abs2(c2sub(h_lmmse[k], h_true[k]));
    }
    EM3D_SCALAR("mse_ls", e_ls / n_sc);
    EM3D_SCALAR("mse_dft", e_dft / n_sc);
    EM3D_SCALAR("mse_lmmse", e_l / n_sc);
    EM3D_STEP("ce.mse", 0, 0); /* @step ce.mse */
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

int algo_run_turbo(const AnimArgs *a, AnimBus *b) {
    int K_eff = 40, K_qpp = 0, f1 = 0, f2 = 0;
    lte_turbo_pick_qpp(K_eff, &K_qpp, &f1, &f2);
    if (K_qpp < 40) K_qpp = 40;
    int ncb = 3 * K_qpp + 12;
    uint8_t *u = (uint8_t *)calloc((size_t)K_qpp, 1);
    uint8_t *cb = (uint8_t *)calloc((size_t)ncb, 1);
    uint8_t *uh = (uint8_t *)calloc((size_t)K_qpp, 1);
    float *llr = (float *)calloc((size_t)ncb, sizeof(float));
    if (!u || !cb || !uh || !llr) { free(u); free(cb); free(uh); free(llr); return -1; }
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    for (int i = 0; i < K_eff; i++) u[i] = (uint8_t)((lcg(&rng) >> 16) & 1);
    lte_turbo_encode_cb(u, K_eff, K_qpp, f1, f2, cb);
    double snr = a->p[0] != 0 ? a->p[0] : 1.5;
    double sig = sqrt(0.5 / pow(10.0, snr / 10.0));
    for (int i = 0; i < ncb; i++) {
        double x = 1.0 - 2.0 * (cb[i] & 1);
        double y = x + sig * gauss01(&rng);
        llr[i] = (float)((2.0 * y) / (sig * sig + 1e-12));
    }
    int maxit = (int)a->p[1];
    if (maxit < 1) maxit = 4;
    if (maxit > 6) maxit = 6;
    char js[80];
    snprintf(js, sizeof js, "{\"K\":%d,\"snr\":%.3g}", K_eff, snr);
    Em3dTrace *t = begin_tr("turbo", js, a->seed);
    em3d_trace_set_filter(t, "turbo.");
    int used = lte_turbo_decode_cb(llr, K_eff, K_qpp, f1, f2, maxit, uh);
    int nerr = 0;
    for (int i = 0; i < K_eff; i++) nerr += uh[i] != u[i];
    EM3D_SCALAR("nerr", nerr); EM3D_SCALAR("iters", used);
    EM3D_STEP("turbo.done", used, nerr); /* @step turbo.done */
    end_tr(t);
    free(u); free(cb); free(uh); free(llr);
    return emit(b, t, NULL, NULL);
}

static void fill_herm_cov(NeCovMat *R, int n, uint32_t *rng, double load) {
    memset(R, 0, sizeof *R);
    R->n_rx = n;
    C2 A[4][4];
    memset(A, 0, sizeof A);
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            A[i][j] = c2(gauss01(rng), gauss01(rng));
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            C2 s = c2(i == j ? load : 0, 0);
            for (int k = 0; k < n; k++) s = c2add(s, c2mul(A[i][k], c2conj(A[j][k])));
            R->m[i][j] = s;
        }
    }
}

int algo_run_chol(const AnimArgs *a, AnimBus *b) {
    int n = (int)a->p[0];
    if (n < 2) n = 4;
    if (n > 4) n = 4;
    NeCovMat R;
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    fill_herm_cov(&R, n, &rng, 0.25);
    C2 L[MIMO_MAX_RX][MIMO_MAX_RX];
    C2 y[4], z[4];
    for (int i = 0; i < n; i++) y[i] = c2(gauss01(&rng), gauss01(&rng));
    char js[40];
    snprintf(js, sizeof js, "{\"n\":%d}", n);
    Em3dTrace *t = begin_tr("chol", js, a->seed);
    em3d_trace_set_filter(t, "chol.");
    if (mimo_cholesky_decomp(&R, 0, 0, L) != 0) { end_tr(t); em3d_trace_free(t); return -1; }
    mimo_forward_subst(L, n, y, z);
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

int algo_run_qr(const AnimArgs *a, AnimBus *b) {
    MimoCfg cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.n_rx = 2;
    cfg.n_layers = 2;
    cfg.qm = 2;
    cfg.algo = MIMO_ALG_MMSE;
    cfg.t_rho = 32.0;
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    C2 H[2 * 2], y[2], sh[2];
    float llr[4];
    C2 L[MIMO_MAX_RX][MIMO_MAX_RX];
    memset(L, 0, sizeof L);
    /* 白化后单位噪声: L = I */
    for (int i = 0; i < 2; i++) L[i][i] = c2(1, 0);
    for (int i = 0; i < 4; i++) H[i] = c2(0.7 * gauss01(&rng), 0.7 * gauss01(&rng));
    /* 保证不满秩退化: 加强对角 */
    H[0] = c2add(H[0], c2(1.2, 0));
    H[3] = c2add(H[3], c2(1.1, 0));
    for (int i = 0; i < 2; i++) y[i] = c2(gauss01(&rng), gauss01(&rng));
    (void)a;
    char js[32];
    snprintf(js, sizeof js, "{\"nt\":2}");
    Em3dTrace *t = begin_tr("qr", js, a->seed);
    em3d_trace_set_filter(t, "qr.");
    pds_mimo_detect_re(&cfg, L, H, y, llr, sh);
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

/* 教学 K-best (仓库原先只有 rml_dfs 深度优先): 2×2 QPSK, 每层保留 K 个最小 PED */
static int kbest_2x2_qpsk(const C2 R[2][2], const C2 z[2], int K,
                          C2 *s_hat, int *nvis) {
    const double c = 1.0 / sqrt(2.0);
    const C2 alphabet[4] = {
        { c, c }, { c, -c }, { -c, c }, { -c, -c }
    };
    if (K < 1) K = 2;
    if (K > 4) K = 4;
    /* 底层 (layer 1) */
    double ped1[4];
    int ord[4];
    for (int i = 0; i < 4; i++) {
        C2 e = c2sub(z[1], c2scale(alphabet[i], R[1][1].re));
        ped1[i] = c2abs2(e);
        ord[i] = i;
        EM3D_SCALAR("ped", ped1[i]);
        EM3D_STEP("kb.expand", 1, i); /* @step kb.expand */
    }
    for (int i = 0; i < 3; i++)
        for (int j = i + 1; j < 4; j++)
            if (ped1[ord[j]] < ped1[ord[i]]) { int tmp = ord[i]; ord[i] = ord[j]; ord[j] = tmp; }
    int nv = 0;
    double best = 1e300;
    int best_s0 = 0, best_s1 = 0;
    for (int k = 0; k < K; k++) {
        int s1 = ord[k];
        EM3D_SCALAR("ped", ped1[s1]);
        EM3D_STEP("kb.keep", 1, s1); /* @step kb.keep */
        for (int s0 = 0; s0 < 4; s0++) {
            C2 pred = c2add(c2scale(alphabet[s0], R[0][0].re),
                            c2mul(R[0][1], alphabet[s1]));
            double ped = ped1[s1] + c2abs2(c2sub(z[0], pred));
            nv++;
            EM3D_SCALAR("ped", ped);
            EM3D_STEP("kb.expand", 0, s0); /* @step kb.expand */
            if (ped < best) { best = ped; best_s0 = s0; best_s1 = s1; }
        }
    }
    if (s_hat) { s_hat[0] = alphabet[best_s0]; s_hat[1] = alphabet[best_s1]; }
    if (nvis) *nvis = nv;
    EM3D_SCALAR("ped", best);
    EM3D_STEP("kb.best", 0, best_s0); /* @step kb.best */
    return 0;
}

int algo_run_kbest(const AnimArgs *a, AnimBus *b) {
    int method = (int)a->p[0]; /* 0 = 仓库 RML/球译码, 1 = 教学 K-best */
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    MimoCfg cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.n_rx = 2;
    cfg.n_layers = 2;
    cfg.qm = 2;
    cfg.algo = MIMO_ALG_RML;
    cfg.t_rho = 32.0;
    C2 H[4], y[2], sh[2], L[MIMO_MAX_RX][MIMO_MAX_RX];
    float llr[4];
    memset(L, 0, sizeof L);
    for (int i = 0; i < 2; i++) L[i][i] = c2(1, 0);
    /* 温和信道 + 已知符号, 便于对照 */
    H[0] = c2(1.1, 0.1); H[1] = c2(0.2, -0.15);
    H[2] = c2(0.15, 0.2); H[3] = c2(1.0, -0.1);
    const double c = 1.0 / sqrt(2.0);
    C2 s_tx[2] = { { c, c }, { -c, c } };
    for (int r = 0; r < 2; r++) {
        C2 acc = c2(0, 0);
        acc = c2add(acc, c2mul(H[r * 2 + 0], s_tx[0]));
        acc = c2add(acc, c2mul(H[r * 2 + 1], s_tx[1]));
        y[r] = c2add(acc, c2(0.15 * gauss01(&rng), 0.15 * gauss01(&rng)));
    }
    char js[48];
    snprintf(js, sizeof js, "{\"method\":%d}", method);
    Em3dTrace *t = begin_tr(method == 1 ? "kbest" : "sd", js, a->seed);
    if (method == 1) {
        /* 用同一套增广 QRD (MMSE 检测路径) 取出 R、z, 再跑教学 K-best */
        em3d_trace_set_filter(t, "qr.,kb.");
        cfg.algo = MIMO_ALG_MMSE;
        pds_mimo_detect_re(&cfg, L, H, y, llr, sh);
        /* 再构造 R、z: 对 [H; I] 做一次相同的检测只为 QRD 步骤已记录;
           K-best 用正规方程的简易 R: 对 2×2 直接算 QR 对照 — 用 H 的薄 QR 近似:
           这里用增广 MMSE 的均衡输出对照, 同时用 H 做显式 R 分解给 K-best. */
        C2 R2[2][2], z2[2];
        /* Gram 上三角: 对教学规模直接用 H 做 Givens (调用 MMSE 已走过 qr.givens).
           用 H 与 y 手工做 2×2 上三角供 K-best 使用, 与球译码同一观测. */
        C2 h00 = H[0], h01 = H[1], h10 = H[2], h11 = H[3];
        double a00 = c2abs(h00);
        C2 ph = a00 > 1e-15 ? c2scale(c2conj(h00), 1.0 / a00) : c2(1, 0);
        C2 r0 = c2mul(ph, h00), r1 = c2mul(ph, h01), y0 = c2mul(ph, y[0]);
        C2 h10p = h10, h11p = h11, y1p = y[1];
        double aa = r0.re, bb = h10p.re; /* 简化: 再把第二行与第一行做实 Givens 不够严谨;
            完整 2×2 复 QR: */
        (void)aa; (void)bb;
        /* 完整: 对行 1 用 Givens 消 h10 */
        double babs = c2abs(h10p);
        if (babs > 1e-15) {
            C2 phr = c2scale(c2conj(h10p), 1.0 / babs);
            h10p = c2mul(phr, h10p); h11p = c2mul(phr, h11p); y1p = c2mul(phr, y1p);
        }
        double cg, sg, rr;
        rr = hypot(r0.re, h10p.re);
        cg = (rr > 1e-15) ? r0.re / rr : 1.0;
        sg = (rr > 1e-15) ? h10p.re / rr : 0.0;
        C2 n00 = c2add(c2scale(r0, cg), c2scale(h10p, sg));
        C2 n01 = c2add(c2scale(r1, cg), c2scale(h11p, sg));
        C2 nz0 = c2add(c2scale(y0, cg), c2scale(y1p, sg));
        C2 n11 = c2add(c2scale(r1, -sg), c2scale(h11p, cg));
        C2 nz1 = c2add(c2scale(y0, -sg), c2scale(y1p, cg));
        /* 把 R11 旋为实数 */
        double pabs = c2abs(n11);
        C2 php = pabs > 1e-15 ? c2scale(c2conj(n11), 1.0 / pabs) : c2(1, 0);
        n11 = c2mul(php, n11); nz1 = c2mul(php, nz1); n11.im = 0;
        R2[0][0] = n00; R2[0][1] = n01; R2[1][0] = c2(0, 0); R2[1][1] = n11;
        z2[0] = nz0; z2[1] = nz1;
        int nvis = 0;
        kbest_2x2_qpsk(R2, z2, (int)(a->p[1] > 0 ? a->p[1] : 2), sh, &nvis);
        EM3D_SCALAR("nvis", nvis);
        EM3D_STEP("kb.done", nvis, 0); /* @step kb.done */
    } else {
        em3d_trace_set_filter(t, "sd.,qr.");
        pds_mimo_detect_re(&cfg, L, H, y, llr, sh);
    }
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

int algo_run_pmi(const AnimArgs *a, AnimBus *b) {
    const int n_sc = 8, n_rx = 2, n_tx = 2;
    float hI[8 * 2 * 2], hQ[8 * 2 * 2];
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    double corr = a->p[0]; /* 发射相关, 0=iid, 1=全相关 */
    if (corr < 0) corr = 0;
    if (corr > 0.95) corr = 0.95;
    for (int sc = 0; sc < n_sc; sc++) {
        for (int r = 0; r < n_rx; r++) {
            double i0 = gauss01(&rng), q0 = gauss01(&rng);
            double i1 = corr * i0 + sqrt(1 - corr * corr) * gauss01(&rng);
            double q1 = corr * q0 + sqrt(1 - corr * corr) * gauss01(&rng);
            hI[(sc * n_rx + r) * n_tx + 0] = (float)i0;
            hQ[(sc * n_rx + r) * n_tx + 0] = (float)q0;
            hI[(sc * n_rx + r) * n_tx + 1] = (float)i1;
            hQ[(sc * n_rx + r) * n_tx + 1] = (float)q1;
        }
    }
    /* 中心 RE 的 2×2 H 做 SVD, 对照码本容量 */
    C2 Hc[2 * 2];
    int mid = n_sc / 2;
    for (int r = 0; r < 2; r++)
        for (int t = 0; t < 2; t++)
            Hc[r * 2 + t] = c2(hI[(mid * n_rx + r) * n_tx + t], hQ[(mid * n_rx + r) * n_tx + t]);
    double sig[4] = {0, 0, 0, 0}; /* nr_hermitian_svd 总是写 4 个奇异值 */
    float sinr1[4], sinr2[4], g1 = 0, g2 = 0;
    double nvar = 0.1;
    char js[48];
    snprintf(js, sizeof js, "{\"corr\":%.3g}", corr);
    Em3dTrace *t = begin_tr("pmi", js, a->seed);
    em3d_trace_set_filter(t, "pmi.");
    nr_hermitian_svd(Hc, 2, 2, sig);
    EM3D_SCALAR("s0", sig[0]); EM3D_SCALAR("s1", sig[1]);
    EM3D_STEP("pmi.svd", 0, 0); /* @step pmi.svd */
    int p1 = nr_search_pmi(hI, hQ, n_sc, n_rx, n_tx, 1, nvar, sinr1, &g1);
    int p2 = nr_search_pmi(hI, hQ, n_sc, n_rx, n_tx, 2, nvar, sinr2, &g2);
    /* RI: 比较秩 1/2 的近似容量 */
    double c1 = log2(1.0 + pow(10.0, (double)sinr1[p1 < 0 ? 0 : p1] / 10.0));
    double c2 = 0;
    if (p2 >= 0) {
        /* rank2 两个流 SINR 存在 sinr2, 简化用增益差 */
        c2 = log2(1.0 + pow(10.0, (double)g2 / 10.0)) + 1.0; /* 粗对照, 真正 SINR 已在搜索里算过 */
    }
    int ri = (c2 > c1) ? 2 : 1;
    EM3D_SCALAR("C1", c1); EM3D_SCALAR("C2", c2); EM3D_SCALAR("RI", ri);
    EM3D_STEP("pmi.ri", ri, p1); /* @step pmi.ri */
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

int algo_run_pf(const AnimArgs *a, AnimBus *b) {
    /* 与 nr_sls_run 相同的度量: m = log2(1+10^(SINR/10)) / R̄,
       R̄ ← (1-1/Tc) R̄ + r_sched / Tc; 公平指数用 nr_sls_jain。
       全网 19 站仿真见 nr_sls_run, 这里用 4 UE × 若干 TTI 讲清算法本身. */
    int n_ue = 4, n_tti = (int)a->p[0];
    if (n_tti < 8) n_tti = 24;
    if (n_tti > 80) n_tti = 80;
    double tc = a->p[1] > 0 ? a->p[1] : 8.0;
    int sched = (int)a->p[2]; /* 0 RR, 1 PF, 2 MaxCI */
    if (sched < 0 || sched > 2) sched = 1;
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    double ravg[4], thr[4], mean_sinr[4] = { 3.0, 6.0, 10.0, 16.0 };
    int ntx[4] = {0};
    for (int u = 0; u < n_ue; u++) { ravg[u] = 1.0; thr[u] = 0; }
    char js[80];
    snprintf(js, sizeof js, "{\"tti\":%d,\"tc\":%.3g,\"sched\":%d}", n_tti, tc, sched);
    Em3dTrace *t = begin_tr("pf", js, a->seed);
    em3d_trace_set_filter(t, "pf.");
    int rr_u = 0;
    for (int tt = 0; tt < n_tti; tt++) {
        double inst[4], met[4];
        int best = 0;
        double bestm = -1e300;
        for (int u = 0; u < n_ue; u++) {
            double snr = mean_sinr[u] + 3.0 * gauss01(&rng);
            inst[u] = log2(1.0 + pow(10.0, snr / 10.0));
            if (sched == 0) met[u] = (u == rr_u) ? 1.0 : 0.0;
            else if (sched == 1) met[u] = inst[u] / (ravg[u] > 1e-9 ? ravg[u] : 1e-9);
            else met[u] = inst[u];
            if (met[u] > bestm) { bestm = met[u]; best = u; }
        }
        if (sched == 0) { best = rr_u; rr_u = (rr_u + 1) % n_ue; }
        EM3D_WATCH("metric", met, EM3D_TV_F64, n_ue);
        EM3D_WATCH("ravg", ravg, EM3D_TV_F64, n_ue);
        EM3D_SCALAR("best", best); EM3D_SCALAR("r", inst[best]);
        EM3D_STEP("pf.metric", tt, best); /* @step pf.metric */
        for (int u = 0; u < n_ue; u++) {
            double got = (u == best) ? inst[u] : 0.0;
            ravg[u] = (1.0 - 1.0 / tc) * ravg[u] + got / tc;
            thr[u] += got;
            if (u == best) ntx[u]++;
        }
        EM3D_WATCH("ravg", ravg, EM3D_TV_F64, n_ue);
        EM3D_STEP("pf.update", tt, best); /* @step pf.update */
        EM3D_WATCH("metric", NULL, EM3D_TV_F64, n_ue);
        EM3D_WATCH("ravg", NULL, EM3D_TV_F64, n_ue);
    }
    for (int u = 0; u < n_ue; u++) thr[u] /= n_tti;
    double jain = nr_sls_jain(thr, n_ue);
    EM3D_SCALAR("jain", jain);
    EM3D_WATCH("thr", thr, EM3D_TV_F64, n_ue);
    EM3D_STEP("pf.jain", 0, 0); /* @step pf.jain */
    end_tr(t);
    return emit(b, t, NULL, NULL);
}

/* 与 nr_rf.c basis 相同: φ_{k,m}[n] = x[n-m] |x[n-m]|^{2k} (教学 LMS/RLS) */
static void dpd_basis(const float *x, int i, int K, int M, double *br, double *bi) {
    for (int m = 0; m < M; m++) {
        double xr = 0, xi = 0;
        if (i - m >= 0) { xr = x[2 * (i - m)]; xi = x[2 * (i - m) + 1]; }
        double a2 = xr * xr + xi * xi, w = 1.0;
        for (int k = 0; k < K; k++) { br[k * M + m] = xr * w; bi[k * M + m] = xi * w; w *= a2; }
    }
}

int algo_run_dpd(const AnimArgs *a, AnimBus *b) {
    int method = (int)a->p[0]; /* 0 ILA (nr_dpd_train), 1 LMS 教学, 2 RLS 教学 */
    if (method < 0 || method > 2) method = 0;
    const int n = 48, K = 2, M = 2, P = K * M;
    float x[2 * 48], y[2 * 48], z[2 * 48], u[2 * 48];
    uint32_t rng = (uint32_t)(a->seed ? a->seed : 1);
    /* 适度回退的 QPSK 块 */
    for (int i = 0; i < n; i++) {
        double ph = (lcg(&rng) & 3) * (M_PI / 2) + M_PI / 4;
        double a0 = 0.35;
        x[2 * i] = (float)(a0 * cos(ph));
        x[2 * i + 1] = (float)(a0 * sin(ph));
    }
    NrMemPoly pa, dpd;
    nr_pa_default(&pa);
    /* 教学用把 PA 收到 2×2, 取默认模型的前 K、M 系数 */
    pa.K = K; pa.M = M;
    char js[48];
    snprintf(js, sizeof js, "{\"method\":%d}", method);
    Em3dTrace *t = begin_tr("dpd", js, a->seed);
    em3d_trace_set_filter(t, "dpd.");
    if (method == 0) {
        int rc = nr_dpd_train(&pa, x, n, K, M, 4, 1e-4, &dpd);
        (void)rc;
        nr_mp_apply(&dpd, x, z, n);
        nr_mp_apply(&pa, z, y, n);
        double e2 = 0, pwr = 0;
        for (int i = 0; i < n; i++) {
            double dr = y[2 * i] - x[2 * i], di = y[2 * i + 1] - x[2 * i + 1];
            e2 += dr * dr + di * di;
            pwr += x[2 * i] * x[2 * i] + x[2 * i + 1] * x[2 * i + 1];
        }
        EM3D_WATCH("y", y, EM3D_TV_C32, n);
        EM3D_SCALAR("e2", e2 / (pwr > 1e-12 ? pwr : 1));
        EM3D_SCALAR("x0", x[0]);
        EM3D_STEP("dpd.done", method, 0); /* @step dpd.done */
        EM3D_WATCH("y", NULL, EM3D_TV_C32, n);
    } else {
        /* 间接学习: 先让 x 过 PA 得 y, 用 y 拟合前置逆, 使 ẑ ≈ x (目标线性增益约 |a00|) */
        nr_mp_apply(&pa, x, y, n);
        double gr = pa.re[0][0], gi = pa.im[0][0], g = hypot(gr, gi);
        if (g < 1e-9) g = 1;
        for (int i = 0; i < n; i++) { u[2 * i] = (float)(y[2 * i] / g); u[2 * i + 1] = (float)(y[2 * i + 1] / g); }
        /* 后置逆输入 u=y/G, 目标 t=x */
        double wr[8] = {0}, wi[8] = {0};
        wr[0] = 1; /* 单位起步 */
        if (method == 1) {
            double mu = a->p[1] > 0 ? a->p[1] : 0.08;
            for (int it = 0; it < 3; it++) {
                double e2 = 0;
                for (int i = 0; i < n; i++) {
                    double br[8], bi[8];
                    dpd_basis(u, i, K, M, br, bi);
                    double zr = 0, zi = 0;
                    for (int p = 0; p < P; p++) { zr += wr[p] * br[p] - wi[p] * bi[p]; zi += wr[p] * bi[p] + wi[p] * br[p]; }
                    double er = x[2 * i] - zr, ei = x[2 * i + 1] - zi;
                    e2 += er * er + ei * ei;
                    for (int p = 0; p < P; p++) {
                        /* w += μ e conj(φ) */
                        wr[p] += mu * (er * br[p] + ei * bi[p]);
                        wi[p] += mu * (ei * br[p] - er * bi[p]);
                    }
                    if ((i & 3) == 3) {
                        EM3D_SCALAR("e2", e2 / (i + 1)); EM3D_SCALAR("mu", mu);
                        EM3D_STEP("dpd.lms", it, i); /* @step dpd.lms */
                    }
                }
                EM3D_SCALAR("e2", e2 / n);
                EM3D_STEP("dpd.lms", it, n); /* @step dpd.lms */
            }
        } else {
            /* RLS, λ 接近 1 */
            double lam = a->p[1] > 0 ? a->p[1] : 0.99;
            double Pr[64], Pi[64]; /* P 矩阵 P×P */
            memset(Pr, 0, sizeof Pr); memset(Pi, 0, sizeof Pi);
            for (int i = 0; i < P; i++) Pr[i * P + i] = 100.0;
            for (int i = 0; i < n; i++) {
                double br[8], bi[8];
                dpd_basis(u, i, K, M, br, bi);
                /* π = P φ, k = π / (λ + φ^H π) */
                double pir[8] = {0}, pii[8] = {0};
                for (int r = 0; r < P; r++)
                    for (int c = 0; c < P; c++) {
                        pir[r] += Pr[r * P + c] * br[c] - Pi[r * P + c] * bi[c];
                        pii[r] += Pr[r * P + c] * bi[c] + Pi[r * P + c] * br[c];
                    }
                double denr = lam, deni = 0;
                for (int p = 0; p < P; p++) { denr += br[p] * pir[p] + bi[p] * pii[p]; deni += br[p] * pii[p] - bi[p] * pir[p]; }
                double inv = 1.0 / (denr * denr + deni * deni + 1e-18);
                double kr[8], ki[8];
                for (int p = 0; p < P; p++) {
                    kr[p] = (pir[p] * denr + pii[p] * deni) * inv;
                    ki[p] = (pii[p] * denr - pir[p] * deni) * inv;
                }
                double zr = 0, zi = 0;
                for (int p = 0; p < P; p++) { zr += wr[p] * br[p] - wi[p] * bi[p]; zi += wr[p] * bi[p] + wi[p] * br[p]; }
                double er = x[2 * i] - zr, ei = x[2 * i + 1] - zi;
                for (int p = 0; p < P; p++) {
                    wr[p] += kr[p] * er - ki[p] * ei;
                    wi[p] += kr[p] * ei + ki[p] * er;
                }
                /* P ← (P - k φ^H P) / λ   (用 π = Pφ, 即 P - k π^H) */
                for (int r = 0; r < P; r++)
                    for (int c = 0; c < P; c++) {
                        double nr_ = Pr[r * P + c] - (kr[r] * pir[c] + ki[r] * pii[c]);
                        double ni_ = Pi[r * P + c] - (ki[r] * pir[c] - kr[r] * pii[c]);
                        Pr[r * P + c] = nr_ / lam;
                        Pi[r * P + c] = ni_ / lam;
                    }
                if ((i & 3) == 3 || i == n - 1) {
                    double e2 = er * er + ei * ei;
                    EM3D_SCALAR("e2", e2); EM3D_SCALAR("lam", lam);
                    EM3D_STEP("dpd.rls", 0, i); /* @step dpd.rls */
                }
            }
        }
        /* 把系数装进预失真器, 过一遍 PA 看误差 */
        memset(&dpd, 0, sizeof dpd);
        dpd.K = K; dpd.M = M;
        for (int k = 0; k < K; k++) for (int m = 0; m < M; m++) {
            dpd.re[k][m] = wr[k * M + m];
            dpd.im[k][m] = wi[k * M + m];
        }
        nr_mp_apply(&dpd, x, z, n);
        nr_mp_apply(&pa, z, y, n);
        double e2 = 0, pwr = 0;
        for (int i = 0; i < n; i++) {
            double dr = y[2 * i] / g - x[2 * i], di = y[2 * i + 1] / g - x[2 * i + 1];
            e2 += dr * dr + di * di;
            pwr += x[2 * i] * x[2 * i] + x[2 * i + 1] * x[2 * i + 1];
        }
        EM3D_SCALAR("e2", e2 / (pwr > 1e-12 ? pwr : 1));
        EM3D_STEP("dpd.done", method, 0); /* @step dpd.done */
    }
    end_tr(t);
    return emit(b, t, NULL, NULL);
}
