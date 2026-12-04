/* chan38901.c — TR 38.901 信道与传播模型, 见 include/em3d/chan38901.h (条款号写在每个函数前) */
#include "em3d/chan38901.h"
#include "em3d/math3.h"
#include "chan38901_tables.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define C38_PI 3.14159265358979323846
#define C38_C  299792458.0
static double d2r(double d) { return d * (C38_PI / 180.0); }

/* ---------------- §7.4.1 路径损耗 ---------------- */
void c38_link_default(C38Scenario s, double fc_ghz, C38Link *l) {
    l->fc_ghz = fc_ghz; l->h_ut = 1.5; l->h_bld = 5.0; l->w_street = 20.0;
    switch (s) {
    case C38_UMA: l->h_bs = 25.0; break;
    case C38_UMI: l->h_bs = 10.0; break;
    case C38_RMA: l->h_bs = 35.0; break;
    default:      l->h_bs = 3.0; l->h_ut = 1.0; break;
    }
}

const char *c38_scenario_name(C38Scenario s) {
    static const char *n[C38_SCEN_COUNT] = { "UMa", "UMi-StreetCanyon", "RMa", "InH-Office-Mixed", "InH-Office-Open" };
    return (s >= 0 && s < C38_SCEN_COUNT) ? n[s] : "?";
}

double c38_breakpoint_m(C38Scenario s, const C38Link *l) {
    double fc = l->fc_ghz * 1e9;
    if (s == C38_RMA) return 2.0 * C38_PI * l->h_bs * l->h_ut * fc / C38_C;
    return 4.0 * (l->h_bs - 1.0) * (l->h_ut - 1.0) * fc / C38_C;   /* h_E = 1 m */
}

static double rma_los(const C38Link *l, double d2d, double d3d) {
    double h = l->h_bld, fc = l->fc_ghz, dbp = c38_breakpoint_m(C38_RMA, l);
    double a = fmin(0.03 * pow(h, 1.72), 10.0), b = fmin(0.044 * pow(h, 1.72), 14.77);
#define RMA_PL1(d) (20.0 * log10(40.0 * C38_PI * (d) * fc / 3.0) + a * log10(d) - b + 0.002 * log10(h) * (d))
    if (d2d <= dbp) return RMA_PL1(d3d);
    double dz = l->h_bs - l->h_ut, d3bp = sqrt(dbp * dbp + dz * dz);
    return RMA_PL1(d3bp) + 40.0 * log10(d3d / d3bp);
#undef RMA_PL1
}

double c38_pathloss_db(C38Scenario s, const C38Link *l, double d2d, int los) {
    if (!l || !(l->fc_ghz > 0) || !(d2d > 0) || !(l->h_bs > 0) || !(l->h_ut > 0)) return NAN;
    double dz = l->h_bs - l->h_ut, d3d = sqrt(d2d * d2d + dz * dz), fc = l->fc_ghz;
    double pl_los, pl_nlos;
    switch (s) {
    case C38_UMA: {
        double dbp = c38_breakpoint_m(s, l);
        pl_los = d2d <= dbp ? 28.0 + 22.0 * log10(d3d) + 20.0 * log10(fc)
                            : 28.0 + 40.0 * log10(d3d) + 20.0 * log10(fc) - 9.0 * log10(dbp * dbp + dz * dz);
        if (los) return pl_los;
        pl_nlos = 13.54 + 39.08 * log10(d3d) + 20.0 * log10(fc) - 0.6 * (l->h_ut - 1.5);
        return fmax(pl_los, pl_nlos);
    }
    case C38_UMI: {
        double dbp = c38_breakpoint_m(s, l);
        pl_los = d2d <= dbp ? 32.4 + 21.0 * log10(d3d) + 20.0 * log10(fc)
                            : 32.4 + 40.0 * log10(d3d) + 20.0 * log10(fc) - 9.5 * log10(dbp * dbp + dz * dz);
        if (los) return pl_los;
        pl_nlos = 35.3 * log10(d3d) + 22.4 + 21.3 * log10(fc) - 0.3 * (l->h_ut - 1.5);
        return fmax(pl_los, pl_nlos);
    }
    case C38_RMA: {
        pl_los = rma_los(l, d2d, d3d);
        if (los) return pl_los;
        double W = l->w_street, h = l->h_bld, hb = l->h_bs, hu = l->h_ut;
        pl_nlos = 161.04 - 7.1 * log10(W) + 7.5 * log10(h) - (24.37 - 3.7 * (h / hb) * (h / hb)) * log10(hb)
                + (43.42 - 3.1 * log10(hb)) * (log10(d3d) - 3.0) + 20.0 * log10(fc)
                - (3.2 * pow(log10(11.75 * hu), 2.0) - 4.97);
        return fmax(pl_los, pl_nlos);
    }
    case C38_INH_MIXED: case C38_INH_OPEN:
        pl_los = 32.4 + 17.3 * log10(d3d) + 20.0 * log10(fc);
        if (los) return pl_los;
        pl_nlos = 38.3 * log10(d3d) + 17.30 + 24.9 * log10(fc);
        return fmax(pl_los, pl_nlos);
    default: return NAN;
    }
}

double c38_shadow_std_db(C38Scenario s, int los) {
    switch (s) {
    case C38_UMA: return los ? 4.0 : 6.0;
    case C38_UMI: return los ? 4.0 : 7.82;
    case C38_RMA: return los ? 4.0 : 8.0;   /* RMa LOS: 4 (d <= d_BP), 6 (d > d_BP) — 取前段 */
    case C38_INH_MIXED: case C38_INH_OPEN: return los ? 3.0 : 8.03;
    default: return NAN;
    }
}

/* §7.4.2 Table 7.4.2-1 */
double c38_los_prob(C38Scenario s, double d, double h_ut) {
    if (!(d >= 0)) return NAN;
    switch (s) {
    case C38_RMA: return d <= 10.0 ? 1.0 : exp(-(d - 10.0) / 1000.0);
    case C38_UMI: return d <= 18.0 ? 1.0 : 18.0 / d + exp(-d / 36.0) * (1.0 - 18.0 / d);
    case C38_UMA: {
        if (d <= 18.0) return 1.0;
        double cp = h_ut <= 13.0 ? 0.0 : pow((h_ut - 13.0) / 10.0, 1.5);
        return (18.0 / d + exp(-d / 63.0) * (1.0 - 18.0 / d)) * (1.0 + cp * 1.25 * pow(d / 100.0, 3.0) * exp(-d / 150.0));
    }
    case C38_INH_MIXED:
        if (d <= 1.2) return 1.0;
        if (d < 6.5) return exp(-(d - 1.2) / 4.7);
        return exp(-(d - 6.5) / 32.6) * 0.32;
    case C38_INH_OPEN:
        if (d <= 5.0) return 1.0;
        if (d <= 49.0) return exp(-(d - 5.0) / 70.8);
        return exp(-(d - 49.0) / 211.7) * 0.54;
    default: return NAN;
    }
}

/* §7.4.3 Table 7.4.3-1 / 7.4.3-2 */
double c38_material_loss_db(int m, double f) {
    switch (m) {
    case 0: return 2.0 + 0.2 * f;
    case 1: return 23.0 + 0.3 * f;
    case 2: return 5.0 + 4.0 * f;
    case 3: return 4.85 + 0.12 * f;
    default: return NAN;
    }
}

double c38_o2i_loss_db(int type, double f, double d_in, double *sigma) {
    double s, pl;
    if (type == 2) { s = 5.0; pl = 9.0; }
    else {
        double lg = c38_material_loss_db(type == 0 ? 0 : 1, f), lc = c38_material_loss_db(2, f);
        double wg = type == 0 ? 0.3 : 0.7;
        pl = 5.0 - 10.0 * log10(wg * pow(10.0, -lg / 10.0) + (1.0 - wg) * pow(10.0, -lc / 10.0)) + 0.5 * d_in;
        s = type == 0 ? 4.4 : 6.5;
    }
    if (sigma) *sigma = s;
    return pl;
}

/* ---------------- §7.3 天线 ---------------- */
void c38_array_default(C38Array *a) {
    memset(a, 0, sizeof(*a));
    a->rows = a->cols = a->n_pol = 1; a->d_v = a->d_h = 0.5;
}
int c38_array_n(const C38Array *a) { return a->rows * a->cols * a->n_pol; }

double c38_element_gain_db(double th, double ph) {
    double av = -fmin(12.0 * pow((th - 90.0) / 65.0, 2.0), 30.0);
    double ah = -fmin(12.0 * pow(ph / 65.0, 2.0), 30.0);
    return 8.0 - fmin(-(av + ah), 30.0);
}

static double wrap180(double a) { a = fmod(a + 180.0, 360.0); if (a < 0) a += 360.0; return a - 180.0; }

void c38_field(const C38Array *a, int e, double th, double ph, double *ft, double *fp) {
    int p = e % a->n_pol;
    double zeta = (p == 0) ? a->slant_deg : a->slant_deg - 90.0;
    double g = a->pattern ? pow(10.0, c38_element_gain_db(th, wrap180(ph - a->bearing_deg)) / 20.0) : 1.0;
    *ft = g * cos(d2r(zeta));
    *fp = g * sin(d2r(zeta));
}

void c38_elem_pos(const C38Array *a, int e, double p[3]) {
    int idx = e / a->n_pol, m = idx / a->cols, n = idx % a->cols;
    double y = n * a->d_h, z = m * a->d_v, b = d2r(a->bearing_deg);
    p[0] = -y * sin(b); p[1] = y * cos(b); p[2] = z;
}

/* ---------------- §7.7.2 TDL ---------------- */
double c38_tdl_k_db(C38TdlModel m) {
    if (m < 0 || m > 4) return NAN;
    const C38TdlTab *t = &k_c38_tdl[m];
    if (!t->los) return -INFINITY;
    double nl = 0;
    for (int i = 1; i < t->n; i++) nl += pow(10.0, t->pdb[i] / 10.0);
    return t->pdb[0] - 10.0 * log10(nl);
}

int c38_tdl_taps(C38TdlModel m, double ds, double k_db, double *tau, double *pw, int *is_los) {
    if (m < 0 || m > 4 || !(ds >= 0)) return -1;
    const C38TdlTab *t = &k_c38_tdl[m];
    double sum = 0, k0 = c38_tdl_k_db(m);
    for (int i = 0; i < t->n; i++) {
        double p = t->pdb[i];
        if (t->los && i > 0 && isfinite(k_db)) p += k0 - k_db;   /* §7.7.6: 按目标 K 缩放 NLOS 径 */
        tau[i] = t->delay[i] * ds;
        pw[i] = pow(10.0, p / 10.0);
        is_los[i] = t->los && i == 0;
        sum += pw[i];
    }
    for (int i = 0; i < t->n; i++) pw[i] /= sum;
    return t->n;
}

int c38_tdl_fading_init(C38TdlFading *f, C38TdlModel m, double ds, double k_db, double fd, int n_sin, double los_aoa, uint64_t seed) {
    memset(f, 0, sizeof(*f));
    if (n_sin < 1 || n_sin > C38_SOS_MAX) return -1;
    f->n_taps = c38_tdl_taps(m, ds, k_db, f->tau_ns, f->pw, f->is_los);
    if (f->n_taps < 0) return -1;
    f->n_sin = n_sin; f->fd_hz = fd;
    Em3dRng g = { seed ^ 0xC38901ULL };
    for (int i = 0; i < f->n_taps; i++) {
        if (f->is_los[i]) { f->cosa[i][0] = cos(d2r(los_aoa)); f->ph[i][0] = 2.0 * C38_PI * em3d_rng_u01(&g); continue; }
        for (int n = 0; n < n_sin; n++) {
            f->cosa[i][n] = cos(2.0 * C38_PI * em3d_rng_u01(&g));
            f->ph[i][n] = 2.0 * C38_PI * em3d_rng_u01(&g);
        }
    }
    return 0;
}

void c38_tdl_fading_eval(const C38TdlFading *f, double t, double *gr, double *gi) {
    for (int i = 0; i < f->n_taps; i++) {
        int ns = f->is_los[i] ? 1 : f->n_sin;
        double a = sqrt(f->pw[i] / ns), re = 0, im = 0;
        for (int n = 0; n < ns; n++) {
            double ph = 2.0 * C38_PI * f->fd_hz * f->cosa[i][n] * t + f->ph[i][n];
            re += cos(ph); im += sin(ph);
        }
        gr[i] = a * re; gi[i] = a * im;
    }
}

void c38_tdl_fading_cfr(const C38TdlFading *f, double t, int n_sc, double scs, float *hr, float *hi) {
    double gr[C38_TDL_MAX_TAPS], gi[C38_TDL_MAX_TAPS];
    c38_tdl_fading_eval(f, t, gr, gi);
    for (int k = 0; k < n_sc; k++) {
        double fk = (k - 0.5 * n_sc) * scs, re = 0, im = 0;
        for (int i = 0; i < f->n_taps; i++) {
            double ph = -2.0 * C38_PI * fk * f->tau_ns[i] * 1e-9, c = cos(ph), s = sin(ph);
            re += gr[i] * c - gi[i] * s; im += gr[i] * s + gi[i] * c;
        }
        hr[k] = (float)re; hi[k] = (float)im;
    }
}

/* ---------------- §7.7.1 CDL ---------------- */
static const double k_alpha[C38_CDL_RAYS] = {   /* Table 7.5-3 */
    0.0447, -0.0447, 0.1413, -0.1413, 0.2492, -0.2492, 0.3715, -0.3715, 0.5129, -0.5129,
    0.6797, -0.6797, 0.8844, -0.8844, 1.1481, -1.1481, 1.5195, -1.5195, 2.1551, -2.1551 };

static double wrap_zen(double z) {   /* 天顶角折回 [0, 180] */
    z = fmod(z, 360.0); if (z < 0) z += 360.0;
    return z > 180.0 ? 360.0 - z : z;
}

static void shuffle(int *p, int n, Em3dRng *g) {
    for (int i = n - 1; i > 0; i--) { int j = (int)(em3d_rng_u64(g) % (uint64_t)(i + 1)); int t = p[i]; p[i] = p[j]; p[j] = t; }
}

int c38_cdl_init(C38Cdl *c, C38CdlModel m, double ds, double k_db, double fc_ghz, double v_kmh, double v_az,
                 const C38Array *tx, const C38Array *rx, uint64_t seed) {
    if (m < 0 || m > 4 || !(ds >= 0) || !(fc_ghz > 0)) return -1;
    memset(c, 0, sizeof(*c));
    const C38CdlTab *t = &k_c38_cdl[m];
    c->fc_hz = fc_ghz * 1e9; c->v_mps = v_kmh / 3.6; c->v_az_deg = v_az;
    if (tx) c->tx = *tx; else c38_array_default(&c->tx);
    if (rx) c->rx = *rx; else c38_array_default(&c->rx);
    double pdb[24], sum = 0, nl = 0;
    for (int n = 0; n < t->n; n++) { pdb[n] = t->pdb[n]; if (!(t->los && n == 0)) nl += pow(10.0, pdb[n] / 10.0); }
    if (t->los && isfinite(k_db)) {
        double k0 = t->pdb[0] - 10.0 * log10(nl);
        for (int n = 1; n < t->n; n++) pdb[n] += k0 - k_db;
    }
    for (int n = 0; n < t->n; n++) sum += pow(10.0, pdb[n] / 10.0);
    double kappa = pow(10.0, t->xpr_db / 10.0);
    Em3dRng g = { seed ^ 0xCD1901ULL };
    int r = 0;
    c->n_clusters = t->n;
    for (int n = 0; n < t->n; n++) {
        double pn = pow(10.0, pdb[n] / 10.0) / sum, tau = t->delay[n] * ds;
        if (t->los && n == 0) {
            C38Ray *y = &c->ray[r++];
            y->tau_ns = tau; y->pw = pn; y->aod = t->aod[0]; y->aoa = t->aoa[0]; y->zod = t->zod[0]; y->zoa = t->zoa[0];
            y->kappa = INFINITY; y->ph[0] = 2.0 * C38_PI * em3d_rng_u01(&g); y->cluster = 0; y->los = 1;
            continue;
        }
        int i_aod[C38_CDL_RAYS], i_zod[C38_CDL_RAYS], i_zoa[C38_CDL_RAYS];
        for (int k = 0; k < C38_CDL_RAYS; k++) i_aod[k] = i_zod[k] = i_zoa[k] = k;
        shuffle(i_aod, C38_CDL_RAYS, &g); shuffle(i_zod, C38_CDL_RAYS, &g); shuffle(i_zoa, C38_CDL_RAYS, &g);
        for (int k = 0; k < C38_CDL_RAYS; k++) {
            C38Ray *y = &c->ray[r++];
            y->tau_ns = tau; y->pw = pn / C38_CDL_RAYS; y->cluster = n;
            y->aoa = wrap180(t->aoa[n] + t->c_asa * k_alpha[k]);
            y->aod = wrap180(t->aod[n] + t->c_asd * k_alpha[i_aod[k]]);
            y->zoa = wrap_zen(t->zoa[n] + t->c_zsa * k_alpha[i_zoa[k]]);
            y->zod = wrap_zen(t->zod[n] + t->c_zsd * k_alpha[i_zod[k]]);
            y->kappa = kappa;
            for (int q = 0; q < 4; q++) y->ph[q] = 2.0 * C38_PI * em3d_rng_u01(&g) - C38_PI;
        }
    }
    c->n_rays = r;
    return 0;
}

static void rhat(double zen, double az, double v[3]) {
    double t = d2r(zen), p = d2r(az);
    v[0] = sin(t) * cos(p); v[1] = sin(t) * sin(p); v[2] = cos(t);
}

void c38_cdl_ray_coeff(const C38Cdl *c, int r, int u, int s, double t_s, double *ore, double *oim) {
    const C38Ray *y = &c->ray[r];
    double frt, frp, ftt, ftp;
    c38_field(&c->rx, u, y->zoa, y->aoa, &frt, &frp);
    c38_field(&c->tx, s, y->zod, y->aod, &ftt, &ftp);
    double re, im;
    if (y->los) {   /* 公式 7.5-29: [[1 0][0 -1]] */
        double a = frt * ftt - frp * ftp;
        re = a * cos(y->ph[0]); im = a * sin(y->ph[0]);
    } else {        /* 公式 7.5-22 */
        double ik = 1.0 / sqrt(y->kappa);
        double m_re[4], m_im[4];
        for (int q = 0; q < 4; q++) { double w = (q == 1 || q == 2) ? ik : 1.0; m_re[q] = w * cos(y->ph[q]); m_im[q] = w * sin(y->ph[q]); }
        /* [frt frp] · M · [ftt ftp]^T */
        double v0r = m_re[0] * ftt + m_re[1] * ftp, v0i = m_im[0] * ftt + m_im[1] * ftp;
        double v1r = m_re[2] * ftt + m_re[3] * ftp, v1i = m_im[2] * ftt + m_im[3] * ftp;
        re = frt * v0r + frp * v1r; im = frt * v0i + frp * v1i;
    }
    double rr[3], rt[3], dr[3], dt[3];
    rhat(y->zoa, y->aoa, rr); rhat(y->zod, y->aod, rt);
    c38_elem_pos(&c->rx, u, dr); c38_elem_pos(&c->tx, s, dt);
    double lam = C38_C / c->fc_hz;
    double vx = c->v_mps * cos(d2r(c->v_az_deg)), vy = c->v_mps * sin(d2r(c->v_az_deg));
    double ph = 2.0 * C38_PI * (rr[0] * dr[0] + rr[1] * dr[1] + rr[2] * dr[2] + rt[0] * dt[0] + rt[1] * dt[1] + rt[2] * dt[2])
              + 2.0 * C38_PI * (rr[0] * vx + rr[1] * vy) * t_s / lam;
    double a = sqrt(y->pw), cs = cos(ph), sn = sin(ph);
    *ore = a * (re * cs - im * sn);
    *oim = a * (re * sn + im * cs);
}

void c38_cdl_cfr(const C38Cdl *c, double t_s, int n_sc, double scs, float *h) {
    int nu = c38_array_n(&c->rx), ns = c38_array_n(&c->tx);
    memset(h, 0, sizeof(float) * 2 * (size_t)n_sc * nu * ns);
    for (int r = 0; r < c->n_rays; r++)
        for (int u = 0; u < nu; u++)
            for (int s = 0; s < ns; s++) {
                double re, im;
                c38_cdl_ray_coeff(c, r, u, s, t_s, &re, &im);
                double w = -2.0 * C38_PI * c->ray[r].tau_ns * 1e-9;
                for (int k = 0; k < n_sc; k++) {
                    double ph = w * (k - 0.5 * n_sc) * scs, cs = cos(ph), sn = sin(ph);
                    float *o = h + 2 * (((size_t)k * nu + u) * ns + s);
                    o[0] += (float)(re * cs - im * sn); o[1] += (float)(re * sn + im * cs);
                }
            }
}

size_t c38_cdl_sizeof(void) { return sizeof(C38Cdl); }
int c38_cdl_get_ray(const C38Cdl *c, int r, double o[13]) {
    if (r < 0 || r >= c->n_rays) return -1;
    const C38Ray *y = &c->ray[r];
    o[0] = y->tau_ns; o[1] = y->pw; o[2] = y->aod; o[3] = y->aoa; o[4] = y->zod; o[5] = y->zoa;
    o[6] = isfinite(y->kappa) ? y->kappa : -1.0;
    for (int q = 0; q < 4; q++) o[7 + q] = y->ph[q];
    o[11] = y->cluster; o[12] = y->los;
    return 0;
}

/* ---------------- 与 PathList 衔接 ---------------- */
int c38_known_model(const char *name) {
    if (!name || strlen(name) != 5 || name[3] != '-' || name[4] < 'a' || name[4] > 'e') return 0;
    return !strncmp(name, "tdl", 3) || !strncmp(name, "cdl", 3);
}

int c38_make_pathlist(const char *name, double ds, double fghz, uint64_t seed, PathList *out) {
    if (!c38_known_model(name) || !out) return -1;
    memset(out, 0, sizeof(*out));
    out->freq_ghz = fghz > 0 ? fghz : 3.5;
    out->tx_dbm = 30.0;
    out->tau0_ns = 200.0;
    const double base_db = -80.0;
    int mi = name[4] - 'a';
    Em3dRng g = { seed ? seed : 0x5EED1234ULL };
    double tot = 0;
    if (name[0] == 't') {
        double tau[24], pw[24]; int los[24];
        int n = c38_tdl_taps((C38TdlModel)mi, ds, NAN, tau, pw, los);
        for (int i = 0; i < n; i++) {
            double gr, gi;
            if (los[i]) { gr = 1.0; gi = 0.0; }
            else { em3d_rng_gauss2(&g, &gr, &gi); gr *= sqrt(0.5); gi *= sqrt(0.5); }
            double p = pw[i] * (gr * gr + gi * gi);
            PathRec *r = &out->p[i];
            r->delay_ns = out->tau0_ns + tau[i];
            r->amp_db = base_db + 10.0 * log10(p > 1e-30 ? p : 1e-30);
            r->phase_rad = los[i] ? 2.0 * C38_PI * em3d_rng_u01(&g) : atan2(gi, gr);
            r->aoa_az = (float)((2.0 * em3d_rng_u01(&g) - 1.0) * C38_PI);
            r->aod_az = (float)((2.0 * em3d_rng_u01(&g) - 1.0) * C38_PI);
            r->nref = los[i] ? 0 : 1;
            tot += pow(10.0, r->amp_db / 10.0);
        }
        out->n = n;
    } else {
        C38Cdl *c = (C38Cdl *)malloc(sizeof(C38Cdl));
        if (!c || c38_cdl_init(c, (C38CdlModel)mi, ds, NAN, out->freq_ghz, 0, 0, NULL, NULL, seed)) { free(c); return -1; }
        /* 单阵元下每簇射线相干叠加 -> 一个 PathRec, 角度取簇中心 */
        for (int n = 0; n < c->n_clusters; n++) {
            double re = 0, im = 0, aoa = 0, aod = 0, zoa = 90, zod = 90; int los = 0;
            for (int r = 0; r < c->n_rays; r++) {
                if (c->ray[r].cluster != n) continue;
                double a, b; c38_cdl_ray_coeff(c, r, 0, 0, 0, &a, &b);
                re += a; im += b;
                aoa = k_c38_cdl[mi].aoa[n]; aod = k_c38_cdl[mi].aod[n]; zoa = k_c38_cdl[mi].zoa[n]; zod = k_c38_cdl[mi].zod[n];
                los |= c->ray[r].los;
            }
            double p = re * re + im * im;
            PathRec *r = &out->p[n];
            r->delay_ns = out->tau0_ns + k_c38_cdl[mi].delay[n] * ds;
            r->amp_db = base_db + 10.0 * log10(p > 1e-30 ? p : 1e-30);
            r->phase_rad = atan2(im, re);
            r->aoa_az = (float)d2r(aoa); r->aod_az = (float)d2r(aod);
            r->aoa_el = (float)d2r(90.0 - zoa); r->aod_el = (float)d2r(90.0 - zod);
            r->nref = los ? 0 : 1;
            tot += pow(10.0, r->amp_db / 10.0);
        }
        out->n = c->n_clusters;
        free(c);
    }
    out->total_dbm = out->tx_dbm + 10.0 * log10(tot);
    return 0;
}
