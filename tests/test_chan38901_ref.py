#!/usr/bin/env python3
"""test_chan38901_ref.py — P2 TR 38.901 模型与独立 Python 参考实现对比

参考实现只按 TR 38.901 条款文字从零写成 (Table 7.4.1-1 / 7.4.2-1 / 7.4.3-1/2, Table 7.3-1, 公式 7.5-22/7.5-29),
TDL/CDL 表直接读 tools/data/tr38901/*.json。验收口径: 经验模型与参考实现差 < 0.01 dB。
注: 方案的“对 Sionna / 实测数据标定”在 CI 中不可用, 用独立参考实现 + 条款不变量替代。
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import em3d  # noqa: E402

passed = failed = 0
C = 299792458.0


def check(name, cond):
    global passed, failed
    passed += bool(cond)
    failed += not cond
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}")


lg = math.log10


def ref_pl(sc, fc, hbs, hut, d2d, los, h=5.0, W=20.0):
    d3d = math.hypot(d2d, hbs - hut)
    if sc in ("uma", "umi"):
        dbp = 4 * (hbs - 1) * (hut - 1) * fc * 1e9 / C
        if sc == "uma":
            pl1 = 28.0 + 22 * lg(d3d) + 20 * lg(fc)
            pl2 = 28.0 + 40 * lg(d3d) + 20 * lg(fc) - 9 * lg(dbp ** 2 + (hbs - hut) ** 2)
            nl = 13.54 + 39.08 * lg(d3d) + 20 * lg(fc) - 0.6 * (hut - 1.5)
        else:
            pl1 = 32.4 + 21 * lg(d3d) + 20 * lg(fc)
            pl2 = 32.4 + 40 * lg(d3d) + 20 * lg(fc) - 9.5 * lg(dbp ** 2 + (hbs - hut) ** 2)
            nl = 35.3 * lg(d3d) + 22.4 + 21.3 * lg(fc) - 0.3 * (hut - 1.5)
        pll = pl1 if d2d <= dbp else pl2
    elif sc == "rma":
        dbp = 2 * math.pi * hbs * hut * fc * 1e9 / C

        def pl1f(d):
            return (20 * lg(40 * math.pi * d * fc / 3) + min(0.03 * h ** 1.72, 10) * lg(d)
                    - min(0.044 * h ** 1.72, 14.77) + 0.002 * lg(h) * d)
        pll = pl1f(d3d) if d2d <= dbp else pl1f(math.hypot(dbp, hbs - hut)) + 40 * lg(d3d / math.hypot(dbp, hbs - hut))
        nl = (161.04 - 7.1 * lg(W) + 7.5 * lg(h) - (24.37 - 3.7 * (h / hbs) ** 2) * lg(hbs)
              + (43.42 - 3.1 * lg(hbs)) * (lg(d3d) - 3) + 20 * lg(fc) - (3.2 * (lg(11.75 * hut)) ** 2 - 4.97))
    else:
        pll = 32.4 + 17.3 * lg(d3d) + 20 * lg(fc)
        nl = 38.3 * lg(d3d) + 17.30 + 24.9 * lg(fc)
    return pll if los else max(pll, nl)


def ref_plos(sc, d, hut):
    if sc == "rma":
        return 1.0 if d <= 10 else math.exp(-(d - 10) / 1000)
    if sc == "umi":
        return 1.0 if d <= 18 else 18 / d + math.exp(-d / 36) * (1 - 18 / d)
    if sc == "uma":
        if d <= 18:
            return 1.0
        cp = 0 if hut <= 13 else ((hut - 13) / 10) ** 1.5
        return (18 / d + math.exp(-d / 63) * (1 - 18 / d)) * (1 + cp * 5 / 4 * (d / 100) ** 3 * math.exp(-d / 150))
    if sc == "inh_mixed":
        return 1.0 if d <= 1.2 else (math.exp(-(d - 1.2) / 4.7) if d < 6.5 else math.exp(-(d - 6.5) / 32.6) * 0.32)
    return 1.0 if d <= 5 else (math.exp(-(d - 5) / 70.8) if d <= 49 else math.exp(-(d - 49) / 211.7) * 0.54)


print("=== test_chan38901_ref (independent Python reference) ===")
heights = {"uma": (25, 1.5), "umi": (10, 1.5), "rma": (35, 1.5), "inh_mixed": (3, 1), "inh_open": (3, 1)}
freqs = {"uma": (0.9, 3.5, 6.0), "umi": (3.5, 28.0, 39.0), "rma": (0.7, 2.0, 3.5), "inh_mixed": (3.5, 28.0, 60.0), "inh_open": (2.4, 5.0, 28.0)}
worst, npts = 0.0, 0
for sc, (hb, hu) in heights.items():
    for fc in freqs[sc]:
        link = em3d.c38_link(sc, fc)
        dmax = 150 if sc.startswith("inh") else 5000
        for d in np.geomspace(10 if not sc.startswith("inh") else 1.5, dmax, 12):
            for los in (1, 0):
                worst = max(worst, abs(em3d.pathloss_db(sc, link, d, los) - ref_pl(sc, fc, hb, hu, d, los)))
                npts += 1
check(f"pathloss: {npts} points (5 scenarios x 3 f_c x 12 d x LOS/NLOS) within 0.01 dB (max {worst:.2e})", worst < 0.01)
worst = 0.0
for hb, hu in ((25, 22.0), (25, 17.0)):
    link = em3d.c38_link("uma", 3.5, h_ut=hu)
    for d in (50, 120, 400):
        worst = max(worst, abs(em3d.pathloss_db("uma", link, d, 0) - ref_pl("uma", 3.5, hb, hu, d, 0)))
check("pathloss: UMa with high-rise UE heights (17/22 m) within 0.01 dB", worst < 0.01)
worst = 0.0
for sc in heights:
    for d in np.linspace(0.5, 3000 if not sc.startswith("inh") else 150, 97):
        for hu in (1.5, 18.0):
            worst = max(worst, abs(em3d.los_prob(sc, d, hu) - ref_plos(sc, d, hu)))
check(f"LOS probability: 5 scenarios x 97 d x 2 h_UT match Table 7.4.2-1 (max {worst:.1e})", worst < 1e-12)
ok = True
for fc in (0.7, 3.5, 28.0):
    for din in (0, 7.5, 25):
        Lg, Li, Lc = 2 + 0.2 * fc, 23 + 0.3 * fc, 5 + 4 * fc
        low = 5 - 10 * lg(0.3 * 10 ** (-Lg / 10) + 0.7 * 10 ** (-Lc / 10)) + 0.5 * din
        high = 5 - 10 * lg(0.7 * 10 ** (-Li / 10) + 0.3 * 10 ** (-Lc / 10)) + 0.5 * din
        ok = ok and abs(em3d.o2i_loss_db("low", fc, din)[0] - low) < 0.01 and abs(em3d.o2i_loss_db("high", fc, din)[0] - high) < 0.01
check("O2I: low/high-loss building model (3 f_c x 3 indoor distances) within 0.01 dB", ok)

ok = True
for m in "ABCDE":
    t = json.loads((ROOT / f"tools/data/tr38901/TDL-{m}.json").read_text())
    tau, p, los = em3d.tdl_taps(m, 250.0)
    pr = 10 ** (np.array(t["powers"]) / 10)
    pr /= pr.sum()
    ok = ok and np.allclose(tau, np.array(t["delays"]) * 250.0) and np.allclose(p, pr, rtol=1e-12) and los[0] == bool(t["los"])
check("TDL-A..E: taps = Table 7.7.2-1..5 x DS, normalized power", ok)


def field(arr, e, th, ph):
    p = e % arr.n_pol
    zeta = math.radians(arr.slant_deg if p == 0 else arr.slant_deg - 90)
    g = 1.0
    if arr.pattern:
        phl = (ph - arr.bearing_deg + 180) % 360 - 180
        a = 8 - min(-(-min(12 * ((th - 90) / 65) ** 2, 30) - min(12 * (phl / 65) ** 2, 30)), 30)
        g = 10 ** (a / 20)
    return g * math.cos(zeta), g * math.sin(zeta)


def pos(arr, e):
    idx = e // arr.n_pol
    m, n = divmod(idx, arr.cols)
    b = math.radians(arr.bearing_deg)
    y, z = n * arr.d_h, m * arr.d_v
    return np.array([-y * math.sin(b), y * math.cos(b), z])


def rhat(zen, az):
    t, p = math.radians(zen), math.radians(az)
    return np.array([math.sin(t) * math.cos(p), math.sin(t) * math.sin(p), math.cos(t)])


def ref_cdl_cfr(rays, tx, rx, fc, v_mps, v_az, t, nsc, scs):
    lam = C / (fc * 1e9)
    v = v_mps * np.array([math.cos(math.radians(v_az)), math.sin(math.radians(v_az)), 0])
    nu, ns = rx.rows * rx.cols * rx.n_pol, tx.rows * tx.cols * tx.n_pol
    H = np.zeros((nsc, nu, ns), dtype=complex)
    f = (np.arange(nsc) - nsc / 2) * scs
    for r in rays:
        tau, pw, aod, aoa, zod, zoa, kap, p0, p1, p2, p3, _, los = r
        rr, rt = rhat(zoa, aoa), rhat(zod, aod)
        for u in range(nu):
            frt, frp = field(rx, u, zoa, aoa)
            for s in range(ns):
                ftt, ftp = field(tx, s, zod, aod)
                if los:
                    c = (frt * ftt - frp * ftp) * np.exp(1j * p0)
                else:
                    ik = 1 / math.sqrt(kap)
                    M = np.array([[np.exp(1j * p0), ik * np.exp(1j * p1)], [ik * np.exp(1j * p2), np.exp(1j * p3)]])
                    c = np.array([frt, frp]) @ M @ np.array([ftt, ftp])
                ph = 2 * math.pi * (rr @ pos(rx, u) + rt @ pos(tx, s)) + 2 * math.pi * (rr @ v) * t / lam
                H[:, u, s] += math.sqrt(pw) * c * np.exp(1j * ph) * np.exp(-2j * math.pi * f * tau * 1e-9)
    return H


tx = em3d.C38Array(rows=2, cols=2, n_pol=2, d_v=0.5, d_h=0.5, slant_deg=45, pattern=1, bearing_deg=0)
rx = em3d.C38Array(rows=1, cols=2, n_pol=1, d_v=0.5, d_h=0.5, slant_deg=0, pattern=0, bearing_deg=180)
ok, worst = True, 0.0
for m, ds, v, seed in (("A", 100, 3, 1), ("B", 300, 30, 2), ("C", 300, 120, 3), ("D", 30, 60, 4), ("E", 100, 3, 5)):
    cdl = em3d.Cdl(m, ds, 3.5, v_kmh=v, v_az_deg=30, tx=tx, rx=rx, seed=seed)
    rays = cdl.rays()
    rays[:, 6] = np.where(rays[:, 6] < 0, np.inf, rays[:, 6])
    h = cdl.cfr(0.7e-3, 24, 30e3, 2, 8)
    hr = ref_cdl_cfr(rays, tx, rx, 3.5, v / 3.6, 30, 0.7e-3, 24, 30e3)
    worst = max(worst, float(np.max(np.abs(h - hr)) / np.sqrt(np.mean(np.abs(hr) ** 2))))
    t = json.loads((ROOT / f"tools/data/tr38901/CDL-{m}.json").read_text())
    pr = 10 ** (np.array(t["powers"]) / 10)
    pr /= pr.sum()
    cl = rays[:, 11].astype(int)
    if t["los"]:
        cl = np.where(rays[:, 12] > 0, 0, cl)
    ok = ok and np.allclose(np.bincount(cl, weights=rays[:, 1]), pr, rtol=1e-10)
check("CDL-A..E: cluster powers = Table 7.7.1-1..5 (rays sum to cluster power)", ok)
check(f"CDL-A..E: 2x8 X-pol UPA (Table 7.3-1 pattern) CFR with Doppler matches eq. 7.5-22/7.5-29 (rel. err {worst:.1e})", worst < 1e-5)
print(f"[test_chan38901_ref] {passed} passed, {failed} failed")
sys.exit(1 if failed else 0)
