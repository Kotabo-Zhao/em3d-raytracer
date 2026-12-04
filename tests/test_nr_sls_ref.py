#!/usr/bin/env python3
"""test_nr_sls_ref.py — P6 系统级与独立 numpy 实现对比

- 六边形站点与 wrap-around: numpy 重新生成 19 站坐标和 7 个平移副本, 逐 UE-站最近距离与 C 一致
- 耦合增益: numpy 按 TR 38.901 表 7.4.1-1 (UMa LOS/NLOS, 断点距离 h_E = 1 m) 和 3D 扇区方向图重算,
  用 C 抽出的 LOS / 阴影 / O2I 随机量, 逐链路与 C 一致 (1e-9 dB); 由此重算 RSRP 关联与几何 SINR
- 随机量统计: LOS 比例与 P_LOS 平均值相符 (二项分布 4σ); 阴影标准差 LOS 4 / NLOS 6 dB; O2I 均值与公式相符
- EESM: numpy 按定义计算与 C 一致
- 汇总: 分位数 / 5% 边缘吞吐 / 小区平均吞吐 / Jain 与 numpy 从每 UE 数组重算一致
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import em3d  # noqa: E402

passed = failed = 0


def check(name, cond):
    global passed, failed
    passed += bool(cond)
    failed += not cond
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}")


def sites(R, D):
    pts = []
    for ring in range(R + 1):
        for q in range(-R, R + 1):
            for r in range(-R, R + 1):
                if max(abs(q), abs(r), abs(q + r)) == ring:
                    pts.append((D * (q + 0.5 * r), D * (math.sqrt(3) / 2 * r)))
    return np.array(pts)


def shifts(R, D):
    i, j = (2, 1) if R == 1 else (3, 2)
    b = np.array([D * (i + 0.5 * j), D * math.sqrt(3) / 2 * j])
    out = [np.zeros(2)]
    for k in range(6):
        a = k * math.pi / 3
        out.append(np.array([b[0] * math.cos(a) - b[1] * math.sin(a), b[0] * math.sin(a) + b[1] * math.cos(a)]))
    return np.array(out)


def uma_pl(d2d, h_bs, h_ut, fc, los):
    d3d = np.sqrt(d2d ** 2 + (h_bs - h_ut) ** 2)
    dbp = 4 * (h_bs - 1.0) * (h_ut - 1.0) * fc * 1e9 / 299792458.0
    pl1 = 28.0 + 22 * np.log10(d3d) + 20 * np.log10(fc)
    pl2 = 28.0 + 40 * np.log10(d3d) + 20 * np.log10(fc) - 9 * np.log10(dbp ** 2 + (h_bs - h_ut) ** 2)
    pl_los = np.where(d2d <= dbp, pl1, pl2)
    pl_nlos = np.maximum(pl_los, 13.54 + 39.08 * np.log10(d3d) + 20 * np.log10(fc) - 0.6 * (h_ut - 1.5))
    return np.where(los == 1, pl_los, pl_nlos)


def antenna(c, th, ph):
    ph = (ph + 180.0) % 360.0 - 180.0
    ah = -np.minimum(12 * (ph / c.hpbw_h_deg) ** 2, c.am_db)
    av = -np.minimum(12 * ((th - 90 - c.tilt_deg) / c.hpbw_v_deg) ** 2, c.sla_v_db)
    return c.g_max_dbi - np.minimum(-(ah + av), c.am_db)


print("=== test_nr_sls_ref ===")
cfg = em3d.sls_cfg()
d = em3d.sls_drop(cfg)
S = sites(2, cfg.isd_m)
check("sites: numpy hex lattice (19) == C site coordinates", np.allclose(S, d["site_xy"], atol=1e-9))

ue = d["ue_xy"]
best = np.full((d["n_ue"], 19), np.inf)
vec = np.zeros((d["n_ue"], 19, 2))
for sh in shifts(2, cfg.isd_m):
    v = ue[:, None, :] - (S[None, :, :] + sh[None, None, :])
    dist = np.hypot(v[..., 0], v[..., 1])
    m = dist < best
    best = np.where(m, dist, best)
    vec = np.where(m[..., None], v, vec)
d2d = np.maximum(best, 10.0)
check("wrap: numpy nearest-image distance == C for all 570 x 19 UE-site pairs", np.allclose(d2d, d["d2d_m"], atol=1e-9))

pl = uma_pl(d2d, cfg.h_bs, cfg.h_ut, cfg.fc_ghz, d["los"])
th = 90.0 + np.degrees(np.arctan2(cfg.h_bs - cfg.h_ut, d2d))
az = np.degrees(np.arctan2(vec[..., 1], vec[..., 0]))
gain = np.zeros((d["n_ue"], 57))
for k in range(3):
    g = antenna(cfg, th, az - (30.0 + 120.0 * k)) - pl - d["sf_db"] - d["o2i_db"][:, None]
    gain[:, k::3] = g
check("coupling gain: numpy 38.901 UMa PL + 3D sector pattern == C (max |Δ| < 1e-9 dB)", np.max(np.abs(gain - d["gain_db"])) < 1e-9)
check("association: numpy argmax RSRP == C serving cell for every UE", np.array_equal(np.argmax(gain, axis=1), d["serving"]))
n_dbm = -174 + 10 * math.log10(cfg.n_prb * 12 * cfg.scs_khz * 1e3) + cfg.nf_db
p = 10 ** ((cfg.p_tx_dbm + gain) / 10)
s = p[np.arange(d["n_ue"]), d["serving"]]
sinr = 10 * np.log10(s / (p.sum(axis=1) - s + 10 ** (n_dbm / 10)))
check("geometry SINR: numpy S/(I+N) == C (1e-9 dB)", np.max(np.abs(sinr - d["geo_sinr_db"])) < 1e-9)
check("percentiles: numpy np.percentile (linear) == C p5/p50/p95",
      all(abs(np.percentile(sinr, q) - d[k]) < 1e-9 for q, k in ((5, "sinr_p5"), (50, "sinr_p50"), (95, "sinr_p95"))))

# 随机量统计 (多次撒点合并)
los_all, plos_all, sf_l, sf_n, o2i, n_in = [], [], [], [], [], 0
for seed in range(4):
    dd = em3d.sls_drop(seed=1000 + seed)
    din_free = dd["ue_indoor"] == 0   # 室外 UE: d_out = d2d
    dist = dd["d2d_m"][din_free]
    los_all.append(dd["los"][din_free].ravel())
    pr = np.where(dist <= 18, 1.0, 18 / dist + np.exp(-dist / 63) * (1 - 18 / dist))
    plos_all.append(pr.ravel())
    sf_l.append(dd["sf_db"][dd["los"] == 1]); sf_n.append(dd["sf_db"][dd["los"] == 0])
    o2i.append(dd["o2i_db"][dd["ue_indoor"] == 1]); n_in += int(dd["ue_indoor"].sum())
L, P = np.concatenate(los_all), np.concatenate(plos_all)
sig = math.sqrt(np.sum(P * (1 - P)))
check(f"LOS: outdoor LOS count {int(L.sum())} vs Σ P_LOS {P.sum():.1f} within 4σ ({sig:.1f})", abs(L.sum() - P.sum()) < 4 * sig)
sl, sn = np.concatenate(sf_l), np.concatenate(sf_n)
check(f"shadow: std LOS {sl.std():.2f} ≈ 4, NLOS {sn.std():.2f} ≈ 6 dB (±0.4), means ≈ 0", abs(sl.std() - 4) < 0.4 and abs(sn.std() - 6) < 0.4 and abs(sl.mean()) < 0.5 and abs(sn.mean()) < 0.3)
f = cfg.fc_ghz
pl_tw = 5 - 10 * math.log10(0.3 * 10 ** (-(2 + 0.2 * f) / 10) + 0.7 * 10 ** (-(5 + 4 * f) / 10))
o = np.concatenate(o2i)
check(f"O2I: indoor mean {o.mean():.2f} dB ≈ PL_tw {pl_tw:.2f} + 0.5·E[d_in] (25/3 m) ±0.5, std ≈ √(4.4² + (0.5·25)²/18)",
      abs(o.mean() - (pl_tw + 0.5 * 25 / 3)) < 0.5 and abs(o.std() - math.sqrt(4.4 ** 2 + 0.25 * 625 / 18)) < 0.6)

x = np.array([1.0, 6.0, 12.0, 18.0, 25.0])
for beta in (1.7, 7.0, 25.0):
    g = 10 ** (x / 10)
    ref = 10 * math.log10(-beta * math.log(np.mean(np.exp(-g / beta))))
    check(f"EESM beta={beta}: numpy definition == C ({ref:.4f} dB)", abs(em3d.sls_eesm_db(x, beta) - ref) < 1e-9)

r = em3d.sls_run(n_rings=1, ue_per_cell=5, n_tti=150)
t = r["thr_mbps"]
check("summary: cell throughput = Σ UE / n_cell; 5% / 50% = numpy percentiles; Jain = (Σx)²/(nΣx²)",
      abs(r["cell_thr_mbps"] - t.sum() / r["n_cell"]) < 1e-9 and abs(r["thr_p5_mbps"] - np.percentile(t, 5)) < 1e-9 and
      abs(r["thr_p50_mbps"] - np.percentile(t, 50)) < 1e-9 and abs(r["jain"] - t.sum() ** 2 / (len(t) * (t ** 2).sum())) < 1e-12)
check("summary: spectral efficiency = throughput / (52·12·30 kHz)", abs(r["se_cell"] - r["cell_thr_mbps"] * 1e6 / (52 * 12 * 30e3)) < 1e-9)
tab, best_t = em3d.sls_tilt_sweep(em3d.sls_cfg(), 4, 16, 4, "geo")
check("tilt sweep binding: 4 points, best = argmax 5% SINR", tab.shape == (4, 3) and best_t == tab[np.argmax(tab[:, 1]), 0])

print(f"[test_nr_sls_ref] {passed} passed, {failed} failed")
sys.exit(1 if failed else 0)
