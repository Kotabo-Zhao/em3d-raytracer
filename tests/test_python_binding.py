#!/usr/bin/env python3
"""test_python_binding.py — tools/em3d.py (ctypes 绑定) 的回归测试; 用法: make test-py"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import em3d  # noqa: E402

passed = failed = 0


def check(name, cond):
    global passed, failed
    if cond:
        passed += 1
        print(f"  [PASS] {name}")
    else:
        failed += 1
        print(f"  [FAIL] {name}")


print("=== test_python_binding ===")
check("git hash available", len(em3d.git_hash()) > 0)
names = em3d.fields()
check("field list matches config schema", "seed" in names and "ce_mode" in names and len(names) == len(set(names)))

cfg = em3d.Cfg(mcs=9, n_prb=6, ce_mode="dft", seed=2**64 - 1, ldpc_max_iter=10)
d = cfg.to_dict()
check("set by name: enum, int, uint64 seed", d["ce_mode"] == "dft" and d["mcs"] == 9 and d["seed"] == 2**64 - 1)
try:
    em3d.Cfg(mcs=99)
    check("out-of-range value rejected", False)
except ValueError:
    check("out-of-range value rejected", True)
check("to_dict/from_dict round trip keeps hash", em3d.Cfg.from_dict(d).hash() == cfg.hash())

# 与 CLI 共用同一张字段表: 绑定看到的默认配置必须与 `em3d_cli config-schema` 完全一致
cli = ROOT / "build" / "em3d_cli"
if cli.exists():
    schema = json.loads(subprocess.run([str(cli), "config-schema"], capture_output=True, text=True, check=True).stdout)
    check("defaults identical to `em3d_cli config-schema`", schema == em3d.Cfg().to_dict())

ch = em3d.channel("tdl_c", seed=42)
cfg = em3d.Cfg(mcs=9, n_prb=6, snr_db=4.0, ldpc_max_iter=8)
r1 = em3d.run(cfg, ch, n_tb=12)
r2 = em3d.run(cfg, ch, n_tb=12)
check("nr_run_avg deterministic through the binding", r1 == r2)
check("result has counts and Wilson CI", r1["n_tb_run"] == 12 and r1["bler_ci_lo"] <= r1["bler"] <= r1["bler_ci_hi"])
lo, hi = em3d.wilson(r1["n_tb_err"], r1["n_tb_run"])
check("wilson() matches CI stored in result", abs(lo - r1["bler_ci_lo"]) < 1e-15 and abs(hi - r1["bler_ci_hi"]) < 1e-15)
ru = em3d.run(cfg, ch, n_tb=3, min_err=10**6, max_tb=12)
check("stop rule run covers the same TBs as nr_run_avg", ru["n_tb_run"] == 12 and ru["n_tb_err"] == r1["n_tb_err"])

cfg = em3d.Cfg(mcs=9, n_prb=6, n_rx=2, snr_db=20.0)
p = em3d.probe(cfg, ch)
res = p.pop("_result")
check("probe returns the 7 registered probes",
      sorted(p) == ["ce.h_est", "ce.h_true", "eq.s_hat", "eq.x_tx", "llr.descr", "llr.raw", "llr.tx_bits"])
check("probe arrays have documented shapes/dtypes",
      p["ce.h_est"].shape == (72, 2, 1) and p["ce.h_est"].dtype == np.complex64
      and p["eq.s_hat"].shape == (72 * 11, 1) and p["llr.raw"].dtype == np.float32
      and p["llr.tx_bits"].dtype == np.uint8 and p["llr.raw"].shape == p["llr.tx_bits"].shape)
nmse = 10 * np.log10(np.sum(np.abs(p["ce.h_est"] - p["ce.h_true"]) ** 2) / np.sum(np.abs(p["ce.h_true"]) ** 2))
check("NMSE from probes equals result ce_mse_db", abs(nmse - res["ce_mse_db"]) < 0.01)
raw_ber = np.mean((p["llr.descr"] < 0) != (p["llr.tx_bits"] == 1))
check("LLR sign convention: raw BER small at 20 dB", raw_ber < 0.05)
evm = 100 * np.sqrt(np.mean(np.abs(p["eq.s_hat"] - p["eq.x_tx"]) ** 2) / np.mean(np.abs(p["eq.x_tx"]) ** 2))
check("EVM from probes close to result evm_pct", abs(evm - res["evm_pct"]) < 0.25 * res["evm_pct"] + 0.5)

print(f"[test_python_binding] {passed} passed, {failed} failed")
sys.exit(1 if failed else 0)
