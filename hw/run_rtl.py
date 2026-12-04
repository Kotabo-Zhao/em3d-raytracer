#!/usr/bin/env python3
"""run_rtl.py — 参考 RTL 验证流程 (P9): 导出向量 → Icarus + cocotb 逐比特对比 → 功能覆盖率报告。
  python3 hw/run_rtl.py [--cli build/em3d_cli] [--out build/rtl] [--only fft_r2sdf,...]
退出码非 0 = 有模块不一致或覆盖率不完整。报告: <out>/coverage_report.md"""
import argparse, json, os, subprocess, sys
from pathlib import Path

HW = Path(__file__).resolve().parent
MODULES = [  # (顶层, 源文件, 导出模块, 向量条数, 参数)
    ("crc24a_serial", ["crc24a_serial.sv"], "crc", 1024, {}),
    ("gold_scrambler", ["gold_scrambler.sv"], "scrambler", 1024, {}),
    ("minsum_cnu", ["minsum_cnu.sv"], "cnu", 512, {}),
    ("cordic_nco", ["cordic_nco.sv"], "cordic", 512, {}),
    ("llr_demod16", ["llr_demod16.sv"], "llr", 512, {}),
    ("cic_decim", ["cic_decim.sv"], "cic", 1024, {}),
    ("fft_r2sdf", ["fft_r2sdf.sv"], "fft", 64, {"N": 64}),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cli", default="build/em3d_cli")
    ap.add_argument("--out", default="build/rtl")
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    out = Path(a.out).resolve(); vec = out / "vec"; cov = out / "cov"
    vec.mkdir(parents=True, exist_ok=True); cov.mkdir(parents=True, exist_ok=True)
    sel = [m for m in MODULES if not a.only or m[0] in a.only.split(",")]
    for top, _, mod, n, _ in sel:
        subprocess.run([a.cli, "fx-vectors", "--dir", str(vec), "--module", mod, "--n", str(n), "--out", str(out / f"vec_{mod}.csv")],
                       check=True, stdout=subprocess.DEVNULL)
    os.environ["EM3D_VEC_DIR"] = str(vec); os.environ["EM3D_COV_DIR"] = str(cov)
    from cocotb_tools.runner import get_runner
    sim = get_runner("icarus")
    fails = []
    for top, srcs, mod, n, params in sel:
        bd = out / "sim" / top
        sim.build(sources=[HW / "rtl" / s for s in srcs], hdl_toplevel=top, build_dir=bd, parameters=params,
                  includes=[HW / "rtl"], always=True, build_args=["-Wno-portbind"] if False else [])
        res = sim.test(hdl_toplevel=top, test_module="test_rtl", testcase=f"test_{top}", test_dir=HW / "tb", build_dir=bd,
                       extra_env={"EM3D_VEC_DIR": str(vec), "EM3D_COV_DIR": str(cov)})
        xml = Path(res).read_text() if res and Path(res).exists() else ""
        if "<failure" in xml or "<error" in xml or not (cov / f"{top}.json").exists():
            fails.append(top)
    rows = ["| 模块 | 向量 | 不一致 | 覆盖 bin | 覆盖率 | 未命中 |", "| --- | --- | --- | --- | --- | --- |"]
    for top, *_ in sel:
        p = cov / f"{top}.json"
        if not p.exists():
            rows.append(f"| {top} | - | - | - | - | (测试未跑完) |"); continue
        c = json.loads(p.read_text())
        miss = ", ".join(k for k, v in c["bins"].items() if not v) or "-"
        rows.append(f"| {top} | {c['vectors']} | {c['mismatches']} | {c['covered']}/{c['total']} | {c['pct']:.0f}% | {miss} |")
    rep = "# RTL 功能覆盖率与逐比特对比\n\n" + "\n".join(rows) + "\n"
    (out / "coverage_report.md").write_text(rep)
    print(rep)
    if fails:
        print("[run_rtl] FAILED:", ", ".join(fails)); sys.exit(1)
    print(f"[run_rtl] {len(sel)} modules bit-exact vs em3d vectors, coverage complete")


if __name__ == "__main__":
    main()
