#!/usr/bin/env python3
"""synth.py — 参考 RTL 的入门综合与时序流程 (P9): Yosys 综合映射到教学单元库 → 面积报告 → OpenSTA 在目标频率下做静态时序。
  python3 hw/synth.py [--out build/rtl] [--only cordic_nco,...]
每个模块的目标频率见 TARGETS (按结构选: 单比特/比较器类较高, 有宽乘法器的 LLR/FFT 较低)。
WNS < 0 (有违例) 或综合失败时退出码非 0。报告: <out>/synth_report.md
单元库 hw/lib/em3d_edu45.lib 是教学用简化库 (面积为 NanGate45 X1 量级, 延迟为线性近似), 结论只用于比较结构, 不是签核。"""
import argparse, re, subprocess, sys
from pathlib import Path

HW = Path(__file__).resolve().parent
LIB = HW / "lib" / "em3d_edu45.lib"
TARGETS = {  # 顶层: (源文件, 参数, 目标 MHz)
    "crc24a_serial": (["crc24a_serial.sv"], {}, 1000),
    "gold_scrambler": (["gold_scrambler.sv"], {}, 1000),
    "minsum_cnu": (["minsum_cnu.sv"], {}, 500),
    "cordic_nco": (["cordic_nco.sv"], {}, 400),   # 500 MHz 时输出级 (象限取反 + 舍入加法) 违例约 0.06 ns
    "llr_demod16": (["llr_demod16.sv"], {}, 200),
    "cic_decim": (["cic_decim.sv"], {}, 250),
    "fft_r2sdf": (["fft_r2sdf.sv"], {"N": 16}, 125),   # 综合用 N=16 (4 级): N=64 时 ABC 映射超过 5 分钟, 每级结构相同, 面积按级数线性外推
}


def run(cmd, log):
    r = subprocess.run(cmd, capture_output=True, text=True)
    log.write_text(r.stdout + r.stderr)
    return r.returncode, r.stdout + r.stderr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="build/rtl")
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    out = Path(a.out).resolve() / "synth"; out.mkdir(parents=True, exist_ok=True)
    rows = ["| 模块 | 目标频率 | 单元数 | 触发器 | 面积 (µm², 教学库) | 关键路径到达 (ns) | 最差 slack (ns) | 结论 |",
            "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    bad = []
    for top, (srcs, params, mhz) in TARGETS.items():
        if a.only and top not in a.only.split(","): continue
        period = 1000.0 / mhz
        net = out / f"{top}.v"
        chp = "".join(f"chparam -set {k} {v} {top}; " for k, v in params.items())
        ys = (f"read_verilog -sv -I{HW/'rtl'} " + " ".join(str(HW / 'rtl' / s) for s in srcs) + "; " + chp +
              f"synth -top {top} -flatten; dfflibmap -liberty {LIB}; abc -liberty {LIB} -D {int(period*1000)}; "
              f"opt_clean; rename -top {top}; stat -liberty {LIB}; write_verilog -noattr -noexpr {net}")
        ylog = out / f"{top}.yosys.log"
        rc, _ = run(["yosys", "-q", "-l", str(ylog), "-p", ys], out / f"{top}.yosys.out")
        txt = ylog.read_text() if ylog.exists() else ""
        if rc:
            rows.append(f"| {top} | {mhz} MHz | - | - | - | - | - | 综合失败 |"); bad.append(top); continue
        area = re.findall(r"Chip area[^:]*:\s*([\d.]+)", txt)
        cells = re.findall(r"(\d+)\s+(?:[\d.]+\s+)?cells\s*$", txt, re.M) or re.findall(r"Number of cells:\s+(\d+)", txt)
        nff = sum(int(n) for n in re.findall(r"^\s+(\d+)\s+(?:[\d.]+\s+)?DFFR?_X1\s*$", txt, re.M)) or \
              sum(int(n) for n in re.findall(r"DFFR?_X1\s+(\d+)", txt))
        tcl = out / f"{top}.sta.tcl"
        tcl.write_text("\n".join([
            f"read_liberty {LIB}", f"read_verilog {net}", f"link_design {top}",
            f"create_clock -name clk -period {period:.4f} [get_ports clk]",
            "set_input_delay 0 -clock clk [all_inputs]", "set_output_delay 0 -clock clk [all_outputs]",
            "set_input_transition 0.02 [all_inputs]", "set_load 0.005 [all_outputs]",
            "report_checks -path_delay max -digits 3", "report_wns -digits 3", "report_tns -digits 3", "exit", ""]))
        rc2, sta = run(["sta", "-no_splash", "-exit", str(tcl)], out / f"{top}.sta.log")
        wns = re.findall(r"^\s*(-?[\d.]+)\s+slack \((?:MET|VIOLATED)\)", sta, re.M)   # 最差路径的 slack
        arr = re.findall(r"^\s*(-?[\d.]+)\s+data arrival time", sta, re.M)
        w = float(wns[0]) if wns else float("nan")
        ok = rc2 == 0 and bool(wns) and w >= 0
        if not ok: bad.append(top)
        rows.append(f"| {top} | {mhz} MHz ({period:.2f} ns) | {cells[-1] if cells else '?'} | {nff} | {float(area[-1]) if area else float('nan'):.1f} | "
                    f"{arr[0] if arr else '?'} | {w:.3f} | {'无违例' if ok else '违例/失败'} |")
    rep = "# Yosys 面积与 OpenSTA 时序 (教学单元库 em3d_edu45)\n\n" + "\n".join(rows) + "\n"
    (out.parent / "synth_report.md").write_text(rep)
    print(rep)
    if bad:
        print("[synth] FAILED:", ", ".join(bad)); sys.exit(1)
    print("[synth] all modules meet their target frequency")


if __name__ == "__main__":
    main()
