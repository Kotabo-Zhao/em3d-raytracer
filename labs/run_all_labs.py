#!/usr/bin/env python3
"""一键运行全部 5 组 C11 物理层对照实验并导出 CSV + 论文级 PNG 图表"""
import csv
import os
import subprocess
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
CLI = ROOT / "build" / ("em3d_cli.exe" if os.name == "nt" else "em3d_cli")
OUT = Path(__file__).resolve().parent / "results"
OUT.mkdir(parents=True, exist_ok=True)


def run_csv(args, name):
    out_csv = OUT / f"{name}.csv"
    subprocess.run([str(CLI)] + args + ["--out", str(out_csv)], check=True)
    with out_csv.open(encoding="utf-8") as f:
        lines = [ln for ln in f if not ln.startswith("#")]
    return list(csv.DictReader(lines))


def main():
    print("[1/5] Running Lab 1: 3D Ray Tracing Probe (city)...")
    probe_rows = run_csv(["probe", "--scene", "city", "--freq", "3.5", "--rx", "115,95,1.5"], "lab01_city_probe")
    print(f"      Captured {len(probe_rows)} multipath components.")

    print("[2/5] Running Lab 2: Channel Estimation Ablation (TDL-C 300ns)...")
    ce_rows = run_csv(["ce-compare", "--ntb", "25"], "lab02_ce_compare")

    print("[3/5] Running Lab 3: Fused NE + IRC vs MRC (10dB Colored Interference)...")
    ne_rows = run_csv(["ne-color-demo", "--ntb", "25"], "lab03_ne_irc")

    print("[4/5] Running Lab 4: HARQ-CC vs HARQ-IR & Fixed-Point LDPC Quantization...")
    harq_rows = run_csv(["harq-compare", "--ntb", "30"], "lab04_harq")
    ldpc_rows = run_csv(["ldpc-quant", "--ntb", "30"], "lab04_ldpc_quant")

    print("[5/5] Running Lab 5: 2x2 MIMO Detection (ZF vs MMSE vs PDS-MIMO RML)...")
    mimo_rows = run_csv(["mimo-compare", "--ntb", "25"], "lab05_mimo")

    # Generate clean 2x2 summary figure
    fig, axes = plt.subplots(2, 2, figsize=(11, 8), dpi=140)
    ax = axes[0, 0]
    snrs = [float(r["snr_db"]) for r in ce_rows]
    ax.plot(snrs, [float(r["ls_mse_db"]) for r in ce_rows], "o--", label="LS-Linear (Cross-PRB)")
    ax.plot(snrs, [float(r["dft_mse_db"]) for r in ce_rows], "s-", label="DFT-Denoised (CP Window)")
    ax.plot(snrs, [float(r["lmmse_mse_db"]) for r in ce_rows], "^-", label="LMMSE Wiener")
    ax.set_title("Lab 2: CE NMSE on 3GPP TDL-C 300ns")
    ax.set_xlabel("SNR (dB)"); ax.set_ylabel("CE NMSE (dB)"); ax.grid(True, alpha=0.3); ax.legend()

    ax = axes[0, 1]
    snrs = [float(r["snr_db"]) for r in ne_rows]
    ax.plot(snrs, [float(r["mrc_bler"]) for r in ne_rows], "o--", label="MRC (No Whitening)")
    ax.plot(snrs, [float(r["fused_irc_bler"]) for r in ne_rows], "s-", label="Fused NE + IRC")
    ax.plot(snrs, [float(r["ideal_irc_bler"]) for r in ne_rows], "^:", label="Ideal IRC")
    ax.set_title("Lab 3: Colored Interference (INR=10dB, 2Rx)")
    ax.set_xlabel("SNR (dB)"); ax.set_ylabel("BLER"); ax.grid(True, alpha=0.3); ax.legend()

    ax = axes[1, 0]
    snrs = [float(r["snr_db"]) for r in harq_rows]
    ax.plot(snrs, [float(r["no_harq_tput"]) for r in harq_rows], "o--", label="1-Tx (No HARQ)")
    ax.plot(snrs, [float(r["cc_tput"]) for r in harq_rows], "s-", label="HARQ-CC (rv 0,0,0,0)")
    ax.plot(snrs, [float(r["ir_tput"]) for r in harq_rows], "^-", label="HARQ-IR (rv 0,2,3,1)")
    ax.set_title("Lab 4A: Effective Throughput (HARQ-CC vs IR)")
    ax.set_xlabel("SNR (dB)"); ax.set_ylabel("Throughput (Mbps)"); ax.grid(True, alpha=0.3); ax.legend()

    ax = axes[1, 1]
    snrs = [float(r["snr_db"]) for r in ldpc_rows]
    ax.plot(snrs, [float(r["float_bler"]) for r in ldpc_rows], "o-", label="Float32 OMS")
    ax.plot(snrs, [float(r["q8_bler"]) for r in ldpc_rows], "s--", label="Q8.3 (8-bit LLR)")
    ax.plot(snrs, [float(r["q6_bler"]) for r in ldpc_rows], "^-.", label="Q6.2 (6-bit LLR)")
    ax.plot(snrs, [float(r["q4_bler"]) for r in ldpc_rows], "d:", label="Q4.1 (4-bit LLR)")
    ax.set_title("Lab 4B: Fixed-Point LDPC Implementation Loss")
    ax.set_xlabel("SNR (dB)"); ax.set_ylabel("BLER"); ax.grid(True, alpha=0.3); ax.legend()

    plt.tight_layout()
    fig.savefig(OUT / "phy_labs_summary.png")
    print(f"Saved summary chart -> {OUT / 'phy_labs_summary.png'}")


if __name__ == "__main__":
    main()
