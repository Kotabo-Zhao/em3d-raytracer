#!/usr/bin/env python3
"""em3d-phy-lab 跨平台 Web 工作台后端服务 (零第三方依赖, 直接调用原生 C11 build/em3d_cli)"""
import http.server
import json
import os
import subprocess
import urllib.parse
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WEB_DIR = Path(__file__).resolve().parent
CLI_BIN = ROOT / "build" / ("em3d_cli.exe" if os.name == "nt" else "em3d_cli")


def run_cli(args):
    if not CLI_BIN.exists():
        return {"error": f"未找到 {CLI_BIN.name}，请先在项目根目录运行 `make all` 编译核心引擎。"}
    proc = subprocess.run([str(CLI_BIN)] + args, capture_output=True, text=True, timeout=60)
    if proc.returncode != 0:
        return {"error": proc.stderr or proc.stdout or "CLI execution failed"}
    return {"ok": True, "stdout": proc.stdout}


def parse_csv_text(text):
    meta = {}
    lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
    data_lines = []
    for ln in lines:
        if ln.startswith("#"):
            for tok in ln[1:].split():
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    meta[k] = v
        else:
            data_lines.append(ln)
    if not data_lines:
        return {"meta": meta, "headers": [], "rows": []}
    headers = data_lines[0].split(",")
    rows = []
    for ln in data_lines[1:]:
        vals = ln.split(",")
        row = {}
        for h, v in zip(headers, vals):
            try:
                row[h] = float(v)
            except ValueError:
                row[h] = v
        rows.append(row)
    return {"meta": meta, "headers": headers, "rows": rows}


class WorkbenchHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(WEB_DIR), **kwargs)

    def send_json(self, obj, code=200):
        raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        qs = urllib.parse.parse_qs(parsed.query)

        if parsed.path == "/api/health":
            self.send_json({"ok": True, "cli_ready": CLI_BIN.exists()})
            return

        if parsed.path == "/api/probe":
            scene = qs.get("scene", ["city"])[0]
            freq = qs.get("freq", ["3.5"])[0]
            rx = qs.get("rx", ["115,95,1.5"])[0]
            r = run_cli(["probe", "--scene", scene, "--freq", freq, "--rx", rx])
            if "error" in r:
                self.send_json(r, 500)
                return
            self.send_json({"ok": True, **parse_csv_text(r["stdout"])})
            return

        if parsed.path == "/api/nr-sweep":
            args = ["nr-sweep"]
            for k in ["chan", "mcs", "prb", "ce", "ne", "eq", "nrx", "nlay", "mrc", "harq", "retx", "qbits", "inr", "snr", "ntb"]:
                if k in qs:
                    args += [f"--{k}", qs[k][0]]
            r = run_cli(args)
            if "error" in r:
                self.send_json(r, 500)
                return
            self.send_json({"ok": True, **parse_csv_text(r["stdout"])})
            return

        if parsed.path.startswith("/api/exp/"):
            exp = parsed.path.split("/api/exp/", 1)[1]
            allowed = {"ce-compare", "ne-color-demo", "harq-compare", "ldpc-quant", "mimo-compare"}
            if exp not in allowed:
                self.send_json({"error": "unknown experiment"}, 400)
                return
            ntb = qs.get("ntb", ["20"])[0]
            r = run_cli([exp, "--ntb", ntb])
            if "error" in r:
                self.send_json(r, 500)
                return
            self.send_json({"ok": True, **parse_csv_text(r["stdout"])})
            return

        if parsed.path == "/api/pdcch-demo":
            r = run_cli(["pdcch-demo"])
            if "error" in r:
                self.send_json(r, 500)
                return
            self.send_json({"ok": True, "data": json.loads(r["stdout"])})
            return

        super().do_GET()


if __name__ == "__main__":
    port = int(os.environ.get("EM3D_PORT", "8765"))
    print(f"em3d-phy-lab Web Workbench running at http://127.0.0.1:{port}")
    http.server.ThreadingHTTPServer(("127.0.0.1", port), WorkbenchHandler).serve_forever()
