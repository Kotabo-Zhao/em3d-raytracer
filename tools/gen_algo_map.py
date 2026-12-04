#!/usr/bin/env python3
"""gen_algo_map.py — 扫描源码里的 `@step <标签>` 锚点, 生成 docs/algo_map.json。

用法:
  python3 tools/gen_algo_map.py [docs/algo_map.json]           写出
  python3 tools/gen_algo_map.py --check [docs/algo_map.json]   与已提交文件比对

锚点写在算法关键行: EM3D_STEP("foo.bar", ...); /* @step foo.bar */
CI 重新生成并比对, 保证伪代码映射用的标签与源码行一致。
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
STEP_RE = re.compile(r"@step\s+([A-Za-z0-9_.]+)")
SKIP = {".git", "build", "third_party", "hw"}


def scan() -> dict[str, list[dict]]:
    anchors: dict[str, list[dict]] = {}
    for folder in (ROOT / "src", ROOT / "include"):
        for path in sorted(folder.rglob("*")):
            if path.suffix not in {".c", ".h", ".hpp", ".inc"}:
                continue
            if any(part in SKIP for part in path.parts):
                continue
            text = path.read_text(encoding="utf-8", errors="replace")
            rel = path.relative_to(ROOT).as_posix()
            for i, line in enumerate(text.splitlines(), 1):
                for m in STEP_RE.finditer(line):
                    anchors.setdefault(m.group(1), []).append(
                        {"file": rel, "line": i, "text": line.strip()}
                    )
    return anchors


def document(anchors: dict[str, list[dict]]) -> dict:
    return {
        "format": "em3d-algo-map-1",
        "n_anchors": len(anchors),
        "n_sites": sum(len(v) for v in anchors.values()),
        "anchors": {k: anchors[k] for k in sorted(anchors)},
    }


def main() -> int:
    args = sys.argv[1:]
    check = False
    if args and args[0] == "--check":
        check = True
        args = args[1:]
    dest = Path(args[0]) if args else ROOT / "docs" / "algo_map.json"
    text = json.dumps(document(scan()), ensure_ascii=False, indent=2) + "\n"
    if check:
        old = dest.read_text(encoding="utf-8") if dest.exists() else ""
        if old != text:
            sys.stderr.write(f"algo_map.json is stale; run: python3 tools/gen_algo_map.py {dest}\n")
            return 1
        data = json.loads(text)
        print(f"algo_map.json ok: {data['n_anchors']} anchors, {data['n_sites']} sites")
        return 0
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(text, encoding="utf-8")
    data = json.loads(text)
    print(f"wrote {dest} ({data['n_anchors']} anchors, {data['n_sites']} sites)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
