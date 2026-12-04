#!/usr/bin/env python3
"""gen_course_docs.py — 由 em3d_cli edu 输出生成文档站的课程页 docs/COURSE.md (P8)。
CI 重新生成并 git diff --exit-code, 保证文档站的课程/题库与代码里的 edu.c 一致。
用法: python3 tools/gen_course_docs.py [build/em3d_cli] [docs/COURSE.md]"""
import subprocess, sys, re

cli = sys.argv[1] if len(sys.argv) > 1 else "build/em3d_cli"
out = sys.argv[2] if len(sys.argv) > 2 else "docs/COURSE.md"
run = lambda *a: subprocess.run([cli, *a], check=True, capture_output=True, text=True).stdout

ids = [l.split()[0] for l in run("edu", "modules").splitlines() if l.strip()]
md = ["# 课程模块与排障题库", "",
      "本页由 `tools/gen_course_docs.py` 从 `em3d_cli edu` 的输出生成，内容来源是 `src/core/edu.c`，不要手改。", "",
      "## 课程模块", "", "| 模块 | 级别 | 标题 |", "| --- | --- | --- |"]
blocks = []
for mid in ids:
    lines = run("edu", "modules", mid).splitlines()
    m = re.match(r"(\S+)\s+\[(L\d)\]\s+(.*)", lines[0])
    md.append(f"| [{m.group(1)}](#{m.group(1).lower()}) | {m.group(2)} | {m.group(3)} |")
    b = [f"### {m.group(1)}", "", f"**{m.group(3)}**（{m.group(2)}）", ""]
    for l in lines[1:]:
        l = l.strip()
        k, _, v = l.partition(": ")
        if k == "实验":
            b += [f"- **{k}**:", "", "  ```sh", f"  {v}", "  ```", ""]
        else:
            b.append(f"- **{k}**: {v.replace('|', ' ｜ ') if k.startswith('自测') else v}")
    b.append("")
    blocks += b
md += [""] + blocks
md += ["## 排障题库", "", "每题用 `em3d_cli edu run <题号>` 看带故障的症状，`--clean` 看无故障参考，根因从下面的选项里选。", ""]
txt = run("edu", "problems").splitlines()
for l in txt:
    if re.match(r"^F\d+", l):
        m = re.match(r"(\S+)\s+\[(L\d)\]\s+(.*)", l)
        md += [f"### {m.group(1)} {m.group(3)}（{m.group(2)}）", ""]
    elif l.startswith("根因选项:"):
        md += ["## 根因选项", "", " ".join(f"`{x}`" for x in l.split(":", 1)[1].split()), ""]
    elif l.strip():
        k, _, v = l.strip().partition(": ")
        md.append(f"- **{k}**: {v}")
        if k == "提示":
            md.append("")
open(out, "w", encoding="utf-8").write("\n".join(md).rstrip() + "\n")
print(f"[gen_course_docs] {len(ids)} modules -> {out}")
