#!/usr/bin/env python3
"""由 tools/data/tr38901/*.json 生成 src/core/chan38901_tables.h (TR 38.901 §7.7 TDL/CDL 表)"""
import json
from pathlib import Path

root = Path(__file__).resolve().parent.parent
d = root / "tools" / "data" / "tr38901"
out = ["/* chan38901_tables.h — 由 tools/gen_38901_tables.py 生成, 请勿手改 (TR 38.901 V16.1.0 Table 7.7.1-1..5 / 7.7.2-1..5) */",
       "#ifndef EM3D_CHAN38901_TABLES_H", "#define EM3D_CHAN38901_TABLES_H", "",
       "typedef struct { int los, n; double delay[24], pdb[24]; } C38TdlTab;",
       "typedef struct { int los, n; double c_asd, c_asa, c_zsd, c_zsa, xpr_db;",
       "                 double delay[24], pdb[24], aod[24], aoa[24], zod[24], zoa[24]; } C38CdlTab;", ""]


def arr(v):
    return "{ " + ", ".join(repr(float(x)) for x in v) + " }"


out.append("static const C38TdlTab k_c38_tdl[5] = {")
for m in "ABCDE":
    t = json.loads((d / f"TDL-{m}.json").read_text())
    out.append(f"    /* TDL-{m} */ {{ {t['los']}, {len(t['delays'])}, {arr(t['delays'])}, {arr(t['powers'])} }},")
out.append("};")
out.append("static const C38CdlTab k_c38_cdl[5] = {")
for m in "ABCDE":
    c = json.loads((d / f"CDL-{m}.json").read_text())
    out.append(f"    /* CDL-{m} */ {{ {c['los']}, {len(c['delays'])}, {c['cASD']}, {c['cASA']}, {c['cZSD']}, {c['cZSA']}, {c['xpr']},")
    out.append("        " + ",\n        ".join(arr(c[k]) for k in ("delays", "powers", "aod", "aoa", "zod", "zoa")) + " },")
out.append("};")
out += ["", "#endif", ""]
(root / "src" / "core" / "chan38901_tables.h").write_text("\n".join(out))
