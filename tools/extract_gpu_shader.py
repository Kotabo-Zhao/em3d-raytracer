#!/usr/bin/env python3
"""从 src/gui_win32/gpu_compute.hpp 提取 compute shader, 拼上 C 侧注入的头部, 写到指定文件。

用法: python3 tools/extract_gpu_shader.py build/em3d_rt.comp
      glslangValidator -S comp build/em3d_rt.comp
头部 (#version / EM3D_GPU_BVH_STACK) 从 gpu_compute.hpp 与 include/em3d/gpu_pack.h 读取,
与运行时 glShaderSource 传入的两段源码一致。"""
import os
import re
import sys

root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
hpp = open(os.path.join(root, "src/gui_win32/gpu_compute.hpp"), encoding="utf-8").read()
pack_h = open(os.path.join(root, "include/em3d/gpu_pack.h"), encoding="utf-8").read()

stack = re.search(r"#define\s+EM3D_GPU_BVH_STACK\s+(\d+)", pack_h).group(1)
version = re.search(r'"(#version [^"\\]+)\\n"', hpp).group(1)
body = re.search(r'GPU_RT_COMPUTE_SRC = R"GLSL\((.*?)\)GLSL"', hpp, re.S).group(1)

out = sys.argv[1] if len(sys.argv) > 1 else "em3d_rt.comp"
os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
with open(out, "w", encoding="utf-8") as f:
    f.write(f"{version}\n#define EM3D_GPU_BVH_STACK {stack}\n{body}")
print(f"wrote {out} (EM3D_GPU_BVH_STACK={stack})")
