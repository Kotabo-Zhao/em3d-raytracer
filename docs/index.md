# EM3D × NR-PHY 教学平台

三维电磁射线追踪 + 5G NR 物理层全链路的算法与工程实践平台：同一套 C11 核心库驱动命令行 `em3d_cli`、原生 GUI `em3d_studio`（Windows / Linux / macOS）和 Python 绑定。

- **新手**：先看 [30 分钟上手](QUICKSTART.md)，跑通 L1 第一个实验并拿到第一份成绩 JSON。
- **课程**：[课程模块与排障题库](COURSE.md) —— 14 个六段式模块（原理 / 公式 / 代码 / 可视化 / 实验 / 自测）和 15 道故障注入排障题。
- **工程细节**：[架构与模块说明](ARCHITECTURE.md) —— 每个模块对应的规范章节、实现取舍、测试与“未做”清单。
- **变更与审计**：[审计与变更记录](AUDIT_AND_CHANGELOG.md)。

## 安装

| 方式 | 说明 |
| --- | --- |
| 安装包 | CI 每次构建产出 `em3d-<版本>-linux-x86_64.tar.gz`、`em3d_<版本>_amd64.deb`、`em3d-<版本>-macos-<arch>.tar.gz`、`em3d-<版本>-windows-x86_64.zip`（GitHub Actions 产物）。包内 `bin/`（CLI、GUI）、`lib/libem3d.so`、`include/em3d`、`share/em3d/{python,labs,docs}`。 |
| 源码 | `make all test`；GUI：Linux/macOS `make gui`（需要 GLFW），Windows 交叉编译 `make win64`；打包 `make package` / `make package-win`。 |

## 平台支持

| 平台 | CLI / 核心库 | GUI | CI |
| --- | --- | --- | --- |
| Linux x86_64 | ✓ | ✓ GLFW + OpenGL 3.3 | 构建 + 单元测试 + tsan/asan + Xvfb 启动截图检查 |
| macOS (Apple Silicon) | ✓ | ✓ GLFW + OpenGL 3.3 core（macOS 没有 GL 4.3 compute，GPU 加速追踪不可用，用 CPU 追踪） | 构建 + 单元测试 + GUI 构建 |
| Windows x86_64 | 核心库随 GUI 编译 | ✓ Win32 + WGL | MinGW 交叉编译 exe |
