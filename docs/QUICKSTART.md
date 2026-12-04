# 30 分钟上手：跑通 L1 第一个实验

目标：从拿到代码到交出第一份实验结果（M01「调制与 AWGN 下的 LLR」），30 分钟以内。下面标了 `quickstart` 的命令块由 CI（`tests/test_quickstart.sh`）原样执行并计时，文档与代码不会脱节。

## 0. 准备（约 5 分钟）

| 平台 | 需要 |
| --- | --- |
| Ubuntu / Debian | `sudo apt install build-essential python3 python3-numpy`；要 GUI 再装 `libglfw3-dev` |
| macOS | Xcode 命令行工具（`xcode-select --install`）；要 GUI 再 `brew install glfw` |
| Windows | 直接用 Release 里的 `em3d_studio.exe`（GUI）；命令行实验在 WSL 里按 Ubuntu 步骤做 |

也可以不编译：从 GitHub Actions / Release 下载对应平台的安装包（`em3d-<版本>-linux-x86_64.tar.gz`、`.deb`、`em3d-<版本>-macos-*.tar.gz`、`em3d-<版本>-windows-x86_64.zip`），解压后 `bin/` 下就是同样的程序。

## 1. 编译并自检（约 5 分钟）

<!-- quickstart:begin -->
```sh
make -j4 all
./build/em3d_cli version
./build/em3d_cli edu modules M01
```
<!-- quickstart:end -->

最后一条打印 M01 的六段内容：原理、公式、代码位置、可视化入口、实验命令、自测题。

## 2. 跑实验（约 2 分钟）

<!-- quickstart:begin -->
```sh
mkdir -p qs
./build/em3d_cli nr-sweep --chan awgn --mcs 9 --prb 6 --snr -2:2:6 --ntb 10 --out qs/m01_bler.csv
./build/em3d_cli nr-sweep --chan awgn --mcs 9 --prb 6 --snr 2:1:2 --ntb 1 --dump qs/probe --out qs/m01_probe.csv
```
<!-- quickstart:end -->

`qs/m01_bler.csv` 是 BLER–SNR 曲线（带 95% 置信区间）；`qs/probe/snr_+02.00/` 下是 2 dB 处第 0 个 TB 的探针（`.npy`），其中 `llr.descr.npy` 就是要交的 LLR 直方图数据。

## 3. 看图（约 5 分钟）

- 命令行：`python3 -c "import numpy as np; l=np.load('qs/probe/snr_+02.00/llr.descr.npy'); print(np.histogram(l, 20))"`
- GUI：`make gui && ./build/em3d_studio`（Windows 双击 `em3d_studio.exe`），左栏「5. 课程模块 / 排障题 / 自动评分」选 M01；主工作台 Stg6 是均衡后星座与 LLR 直方图。

## 4. 做自测并评分（约 5 分钟）

<!-- quickstart:begin -->
```sh
./build/em3d_cli edu template --out qs/answers.json
./build/em3d_cli edu grade --answers qs/answers.json --ntb 4 --out qs/grade.json
```
<!-- quickstart:end -->

把 `qs/answers.json` 里 `M01.1`、`M01.2` 填上答案再跑一次 `edu grade`，`qs/grade.json` 里对应题目变成 `"correct": true`。

## 下一步

- `./build/em3d_cli edu modules` 看全部 14 个模块（L1 → L3）。
- `./build/em3d_cli edu problems` 做排障题：`edu run F02` 看带故障的症状，`edu run F02 --clean` 看正常参考，把根因写进答案文件。
- 自己实现 CRC / Gold：改 `labs/edu/student_template.c`，`cc -O2 -shared -fPIC labs/edu/student_template.c -o libstu.so`，再 `edu grade --slot-lib ./libstu.so`。
