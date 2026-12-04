# TR 38.901 TDL / CDL 表 (Table 7.7.1-1..5, 7.7.2-1..5)

数值来自 3GPP TR 38.901 V16.1.0 第 7.7 节；JSON 文件取自 NVIDIA Sionna 的机器可读拷贝
(`src/sionna/phy/channel/tr38901/models/v16_1/`, Apache-2.0)。TDL-D/E 与 CDL-D/E 的第 0 项是 LOS 镜面径 (Rician 分量)。

`python3 tools/gen_38901_tables.py` 由这些文件生成 `src/core/chan38901_tables.h`; 测试 `tests/test_chan38901_ref.py` 也直接读取这些文件做独立对比。
