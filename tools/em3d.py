#!/usr/bin/env python3
"""em3d.py — em3d 核心库的 Python 绑定雏形 (ctypes, 无需编译扩展)

先构建共享库:  make shared        (生成 build/libem3d.so; 也可用环境变量 EM3D_LIB 指定路径)

    import sys; sys.path.insert(0, "tools")
    import em3d
    cfg = em3d.Cfg(mcs=9, n_prb=6, ce_mode="dft", seed=7)   # 字段名同 NrCfg / JSON 配置
    ch  = em3d.channel("tdl_c", seed=42)
    r   = em3d.run(cfg, ch, n_tb=50)                         # dict: bler, bler_ci_lo, bler_ci_hi, ...
    p   = em3d.probe(cfg, ch)                                # dict: "ce.h_est" -> numpy 数组, ...

脚本侧不复刻 C 结构体布局: 结构体只当作不透明缓冲区 (大小由 em3d_sizeof 给出),
字段一律按名字经 nr_cfg_set / nr_cfg_get / nr_result_get 访问, 与 JSON 配置共用同一张字段表。
"""
import ctypes as C
import json
import os
from pathlib import Path

_ROOT = Path(__file__).resolve().parent.parent
_PRESETS = {"awgn": 0, "two_ray": 1, "tdl_a": 2, "tdl_c": 3}
# Em3dNpyType -> (numpy dtype 字符串, 是否复数)
_DTYPES = {0: "u1", 1: "<i4", 2: "<f4", 3: "<f8", 4: "<c8", 5: "<c16"}
_RESULT_KEYS = ("bler", "ber", "throughput_mbps", "ce_mse_db", "ne_est_var", "avg_iters", "evm_pct",
                "post_sinr_db", "tbs", "crc_ok", "tx_used", "n_layers_used", "n_tb_run", "n_tb_err",
                "bler_ci_lo", "bler_ci_hi")

_PROBE_FN = C.CFUNCTYPE(None, C.c_void_p, C.c_char_p, C.c_int, C.c_int, C.POINTER(C.c_int), C.c_void_p)


class _ProbeSink(C.Structure):
    _fields_ = [("fn", _PROBE_FN), ("user", C.c_void_p)]


def _load():
    cand = [os.environ.get("EM3D_LIB")] if os.environ.get("EM3D_LIB") else []
    cand += [str(_ROOT / "build" / n) for n in ("libem3d.so", "libem3d.dylib", "em3d.dll")]
    for p in cand:
        if p and os.path.exists(p):
            lib = C.CDLL(p)
            break
    else:
        raise OSError("em3d shared library not found; run `make shared` or set EM3D_LIB")
    sig = {
        "em3d_sizeof": (C.c_size_t, [C.c_char_p]),
        "em3d_git_hash": (C.c_char_p, []),
        "nr_default_cfg": (None, [C.c_void_p]),
        "nr_cfg_set": (C.c_int, [C.c_void_p, C.c_char_p, C.c_double]),
        "nr_cfg_set_str": (C.c_int, [C.c_void_p, C.c_char_p, C.c_char_p]),
        "nr_cfg_get": (C.c_int, [C.c_void_p, C.c_char_p, C.POINTER(C.c_double)]),
        "nr_cfg_field_count": (C.c_int, []),
        "nr_cfg_field_name": (C.c_char_p, [C.c_int]),
        "nr_cfg_to_json": (C.c_size_t, [C.c_void_p, C.c_char_p, C.c_size_t, C.c_char_p]),
        "nr_cfg_hash": (C.c_uint64, [C.c_void_p]),
        "nr_result_get": (C.c_int, [C.c_void_p, C.c_char_p, C.POINTER(C.c_double)]),
        "chan_make_preset": (None, [C.c_int, C.c_double, C.c_uint64, C.c_void_p]),
        "nr_run": (C.c_int, [C.c_void_p, C.c_void_p, C.c_void_p]),
        "nr_run_avg": (C.c_int, [C.c_void_p, C.c_void_p, C.c_int, C.c_void_p]),
        "nr_run_until": (C.c_int, [C.c_void_p, C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_void_p]),
        "nr_run_probe": (C.c_int, [C.c_void_p, C.c_void_p, C.POINTER(_ProbeSink), C.c_void_p]),
        "nr_wilson_ci": (None, [C.c_int, C.c_int, C.c_double, C.POINTER(C.c_double), C.POINTER(C.c_double)]),
    }
    for name, (res, args) in sig.items():
        f = getattr(lib, name)
        f.restype, f.argtypes = res, args
    return lib


_lib = _load()
_SZ_CFG = _lib.em3d_sizeof(b"NrCfg")
_SZ_RES = _lib.em3d_sizeof(b"NrResult")
_SZ_PL = _lib.em3d_sizeof(b"PathList")


def git_hash():
    return _lib.em3d_git_hash().decode()


def fields():
    """NrCfg 全部字段名 (与 JSON 配置的 "nr" 对象一致)"""
    return [_lib.nr_cfg_field_name(i).decode() for i in range(_lib.nr_cfg_field_count())]


class Cfg:
    """NrCfg 的按名访问封装; 构造时从 nr_default_cfg 出发, 关键字参数覆盖"""

    def __init__(self, **kw):
        self._buf = C.create_string_buffer(_SZ_CFG)
        _lib.nr_default_cfg(self._buf)
        for k, v in kw.items():
            self[k] = v

    def __setitem__(self, key, value):
        k = key.encode()
        if isinstance(value, str):
            rc = _lib.nr_cfg_set_str(self._buf, k, value.encode())
        elif isinstance(value, int) and not isinstance(value, bool) and key == "seed":
            rc = _lib.nr_cfg_set_str(self._buf, k, str(value).encode())   # uint64 精确
        else:
            rc = _lib.nr_cfg_set(self._buf, k, float(value))
        if rc != 0:
            raise ValueError(f"NrCfg: cannot set {key}={value!r} (unknown field, bad enum name or out of range)")

    def __getitem__(self, key):
        v = C.c_double()
        if _lib.nr_cfg_get(self._buf, key.encode(), C.byref(v)) != 0:
            raise KeyError(key)
        return v.value

    def to_dict(self):
        """规范化 JSON (枚举写名称, seed 为精确整数), 可直接作为配置文件的 "nr" 对象"""
        n = _lib.nr_cfg_to_json(self._buf, None, 0, None)
        out = C.create_string_buffer(n + 1)
        _lib.nr_cfg_to_json(self._buf, out, n + 1, None)
        return json.loads(out.value.decode())

    def hash(self):
        return "%016x" % _lib.nr_cfg_hash(self._buf)

    @classmethod
    def from_dict(cls, d):
        return cls(**d)


class Channel:
    def __init__(self):
        self._buf = C.create_string_buffer(_SZ_PL)


def channel(name="tdl_c", freq_ghz=3.5, seed=42):
    """3GPP 预设信道 (awgn / two_ray / tdl_a / tdl_c); 射线追踪场景请用 em3d_cli"""
    ch = Channel()
    _lib.chan_make_preset(_PRESETS[name], freq_ghz, seed, ch._buf)
    return ch


def _result(buf):
    out = {}
    v = C.c_double()
    for k in _RESULT_KEYS:
        if _lib.nr_result_get(buf, k.encode(), C.byref(v)) == 0:
            out[k] = v.value
    for k in ("tbs", "crc_ok", "tx_used", "n_layers_used", "n_tb_run", "n_tb_err"):
        out[k] = int(out[k])
    return out


def run(cfg, ch, n_tb=1, min_err=0, max_tb=None):
    """n_tb=1: 单 TB (nr_run); 否则 nr_run_avg; 给 min_err 时用停止规则 nr_run_until"""
    res = C.create_string_buffer(_SZ_RES)
    if min_err > 0:
        rc = _lib.nr_run_until(cfg._buf, ch._buf, min_err, n_tb, max_tb or n_tb, res)
    elif n_tb == 1:
        rc = _lib.nr_run(cfg._buf, ch._buf, res)
    else:
        rc = _lib.nr_run_avg(cfg._buf, ch._buf, n_tb, res)
    if rc != 0:
        raise RuntimeError("simulation failed (invalid configuration?)")
    return _result(res)


def probe(cfg, ch):
    """跑一个 TB 并返回全部探针: {名称: numpy 数组}, 另附 "_result" 统计"""
    import numpy as np
    arrays = {}

    def cb(_user, name, dtype, ndim, shape, data):
        shp = tuple(shape[i] for i in range(ndim))
        dt = np.dtype(_DTYPES[dtype])
        n = int(np.prod(shp)) if shp else 1
        raw = C.string_at(data, n * dt.itemsize)
        arrays[name.decode()] = np.frombuffer(raw, dtype=dt).reshape(shp).copy()

    fn = _PROBE_FN(cb)                     # 保持引用, 避免回调期间被回收
    sink = _ProbeSink(fn, None)
    res = C.create_string_buffer(_SZ_RES)
    if _lib.nr_run_probe(cfg._buf, ch._buf, C.byref(sink), res) != 0:
        raise RuntimeError("simulation failed (invalid configuration?)")
    arrays["_result"] = _result(res)
    return arrays


def wilson(k, n, z=1.96):
    lo, hi = C.c_double(), C.c_double()
    _lib.nr_wilson_ci(k, n, z, C.byref(lo), C.byref(hi))
    return lo.value, hi.value
