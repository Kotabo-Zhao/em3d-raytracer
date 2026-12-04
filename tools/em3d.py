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
    # 安装包布局 (tools/package.sh): <prefix>/share/em3d/python/em3d.py 与 <prefix>/lib/libem3d.so
    _pfx = Path(__file__).resolve().parents[3] if len(Path(__file__).resolve().parents) > 3 else _ROOT
    cand += [str(_pfx / "lib" / n) for n in ("libem3d.so", "libem3d.dylib")]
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
        # P1 资源网格构件 (include/em3d/nr_grid.h)
        "nr_numerology": (C.c_int, [C.c_int, C.c_int, C.c_void_p]),
        "nr_cp_len": (C.c_int, [C.c_void_p, C.c_int, C.c_int, C.c_int]),
        "nr_slot_samples": (C.c_int, [C.c_void_p, C.c_int, C.c_int]),
        "nr_ofdm_modulate": (C.c_int, [C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_void_p, C.c_void_p]),
        "nr_dmrs_cinit": (C.c_uint32, [C.c_int, C.c_int, C.c_int, C.c_int, C.c_int]),
        "nr_dmrs_seq": (None, [C.c_uint32, C.c_int, C.c_void_p]),
        "nr_pss": (None, [C.c_int, C.c_void_p]),
        "nr_sss": (None, [C.c_int, C.c_int, C.c_void_p]),
        "nr_layer_map": (C.c_int, [C.c_int, C.c_void_p, C.c_int, C.c_void_p, C.c_int, C.c_void_p]),
        "nr_lbrm_ncb": (C.c_int, [C.c_int, C.c_int, C.c_int, C.c_int, C.c_int]),
        "nr_lbrm_n_prb": (C.c_int, [C.c_int]),
        "nr_csirs_map": (C.c_int, [C.c_int] * 8 + [C.c_void_p] * 3),
        # P2 TR 38.901 (include/em3d/chan38901.h)
        "c38_link_default": (None, [C.c_int, C.c_double, C.c_void_p]),
        "c38_pathloss_db": (C.c_double, [C.c_int, C.c_void_p, C.c_double, C.c_int]),
        "c38_los_prob": (C.c_double, [C.c_int, C.c_double, C.c_double]),
        "c38_o2i_loss_db": (C.c_double, [C.c_int, C.c_double, C.c_double, C.c_void_p]),
        "c38_tdl_taps": (C.c_int, [C.c_int, C.c_double, C.c_double, C.c_void_p, C.c_void_p, C.c_void_p]),
        "c38_cdl_sizeof": (C.c_size_t, []),
        "c38_cdl_init": (C.c_int, [C.c_void_p, C.c_int, C.c_double, C.c_double, C.c_double, C.c_double, C.c_double,
                                   C.c_void_p, C.c_void_p, C.c_uint64]),
        "c38_cdl_get_ray": (C.c_int, [C.c_void_p, C.c_int, C.c_void_p]),
        "c38_cdl_cfr": (None, [C.c_void_p, C.c_double, C.c_int, C.c_double, C.c_void_p]),
        # P3 接收机 (include/em3d/nr_rx.h)
        "nr_ssb_fmt_default": (None, [C.c_void_p, C.c_int, C.c_double]),
        "nr_ssb_waveform": (C.c_int, [C.c_void_p, C.c_int, C.c_uint64, C.c_void_p]),
        "nr_sync_channel": (C.c_int, [C.c_void_p, C.c_void_p, C.c_int, C.c_void_p, C.c_void_p]),
        "nr_cell_search": (C.c_int, [C.c_void_p, C.c_void_p, C.c_int, C.c_void_p]),
        "nr_olla_init": (None, [C.c_void_p, C.c_double, C.c_double]),
        "nr_olla_run_link": (C.c_int, [C.c_void_p, C.c_void_p, C.c_void_p, C.c_double, C.c_int, C.c_void_p, C.c_void_p]),
        # P4 射频与数字前端 (include/em3d/nr_rf.h)
        "nr_pa_default": (None, [C.c_void_p]),
        "nr_mp_apply": (None, [C.c_void_p, C.c_void_p, C.c_void_p, C.c_int]),
        "nr_dac_clip": (C.c_int, [C.c_void_p, C.c_int, C.c_double]),
        "nr_dpd_train": (C.c_int, [C.c_void_p, C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_int, C.c_double, C.c_void_p]),
        "nr_pn_template_count": (C.c_int, []),
        "nr_pn_template": (C.c_void_p, [C.c_int]),
        "nr_pn_psd_dbc": (C.c_double, [C.c_void_p, C.c_double]),
        "nr_pn_rms_rad": (C.c_double, [C.c_void_p, C.c_double, C.c_double]),
        "nr_pn_generate": (C.c_int, [C.c_void_p, C.c_double, C.c_int, C.c_uint64, C.c_void_p]),
        "nr_iq_default": (None, [C.c_void_p]),
        "nr_iq_apply": (None, [C.c_void_p, C.c_void_p, C.c_void_p, C.c_int]),
        "nr_iq_irr_db": (C.c_double, [C.c_void_p, C.c_double]),
        "nr_sfo_resample": (None, [C.c_void_p, C.c_int, C.c_double, C.c_void_p]),
        "nr_evm_pct": (C.c_double, [C.c_void_p, C.c_void_p, C.c_int, C.c_int, C.c_int]),
        "nr_psd_welch": (C.c_int, [C.c_void_p, C.c_int, C.c_int, C.c_void_p]),
        "nr_aclr_db": (C.c_int, [C.c_void_p, C.c_int, C.c_double, C.c_double, C.c_void_p, C.c_void_p]),
        "nr_tx_filter": (C.c_int, [C.c_void_p, C.c_int, C.c_double, C.c_int]),
        "nr_rf_chain_default": (None, [C.c_void_p]),
        "nr_rf_chain_run": (C.c_int, [C.c_void_p, C.c_void_p, C.c_void_p, C.c_int]),
        # P5 定点与实现 (include/em3d/fxp.h)
        "fx_shift": (C.c_int64, [C.c_int64, C.c_int, C.c_int]),
        "fx_parse": (C.c_int, [C.c_char_p, C.c_void_p]),
        "fx_from_double": (C.c_int64, [C.c_double, C.c_void_p, C.c_void_p]),
        "fxb_fft": (C.c_int, [C.c_void_p, C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_int]),
        "fxb_cnu_minsum": (None, [C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_void_p]),
        "fxb_cordic_nco": (C.c_int, [C.c_uint32, C.c_uint32, C.c_int, C.c_int, C.c_int, C.c_void_p, C.c_void_p]),
        "fxb_llr_demod": (None, [C.c_void_p, C.c_void_p, C.c_int, C.c_int, C.c_int32, C.c_int32, C.c_int, C.c_int, C.c_void_p]),
        "fxb_mmse2x2": (C.c_int, [C.c_void_p, C.c_void_p, C.c_int32, C.c_void_p]),
        "fxb_cic_decim": (C.c_int, [C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_int, C.c_void_p]),
        "fxb_budget": (C.c_int, [C.c_int, C.c_int, C.c_int, C.c_int, C.c_double, C.c_void_p, C.c_int]),
        "fxb_export_vectors": (C.c_int, [C.c_char_p, C.c_char_p, C.c_int, C.c_uint64]),
        # P6 系统级 (include/em3d/nr_sls.h)
        "nr_sls_default": (None, [C.c_void_p]),
        "nr_sls_drop": (C.c_int, [C.c_void_p, C.c_void_p]),
        "nr_sls_run": (C.c_int, [C.c_void_p, C.c_void_p]),
        "nr_sls_free": (None, [C.c_void_p]),
        "nr_sls_antenna_db": (C.c_double, [C.c_void_p, C.c_double, C.c_double]),
        "nr_sls_eesm_db": (C.c_double, [C.c_void_p, C.c_int, C.c_double]),
        "nr_sls_eesm_beta": (C.c_double, [C.c_int]),
        "nr_sls_tilt_sweep": (C.c_int, [C.c_void_p, C.c_double, C.c_double, C.c_double, C.c_int, C.c_void_p, C.c_int, C.c_void_p]),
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


# ---------------- P1: 资源网格构件 (TS 38.211 / 38.212) ----------------
class _Numerology(C.Structure):
    _fields_ = [("mu", C.c_int), ("ext_cp", C.c_int), ("scs_hz", C.c_double), ("symb_per_slot", C.c_int),
                ("slots_per_subframe", C.c_int), ("slot_s", C.c_double)]


def _nm(mu, ext_cp=False):
    nm = _Numerology()
    if _lib.nr_numerology(mu, int(ext_cp), C.byref(nm)) != 0:
        raise ValueError("invalid numerology")
    return nm


def cp_lengths(mu, n_fft, slot=0, ext_cp=False):
    nm = _nm(mu, ext_cp)
    return [_lib.nr_cp_len(C.byref(nm), n_fft, slot, l) for l in range(nm.symb_per_slot)]


def ofdm_modulate(grid, mu, n_fft, slot=0, ext_cp=False):
    """grid: complex [symb, n_sc] -> complex 时域样点 (一个时隙)"""
    import numpy as np
    nm = _nm(mu, ext_cp)
    g = np.ascontiguousarray(grid, dtype=np.complex64)
    out = np.zeros(_lib.nr_slot_samples(C.byref(nm), n_fft, slot), dtype=np.complex64)
    if _lib.nr_ofdm_modulate(C.byref(nm), n_fft, slot, g.shape[1], g.ctypes.data, out.ctypes.data) != 0:
        raise ValueError("ofdm_modulate failed")
    return out


def dmrs_seq(symb_per_slot, slot, l, n_id, n_scid, length):
    import numpy as np
    r = np.zeros(length, dtype=np.complex64)
    _lib.nr_dmrs_seq(_lib.nr_dmrs_cinit(symb_per_slot, slot, l, n_id, n_scid), length, r.ctypes.data)
    return r


def pss(n_id2):
    import numpy as np
    d = np.zeros(127, dtype=np.float32)
    _lib.nr_pss(n_id2, d.ctypes.data)
    return d


def sss(n_id1, n_id2):
    import numpy as np
    d = np.zeros(127, dtype=np.float32)
    _lib.nr_sss(n_id1, n_id2, d.ctypes.data)
    return d


def layer_map(v, d0, d1=None):
    import numpy as np
    d0 = np.ascontiguousarray(d0, dtype=np.complex64)
    d1a = np.ascontiguousarray(d1 if d1 is not None else np.zeros(0), dtype=np.complex64)
    x = np.zeros(len(d0) + len(d1a), dtype=np.complex64)
    m = _lib.nr_layer_map(v, d0.ctypes.data, len(d0), d1a.ctypes.data if d1 is not None else None, len(d1a), x.ctypes.data)
    if m < 0:
        raise ValueError("layer_map: length mismatch")
    return x[: v * m].reshape(v, m)


def lbrm_ncb(n, c, max_bwp_prb, max_layers, qm_max):
    return _lib.nr_lbrm_ncb(n, c, _lib.nr_lbrm_n_prb(max_bwp_prb), max_layers, qm_max)


def csirs_map(row, density_x2, rb_odd, k0, l0, n_rb, slot, n_id):
    """-> (k, port, val): CSI-RS RE (Table 7.4.1.5.3-1 第 1..3 行)"""
    import numpy as np
    cap = 4 * n_rb + 8
    k = np.zeros(cap, dtype=np.int32); p = np.zeros(cap, dtype=np.int32); v = np.zeros(cap, dtype=np.complex64)
    n = _lib.nr_csirs_map(row, density_x2, rb_odd, k0, l0, n_rb, slot, n_id, k.ctypes.data, p.ctypes.data, v.ctypes.data)
    if n < 0:
        raise ValueError("invalid CSI-RS configuration")
    return k[:n], p[:n], v[:n]


# ---------------- P2: TR 38.901 信道与传播 ----------------
C38_SCENARIOS = {"uma": 0, "umi": 1, "rma": 2, "inh_mixed": 3, "inh_open": 4}


class C38Link(C.Structure):
    _fields_ = [("fc_ghz", C.c_double), ("h_bs", C.c_double), ("h_ut", C.c_double), ("h_bld", C.c_double), ("w_street", C.c_double)]


class C38Array(C.Structure):
    _fields_ = [("rows", C.c_int), ("cols", C.c_int), ("n_pol", C.c_int), ("d_v", C.c_double), ("d_h", C.c_double),
                ("slant_deg", C.c_double), ("pattern", C.c_int), ("bearing_deg", C.c_double)]


def c38_link(scenario, fc_ghz, **kw):
    l = C38Link()
    _lib.c38_link_default(C38_SCENARIOS[scenario], fc_ghz, C.byref(l))
    for k, v in kw.items():
        setattr(l, k, v)
    return l


def pathloss_db(scenario, link, d2d_m, los):
    return _lib.c38_pathloss_db(C38_SCENARIOS[scenario], C.byref(link), d2d_m, int(los))


def los_prob(scenario, d2d_m, h_ut=1.5):
    return _lib.c38_los_prob(C38_SCENARIOS[scenario], d2d_m, h_ut)


def o2i_loss_db(kind, fc_ghz, d2d_in_m=0.0):
    """kind: 'low' / 'high' / 'car' -> (均值 dB, σ dB)"""
    s = C.c_double()
    m = _lib.c38_o2i_loss_db({"low": 0, "high": 1, "car": 2}[kind], fc_ghz, d2d_in_m, C.byref(s))
    return m, s.value


def tdl_taps(model, ds_ns, k_db=float("nan")):
    """model: 'A'..'E' -> (tau_ns, power_lin, is_los)"""
    import numpy as np
    t = np.zeros(24); p = np.zeros(24); l = np.zeros(24, dtype=np.int32)
    n = _lib.c38_tdl_taps("ABCDE".index(model), ds_ns, k_db, t.ctypes.data, p.ctypes.data, l.ctypes.data)
    return t[:n], p[:n], l[:n].astype(bool)


class Cdl:
    """CDL 信道实例: Cdl('C', ds_ns=300, fc_ghz=3.5, v_kmh=30, tx=C38Array(...), rx=..., seed=1)"""

    def __init__(self, model, ds_ns, fc_ghz, v_kmh=0.0, v_az_deg=0.0, tx=None, rx=None, k_db=float("nan"), seed=1):
        self._buf = C.create_string_buffer(_lib.c38_cdl_sizeof())
        self.tx, self.rx = tx, rx
        if _lib.c38_cdl_init(self._buf, "ABCDE".index(model), ds_ns, k_db, fc_ghz, v_kmh, v_az_deg,
                             C.byref(tx) if tx else None, C.byref(rx) if rx else None, seed) != 0:
            raise ValueError("cdl init failed")

    def rays(self):
        import numpy as np
        out, r, row = [], 0, np.zeros(13)
        while _lib.c38_cdl_get_ray(self._buf, r, row.ctypes.data) == 0:
            out.append(row.copy()); r += 1
        return np.array(out)

    def cfr(self, t_s, n_sc, scs_hz, n_rx=1, n_tx=1):
        import numpy as np
        h = np.zeros((n_sc, n_rx, n_tx), dtype=np.complex64)
        _lib.c38_cdl_cfr(self._buf, t_s, n_sc, scs_hz, h.ctypes.data)
        return h


# ---------------- P3: 接收机 ----------------
class SsbFmt(C.Structure):
    _fields_ = [("n_fft", C.c_int), ("cp", C.c_int), ("scs_hz", C.c_double)]


class SyncChan(C.Structure):
    _fields_ = [("tdl_model", C.c_int), ("ds_ns", C.c_double), ("cfo_hz", C.c_double), ("snr_db", C.c_double),
                ("offset", C.c_int), ("seed", C.c_uint64)]


class CellSearch(C.Structure):
    _fields_ = [("n_id2", C.c_int), ("n_id1", C.c_int), ("cell_id", C.c_int), ("timing", C.c_int),
                ("cfo_hz", C.c_double), ("pss_metric", C.c_double), ("sss_metric", C.c_double)]


class OllaStat(C.Structure):
    _fields_ = [("n_tb", C.c_long), ("n_nack", C.c_long), ("bler", C.c_double), ("mean_mcs", C.c_double),
                ("final_offset_db", C.c_double), ("bler_last_half", C.c_double)]


def ssb_fmt(n_fft=256, scs_hz=15e3):
    f = SsbFmt()
    _lib.nr_ssb_fmt_default(C.byref(f), n_fft, scs_hz)
    return f


def ssb_waveform(fmt, cell_id, seed=1):
    import numpy as np
    out = np.zeros(4 * (fmt.n_fft + fmt.cp), dtype=np.complex64)
    if _lib.nr_ssb_waveform(C.byref(fmt), cell_id, seed, out.ctypes.data) != 0:
        raise ValueError("bad SSB format / cell id")
    return out


def sync_channel(fmt, ssb, win_len, tdl=None, ds_ns=300.0, cfo_hz=0.0, snr_db=30.0, offset=0, seed=1):
    """tdl: None (AWGN) 或 'A'..'E'"""
    import numpy as np
    s = np.ascontiguousarray(ssb, dtype=np.complex64)
    rx = np.zeros(win_len, dtype=np.complex64)
    ch = SyncChan(-1 if tdl is None else "ABCDE".index(tdl), ds_ns, cfo_hz, snr_db, offset, seed)
    if _lib.nr_sync_channel(C.byref(fmt), s.ctypes.data, win_len, C.byref(ch), rx.ctypes.data) != 0:
        raise ValueError("offset outside the window")
    return rx


def cell_search(fmt, rx):
    import numpy as np
    r = np.ascontiguousarray(rx, dtype=np.complex64)
    out = CellSearch()
    if _lib.nr_cell_search(C.byref(fmt), r.ctypes.data, len(r), C.byref(out)) != 0:
        raise ValueError("window too short")
    return out


def olla_link(cfg, ch, target=0.1, step_db=0.5, bias_db=3.0, n_tb=100):
    """真实链路 OLLA -> (OllaStat, trace[n_tb, 3] = (mcs, offset_db, ack))"""
    import numpy as np
    o = C.create_string_buffer(128)
    _lib.nr_olla_init(o, target, step_db)
    st = OllaStat()
    tr = np.zeros((n_tb, 3))
    if _lib.nr_olla_run_link(o, cfg._buf, ch._buf, bias_db, n_tb, C.byref(st), tr.ctypes.data) != 0:
        raise RuntimeError("olla run failed")
    return st, tr


# ---------------- P4: 射频与数字前端 ----------------
class MemPoly(C.Structure):
    _fields_ = [("K", C.c_int), ("M", C.c_int), ("re", (C.c_double * 4) * 4), ("im", (C.c_double * 4) * 4)]

    def coeffs(self):
        """complex 数组 [K, M]"""
        import numpy as np
        return np.array([[complex(self.re[k][m], self.im[k][m]) for m in range(self.M)] for k in range(self.K)])


class PnTemplate(C.Structure):
    _fields_ = [("name", C.c_char_p), ("psd0_dbc", C.c_double), ("n_p", C.c_int), ("n_z", C.c_int),
                ("fp", C.c_double * 4), ("fz", C.c_double * 4)]


class IqImb(C.Structure):
    _fields_ = [("gain_db", C.c_double), ("phase_deg", C.c_double), ("n_taps", C.c_int),
                ("h_i", C.c_double * 5), ("h_q", C.c_double * 5), ("dc_re", C.c_double), ("dc_im", C.c_double)]


class RfChainCfg(C.Structure):
    _fields_ = [("n_prb", C.c_int), ("osr", C.c_int), ("backoff_db", C.c_double), ("dpd_en", C.c_int),
                ("dpd_iter", C.c_int), ("pn_template", C.c_int), ("iq", IqImb), ("sfo_ppm", C.c_double),
                ("sfo_comp", C.c_int), ("cpe_comp", C.c_int), ("seed", C.c_uint64)]


class RfChainResult(C.Structure):
    _fields_ = [("evm_pct", C.c_double), ("clip_pct", C.c_double), ("aclr_lo_db", C.c_double), ("aclr_hi_db", C.c_double),
                ("papr_db", C.c_double), ("pn_rms_deg", C.c_double), ("irr_db", C.c_double), ("dc_est_re", C.c_double),
                ("dc_est_im", C.c_double), ("sfo_est_ppm", C.c_double), ("evm_comp_pct", C.c_double), ("nfft", C.c_int)]

    def to_dict(self):
        return {k: getattr(self, k) for k, _ in self._fields_}


def _c64(x):
    import numpy as np
    return np.ascontiguousarray(x, dtype=np.complex64)


def pa_default():
    p = MemPoly()
    _lib.nr_pa_default(C.byref(p))
    return p


def mp_apply(poly, x):
    import numpy as np
    xi = _c64(x)
    y = np.zeros_like(xi)
    _lib.nr_mp_apply(C.byref(poly), xi.ctypes.data, y.ctypes.data, len(xi))
    return y


def dac_clip(x, a_max=0.8):
    xi = _c64(x).copy()
    n = _lib.nr_dac_clip(xi.ctypes.data, len(xi), a_max)
    return xi, n


def dpd_train(pa, x, K=3, M=3, n_iter=2, loading=1e-6):
    xi = _c64(x)
    d = MemPoly()
    if _lib.nr_dpd_train(C.byref(pa), xi.ctypes.data, len(xi), K, M, n_iter, loading, C.byref(d)) != 0:
        raise ValueError("DPD training failed (K/M out of range or singular)")
    return d


def pn_template(i):
    p = _lib.nr_pn_template(i)
    if not p:
        raise IndexError(i)
    return C.cast(p, C.POINTER(PnTemplate)).contents


def pn_psd_dbc(t, f_hz):
    return _lib.nr_pn_psd_dbc(C.byref(t), f_hz)


def pn_rms_rad(t, f_lo, f_hi):
    return _lib.nr_pn_rms_rad(C.byref(t), f_lo, f_hi)


def pn_generate(t, fs, n, seed=1):
    import numpy as np
    phi = np.zeros(n)
    if _lib.nr_pn_generate(C.byref(t), fs, n, seed, phi.ctypes.data) != 0:
        raise ValueError("n must be a power of two >= 4")
    return phi


def iq_imb(gain_db=0.0, phase_deg=0.0, h_i=(1.0,), h_q=(1.0,), dc=0j):
    q = IqImb()
    _lib.nr_iq_default(C.byref(q))
    q.gain_db, q.phase_deg = gain_db, phase_deg
    q.n_taps = max(len(h_i), len(h_q))
    for k in range(5):
        q.h_i[k] = h_i[k] if k < len(h_i) else 0.0
        q.h_q[k] = h_q[k] if k < len(h_q) else 0.0
    q.dc_re, q.dc_im = dc.real, dc.imag
    return q


def iq_apply(q, x):
    import numpy as np
    xi = _c64(x)
    y = np.zeros_like(xi)
    _lib.nr_iq_apply(C.byref(q), xi.ctypes.data, y.ctypes.data, len(xi))
    return y


def iq_irr_db(q, f_norm):
    return _lib.nr_iq_irr_db(C.byref(q), f_norm)


def sfo_resample(x, ppm):
    import numpy as np
    xi = _c64(x)
    y = np.zeros_like(xi)
    _lib.nr_sfo_resample(xi.ctypes.data, len(xi), ppm, y.ctypes.data)
    return y


def evm_pct(ref, meas, n_sc, eq=True):
    r, m = _c64(ref), _c64(meas)
    return _lib.nr_evm_pct(r.ctypes.data, m.ctypes.data, len(r), n_sc, int(eq))


def psd_welch(x, nfft):
    import numpy as np
    xi = _c64(x)
    p = np.zeros(nfft)
    if _lib.nr_psd_welch(xi.ctypes.data, len(xi), nfft, p.ctypes.data) == 0:
        raise ValueError("nfft must be a power of two <= len(x)")
    return p


def aclr_db(x, bw_norm, offset_norm):
    xi = _c64(x)
    lo, hi = C.c_double(), C.c_double()
    _lib.nr_aclr_db(xi.ctypes.data, len(xi), bw_norm, offset_norm, C.byref(lo), C.byref(hi))
    return lo.value, hi.value


def tx_filter(x, fc_norm, taps):
    xi = _c64(x).copy()
    if _lib.nr_tx_filter(xi.ctypes.data, len(xi), fc_norm, taps) != 0:
        raise ValueError("taps must be odd >= 3, 0 < fc < 0.5")
    return xi


def rf_chain(psd_nfft=0, iq=None, **kw):
    """发射链路一次评估 (nr_rf_chain_run); 关键字覆盖 RfChainCfg 字段; psd_nfft > 0 时附带 PSD (dB)"""
    import numpy as np
    c = RfChainCfg()
    _lib.nr_rf_chain_default(C.byref(c))
    if iq is not None:
        c.iq = iq
    for k, v in kw.items():
        if not hasattr(c, k):
            raise KeyError(k)
        setattr(c, k, v)
    r = RfChainResult()
    psd = np.zeros(psd_nfft) if psd_nfft > 0 else None
    if _lib.nr_rf_chain_run(C.byref(c), C.byref(r), psd.ctypes.data if psd is not None else None, psd_nfft) != 0:
        raise ValueError("rf chain: invalid configuration")
    return (r, psd) if psd is not None else r


# ---------------- P5: 定点与实现 ----------------
class FxFmt(C.Structure):
    _fields_ = [("w", C.c_int), ("f", C.c_int), ("sgn", C.c_int), ("rnd", C.c_int), ("ovf", C.c_int)]


class FxbBudget(C.Structure):
    _fields_ = [("name", C.c_char_p), ("calls", C.c_double), ("mults", C.c_double), ("adds", C.c_double),
                ("mem_bits", C.c_double), ("latency_cycles", C.c_double), ("cycles", C.c_double), ("util", C.c_double)]


FX_RND = {"trunc": 0, "round": 1, "conv": 2}


def fx_shift(x, s, rnd="round"):
    return _lib.fx_shift(int(x), s, FX_RND[rnd])


def fx_fmt(spec):
    t = FxFmt()
    if _lib.fx_parse(spec.encode(), C.byref(t)) != 0:
        raise ValueError(spec)
    return t


def fx_quant(v, spec):
    t = fx_fmt(spec)
    return _lib.fx_from_double(float(v), C.byref(t), None)


def fxb_fft(re, im, dw=16, tw=16, inverse=False):
    import numpy as np
    r = np.ascontiguousarray(re, dtype=np.int32).copy(); i = np.ascontiguousarray(im, dtype=np.int32).copy()
    n_sat = _lib.fxb_fft(r.ctypes.data, i.ctypes.data, len(r), dw, tw, int(inverse))
    if n_sat < 0:
        raise ValueError("bad FFT size / widths")
    return r, i, n_sat


def fxb_cnu(llr, offset=1, q_bits=6):
    import numpy as np
    a = np.ascontiguousarray(llr, dtype=np.int32)
    o = np.zeros_like(a)
    _lib.fxb_cnu_minsum(a.ctypes.data, len(a), offset, q_bits, o.ctypes.data)
    return o


def fxb_cordic(phase0, inc, n, iters=16, out_bits=16):
    import numpy as np
    c = np.zeros(n, np.int32); s = np.zeros(n, np.int32)
    _lib.fxb_cordic_nco(phase0 & 0xFFFFFFFF, inc & 0xFFFFFFFF, n, iters, out_bits, c.ctypes.data, s.ctypes.data)
    return c, s


def fxb_llr(yi, yq, qm, a_raw, gain, shift, llr_bits=8):
    import numpy as np
    a = np.ascontiguousarray(yi, dtype=np.int32); b = np.ascontiguousarray(yq, dtype=np.int32)
    o = np.zeros(len(a) * qm, np.int32)
    _lib.fxb_llr_demod(a.ctypes.data, b.ctypes.data, len(a), qm, a_raw, gain, shift, llr_bits, o.ctypes.data)
    return o


def fxb_mmse2x2(h, y, sigma2):
    import numpy as np
    hh = np.ascontiguousarray(h, dtype=np.int32); yy = np.ascontiguousarray(y, dtype=np.int32)
    x = np.zeros(4, np.int32)
    if _lib.fxb_mmse2x2(hh.ctypes.data, yy.ctypes.data, int(sigma2), x.ctypes.data) != 0:
        raise ValueError("singular")
    return x


def fxb_cic(x, n_stages, r, in_bits=16):
    import numpy as np
    a = np.ascontiguousarray(x, dtype=np.int32)
    o = np.zeros(len(a), np.int64)
    m = _lib.fxb_cic_decim(a.ctypes.data, len(a), n_stages, r, in_bits, o.ctypes.data)
    return o[:m]


def fxb_budget(n_prb=273, scs_khz=30, n_layers=2, ldpc_iter=8, clk_mhz=500.0):
    b = (FxbBudget * 16)()
    n = _lib.fxb_budget(n_prb, scs_khz, n_layers, ldpc_iter, clk_mhz, b, 16)
    if n < 0:
        raise ValueError("bad budget arguments")
    return [{k: (getattr(b[i], k).decode() if k == "name" else getattr(b[i], k)) for k, _ in FxbBudget._fields_} for i in range(n)]


def fx_export_vectors(module, directory, n=256, seed=20261201):
    if _lib.fxb_export_vectors(module.encode(), str(directory).encode(), n, seed) != 0:
        raise ValueError(module)


def read_vec(path):
    """读 .vec (等价于 $readmemh + 头部): 返回 (header dict, int64 数组 [rows, fields])"""
    import numpy as np
    hdr, words = {}, []
    for line in open(path):
        line = line.strip()
        if line.startswith("//"):
            if "em3d-vec v1" in line:
                for tok in line.split()[3:]:
                    if "=" in tok:
                        k, v = tok.split("=", 1)
                        hdr[k] = v
            continue
        words += [int(w, 16) for w in line.split()]
    fmt = hdr["fmt"].split(":")[0]
    w = int(fmt[1:].split(".")[0])
    vals = [(v - (1 << w)) if fmt[0] == "s" and v >> (w - 1) & 1 else v for v in words]
    return hdr, np.array(vals, dtype=np.int64).reshape(int(hdr["rows"]), int(hdr["fields"]))


# ---------------- P6: 系统级 ----------------
_I, _D, _PD, _PI = C.c_int, C.c_double, C.POINTER(C.c_double), C.POINTER(C.c_int)


class SlsCfg(C.Structure):
    _fields_ = [("n_rings", _I), ("wrap", _I), ("scenario", _I), ("ue_per_cell", _I),
                ("isd_m", _D), ("fc_ghz", _D), ("h_bs", _D), ("h_ut", _D), ("min_d2d_m", _D), ("indoor_frac", _D),
                ("shadow", _I), ("n_prb", _I), ("scs_khz", _I),
                ("p_tx_dbm", _D), ("g_max_dbi", _D), ("hpbw_h_deg", _D), ("hpbw_v_deg", _D), ("am_db", _D), ("sla_v_db", _D),
                ("tilt_deg", _D), ("nf_db", _D),
                ("sched", _I), ("n_tti", _I), ("n_sb", _I), ("pf_tc", _D), ("speed_kmh", _D), ("tdl_model", _I), ("ds_ns", _D),
                ("cqi_delay", _I), ("olla", _I), ("bler_target", _D), ("bler_slope_db", _D), ("fast_fading", _I),
                ("seed", C.c_uint64)]


class _SlsRes(C.Structure):
    _fields_ = [("n_site", _I), ("n_cell", _I), ("n_ue", _I),
                ("site_xy", _PD), ("ue_xy", _PD), ("ue_site", _PI), ("ue_indoor", _PI), ("serving", _PI),
                ("rsrp_dbm", _PD), ("geo_sinr_db", _PD), ("gain_db", _PD), ("d2d_m", _PD), ("los", _PI), ("sf_db", _PD),
                ("o2i_db", _PD), ("thr_mbps", _PD), ("mean_mcs", _PD), ("bler", _PD), ("sched_frac", _PD),
                ("sinr_p5", _D), ("sinr_p50", _D), ("sinr_p95", _D), ("cell_thr_mbps", _D), ("thr_p5_mbps", _D),
                ("thr_p50_mbps", _D), ("se_cell", _D), ("se_edge", _D), ("jain", _D), ("bler_avg", _D), ("mcs_avg", _D)]


assert C.sizeof(SlsCfg) == _lib.em3d_sizeof(b"NrSlsCfg"), "NrSlsCfg layout mismatch"
assert C.sizeof(_SlsRes) == _lib.em3d_sizeof(b"NrSlsResult"), "NrSlsResult layout mismatch"
SCHED = {"rr": 0, "pf": 1, "maxci": 2}


def sls_cfg(**kw):
    c = SlsCfg()
    _lib.nr_sls_default(C.byref(c))
    for k, v in kw.items():
        if k == "sched" and isinstance(v, str):
            v = SCHED[v]
        if not hasattr(c, k):
            raise KeyError(k)
        setattr(c, k, v)
    return c


def _sls_collect(c, r, dynamic):
    import numpy as np
    nu, ns, nc = r.n_ue, r.n_site, r.n_cell

    def a(p, n, shape=None):
        x = np.ctypeslib.as_array(p, shape=(n,)).copy()
        return x.reshape(shape) if shape else x
    out = {"n_site": ns, "n_cell": nc, "n_ue": nu,
           "site_xy": a(r.site_xy, 2 * ns, (ns, 2)), "ue_xy": a(r.ue_xy, 2 * nu, (nu, 2)), "ue_site": a(r.ue_site, nu),
           "ue_indoor": a(r.ue_indoor, nu), "serving": a(r.serving, nu), "rsrp_dbm": a(r.rsrp_dbm, nu),
           "geo_sinr_db": a(r.geo_sinr_db, nu), "gain_db": a(r.gain_db, nu * nc, (nu, nc)), "d2d_m": a(r.d2d_m, nu * ns, (nu, ns)),
           "los": a(r.los, nu * ns, (nu, ns)), "sf_db": a(r.sf_db, nu * ns, (nu, ns)), "o2i_db": a(r.o2i_db, nu),
           "sinr_p5": r.sinr_p5, "sinr_p50": r.sinr_p50, "sinr_p95": r.sinr_p95}
    if dynamic:
        out.update({"thr_mbps": a(r.thr_mbps, nu), "mean_mcs": a(r.mean_mcs, nu), "bler": a(r.bler, nu),
                    "sched_frac": a(r.sched_frac, nu)})
        for k in ("cell_thr_mbps", "thr_p5_mbps", "thr_p50_mbps", "se_cell", "se_edge", "jain", "bler_avg", "mcs_avg"):
            out[k] = getattr(r, k)
    return out


def sls_drop(cfg=None, **kw):
    """撒点 + 大尺度 (nr_sls_drop): 返回 dict (numpy 数组: 站/UE 坐标, 耦合增益矩阵, LOS/阴影, 服务小区, 几何 SINR)"""
    c = cfg if cfg is not None else sls_cfg(**kw)
    r = _SlsRes()
    if _lib.nr_sls_drop(C.byref(c), C.byref(r)) != 0:
        raise ValueError("sls: invalid configuration")
    try:
        return _sls_collect(c, r, False)
    finally:
        _lib.nr_sls_free(C.byref(r))


def sls_run(cfg=None, **kw):
    """撒点 + TTI 循环 (调度 + EESM L2S + OLLA): 在 sls_drop 的基础上多出每 UE 吞吐与汇总指标"""
    c = cfg if cfg is not None else sls_cfg(**kw)
    r = _SlsRes()
    if _lib.nr_sls_run(C.byref(c), C.byref(r)) != 0:
        raise ValueError("sls: invalid configuration")
    try:
        return _sls_collect(c, r, True)
    finally:
        _lib.nr_sls_free(C.byref(r))


def sls_antenna_db(cfg, theta_deg, phi_deg):
    return _lib.nr_sls_antenna_db(C.byref(cfg), theta_deg, phi_deg)


def sls_eesm_db(sinr_db, beta):
    import numpy as np
    x = np.ascontiguousarray(sinr_db, dtype=np.float64)
    return _lib.nr_sls_eesm_db(x.ctypes.data, len(x), beta)


def sls_eesm_beta(mcs):
    return _lib.nr_sls_eesm_beta(mcs)


def sls_tilt_sweep(cfg, t0, t1, dt, obj="geo"):
    """下倾扫描: 返回 (数组 [n, 3] = tilt, 边缘指标, 平均指标; 最优下倾)"""
    import numpy as np
    o = {"edge": 0, "mean": 1, "geo": 2}[obj]
    out = np.zeros(3 * 128)
    best = C.c_double(float("nan"))
    n = _lib.nr_sls_tilt_sweep(C.byref(cfg), t0, t1, dt, o, out.ctypes.data, 128, C.byref(best))
    if n <= 0:
        raise ValueError("sls: tilt sweep failed")
    return out[:3 * n].reshape(n, 3), best.value
