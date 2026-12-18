"""ctypes wrapper around the compiled continuous-curvature search."""

from __future__ import annotations

import ctypes
import subprocess
from pathlib import Path

import numpy as np

_DIR = Path(__file__).resolve().parent
_SRC = _DIR / "clothoid_search.cpp"
_SO = _DIR / "libclothoid_search.so"
_LIB = None
_HOLD: dict[int, np.ndarray] = {}


class CSStats(ctypes.Structure):
    _fields_ = [
        ("expansions", ctypes.c_int),
        ("states", ctypes.c_int),
        ("points", ctypes.c_int),
        ("mode", ctypes.c_int),
        ("seconds", ctypes.c_float),
        ("length", ctypes.c_float),
        ("min_clear", ctypes.c_float),
        ("table_seconds", ctypes.c_float),
        ("prims", ctypes.c_int),
    ]


def build() -> str:
    cmd = [
        "g++",
        "-O3",
        "-march=native",
        "-fopenmp",
        "-shared",
        "-fPIC",
        "-std=c++17",
        "-fno-math-errno",
        str(_SRC),
        "-o",
        str(_SO),
    ]
    try:
        subprocess.check_output(cmd, stderr=subprocess.STDOUT, text=True)
    except subprocess.CalledProcessError as exc:
        return exc.output
    except FileNotFoundError as exc:
        return str(exc)
    return "ok"


def load():
    global _LIB
    if _LIB is not None and _SO.exists() and _SO.stat().st_mtime >= _SRC.stat().st_mtime:
        return _LIB
    if not _SO.exists() or _SO.stat().st_mtime < _SRC.stat().st_mtime:
        status = build()
        if status != "ok":
            raise RuntimeError(status)
    lib = ctypes.CDLL(str(_SO))
    lib.cs_plan.argtypes = [
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_int,
        ctypes.POINTER(CSStats),
    ]
    lib.cs_plan.restype = None
    lib.cs_prepare.argtypes = [
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_float,
        ctypes.c_float,
    ]
    lib.cs_prepare.restype = ctypes.c_float
    lib.cs_clear_path.argtypes = []
    lib.cs_clear_path.restype = None
    lib.cs_clear_all.argtypes = []
    lib.cs_clear_all.restype = None
    lib.cs_prim_count.argtypes = []
    lib.cs_prim_count.restype = ctypes.c_int
    lib.cs_axle_count.argtypes = []
    lib.cs_axle_count.restype = ctypes.c_int
    lib.cs_min_clearance.argtypes = [
        ctypes.POINTER(ctypes.c_float),
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_int,
    ]
    lib.cs_min_clearance.restype = ctypes.c_float
    _LIB = lib
    return lib


def _buffer(grid) -> np.ndarray:
    key = id(grid.clearance)
    cached = _HOLD.get(key)
    if cached is None:
        cached = np.ascontiguousarray(grid.clearance, dtype=np.float32)
        _HOLD[key] = cached
    return cached


def plan(grid, x: float, y: float, yaw: float, goal_xy: tuple[float, float], cap: int = 16384):
    lib = load()
    buf = _buffer(grid)
    xy = np.empty(cap * 2, dtype=np.float32)
    yaw_out = np.empty(cap, dtype=np.float32)
    stats = CSStats()
    lib.cs_plan(
        buf.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        int(grid.height),
        int(grid.width),
        float(x),
        float(y),
        float(yaw),
        float(goal_xy[0]),
        float(goal_xy[1]),
        xy.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        yaw_out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        int(cap),
        ctypes.byref(stats),
    )
    n = int(stats.points)
    path = np.asarray(xy[: 2 * n], dtype=np.float64).reshape(-1, 2).copy() if n else np.zeros((0, 2))
    yaws = np.asarray(yaw_out[:n], dtype=np.float64).copy() if n else np.zeros(0)
    info = {
        "expansions": int(stats.expansions),
        "states": int(stats.states),
        "points": n,
        "mode": int(stats.mode),
        "seconds": float(stats.seconds),
        "length": float(stats.length),
        "min_clear": float(stats.min_clear),
        "table_seconds": float(stats.table_seconds),
        "prims": int(stats.prims),
    }
    return path, yaws, info


def prepare(grid, goal_xy: tuple[float, float]) -> float:
    lib = load()
    buf = _buffer(grid)
    return float(
        lib.cs_prepare(
            buf.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            int(grid.height),
            int(grid.width),
            float(goal_xy[0]),
            float(goal_xy[1]),
        )
    )


def clear_path() -> None:
    load().cs_clear_path()


def clear_all() -> None:
    load().cs_clear_all()
