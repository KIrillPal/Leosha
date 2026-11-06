"""ctypes wrapper around the OpenMP rollout. Compiles on import."""

from __future__ import annotations

import ctypes
import subprocess
from pathlib import Path

import numpy as np

_DIR = Path(__file__).resolve().parent
_SRC = _DIR / "cpp_rollout.cpp"
_SO = _DIR / "libcpp_rollout.so"
_LIB = None
STRIDE = 1

def build() -> str:
    """Compile the C++ rollout. Returns 'ok' or an error string."""
    cmd = [
        "g++",
        "-O3",
        "-fopenmp",
        "-shared",
        "-fPIC",
        "-std=c++17",
        "-march=native",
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
    lib.rollout_cost.argtypes = [
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_int,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.rollout_cost.restype = None
    _LIB = lib
    return lib


def rollout_cost(
    samples: np.ndarray,
    pose,
    poly: np.ndarray,
    cum: np.ndarray,
    clearance: np.ndarray,
    height: int,
    width: int,
    alpha_v: float,
    alpha_d: float,
    dt: float,
    goal: np.ndarray,
    near_goal: bool,
    total: float,
    crawl: float = 2.2,
    stride: int | None = None,
    brute: bool = False,
) -> np.ndarray:
    lib = load()
    samples = np.ascontiguousarray(samples, dtype=np.float64)
    poly = np.ascontiguousarray(poly, dtype=np.float64)
    cum = np.ascontiguousarray(cum, dtype=np.float64)
    clearance = np.ascontiguousarray(clearance, dtype=np.float64)
    n, steps, _ = samples.shape
    costs = np.empty(n, dtype=np.float64)
    lib.rollout_cost(
        samples.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        int(n),
        int(steps),
        float(pose.x),
        float(pose.y),
        float(pose.yaw),
        float(pose.v),
        float(pose.delta),
        poly.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        cum.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        int(poly.shape[0]),
        clearance.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        int(height),
        int(width),
        float(alpha_v),
        float(alpha_d),
        float(dt),
        float(goal[0]),
        float(goal[1]),
        1 if near_goal else 0,
        float(total),
        float(crawl),
        int(STRIDE if stride is None else stride),
        1 if brute else 0,
        costs.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
    )
    return costs
