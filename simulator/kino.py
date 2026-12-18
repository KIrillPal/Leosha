"""Kinodynamic A* on the bicycle.

State is (x, y, theta, v). The queue is ordered by travel time. A short
primitive is kept only when both curvature limits hold,

    |kappa| <= tan(steer_max) / L
    |v^2 * kappa| <= a_lat

and the speed change fits in the plant's longitudinal accel. The heuristic is
the holonomic obstacle distance divided by v_max.

The search itself is the C++ translation in kino_search.cpp (AVX2 sample
checks, OpenMP distance transform). The holonomic field is built once per map
and goal. A later call whose start has moved reuses the previous kinodynamic
path when a collision-checked shot reaches it.
"""

from __future__ import annotations

import ctypes
import subprocess
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from simulator.config import CELL_M, STEER_LIMIT_RAD, V_MAX, WHEELBASE_M
from simulator.maps import GridMap

N_THETA = 16
XY_RES = 0.50
STEP_M = 0.60
A_LAT = 6.0
A_LON = 8.0
INFLATION_M = 0.10
_MAX_PTS = 16384

_DIR = Path(__file__).resolve().parent
_SRC = _DIR / "kino_search.cpp"
_SO = _DIR / "libkino_search.so"
_LIB = None


def describe() -> dict:
    return {
        "method": "kinodynamic",
        "backend": "c++ -O3 -march=native AVX2",
        "heuristic_weight": 1.0,
        "a_lat": A_LAT,
        "a_lon": A_LON,
        "theta_bins": N_THETA,
        "speed_bins": [-1.5, -0.7, 0.0, 0.7, 1.5, 2.4, 3.4, 4.4, 5.0],
        "step_m": STEP_M,
        "xy_res_m": XY_RES,
        "inflation_m": INFLATION_M,
        "wheelbase_m": WHEELBASE_M,
        "steer_max": STEER_LIMIT_RAD,
        "v_max": V_MAX,
        "cell_m": CELL_M,
    }


@dataclass
class KinoResult:
    poly: np.ndarray
    speed: np.ndarray
    time_s: float
    expansions: int
    corridor_m: float


def _build() -> str:
    cmd = [
        "g++",
        "-O3",
        "-march=native",
        "-fopenmp",
        "-shared",
        "-fPIC",
        "-std=c++17",
        "-fno-math-errno",
        "-fno-trapping-math",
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


def _load():
    global _LIB
    if _LIB is not None and _SO.exists() and _SO.stat().st_mtime >= _SRC.stat().st_mtime:
        return _LIB
    if not _SO.exists() or _SO.stat().st_mtime < _SRC.stat().st_mtime:
        status = _build()
        if status != "ok":
            raise RuntimeError(status)
    lib = ctypes.CDLL(str(_SO))
    lib.kino_solve.argtypes = [
        ctypes.POINTER(ctypes.c_float),
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_char_p,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
        ctypes.c_int,
        ctypes.POINTER(ctypes.c_int),
        ctypes.POINTER(ctypes.c_double),
        ctypes.POINTER(ctypes.c_double),
    ]
    lib.kino_solve.restype = ctypes.c_int
    lib.kino_clear_warm.argtypes = []
    lib.kino_clear_warm.restype = None
    lib.kino_primitive_count.argtypes = []
    lib.kino_primitive_count.restype = ctypes.c_int
    _LIB = lib
    return lib


def clear_warm() -> None:
    """Drop the previous kinodynamic path. The distance field stays."""
    _load().kino_clear_warm()


def kinodynamic_path(grid: GridMap, pose, goal: tuple[int, int]) -> KinoResult | None:
    """Time-optimal coarse kinodynamic path from the belief pose to the goal cell."""
    lib = _load()
    clearance = np.ascontiguousarray(grid.clearance, dtype=np.float32)
    out_x = np.empty(_MAX_PTS, dtype=np.float64)
    out_y = np.empty(_MAX_PTS, dtype=np.float64)
    out_v = np.empty(_MAX_PTS, dtype=np.float64)
    expansions = ctypes.c_int(0)
    travel = ctypes.c_double(0.0)
    corridor = ctypes.c_double(0.0)
    name = grid.name.encode("utf-8")
    count = lib.kino_solve(
        clearance.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        int(grid.height),
        int(grid.width),
        int(goal[0]),
        int(goal[1]),
        name,
        float(pose.x),
        float(pose.y),
        float(pose.yaw),
        float(pose.v),
        out_x.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        out_y.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        out_v.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        _MAX_PTS,
        ctypes.byref(expansions),
        ctypes.byref(travel),
        ctypes.byref(corridor),
    )
    if count < 2:
        return None
    poly = np.column_stack([out_x[:count], out_y[:count]]).copy()
    speed = out_v[:count].copy()
    return KinoResult(
        poly=poly,
        speed=speed,
        time_s=float(travel.value),
        expansions=int(expansions.value),
        corridor_m=float(corridor.value),
    )
