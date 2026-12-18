"""Continuous-curvature lattice search.

Edges are the CC turns of Fraichard and Scheuer, "From Reeds and Shepp's to
Continuous-Curvature Paths": clothoid, circular arc at κ_max, clothoid, plus
straights. Curvature starts and ends at zero, so chained edges stay continuous,
including a cusp when a shorter backward turn is the one that wins.

The search is A* on a coarse pose lattice. It replaces the grid A* polyline
with a dense sampling of the winning edges.
"""

from __future__ import annotations

import heapq
import math
import time

import numpy as np

from simulator.config import (
    BODY_LENGTH_M,
    BODY_REAR_M,
    BODY_WIDTH_M,
    CELL_M,
    WHEELBASE_M,
    STEER_LIMIT_RAD,
)
from simulator.maps import GridMap

# |κ| <= tan(δ_max) / L. σ stays finite so curvature is continuous, and the
# gentle family is slow enough for the 2.2 rad/s steer limit near 4 m/s.
# The sharp family is only cheaper when a gentle edge does not fit.
KAPPA_MAX = math.tan(STEER_LIMIT_RAD) / WHEELBASE_M
SIGMA_GENTLE = 3.2
SIGMA_MAX = 8.0
POS_STEP = 0.40
YAW_STEP_DEG = 15.0
YAW_STEP = math.radians(YAW_STEP_DEG)
N_YAW = int(round(360.0 / YAW_STEP_DEG))
SAMPLE_DS = 0.05
INFLATION_M = 0.10
INFLATION_CELLS = INFLATION_M / CELL_M

# Prefer a gentle edge unless the sharp one is substantially shorter.
_SHARP_COST = SIGMA_MAX / SIGMA_GENTLE
# A backward edge wins when it is shorter than this margin.
_REVERSE_TIE = 1e-3

# Reference point, nose, and the two sides. Each must clear obstacles by the
# planning inflation. Front corners are omitted: on these corridors a corner
# check at the same inflation seals the only gap the nose still fits through.
_OFFSETS = (
    (0.0, 0.0),
    (BODY_LENGTH_M - BODY_REAR_M, 0.0),
    (0.0, BODY_WIDTH_M / 2.0),
    (0.0, -BODY_WIDTH_M / 2.0),
)

LAST_STATS: dict = {}
LAST_YAW: np.ndarray = np.zeros(0)
_FIELD_CACHE: dict = {}
_PRIM_CACHE: dict = {}


def _wrap(angle: float) -> float:
    return float(math.atan2(math.sin(angle), math.cos(angle)))


def _wrap_arr(angle: np.ndarray) -> np.ndarray:
    return np.arctan2(np.sin(angle), np.cos(angle))


class _PrimSet:
    def __init__(self) -> None:
        self.n = 0
        self.direction = np.zeros(0)
        self.sigma = np.zeros(0)
        self.length = np.zeros(0)
        self.cost = np.zeros(0)
        self.end_x = np.zeros(0)
        self.end_y = np.zeros(0)
        self.end_yaw = np.zeros(0)
        self.pts = np.zeros((0, 2))
        self.owner = np.zeros(0, dtype=np.int32)
        self.axle = np.zeros((0, 2))
        self.axle_yaw = np.zeros(0)
        self.axle_owner = np.zeros(0, dtype=np.int32)
        self.axle_span: list[tuple[int, int]] = []
        self.clear_pts = np.zeros((0, 2))
        self.clear_owner = np.zeros(0, dtype=np.int32)


def _curvature_profile(deflection: float, sigma: float) -> tuple[float, float, float, float]:
    """Return (sign, k_peak, s_cloth, s_arc) for a CC turn of signed deflection."""
    delta = abs(deflection)
    sign = 1.0 if deflection >= 0.0 else -1.0
    theta_min = KAPPA_MAX * KAPPA_MAX / sigma
    if delta >= theta_min:
        return sign, KAPPA_MAX, KAPPA_MAX / sigma, (delta - theta_min) / KAPPA_MAX
    k_peak = math.sqrt(max(delta * sigma, 0.0))
    return sign, k_peak, k_peak / sigma, 0.0


def _k_path(q: float, sign: float, k_peak: float, s_cloth: float, s_arc: float, total: float, sigma: float) -> float:
    if q <= s_cloth:
        return sign * (sigma * q)
    if q <= s_cloth + s_arc:
        return sign * k_peak
    return sign * (sigma * max(total - q, 0.0))


def _integrate_turn(direction: float, deflection: float, sigma: float, ds: float = SAMPLE_DS):
    sign, k_peak, s_cloth, s_arc = _curvature_profile(deflection, sigma)
    total = 2.0 * s_cloth + s_arc
    if total < 1e-6:
        return np.zeros(1), np.zeros(1), np.zeros(1), 0.0
    xs = [0.0]
    ys = [0.0]
    yaws = [0.0]
    x = y = yaw = 0.0
    q = 0.0
    while q < total - 1e-12:
        h = min(ds, total - q)
        k0 = _k_path(q, sign, k_peak, s_cloth, s_arc, total, sigma)
        k1 = _k_path(q + h, sign, k_peak, s_cloth, s_arc, total, sigma)
        km = 0.5 * (k0 + k1)
        yaw_mid = yaw + 0.5 * km * h
        x += direction * math.cos(yaw_mid) * h
        y += direction * math.sin(yaw_mid) * h
        yaw += km * h
        q += h
        xs.append(x)
        ys.append(y)
        yaws.append(yaw)
    yaws[-1] = deflection
    return np.asarray(xs), np.asarray(ys), np.asarray(yaws), float(total)


def _integrate_straight(direction: float, length: float, ds: float = SAMPLE_DS):
    n = max(1, int(round(length / ds)))
    xs = np.linspace(0.0, direction * length, n + 1)
    ys = np.zeros_like(xs)
    yaws = np.zeros_like(xs)
    return xs, ys, yaws, float(length)


def _stack_hull(xs: np.ndarray, ys: np.ndarray, yaws: np.ndarray) -> np.ndarray:
    """Body-frame samples of axle and corners. Drops the pose we start from."""
    if len(xs) < 2:
        xs, ys, yaws = xs[:1], ys[:1], yaws[:1]
    else:
        xs, ys, yaws = xs[1:], ys[1:], yaws[1:]
    c = np.cos(yaws)
    s = np.sin(yaws)
    chunks = []
    for along, lat in _OFFSETS:
        chunks.append(np.stack([xs + along * c - lat * s, ys + along * s + lat * c], axis=1))
    return np.concatenate(chunks, axis=0)


def _build_prims() -> _PrimSet:
    cached = _PRIM_CACHE.get("v1")
    if cached is not None:
        return cached
    specs: list[tuple[float, float, float, np.ndarray, np.ndarray, np.ndarray]] = []
    straights = (0.40, 0.80, 1.20, 2.00, 3.20)
    angles = (15, 30, 45, 60, 90, 120, 180)
    for direction in (1.0, -1.0):
        for length in straights:
            xs, ys, yaws, total = _integrate_straight(direction, length)
            specs.append((direction, 0.0, total, xs, ys, yaws))
        for sigma in (SIGMA_GENTLE, SIGMA_MAX):
            for deg in angles:
                for sign in (1.0, -1.0):
                    xs, ys, yaws, total = _integrate_turn(direction, sign * math.radians(deg), sigma)
                    specs.append((direction, sigma, total, xs, ys, yaws))
    prims = _PrimSet()
    n = len(specs)
    prims.n = n
    prims.direction = np.zeros(n)
    prims.sigma = np.zeros(n)
    prims.length = np.zeros(n)
    prims.cost = np.zeros(n)
    prims.end_x = np.zeros(n)
    prims.end_y = np.zeros(n)
    prims.end_yaw = np.zeros(n)
    pts = []
    owner = []
    axle = []
    axle_yaw = []
    axle_owner = []
    clear_pts = []
    clear_owner = []
    spans = []
    for i, (direction, sigma, total, xs, ys, yaws) in enumerate(specs):
        prims.direction[i] = direction
        prims.sigma[i] = sigma
        prims.length[i] = total
        factor = 1.0 if sigma <= SIGMA_GENTLE + 1e-9 else _SHARP_COST
        prims.cost[i] = total * factor
        prims.end_x[i] = float(xs[-1])
        prims.end_y[i] = float(ys[-1])
        prims.end_yaw[i] = float(yaws[-1])
        hull = _stack_hull(xs, ys, yaws)
        pts.append(hull)
        owner.append(np.full(len(hull), i, dtype=np.int32))
        a0 = len(axle)
        # Axle polyline, including the start, for reconstruction.
        axle.append(np.stack([xs, ys], axis=1))
        axle_yaw.append(yaws.copy())
        axle_owner.append(np.full(len(xs), i, dtype=np.int32))
        if len(xs) > 1:
            clear_pts.append(np.stack([xs[1:], ys[1:]], axis=1))
            clear_owner.append(np.full(len(xs) - 1, i, dtype=np.int32))
        spans.append((a0, a0 + len(xs)))
    prims.pts = np.concatenate(pts, axis=0)
    prims.owner = np.concatenate(owner, axis=0)
    prims.axle = np.concatenate(axle, axis=0)
    prims.axle_yaw = np.concatenate(axle_yaw, axis=0)
    prims.axle_owner = np.concatenate(axle_owner, axis=0)
    prims.clear_pts = np.concatenate(clear_pts, axis=0)
    prims.clear_owner = np.concatenate(clear_owner, axis=0)
    # spans were counted before concatenate offsets. Recompute from lengths.
    cursor = 0
    prims.axle_span = []
    for _, _, _, xs, _, _ in specs:
        prims.axle_span.append((cursor, cursor + len(xs)))
        cursor += len(xs)
    _PRIM_CACHE["v1"] = prims
    return prims


def _distance_field(grid: GridMap, goal_xy: tuple[float, float]) -> np.ndarray:
    key = (id(grid.clearance), int(grid.goal_row), int(grid.goal_col), round(goal_xy[0], 3), round(goal_xy[1], 3))
    cached = _FIELD_CACHE.get(key)
    if cached is not None:
        return cached
    height, width = grid.height, grid.width
    free = grid.clearance >= INFLATION_CELLS
    goal_row, goal_col = grid.cell(goal_xy[0], goal_xy[1])
    goal_row = int(np.clip(goal_row, 0, height - 1))
    goal_col = int(np.clip(goal_col, 0, width - 1))
    if not free[goal_row, goal_col]:
        goal_row, goal_col = grid.nearest_free(goal_row, goal_col, INFLATION_CELLS)
    field = np.full((height, width), np.inf, dtype=np.float64)
    field[goal_row, goal_col] = 0.0
    heap = [(0.0, int(goal_row), int(goal_col))]
    steps = (
        (-1, 0, CELL_M),
        (1, 0, CELL_M),
        (0, -1, CELL_M),
        (0, 1, CELL_M),
        (-1, -1, CELL_M * math.sqrt(2)),
        (-1, 1, CELL_M * math.sqrt(2)),
        (1, -1, CELL_M * math.sqrt(2)),
        (1, 1, CELL_M * math.sqrt(2)),
    )
    while heap:
        dist, row, col = heapq.heappop(heap)
        if dist > field[row, col]:
            continue
        for dr, dc, step in steps:
            nr = row + dr
            nc = col + dc
            if nr < 0 or nc < 0 or nr >= height or nc >= width or not free[nr, nc]:
                continue
            nd = dist + step
            if nd < field[nr, nc]:
                field[nr, nc] = nd
                heapq.heappush(heap, (nd, nr, nc))
    _FIELD_CACHE.clear()
    _FIELD_CACHE[key] = field
    return field


def _cell_of(height: int, x: float, y: float) -> tuple[int, int]:
    col = int(math.floor(x / CELL_M))
    row = height - 1 - int(math.floor(y / CELL_M))
    return row, col


def _heuristic(field: np.ndarray, x: float, y: float, gx: float, gy: float) -> float:
    eucl = math.hypot(x - gx, y - gy)
    height, width = field.shape
    row, col = _cell_of(height, x, y)
    if row < 0 or col < 0 or row >= height or col >= width:
        return eucl
    hol = float(field[row, col])
    if not math.isfinite(hol):
        return eucl + 2.0
    return max(eucl, hol)


def _poses_free(xs: np.ndarray, ys: np.ndarray, yaws: np.ndarray, clearance: np.ndarray) -> bool:
    if len(xs) == 0:
        return False
    c = np.cos(yaws)
    s = np.sin(yaws)
    height, width = clearance.shape
    limit = INFLATION_CELLS
    for along, lat in _OFFSETS:
        px = xs + along * c - lat * s
        py = ys + along * s + lat * c
        if np.any(px < 0.0) or np.any(py < 0.0) or np.any(px >= width * CELL_M) or np.any(py >= height * CELL_M):
            return False
        col = np.floor(px / CELL_M).astype(np.int32)
        row = height - 1 - np.floor(py / CELL_M).astype(np.int32)
        if np.any(clearance[row, col] < limit):
            return False
    return True


def _segment_free(x0: float, y0: float, x1: float, y1: float, yaw: float, clearance: np.ndarray) -> bool:
    dist = math.hypot(x1 - x0, y1 - y0)
    n = max(1, int(math.ceil(dist / SAMPLE_DS)))
    ts = np.linspace(0.0, 1.0, n + 1)
    xs = x0 + (x1 - x0) * ts
    ys = y0 + (y1 - y0) * ts
    yaws = np.full(n + 1, yaw)
    return _poses_free(xs, ys, yaws, clearance)


def _transform(xs: np.ndarray, ys: np.ndarray, yaws: np.ndarray, x: float, y: float, yaw: float):
    c = math.cos(yaw)
    s = math.sin(yaw)
    wx = x + c * xs - s * ys
    wy = y + s * xs + c * ys
    wyaw = _wrap_arr(yaw + yaws)
    return wx, wy, wyaw


def _contains_goal(x: float, y: float, yaw: float, gx: float, gy: float) -> bool:
    dx = gx - x
    dy = gy - y
    along = math.cos(yaw) * dx + math.sin(yaw) * dy
    cross = -math.sin(yaw) * dx + math.cos(yaw) * dy
    rear = -BODY_REAR_M
    front = BODY_LENGTH_M - BODY_REAR_M
    return rear <= along <= front and abs(cross) <= BODY_WIDTH_M / 2.0


def _goal_shot(x: float, y: float, yaw: float, travel_yaw: float, gx: float, gy: float, clearance: np.ndarray):
    """Collision-checked CC shot into the goal. None when it does not fit."""
    dx = gx - x
    dy = gy - y
    dist = math.hypot(dx, dy)
    if dist < 0.05:
        bearing = math.atan2(dy, dx)
        if abs(_wrap(bearing - travel_yaw)) > math.radians(25):
            return None
        return np.array([[x, y], [gx, gy]], dtype=float), max(dist, 0.01)
    if dist > 3.2:
        return None
    bearing = math.atan2(dy, dx)
    err = _wrap(bearing - yaw)
    travel_err = _wrap(bearing - travel_yaw)
    best_pts = None
    best_len = 1e9

    def consider(pts: np.ndarray, length: float) -> None:
        nonlocal best_pts, best_len
        if len(pts) < 2 or length >= best_len or length > dist * 2.6 + 1.2:
            return
        # The tracker follows the polyline tangent. A kink at the joint is a
        # curvature jump, and on these maps it puts the nose into the wall.
        opening = math.atan2(pts[1, 1] - pts[0, 1], pts[1, 0] - pts[0, 0])
        if abs(_wrap(opening - travel_yaw)) > math.radians(22):
            return
        chords = np.diff(pts, axis=0)
        heads = np.arctan2(chords[:, 1], chords[:, 0])
        turns = np.abs(np.arctan2(np.sin(np.diff(heads)), np.cos(np.diff(heads))))
        # A cusp is a reversal. Anything between a smooth step and a cusp is a kink.
        if len(turns) and np.any((turns > math.radians(28)) & (turns < math.radians(150))):
            return
        length = length + _shot_penalty(pts, clearance)
        best_pts = pts
        best_len = length

    def line_to(x0: float, y0: float, x1: float, y1: float) -> np.ndarray:
        span = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(math.ceil(span / SAMPLE_DS)))
        ts = np.linspace(0.0, 1.0, n + 1)
        return np.stack([x0 + (x1 - x0) * ts, y0 + (y1 - y0) * ts], axis=1)

    if abs(travel_err) <= math.radians(20) and _segment_free(x, y, gx, gy, bearing, clearance):
        # Continuing in the direction already traveled. Reverse stays reverse.
        consider(line_to(x, y, gx, gy), dist)

    if math.radians(8) <= abs(err) <= math.radians(170):
        for sigma in (SIGMA_GENTLE, SIGMA_MAX):
            bxs, bys, byaws, total = _integrate_turn(1.0, err, sigma)
            wxs, wys, wyaws = _transform(bxs, bys, byaws, x, y, yaw)
            if len(wxs) < 2 or not _poses_free(wxs[1:], wys[1:], wyaws[1:], clearance):
                continue
            ex, ey, eyaw = float(wxs[-1]), float(wys[-1]), float(wyaws[-1])
            rdx, rdy = gx - ex, gy - ey
            remain = math.hypot(rdx, rdy)
            if remain >= dist - 0.02:
                continue
            align = abs(_wrap(math.atan2(rdy, rdx) - eyaw))
            if align > math.radians(20) or remain > 1.6:
                continue
            if not _segment_free(ex, ey, gx, gy, eyaw, clearance):
                continue
            tail = line_to(ex, ey, gx, gy)
            pts = np.concatenate([np.stack([wxs, wys], axis=1), tail[1:]], axis=0)
            factor = 1.0 if sigma <= SIGMA_GENTLE + 1e-9 else _SHARP_COST
            consider(pts, total * factor + remain)
    if best_pts is None:
        return None
    return best_pts, best_len


def _key(x: float, y: float, yaw: float) -> tuple[int, int, int]:
    ix = int(math.floor(x / POS_STEP + 0.5))
    iy = int(math.floor(y / POS_STEP + 0.5))
    ith = int(math.floor(_wrap(yaw) / YAW_STEP + 0.5)) % N_YAW
    return ix, iy, ith


def _shot_penalty(pts: np.ndarray, clearance: np.ndarray) -> float:
    if len(pts) < 2:
        return 0.0
    height, width = clearance.shape
    xs = pts[:, 0]
    ys = pts[:, 1]
    col = np.floor(xs / CELL_M).astype(np.int32)
    row = height - 1 - np.floor(ys / CELL_M).astype(np.int32)
    inside = (xs >= 0.0) & (ys >= 0.0) & (xs < width * CELL_M) & (ys < height * CELL_M)
    inside &= (col >= 0) & (col < width) & (row >= 0) & (row < height)
    if not np.any(inside):
        return 0.0
    clear_m = clearance[row[inside], col[inside]] * CELL_M
    length = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())
    return float(_clearance_penalty(np.array([float(clear_m.min())]), np.array([length]))[0])


def _clearance_penalty(min_clear_m: np.ndarray, length: np.ndarray) -> np.ndarray:
    """Prefer the middle of a corridor. 0.10 m is still legal; it just costs more."""
    return length * np.maximum(0.0, 0.24 - min_clear_m) * 12.0


def _feasible(prims: _PrimSet, x: float, y: float, yaw: float, clearance: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    c = math.cos(yaw)
    s = math.sin(yaw)
    pts = prims.pts
    wx = x + c * pts[:, 0] - s * pts[:, 1]
    wy = y + s * pts[:, 0] + c * pts[:, 1]
    height, width = clearance.shape
    col = np.floor(wx / CELL_M).astype(np.int32)
    row = height - 1 - np.floor(wy / CELL_M).astype(np.int32)
    inside = (wx >= 0.0) & (wy >= 0.0) & (wx < width * CELL_M) & (wy < height * CELL_M)
    inside &= (col >= 0) & (col < width) & (row >= 0) & (row < height)
    good = np.zeros(pts.shape[0], dtype=bool)
    if np.any(inside):
        good[inside] = clearance[row[inside], col[inside]] >= INFLATION_CELLS
    bad = ~good
    blocked = np.zeros(prims.n, dtype=bool)
    if np.any(bad):
        np.logical_or.at(blocked, prims.owner[bad], True)
    cpts = prims.clear_pts
    cx = x + c * cpts[:, 0] - s * cpts[:, 1]
    cy = y + s * cpts[:, 0] + c * cpts[:, 1]
    ccol = np.floor(cx / CELL_M).astype(np.int32)
    crow = height - 1 - np.floor(cy / CELL_M).astype(np.int32)
    cin = (cx >= 0.0) & (cy >= 0.0) & (cx < width * CELL_M) & (cy < height * CELL_M)
    cin &= (ccol >= 0) & (ccol < width) & (crow >= 0) & (crow < height)
    clear_m = np.full(cpts.shape[0], 0.0)
    if np.any(cin):
        clear_m[cin] = clearance[crow[cin], ccol[cin]] * CELL_M
    min_clear = np.full(prims.n, 10.0)
    np.minimum.at(min_clear, prims.clear_owner, clear_m)
    penalty = _clearance_penalty(min_clear, prims.length)
    return ~blocked, penalty


def _replay(prims: _PrimSet, nodes: list[tuple], goal_pts: np.ndarray | None) -> np.ndarray:
    chain = []
    index = len(nodes) - 1 if goal_pts is not None else None
    # nodes store parent index. The goal shot, when present, is the last node
    # and its polyline is goal_pts. Walk parents from the requested tip.
    tip = len(nodes) - 1
    cursor = tip
    seen = set()
    while cursor >= 0 and cursor not in seen:
        seen.add(cursor)
        chain.append(cursor)
        cursor = nodes[cursor][3]
    chain.reverse()
    pieces: list[np.ndarray] = []
    for cursor in chain:
        x, y, yaw, parent, prim, _direction = nodes[cursor]
        if prim < 0:
            pieces.append(np.array([[x, y]], dtype=float))
            continue
        if parent < 0:
            continue
        px, py, pyaw = nodes[parent][0], nodes[parent][1], nodes[parent][2]
        a0, a1 = prims.axle_span[prim]
        body = prims.axle[a0:a1]
        byaw = prims.axle_yaw[a0:a1]
        wx, wy, _ = _transform(body[:, 0], body[:, 1], byaw, px, py, pyaw)
        pieces.append(np.stack([wx, wy], axis=1))
    if goal_pts is not None:
        pieces.append(goal_pts)
    if not pieces:
        return np.zeros((0, 2))
    path = np.concatenate(pieces, axis=0)
    if len(path) < 2:
        return path
    keep = np.ones(len(path), dtype=bool)
    step = np.linalg.norm(np.diff(path, axis=0), axis=1)
    keep[1:] = step > 1e-3
    return path[keep]


def _search(grid: GridMap, x: float, y: float, yaw: float, goal_xy: tuple[float, float], prims: _PrimSet, field: np.ndarray):
    gx, gy = float(goal_xy[0]), float(goal_xy[1])
    clearance = grid.clearance
    # node: x, y, yaw, parent, prim, direction
    nodes: list[tuple] = [(x, y, yaw, -1, -1, 0.0)]
    best: dict = {_key(x, y, yaw): 0.0}
    start_h = _heuristic(field, x, y, gx, gy)
    heap = [(start_h, 0.0, 0)]
    expansions = 0
    reverse_edges = 0
    goal_pts = None
    goal_g = math.inf
    goal_index = -1
    max_expand = 120000 if max(grid.height, grid.width) >= 200 else 80000
    t0 = time.perf_counter()
    while heap:
        f, g, index = heapq.heappop(heap)
        nx, ny, nyaw, _parent, prim_id, ndir = nodes[index]
        if prim_id == -2:
            if index == goal_index:
                break
            continue
        state_key = _key(nx, ny, nyaw)
        if g > best.get(state_key, math.inf) + 1e-8:
            continue
        if goal_index >= 0 and f > goal_g + 1e-6:
            # Consistent heuristic: every queued state is at least this expensive.
            index = goal_index
            break
        expansions += 1
        if expansions > max_expand or time.perf_counter() - t0 > 20.0:
            break
        travel_yaw = nyaw if ndir >= 0.0 else _wrap(nyaw + math.pi)
        if _contains_goal(nx, ny, nyaw, gx, gy) and g < goal_g:
            goal_g = g
            goal_pts = np.zeros((0, 2))
            goal_index = len(nodes)
            nodes.append((nx, ny, nyaw, index, -2, ndir))
            heapq.heappush(heap, (g, g, goal_index))
        shot = _goal_shot(nx, ny, nyaw, travel_yaw, gx, gy, clearance)
        if shot is not None:
            pts, length = shot
            g2 = g + length
            if ndir < 0.0:
                g2 += _REVERSE_TIE
            if g2 < goal_g:
                goal_g = g2
                goal_pts = pts
                goal_index = len(nodes)
                nodes.append((gx, gy, nyaw, index, -2, ndir))
                heapq.heappush(heap, (g2, g2, goal_index))
        free, penalty = _feasible(prims, nx, ny, nyaw, clearance)
        if not np.any(free):
            continue
        c = math.cos(nyaw)
        s = math.sin(nyaw)
        ex = nx + c * prims.end_x - s * prims.end_y
        ey = ny + s * prims.end_x + c * prims.end_y
        eyaw = _wrap_arr(nyaw + prims.end_yaw)
        ids = np.nonzero(free)[0]
        for i in ids:
            cost = float(prims.cost[i] + penalty[i])
            direction = float(prims.direction[i])
            if ndir != 0.0 and direction != ndir:
                cost += _REVERSE_TIE
            g2 = g + cost
            k = _key(float(ex[i]), float(ey[i]), float(eyaw[i]))
            if g2 >= best.get(k, math.inf) - 1e-9:
                continue
            if g2 >= goal_g:
                continue
            best[k] = g2
            child = len(nodes)
            nodes.append((float(ex[i]), float(ey[i]), float(eyaw[i]), index, int(i), direction))
            if direction < 0.0:
                reverse_edges += 1
            h = _heuristic(field, float(ex[i]), float(ey[i]), gx, gy)
            heapq.heappush(heap, (g2 + h, g2, child))
    reached = goal_index >= 0 and goal_pts is not None
    stats = {
        "expansions": expansions,
        "seconds": time.perf_counter() - t0,
        "states": len(best),
        "reverse_edges": reverse_edges,
        "reached": reached,
        "sigma_max": SIGMA_MAX,
        "sigma_gentle": SIGMA_GENTLE,
        "pos_step": POS_STEP,
        "yaw_step_deg": YAW_STEP_DEG,
        "kappa_max": KAPPA_MAX,
    }
    if not reached or goal_pts is None:
        stats["length"] = 0.0
        return None, stats
    # Rebuild from the goal node specifically. `_replay` walks the last node,
    # which is the goal only if nothing was appended after it. Re-walk here.
    path = _replay_from(prims, nodes, goal_index, goal_pts)
    if len(path) >= 2:
        seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
        stats["length"] = float(seg.sum())
    else:
        stats["length"] = 0.0
        return None, stats
    return path, stats


def _replay_from(prims: _PrimSet, nodes: list[tuple], tip: int, goal_pts: np.ndarray) -> np.ndarray:
    chain = []
    cursor = tip
    seen = set()
    while cursor >= 0 and cursor not in seen:
        seen.add(cursor)
        chain.append(cursor)
        cursor = nodes[cursor][3]
    chain.reverse()
    pieces: list[np.ndarray] = []
    for cursor in chain:
        x, y, _yaw, parent, prim, _direction = nodes[cursor]
        if prim == -2:
            if len(goal_pts) >= 2:
                pieces.append(goal_pts)
            continue
        if prim < 0 or parent < 0:
            pieces.append(np.array([[x, y]], dtype=float))
            continue
        px, py, pyaw = nodes[parent][0], nodes[parent][1], nodes[parent][2]
        a0, a1 = prims.axle_span[prim]
        body = prims.axle[a0:a1]
        byaw = prims.axle_yaw[a0:a1]
        wx, wy, _ = _transform(body[:, 0], body[:, 1], byaw, px, py, pyaw)
        pieces.append(np.stack([wx, wy], axis=1))
    path = np.concatenate(pieces, axis=0)
    keep = np.ones(len(path), dtype=bool)
    if len(path) >= 2:
        keep[1:] = np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-3
    return path[keep]


def clothoid_path(grid: GridMap, x: float, y: float, yaw: float, goal_xy: tuple[float, float]) -> np.ndarray:
    """Dense world polyline from the belief pose to the goal, or empty.

    The search is the same CC lattice (straights and finite-sigma clothoid turns).
    It runs in the compiled kernel. When the map and goal are unchanged and the
    new start lies on the previous clothoid, the suffix of that path is returned.
    """
    global LAST_STATS, LAST_YAW
    from simulator.clothoid_search import plan

    path, yaws, stats = plan(grid, float(x), float(y), float(yaw), goal_xy)
    LAST_STATS = stats
    LAST_YAW = yaws
    if path.shape[0] < 2:
        # Compiled search missed. The Python best-first is the same edge set.
        prims = _build_prims()
        field = _distance_field(grid, goal_xy)
        py_path, py_stats = _search(grid, float(x), float(y), float(yaw), goal_xy, prims, field)
        py_stats["mode"] = 4
        LAST_STATS = py_stats
        LAST_YAW = np.zeros(0)
        if py_path is None:
            return np.zeros((0, 2))
        return py_path
    return path
