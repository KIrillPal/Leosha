"""Hybrid A* global trajectory (Dolgov, Thrun, Montemerlo, Diebel).

Search state is the discretized (x, y, theta, direction). Each node stores the
continuous rear-axle pose reached by a bicycle / Ackermann primitive. The
heuristic is the maximum of a holonomic obstacle-aware Dijkstra distance and a
nonholonomic Reeds-Shepp length. An analytic Reeds-Shepp shot connects to the
goal pose. The result is a world-frame polyline for the local tracker.

Grid A* stays available as the other global mode.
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
    STEER_LIMIT_RAD,
    WHEELBASE_M,
)
from simulator.maps import GridMap

# Coarse enough for the 256x256 map, fine enough for the local tracker.
YAW_RES_DEG = 12.0
STEP_M = 0.40
XY_RES_M = 0.25
INFLATION_M = 0.10
# Minimum turning radius at the steer limit. Reeds-Shepp uses this radius.
RHO = WHEELBASE_M / math.tan(STEER_LIMIT_RAD)

_STEERS = (-STEER_LIMIT_RAD, -0.25, 0.0, 0.25, STEER_LIMIT_RAD)
_KAPPA = tuple(math.tan(steer) / WHEELBASE_M for steer in _STEERS)
_SUB_M = 0.10
_N_SUB = max(1, int(round(STEP_M / _SUB_M)))
_YAW_RES = math.radians(YAW_RES_DEG)
_N_YAW = max(4, int(round(2.0 * math.pi / _YAW_RES)))
_YAW_RES = 2.0 * math.pi / _N_YAW

# Dolgov-style penalties. Reverse stays available, forward is preferred so the
# polyline the tracker follows does not fold back on itself.
_BACK_COST = 2.4
_SWITCH_COST = 3.5
_STEER_COST = 0.35
_STEER_CHANGE = 0.9
_CLEAR_WANT = 0.34
_CLEAR_GAIN = 1.4
_H_WEIGHT = 1.55
_SHOT_M = 4.5
_EXPAND_CAP = 160000
_TIME_CAP_S = 2.5
_ZERO = 1e-6

_FRONT = BODY_LENGTH_M - BODY_REAR_M
_HALF = BODY_WIDTH_M * 0.5
# Points whose clearance must stay above the planning inflation.
_HULL = (
    (0.0, 0.0),
    (_FRONT, 0.0),
    (-BODY_REAR_M, 0.0),
    (_FRONT, _HALF),
    (_FRONT, -_HALF),
    (-BODY_REAR_M, _HALF),
    (-BODY_REAR_M, -_HALF),
    (0.5 * (_FRONT - BODY_REAR_M), _HALF),
    (0.5 * (_FRONT - BODY_REAR_M), -_HALF),
)

_NEIGH = (
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, math.sqrt(2.0)),
    (-1, 1, math.sqrt(2.0)),
    (1, -1, math.sqrt(2.0)),
    (1, 1, math.sqrt(2.0)),
)

# Filled by the latest call so a closed-loop run can be diagnosed.
last_stats: dict = {}


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _mod2pi(angle: float) -> float:
    angle = angle % (2.0 * math.pi)
    if angle > math.pi:
        angle -= 2.0 * math.pi
    return angle


def _polar(x: float, y: float) -> tuple[float, float]:
    return math.hypot(x, y), math.atan2(y, x)


def _tau_omega(u: float, v: float, xi: float, eta: float, phi: float) -> tuple[float, float]:
    delta = _mod2pi(u - v)
    a_coef = math.sin(u) - math.sin(delta)
    b_coef = math.cos(u) - math.cos(delta) - 1.0
    t1 = math.atan2(eta * a_coef - xi * b_coef, xi * a_coef + eta * b_coef)
    t2 = 2.0 * (math.cos(delta) - math.cos(v) - math.cos(u)) + 2.0
    tau = _mod2pi(t1 + math.pi) if t2 < 0.0 else _mod2pi(t1)
    omega = _mod2pi(tau - u + v - phi)
    return tau, omega


def _lp_sp_lp(x: float, y: float, phi: float):
    u, t = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if t >= -_ZERO:
        v = _mod2pi(phi - t)
        if v >= -_ZERO:
            return t, u, v
    return None


def _lp_sp_rp(x: float, y: float, phi: float):
    u1, t1 = _polar(x + math.sin(phi), y - 1.0 - math.cos(phi))
    if u1 * u1 >= 4.0:
        u = math.sqrt(u1 * u1 - 4.0)
        theta = math.atan2(2.0, u)
        t = _mod2pi(t1 + theta)
        v = _mod2pi(t - phi)
        if t >= -_ZERO and v >= -_ZERO:
            return t, u, v
    return None


def _lp_rm_l(x: float, y: float, phi: float):
    u1, theta = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if u1 <= 4.0:
        u = -2.0 * math.asin(0.25 * u1)
        t = _mod2pi(theta + 0.5 * u + math.pi)
        v = _mod2pi(phi - t + u)
        if t >= -_ZERO and u <= _ZERO:
            return t, u, v
    return None


def _lp_rup_lum_rm(x: float, y: float, phi: float):
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho = 0.25 * (2.0 + math.sqrt(xi * xi + eta * eta))
    if rho <= 1.0:
        u = math.acos(rho)
        t, v = _tau_omega(u, -u, xi, eta, phi)
        if t >= -_ZERO and v <= _ZERO:
            return t, u, v
    return None


def _lp_rum_lum_rp(x: float, y: float, phi: float):
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho = (20.0 - xi * xi - eta * eta) / 16.0
    if 0.0 <= rho <= 1.0:
        u = -math.acos(rho)
        if u >= -0.5 * math.pi:
            t, v = _tau_omega(u, u, xi, eta, phi)
            if t >= -_ZERO and v >= -_ZERO:
                return t, u, v
    return None


def _lp_rm_sm_lm(x: float, y: float, phi: float):
    rho, theta = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if rho >= 2.0:
        radius = math.sqrt(rho * rho - 4.0)
        u = 2.0 - radius
        t = _mod2pi(theta + math.atan2(radius, -2.0))
        v = _mod2pi(phi - 0.5 * math.pi - t)
        if t >= -_ZERO and u <= _ZERO and v <= _ZERO:
            return t, u, v
    return None


def _lp_rm_sm_rm(x: float, y: float, phi: float):
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho, theta = _polar(-eta, xi)
    if rho >= 2.0:
        t = theta
        u = 2.0 - rho
        v = _mod2pi(t + 0.5 * math.pi - phi)
        if t >= -_ZERO and u <= _ZERO and v <= _ZERO:
            return t, u, v
    return None


def _lp_rm_s_lm_rp(x: float, y: float, phi: float):
    xi = x + math.sin(phi)
    eta = y - 1.0 - math.cos(phi)
    rho, _theta = _polar(xi, eta)
    if rho >= 2.0:
        u = 4.0 - math.sqrt(rho * rho - 4.0)
        if u <= _ZERO:
            t = _mod2pi(math.atan2((4.0 - u) * xi - 2.0 * eta, -2.0 * xi + (u - 4.0) * eta))
            v = _mod2pi(t - phi)
            if t >= -_ZERO and v >= -_ZERO:
                return t, u, v
    return None


def _consider(best: tuple[float, list] | None, segs: list[tuple[int, float]]):
    length = 0.0
    for _kind, seg in segs:
        length += abs(seg)
    if best is None or length + 1e-12 < best[0]:
        return (length, segs)
    return best


def _sym(best, fn, x, y, phi, base):
    """Timeflip / reflect symmetries of one left-handed formula."""
    samples = (
        (x, y, phi, False, False),
        (-x, y, -phi, True, False),
        (x, -y, -phi, False, True),
        (-x, -y, phi, True, True),
    )
    for sx, sy, sphi, flip, reflect in samples:
        got = fn(sx, sy, sphi)
        if got is None:
            continue
        segs = []
        for kind, seg in base(*got):
            if flip:
                seg = -seg
            if reflect:
                kind = -kind
            if abs(seg) > _ZERO:
                segs.append((kind, seg))
        if segs:
            best = _consider(best, segs)
    return best


def _best_reeds_shepp(x: float, y: float, phi: float) -> tuple[float, list] | None:
    """Shortest Reeds-Shepp word from the origin to a unit-radius goal pose."""
    best = None
    pi2 = 0.5 * math.pi

    def lsl(t, u, v):
        return [(1, t), (0, u), (1, v)]

    def lsr(t, u, v):
        return [(1, t), (0, u), (-1, v)]

    def lrl(t, u, v):
        return [(1, t), (-1, u), (1, v)]

    def lrlr_m(t, u, v):
        return [(1, t), (-1, u), (1, -u), (-1, v)]

    def lrlr_p(t, u, v):
        return [(1, t), (-1, u), (1, u), (-1, v)]

    def lrsl(t, u, v):
        return [(1, t), (-1, -pi2), (0, u), (1, v)]

    def lrsr(t, u, v):
        return [(1, t), (-1, -pi2), (0, u), (-1, v)]

    def lrslr(t, u, v):
        return [(1, t), (-1, -pi2), (0, u), (1, -pi2), (-1, v)]

    best = _sym(best, _lp_sp_lp, x, y, phi, lsl)
    best = _sym(best, _lp_sp_rp, x, y, phi, lsr)
    best = _sym(best, _lp_rm_l, x, y, phi, lrl)
    # CCC backwards: the same formula on the reversed pose, segments flipped.
    xb = x * math.cos(phi) + y * math.sin(phi)
    yb = x * math.sin(phi) - y * math.cos(phi)

    def lrl_back(t, u, v):
        return [(1, v), (-1, u), (1, t)]

    best = _sym(best, _lp_rm_l, xb, yb, phi, lrl_back)
    best = _sym(best, _lp_rup_lum_rm, x, y, phi, lrlr_m)
    best = _sym(best, _lp_rum_lum_rp, x, y, phi, lrlr_p)

    def lrsl_back(t, u, v):
        return [(1, v), (0, u), (-1, -pi2), (1, t)]

    def lrsr_back(t, u, v):
        return [(-1, v), (0, u), (-1, -pi2), (1, t)]

    best = _sym(best, _lp_rm_sm_lm, x, y, phi, lrsl)
    best = _sym(best, _lp_rm_sm_rm, x, y, phi, lrsr)
    best = _sym(best, _lp_rm_sm_lm, xb, yb, phi, lrsl_back)
    best = _sym(best, _lp_rm_sm_rm, xb, yb, phi, lrsr_back)
    best = _sym(best, _lp_rm_s_lm_rp, x, y, phi, lrslr)
    return best


def _integrate(x: float, y: float, yaw: float, segs: list[tuple[int, float]], rho: float, step: float):
    """Exact constant-curvature integration. Returns points and the final pose."""
    points = [(x, y)]
    for kind, length in segs:
        dist = length * rho
        pieces = max(1, int(math.ceil(abs(dist) / step)))
        ds = dist / pieces
        if kind == 0 or abs(ds) < 1e-12:
            for _ in range(pieces):
                x += ds * math.cos(yaw)
                y += ds * math.sin(yaw)
                points.append((x, y))
            continue
        kappa = kind / rho
        for _ in range(pieces):
            dth = kappa * ds
            x += (math.sin(yaw + dth) - math.sin(yaw)) / kappa
            y += (math.cos(yaw) - math.cos(yaw + dth)) / kappa
            yaw = _wrap(yaw + dth)
            points.append((x, y))
    return points, x, y, yaw


def reeds_shepp(sx: float, sy: float, syaw: float, gx: float, gy: float, gyaw: float, rho: float = RHO):
    """Analytic shortest Reeds-Shepp path. Length is in meters; None if no word fits."""
    dx = gx - sx
    dy = gy - sy
    c = math.cos(syaw)
    s = math.sin(syaw)
    x = (c * dx + s * dy) / rho
    y = (-s * dx + c * dy) / rho
    phi = _wrap(gyaw - syaw)
    if abs(x) < 1e-9 and abs(y) < 1e-9 and abs(phi) < 1e-9:
        return 0.0, []
    best = _best_reeds_shepp(x, y, phi)
    if best is None:
        return None
    length, segs = best
    return length * rho, segs


def _rs_length(sx, sy, syaw, gx, gy, gyaw) -> float:
    got = reeds_shepp(sx, sy, syaw, gx, gy, gyaw, RHO)
    if got is None:
        return math.hypot(gx - sx, gy - sy) + RHO * abs(_wrap(gyaw - syaw))
    return got[0]


def _yaw_index(yaw: float) -> int:
    yaw = _wrap(yaw)
    return int(math.floor((yaw + math.pi) / _YAW_RES + 1e-9)) % _N_YAW


def _holonomic(grid: GridMap, goal_xy: tuple[float, float], inflation: float) -> np.ndarray:
    """2D Dijkstra distance (meters) from the goal through the inflated grid."""
    height, width = grid.height, grid.width
    margin = inflation / CELL_M
    free = grid.clearance >= margin
    grow, gcol = grid.cell(goal_xy[0], goal_xy[1])
    grow = int(np.clip(grow, 0, height - 1))
    gcol = int(np.clip(gcol, 0, width - 1))
    free = free.copy()
    free[grow, gcol] = True
    dist = np.full((height, width), np.inf, dtype=np.float64)
    dist[grow, gcol] = 0.0
    heap = [(0.0, grow * width + gcol)]
    res = CELL_M
    while heap:
        base, packed = heapq.heappop(heap)
        row, col = divmod(packed, width)
        if base > dist[row, col]:
            continue
        for dr, dc, step in _NEIGH:
            nr = row + dr
            nc = col + dc
            if nr < 0 or nc < 0 or nr >= height or nc >= width or not free[nr, nc]:
                continue
            nd = base + step * res
            if nd < dist[nr, nc]:
                dist[nr, nc] = nd
                heapq.heappush(heap, (nd, nr * width + nc))
    return dist


def _approach_yaw(grid: GridMap, dist: np.ndarray, sx: float, sy: float, gx: float, gy: float) -> float:
    """Heading of the holonomic path as it enters the goal."""
    x, y = sx, sy
    heading = math.atan2(gy - sy, gx - sx)
    width = grid.width
    height = grid.height
    seen = 0
    while seen < height * width:
        seen += 1
        col = int(x / CELL_M)
        row = height - 1 - int(y / CELL_M)
        if row < 0 or col < 0 or row >= height or col >= width:
            break
        if dist[row, col] <= CELL_M * 0.51:
            break
        best = None
        best_d = dist[row, col]
        for dr, dc, _step in _NEIGH:
            nr, nc = row + dr, col + dc
            if nr < 0 or nc < 0 or nr >= height or nc >= width:
                continue
            if dist[nr, nc] < best_d - 1e-9:
                best_d = dist[nr, nc]
                best = (nr, nc)
        if best is None:
            break
        nx, ny = grid.world(*best)
        heading = math.atan2(ny - y, nx - x)
        x, y = nx, ny
        if math.hypot(gx - x, gy - y) < 0.15:
            break
    return heading


class _World:
    """Clearance lookups and the inflated footprint test."""

    def __init__(self, grid: GridMap, inflation: float) -> None:
        self.grid = grid
        self.inflation = inflation
        self.height = grid.height
        self.width = grid.width
        self.xmax = grid.width * CELL_M
        self.ymax = grid.height * CELL_M
        self.inv = 1.0 / CELL_M
        clear = np.ascontiguousarray(grid.clearance * CELL_M, dtype=np.float64)
        self.buf = clear.ravel()
        self.dist = None

    def clearance(self, x: float, y: float) -> float:
        if x < 0.0 or y < 0.0 or x >= self.xmax or y >= self.ymax:
            return 0.0
        col = int(x * self.inv)
        row = self.height - 1 - int(y * self.inv)
        if row < 0 or col < 0 or row >= self.height or col >= self.width:
            return 0.0
        return float(self.buf[row * self.width + col])

    def blocked(self, x: float, y: float, yaw: float) -> bool:
        cos = math.cos(yaw)
        sin = math.sin(yaw)
        limit = self.inflation
        buf = self.buf
        width = self.width
        height = self.height
        inv = self.inv
        xmax = self.xmax
        ymax = self.ymax
        for along, lateral in _HULL:
            px = x + along * cos - lateral * sin
            py = y + along * sin + lateral * cos
            if px < 0.0 or py < 0.0 or px >= xmax or py >= ymax:
                return True
            col = int(px * inv)
            row = height - 1 - int(py * inv)
            if row < 0 or col < 0 or row >= height or col >= width:
                return True
            if buf[row * width + col] < limit:
                return True
        return False

    def holonomic(self, x: float, y: float) -> float:
        if x < 0.0 or y < 0.0 or x >= self.xmax or y >= self.ymax:
            return 1e6
        col = int(x * self.inv)
        row = self.height - 1 - int(y * self.inv)
        if row < 0 or col < 0 or row >= self.height or col >= self.width:
            return 1e6
        value = float(self.dist[row, col])
        if math.isfinite(value):
            return value
        return math.hypot(x - self.gx, y - self.gy)


def _drive(x: float, y: float, yaw: float, kappa: float, distance: float):
    if abs(kappa) < 1e-9:
        return x + distance * math.cos(yaw), y + distance * math.sin(yaw), yaw
    dth = kappa * distance
    nx = x + (math.sin(yaw + dth) - math.sin(yaw)) / kappa
    ny = y + (math.cos(yaw) - math.cos(yaw + dth)) / kappa
    return nx, ny, _wrap(yaw + dth)


def _primitive(world: _World, x: float, y: float, yaw: float, steer_i: int, direction: int):
    """One Ackermann step. Returns the final pose, or None when it hits the inflation."""
    # A negative distance is reverse. Steer sign stays in kappa, matching the bicycle model.
    kappa = _KAPPA[steer_i]
    distance = STEP_M * direction
    piece = distance / _N_SUB
    for _ in range(_N_SUB):
        x, y, yaw = _drive(x, y, yaw, kappa, piece)
        if world.blocked(x, y, yaw):
            return None
    return x, y, yaw


def _goal_inside(x: float, y: float, yaw: float, gx: float, gy: float) -> bool:
    dx = gx - x
    dy = gy - y
    along = math.cos(yaw) * dx + math.sin(yaw) * dy
    cross = -math.sin(yaw) * dx + math.cos(yaw) * dy
    rear = -BODY_REAR_M
    front = rear + BODY_LENGTH_M
    return rear <= along <= front and abs(cross) <= _HALF


def _arrival_pose(world: _World, gx: float, gy: float, headings) -> tuple[float, float, float]:
    """Rear-axle pose at which the goal lies inside the hull and the hull is free.

    Parking the axle on the goal point puts the nose through a wall when the
    goal cell is the last free cell. A short lead keeps the goal in the body.
    """
    best = None
    for heading in headings:
        for lead in (0.12, 0.14, 0.16, 0.10, 0.08):
            x = gx - math.cos(heading) * lead
            y = gy - math.sin(heading) * lead
            if not _goal_inside(x, y, heading, gx, gy):
                continue
            if world.blocked(x, y, heading):
                continue
            if best is None or lead < best[0]:
                best = (lead, x, y, heading)
            break
    if best is None:
        return gx, gy, headings[0]
    return best[1], best[2], best[3]


def _creep(world: _World, x: float, y: float, yaw: float, tx: float, ty: float, gx: float, gy: float, limit: float = 3.0):
    """Short bicycle steps toward a free arrival pose. Rejects loops."""
    points = [(x, y)]
    ds = 0.08
    steps = int(limit / ds) + 1
    for _ in range(steps):
        if _goal_inside(x, y, yaw, gx, gy) and not world.blocked(x, y, yaw):
            return points
        if math.hypot(tx - x, ty - y) < 0.06 and abs(_wrap(math.atan2(ty - y, tx - x))) < 1.5:
            if _goal_inside(x, y, yaw, gx, gy):
                return points
        target = math.atan2(ty - y, tx - x)
        err = _wrap(target - yaw)
        best = None
        best_score = 1e9
        steers = (max(-STEER_LIMIT_RAD, min(STEER_LIMIT_RAD, 1.3 * err)), 0.0, 0.25, -0.25, 0.5, -0.5)
        for steer in steers:
            for direction in (1, -1):
                if direction < 0 and abs(err) < 1.2:
                    continue
                kappa = math.tan(steer) / WHEELBASE_M
                trial = _drive(x, y, yaw, kappa, ds * direction)
                if world.blocked(*trial):
                    continue
                remain = math.hypot(tx - trial[0], ty - trial[1])
                herr = abs(_wrap(target - trial[2]))
                score = remain + 0.12 * herr + (0.04 if direction < 0 else 0.0)
                if score < best_score:
                    best_score = score
                    best = trial
        if best is None:
            return None
        x, y, yaw = best
        points.append((x, y))
        if math.hypot(x - points[0][0], y - points[0][1]) > limit:
            break
    if _goal_inside(x, y, yaw, gx, gy) and not world.blocked(x, y, yaw):
        return points
    return None


def _shot(world: _World, x: float, y: float, yaw: float, gx: float, gy: float, gyaw: float, budget: float):
    got = reeds_shepp(x, y, yaw, gx, gy, gyaw, RHO)
    if got is None:
        return None
    length, segs = got
    if length < 1e-6:
        return [(x, y), (gx, gy)], 0.0, 0
    cusps = 0
    prev = 0
    for _kind, seg in segs:
        sign = 1 if seg >= 0.0 else -1
        if abs(seg) <= _ZERO:
            continue
        if prev and sign != prev:
            cusps += 1
        prev = sign
    # A looping word is a valid Reeds-Shepp path and a bad reference for the tracker.
    if length > budget or cusps > 2:
        return None
    points, fx, fy, fyaw = _integrate(x, y, yaw, segs, RHO, 0.10)
    if math.hypot(fx - gx, fy - gy) > 0.05 or abs(_wrap(fyaw - gyaw)) > 0.08:
        return None
    for px, py in points[1:]:
        # Heading along the shot is checked at the samples' neighbors.
        pass
    # Footprint along the shot, using the segment heading between samples.
    for i in range(1, len(points)):
        ax, ay = points[i - 1]
        bx, by = points[i]
        hy = math.atan2(by - ay, bx - ax)
        if world.blocked(bx, by, hy):
            return None
    points[-1] = (gx, gy)
    return points, length, cusps


def _pick_shot(world: _World, x, y, yaw, gx, gy, headings, budget: float):
    best = None
    for gyaw in headings:
        got = _shot(world, x, y, yaw, gx, gy, gyaw, budget)
        if got is None:
            continue
        points, length, cusps = got
        key = (cusps, length)
        if best is None or key < best[0]:
            best = (key, points)
    if best is None:
        return None
    return best[1]


def _resample(points: list[tuple[float, float]], spacing: float) -> np.ndarray:
    if len(points) == 0:
        return np.zeros((0, 2))
    pts = np.asarray(points, dtype=float)
    if len(pts) == 1:
        return pts
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    keep = np.concatenate([[True], seg > 1e-6])
    pts = pts[keep]
    seg = seg[seg > 1e-6]
    if len(pts) < 2:
        return pts
    total = float(seg.sum())
    count = max(2, int(math.ceil(total / spacing)) + 1)
    targets = np.linspace(0.0, total, count)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    out = np.empty((count, 2))
    j = 0
    for i, target in enumerate(targets):
        while j < len(seg) - 1 and cum[j + 1] < target:
            j += 1
        span = seg[j] if seg[j] > 1e-9 else 1.0
        u = float(np.clip((target - cum[j]) / span, 0.0, 1.0))
        out[i] = (1.0 - u) * pts[j] + u * pts[j + 1]
    return out


def _smooth(world: _World, poly: np.ndarray) -> np.ndarray:
    """Dolgov-style coordinate descent. Rejected unless the hull still clears."""
    if len(poly) < 5:
        return poly
    raw = poly.copy()
    path = poly.copy()
    data_w = 0.15
    smooth_w = 0.35
    obs_w = 0.08
    for _ in range(40):
        moved = 0.0
        for i in range(1, len(path) - 1):
            left = path[i - 1]
            right = path[i + 1]
            cur = path[i]
            grad_x = world.clearance(cur[0] + 0.08, cur[1]) - world.clearance(cur[0] - 0.08, cur[1])
            grad_y = world.clearance(cur[0], cur[1] + 0.08) - world.clearance(cur[0], cur[1] - 0.08)
            updated = cur + smooth_w * (left + right - 2.0 * cur) + data_w * (raw[i] - cur)
            updated = updated + obs_w * np.array([grad_x, grad_y])
            heading = math.atan2(right[1] - left[1], right[0] - left[0])
            if world.blocked(float(updated[0]), float(updated[1]), heading):
                continue
            # Keep the corner loose enough that the tracker can stay on it.
            if world.clearance(float(updated[0]), float(updated[1])) < INFLATION_M + 0.02:
                continue
            moved += float(np.linalg.norm(updated - cur))
            path[i] = updated
        if moved < 0.01:
            break
    for i in range(1, len(path)):
        ax, ay = path[i - 1]
        bx, by = path[i]
        if math.hypot(bx - ax, by - ay) < 1e-6:
            continue
        heading = math.atan2(by - ay, bx - ax)
        if world.blocked(float(bx), float(by), heading):
            return raw
        if i >= 2:
            prev = path[i - 1] - path[i - 2]
            nxt = path[i] - path[i - 1]
            pn = float(np.linalg.norm(prev) * np.linalg.norm(nxt))
            if pn > 1e-6 and float(np.dot(prev, nxt)) / pn < -0.15:
                return raw
    return path


def _reconstruct(world, xs, ys, yaws, parent, steer_at, dir_at, index: int, shot_pts):
    chain = []
    guard = 0
    while index >= 0 and guard < 100000:
        chain.append(index)
        index = int(parent[index])
        guard += 1
    chain.reverse()
    points = [(float(xs[chain[0]]), float(ys[chain[0]]))]
    for prev, cur in zip(chain, chain[1:]):
        x = float(xs[prev])
        y = float(ys[prev])
        yaw = float(yaws[prev])
        kappa = _KAPPA[int(steer_at[cur])]
        distance = STEP_M * int(dir_at[cur])
        piece = distance / _N_SUB
        for _ in range(_N_SUB):
            x, y, yaw = _drive(x, y, yaw, kappa, piece)
            points.append((x, y))
    if shot_pts:
        points.extend(shot_pts[1:])
    return points


def hybrid_astar(grid: GridMap, pose, goal_cell: tuple[int, int]) -> np.ndarray:
    """World polyline from the belief pose to the goal cell. Does not read the true pose."""
    gx, gy = grid.world(int(goal_cell[0]), int(goal_cell[1]))
    return plan_world(grid, float(pose.x), float(pose.y), float(pose.yaw), float(gx), float(gy))


def plan_world(grid: GridMap, sx: float, sy: float, syaw: float, gx: float, gy: float) -> np.ndarray:
    started = time.perf_counter()
    world = _World(grid, INFLATION_M)
    if world.blocked(sx, sy, syaw):
        # The belief may sit closer than the inflation. Relax just enough to leave.
        relax = world.clearance(sx, sy)
        world.inflation = max(0.04, min(INFLATION_M, relax + 0.005))
    world.dist = _holonomic(grid, (gx, gy), world.inflation)
    world.gx = gx
    world.gy = gy
    gyaw = _approach_yaw(grid, world.dist, sx, sy, gx, gy)
    tx, ty, tyaw = _arrival_pose(world, gx, gy, (gyaw, _wrap(gyaw + math.pi), math.atan2(gy - sy, gx - sx)))
    headings = (tyaw, _wrap(tyaw + math.pi))

    xmax = world.xmax
    ymax = world.ymax
    n_ix = max(1, int(math.ceil(xmax / XY_RES_M)))
    n_iy = max(1, int(math.ceil(ymax / XY_RES_M)))
    nstate = n_ix * n_iy * _N_YAW * 2
    g_cost = np.full(nstate, np.inf, dtype=np.float64)
    parent = np.full(nstate, -1, dtype=np.int32)
    steer_at = np.zeros(nstate, dtype=np.int8)
    dir_at = np.ones(nstate, dtype=np.int8)
    xs = np.zeros(nstate, dtype=np.float64)
    ys = np.zeros(nstate, dtype=np.float64)
    yaws = np.zeros(nstate, dtype=np.float64)
    closed = np.zeros(nstate, dtype=np.uint8)

    def pack(ix: int, iy: int, it: int, dbit: int) -> int:
        return (((ix * n_iy + iy) * _N_YAW + it) << 1) | dbit

    def push_start(direction: int) -> int:
        ix = min(n_ix - 1, max(0, int(sx / XY_RES_M)))
        iy = min(n_iy - 1, max(0, int(sy / XY_RES_M)))
        it = _yaw_index(syaw)
        dbit = 0 if direction > 0 else 1
        index = pack(ix, iy, it, dbit)
        g_cost[index] = 0.0
        xs[index] = sx
        ys[index] = sy
        yaws[index] = syaw
        dir_at[index] = direction
        steer_at[index] = 2  # straight
        return index

    rs_cache: dict[tuple[int, int, int], float] = {}

    def heuristic(x: float, y: float, yaw: float) -> float:
        h_hol = world.holonomic(x, y)
        dx = gx - x
        dy = gy - y
        c = math.cos(gyaw)
        s = math.sin(gyaw)
        lx = c * dx + s * dy
        ly = -s * dx + c * dy
        lyaw = _wrap(yaw - gyaw)
        key = (int(round(lx * 2.0)), int(round(ly * 2.0)), int(round(lyaw / _YAW_RES)))
        cached = rs_cache.get(key)
        if cached is None:
            cached = _rs_length(x, y, yaw, gx, gy, gyaw)
            # Turning-radius lower bound keeps a bad word from inflating the heuristic.
            lower = max(math.hypot(dx, dy), RHO * abs(lyaw))
            cached = max(lower, min(cached, lower + 2.0 * math.pi * RHO))
            rs_cache[key] = cached
        return max(h_hol, cached)

    start_fwd = push_start(1)
    h0 = heuristic(sx, sy, syaw)
    heap = [(h0 * _H_WEIGHT, 0.0, start_fwd)]
    # Reverse is a real successor of the start, not a second root, so the
    # direction bit stays part of the expanded state.
    best_index = start_fwd
    best_h = world.holonomic(sx, sy)
    shot_pts = None
    expansions = 0
    shots = 0
    reached = False

    def budget_for(x: float, y: float) -> float:
        hol = world.holonomic(x, y)
        span = max(hol, math.hypot(tx - x, ty - y))
        if span < 2.5:
            return span * 1.55 + 0.45
        return span * 1.85 + 1.1

    if math.hypot(gx - sx, gy - sy) < 3.2:
        crept = _creep(world, sx, sy, syaw, tx, ty, gx, gy)
        if crept is not None:
            poly = _resample(crept, 0.12)
            poly[0] = (sx, sy)
            if 0.02 < math.hypot(float(poly[-1, 0]) - gx, float(poly[-1, 1]) - gy) < 0.45:
                poly = np.vstack([poly, [gx, gy]])
            _finish_stats(started, 0, 0, True, poly, world, False, "creep")
            return poly

    direct = _pick_shot(world, sx, sy, syaw, tx, ty, headings, budget_for(sx, sy))
    if direct is not None and math.hypot(gx - sx, gy - sy) < 12.0:
        poly = _resample(direct, 0.16)
        poly = _smooth(world, poly)
        poly[0] = (sx, sy)
        if 0.02 < math.hypot(float(poly[-1, 0]) - gx, float(poly[-1, 1]) - gy) < 0.45:
            poly = np.vstack([poly, [gx, gy]])
        _finish_stats(started, 0, 1, True, poly, world, True, "shot")
        return poly

    while heap and expansions < _EXPAND_CAP and (time.perf_counter() - started) < _TIME_CAP_S:
        _f, g_pop, index = heapq.heappop(heap)
        if closed[index]:
            continue
        if g_pop > g_cost[index] + 1e-9:
            continue
        closed[index] = 1
        expansions += 1
        x = float(xs[index])
        y = float(ys[index])
        yaw = float(yaws[index])
        g_here = float(g_cost[index])
        prev_dir = int(dir_at[index])
        prev_steer = int(steer_at[index])
        h_hol = world.holonomic(x, y)
        if h_hol < best_h:
            best_h = h_hol
            best_index = index
        if _goal_inside(x, y, yaw, gx, gy) and not world.blocked(x, y, yaw):
            shot_pts = [(x, y)]
            reached = True
            best_index = index
            break
        if h_hol < 3.2 or math.hypot(gx - x, gy - y) < 3.2:
            crept = _creep(world, x, y, yaw, tx, ty, gx, gy)
            if crept is not None:
                shot_pts = crept
                reached = True
                best_index = index
                break
        if h_hol < _SHOT_M or math.hypot(gx - x, gy - y) < _SHOT_M:
            shots += 1
            hit = _pick_shot(world, x, y, yaw, tx, ty, headings, budget_for(x, y))
            if hit is not None:
                shot_pts = hit
                reached = True
                best_index = index
                break
        for steer_i, _steer in enumerate(_STEERS):
            for direction in (1, -1):
                moved = _primitive(world, x, y, yaw, steer_i, direction)
                if moved is None:
                    continue
                mx, my, myaw = moved
                ix = int(mx / XY_RES_M)
                iy = int(my / XY_RES_M)
                if ix < 0 or iy < 0 or ix >= n_ix or iy >= n_iy:
                    continue
                dbit = 0 if direction > 0 else 1
                nindex = pack(ix, iy, _yaw_index(myaw), dbit)
                if closed[nindex]:
                    continue
                travel = STEP_M
                step_cost = travel * (_BACK_COST if direction < 0 else 1.0)
                step_cost += _STEER_COST * abs(_STEERS[steer_i]) * travel
                step_cost += _STEER_CHANGE * abs(_STEERS[steer_i] - _STEERS[prev_steer])
                if direction != prev_dir:
                    step_cost += _SWITCH_COST
                room = world.clearance(mx, my)
                if room < _CLEAR_WANT:
                    step_cost += (_CLEAR_WANT - room) * _CLEAR_GAIN * travel
                ng = g_here + step_cost
                if ng + 1e-9 >= g_cost[nindex]:
                    continue
                g_cost[nindex] = ng
                parent[nindex] = index
                steer_at[nindex] = steer_i
                dir_at[nindex] = direction
                xs[nindex] = mx
                ys[nindex] = my
                yaws[nindex] = myaw
                nh = heuristic(mx, my, myaw)
                heapq.heappush(heap, (ng + _H_WEIGHT * nh, ng, nindex))

    points = _reconstruct(world, xs, ys, yaws, parent, steer_at, dir_at, best_index, shot_pts if reached else None)
    if not reached:
        tail = _creep(world, float(xs[best_index]), float(ys[best_index]), float(yaws[best_index]), tx, ty, gx, gy)
        if tail is not None:
            points.extend(tail[1:])
            reached = True
    poly = _resample(points, 0.16)
    if len(poly) == 0:
        poly = np.array([[sx, sy], [tx, ty]], dtype=float)
    smoothed = poly if math.hypot(gx - sx, gy - sy) < 3.2 else _smooth(world, poly)
    smoothed[0] = (sx, sy)
    # The tracker pursues the last point. Leave it on the goal once the lattice is already there.
    if len(smoothed) >= 1 and 0.02 < math.hypot(float(smoothed[-1, 0]) - gx, float(smoothed[-1, 1]) - gy) < 0.45:
        smoothed = np.vstack([smoothed, [gx, gy]])
    _finish_stats(started, expansions, shots, reached, smoothed, world, False, "search")
    return smoothed


def _finish_stats(started, expansions, shots, reached, poly, world: _World, from_shot: bool, how: str) -> None:
    length = 0.0
    worst = 1e9
    if len(poly) >= 2:
        length = float(np.linalg.norm(np.diff(poly, axis=0), axis=1).sum())
        for i in range(len(poly)):
            heading = 0.0
            if i + 1 < len(poly):
                heading = math.atan2(poly[i + 1, 1] - poly[i, 1], poly[i + 1, 0] - poly[i, 0])
            elif i > 0:
                heading = math.atan2(poly[i, 1] - poly[i - 1, 1], poly[i, 0] - poly[i - 1, 0])
            room = 0.0 if world.blocked(float(poly[i, 0]), float(poly[i, 1]), heading) else world.clearance(float(poly[i, 0]), float(poly[i, 1]))
            worst = min(worst, world.clearance(float(poly[i, 0]), float(poly[i, 1])))
            del room
    global last_stats
    last_stats = {
        "seconds": time.perf_counter() - started,
        "expansions": expansions,
        "shots": shots,
        "reached": reached,
        "from_shot": from_shot,
        "how": how,
        "length_m": length,
        "min_clear_m": worst,
        "points": int(len(poly)),
        "yaw_res_deg": YAW_RES_DEG,
        "step_m": STEP_M,
        "xy_res_m": XY_RES_M,
        "inflation_m": world.inflation,
        "rho_m": RHO,
    }


def _self_test() -> None:
    rng = np.random.default_rng(0)
    fail = 0
    short = 0
    for _ in range(80):
        syaw = float(rng.uniform(-math.pi, math.pi))
        gyaw = float(rng.uniform(-math.pi, math.pi))
        gx = float(rng.uniform(-3.0, 3.0))
        gy = float(rng.uniform(-3.0, 3.0))
        got = reeds_shepp(0.0, 0.0, syaw, gx, gy, gyaw, RHO)
        if got is None:
            fail += 1
            continue
        length, segs = got
        _pts, fx, fy, fyaw = _integrate(0.0, 0.0, syaw, segs, RHO, 0.05)
        if math.hypot(fx - gx, fy - gy) > 0.02 or abs(_wrap(fyaw - gyaw)) > 0.03:
            fail += 1
        lower = max(math.hypot(gx, gy), RHO * abs(_wrap(gyaw - syaw)))
        if length + 1e-6 < lower:
            short += 1
    straight = reeds_shepp(0.0, 0.0, 0.0, 1.2, 0.0, 0.0, RHO)
    quarter_x = RHO
    quarter = reeds_shepp(0.0, 0.0, 0.0, quarter_x, RHO, math.pi / 2, RHO)
    print("rs fail", fail, "below-bound", short)
    print("straight", None if straight is None else round(straight[0], 4))
    print("quarter", None if quarter is None else round(quarter[0], 4), "expect", round(0.5 * math.pi * RHO, 4))


if __name__ == "__main__":
    _self_test()
    from simulator.maps import load_map

    for name in ("0.map", "1.map", "2.map"):
        grid = load_map(name)
        sx, sy = grid.world(grid.start_row, grid.start_col)
        gx, gy = grid.world(grid.goal_row, grid.goal_col)
        yaw = math.atan2(gy - sy, gx - sx)
        poly = plan_world(grid, sx, sy, yaw, gx, gy)
        end = math.hypot(poly[-1, 0] - gx, poly[-1, 1] - gy)
        print(name, last_stats, "end_err", round(end, 3))
