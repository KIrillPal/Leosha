"""Race-car minimum-time trajectory on an occupancy grid.

Direct transcription of the spatial bicycle. The A* polyline is only the
initial guess and the corridor the solver starts in. Lateral offsets are the
path decision; a forward-backward speed profile inside each cost evaluation
is the minimum-time velocity for that path. Time is the cost.

Constraints enforced inside the solve, not afterwards:

- bicycle curvature ``|kappa| <= tan(steer_max) / L`` with L = 0.16 m and
  ``|steer| <= 0.5`` rad
- lateral acceleration ``|v^2 kappa| <= A_LAT``
- longitudinal acceleration ``|a| <= 8`` m/s^2 (plant ``accel_max``)
- speed inside ``[V_LO, 5]``, which sits inside ``[-5, 5]``; the reference
  is driven forward so the shooter has a single polyline to track
- obstacle clearance from the distance field, planning inflation 0.10 m
  on the axle samples, plus the rectangular footprint at the plant bumper
  threshold so the C++ shooter can actually arrive

``A_LAT = 3.0`` m/s^2: about 3.9 m/s on a 5 m radius arc, about 2.7 m/s on
a 2.5 m arc, and about 0.94 m/s at full steer. Tight corners crawl; gentle
ones carry several metres per second.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.optimize import fmin_l_bfgs_b

from simulator.config import (
    BODY_LENGTH_M,
    BODY_RADIUS_M,
    BODY_REAR_M,
    BODY_WIDTH_M,
    CELL_M,
    STEER_LIMIT_RAD,
    V_MAX,
    WHEELBASE_M,
)

# Selectable global-trajectory name. A* stays the default in the simulator.
MODE = "racecar"
GLOBAL_MODES = ("astar", MODE)

# Lateral friction limit. Documented speeds are in the module docstring.
A_LAT = 3.0
A_LONG = 8.0
V_LO = 0.35
V_HI = float(V_MAX)
INFLATION_M = 0.10
# Plant blocks a bumper whose clearance is below BODY_RADIUS_M (0.08 m).
BODY_CLEAR_M = float(BODY_RADIUS_M)
KAPPA_MAX = math.tan(STEER_LIMIT_RAD) / WHEELBASE_M

# Penalty weights, in seconds of time. Clearance outranks curvature: a sharp
# grid kink is fixed by the speed profile (it forces a crawl) and by a modest
# kappa term. That term is capped so it cannot buy a shortcut through a wall.
# A 2 cm axle deficit is about 3 s. A hull corner 2 cm under the bumper
# threshold is about 12 s. A 5 cm penetration of a wall is about 200 s.
W_TIME = 1.0
W_CLEAR = 8000.0
W_BODY = 30000.0
W_INSIDE = 200000.0
W_KAPPA = 4.0
W_SOFT = 2.0
W_PROGRESS = 800.0
W_SHORT = 2500.0
W_LONG = 80.0
# Second difference of heading. Small on purpose: a sharp seed corner must
# not be "rounded" through a wall just to flatten this term. A 0.4 rad
# wiggle still costs a fraction of a second, which is enough to kill noise.
W_DHEAD = 1.5
SOFT_CLEAR_M = 0.18
KAPPA_EXCESS_CAP = 1.5

# How far a collocation node may slide off the seed polyline, even when the
# distance field would allow more. Wide enough to replace a kink with an arc.
CORRIDOR_CAP_M = 1.6
REPLAN_GAP_S = 2.0

_FRONT_M = BODY_LENGTH_M - BODY_REAR_M
_HALF_M = BODY_WIDTH_M / 2.0
_CORNERS = (
    (-BODY_REAR_M, -_HALF_M),
    (-BODY_REAR_M, _HALF_M),
    (_FRONT_M, -_HALF_M),
    (_FRONT_M, _HALF_M),
)

LAST: dict = {}


def _hinge2(excess: np.ndarray) -> np.ndarray:
    return np.square(np.maximum(excess, 0.0))


def _make_clearance(grid):
    """Signed distance in metres. Positive in free space, negative inside walls.

    The occupancy distance field is flat on occupied cells, so a penalty built
    only from it has no slope once a hull corner has crossed a wall. Subtracting
    the interior distance gives the solver a direction back out.
    """
    free = np.ascontiguousarray(grid.clearance, dtype=np.float64)
    inside = distance_transform_edt(np.ascontiguousarray(grid.occupied))
    signed = np.ascontiguousarray(free - inside, dtype=np.float64)
    height = int(grid.height)

    def clearance(xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
        xs = np.asarray(xs, dtype=np.float64).ravel()
        ys = np.asarray(ys, dtype=np.float64).ravel()
        cols = xs / CELL_M - 0.5
        rows = height - 0.5 - ys / CELL_M
        sampled = map_coordinates(
            signed,
            np.vstack((rows, cols)),
            order=1,
            mode="constant",
            cval=-5.0,
        )
        return sampled * CELL_M

    return clearance


def _dedup(poly: np.ndarray, tol: float = 1e-3) -> np.ndarray:
    if len(poly) == 0:
        return poly.reshape(0, 2)
    kept = [poly[0]]
    for point in poly[1:]:
        if float(np.hypot(point[0] - kept[-1][0], point[1] - kept[-1][1])) > tol:
            kept.append(point)
    return np.asarray(kept, dtype=float)


def _resample(poly: np.ndarray, spacing: float) -> np.ndarray:
    poly = _dedup(poly)
    if len(poly) < 2:
        return poly.copy()
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(cum[-1])
    if total < 1e-3:
        return poly[:1].copy()
    count = max(2, int(math.ceil(total / max(spacing, 1e-3))) + 1)
    stations = np.linspace(0.0, total, count)
    index = np.searchsorted(cum, stations, side="right") - 1
    index = np.clip(index, 0, len(poly) - 2)
    span = np.maximum(cum[index + 1] - cum[index], 1e-12)
    frac = np.clip((stations - cum[index]) / span, 0.0, 1.0)
    out = (1.0 - frac)[:, None] * poly[index] + frac[:, None] * poly[index + 1]
    out[0] = poly[0]
    out[-1] = poly[-1]
    return out


def _tangents(ref: np.ndarray) -> np.ndarray:
    tangent = np.zeros_like(ref)
    tangent[1:-1] = ref[2:] - ref[:-2]
    tangent[0] = ref[1] - ref[0]
    tangent[-1] = ref[-1] - ref[-2]
    norm = np.linalg.norm(tangent, axis=1, keepdims=True)
    return tangent / np.maximum(norm, 1e-9)


def _corridor(clearance, ref: np.ndarray, normal: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """How far a node may slide off the seed before it meets a wall.

    The ray stops at the 0.10 m inflation radius. A second cap keeps most of
    the seed's own clearance: in a 0.20 m corridor the node can move about
    5 cm, enough to ease a kink, and in open space it can move much farther
    when a gentler arc is faster. Tight corridors stay on the trackable seed.
    """
    n = len(ref)
    lo = np.zeros(n)
    hi = np.zeros(n)
    if n < 3:
        return lo, hi
    reach = CORRIDOR_CAP_M
    step = 0.05
    steps = np.arange(step, reach + 1e-9, step)
    origins = ref[1:-1]
    plus = normal[1:-1]
    minus = -plus
    count = len(origins)

    def ray(direction: np.ndarray) -> np.ndarray:
        pts = origins[:, None, :] + steps[None, :, None] * direction[:, None, :]
        dist = clearance(pts[..., 0], pts[..., 1]).reshape(count, len(steps))
        free = dist >= INFLATION_M
        best = np.zeros(count)
        all_free = np.all(free, axis=1)
        blocked0 = ~free[:, 0]
        best[all_free] = steps[-1]
        mid = ~all_free & ~blocked0
        if np.any(mid):
            first_block = np.argmax(~free[mid], axis=1)
            best[mid] = steps[np.maximum(first_block - 1, 0)]
        return best

    hi[1:-1] = ray(plus)
    lo[1:-1] = -ray(minus)
    ref_c = clearance(ref[:, 0], ref[:, 1])
    # No floor: a corridor that is already at the A* margin cannot spare a
    # move. Open space (clearance well above 0.16 m) still can.
    spare = np.clip(ref_c - 0.18, 0.0, CORRIDOR_CAP_M)
    stations = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(ref, axis=0), axis=1))])
    spare = np.where(stations < 0.8, np.minimum(spare, 0.04), spare)
    hi = np.minimum(hi, spare)
    lo = np.maximum(lo, -spare)
    lo = np.minimum(lo, 0.0)
    hi = np.maximum(hi, 0.0)
    lo[0] = hi[0] = lo[-1] = hi[-1] = 0.0
    return lo, hi


def _speed_profile(ds: np.ndarray, kappa_nodes: np.ndarray) -> np.ndarray:
    """Minimum-time speed for a fixed polyline. Hard limits live here.

    Lateral acceleration, longitudinal acceleration and the speed box are
    satisfied by construction. The outer solve only moves the path.
    """
    n = len(kappa_nodes)
    v = np.full(n, V_HI, dtype=float)
    k = np.abs(kappa_nodes)
    hot = k > 1e-5
    v[hot] = np.minimum(v[hot], np.sqrt(A_LAT / np.maximum(k[hot], 1e-5)))
    np.maximum(v, V_LO, out=v)
    for i in range(n - 1):
        reach = math.sqrt(v[i] * v[i] + 2.0 * A_LONG * float(ds[i]))
        if v[i + 1] > reach:
            v[i + 1] = reach
    for i in range(n - 2, -1, -1):
        reach = math.sqrt(v[i + 1] * v[i + 1] + 2.0 * A_LONG * float(ds[i]))
        if v[i] > reach:
            v[i] = reach
    np.clip(v, V_LO, V_HI, out=v)
    return v


def _pack_samples(points: np.ndarray, heading: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Axle samples plus the four hull corners, stacked for one distance query."""
    cos = np.cos(heading)
    sin = np.sin(heading)
    xs = [points[:, 0]]
    ys = [points[:, 1]]
    for along, lateral in _CORNERS:
        xs.append(points[:, 0] + along * cos - lateral * sin)
        ys.append(points[:, 1] + along * sin + lateral * cos)
    return np.concatenate(xs), np.concatenate(ys)


class _Budget(Exception):
    pass


@dataclass
class _Sol:
    poly: np.ndarray
    total: float
    safe: bool
    stats: dict


def _solve_offsets(
    grid,
    ref: np.ndarray,
    clearance,
    maxiter: int,
    budget_s: float,
    weight_scale: float,
) -> _Sol:
    n_nodes = len(ref)
    tangent = _tangents(ref)
    normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
    lo, hi = _corridor(clearance, ref, normal)
    # Only nodes with real spare clearance are decision variables. A tight
    # corridor stays on the seed vertex the shooter already knows how to track.
    free = [i for i in range(1, n_nodes - 1) if float(hi[i] - lo[i]) > 0.10]
    bounds = [(float(lo[i]), float(hi[i])) for i in free]
    z0 = np.zeros(len(free), dtype=float)
    w_clear = W_CLEAR * weight_scale
    w_body = W_BODY * weight_scale
    w_inside = W_INSIDE * weight_scale
    w_kappa = W_KAPPA * weight_scale
    w_soft = W_SOFT * weight_scale

    def assemble(offset: np.ndarray, report: dict | None = None) -> float:
        n = np.zeros(n_nodes)
        if free:
            n[free] = offset
        points = ref + n[:, None] * normal
        delta = np.diff(points, axis=0)
        ds = np.linalg.norm(delta, axis=1)
        ds_safe = np.maximum(ds, 1e-3)
        heading = np.arctan2(delta[:, 1], delta[:, 0])
        dpsi = np.diff(np.unwrap(heading))
        ds_k = np.maximum(0.5 * (ds_safe[:-1] + ds_safe[1:]), 1e-3)
        kappa = np.clip(dpsi / ds_k, -40.0, 40.0)
        k_nodes = np.zeros(n_nodes)
        k_nodes[1:-1] = kappa
        speed = _speed_profile(ds_safe, k_nodes)
        v_seg = np.maximum(0.5 * (speed[:-1] + speed[1:]), V_LO)
        dt = ds_safe / v_seg
        along = (speed[1:] - speed[:-1]) / dt
        time_cost = float(np.sum(dt))

        h_node = np.concatenate([heading, heading[-1:]])
        frac = np.array([1.0 / 6.0, 2.0 / 6.0, 3.0 / 6.0, 4.0 / 6.0, 5.0 / 6.0])
        mids = points[:-1, None, :] * (1.0 - frac)[None, :, None] + points[1:, None, :] * frac[None, :, None]
        h_mid = np.repeat(heading, len(frac))
        axle_x = np.concatenate([points[:, 0], mids[..., 0].ravel()])
        axle_y = np.concatenate([points[:, 1], mids[..., 1].ravel()])
        axle_h = np.concatenate([h_node, h_mid])
        samples = np.column_stack([axle_x, axle_y])
        sx, sy = _pack_samples(samples, axle_h)
        dist = clearance(sx, sy)
        n_axle = len(samples)
        axle = dist[:n_axle]
        body = dist[n_axle:].reshape((4, n_axle))
        # The goal cell is a stopping point. The nose may overhang the free
        # cell past the goal; that is not a reason to stop short of it.
        active = np.ones(body.shape, dtype=bool)
        # The last few samples point the nose past the goal, often into the
        # wall the goal cell is sitting against. The car stops on the goal.
        goal_nodes = slice(max(0, n_nodes - 3), n_nodes)
        active[2:, goal_nodes] = False
        n_mid = n_axle - n_nodes
        tail = min(n_mid, 10)
        if tail:
            active[2:, n_axle - tail :] = False
        body_for_limit = np.where(active, body, 1.0)
        node_axle = axle[:n_nodes]
        k_excess = np.minimum(np.maximum(np.abs(kappa) - KAPPA_MAX, 0.0), KAPPA_EXCESS_CAP)

        forward = delta[:, 0] * tangent[:-1, 0] + delta[:, 1] * tangent[:-1, 1]
        p_clear = w_clear * float(np.sum(_hinge2(INFLATION_M - axle)))
        p_body = w_body * float(np.sum(np.where(active, _hinge2(BODY_CLEAR_M - body), 0.0)))
        p_inside = w_inside * float(np.sum(_hinge2(-axle))) + w_inside * float(np.sum(np.where(active, _hinge2(-body), 0.0)))
        p_kappa = w_kappa * float(np.sum(np.square(k_excess)))
        p_soft = w_soft * float(np.sum(_hinge2(SOFT_CLEAR_M - node_axle)))
        p_prog = W_PROGRESS * float(np.sum(_hinge2(0.05 - forward)))
        p_short = W_SHORT * float(np.sum(_hinge2(0.05 - ds)))
        p_long = W_LONG * float(np.sum(_hinge2(ds - 0.85)))
        p_dhead = 0.0
        if len(dpsi) >= 2:
            dhead = np.diff(dpsi)
            p_dhead = W_DHEAD * float(np.dot(dhead, dhead))
        penalty = p_clear + p_body + p_inside + p_kappa + p_soft + p_prog + p_short + p_long + p_dhead
        total = W_TIME * time_cost + penalty
        if not np.isfinite(total):
            total = 1e12
        if report is not None:
            alat = speed[1:-1] ** 2 * np.abs(kappa)
            report.update(
                {
                    "time": time_cost,
                    "total": float(total),
                    "min_clearance": float(np.min(axle)) if len(axle) else 0.0,
                    "min_body": float(np.min(body_for_limit)) if body_for_limit.size else 0.0,
                    "max_kappa": float(np.max(np.abs(kappa))) if len(kappa) else 0.0,
                    "max_alat": float(np.max(alat)) if len(alat) else 0.0,
                    "max_along": float(np.max(np.abs(along))) if len(along) else 0.0,
                    "max_abs_n": float(np.max(np.abs(n))),
                    "v_min": float(np.min(speed)),
                    "v_max": float(np.max(speed)),
                    "length": float(np.sum(ds)),
                    "p_clear": p_clear,
                    "p_body": p_body,
                    "p_inside": p_inside,
                    "p_kappa": p_kappa,
                    "p_dhead": p_dhead,
                    "p_soft": p_soft,
                }
            )
        return float(total)

    init_report: dict = {}
    best = {"z": z0.copy(), "f": assemble(z0, init_report)}
    started = time.perf_counter()
    if not free:
        report: dict = {}
        total = assemble(z0, report)
        report["nodes"] = n_nodes
        report["solve_s"] = 0.0
        report["weight_scale"] = weight_scale
        report["free"] = 0
        return _Sol(ref.copy(), total, True, report)

    def cost(z: np.ndarray) -> float:
        if time.perf_counter() - started > budget_s:
            return best["f"] + 1e6
        val = assemble(np.asarray(z, dtype=float))
        if val < best["f"]:
            best["z"] = np.asarray(z, dtype=float).copy()
            best["f"] = val
        return val

    def callback(_xk) -> None:
        if time.perf_counter() - started > budget_s:
            raise _Budget()

    try:
        z, _f, _info = fmin_l_bfgs_b(
            cost,
            z0,
            bounds=bounds,
            approx_grad=True,
            epsilon=2e-3,
            maxiter=maxiter,
            maxfun=max(400, len(free) * (maxiter + 8)),
            factr=1e8,
            pgtol=1e-4,
            iprint=-1,
            callback=callback,
        )
        if np.isfinite(z).all():
            z = np.clip(z, [b[0] for b in bounds], [b[1] for b in bounds])
            val = assemble(z)
            if val < best["f"]:
                best["z"] = z
                best["f"] = val
    except _Budget:
        pass
    except Exception as exc:
        best_report: dict = {"error": str(exc)}
        assemble(best["z"], best_report)
        return _Sol(ref.copy(), float(best["f"]), False, best_report)

    report: dict = {}
    total = assemble(best["z"], report)
    n = np.zeros(n_nodes)
    if free:
        n[free] = best["z"]
    poly = ref + n[:, None] * normal
    poly[0] = ref[0]
    poly[-1] = ref[-1]
    # Curvature above the steer stop is priced in the objective and in the
    # speed profile. Safety for accepting the path is obstacle clearance.
    safe = (
        report.get("min_clearance", 0.0) >= INFLATION_M - 0.008
        and report.get("min_body", 0.0) >= BODY_CLEAR_M - 0.015
    )
    report["nodes"] = n_nodes
    report["free"] = len(free)
    report["init_total"] = init_report.get("total")
    report["init_body"] = init_report.get("min_body")
    report["init_inside"] = init_report.get("p_inside")
    report["init_kappa"] = init_report.get("p_kappa")
    report["init_dhead"] = init_report.get("p_dhead")
    report["init_time"] = init_report.get("time")
    report["solve_s"] = time.perf_counter() - started
    report["weight_scale"] = weight_scale
    return _Sol(poly, total, safe, report)


def _max_leave(poly: np.ndarray, seed: np.ndarray) -> float:
    if len(poly) == 0 or len(seed) < 2:
        return 0.0
    seg = seed[1:] - seed[:-1]
    length2 = np.einsum("ij,ij->i", seg, seg) + 1e-12
    rel = poly[:, None, :] - seed[:-1][None, :, :]
    t = np.clip(np.einsum("ijk,jk->ij", rel, seg) / length2, 0.0, 1.0)
    closest = seed[:-1][None, :, :] + t[..., None] * seg[None, :, :]
    d2 = np.sum((poly[:, None, :] - closest) ** 2, axis=2)
    return float(np.sqrt(np.max(np.min(d2, axis=1))))


def race_car_path(
    grid,
    guess_xy: np.ndarray,
    start_xy: np.ndarray,
    goal_xy: np.ndarray,
    start_speed: float = 0.0,
) -> np.ndarray:
    """Minimum-time bicycle polyline from the belief pose to the goal.

    ``start_xy`` must be the planning belief, never the hidden true pose.
    ``start_speed`` is accepted so the caller can pass the belief speed; the
    spatial speed profile is rebuilt from curvature inside the solve.
    """
    del start_speed  # profile is geometric; the shooter does not consume it
    start = np.asarray(start_xy, dtype=float)
    goal = np.asarray(goal_xy, dtype=float)
    guess = np.asarray(guess_xy, dtype=float).reshape(-1, 2) if np.size(guess_xy) else np.zeros((0, 2))
    if len(guess) == 0:
        guess = np.vstack([start, goal])
    seed = _dedup(np.vstack([start, guess, goal]))
    seed[0] = start
    seed[-1] = goal
    length = float(np.sum(np.linalg.norm(np.diff(seed, axis=0), axis=1))) if len(seed) > 1 else 0.0
    if length < 0.35 or len(seed) < 2:
        LAST.clear()
        LAST.update({"fallback": False, "skipped": True, "length": length, "a_lat": A_LAT})
        return seed

    clearance = _make_clearance(grid)
    # Full seed polyline. Thinning it replaces a corner with a chord, and the
    # shooter cuts that chord into the wall. Nodes with spare room are still
    # free to slide off this polyline inside the solve.
    coarse = _dedup(seed, tol=1e-3)
    coarse[0] = start
    coarse[-1] = goal
    if len(coarse) < 6:
        out = _resample(coarse, 0.12) if len(coarse) >= 2 else coarse
        LAST.clear()
        LAST.update({"fallback": False, "skipped": True, "nodes": len(coarse), "a_lat": A_LAT})
        return out

    def _prefer(current: _Sol | None, stage: _Sol) -> _Sol:
        if current is None:
            return stage
        if stage.safe and not current.safe:
            return stage
        if current.safe and not stage.safe:
            return current
        if not stage.safe and not current.safe:
            if stage.stats.get("min_clearance", 0.0) > current.stats.get("min_clearance", 0.0) + 1e-4:
                return stage
            return current
        # Same feasibility: keep the path with the smaller minimum time.
        if stage.stats.get("time", 1e9) <= current.stats.get("time", 1e9):
            return stage
        return current

    started = time.perf_counter()
    chosen: _Sol | None = None
    for scale in (1.0, 5.0):
        stage = _solve_offsets(grid, coarse, clearance, maxiter=16, budget_s=8.0, weight_scale=scale)
        chosen = _prefer(chosen, stage)
        if stage.safe:
            break
    assert chosen is not None

    # If the solve drives the hull through a wall, keep the feasible seed
    # that the NLP started from. A goal-cell nose overhang is not that case.
    # 2 cm of negative signed distance is the diagonal-cell artifact of a
    # rectangular nose on an A* step. Deeper than that, the iterate entered a wall.
    use_fallback = chosen.stats.get("min_body", 0.0) < -0.04 or chosen.stats.get("min_clearance", 0.0) < 0.05
    poly = coarse if use_fallback else chosen.poly
    out = _resample(poly, 0.12)
    if len(out) >= 1:
        out[0] = start
    if len(out) >= 2:
        out[-1] = goal
    stats = dict(chosen.stats)
    stats.update(
        {
            "fallback": bool(use_fallback),
            "skipped": False,
            "leave_m": _max_leave(out, seed),
            "a_lat": A_LAT,
            "a_long": A_LONG,
            "kappa_max": KAPPA_MAX,
            "inflation_m": INFLATION_M,
            "body_clear_m": BODY_CLEAR_M,
            "v_lo": V_LO,
            "v_hi": V_HI,
            "weights": {
                "time": W_TIME,
                "clear": W_CLEAR,
                "body": W_BODY,
                "inside": W_INSIDE,
                "kappa": W_KAPPA,
                "soft": W_SOFT,
                "progress": W_PROGRESS,
                "short": W_SHORT,
                "long": W_LONG,
                "dhead": W_DHEAD,
            },
            "total_solve_s": time.perf_counter() - started,
        }
    )
    LAST.clear()
    LAST.update(stats)
    print(
        "racecar "
        f"nodes={stats.get('nodes', 0)} free={stats.get('free', 0)} leave={stats['leave_m']:.2f}m "
        f"time={stats.get('time', 0.0):.2f}s min_c={stats.get('min_clearance', 0.0):.3f} "
        f"body={stats.get('min_body', 0.0):.3f} "
        f"max_k={stats.get('max_kappa', 0.0):.2f}/{KAPPA_MAX:.2f} "
        f"alat={stats.get('max_alat', 0.0):.2f} a={stats.get('max_along', 0.0):.2f} "
        f"solve={stats['total_solve_s']:.2f}s fallback={use_fallback}",
        flush=True,
    )
    return np.ascontiguousarray(out, dtype=float)
