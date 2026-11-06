"""One-pass shooting MPC on the OpenMP rollout.

This is the configuration that arrived on maps 0, 1, and 2: 64 samples, a 2 s
horizon at 0.1 s, a fixed noise bank, and no ensemble. The geometric seed is
only the center of the sample cloud. The returned command sequence is the
weighted mean of the rollouts.
"""

from __future__ import annotations

import numpy as np

import simulator.planning as planning
from simulator.config import STEER_LIMIT_RAD, V_MAX, V_MIN
from simulator.cpp_rollout import rollout_cost
from simulator.planning import (
    _beside_hull,
    _dock_controls,
    _finish,
    _path_room,
    _rear_blocked,
    _seed_controls,
    _smooth_rows,
)

# Names that the live planner does not export. The reverse-block helper below
# is local so this module does not depend on a private that may move.
DT = 0.1
HORIZON = 2.0
SAMPLES = 64
_BANK: tuple[np.ndarray, np.ndarray] | None = None


def _unit_bank(steps: int) -> tuple[np.ndarray, np.ndarray]:
    global _BANK
    if _BANK is not None and _BANK[0].shape == (SAMPLES, steps):
        return _BANK
    gen = np.random.default_rng(0)
    raw_v = gen.normal(0.0, 1.0, size=(SAMPLES, steps))
    raw_d = gen.normal(0.0, 1.0, size=(SAMPLES, steps))
    _BANK = (_smooth_rows(raw_v), _smooth_rows(raw_d))
    return _BANK


def _weights(costs: np.ndarray) -> np.ndarray:
    shift = float(costs.min())
    span = float(np.median(np.abs(costs - shift))) + 1e-3
    gap = float(np.median(costs) - shift)
    temperature = 0.05 if gap > 40.0 else 0.22
    weights = np.exp(-(costs - shift) / (temperature * span))
    total = float(np.sum(weights))
    if not np.isfinite(total) or total <= 0.0:
        weights = np.zeros_like(costs)
        weights[int(np.argmin(costs))] = 1.0
        return weights
    return weights / total


def _crawl_weight(tight: bool, goal_dist: float) -> float:
    if goal_dist < 1.2:
        return 2.2
    return 0.2 if tight else 2.2


def _prepare(grid, pose, poly, alpha_v, alpha_d, warm):
    steps = max(1, int(round(float(planning.MPPI_HORIZON) / DT)))
    if len(poly) < 2:
        poly = np.array([[pose.x, pose.y], [pose.x + 0.1, pose.y]], dtype=float)
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(cum[-1])
    goal = np.asarray(poly[-1], dtype=float)
    goal_dist = float(np.hypot(pose.x - goal[0], pose.y - goal[1]))
    rear_blocked = _rear_blocked(grid, pose.x, pose.y, pose.yaw)
    if _beside_hull(pose, goal) and not rear_blocked:
        return {
            "dock": _dock_controls(pose, goal, steps, alpha_v, alpha_d),
            "rear_blocked": rear_blocked,
        }
    seed = _seed_controls(grid, pose, poly, cum, alpha_v, alpha_d, steps)
    tight = _path_room(grid, pose.x, pose.y, poly, cum) < 0.35
    shifted = None
    if warm is not None and warm.shape == seed.shape:
        shifted = np.vstack([warm[1:], warm[-1]])
        if rear_blocked:
            shifted[:, 0] = np.maximum(shifted[:, 0], 0.0)
        forward_seed = float(np.median(seed[:, 0])) > 0.05
        warm_reverse = float(np.median(shifted[:, 0])) < -0.05
        if not (forward_seed and warm_reverse):
            retain = 0.55 if tight else 0.85
            seed = (1.0 - retain) * seed + retain * shifted
    return {
        "dock": None,
        "steps": steps,
        "poly": poly,
        "cum": cum,
        "total": total,
        "goal": goal,
        "goal_dist": goal_dist,
        "rear_blocked": rear_blocked,
        "seed": seed,
        "tight": tight,
        "shifted": shifted,
    }


def _sample_cloud(center: np.ndarray, tight: bool) -> np.ndarray:
    steps = center.shape[0]
    noise_scale = 0.22 if tight else 0.55
    unit_v, unit_d = _unit_bank(steps)
    samples = np.repeat(center[None, :, :], SAMPLES, axis=0)
    samples[:, :, 0] += unit_v * (0.7 * noise_scale)
    samples[:, :, 1] += unit_d * (0.08 * noise_scale)
    samples[0] = center
    samples[:, :, 0] = np.clip(samples[:, :, 0], V_MIN, V_MAX)
    samples[:, :, 1] = np.clip(samples[:, :, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    return samples


def _apply_reverse(samples: np.ndarray, seed: np.ndarray, rear_blocked: bool) -> np.ndarray:
    seed_reverse = float(np.median(seed[:, 0])) < -0.05
    if not rear_blocked and seed_reverse:
        n_rev = max(1, samples.shape[0] // 5)
        reverse_speed = -np.abs(samples[-n_rev:, :, 0]) * (abs(V_MIN) / V_MAX)
        samples[-n_rev:, :, 0] = np.clip(reverse_speed, V_MIN, -0.2)
    elif rear_blocked:
        samples[:, :, 0] = np.maximum(samples[:, :, 0], 0.0)
    return samples


def cpp_shooter(grid, pose, poly, alpha_v, alpha_d, warm, rng):
    """Shooting MPC. Same signature as ``mppi`` and ``mpc``."""
    del rng
    planning.MPPI_DT = DT
    planning.MPPI_SAMPLES = SAMPLES
    if planning.MPPI_HORIZON < DT:
        planning.MPPI_HORIZON = HORIZON
    ctx = _prepare(grid, pose, poly, alpha_v, alpha_d, warm)
    if ctx["dock"] is not None:
        return _finish(pose, ctx["dock"], alpha_v, alpha_d, ctx["rear_blocked"])
    samples = _sample_cloud(ctx["seed"], ctx["tight"])
    samples = _apply_reverse(samples, ctx["seed"], ctx["rear_blocked"])
    crawl = _crawl_weight(ctx["tight"], ctx["goal_dist"])
    costs = rollout_cost(
        samples,
        pose,
        ctx["poly"],
        ctx["cum"],
        grid.clearance,
        grid.height,
        grid.width,
        alpha_v,
        alpha_d,
        DT,
        ctx["goal"],
        ctx["goal_dist"] < 0.55,
        ctx["total"],
        crawl,
        1,
        False,
    )
    weights = _weights(costs)
    blended = np.tensordot(weights, samples, axes=(0, 0))
    v_lo = 0.0 if ctx["rear_blocked"] else V_MIN
    blended[:, 0] = np.clip(blended[:, 0], v_lo, V_MAX)
    blended[:, 1] = np.clip(blended[:, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    shifted = ctx["shifted"]
    if shifted is not None:
        blended = 0.65 * blended + 0.35 * shifted
        blended[:, 0] = np.clip(blended[:, 0], v_lo, V_MAX)
        blended[:, 1] = np.clip(blended[:, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    if ctx["rear_blocked"]:
        blended[:, 0] = np.maximum(blended[:, 0], 0.0)
    return _finish(pose, blended, alpha_v, alpha_d, ctx["rear_blocked"])
