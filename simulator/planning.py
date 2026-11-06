"""A* centerline, MPPI on the reference actuator, and a polynomial return curve."""

from __future__ import annotations

import heapq
import math

import numpy as np
import torch

from simulator.config import (
    BODY_LENGTH_M,
    BODY_RADIUS_M,
    BODY_REAR_M,
    BODY_WIDTH_M,
    CELL_M,
    MPPI_DEVICE,
    MPPI_DT,
    MPPI_HORIZON,
    MPPI_SAMPLES,
    PLAN_PERIOD,
    PHYSICS_DT,
    ROBOT_RADIUS_M,
    STEER_LIMIT_RAD,
    V_MAX,
    V_MIN,
    WHEELBASE_M,
)
from simulator.maps import GridMap
from simulator.plant import wrap_pi

if not torch.cuda.is_available():
    raise RuntimeError(f"MPPI requires {MPPI_DEVICE}")
torch.cuda.set_device(torch.device(MPPI_DEVICE))
_DEVICE = torch.device(MPPI_DEVICE)
_CLEARANCE_GPU: dict[int, torch.Tensor] = {}

_NEIGHBORS = (
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, math.sqrt(2)),
    (-1, 1, math.sqrt(2)),
    (1, -1, math.sqrt(2)),
    (1, 1, math.sqrt(2)),
)


def astar(grid: GridMap, start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]]:
    loose = 0.16 / CELL_M
    tight = ROBOT_RADIUS_M / CELL_M
    path = _astar_margin(grid, start, goal, loose)
    if len(path) > 1:
        return path
    return _astar_margin(grid, start, goal, tight)


def _astar_margin(grid: GridMap, start: tuple[int, int], goal: tuple[int, int], margin: float) -> list[tuple[int, int]]:
    stride = 2 if max(grid.height, grid.width) >= 400 else 1
    # The route has to leave the cell the vehicle already occupies. A stricter
    # clearance or a coarse-grid snap used to move that cell to another place.
    start = (
        int(np.clip(start[0], 0, grid.height - 1)),
        int(np.clip(start[1], 0, grid.width - 1)),
    )
    goal = grid.nearest_free(goal[0], goal[1], margin)
    if stride == 1:
        trav = (grid.clearance >= margin).copy()
        trav[start] = True
        return _astar_grid(trav, start, goal)
    coarse_h = grid.height // stride
    coarse_w = grid.width // stride
    half = stride // 2
    rows = np.arange(coarse_h) * stride + half
    cols = np.arange(coarse_w) * stride + half
    trav = (grid.clearance[np.ix_(rows, cols)] >= margin).copy()
    coarse_start = (min(start[0] // stride, coarse_h - 1), min(start[1] // stride, coarse_w - 1))
    coarse_goal = (min(goal[0] // stride, coarse_h - 1), min(goal[1] // stride, coarse_w - 1))
    trav[coarse_start] = True
    coarse_goal = _nearest_true(trav, coarse_goal)
    coarse = _astar_grid(trav, coarse_start, coarse_goal)
    return [(row * stride + half, col * stride + half) for row, col in coarse]


def _nearest_true(mask: np.ndarray, cell: tuple[int, int]) -> tuple[int, int]:
    if mask[cell]:
        return cell
    rows, cols = np.where(mask)
    if len(rows) == 0:
        return cell
    d2 = (rows - cell[0]) ** 2 + (cols - cell[1]) ** 2
    index = int(np.argmin(d2))
    return int(rows[index]), int(cols[index])


def _astar_grid(trav: np.ndarray, start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]]:
    height, width = trav.shape
    if not (0 <= start[0] < height and 0 <= start[1] < width and trav[start]):
        return [start]
    if not (0 <= goal[0] < height and 0 <= goal[1] < width and trav[goal]):
        return [start]
    def heuristic(row: int, col: int) -> float:
        dr = abs(row - goal[0])
        dc = abs(col - goal[1])
        return max(dr, dc) + (math.sqrt(2) - 1.0) * min(dr, dc)

    start_i = start[0] * width + start[1]
    goal_i = goal[0] * width + goal[1]
    g_cost = np.full(height * width, np.inf)
    parent = np.full(height * width, -1, dtype=np.int32)
    closed = np.zeros(height * width, dtype=np.uint8)
    g_cost[start_i] = 0.0
    heap = [(heuristic(*start), start_i)]
    found = False
    while heap:
        _, current = heapq.heappop(heap)
        if closed[current]:
            continue
        if current == goal_i:
            found = True
            break
        closed[current] = 1
        row, col = divmod(int(current), width)
        base = g_cost[current]
        for dr, dc, step in _NEIGHBORS:
            nr, nc = row + dr, col + dc
            if nr < 0 or nc < 0 or nr >= height or nc >= width or not trav[nr, nc]:
                continue
            nxt = nr * width + nc
            cost = base + step
            if cost < g_cost[nxt]:
                g_cost[nxt] = cost
                parent[nxt] = current
                heapq.heappush(heap, (cost + 1.2 * heuristic(nr, nc), nxt))
    if not found:
        return [start]
    path = []
    cursor = goal_i
    while cursor >= 0:
        row, col = divmod(int(cursor), width)
        path.append((row, col))
        if cursor == start_i:
            break
        cursor = int(parent[cursor])
    path.reverse()
    return path


def path_world(grid: GridMap, cells: list[tuple[int, int]]) -> np.ndarray:
    if not cells:
        return np.zeros((0, 2))
    return np.array([grid.world(r, c) for r, c in cells], dtype=float)


def _polyline_query(points: np.ndarray, poly: np.ndarray, cum: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Distance and station of each point onto poly. points is (K, 2)."""
    if len(poly) < 2:
        delta = points - poly[:1]
        return np.linalg.norm(delta, axis=1), np.zeros(len(points))
    segment = poly[1:] - poly[:-1]
    length2 = np.einsum("ij,ij->i", segment, segment) + 1e-12
    rel_x = points[:, None, 0] - poly[:-1][None, :, 0]
    rel_y = points[:, None, 1] - poly[:-1][None, :, 1]
    t = np.clip((rel_x * segment[:, 0] + rel_y * segment[:, 1]) / length2, 0.0, 1.0)
    closest_x = poly[:-1][None, :, 0] + t * segment[:, 0]
    closest_y = poly[:-1][None, :, 1] + t * segment[:, 1]
    d2 = (points[:, None, 0] - closest_x) ** 2 + (points[:, None, 1] - closest_y) ** 2
    index = np.argmin(d2, axis=1)
    rows = np.arange(len(points))
    dist = np.sqrt(d2[rows, index])
    station = cum[index] + t[rows, index] * np.sqrt(length2[index])
    return dist, station


def _body_gap(x, y, yaw, gx: float, gy: float):
    """Distance from a world point to the hull. Zero when the point is inside."""
    dx = gx - x
    dy = gy - y
    cos = np.cos(yaw)
    sin = np.sin(yaw)
    along = cos * dx + sin * dy
    cross = -sin * dx + cos * dy
    rear = -BODY_REAR_M
    front = BODY_LENGTH_M - BODY_REAR_M
    half = BODY_WIDTH_M / 2.0
    clamped_along = np.clip(along, rear, front)
    clamped_cross = np.clip(cross, -half, half)
    return np.hypot(along - clamped_along, cross - clamped_cross)


def _rear_blocked(grid: GridMap, x: float, y: float, yaw: float) -> bool:
    rear_x = x - BODY_REAR_M * math.cos(yaw)
    rear_y = y - BODY_REAR_M * math.sin(yaw)
    room = float(_clearance_at(grid, np.array([rear_x]), np.array([rear_y]))[0])
    return room < BODY_RADIUS_M + 0.06


def _footprint_clearance(grid: GridMap, x: np.ndarray, y: np.ndarray, yaw: np.ndarray) -> np.ndarray:
    """Minimum map clearance under the hull, not only under the rear axle."""
    cos = np.cos(yaw)
    sin = np.sin(yaw)
    front = BODY_LENGTH_M - BODY_REAR_M
    half = BODY_WIDTH_M / 2.0
    worst = np.full(np.shape(x), np.inf)
    for along, lateral in (
        (0.0, 0.0),
        (-BODY_REAR_M, 0.0),
        (front, 0.0),
        (-BODY_REAR_M, half),
        (-BODY_REAR_M, -half),
        (front, half),
        (front, -half),
    ):
        px = x + along * cos - lateral * sin
        py = y + along * sin + lateral * cos
        worst = np.minimum(worst, _clearance_at(grid, px, py))
    return worst


def _clearance_at(grid: GridMap, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    cols = np.clip(np.floor(xs / CELL_M).astype(int), 0, grid.width - 1)
    rows = grid.height - 1 - np.clip(np.floor(ys / CELL_M).astype(int), 0, grid.height - 1)
    inside = (xs >= 0.0) & (ys >= 0.0) & (xs < grid.width * CELL_M) & (ys < grid.height * CELL_M)
    values = grid.clearance[rows, cols] * CELL_M
    return np.where(inside, values, 0.0)


def _step_reference(state: np.ndarray, speed_cmd: np.ndarray, steer_cmd: np.ndarray, alpha_v: float, alpha_d: float, dt: float) -> np.ndarray:
    """state (K, 4) is x, y, yaw, v, with steer stored separately... use (K, 5): x y yaw v delta."""
    x, y, yaw, speed, steer = state.T
    speed = speed + dt * (-alpha_v * (speed - speed_cmd))
    steer = steer + dt * (-alpha_d * (steer - steer_cmd))
    speed = np.clip(speed, V_MIN, V_MAX)
    steer = np.clip(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    x = x + speed * np.cos(yaw) * dt
    y = y + speed * np.sin(yaw) * dt
    yaw = yaw + speed * np.tan(steer) / WHEELBASE_M * dt
    return np.column_stack([x, y, yaw, speed, steer])


def _rollout_cost(
    grid: GridMap,
    pose,
    poly: np.ndarray,
    cum: np.ndarray,
    samples: np.ndarray,
    alpha_v: float,
    alpha_d: float,
    goal: np.ndarray,
    goal_dist: float,
    total: float,
) -> np.ndarray:
    """Same stage cost the sampler uses, for one batch of control sequences."""
    count = samples.shape[0]
    state = np.repeat(np.array([[pose.x, pose.y, pose.yaw, pose.v, pose.delta]], dtype=float), count, axis=0)
    costs = np.zeros(count)
    _, station0 = _polyline_query(state[:, :2], poly, cum)
    prev_v = np.full(count, pose.v)
    prev_d = np.full(count, pose.delta)
    for step in range(samples.shape[1]):
        state = _step_reference(state, samples[:, step, 0], samples[:, step, 1], alpha_v, alpha_d, MPPI_DT)
        dist, station = _polyline_query(state[:, :2], poly, cum)
        clearance = _footprint_clearance(grid, state[:, 0], state[:, 1], state[:, 2])
        costs += 10.0 * dist * dist
        # Mild extra push off the walls, on top of the sharper bands below.
        costs += np.where(clearance < 0.70, 3.0 * (0.70 - clearance) ** 2, 0.0)
        costs += np.where(clearance < 0.55, 18.0 * (0.55 - clearance) ** 2, 0.0)
        # The centerline on this kind of map sits on the wall side of a wide cell.
        # Pay for that, but do not treat the hull merely touching 0.10 m as a crash:
        # a 0.20 m corridor never has more than that under the corners.
        costs += np.where(clearance < 0.28, 40.0 * (0.28 - clearance) ** 2, 0.0)
        costs += np.where(clearance < 0.05, 800.0, 0.0)
        costs += np.where(clearance < 0.30, 2.2 * samples[:, step, 0] ** 2, 0.0)
        tangent = _heading_at(poly, cum, station)
        herr = np.arctan2(np.sin(state[:, 2] - tangent), np.cos(state[:, 2] - tangent))
        costs += np.where(dist < 0.4, 5.0 * herr * herr, 0.0)
        if goal_dist < 0.55:
            # The last centimetres: a point just off the front corner is not on
            # the path tangent, so pull the hull over the point itself.
            gap = _body_gap(state[:, 0], state[:, 1], state[:, 2], float(goal[0]), float(goal[1]))
            costs += 900.0 * gap * gap
        costs += 0.08 * (samples[:, step, 0] - prev_v) ** 2
        costs += 0.35 * (samples[:, step, 1] - prev_d) ** 2
        # Pay when the speed command flips from forward to reverse or back.
        costs += np.where(
            samples[:, step, 0] * prev_v < 0.0,
            4.0 * np.abs(samples[:, step, 0] - prev_v),
            0.0,
        )
        prev_v = samples[:, step, 0]
        prev_d = samples[:, step, 1]
        costs -= 0.35 * station
    look = min(total, float(station0.mean()) + 3.5)
    look_xy = _point_at(poly, cum, look)
    costs += 2.2 * np.hypot(state[:, 0] - look_xy[0], state[:, 1] - look_xy[1])
    costs -= 1.6 * (station - station0)
    return costs


def _clearance_gpu(grid: GridMap) -> torch.Tensor:
    key = id(grid.clearance)
    cached = _CLEARANCE_GPU.get(key)
    if cached is None or cached.device != _DEVICE:
        cached = torch.as_tensor(np.ascontiguousarray(grid.clearance), dtype=torch.float64, device=_DEVICE)
        _CLEARANCE_GPU.clear()
        _CLEARANCE_GPU[key] = cached
    return cached


def _clearance_at_gpu(table: torch.Tensor, height: int, width: int, xs: torch.Tensor, ys: torch.Tensor) -> torch.Tensor:
    cols = torch.clamp(torch.floor(xs / CELL_M).to(torch.long), 0, width - 1)
    rows_up = torch.clamp(torch.floor(ys / CELL_M).to(torch.long), 0, height - 1)
    rows = height - 1 - rows_up
    inside = (xs >= 0.0) & (ys >= 0.0) & (xs < width * CELL_M) & (ys < height * CELL_M)
    values = table[rows, cols] * CELL_M
    return torch.where(inside, values, torch.zeros_like(values))


def _rollout_cost_gpu(
    grid: GridMap,
    pose,
    poly: np.ndarray,
    cum: np.ndarray,
    samples: np.ndarray,
    alpha_v: float,
    alpha_d: float,
    goal: np.ndarray,
    goal_dist: float,
    total: float,
    crawl_weight: float = 2.2,
) -> np.ndarray:
    """MPPI stage cost on cuda:0. Same terms as ``_rollout_cost``."""
    device = _DEVICE
    count, steps = samples.shape[0], samples.shape[1]
    cmd = torch.as_tensor(samples, dtype=torch.float64, device=device)
    poly_t = torch.as_tensor(poly, dtype=torch.float64, device=device)
    cum_t = torch.as_tensor(cum, dtype=torch.float64, device=device)
    table = _clearance_gpu(grid)
    height, width = grid.height, grid.width
    segment = poly_t[1:] - poly_t[:-1]
    length2 = (segment * segment).sum(dim=1) + 1e-12
    seg_len = torch.sqrt(length2)
    front = BODY_LENGTH_M - BODY_REAR_M
    half = BODY_WIDTH_M / 2.0
    offsets = torch.tensor(
        [
            [0.0, 0.0],
            [-BODY_REAR_M, 0.0],
            [front, 0.0],
            [-BODY_REAR_M, half],
            [-BODY_REAR_M, -half],
            [front, half],
            [front, -half],
        ],
        dtype=torch.float64,
        device=device,
    )
    x = torch.full((count,), pose.x, dtype=torch.float64, device=device)
    y = torch.full((count,), pose.y, dtype=torch.float64, device=device)
    yaw = torch.full((count,), pose.yaw, dtype=torch.float64, device=device)
    speed = torch.full((count,), pose.v, dtype=torch.float64, device=device)
    steer = torch.full((count,), pose.delta, dtype=torch.float64, device=device)
    costs = torch.zeros(count, dtype=torch.float64, device=device)
    _, station0 = _polyline_gpu(x, y, poly_t, cum_t, segment, length2, seg_len)
    prev_v = torch.full((count,), pose.v, dtype=torch.float64, device=device)
    prev_d = torch.full((count,), pose.delta, dtype=torch.float64, device=device)
    near_goal = goal_dist < 0.55
    gx = float(goal[0])
    gy = float(goal[1])
    for step in range(steps):
        vcmd = cmd[:, step, 0]
        dcmd = cmd[:, step, 1]
        speed = speed + MPPI_DT * (-alpha_v * (speed - vcmd))
        steer = steer + MPPI_DT * (-alpha_d * (steer - dcmd))
        speed = torch.clamp(speed, V_MIN, V_MAX)
        steer = torch.clamp(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
        cos = torch.cos(yaw)
        sin = torch.sin(yaw)
        x = x + speed * cos * MPPI_DT
        y = y + speed * sin * MPPI_DT
        yaw = yaw + speed * torch.tan(steer) / WHEELBASE_M * MPPI_DT
        dist, station = _polyline_gpu(x, y, poly_t, cum_t, segment, length2, seg_len)
        cos = torch.cos(yaw)
        sin = torch.sin(yaw)
        px = x[:, None] + offsets[:, 0] * cos[:, None] - offsets[:, 1] * sin[:, None]
        py = y[:, None] + offsets[:, 0] * sin[:, None] + offsets[:, 1] * cos[:, None]
        clearance = _clearance_at_gpu(table, height, width, px, py).amin(dim=1)
        costs = costs + 10.0 * dist * dist
        costs = costs + torch.where(clearance < 0.70, 3.0 * (0.70 - clearance) ** 2, 0.0)
        costs = costs + torch.where(clearance < 0.55, 18.0 * (0.55 - clearance) ** 2, 0.0)
        costs = costs + torch.where(clearance < 0.28, 40.0 * (0.28 - clearance) ** 2, 0.0)
        costs = costs + torch.where(clearance < 0.05, 800.0, 0.0)
        costs = costs + torch.where(clearance < 0.30, crawl_weight * vcmd * vcmd, 0.0)
        tangent = _heading_gpu(poly_t, cum_t, station)
        herr = torch.atan2(torch.sin(yaw - tangent), torch.cos(yaw - tangent))
        costs = costs + torch.where(dist < 0.4, 5.0 * herr * herr, 0.0)
        if near_goal:
            dx = gx - x
            dy = gy - y
            along = cos * dx + sin * dy
            cross = -sin * dx + cos * dy
            rear = -BODY_REAR_M
            clamped_along = torch.clamp(along, rear, front)
            clamped_cross = torch.clamp(cross, -half, half)
            gap = torch.hypot(along - clamped_along, cross - clamped_cross)
            costs = costs + 900.0 * gap * gap
        costs = costs + 0.08 * (vcmd - prev_v) ** 2
        costs = costs + 0.35 * (dcmd - prev_d) ** 2
        costs = costs + torch.where(vcmd * prev_v < 0.0, 4.0 * torch.abs(vcmd - prev_v), 0.0)
        prev_v = vcmd
        prev_d = dcmd
        costs = costs - 0.35 * station
    look = min(total, float(station0.mean().item()) + 3.5)
    look_xy = _point_at(poly, cum, look)
    costs = costs + 2.2 * torch.hypot(x - look_xy[0], y - look_xy[1])
    costs = costs - 1.6 * (station - station0)
    return costs.detach().cpu().numpy()


def _polyline_gpu(x, y, poly, cum, segment, length2, seg_len):
    rel_x = x[:, None] - poly[:-1][None, :, 0]
    rel_y = y[:, None] - poly[:-1][None, :, 1]
    t = torch.clamp((rel_x * segment[:, 0] + rel_y * segment[:, 1]) / length2, 0.0, 1.0)
    closest_x = poly[:-1][None, :, 0] + t * segment[:, 0]
    closest_y = poly[:-1][None, :, 1] + t * segment[:, 1]
    d2 = (x[:, None] - closest_x) ** 2 + (y[:, None] - closest_y) ** 2
    index = torch.argmin(d2, dim=1)
    rows = torch.arange(x.shape[0], device=x.device)
    dist = torch.sqrt(d2[rows, index])
    station = cum[index] + t[rows, index] * seg_len[index]
    return dist, station


def _heading_gpu(poly: torch.Tensor, cum: torch.Tensor, station: torch.Tensor) -> torch.Tensor:
    station = torch.clamp(station, 0.0, cum[-1])
    index = torch.searchsorted(cum, station, right=True) - 1
    index = torch.clamp(index, 0, poly.shape[0] - 2)
    delta = poly[index + 1] - poly[index]
    return torch.atan2(delta[:, 1], delta[:, 0])


def mppi(
    grid: GridMap,
    pose,
    poly: np.ndarray,
    alpha_v: float,
    alpha_d: float,
    warm: np.ndarray | None,
    rng: np.random.Generator,
) -> tuple[list[dict], np.ndarray]:
    steps = int(round(MPPI_HORIZON / MPPI_DT))
    if len(poly) < 2:
        gx, gy = pose.x, pose.y
        poly = np.array([[pose.x, pose.y], [gx + 0.1, gy]], dtype=float)
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(cum[-1])
    goal = poly[-1]
    goal_dist = float(np.hypot(pose.x - goal[0], pose.y - goal[1]))
    rear_blocked = _rear_blocked(grid, pose.x, pose.y, pose.yaw)
    # A point in the side window cannot be covered by a pursuit arc: the car
    # would circle it. Back up until the point is in front of the bumper.
    if _beside_hull(pose, goal) and not rear_blocked:
        controls = _dock_controls(pose, goal, steps, alpha_v, alpha_d)
        return _keep_steer(_roll_nominal(pose, controls, alpha_v, alpha_d)), controls
    seed = _seed_controls(grid, pose, poly, cum, alpha_v, alpha_d, steps)
    tight = _path_room(grid, pose.x, pose.y, poly, cum) < 0.35
    shifted = None
    if warm is not None and warm.shape == seed.shape:
        shifted = np.vstack([warm[1:], warm[-1]])
        if rear_blocked:
            shifted[:, 0] = np.maximum(shifted[:, 0], 0.0)
        # A stale reverse command must not cancel a forward recovery in a corridor.
        forward_seed = float(np.median(seed[:, 0])) > 0.05
        warm_reverse = float(np.median(shifted[:, 0])) < -0.05
        if not (forward_seed and warm_reverse):
            retain = 0.55 if tight else 0.85
            seed = (1.0 - retain) * seed + retain * shifted
    samples = np.repeat(seed[None, :, :], MPPI_SAMPLES, axis=0)
    # The same smoothed cloud every replan. A fresh draw makes the weighted mean
    # jump even when the pose barely moved. Scale it down in a narrow corridor,
    # where a wide speed cloud is just a set of wall hits.
    noise_scale = 0.22 if tight else 0.55
    unit_v, unit_d = _noise_bank(steps)
    samples[:, :, 0] += unit_v * (0.7 * noise_scale)
    samples[:, :, 1] += unit_d * (0.08 * noise_scale)
    samples[0] = seed
    samples[:, :, 0] = np.clip(samples[:, :, 0], V_MIN, V_MAX)
    samples[:, :, 1] = np.clip(samples[:, :, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    # Keep a block of rollouts in reverse when the seed is already backing up,
    # otherwise the noise around a positive command never crosses zero.
    # Do not force reverse while the seed is following the path ahead.
    seed_reverse = float(np.median(seed[:, 0])) < -0.05
    if not rear_blocked and seed_reverse:
        n_rev = max(1, MPPI_SAMPLES // 5)
        reverse_speed = -np.abs(samples[-n_rev:, :, 0]) * (abs(V_MIN) / V_MAX)
        samples[-n_rev:, :, 0] = np.clip(reverse_speed, V_MIN, -0.2)
    elif rear_blocked:
        samples[:, :, 0] = np.maximum(samples[:, :, 0], 0.0)

    costs = _rollout_cost_gpu(grid, pose, poly, cum, samples, alpha_v, alpha_d, goal, goal_dist, total)

    shift = float(costs.min())
    span = float(np.median(np.abs(costs - shift))) + 1e-3
    # When one rollout misses the walls and the rest hit them, the median gap is
    # huge and a soft temperature lets the crashing samples drag the mean off the path.
    gap = float(np.median(costs) - shift)
    temperature = 0.05 if gap > 40.0 else 0.22
    weights = np.exp(-(costs - shift) / (temperature * span))
    weights /= np.sum(weights)
    blended = np.tensordot(weights, samples, axes=(0, 0))
    if shifted is not None:
        blended = 0.65 * blended + 0.35 * shifted
    blended[:, 0] = np.clip(blended[:, 0], V_MIN, V_MAX)
    blended[:, 1] = np.clip(blended[:, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    if rear_blocked:
        blended[:, 0] = np.maximum(blended[:, 0], 0.0)

    trajectory = _keep_steer(_roll_nominal(pose, blended, alpha_v, alpha_d, stop_reverse=rear_blocked))
    return trajectory, blended


_NOISE_BANK: tuple[np.ndarray, np.ndarray] | None = None


def _noise_bank(steps: int) -> tuple[np.ndarray, np.ndarray]:
    """Unit perturbations shared by every MPPI replan."""
    global _NOISE_BANK
    if _NOISE_BANK is None or _NOISE_BANK[0].shape != (MPPI_SAMPLES, steps):
        gen = np.random.default_rng(0)
        raw_v = gen.normal(0.0, 1.0, size=(MPPI_SAMPLES, steps))
        raw_d = gen.normal(0.0, 1.0, size=(MPPI_SAMPLES, steps))
        _NOISE_BANK = (_smooth_rows(raw_v), _smooth_rows(raw_d))
    return _NOISE_BANK


def ensemble_controls(
    current: np.ndarray,
    history: list[tuple[float, np.ndarray]],
    now: float,
    lam: float,
    k: int,
) -> np.ndarray:
    """Time-aligned mix of the last k plans. Age 0 has weight 1, age i has weight λ^i."""
    acc = np.zeros_like(current, dtype=float)
    weight_sum = 0.0
    aged = [(now, current)]
    aged.extend(reversed(history))
    for age, (stamp, seq) in enumerate(aged):
        if age >= k or seq.shape != current.shape:
            continue
        shift = int(round((now - stamp) / MPPI_DT))
        if shift < 0 or shift >= len(seq):
            continue
        aligned = seq[shift:]
        if shift:
            aligned = np.vstack([aligned, np.repeat(seq[-1:], shift, axis=0)])
        weight = lam**age
        acc += weight * aligned
        weight_sum += weight
    if weight_sum <= 0.0:
        return current.copy()
    mixed = acc / weight_sum
    mixed[:, 0] = np.clip(mixed[:, 0], V_MIN, V_MAX)
    mixed[:, 1] = np.clip(mixed[:, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    return mixed


def _smooth_rows(noise: np.ndarray) -> np.ndarray:
    padded = np.pad(noise, ((0, 0), (1, 1)))
    return 0.25 * padded[:, :-2] + 0.5 * padded[:, 1:-1] + 0.25 * padded[:, 2:]


def _weighted_mean(samples: np.ndarray, costs: np.ndarray, v_lo: float) -> np.ndarray:
    shift = float(costs.min())
    span = float(np.median(np.abs(costs - shift))) + 1e-3
    gap = float(np.median(costs) - shift)
    temperature = 0.06 if gap > 40.0 else 0.45
    weights = np.exp(-(costs - shift) / (temperature * span))
    weights /= np.sum(weights)
    blended = np.tensordot(weights, samples, axes=(0, 0))
    blended[:, 0] = np.clip(blended[:, 0], v_lo, V_MAX)
    blended[:, 1] = np.clip(blended[:, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    return blended


# Fixed-size CUDA graph so a few dozen candidates replay the whole horizon in one launch.
_GRAPH_PAD = 192
_GRAPH_BATCH = 128
_GRAPH_ITERS = 3
_GRAPHS: dict[tuple, "_GraphRollout"] = {}
_ICEM_ELITES: np.ndarray | None = None
_SAMPLER_RNG: np.random.Generator | None = None
# The bumper hold is invisible to the nominal model. A reverse kick must be
# executed as written; the ensemble of earlier forward plans would cancel it.
_execute_raw = False
_kick_plans = 0
# Plans left in a short reverse after the bumper holds a forward command,
# then a pause so the next forward attempt is not immediately cancelled.
_REVERSE_PLANS = 0
_REVERSE_COOLDOWN = 0
_WIGGLE = 1.0
_STOPPED = 0


def _sampler_rng(reset: bool) -> np.random.Generator:
    """Sampler noise, separate from the sensor stream."""
    global _SAMPLER_RNG
    if reset or _SAMPLER_RNG is None:
        _SAMPLER_RNG = np.random.default_rng(1)
    return _SAMPLER_RNG


def _search_seed(grid, pose, poly, alpha_v, alpha_d, warm):
    """Shared nominal seed: dock, geometric pursuit, and the shifted warm start."""
    steps = int(round(MPPI_HORIZON / MPPI_DT))
    if len(poly) < 2:
        poly = np.array([[pose.x, pose.y], [pose.x + 0.1, pose.y]], dtype=float)
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(cum[-1])
    goal = np.asarray(poly[-1], dtype=float)
    goal_dist = float(np.hypot(pose.x - goal[0], pose.y - goal[1]))
    rear_blocked = _rear_blocked(grid, pose.x, pose.y, pose.yaw)
    if _beside_hull(pose, goal) and not rear_blocked:
        dock = _dock_controls(pose, goal, steps, alpha_v, alpha_d)
        return {
            "steps": steps,
            "poly": poly,
            "cum": cum,
            "total": total,
            "goal": goal,
            "goal_dist": goal_dist,
            "rear_blocked": rear_blocked,
            "seed": None,
            "tight": False,
            "dock": dock,
            "v_lo": V_MIN,
        }
    seed = _seed_controls(grid, pose, poly, cum, alpha_v, alpha_d, steps)
    tight = _path_room(grid, pose.x, pose.y, poly, cum) < 0.35
    if warm is not None and warm.shape == seed.shape:
        shifted = np.vstack([warm[1:], warm[-1]])
        if rear_blocked:
            shifted[:, 0] = np.maximum(shifted[:, 0], 0.0)
        forward_seed = float(np.median(seed[:, 0])) > 0.05
        warm_reverse = float(np.median(shifted[:, 0])) < -0.05
        if not (forward_seed and warm_reverse):
            retain = 0.55 if tight else 0.85
            seed = (1.0 - retain) * seed + retain * shifted
    v_lo = 0.0 if rear_blocked else V_MIN
    seed[:, 0] = np.clip(seed[:, 0], v_lo, V_MAX)
    seed[:, 1] = np.clip(seed[:, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    return {
        "steps": steps,
        "poly": poly,
        "cum": cum,
        "total": total,
        "goal": goal,
        "goal_dist": goal_dist,
        "rear_blocked": rear_blocked,
        "seed": seed,
        "tight": tight,
        "dock": None,
        "v_lo": v_lo,
    }


def _fit_path(poly: np.ndarray, cum: np.ndarray, x: float, y: float, pad: int):
    """Keep the graph's polyline slot fixed. Longer paths keep a window around the robot."""
    nseg = len(poly) - 1
    if nseg <= pad:
        return poly, cum
    rel = np.array([x, y], dtype=float) - poly[:-1]
    segment = np.diff(poly, axis=0)
    length2 = np.sum(segment * segment, axis=1) + 1e-12
    t = np.clip(np.sum(rel * segment, axis=1) / length2, 0.0, 1.0)
    closest = poly[:-1] + t[:, None] * segment
    index = int(np.argmin(np.sum((closest - (x, y)) ** 2, axis=1)))
    start = max(0, index - 4)
    if start + pad > nseg:
        start = max(0, nseg - pad)
    stop = start + pad + 1
    return poly[start:stop], cum[start:stop]


def _colored_unit(rng: np.random.Generator, count: int, steps: int, beta: float) -> np.ndarray:
    """Unit-variance sequences with power spectrum 1/f^β. β=0 is white noise."""
    freq = np.fft.rfftfreq(steps)
    scale = np.zeros_like(freq)
    positive = freq > 0.0
    scale[positive] = freq[positive] ** (-beta / 2.0)
    white = rng.normal(size=(count, steps))
    colored = np.fft.irfft(np.fft.rfft(white, axis=1) * scale, n=steps, axis=1)
    colored /= np.maximum(colored.std(axis=1, keepdims=True), 1e-6)
    return colored


class _GraphRollout:
    """One captured horizon. Replaying it is the cost evaluation for every candidate."""

    def __init__(self, count: int, steps: int, table: torch.Tensor, height: int, width: int):
        device = table.device
        f64 = torch.float64
        self.count = count
        self.steps = steps
        self.pad = _GRAPH_PAD
        self.height = height
        self.width = width
        self.table = table
        self.cmd = torch.zeros((count, steps, 2), dtype=f64, device=device)
        self.poly = torch.zeros((self.pad + 1, 2), dtype=f64, device=device)
        self.cum = torch.zeros((self.pad + 1,), dtype=f64, device=device)
        self.mask = torch.ones((self.pad,), dtype=f64, device=device)
        self.px = torch.zeros((), dtype=f64, device=device)
        self.py = torch.zeros((), dtype=f64, device=device)
        self.yaw0 = torch.zeros((), dtype=f64, device=device)
        self.v0 = torch.zeros((), dtype=f64, device=device)
        self.d0 = torch.zeros((), dtype=f64, device=device)
        self.alpha_v = torch.ones((), dtype=f64, device=device)
        self.alpha_d = torch.ones((), dtype=f64, device=device)
        self.crawl = torch.tensor(2.2, dtype=f64, device=device)
        self.gx = torch.zeros((), dtype=f64, device=device)
        self.gy = torch.zeros((), dtype=f64, device=device)
        self.near = torch.zeros((), dtype=f64, device=device)
        self.total = torch.zeros((), dtype=f64, device=device)
        self.offsets = torch.tensor(
            [
                [0.0, 0.0],
                [-BODY_REAR_M, 0.0],
                [BODY_LENGTH_M - BODY_REAR_M, 0.0],
                [-BODY_REAR_M, BODY_WIDTH_M / 2.0],
                [-BODY_REAR_M, -BODY_WIDTH_M / 2.0],
                [BODY_LENGTH_M - BODY_REAR_M, BODY_WIDTH_M / 2.0],
                [BODY_LENGTH_M - BODY_REAR_M, -BODY_WIDTH_M / 2.0],
            ],
            dtype=f64,
            device=device,
        )
        self.costs: torch.Tensor | None = None
        self.graph = torch.cuda.CUDAGraph()
        self._capture()

    def _capture(self) -> None:
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.no_grad(), torch.cuda.stream(stream):
            for _ in range(2):
                self.costs = self._body()
        torch.cuda.current_stream().wait_stream(stream)
        with torch.no_grad(), torch.cuda.graph(self.graph):
            self.costs = self._body()

    def _polyline(self, x, y, segment, length2, seg_len):
        rel_x = x[:, None] - self.poly[:-1][None, :, 0]
        rel_y = y[:, None] - self.poly[:-1][None, :, 1]
        t = torch.clamp((rel_x * segment[:, 0] + rel_y * segment[:, 1]) / length2, 0.0, 1.0)
        closest_x = self.poly[:-1][None, :, 0] + t * segment[:, 0]
        closest_y = self.poly[:-1][None, :, 1] + t * segment[:, 1]
        d2 = (x[:, None] - closest_x) ** 2 + (y[:, None] - closest_y) ** 2
        d2 = d2 + self.mask[None, :] * 1e8
        index = torch.argmin(d2, dim=1)
        rows = torch.arange(self.count, device=x.device)
        dist = torch.sqrt(torch.clamp(d2[rows, index], min=0.0))
        station = self.cum[index] + t[rows, index] * seg_len[index]
        return dist, station

    def _body(self) -> torch.Tensor:
        device = self.cmd.device
        poly = self.poly
        cum = self.cum
        segment = poly[1:] - poly[:-1]
        length2 = (segment * segment).sum(dim=1) + 1e-12
        seg_len = torch.sqrt(length2)
        valid_last = torch.clamp((self.mask < 0.5).sum().to(torch.long) - 1, min=0)
        zeros = torch.zeros(self.count, dtype=torch.float64, device=device)
        x = self.px + zeros
        y = self.py + zeros
        yaw = self.yaw0 + zeros
        speed = self.v0 + zeros
        steer = self.d0 + zeros
        costs = torch.zeros(self.count, dtype=torch.float64, device=device)
        _, station0 = self._polyline(x, y, segment, length2, seg_len)
        prev_v = self.v0 + zeros
        prev_d = self.d0 + zeros
        front = BODY_LENGTH_M - BODY_REAR_M
        half = BODY_WIDTH_M / 2.0
        rear = -BODY_REAR_M
        zero = torch.zeros((), dtype=torch.float64, device=device)
        for _step in range(self.steps):
            vcmd = self.cmd[:, _step, 0]
            dcmd = self.cmd[:, _step, 1]
            speed = speed + MPPI_DT * (-self.alpha_v * (speed - vcmd))
            steer = steer + MPPI_DT * (-self.alpha_d * (steer - dcmd))
            speed = torch.clamp(speed, V_MIN, V_MAX)
            steer = torch.clamp(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
            cos = torch.cos(yaw)
            sin = torch.sin(yaw)
            x = x + speed * cos * MPPI_DT
            y = y + speed * sin * MPPI_DT
            yaw = yaw + speed * torch.tan(steer) / WHEELBASE_M * MPPI_DT
            dist, station = self._polyline(x, y, segment, length2, seg_len)
            cos = torch.cos(yaw)
            sin = torch.sin(yaw)
            px = x[:, None] + self.offsets[:, 0] * cos[:, None] - self.offsets[:, 1] * sin[:, None]
            py = y[:, None] + self.offsets[:, 0] * sin[:, None] + self.offsets[:, 1] * cos[:, None]
            cols = torch.clamp(torch.floor(px / CELL_M).to(torch.long), 0, self.width - 1)
            rows_up = torch.clamp(torch.floor(py / CELL_M).to(torch.long), 0, self.height - 1)
            rows = self.height - 1 - rows_up
            inside = (px >= 0.0) & (py >= 0.0) & (px < self.width * CELL_M) & (py < self.height * CELL_M)
            clearance = torch.where(inside, self.table[rows, cols] * CELL_M, zero).amin(dim=1)
            costs = costs + 10.0 * dist * dist
            costs = costs + torch.where(clearance < 0.70, 3.0 * (0.70 - clearance) ** 2, zero)
            costs = costs + torch.where(clearance < 0.55, 18.0 * (0.55 - clearance) ** 2, zero)
            costs = costs + torch.where(clearance < 0.28, 40.0 * (0.28 - clearance) ** 2, zero)
            costs = costs + torch.where(clearance < 0.05, 800.0, zero)
            costs = costs + torch.where(clearance < 0.30, self.crawl * vcmd * vcmd, zero)
            station_c = torch.clamp(station, min=zero, max=cum[-1])
            index = (station_c[:, None] >= cum[None, :-1]).sum(dim=1) - 1
            index = torch.minimum(torch.clamp(index, min=0), valid_last)
            delta = poly[index + 1] - poly[index]
            tangent = torch.atan2(delta[:, 1], delta[:, 0])
            herr = torch.atan2(torch.sin(yaw - tangent), torch.cos(yaw - tangent))
            costs = costs + torch.where(dist < 0.4, 5.0 * herr * herr, zero)
            dx = self.gx - x
            dy = self.gy - y
            along = cos * dx + sin * dy
            cross = -sin * dx + cos * dy
            clamped_along = torch.clamp(along, rear, front)
            clamped_cross = torch.clamp(cross, -half, half)
            gap = torch.hypot(along - clamped_along, cross - clamped_cross)
            costs = costs + self.near * 900.0 * gap * gap
            costs = costs + 0.08 * (vcmd - prev_v) ** 2
            costs = costs + 0.35 * (dcmd - prev_d) ** 2
            costs = costs + torch.where(vcmd * prev_v < 0.0, 4.0 * torch.abs(vcmd - prev_v), zero)
            prev_v = vcmd
            prev_d = dcmd
            costs = costs - 0.35 * station
        look_s = torch.minimum(self.total, station0.mean() + 3.5)
        look_s = torch.clamp(look_s, min=zero, max=cum[-1])
        span = torch.clamp(cum[1:] - cum[:-1], min=1e-9)
        frac = torch.clamp((look_s - cum[:-1]) / span, 0.0, 1.0)
        inside = (look_s >= cum[:-1]) & (look_s <= cum[1:]) & (self.mask < 0.5)
        first = inside & (torch.cumsum(inside.to(torch.int64), dim=0) == 1)
        weight = first.to(torch.float64)
        look_x = ((poly[:-1, 0] * (1.0 - frac) + poly[1:, 0] * frac) * weight).sum()
        look_y = ((poly[:-1, 1] * (1.0 - frac) + poly[1:, 1] * frac) * weight).sum()
        costs = costs + 2.2 * torch.hypot(x - look_x, y - look_y)
        costs = costs - 1.6 * (station - station0)
        return costs

    def __call__(self, samples, pose, poly, cum, alpha_v, alpha_d, goal, goal_dist, total, crawl_weight):
        window, window_cum = _fit_path(poly, cum, pose.x, pose.y, self.pad)
        nseg = len(window) - 1
        device = self.cmd.device
        points = torch.as_tensor(np.ascontiguousarray(window), dtype=torch.float64, device=device)
        knots = torch.as_tensor(np.ascontiguousarray(window_cum), dtype=torch.float64, device=device)
        self.poly.zero_()
        self.cum.zero_()
        self.poly[: nseg + 1].copy_(points)
        self.cum[: nseg + 1].copy_(knots)
        if nseg < self.pad:
            self.poly[nseg + 1 :].copy_(self.poly[nseg])
            self.cum[nseg + 1 :].copy_(self.cum[nseg])
        self.mask.fill_(1.0)
        self.mask[:nseg].fill_(0.0)
        command = torch.as_tensor(np.ascontiguousarray(samples), dtype=torch.float64, device=device)
        self.cmd.copy_(command)
        self.px.fill_(float(pose.x))
        self.py.fill_(float(pose.y))
        self.yaw0.fill_(float(pose.yaw))
        self.v0.fill_(float(pose.v))
        self.d0.fill_(float(pose.delta))
        self.alpha_v.fill_(float(alpha_v))
        self.alpha_d.fill_(float(alpha_d))
        self.crawl.fill_(float(crawl_weight))
        self.gx.fill_(float(goal[0]))
        self.gy.fill_(float(goal[1]))
        self.near.fill_(1.0 if goal_dist < 0.55 else 0.0)
        self.total.fill_(float(window_cum[-1]))
        with torch.no_grad():
            self.graph.replay()
        return self.costs.detach().cpu().numpy().copy()


def _graph_cost(grid, samples, pose, poly, cum, alpha_v, alpha_d, goal, goal_dist, total, crawl_weight=2.2):
    table = _clearance_gpu(grid)
    key = (_GRAPH_BATCH, samples.shape[1], grid.name)
    slot = _GRAPHS.get(key)
    if slot is None:
        slot = _GraphRollout(_GRAPH_BATCH, samples.shape[1], table, grid.height, grid.width)
        _GRAPHS[key] = slot
    return slot(samples, pose, poly, cum, alpha_v, alpha_d, goal, goal_dist, total, crawl_weight)


def _unstick(controls, ctx, grid, pose, warm):
    """The bumper can hold the body while the nominal model still sees open road.

    Same reverse kick the shooting MPC uses: measured speed stayed near zero
    after a forward command, and the rear is clear.
    """
    global _execute_raw, _kick_plans
    _execute_raw = False
    if warm is None or controls is None:
        _kick_plans = 0
        return controls
    rear_open = (not ctx["rear_blocked"]) and _edge_room(grid, pose.x, pose.y, pose.yaw, False) > 0.12
    start = (
        _kick_plans <= 0
        and ctx["goal_dist"] > 1.0
        and abs(pose.v) < 0.08
        and float(warm[0, 0]) > 0.25
        and rear_open
    )
    if start:
        _kick_plans = 5
    if _kick_plans <= 0 or not rear_open:
        _kick_plans = 0
        return controls
    _kick_plans -= 1
    _, station_now = _polyline_query(np.array([[pose.x, pose.y]], dtype=float), ctx["poly"], ctx["cum"])
    ahead = _point_at(ctx["poly"], ctx["cum"], min(ctx["total"], float(station_now[0]) + 0.5))
    error = wrap_pi(math.atan2(float(ahead[1] - pose.y), float(ahead[0] - pose.x)) - pose.yaw)
    controls = controls.copy()
    n_back = min(12, controls.shape[0])
    controls[:n_back, 0] = -0.6
    controls[:n_back, 1] = float(np.clip(-1.2 * error, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
    _execute_raw = True
    return controls


def _finish(pose, controls, alpha_v, alpha_d, rear_blocked):
    trajectory = _keep_steer(_roll_nominal(pose, controls, alpha_v, alpha_d, stop_reverse=rear_blocked))
    return trajectory, controls


def icem(grid, pose, poly, alpha_v, alpha_d, warm, rng):
    """iCEM: colored-noise samples, elite memory, and the best sequence.

    Population stays fixed so every iteration replays the same CUDA graph.
    The elite standard deviation still shrinks, which is the CEM half of the decay.
    """
    global _ICEM_ELITES, _execute_raw, _kick_plans
    _execute_raw = False
    if warm is None:
        _kick_plans = 0
    ctx = _search_seed(grid, pose, poly, alpha_v, alpha_d, warm)
    if ctx["dock"] is not None:
        _ICEM_ELITES = None
        return _finish(pose, ctx["dock"], alpha_v, alpha_d, ctx["rear_blocked"])
    rng = _sampler_rng(warm is None)
    steps = ctx["steps"]
    seed = ctx["seed"]
    v_lo = ctx["v_lo"]
    if warm is None:
        _ICEM_ELITES = None
    shift = max(1, int(round(PLAN_PERIOD / MPPI_DT)))
    carried = None
    if _ICEM_ELITES is not None and _ICEM_ELITES.shape[1:] == seed.shape:
        carried = np.concatenate([_ICEM_ELITES[:, shift:], np.repeat(_ICEM_ELITES[:, -1:], shift, axis=1)], axis=1)
    noise_scale = 0.22 if ctx["tight"] else 0.55
    mean = seed.copy()
    std = np.zeros_like(seed)
    std[:, 0] = 0.7 * noise_scale
    std[:, 1] = 0.08 * noise_scale
    elites = None
    kept = None
    best = seed.copy()
    best_cost = float("inf")
    pop = _GRAPH_BATCH
    elite_n = 20
    for iteration in range(_GRAPH_ITERS):
        noise_v = _colored_unit(rng, pop, steps, 1.0)
        noise_d = _colored_unit(rng, pop, steps, 1.0)
        samples = np.empty((pop, steps, 2))
        samples[:, :, 0] = mean[:, 0] + noise_v * std[:, 0]
        samples[:, :, 1] = mean[:, 1] + noise_d * std[:, 1]
        samples[0] = mean
        if kept is not None:
            samples[-len(kept) :] = kept
        if iteration == 0 and carried is not None:
            take = min(len(carried), max(1, int(round(0.3 * elite_n))))
            samples[1 : 1 + take] = carried[:take]
        samples[:, :, 0] = np.clip(samples[:, :, 0], v_lo, V_MAX)
        samples[:, :, 1] = np.clip(samples[:, :, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
        costs = _graph_cost(
            grid, samples, pose, ctx["poly"], ctx["cum"], alpha_v, alpha_d,
            ctx["goal"], ctx["goal_dist"], ctx["total"],
        )
        order = np.argsort(costs)
        elites = samples[order[:elite_n]]
        if float(costs[order[0]]) < best_cost:
            best_cost = float(costs[order[0]])
            best = elites[0].copy()
        mean = 0.2 * mean + 0.8 * elites.mean(axis=0)
        std = 0.2 * std + 0.8 * elites.std(axis=0)
        std[:, 0] = np.clip(std[:, 0], 0.04, 1.4)
        std[:, 1] = np.clip(std[:, 1], 0.008, 0.22)
        mean[:, 0] = np.clip(mean[:, 0], v_lo, V_MAX)
        mean[:, 1] = np.clip(mean[:, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
        keep_n = max(1, int(round(0.3 * elite_n)))
        kept = elites[:keep_n]
    _ICEM_ELITES = elites
    if ctx["rear_blocked"]:
        best[:, 0] = np.maximum(best[:, 0], 0.0)
    best = _unstick(best, ctx, grid, pose, warm)
    return _finish(pose, best, alpha_v, alpha_d, ctx["rear_blocked"])


def _expand_nodes(nodes: np.ndarray, steps: int) -> np.ndarray:
    """Piecewise-linear spline from control nodes to the rollout step."""
    n_nodes = nodes.shape[1]
    pos = np.linspace(0.0, n_nodes - 1, steps)
    lo = np.floor(pos).astype(int)
    hi = np.minimum(lo + 1, n_nodes - 1)
    frac = (pos - lo)[None, :, None]
    return nodes[:, lo] * (1.0 - frac) + nodes[:, hi] * frac


def dial_mpc(grid, pose, poly, alpha_v, alpha_d, warm, rng):
    """DIAL-MPC: anneal the sampling covariance on a handful of spline nodes.

    Three passes per replan, with noise that is smaller on the near nodes than
    on the far ones. The warm start carries the refined near-term command forward.
    """
    global _execute_raw, _kick_plans
    _execute_raw = False
    if warm is None:
        _kick_plans = 0
    ctx = _search_seed(grid, pose, poly, alpha_v, alpha_d, warm)
    if ctx["dock"] is not None:
        return _finish(pose, ctx["dock"], alpha_v, alpha_d, ctx["rear_blocked"])
    rng = _sampler_rng(warm is None)
    steps = ctx["steps"]
    seed = ctx["seed"]
    v_lo = ctx["v_lo"]
    n_nodes = 16
    pick = np.linspace(0, steps - 1, n_nodes).round().astype(int)
    mean = seed[pick]
    noise_scale = 0.22 if ctx["tight"] else 0.55
    level = np.linspace(0.35, 1.0, n_nodes)
    pop = _GRAPH_BATCH
    for scale in (1.0, 0.5, 0.25):
        nodes = np.repeat(mean[None, :, :], pop, axis=0)
        nodes[:, :, 0] += rng.normal(0.0, 1.0, size=(pop, n_nodes)) * (0.9 * noise_scale * scale * level)
        nodes[:, :, 1] += rng.normal(0.0, 1.0, size=(pop, n_nodes)) * (0.25 * noise_scale * scale * level)
        nodes[0] = mean
        nodes[:, :, 0] = np.clip(nodes[:, :, 0], v_lo, V_MAX)
        nodes[:, :, 1] = np.clip(nodes[:, :, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
        samples = _expand_nodes(nodes, steps)
        samples[:, :, 0] = np.clip(samples[:, :, 0], v_lo, V_MAX)
        samples[:, :, 1] = np.clip(samples[:, :, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
        costs = _graph_cost(
            grid, samples, pose, ctx["poly"], ctx["cum"], alpha_v, alpha_d,
            ctx["goal"], ctx["goal_dist"], ctx["total"],
        )
        mean = _weighted_mean(nodes, costs, v_lo)
    controls = _expand_nodes(mean[None, :, :], steps)[0]
    controls[:, 0] = np.clip(controls[:, 0], v_lo, V_MAX)
    controls[:, 1] = np.clip(controls[:, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    controls = _unstick(controls, ctx, grid, pose, warm)
    return _finish(pose, controls, alpha_v, alpha_d, ctx["rear_blocked"])


def mpc(
    grid: GridMap,
    pose,
    poly: np.ndarray,
    alpha_v: float,
    alpha_d: float,
    warm: np.ndarray | None,
    rng: np.random.Generator,
) -> tuple[list[dict], np.ndarray]:
    """Iterated shooting MPC on the nominal model and the same cost as MPPI.

    Clearance on the grid has no slope inside a cell, so a finite-difference
    step never sees a wall until the hull has already crossed it. Each
    iteration rolls out a cloud on GPU 0, keeps the lower-cost of the weighted
    mean and the best rollout, and tightens the search around that sequence.
    """
    steps = int(round(MPPI_HORIZON / MPPI_DT))
    if len(poly) < 2:
        gx, gy = pose.x, pose.y
        poly = np.array([[pose.x, pose.y], [gx + 0.1, gy]], dtype=float)
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(cum[-1])
    goal = poly[-1]
    goal_dist = float(np.hypot(pose.x - goal[0], pose.y - goal[1]))
    rear_blocked = _rear_blocked(grid, pose.x, pose.y, pose.yaw)
    if _beside_hull(pose, goal) and not rear_blocked:
        controls = _dock_controls(pose, goal, steps, alpha_v, alpha_d)
        return _keep_steer(_roll_nominal(pose, controls, alpha_v, alpha_d)), controls
    seed = _seed_controls(grid, pose, poly, cum, alpha_v, alpha_d, steps)
    tight = _path_room(grid, pose.x, pose.y, poly, cum) < 0.35
    if warm is not None and warm.shape == seed.shape:
        shifted = np.vstack([warm[1:], warm[-1]])
        if rear_blocked:
            shifted[:, 0] = np.maximum(shifted[:, 0], 0.0)
        forward_seed = float(np.median(seed[:, 0])) > 0.05
        warm_reverse = float(np.median(shifted[:, 0])) < -0.05
        if not (forward_seed and warm_reverse):
            retain = 0.25 if tight else 0.6
            seed = (1.0 - retain) * seed + retain * shifted
    v_lo = 0.0 if rear_blocked else V_MIN
    seed[:, 0] = np.clip(seed[:, 0], v_lo, V_MAX)
    seed[:, 1] = np.clip(seed[:, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
    center = seed
    population = 240
    noise_scale = 0.22 if tight else 1.0
    # In a narrow corridor the hull clearance stays under 0.30 m, and the full
    # crawl penalty then prefers stopping to driving the path. Ease it only
    # away from the goal; the last metre keeps the penalty so the car can dock.
    crawl_weight = 2.2 if goal_dist < 1.2 else (0.2 if tight else 2.2)
    for scale in (1.0, 0.5, 0.25):
        samples = np.repeat(center[None, :, :], population, axis=0)
        samples[:, :, 0] += _smooth_rows(rng.normal(0.0, 1.1 * noise_scale * scale, size=(population, steps)))
        samples[:, :, 1] += _smooth_rows(rng.normal(0.0, 0.12 * noise_scale * scale, size=(population, steps)))
        samples[0] = center
        samples[:, :, 0] = np.clip(samples[:, :, 0], v_lo, V_MAX)
        samples[:, :, 1] = np.clip(samples[:, :, 1], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
        costs = _rollout_cost_gpu(
            grid, pose, poly, cum, samples, alpha_v, alpha_d, goal, goal_dist, total, crawl_weight
        )
        blended = _weighted_mean(samples, costs, v_lo)
        best = samples[int(np.argmin(costs))]
        choice = np.stack([blended, best], axis=0)
        choice_cost = _rollout_cost_gpu(
            grid, pose, poly, cum, choice, alpha_v, alpha_d, goal, goal_dist, total, crawl_weight
        )
        center = choice[int(np.argmin(choice_cost))]
    # Forward was commanded and the body did not move: the bumper is holding a
    # corner the nominal model does not feel. Back off, then let the solver
    # drive again once the measured speed leaves zero.
    backed = warm is not None and float(warm[0, 0]) < -0.2
    pushed = warm is not None and float(warm[0, 0]) > 0.25
    if goal_dist > 1.0 and abs(pose.v) < 0.05 and not rear_blocked and (pushed or backed):
        if _edge_room(grid, pose.x, pose.y, pose.yaw, False) > 0.12:
            _, station_now = _polyline_query(np.array([[pose.x, pose.y]], dtype=float), poly, cum)
            ahead = _point_at(poly, cum, min(total, float(station_now[0]) + 0.5))
            error = wrap_pi(math.atan2(float(ahead[1] - pose.y), float(ahead[0] - pose.x)) - pose.yaw)
            center = center.copy()
            n_back = min(8, steps)
            center[:n_back, 0] = -0.4
            center[:n_back, 1] = float(np.clip(-1.2 * error, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
    trajectory = _keep_steer(_roll_nominal(pose, center, alpha_v, alpha_d, stop_reverse=rear_blocked))
    return trajectory, center


def inverse(grid, pose, poly, alpha_v, alpha_d, warm, rng):
    """Feasible curve along A*, then the inverse of the first-order actuators.

    The curve is a bicycle trajectory whose curvature fits in the steer stop and
    whose speed, including reverse, fits in one lag step of the nominal motor
    and servo. The commands are the exact inverse of those lags, so rolling the
    nominal model reproduces the curve.
    """
    global _execute_raw, _REVERSE_PLANS, _REVERSE_COOLDOWN, _STOPPED
    _execute_raw = True
    steps = int(round(MPPI_HORIZON / MPPI_DT))
    if len(poly) < 2:
        poly = np.array([[pose.x, pose.y], [pose.x + 0.1, pose.y]], dtype=float)
    # Round corners the bicycle can actually steer, bowing to the inside of the turn
    # where the outside wall is what the sharp polyline would clip.
    poly = _fillet_path(grid, poly, 0.55)
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    goal = poly[-1]
    rear_blocked = _rear_blocked(grid, pose.x, pose.y, pose.yaw)
    goal_dist = float(np.hypot(pose.x - goal[0], pose.y - goal[1]))
    # Euclidean proximity is not enough: the last corridor can leave the goal
    # on the far side of a wall. Dock only when the hull can drive the line.
    if goal_dist < 0.35:
        heading = math.atan2(float(goal[1] - pose.y), float(goal[0] - pose.x))
        aim = float(np.clip(1.2 * wrap_pi(heading - pose.yaw), -0.4, 0.4))
        controls = np.zeros((steps, 2))
        controls[:, 0] = 0.10
        controls[:, 1] = aim
        return _finish(pose, controls, alpha_v, alpha_d, False)
    line_clear = goal_dist < 0.50 and _approach_clear(grid, pose.x, pose.y, float(goal[0]), float(goal[1]))
    if line_clear or (_beside_hull(pose, goal) and not rear_blocked):
        controls = _dock_controls(pose, goal, steps, alpha_v, alpha_d)
        if rear_blocked:
            controls[:, 0] = np.maximum(controls[:, 0], 0.0)
        return _finish(pose, controls, alpha_v, alpha_d, False)
    speed = np.zeros(steps + 1)
    steer = np.zeros(steps + 1)
    speed[0] = float(pose.v)
    steer[0] = float(pose.delta)
    x, y, yaw = float(pose.x), float(pose.y), float(pose.yaw)
    rear0 = _edge_room(grid, x, y, yaw, False)
    front0 = _edge_room(grid, x, y, yaw, True)
    _, station0 = _polyline_query(np.array([[x, y]], dtype=float), poly, cum)
    tangent0 = float(_heading_at(poly, cum, station0)[0])
    error0 = abs(wrap_pi(tangent0 - yaw))
    # Sustained rest under a forward command. Reverse only to swing a large
    # heading error clear of a wall, not to abandon a corridor that is merely slow.
    held = (
        abs(float(pose.v)) < 0.04
        and warm is not None
        and len(warm) > 0
        and float(warm[0, 0]) > 0.12
    )
    if held:
        _STOPPED += 1
    else:
        _STOPPED = 0
    stuck = _STOPPED >= 5 and rear0 > 0.085 and goal_dist > 0.55 and (error0 > 0.7 or front0 < 0.11)
    if _REVERSE_PLANS > 0:
        _REVERSE_PLANS -= 1
        hold_reverse = True
        if _REVERSE_PLANS == 0:
            _REVERSE_COOLDOWN = 6
    elif _REVERSE_COOLDOWN > 0:
        _REVERSE_COOLDOWN -= 1
        hold_reverse = False
    elif stuck:
        _REVERSE_PLANS = 3
        hold_reverse = True
    else:
        hold_reverse = False
    for step in range(steps):
        v_now = float(speed[step])
        d_now = float(steer[step])
        _, station_now = _polyline_query(np.array([[x, y]], dtype=float), poly, cum)
        station = float(station_now[0])
        end = float(cum[-1])
        remain = max(0.0, end - station)
        point = _point_at(poly, cum, station)
        tangent = float(_heading_at(poly, cum, np.array([station]))[0])
        error = wrap_pi(tangent - yaw)
        # Positive when the axle is left of the directed path.
        cross = -(x - float(point[0])) * math.sin(tangent) + (y - float(point[1])) * math.cos(tangent)
        # Curvature of the current bend only. A longer look starts the next corner
        # while the nose is still finishing this one and drives it into the wall.
        look = 0.12
        ahead = float(_heading_at(poly, cum, np.array([min(end, station + look)]))[0])
        kappa_ff = wrap_pi(ahead - tangent) / look
        front = _edge_room(grid, x, y, yaw, True)
        rear = _edge_room(grid, x, y, yaw, False)
        # Negative speed yaws the other way, so the steer sign flips with the error.
        # Reverse when the path is behind the nose, or when the nose would meet a
        # wall before the heading can catch the tangent. A held bumper does the same
        # for a few replans: the nominal model never sees that hold.
        path_behind = abs(error) > 2.0 and rear > 0.12 and not rear_blocked
        if hold_reverse or path_behind:
            v_des = -0.45
            # v < 0 flips yaw, so the steer is the forward law with both signs flipped.
            d_des = float(np.clip(-1.2 * error + 2.0 * cross, -0.42, 0.42))
        else:
            far = float(_heading_at(poly, cum, np.array([min(end, station + 0.50)]))[0])
            turn_signed = wrap_pi(far - tangent)
            turn = abs(turn_signed)
            # Steer into a corner while still aligned, so a right angle finishes
            # before the nose passes it. A long look while misaligned starts the
            # next bend early and clips the wall.
            if abs(error) < 0.25 and turn > 1.0:
                feed = float(np.clip(0.40 * turn_signed, -0.48, 0.48))
            elif abs(error) < 0.35:
                feed = math.atan(WHEELBASE_M * kappa_ff)
            else:
                feed = 0.0
            d_des = float(np.clip(feed + 1.15 * error - 2.0 * cross, -0.48, 0.48))
            v_des = 0.34
            if abs(error) > 0.25 or abs(cross) > 0.04 or abs(kappa_ff) > 1.0 or turn > 0.4:
                v_des = 0.18
            if abs(error) > 0.55 or abs(cross) > 0.08 or turn > 0.8:
                v_des = 0.11
            if front < 0.10 or _nose_blocked(grid, x, y, yaw):
                v_des = min(v_des, 0.14)
            if remain < 0.7:
                v_des = min(v_des, max(0.14, remain * 0.55))
        if _body_gap(x, y, yaw, float(goal[0]), float(goal[1])) <= 1e-6:
            v_des, d_des = 0.0, 0.0
        v_next = _lag_toward(v_now, v_des, alpha_v, V_MIN, V_MAX)
        d_next = _lag_toward(d_now, d_des, alpha_d, -STEER_LIMIT_RAD, STEER_LIMIT_RAD)
        x2, y2, yaw2 = _bicycle_step(x, y, yaw, v_next, d_next, MPPI_DT)
        speed[step + 1] = v_next
        steer[step + 1] = d_next
        x, y, yaw = x2, y2, yaw2
    controls = np.column_stack([
        _invert_lag(speed, alpha_v, V_MIN, V_MAX),
        _invert_lag(steer, alpha_d, -STEER_LIMIT_RAD, STEER_LIMIT_RAD),
    ])
    trajectory, controls = _finish(pose, controls, alpha_v, alpha_d, False)
    # Keep LQR on this curve. A short polynomial replaces the rollout whenever
    # every sample is forward, and that polynomial cuts the corner.
    if trajectory:
        trajectory[-1]["v"] = min(float(trajectory[-1]["v"]), -0.2)
    return trajectory, controls


def _run_length(poly: np.ndarray, index: int, step: int) -> float:
    """Length of the straight run leaving `index` in `step` direction."""
    origin = poly[index]
    heading = None
    length = 0.0
    cursor = index
    while 0 < cursor < len(poly) - 1 or (step > 0 and cursor < len(poly) - 1) or (step < 0 and cursor > 0):
        nxt = cursor + step
        if nxt < 0 or nxt >= len(poly):
            break
        edge = poly[nxt] - poly[cursor] if step > 0 else poly[cursor] - poly[nxt]
        span = float(np.linalg.norm(edge))
        if span < 1e-6:
            cursor = nxt
            continue
        angle = math.atan2(edge[1], edge[0])
        if heading is None:
            heading = angle
        elif abs(wrap_pi(angle - heading)) > 0.2:
            break
        length += span
        cursor = nxt
        if length > 1.2:
            break
    return length


def _approach_clear(grid: GridMap, x: float, y: float, gx: float, gy: float) -> bool:
    """True when the hull can travel the straight line without crossing a wall."""
    dx = gx - x
    dy = gy - y
    dist = math.hypot(dx, dy)
    if dist < 1e-3:
        return True
    yaw = math.atan2(dy, dx)
    count = max(1, int(dist / 0.08))
    for sample in range(count + 1):
        px = x + dx * sample / count
        py = y + dy * sample / count
        if _hull_room(grid, px, py, yaw) < 0.09:
            return False
    return True


def _hull_room(grid: GridMap, x: float, y: float, yaw: float) -> float:
    """Smallest clearance under the hull rectangle."""
    cos = math.cos(yaw)
    sin = math.sin(yaw)
    front = BODY_LENGTH_M - BODY_REAR_M
    half = BODY_WIDTH_M / 2.0
    worst = 1e9
    for along in (-BODY_REAR_M, 0.0, front):
        for lateral in (-half, 0.0, half):
            px = x + along * cos - lateral * sin
            py = y + along * sin + lateral * cos
            worst = min(worst, float(_clearance_at(grid, np.array([px]), np.array([py]))[0]))
    return worst


def _fillet_path(grid: GridMap, poly: np.ndarray, radius: float) -> np.ndarray:
    """Replace a corner with an arc the steer stop can follow.

    The tangent is taken from the whole straight run, not from one grid cell,
    and the radius never drops below the bicycle's minimum.
    """
    if len(poly) < 3:
        return poly.copy()
    minimum = WHEELBASE_M / math.tan(STEER_LIMIT_RAD)
    radius = max(radius, minimum)
    points = [poly[0].copy()]
    index = 1
    while index < len(poly) - 1:
        back = poly[index] - points[-1]
        length_back = float(np.linalg.norm(back))
        forward = poly[index + 1] - poly[index]
        length_forward = float(np.linalg.norm(forward))
        if length_back < 1e-4 or length_forward < 1e-4:
            points.append(poly[index].copy())
            index += 1
            continue
        unit_back = back / length_back
        unit_forward = forward / length_forward
        cross = float(unit_back[0] * unit_forward[1] - unit_back[1] * unit_forward[0])
        dot = float(np.clip(np.dot(unit_back, unit_forward), -1.0, 1.0))
        phi = math.atan2(cross, dot)
        if abs(phi) < 0.2:
            points.append(poly[index].copy())
            index += 1
            continue
        ahead = _run_length(poly, index, 1)
        behind = max(length_back, _run_length(poly, index, -1))
        placed = False
        turn = abs(phi) / 2.0
        tan_half = math.tan(turn)
        for scale in (1.0, 0.75):
            want = radius * scale * tan_half
            tangent = min(want, 0.8 * behind, 0.8 * ahead)
            if tangent < 0.04:
                continue
            used = tangent / tan_half
            if used < minimum * 0.92:
                continue
            start = poly[index] - unit_back * tangent
            stop = poly[index] + unit_forward * tangent
            normal = np.array([-unit_back[1], unit_back[0]]) if phi > 0.0 else np.array([unit_back[1], -unit_back[0]])
            center = start + normal * used
            angle0 = math.atan2(start[1] - center[1], start[0] - center[0])
            angle1 = math.atan2(stop[1] - center[1], stop[0] - center[0])
            sweep = wrap_pi(angle1 - angle0)
            if phi > 0.0 and sweep < 0.0:
                sweep += 2.0 * math.pi
            elif phi < 0.0 and sweep > 0.0:
                sweep -= 2.0 * math.pi
            count = max(2, int(abs(sweep) * used / 0.05))
            arc = []
            clear = True
            for sample in range(count + 1):
                angle = angle0 + sweep * sample / count
                point = center + used * np.array([math.cos(angle), math.sin(angle)])
                arc.append(point)
                tangent_yaw = angle + (math.pi / 2.0 if sweep > 0.0 else -math.pi / 2.0)
                if _hull_room(grid, float(point[0]), float(point[1]), tangent_yaw) < 0.09:
                    clear = False
                    break
            if not clear:
                continue
            while len(points) > 1 and float(np.dot(points[-1] - start, unit_back)) > 0.01:
                points.pop()
            if float(np.linalg.norm(points[-1] - start)) > 0.02:
                points.append(start)
            points.extend(arc[1:])
            placed = True
            break
        if placed:
            # Skip vertices the outgoing tangent already passed.
            while index < len(poly) - 1 and float(np.dot(poly[index] - stop, unit_forward)) < -0.02:
                index += 1
            continue
        points.append(poly[index].copy())
        index += 1
    if float(np.linalg.norm(points[-1] - poly[-1])) > 0.02:
        points.append(poly[-1].copy())
    kept = [points[0]]
    for point in points[1:]:
        if float(np.linalg.norm(point - kept[-1])) < 0.02:
            continue
        if len(kept) >= 2:
            previous = kept[-1] - kept[-2]
            step = point - kept[-1]
            if float(np.dot(previous, step)) < 0.0 and float(np.linalg.norm(step)) < 0.08:
                continue
        kept.append(point)
    return np.asarray(kept, dtype=float)


def _lag_toward(value: float, command: float, alpha: float, lo: float, hi: float) -> float:
    """Next state of a first-order actuator stepped toward `command`."""
    command = float(np.clip(command, lo, hi))
    nxt = value + max(alpha, 1e-3) * MPPI_DT * (command - value)
    return float(np.clip(nxt, lo, hi))


def _invert_lag(values: np.ndarray, alpha: float, lo: float, hi: float) -> np.ndarray:
    """Command whose first-order lag reproduces `values` at the planning step."""
    scale = 1.0 / max(alpha * MPPI_DT, 1e-6)
    command = values[:-1] + (values[1:] - values[:-1]) * scale
    return np.clip(command, lo, hi)


def _bicycle_step(x: float, y: float, yaw: float, speed: float, steer: float, dt: float):
    nxt_x = x + speed * math.cos(yaw) * dt
    nxt_y = y + speed * math.sin(yaw) * dt
    nxt_yaw = wrap_pi(yaw + speed * math.tan(steer) / WHEELBASE_M * dt)
    return nxt_x, nxt_y, nxt_yaw


def _point_at(poly: np.ndarray, cum: np.ndarray, station: float) -> np.ndarray:
    station = float(np.clip(station, 0.0, cum[-1]))
    index = int(np.searchsorted(cum, station, side="right") - 1)
    index = min(max(index, 0), len(poly) - 2)
    span = cum[index + 1] - cum[index]
    frac = 0.0 if span < 1e-9 else (station - cum[index]) / span
    return poly[index] * (1.0 - frac) + poly[index + 1] * frac


def _beside_hull(pose, goal) -> bool:
    """True when the goal sits in the side window, where pursuit only orbits."""
    dx = float(goal[0] - pose.x)
    dy = float(goal[1] - pose.y)
    if math.hypot(dx, dy) > 0.55:
        return False
    along = math.cos(pose.yaw) * dx + math.sin(pose.yaw) * dy
    rear = -BODY_REAR_M
    front = BODY_LENGTH_M - BODY_REAR_M
    if along < rear - 0.05 or along > front + 0.04:
        return False
    return float(_body_gap(pose.x, pose.y, pose.yaw, goal[0], goal[1])) > 1e-4


def _dock_controls(pose, goal, steps: int, alpha_v: float, alpha_d: float) -> np.ndarray:
    """Reverse until the point is ahead of the bumper, then drive onto it."""
    controls = np.zeros((steps, 2))
    x, y, yaw = pose.x, pose.y, pose.yaw
    speed, steer = float(pose.v), float(pose.delta)
    front = BODY_LENGTH_M - BODY_REAR_M
    gx, gy = float(goal[0]), float(goal[1])
    for step in range(steps):
        dx = gx - x
        dy = gy - y
        along = math.cos(yaw) * dx + math.sin(yaw) * dy
        cross = -math.sin(yaw) * dx + math.cos(yaw) * dy
        speed_cmd = -0.7 if along < front - 0.01 else 0.7
        steer_cmd = float(np.clip(2.5 * cross, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
        if speed_cmd < 0.0:
            steer_cmd = -steer_cmd
        controls[step, 0] = speed_cmd
        controls[step, 1] = steer_cmd
        speed = speed + MPPI_DT * (-alpha_v * (speed - speed_cmd))
        steer = steer + MPPI_DT * (-alpha_d * (steer - steer_cmd))
        speed = float(np.clip(speed, V_MIN, V_MAX))
        steer = float(np.clip(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
        x += speed * math.cos(yaw) * MPPI_DT
        y += speed * math.sin(yaw) * MPPI_DT
        yaw = wrap_pi(yaw + speed * math.tan(steer) / WHEELBASE_M * MPPI_DT)
    return controls


def _nose_blocked(grid, x: float, y: float, yaw: float, extra: float = 0.14) -> bool:
    """True when a short step along the current heading puts the bumper in a wall."""
    px = x + extra * math.cos(yaw)
    py = y + extra * math.sin(yaw)
    return _edge_room(grid, px, py, yaw, True) < BODY_RADIUS_M + 0.01


def _edge_room(grid, x: float, y: float, yaw: float, forward: bool) -> float:
    cos = math.cos(yaw)
    sin = math.sin(yaw)
    along = (BODY_LENGTH_M - BODY_REAR_M) if forward else -BODY_REAR_M
    half = BODY_WIDTH_M / 2.0
    rooms = []
    for lateral in (-half, 0.0, half):
        px = x + along * cos - lateral * sin
        py = y + along * sin + lateral * cos
        rooms.append(float(_clearance_at(grid, np.array([px]), np.array([py]))[0]))
    return min(rooms)


def _path_room(grid, x: float, y: float, poly: np.ndarray, cum: np.ndarray) -> float:
    """Smallest clearance under the axle and along the next stretch of the path."""
    _, station = _polyline_query(np.array([[x, y]]), poly, cum)
    rooms = [float(_clearance_at(grid, np.array([x]), np.array([y]))[0])]
    base = float(station[0])
    for ahead in (0.25, 0.55):
        point = _point_at(poly, cum, min(float(cum[-1]), base + ahead))
        rooms.append(float(_clearance_at(grid, np.array([point[0]]), np.array([point[1]]))[0]))
    return float(min(rooms))


def _heading_at(poly: np.ndarray, cum: np.ndarray, station: np.ndarray) -> np.ndarray:
    station = np.clip(station, 0.0, float(cum[-1]))
    index = np.searchsorted(cum, station, side="right") - 1
    index = np.clip(index, 0, len(poly) - 2)
    delta = poly[index + 1] - poly[index]
    return np.arctan2(delta[:, 1], delta[:, 0])


def _seed_controls(grid, pose, poly, cum, alpha_v, alpha_d, steps) -> np.ndarray:
    controls = np.zeros((steps, 2))
    x, y, yaw, speed, steer = pose.x, pose.y, pose.yaw, float(pose.v), pose.delta
    _, station = _polyline_query(np.array([[x, y]]), poly, cum)
    station = float(station[0])
    for step in range(steps):
        _, station_now = _polyline_query(np.array([[x, y]]), poly, cum)
        station = float(station_now[0])
        room = _path_room(grid, x, y, poly, cum)
        # 0.20 m of clearance is a corridor barely wider than the hull.
        cap = float(np.clip(0.45 + 3.2 * max(0.0, room - 0.12), 0.45, V_MAX))
        look = 0.45 if room < 0.32 else 0.9
        end = float(cum[-1])
        ahead = _point_at(poly, cum, min(end, station + look))
        # Slow down before a square corner so the heading can settle while
        # the hull is still in the wider part of the bend.
        bend = _point_at(poly, cum, min(end, station + 0.7))
        bend_heading = math.atan2(bend[1] - ahead[1], bend[0] - ahead[0])
        near_heading = math.atan2(ahead[1] - y, ahead[0] - x)
        if abs(wrap_pi(bend_heading - near_heading)) > 0.6 and room < 0.35:
            cap = min(cap, 0.4)
        error = wrap_pi(near_heading - yaw)
        front_room = _edge_room(grid, x, y, yaw, True)
        rear_room = _edge_room(grid, x, y, yaw, False)
        # Distance the nose can still travel before the wall, turned into yaw
        # at full lock. If the heading error does not fit, back up and yaw there.
        yaw_budget = math.tan(STEER_LIMIT_RAD) / WHEELBASE_M * max(front_room - 0.06, 0.0)
        # Stopped with the nose in the wall: the forward command will never
        # start moving, so yaw out in reverse.
        stalled = abs(speed) < 0.12 and front_room < 0.12 and rear_room > 0.09
        if stalled or (abs(error) > yaw_budget + 0.15 and rear_room > 0.16):
            speed_cmd = -min(cap, 0.65)
            steer_cmd = -math.copysign(STEER_LIMIT_RAD, error if abs(error) > 1e-3 else 1.0)
        elif abs(error) > math.pi / 2 and rear_room >= BODY_RADIUS_M + 0.06:
            back = wrap_pi(error - math.pi)
            speed_cmd = -cap * max(0.35, math.cos(min(abs(back), 1.2)))
            steer_cmd = float(np.clip(-1.3 * back, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
        else:
            if abs(error) > 0.5:
                cap = min(cap, 0.55)
            speed_cmd = cap * max(0.4, math.cos(min(abs(error), 1.2)))
            steer_cmd = float(np.clip(1.5 * error, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
        controls[step, 0] = speed_cmd
        controls[step, 1] = steer_cmd
        speed = speed + MPPI_DT * (-alpha_v * (speed - speed_cmd))
        steer = steer + MPPI_DT * (-alpha_d * (steer - steer_cmd))
        speed = float(np.clip(speed, V_MIN, V_MAX))
        steer = float(np.clip(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
        x += speed * math.cos(yaw) * MPPI_DT
        y += speed * math.sin(yaw) * MPPI_DT
        yaw = wrap_pi(yaw + speed * math.tan(steer) / WHEELBASE_M * MPPI_DT)
    return controls


def _keep_steer(trajectory: list[dict]) -> list[dict]:
    """A forward polynomial throws away steer while the speed is below 0.25.

    The return curve copies this rollout instead once any sample backs up.
    The sentinel sits on the last sample, past the 0.1 s that is tracked
    before the next plan, so the car itself does not reverse for it.
    """
    if len(trajectory) < 3:
        return trajectory
    speeds = [item["v"] for item in trajectory[1:]]
    turning = max(abs(item["delta"]) for item in trajectory) > 0.15
    if turning and min(speeds) > -0.15:
        trajectory[-1]["v"] = -0.16
    return trajectory


def _roll_nominal(pose, controls: np.ndarray, alpha_v: float, alpha_d: float, stop_reverse: bool = False) -> list[dict]:
    speed = float(pose.v)
    if stop_reverse:
        speed = max(speed, 0.0)
    x, y, yaw, steer = pose.x, pose.y, pose.yaw, pose.delta
    samples = [_sample(0.0, x, y, yaw, speed, steer)]
    for step, (speed_cmd, steer_cmd) in enumerate(controls, start=1):
        speed = speed + MPPI_DT * (-alpha_v * (speed - speed_cmd))
        steer = steer + MPPI_DT * (-alpha_d * (steer - steer_cmd))
        speed = float(np.clip(speed, V_MIN, V_MAX))
        steer = float(np.clip(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
        x += speed * math.cos(yaw) * MPPI_DT
        y += speed * math.sin(yaw) * MPPI_DT
        yaw = wrap_pi(yaw + speed * math.tan(steer) / WHEELBASE_M * MPPI_DT)
        samples.append(_sample(step * MPPI_DT, x, y, yaw, speed, steer))
    return samples


def _sample(t, x, y, yaw, speed, steer) -> dict:
    return {"t": t, "x": x, "y": y, "yaw": yaw, "v": speed, "delta": steer}


def _poly_val(coef: np.ndarray, t: np.ndarray) -> np.ndarray:
    value = np.zeros_like(t, dtype=float)
    for power, weight in enumerate(coef):
        value = value + weight * t**power
    return value


def _poly_der(coef: np.ndarray, t: np.ndarray) -> np.ndarray:
    if len(coef) < 2:
        return np.zeros_like(t, dtype=float)
    return _poly_val(np.array([power * coef[power] for power in range(1, len(coef))]), t)


def _solve_quintic(y0, yp0, ypp0, sigma, y1, yp1, ypp1) -> np.ndarray | None:
    if sigma < 0.05:
        return None
    a0, a1, a2 = y0, yp0, ypp0 / 2.0
    s = sigma
    matrix = np.array(
        [
            [s**3, s**4, s**5],
            [3 * s**2, 4 * s**3, 5 * s**4],
            [6 * s, 12 * s**2, 20 * s**3],
        ],
        dtype=float,
    )
    rhs = np.array(
        [
            y1 - (a0 + a1 * s + a2 * s**2),
            yp1 - (a1 + 2 * a2 * s),
            ypp1 - 2 * a2,
        ],
        dtype=float,
    )
    try:
        a3, a4, a5 = np.linalg.solve(matrix, rhs)
    except np.linalg.LinAlgError:
        return None
    return np.array([a0, a1, a2, a3, a4, a5], dtype=float)


def _solve_quartic(s0, v0, a0, horizon, s1, v1) -> np.ndarray | None:
    if horizon < 0.05:
        return None
    b0, b1, b2 = s0, v0, a0 / 2.0
    matrix = np.array([[horizon**3, horizon**4], [3 * horizon**2, 4 * horizon**3]], dtype=float)
    rhs = np.array(
        [
            s1 - (b0 + b1 * horizon + b2 * horizon**2),
            v1 - (b1 + 2 * b2 * horizon),
        ],
        dtype=float,
    )
    try:
        b3, b4 = np.linalg.solve(matrix, rhs)
    except np.linalg.LinAlgError:
        return None
    return np.array([b0, b1, b2, b3, b4], dtype=float)


def _project(px, py, poly, cum, yaw_s, kappa_s):
    if len(poly) < 2:
        return 0.0, 0.0, 0.0, 0.0
    dist_pack = _polyline_query(np.array([[px, py]]), poly, cum)
    station = float(dist_pack[1][0])
    index = int(np.searchsorted(cum, station, side="right") - 1)
    index = min(max(index, 0), len(poly) - 2)
    span = max(cum[index + 1] - cum[index], 1e-9)
    frac = (station - cum[index]) / span
    point = poly[index] * (1 - frac) + poly[index + 1] * frac
    yaw = wrap_pi(yaw_s[index] * (1 - frac) + yaw_s[index + 1] * frac)
    kappa = float(kappa_s[index] * (1 - frac) + kappa_s[index + 1] * frac)
    tangent_x, tangent_y = math.cos(yaw), math.sin(yaw)
    cross = -(px - point[0]) * tangent_y + (py - point[1]) * tangent_x
    return station, float(cross), yaw, kappa


def build_return(pose, mppi_samples: list[dict], accel: float, limits: dict) -> list[dict]:
    if len(mppi_samples) < 2:
        return _hold(pose)
    poly = np.array([[item["x"], item["y"]] for item in mppi_samples], dtype=float)
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    yaw = np.unwrap([item["yaw"] for item in mppi_samples])
    kappa = np.zeros(len(mppi_samples))
    for index in range(len(mppi_samples) - 1):
        ds = max(seg[index], 1e-3)
        kappa[index] = wrap_pi(yaw[index + 1] - yaw[index]) / ds
    kappa[-1] = kappa[-2]
    times = np.array([item["t"] for item in mppi_samples])
    speeds = np.array([item["v"] for item in mppi_samples])
    # A forward polynomial cannot follow a path that backs up. Keep the rollout.
    if float(np.min(speeds[1:])) < -0.15:
        return _from_mppi(mppi_samples)

    def interp_at(station: float):
        station = float(np.clip(station, 0.0, cum[-1]))
        index = int(np.searchsorted(cum, station, side="right") - 1)
        index = min(max(index, 0), len(poly) - 2)
        span = max(cum[index + 1] - cum[index], 1e-9)
        frac = (station - cum[index]) / span
        xy = poly[index] * (1 - frac) + poly[index + 1] * frac
        heading = yaw[index] * (1 - frac) + yaw[index + 1] * frac
        curve = kappa[index] * (1 - frac) + kappa[index + 1] * frac
        return xy, heading, curve

    candidates = (0.15, 0.2, 0.25, 0.3, 0.4, 0.5)
    built = None
    for match_curvature in (True, False):
        for horizon in candidates:
            if horizon > float(times[-1]) + 1e-6:
                continue
            s_goal = float(np.interp(horizon, times, cum))
            v_goal = float(np.interp(horizon, times, speeds))
            s_close, y0, yaw_path, k_path = _project(pose.x, pose.y, poly, cum, yaw, kappa)
            if s_goal < s_close + 0.05:
                continue
            psi = wrap_pi(pose.yaw - yaw_path)
            kappa_v = math.tan(float(np.clip(pose.delta, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))) / WHEELBASE_M
            yp0 = (1.0 - k_path * y0) * math.tan(float(np.clip(psi, -0.8, 0.8)))
            ypp0 = kappa_v - k_path
            sigma = s_goal - s_close
            y_end = 0.0
            yp_end = 0.0
            ypp_end = 0.0 if match_curvature else ypp0
            y_coef = _solve_quintic(y0, yp0, ypp0, sigma, y_end, yp_end, ypp_end)
            s_coef = _solve_quartic(s_close, max(pose.v, 0.0), float(np.clip(accel, -8.0, 8.0)), horizon, s_goal, max(v_goal, 0.0))
            if y_coef is None or s_coef is None:
                continue
            curve = _sample_curve(y_coef, s_coef, s_close, horizon, interp_at)
            if curve is None:
                continue
            if _feasible(curve, limits):
                return curve
            built = curve
        if built is not None and not match_curvature:
            return built
    return _from_mppi(mppi_samples)


def _sample_curve(y_coef, s_coef, s_close, horizon, interp_at) -> list[dict] | None:
    count = int(round(horizon / PHYSICS_DT)) + 1
    ts = np.linspace(0.0, horizon, count)
    stations = _poly_val(s_coef, ts)
    if np.any(np.diff(stations) < -0.02):
        return None
    sigma = stations - s_close
    lateral = _poly_val(y_coef, sigma)
    lateral_d = _poly_der(y_coef, sigma)
    xs = np.zeros(count)
    ys = np.zeros(count)
    headings = np.zeros(count)
    for index, station in enumerate(stations):
        xy, heading, curve = interp_at(float(np.clip(station, 0.0, 1e9)))
        denom = max(0.25, 1.0 - curve * float(lateral[index]))
        xs[index] = xy[0] - float(lateral[index]) * math.sin(heading)
        ys[index] = xy[1] + float(lateral[index]) * math.cos(heading)
        headings[index] = heading + math.atan2(float(lateral_d[index]), denom)
    headings = np.unwrap(headings)
    speed = _poly_der(s_coef, ts)
    dt = horizon / max(count - 1, 1)
    yaw_rate = np.gradient(headings, dt)
    with np.errstate(divide="ignore", invalid="ignore"):
        kappa = np.where(speed > 0.25, yaw_rate / np.maximum(speed, 0.25), 0.0)
    steer = np.arctan(np.clip(WHEELBASE_M * kappa, -8.0, 8.0))
    accel = np.gradient(speed, dt)
    steer_rate = np.gradient(steer, dt)
    curve = []
    for index in range(count):
        curve.append(
            {
                "t": float(ts[index]),
                "x": float(xs[index]),
                "y": float(ys[index]),
                "yaw": wrap_pi(float(headings[index])),
                "v": float(speed[index]),
                "delta": float(steer[index]),
                "a": float(accel[index]),
                "delta_dot": float(steer_rate[index]),
            }
        )
    return curve


def _feasible(curve: list[dict], limits: dict) -> bool:
    speed = np.array([item["v"] for item in curve])
    steer = np.array([item["delta"] for item in curve])
    accel = np.array([item["a"] for item in curve])
    rate = np.array([item["delta_dot"] for item in curve])
    if np.any(speed < V_MIN - 0.4) or np.any(speed > V_MAX + 0.4):
        return False
    if np.any(np.abs(steer) > STEER_LIMIT_RAD + 0.05):
        return False
    if np.any(accel > limits["accel_max"] * 1.25) or np.any(accel < limits["accel_min"] * 1.25):
        return False
    if np.any(np.abs(rate) > limits["steer_rate_max"] * 1.25):
        return False
    return True


def _from_mppi(samples: list[dict]) -> list[dict]:
    if not samples:
        return []
    times = np.array([item["t"] for item in samples])
    horizon = float(times[-1])
    count = max(2, int(round(horizon / PHYSICS_DT)) + 1)
    ts = np.linspace(0.0, horizon, count)
    keys = ("x", "y", "v", "delta")
    series = {key: np.interp(ts, times, [item[key] for item in samples]) for key in keys}
    yaw = np.interp(ts, times, np.unwrap([item["yaw"] for item in samples]))
    accel = np.gradient(series["v"], PHYSICS_DT)
    rate = np.gradient(series["delta"], PHYSICS_DT)
    return [
        {
            "t": float(ts[index]),
            "x": float(series["x"][index]),
            "y": float(series["y"][index]),
            "yaw": wrap_pi(float(yaw[index])),
            "v": float(series["v"][index]),
            "delta": float(np.clip(series["delta"][index], -STEER_LIMIT_RAD, STEER_LIMIT_RAD)),
            "a": float(accel[index]),
            "delta_dot": float(rate[index]),
        }
        for index in range(count)
    ]


def _hold(pose) -> list[dict]:
    return [
        {
            "t": 0.0,
            "x": pose.x,
            "y": pose.y,
            "yaw": pose.yaw,
            "v": 0.0,
            "delta": pose.delta,
            "a": 0.0,
            "delta_dot": 0.0,
        },
        {
            "t": PHYSICS_DT,
            "x": pose.x,
            "y": pose.y,
            "yaw": pose.yaw,
            "v": 0.0,
            "delta": pose.delta,
            "a": 0.0,
            "delta_dot": 0.0,
        },
    ]
