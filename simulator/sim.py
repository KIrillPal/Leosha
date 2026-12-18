"""Closed loop: drifting plant, encoder odometry, A*, MPPI, return curve, LQR, MRAC."""

from __future__ import annotations

import threading
import time

import numpy as np

from simulator.config import (
    BODY_LENGTH_M,
    BODY_RADIUS_M,
    BODY_REAR_M,
    BODY_WIDTH_M,
    ENSEMBLE_K,
    ENSEMBLE_LAMBDA,
    MPPI_DT,
    MPPI_HORIZON,
    MPPI_SAMPLES,
    PHYSICS_DT,
    PLAN_PERIOD,
    ROBOT_RADIUS_M,
    STEER_LIMIT_RAD,
    V_MAX,
    V_MIN,
    WHEELBASE_M,
)
from simulator.control import MRAC, finite_lqr, tracking_command
from simulator.maps import grid_string, list_maps, load_map
import simulator.planning as planning
from simulator.clothoid import clothoid_path
from simulator.cpp_shooter import cpp_shooter
from simulator.hybrid_astar import hybrid_astar
from simulator.kino import kinodynamic_path
from simulator.racecar import REPLAN_GAP_S, race_car_path
from simulator.planning import (
    _keep_steer,
    _roll_nominal,
    astar,
    build_return,
    dial_mpc,
    ensemble_controls,
    icem,
    inverse,
    mpc,
    mppi,
    path_world,
)
from simulator.plant import (
    MOTOR_KEYS,
    SERVO_KEYS,
    MotorState,
    Pose,
    Reality,
    ServoState,
    load_voltage,
    make_sensor,
    nominal_actuator,
        wrap_pi,
)

_PLANNERS = ("mppi", "mpc", "icem", "dial", "inverse", "cpp")
# Grid A* stays the default. The other four are selectable global polylines.
GLOBAL_MODES = ("astar", "racecar", "hybrid_astar", "kinodynamic", "clothoid")
_STOCK_TIMING = (MPPI_DT, MPPI_HORIZON, MPPI_SAMPLES)
# A stop closer than this is still the same point. Farther, and the stretch ends.
_STUCK_LEAVE_M = 0.25
_STUCK_SPEED = 0.08
_HORIZON_CAP_S = 32.0
_ESCAPE_SPEED = 0.6
_ESCAPE_MOVE_M = 0.40
_ESCAPE_TIME_S = 2.0


def _restore_stock_timing() -> None:
    planning.MPPI_DT, planning.MPPI_HORIZON, planning.MPPI_SAMPLES = _STOCK_TIMING


class Simulation:
    def __init__(self, planner: str = "mppi", odom_mode: str = "estimate", global_mode: str = "astar") -> None:
        if planner not in _PLANNERS:
            raise ValueError(planner)
        if odom_mode not in ("estimate", "real"):
            raise ValueError(odom_mode)
        if global_mode not in GLOBAL_MODES:
            raise ValueError(global_mode)
        self.lock = threading.Lock()
        self.reference = nominal_actuator()
        names = list_maps()
        self.map_name = names[0] if names else "0.map"
        self.planner = planner
        self.odom_mode = odom_mode
        self.global_mode = global_mode
        self._init_run(self.map_name, np.random.default_rng())

    def _init_run(self, name: str, rng: np.random.Generator) -> None:
        self.rng = rng
        self.grid = load_map(name)
        self.map_name = name
        self.goal = (self.grid.goal_row, self.grid.goal_col)
        margin = ROBOT_RADIUS_M / self.grid.resolution
        start = self.grid.nearest_free(self.grid.start_row, self.grid.start_col, margin)
        self.start = start
        sx, sy = self.grid.world(*start)
        gx, gy = self.grid.world(*self.goal)
        yaw = float(np.arctan2(gy - sy, gx - sx))
        self.true = Pose(sx, sy, yaw, 0.0, 0.0)
        self.odom = Pose(sx, sy, yaw, 0.0, 0.0)
        self.odom_real = Pose(sx, sy, yaw, 0.0, 0.0)
        self.path_xy = np.zeros((0, 2))
        self.path_speed = None
        self.cell_path = []
        self.kino_stats = {}
        self._kino_retry = -1.0
        self.motor = MotorState()
        self.servo = ServoState()
        self.reality = Reality.draw(self.reference["motor"], self.reference["servo"], rng)
        self.speed_curve = make_sensor(V_MIN - 1.0, V_MAX + 2.0, rng, noise=0.02, bias_std=0.025, wiggle=0.006, max_dev=0.18)
        self.steer_curve = make_sensor(-0.7, 0.7, rng, noise=0.0012, bias_std=0.0008, wiggle=0.004, max_dev=0.004)
        b_v = self.reference["b_v"]
        alpha_v = self.reference["alpha_v"]
        self.mrac_v = MRAC(
            alpha=alpha_v,
            beta=self.reference["beta_v"],
            sign_b=1.0,
            gamma=0.08,
            ky=0.0,
            kg=alpha_v / max(b_v, 1e-6),
            ym=0.0,
            ky_lim=(-0.8, 0.8),
            kg_lim=(0.45, 2.2),
        )
        self.mrac_d = MRAC(
            alpha=self.reference["alpha_d"],
            beta=self.reference["beta_d"],
            sign_b=1.0,
            gamma=3.0,
            ky=0.0,
            kg=1.0,
            ym=0.0,
            ky_lim=(-2.0, 2.0),
            kg_lim=(0.3, 2.5),
        )
        self.time = 0.0
        self.plan_time = -1.0
        self.return_curve: list[dict] = []
        self.gains: list[np.ndarray] = []
        self.mppi_samples: list[dict] = []
        self.warm = None
        planning._REVERSE_PLANS = 0
        planning._REVERSE_COOLDOWN = 0
        planning._WIGGLE = 1.0
        planning._STOPPED = 0
        self.command_history: list[tuple[float, np.ndarray]] = []
        self.prev_estimate_speed = 0.0
        self.prev_real_speed = 0.0
        self.prev_command = (0.0, 0.0)
        self.trail: list[list[float]] = []
        self.odom_trail: list[list[float]] = []
        self.real_trail: list[list[float]] = []
        self.message = ""
        self.arrived = False
        self._astar_time = -1.0
        self._planned_goal = None
        self._stuck_xy: tuple[float, float] | None = None
        self._stuck_since = 0.0
        self._horizon_scale = 1
        self._escape: dict | None = None
        self._plan()

    def reset(self, name: str | None = None, seed: int | None = None) -> None:
        rng = np.random.default_rng() if seed is None else np.random.default_rng(int(seed))
        with self.lock:
            self._init_run(name or self.map_name, rng)

    def set_planner(self, mode: str) -> None:
        if mode not in _PLANNERS:
            raise ValueError(mode)
        with self.lock:
            if self.planner == mode:
                return
            self.planner = mode
            self.warm = None
            self.command_history = []
            self.plan_time = -1.0
            self._clear_stuck()

    def set_odom_mode(self, mode: str) -> None:
        if mode not in ("estimate", "real"):
            raise ValueError(mode)
        with self.lock:
            if self.odom_mode == mode:
                return
            self.odom_mode = mode
            self.warm = None
            self.command_history = []
            self.plan_time = -1.0

    def set_global_mode(self, mode: str) -> None:
        if mode not in GLOBAL_MODES:
            raise ValueError(mode)
        with self.lock:
            if self.global_mode == mode:
                return
            self.global_mode = mode
            self.path_xy = np.zeros((0, 2))
            self.path_speed = None
            self.cell_path = []
            self._astar_time = -1.0
            self._planned_goal = None
            self._kino_retry = -1.0
            self.warm = None
            self.command_history = []
            self.plan_time = -1.0
            self._clear_stuck()

    def set_global_method(self, mode: str) -> None:
        self.set_global_mode(mode)

    def _belief(self) -> Pose:
        return self.odom_real if self.odom_mode == "real" else self.odom

    def _base_horizon(self) -> float:
        return 2.0 if self.planner == "cpp" else MPPI_HORIZON

    def _plan_horizon(self) -> float:
        return min(self._base_horizon() * self._horizon_scale, _HORIZON_CAP_S)

    def _clear_stuck(self) -> None:
        self._escape = None
        self._stuck_xy = None
        self._stuck_since = 0.0
        self._horizon_scale = 1

    def _direction_room(self, x: float, y: float, yaw: float, forward: bool) -> float:
        bumper = self._bumper_clearance(x, y, yaw, forward)
        cos = float(np.cos(yaw))
        sin = float(np.sin(yaw))
        reach = 0.35 if forward else -0.35
        ahead = self._clearance(x + reach * cos, y + reach * sin)
        return min(bumper, ahead)

    def _side_room(self, x: float, y: float, yaw: float, forward: bool, left: bool) -> float:
        cos = float(np.cos(yaw))
        sin = float(np.sin(yaw))
        along = 0.2 if forward else -0.2
        lateral = 0.2 if left else -0.2
        return self._clearance(x + along * cos - lateral * sin, y + along * sin + lateral * cos)

    def _begin_escape(self) -> None:
        x, y, yaw = float(self.true.x), float(self.true.y), float(self.true.yaw)
        forward = self._direction_room(x, y, yaw, True) >= self._direction_room(x, y, yaw, False)
        self._escape = {
            "forward": forward,
            "until": self.time + _ESCAPE_TIME_S,
            "home": (x, y),
            "flip_at": self.time,
            "mark": (x, y, self.time),
            "hard": False,
            "flipped": False,
        }

    def _escape_command(self) -> tuple[float, float]:
        assert self._escape is not None
        forward = bool(self._escape["forward"])
        x, y, yaw = float(self.true.x), float(self.true.y), float(self.true.yaw)
        left = self._side_room(x, y, yaw, forward, True)
        right = self._side_room(x, y, yaw, forward, False)
        # Positive steer yaws left while going forward. Reverse flips that.
        steer = STEER_LIMIT_RAD if left >= right else -STEER_LIMIT_RAD
        if not self._escape["hard"] and abs(left - right) <= 0.02:
            steer = 0.0
        if not forward:
            steer = -steer
        speed = _ESCAPE_SPEED if forward else -_ESCAPE_SPEED
        return speed, float(np.clip(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))

    def _finish_escape(self) -> None:
        self._clear_stuck()
        self.warm = None
        self.command_history = []
        self.plan_time = -1.0

    def _update_stuck(self) -> None:
        """Double the horizon each second the body stays at a stop short of the goal.

        At the horizon cap, drive straight into the freer gap for up to two
        seconds, then plan again toward the original goal.
        """
        if self.arrived:
            self._clear_stuck()
            return
        if self._escape is not None:
            home = self._escape["home"]
            moved = float(np.hypot(self.true.x - home[0], self.true.y - home[1]))
            if moved >= _ESCAPE_MOVE_M or self.time >= self._escape["until"]:
                self._finish_escape()
                return
            mx, my, mt = self._escape["mark"]
            crept = float(np.hypot(self.true.x - mx, self.true.y - my))
            if crept >= 0.03:
                self._escape["mark"] = (float(self.true.x), float(self.true.y), self.time)
            elif (
                not self._escape["flipped"]
                and self.time - mt >= 0.25
                and self.time - self._escape["flip_at"] >= 0.3
            ):
                self._escape["hard"] = True
                self._escape["flipped"] = True
                self._escape["forward"] = not bool(self._escape["forward"])
                self._escape["flip_at"] = self.time
                self._escape["mark"] = (float(self.true.x), float(self.true.y), self.time)
            return
        here = (float(self.true.x), float(self.true.y))
        if self._stuck_xy is None:
            if abs(self.true.v) < _STUCK_SPEED:
                self._stuck_xy = here
                self._stuck_since = self.time
            return
        moved = float(np.hypot(here[0] - self._stuck_xy[0], here[1] - self._stuck_xy[1]))
        if moved >= _STUCK_LEAVE_M:
            self._clear_stuck()
            return
        if self.time - self._stuck_since < 1.0:
            return
        grown = self._base_horizon() * self._horizon_scale * 2
        if grown <= _HORIZON_CAP_S:
            self._horizon_scale *= 2
            self.warm = None
        else:
            # Still inside the same spot. A creep above the stop threshold
            # must not postpone the escape until the speed happens to dip.
            self._begin_escape()
        self._stuck_since += 1.0

    def set_goal(self, x: float, y: float) -> None:
        with self.lock:
            row, col = self.grid.cell(x, y)
            margin = ROBOT_RADIUS_M / self.grid.resolution
            self.goal = self.grid.nearest_free(row, col, margin)
            self.arrived = False
            self.command_history = []
            self.plan_time = -1.0
            self._clear_stuck()

    def step(self) -> None:
        dt = PHYSICS_DT
        with self.lock:
            self._step(dt)

    def _measure(self) -> tuple[float, float, float, float]:
        speed = self.motor.speed(self.reality.motor)
        steer = self.servo.angle
        return (
            speed,
            steer,
            self.speed_curve.read(speed, self.rng),
            self.steer_curve.read(steer, self.rng),
        )

    def _step(self, dt: float) -> None:
        raw_speed, raw_steer, speed_meas, steer_meas = self._measure()
        steer_meas = float(np.clip(steer_meas, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
        # Estimate: a tenth of the sensor distortion, without the constant noise bias.
        # Real odometry is updated with the true pose, from the actual wheel speed and steer.
        # Adaptation always reads the measurement.
        odom_speed = raw_speed + 0.1 * (speed_meas - self.speed_curve.bias - raw_speed)
        odom_steer = raw_steer + 0.1 * (steer_meas - self.steer_curve.bias - raw_steer)
        self.odom.integrate(odom_speed, odom_steer, dt, WHEELBASE_M)
        belief = self._belief()
        self.reality.drift(dt, self.rng)
        # The escape command replaces the tracker. A 32 s replan here
        # freezes the picture while the body is supposed to be moving.
        if self._escape is None and (self.plan_time < 0.0 or self.time - self.plan_time >= PLAN_PERIOD):
            self._plan()
        ref, gain = self._reference_now()
        tau_v = 1.0 / self.reference["alpha_v"]
        tau_d = 1.0 / self.reference["alpha_d"]
        if ref is None or gain is None:
            g_v, g_d = 0.0, 0.0
        else:
            g_v, g_d = tracking_command(ref, gain, belief, tau_v, tau_d)
        goal_xy = self.grid.world(*self.goal)
        goal_dist = float(np.hypot(belief.x - goal_xy[0], belief.y - goal_xy[1]))
        if self._escape is not None:
            g_v, g_d = self._escape_command()
        elif goal_dist < 1.6:
            g_v = min(g_v, max(0.5, goal_dist * 1.6))
        g_v, g_d = self._slew(g_v, g_d, dt)
        if _goal_inside_body(belief, goal_xy):
            self.arrived = True
        if self.arrived:
            g_v, g_d = 0.0, 0.0
        voltage_cmd = self.mrac_v.step(speed_meas, g_v, dt)
        steer_cmd = self.mrac_d.step(steer_meas, g_d, dt)
        voltage = voltage_cmd + load_voltage(self.reference["motor"])
        self.motor.step(voltage, self.reality.motor, dt)
        self.servo.step(steer_cmd, self.reality.servo, dt)
        true_speed = self.motor.speed(self.reality.motor)
        self._advance_true(true_speed, self.servo.angle, dt)
        self.prev_estimate_speed = odom_speed
        self.prev_command = (g_v, g_d)
        self.time += dt
        if int(self.time / dt) % 5 == 0:
            self.trail.append([self.true.x, self.true.y])
            self.odom_trail.append([self.odom.x, self.odom.y])
            self.real_trail.append([self.odom_real.x, self.odom_real.y])
            self.trail = self.trail[-500:]
            self.odom_trail = self.odom_trail[-500:]
            self.real_trail = self.real_trail[-500:]
        self._update_stuck()
        if self.arrived:
            self.message = "цель достигнута"
        elif self._escape is not None:
            self.message = "выезд вперёд" if self._escape["forward"] else "выезд назад"
        elif self._horizon_scale > 1:
            self.message = f"горизонт {self._plan_horizon():.1f} с"
        else:
            self.message = ""

    def _slew(self, speed: float, steer: float, dt: float) -> tuple[float, float]:
        prev_v, prev_d = self.prev_command
        speed = float(np.clip(speed, prev_v - self.reference["accel_max"] * dt, prev_v + self.reference["accel_max"] * dt))
        rate = self.reference["steer_rate_max"] * dt
        steer = float(np.clip(steer, prev_d - rate, prev_d + rate))
        return float(np.clip(speed, V_MIN, V_MAX)), float(np.clip(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))

    def _advance_true(self, speed: float, steer: float, dt: float) -> None:
        self.prev_real_speed = self.odom_real.v
        steer = float(np.clip(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
        nx, ny, nyaw = self._step_body(self.true.x, self.true.y, self.true.yaw, speed, steer, dt)
        # Only the bumper that is moving toward the wall can block the step.
        # A free rear must be allowed to reverse even if the nose is close to something.
        forward = speed >= 0.0
        old_clearance = self._bumper_clearance(self.true.x, self.true.y, self.true.yaw, forward)
        new_clearance = self._bumper_clearance(nx, ny, nyaw, forward)
        blocked = new_clearance < BODY_RADIUS_M and new_clearance <= old_clearance
        if blocked:
            nx, ny, nyaw = self.true.x, self.true.y, self.true.yaw
            self.motor.omega = 0.0
        else:
            rx, ry, ryaw = self._step_body(self.odom_real.x, self.odom_real.y, self.odom_real.yaw, speed, steer, dt)
            self.odom_real.x, self.odom_real.y, self.odom_real.yaw = rx, ry, ryaw
        self.true.x, self.true.y, self.true.yaw = float(nx), float(ny), float(nyaw)
        self.true.v = float(self.motor.speed(self.reality.motor))
        self.true.delta = float(self.servo.angle)
        self.odom_real.v = self.true.v
        self.odom_real.delta = self.true.delta

    def _step_body(self, x: float, y: float, yaw: float, speed: float, steer: float, dt: float) -> tuple[float, float, float]:
        nx = x + speed * np.cos(yaw) * dt
        ny = y + speed * np.sin(yaw) * dt
        nyaw = wrap_pi(yaw + speed * np.tan(steer) / WHEELBASE_M * dt)
        return float(nx), float(ny), float(nyaw)

    def _bumper_clearance(self, x: float, y: float, yaw: float, forward: bool) -> float:
        cos = float(np.cos(yaw))
        sin = float(np.sin(yaw))
        along = (BODY_LENGTH_M - BODY_REAR_M) if forward else -BODY_REAR_M
        half = BODY_WIDTH_M / 2.0
        worst = 1e9
        for lateral in (-half, 0.0, half):
            worst = min(worst, self._clearance(x + along * cos - lateral * sin, y + along * sin + lateral * cos))
        return worst

    def _clearance(self, x: float, y: float) -> float:
        row, col = self.grid.cell(x, y)
        if not self.grid.in_bounds(row, col):
            return 0.0
        return float(self.grid.clearance[row, col] * self.grid.resolution)

    def _vehicle_cell(self) -> tuple[int, int]:
        belief = self._belief()
        row, col = self.grid.cell(belief.x, belief.y)
        row = int(np.clip(row, 0, self.grid.height - 1))
        col = int(np.clip(col, 0, self.grid.width - 1))
        return row, col

    def _plan(self) -> None:
        # Belief only. The hidden true pose is not a planning input.
        pose = self._belief()
        self._update_global_path(pose)
        prev_speed = self.prev_real_speed if self.odom_mode == "real" else self.prev_estimate_speed
        accel = (pose.v - prev_speed) / PHYSICS_DT
        if self.planner == "cpp":
            planner = cpp_shooter
            lam, ensemble_k = 0.0, 1
            planning.MPPI_DT = 0.1
            planning.MPPI_SAMPLES = 64
        else:
            _restore_stock_timing()
            planner = {"mpc": mpc, "icem": icem, "dial": dial_mpc, "inverse": inverse}.get(self.planner, mppi)
            lam, ensemble_k = ENSEMBLE_LAMBDA, ENSEMBLE_K
        planning.MPPI_HORIZON = self._plan_horizon()
        planning._execute_raw = False
        t_plan = time.perf_counter()
        self.mppi_samples, raw = planner(
            self.grid,
            pose,
            self.path_xy,
            self.reference["alpha_v"],
            self.reference["alpha_d"],
            self.warm,
            self.rng,
        )
        self.plan_ms = (time.perf_counter() - t_plan) * 1000.0
        mixed = ensemble_controls(raw, self.command_history, self.time, lam, ensemble_k)
        if planning._execute_raw:
            mixed = raw.copy()
            self.command_history.clear()
        self.command_history.append((self.time, raw))
        keep = ensemble_k - 1
        self.command_history = self.command_history[-keep:] if keep else []
        self.warm = mixed
        self.mppi_samples = _keep_steer(
            _roll_nominal(pose, mixed, self.reference["alpha_v"], self.reference["alpha_d"])
        )
        if self.planner != "cpp":
            _restore_stock_timing()
        # The inverse curve is already feasible. A short polynomial cuts the corner.
        if self.planner == "inverse":
            self.return_curve = planning._from_mppi(self.mppi_samples)
        else:
            self.return_curve = build_return(pose, self.mppi_samples, accel, self.reference)
        self.gains = finite_lqr(
            self.return_curve,
            PHYSICS_DT,
            1.0 / self.reference["alpha_v"],
            1.0 / self.reference["alpha_d"],
        )
        self.plan_time = self.time

    def _update_global_path(self, pose) -> None:
        """Tracked polyline from the belief pose. Grid A* remains the default."""
        mode = self.global_mode
        if mode == "racecar":
            self._refresh_racecar(pose)
        elif mode == "hybrid_astar":
            self._refresh_hybrid(pose)
        elif mode == "kinodynamic":
            self._refresh_kino(pose)
        elif mode == "clothoid":
            self._refresh_clothoid(pose)
        else:
            self._refresh_astar(pose)

    def _refresh_astar(self, pose) -> None:
        off_path = _distance_to_path(self.path_xy, pose.x, pose.y) > 0.8
        stale = self.time - self._astar_time > 0.8 or self._planned_goal != self.goal or len(self.path_xy) < 2
        if off_path or stale:
            self.cell_path = astar(self.grid, self._vehicle_cell(), self.goal)
            self.path_xy = path_world(self.grid, self.cell_path)
            self.path_speed = None
            if len(self.path_xy) == 0:
                self.path_xy = np.array([[pose.x, pose.y]], dtype=float)
            else:
                self.path_xy[0] = (pose.x, pose.y)
            self._astar_time = self.time
            self._planned_goal = self.goal
        else:
            self.path_xy = _trim_path(self.path_xy, pose.x, pose.y)

    def _refresh_racecar(self, pose) -> None:
        off_path = _distance_to_path(self.path_xy, pose.x, pose.y) > 0.8
        goal_changed = self._planned_goal != self.goal
        missing = len(self.path_xy) < 2
        stale = goal_changed or missing
        if not missing and not goal_changed and self.time - self._astar_time < REPLAN_GAP_S:
            off_path = False
            stale = False
        if off_path or stale:
            self.cell_path = astar(self.grid, self._vehicle_cell(), self.goal)
            guess = path_world(self.grid, self.cell_path)
            self.path_xy = race_car_path(
                self.grid,
                guess,
                np.array([pose.x, pose.y], dtype=float),
                np.asarray(self.grid.world(*self.goal), dtype=float),
                float(pose.v),
            )
            self.path_speed = None
            if len(self.path_xy) < 2:
                self.path_xy = np.array([[pose.x, pose.y], list(self.grid.world(*self.goal))], dtype=float)
            self._astar_time = self.time
            self._planned_goal = self.goal
        else:
            self.path_xy = _trim_path(self.path_xy, pose.x, pose.y)

    def _refresh_hybrid(self, pose) -> None:
        off_path = _distance_to_path(self.path_xy, pose.x, pose.y) > 0.8
        stale = self.time - self._astar_time > 2.0 or self._planned_goal != self.goal or len(self.path_xy) < 2
        if off_path or stale:
            self.cell_path = []
            fresh = hybrid_astar(self.grid, pose, self.goal)
            goal_xy = self.grid.world(*self.goal)
            dist_goal = float(np.hypot(pose.x - goal_xy[0], pose.y - goal_xy[1]))
            fresh_len = _path_length(fresh)
            old_len = _path_length(self.path_xy)
            looping = dist_goal < 3.0 and fresh_len > max(2.4, dist_goal * 2.1) and old_len + 0.4 < fresh_len
            if looping and len(self.path_xy) >= 2 and _distance_to_path(self.path_xy, pose.x, pose.y) < 1.0:
                self.path_xy = _trim_path(self.path_xy, pose.x, pose.y)
            else:
                self.path_xy = fresh
            self.path_speed = None
            if len(self.path_xy) == 0:
                self.path_xy = np.array([[pose.x, pose.y]], dtype=float)
            else:
                self.path_xy[0] = (pose.x, pose.y)
            self._astar_time = self.time
            self._planned_goal = self.goal
        else:
            self.path_xy = _trim_path(self.path_xy, pose.x, pose.y)

    def _refresh_kino(self, pose) -> None:
        """Kinodynamic polyline from the belief pose. Grid A* is only the fallback."""
        goal_xy = self.grid.world(*self.goal)
        missing = len(self.path_xy) < 2
        goal_moved = self._planned_goal != self.goal
        end_ok = False
        if not missing:
            end_ok = float(np.hypot(self.path_xy[-1, 0] - goal_xy[0], self.path_xy[-1, 1] - goal_xy[1])) < 0.35
        # Drifting off a path that already ends at the goal used to request a new
        # search. On map 2 that search returned a 116-point shot and the arrival
        # went from 14.1 s to 17.8 s, and the warm stitch before it went to 48.7 s.
        due = goal_moved or missing or not end_ok
        if due and self.time < self._kino_retry and not goal_moved and not missing:
            due = False
        if due:
            started = time.perf_counter()
            result = kinodynamic_path(self.grid, pose, self.goal)
            wall = time.perf_counter() - started
            if result is not None and len(result.poly) >= 2:
                self.path_xy = np.asarray(result.poly, dtype=float)
                self.path_speed = np.asarray(result.speed, dtype=float)
                self.path_xy[0, 0] = float(pose.x)
                self.path_xy[0, 1] = float(pose.y)
                # #region agent log
                try:
                    _end = self.path_xy[-1]
                    _gap = float(np.hypot(_end[0] - goal_xy[0], _end[1] - goal_xy[1]))
                    with open("/opt/leo/.cursor/debug-d99f02.log", "a", encoding="utf-8") as _dbg:
                        _dbg.write(
                            f'{{"sessionId":"d99f02","hypothesisId":"H1","location":"sim.py:_refresh_kino",'
                            f'"message":"kino path","data":{{"t":{self.time:.3f},"exp":{int(result.expansions)},'
                            f'"pts":{len(self.path_xy)},"cost":{float(result.time_s):.3f},"end_gap":{_gap:.3f},'
                            f'"wall_ms":{wall * 1000:.1f}}},"timestamp":{int(time.time() * 1000)}}}\n'
                        )
                except Exception:
                    pass
                # #endregion
                self.kino_stats = {
                    "expansions": int(result.expansions),
                    "time_s": float(result.time_s),
                    "corridor_m": float(result.corridor_m),
                    "wall_s": float(wall),
                }
                self._kino_retry = -1.0
                print(
                    f"kino {self.map_name} t={self.time:.2f} exp={result.expansions} "
                    f"cost={result.time_s:.2f}s wall={wall:.2f}s pts={len(self.path_xy)}",
                    flush=True,
                )
            else:
                self._kino_retry = self.time + 1.5
                print(f"kino {self.map_name} t={self.time:.2f} no path wall={wall:.2f}s", flush=True)
                if missing:
                    self.cell_path = astar(self.grid, self._vehicle_cell(), self.goal)
                    self.path_xy = path_world(self.grid, self.cell_path)
                    self.path_speed = None
                    if len(self.path_xy) == 0:
                        self.path_xy = np.array([[pose.x, pose.y]], dtype=float)
                    else:
                        self.path_xy[0] = (pose.x, pose.y)
            self.cell_path = []
            self._astar_time = self.time
            self._planned_goal = self.goal
        else:
            self.path_xy, self.path_speed = _trim_path_speed(self.path_xy, self.path_speed, pose.x, pose.y)

    def _refresh_clothoid(self, pose) -> None:
        off_path = _distance_to_path(self.path_xy, pose.x, pose.y) > 0.8
        stale = self._planned_goal != self.goal or len(self.path_xy) < 2
        drifted = off_path and self.time - self._astar_time > 1.0
        if stale or drifted:
            goal_xy = self.grid.world(*self.goal)
            path = clothoid_path(self.grid, float(pose.x), float(pose.y), float(pose.yaw), goal_xy)
            if len(path) >= 2:
                self.path_xy = path
            else:
                self.path_xy = np.array(
                    [[pose.x, pose.y], [pose.x + 0.05 * np.cos(pose.yaw), pose.y + 0.05 * np.sin(pose.yaw)]],
                    dtype=float,
                )
            self.path_speed = None
            self.cell_path = []
            self._astar_time = self.time
            self._planned_goal = self.goal
        else:
            self.path_xy = _trim_path(self.path_xy, pose.x, pose.y)

    def _reference_now(self) -> tuple[dict | None, np.ndarray | None]:
        if len(self.return_curve) < 2 or not self.gains:
            return None, None
        index = int(round((self.time - self.plan_time) / PHYSICS_DT))
        index = max(0, min(index, len(self.gains) - 1, len(self.return_curve) - 1))
        return self.return_curve[index], self.gains[index]

    def snapshot(self) -> dict:
        with self.lock:
            goal_xy = self.grid.world(*self.goal)
            start_xy = self.grid.world(*self.start)
            ref, _gain = self._reference_now()

            def pose(item: Pose) -> dict:
                return {"x": item.x, "y": item.y, "yaw": item.yaw, "v": item.v, "delta": item.delta}

            def column(nominal: dict, real: dict, keys: tuple[str, ...]) -> list[dict]:
                rows = []
                for key in keys:
                    rows.append({"name": key, "ref": nominal[key], "real": real[key]})
                return rows

            return {
                "t": self.time,
                "map": self.map_name,
                "maps": list_maps(),
                "width": self.grid.width,
                "height": self.grid.height,
                "resolution": self.grid.resolution,
                "message": self.message,
                "planner": self.planner,
                "global_mode": self.global_mode,
                "global_method": self.global_mode,
                "global_modes": list(GLOBAL_MODES),
                "global_methods": list(GLOBAL_MODES),
                "horizon": self._plan_horizon(),
                "true": pose(self.true),
                "odom_mode": self.odom_mode,
                "odom": pose(self._belief()),
                "estimate": pose(self.odom),
                "real_odom": pose(self.odom_real),
                "start": {"x": start_xy[0], "y": start_xy[1]},
                "goal": {"x": goal_xy[0], "y": goal_xy[1]},
                "astar": _thin(self.path_xy, 500),
                "mppi": [[item["x"], item["y"]] for item in self.mppi_samples],
                "ret": _thin(np.array([[item["x"], item["y"]] for item in self.return_curve], dtype=float), 200),
                "ref": None if ref is None else {"x": ref["x"], "y": ref["y"]},
                "trail": self.trail[::2],
                "odom_trail": self.odom_trail[::2],
                "real_trail": self.real_trail[::2],
                "params": {
                    "motor": column(self.reference["motor"], self.reality.motor, MOTOR_KEYS),
                    "servo": column(self.reference["servo"], self.reality.servo, SERVO_KEYS),
                },
                "mrac": {
                    "v": {"ky": self.mrac_v.ky, "kg": self.mrac_v.kg, "y": self._belief().v, "ym": self.mrac_v.ym, "g": self.prev_command[0]},
                    "d": {"ky": self.mrac_d.ky, "kg": self.mrac_d.kg, "y": self._belief().delta, "ym": self.mrac_d.ym, "g": self.prev_command[1]},
                },
                "sensors": {
                    "v": {"x": self.speed_curve.xs.tolist(), "y": self.speed_curve.ys.tolist(), "bias": self.speed_curve.bias},
                    "d": {"x": self.steer_curve.xs.tolist(), "y": self.steer_curve.ys.tolist(), "bias": self.steer_curve.bias},
                },
                "alpha_v": self.reference["alpha_v"],
                "alpha_d": self.reference["alpha_d"],
            }

    def grid_payload(self) -> dict:
        with self.lock:
            return {
                "map": self.map_name,
                "width": self.grid.width,
                "height": self.grid.height,
                "resolution": self.grid.resolution,
                "grid": grid_string(self.grid),
            }


def _goal_inside_body(pose, goal_xy: tuple[float, float]) -> bool:
    dx = goal_xy[0] - pose.x
    dy = goal_xy[1] - pose.y
    along = np.cos(pose.yaw) * dx + np.sin(pose.yaw) * dy
    cross = -np.sin(pose.yaw) * dx + np.cos(pose.yaw) * dy
    rear = -BODY_REAR_M
    front = rear + BODY_LENGTH_M
    return rear <= along <= front and abs(cross) <= BODY_WIDTH_M / 2


def _path_length(poly: np.ndarray) -> float:
    if len(poly) < 2:
        return 1e9
    return float(np.linalg.norm(np.diff(np.asarray(poly, dtype=float), axis=0), axis=1).sum())


def _distance_to_path(poly: np.ndarray, x: float, y: float) -> float:
    if len(poly) == 0:
        return 1e6
    delta = poly - np.array([x, y])
    return float(np.min(np.einsum("ij,ij->i", delta, delta)) ** 0.5)


def _trim_path(poly: np.ndarray, x: float, y: float) -> np.ndarray:
    trimmed, _speed = _trim_path_speed(poly, None, x, y)
    return trimmed


def _trim_path_speed(poly: np.ndarray, speed, x: float, y: float):
    if len(poly) < 3:
        return poly, speed
    delta = poly - np.array([x, y])
    index = int(np.argmin(np.einsum("ij,ij->i", delta, delta)))
    index = max(0, index - 1)
    if speed is None or len(speed) != len(poly):
        return poly[index:], None
    return poly[index:], np.asarray(speed)[index:]


def _thin(points: np.ndarray, limit: int) -> list[list[float]]:
    if len(points) == 0:
        return []
    if len(points) <= limit:
        return points.tolist()
    index = np.linspace(0, len(points) - 1, limit).astype(int)
    return points[index].tolist()
