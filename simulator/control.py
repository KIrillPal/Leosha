"""Finite-horizon discrete LQR and first-order MRAC.

MRAC follows the first-order reference model from the adaptive-systems lab:
the plant parameters stay unknown, the reference pole is taken from the
nominal motor and servo, and the measured output is the warped encoder.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from simulator.config import STEER_LIMIT_RAD, V_MAX, V_MIN, WHEELBASE_M
from simulator.plant import wrap_pi


@dataclass
class MRAC:
    alpha: float
    beta: float
    sign_b: float
    gamma: float
    ky: float
    kg: float
    ym: float
    ky_lim: tuple[float, float]
    kg_lim: tuple[float, float]

    def reset(self, measurement: float) -> None:
        self.ym = measurement

    def step(self, measurement: float, command: float, dt: float) -> float:
        error = measurement - self.ym
        self.ky += dt * (-self.sign_b * self.gamma * measurement * error)
        self.kg += dt * (-self.sign_b * self.gamma * command * error)
        self.ky = float(np.clip(self.ky, *self.ky_lim))
        self.kg = float(np.clip(self.kg, *self.kg_lim))
        actuation = self.ky * measurement + self.kg * command
        self.ym += dt * (-self.alpha * self.ym + self.beta * command)
        return float(actuation)


def path_error(x: float, y: float, yaw: float, speed: float, steer: float, ref: dict) -> np.ndarray:
    dx = x - ref["x"]
    dy = y - ref["y"]
    heading = ref["yaw"]
    along = np.cos(heading) * dx + np.sin(heading) * dy
    cross = -np.sin(heading) * dx + np.cos(heading) * dy
    return np.array(
        [
            along,
            cross,
            wrap_pi(yaw - heading),
            speed - ref["v"],
            wrap_pi(steer - ref["delta"]),
        ],
        dtype=float,
    )


def _linearize(ref: dict, tau_v: float, tau_d: float) -> tuple[np.ndarray, np.ndarray]:
    speed = float(ref["v"])
    steer = float(np.clip(ref["delta"], -STEER_LIMIT_RAD + 1e-3, STEER_LIMIT_RAD - 1e-3))
    yaw_rate = speed * np.tan(steer) / WHEELBASE_M
    alpha = np.tan(steer) / WHEELBASE_M
    beta = speed / (WHEELBASE_M * np.cos(steer) ** 2)
    matrix_a = np.array(
        [
            [0.0, yaw_rate, 0.0, 1.0, 0.0],
            [-yaw_rate, 0.0, speed, 0.0, 0.0],
            [0.0, 0.0, 0.0, alpha, beta],
            [0.0, 0.0, 0.0, -1.0 / tau_v, 0.0],
            [0.0, 0.0, 0.0, 0.0, -1.0 / tau_d],
        ],
        dtype=float,
    )
    matrix_b = np.zeros((5, 2))
    matrix_b[3, 0] = 1.0 / tau_v
    matrix_b[4, 1] = 1.0 / tau_d
    return matrix_a, matrix_b


def finite_lqr(refs: list[dict], dt: float, tau_v: float, tau_d: float) -> list[np.ndarray]:
    """Backward Riccati along one return curve. Gains align with refs[:-1]."""
    count = len(refs) - 1
    if count <= 0:
        return []
    eye = np.eye(5)
    q = np.diag([8.0, 18.0, 8.0, 1.2, 0.6])
    r = np.diag([0.35, 0.55])
    terminal = np.diag([80.0, 160.0, 70.0, 8.0, 4.0])
    discrete = []
    for ref in refs[:-1]:
        matrix_a, matrix_b = _linearize(ref, tau_v, tau_d)
        discrete.append((eye + matrix_a * dt, matrix_b * dt))
    cost = terminal.copy()
    gains = [np.zeros((2, 5)) for _ in range(count)]
    for index in range(count - 1, -1, -1):
        matrix_a, matrix_b = discrete[index]
        gram = r + matrix_b.T @ cost @ matrix_b
        gram = gram + 1e-6 * np.eye(2)
        gain = np.linalg.solve(gram, matrix_b.T @ cost @ matrix_a)
        cost = q + matrix_a.T @ cost @ matrix_a - matrix_a.T @ cost @ matrix_b @ gain
        cost = 0.5 * (cost + cost.T)
        if not np.all(np.isfinite(cost)):
            return [np.zeros((2, 5)) for _ in range(count)]
        gains[index] = gain
    return gains


def tracking_command(ref: dict, gain: np.ndarray, pose, tau_v: float, tau_d: float) -> tuple[float, float]:
    error = path_error(pose.x, pose.y, pose.yaw, pose.v, pose.delta, ref)
    correction = -gain @ error
    if abs(ref["v"]) < 0.2:
        correction[1] = 0.0
    speed = ref["v"] + tau_v * ref["a"] + float(correction[0])
    steer = ref["delta"] + tau_d * ref["delta_dot"] + float(correction[1])
    speed = float(np.clip(speed, V_MIN, V_MAX))
    steer = float(np.clip(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
    return speed, steer
