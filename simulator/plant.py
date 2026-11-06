"""Reference and real brushed-motor / servo plants, sensor curves, odometry.

The controller only ever reads the nominal parameters. The integrator of the
simulator steps the drifting real parameters. Sensor curves are fixed for a
run and sit between the plant and both odometry and adaptation.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from simulator.config import PHYSICS_DT, STEER_LIMIT_RAD, V_MAX, V_MIN


MOTOR_KEYS = ("Ra", "La", "Ke", "Km", "J", "b", "Mc")
SERVO_KEYS = ("Ti", "K_amp", "Kp", "Kd", "Ra", "La", "Ke", "Km", "J", "b", "G")


def _motor_nominal() -> dict:
    """Wheel radius stays the old 12 V → 10 m/s gear. Voltage rails are the speed limits."""
    ra, ke, km, b, mc = 0.45, 0.05, 0.05, 8e-5, 0.02
    omega_at_12v = (km * 12.0 / ra - mc) / (km * ke / ra + b)
    radius = 10.0 / omega_at_12v
    mass = 1.4
    denom = km * ke / ra + b

    def voltage_for(speed: float) -> float:
        omega = speed / radius
        return (omega * denom + mc) * ra / km

    return {
        "Ra": ra,
        "La": 0.0012,
        "Ke": ke,
        "Km": km,
        "J": 8e-6 + mass * radius * radius,
        "b": b,
        "Mc": mc,
        "N": 1.0,
        "r": radius,
        "Umax": voltage_for(V_MAX),
        "Umin": voltage_for(V_MIN),
        "Imax": 12.0,
        "mass": mass,
    }


def _servo_nominal() -> dict:
    return {
        "Ti": 0.015,
        "K_amp": 2.4,
        "Kp": 16.0,
        "Kd": 0.9,
        "Ra": 1.6,
        "La": 0.003,
        "Ke": 0.03,
        "Km": 0.03,
        "J": 2.2e-5,
        "b": 2.2e-4,
        "G": 36.0,
        "Imax": 1.6,
        "Umax": 6.0,
    }


def motor_linear_gains(params: dict) -> tuple[float, float]:
    """First-order gains of v_dot + a v = b u after nominal load compensation."""
    inertia = params["J"]
    a = params["b"] / inertia + params["Ke"] * params["Km"] / (inertia * params["Ra"])
    b = (params["r"] / params["N"]) * params["Km"] / (inertia * params["Ra"])
    return float(a), float(b)


def load_voltage(params: dict) -> float:
    return float(params["Mc"] * params["Ra"] / params["Km"])


@dataclass
class MotorState:
    ia: float = 0.0
    omega: float = 0.0

    def speed(self, params: dict) -> float:
        return self.omega * params["r"] / params["N"]

    def step(self, voltage: float, params: dict, dt: float) -> float:
        voltage = float(np.clip(voltage, params["Umin"], params["Umax"]))
        sub = 8
        h = dt / sub
        ra, la = params["Ra"], params["La"]
        ke, km = params["Ke"], params["Km"]
        inertia, b, mc = params["J"], params["b"], params["Mc"]
        imax = params["Imax"]
        for _ in range(sub):
            dia = (voltage - ra * self.ia - ke * self.omega) / la
            self.ia = float(np.clip(self.ia + h * dia, -imax, imax))
            dom = (km * self.ia - b * self.omega - mc) / inertia
            self.omega += h * dom
        return self.speed(params)


@dataclass
class ServoState:
    voltage: float = 0.0
    current: float = 0.0
    omega: float = 0.0
    angle: float = 0.0

    def step(self, command: float, params: dict, dt: float) -> float:
        command = float(np.clip(command, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
        sub = 8
        h = dt / sub
        for _ in range(sub):
            error = command - self.angle
            demand = params["Kp"] * error - params["Kd"] * (self.omega / params["G"])
            target = np.clip(params["K_amp"] * demand, -params["Umax"], params["Umax"])
            self.voltage += h / params["Ti"] * (-self.voltage + target)
            di = (self.voltage - params["Ra"] * self.current - params["Ke"] * self.omega) / params["La"]
            self.current = float(np.clip(self.current + h * di, -params["Imax"], params["Imax"]))
            dom = (params["Km"] * self.current - params["b"] * self.omega) / params["J"]
            self.omega += h * dom
            self.angle += h * self.omega / params["G"]
            if self.angle > STEER_LIMIT_RAD:
                self.angle = STEER_LIMIT_RAD
                if self.omega > 0.0:
                    self.omega = 0.0
            elif self.angle < -STEER_LIMIT_RAD:
                self.angle = -STEER_LIMIT_RAD
                if self.omega < 0.0:
                    self.omega = 0.0
        return self.angle


def fit_servo_alpha(params: dict | None = None) -> float:
    """Rise of the nominal servo, reduced to the first-order reference pole."""
    params = params or _servo_nominal()
    servo = ServoState()
    command = 0.25
    dt = PHYSICS_DT
    angles = []
    for _ in range(80):
        angles.append(servo.step(command, params, dt))
    angles = np.asarray(angles)
    deriv = np.diff(angles) / dt
    error = command - angles[:-1]
    denom = float(np.dot(error, error))
    if denom < 1e-8:
        return 8.0
    alpha = float(np.dot(deriv, error) / denom)
    return float(np.clip(abs(alpha), 1.0, 40.0))


def nominal_actuator() -> dict:
    motor = _motor_nominal()
    servo = _servo_nominal()
    a, b = motor_linear_gains(motor)
    alpha_s = fit_servo_alpha(servo)
    return {
        "motor": motor,
        "servo": servo,
        "alpha_v": a,
        "beta_v": a,
        "b_v": b,
        "alpha_d": alpha_s,
        "beta_d": alpha_s,
        "accel_max": 8.0,
        "accel_min": -12.0,
        "steer_rate_max": 2.2,
    }


@dataclass
class SensorCurve:
    xs: np.ndarray
    ys: np.ndarray
    bias: float
    noise: float

    def read(self, value: float, rng: np.random.Generator) -> float:
        warped = float(np.interp(value, self.xs, self.ys))
        return warped + float(rng.normal(self.bias, self.noise))


def make_sensor(lo: float, hi: float, rng: np.random.Generator, noise: float, bias_std: float, wiggle: float, max_dev: float) -> SensorCurve:
    xs = np.linspace(lo, hi, 20)
    span = hi - lo
    kick = rng.normal(0.0, span * wiggle, size=20)
    kick = np.cumsum(kick)
    kick = kick - np.linspace(kick[0], kick[-1], 20)
    ys = xs + kick
    ys = ys - np.mean(ys - xs)
    slopes = np.diff(ys)
    floor = span / 20.0 * 0.35
    slopes = np.maximum(slopes, floor)
    ys = np.concatenate([[xs[0] + float(rng.normal(0.0, span * 0.004))], xs[0] + np.cumsum(slopes)])
    ys = ys - np.mean(ys - xs)
    ys = np.clip(ys, xs - max_dev, xs + max_dev)
    for index in range(1, len(ys)):
        if ys[index] <= ys[index - 1]:
            ys[index] = ys[index - 1] + 1e-4
    return SensorCurve(xs=xs, ys=ys, bias=float(rng.normal(0.0, bias_std)), noise=noise)


@dataclass
class Reality:
    """Real parameters: a fixed bias plus a slow return to that bias."""

    nominal_motor: dict
    nominal_servo: dict
    motor: dict = field(default_factory=dict)
    servo: dict = field(default_factory=dict)
    motor_bias: dict = field(default_factory=dict)
    servo_bias: dict = field(default_factory=dict)

    @classmethod
    def draw(cls, nominal_motor: dict, nominal_servo: dict, rng: np.random.Generator) -> "Reality":
        reality = cls(nominal_motor=nominal_motor, nominal_servo=nominal_servo)
        reality.motor = dict(nominal_motor)
        reality.servo = dict(nominal_servo)
        for key in MOTOR_KEYS:
            bias = float(rng.uniform(-0.15, 0.15))
            reality.motor_bias[key] = bias
            reality.motor[key] = nominal_motor[key] * (1.0 + bias)
        for key in SERVO_KEYS:
            bias = float(rng.uniform(-0.15, 0.15))
            reality.servo_bias[key] = bias
            reality.servo[key] = nominal_servo[key] * (1.0 + bias)
        return reality

    def drift(self, dt: float, rng: np.random.Generator) -> None:
        tau = 8.0
        for key in MOTOR_KEYS:
            target = self.nominal_motor[key] * (1.0 + self.motor_bias[key])
            sigma = 0.012 * abs(self.nominal_motor[key])
            self.motor[key] += dt * (target - self.motor[key]) / tau + sigma * np.sqrt(dt) * float(rng.normal())
            lo = 0.75 * self.nominal_motor[key]
            hi = 1.25 * self.nominal_motor[key]
            if lo > hi:
                lo, hi = hi, lo
            self.motor[key] = float(np.clip(self.motor[key], lo, hi))
        for key in SERVO_KEYS:
            target = self.nominal_servo[key] * (1.0 + self.servo_bias[key])
            sigma = 0.012 * abs(self.nominal_servo[key])
            self.servo[key] += dt * (target - self.servo[key]) / tau + sigma * np.sqrt(dt) * float(rng.normal())
            lo = 0.75 * self.nominal_servo[key]
            hi = 1.25 * self.nominal_servo[key]
            if lo > hi:
                lo, hi = hi, lo
            self.servo[key] = float(np.clip(self.servo[key], lo, hi))


def wrap_pi(angle: float) -> float:
    return float(np.arctan2(np.sin(angle), np.cos(angle)))


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    delta: float = 0.0

    def integrate(self, speed: float, steer: float, dt: float, wheelbase: float) -> None:
        steer = float(np.clip(steer, -STEER_LIMIT_RAD, STEER_LIMIT_RAD))
        self.x += speed * np.cos(self.yaw) * dt
        self.y += speed * np.sin(self.yaw) * dt
        self.yaw = wrap_pi(self.yaw + speed * np.tan(steer) / wheelbase * dt)
        self.v = speed
        self.delta = steer

    def copy(self) -> "Pose":
        return Pose(self.x, self.y, self.yaw, self.v, self.delta)
