"""RP1 steering pulses with ADS1115 feedback. No hardware imports at module load."""
from __future__ import annotations

import json
import logging
from logging.handlers import RotatingFileHandler
import math
import os
import statistics
import tempfile
import threading
import time
from collections import deque
from contextlib import contextmanager
from dataclasses import asdict, dataclass
from pathlib import Path

from .steering_adc import ADCReader, ADC_HZ

LOG = logging.getLogger("leo.client.steering")
LOG.setLevel(logging.INFO)  # Keep recovery events even with a quiet terminal.
STATE = Path.home() / ".local/state/leo/steering-kalman.json"
AIN1, AIN2 = 20, 21  # BCM, AIN1 reduces A0, AIN2 increases it
HZ, DUTY = 200, 70
MAX_CYCLES = 10  # 50 ms maximum uninterruptible motion
TRAVEL_V_PER_S = 4.8
TOLERANCE = .011
HOLD_BAND = .021


@dataclass
class KalmanCV:
    """Constant velocity model from servo_pid.py in volts and seconds."""

    pos: float = 1.65
    vel: float = 0.0
    p00: float = 0.012 ** 2
    p01: float = 0.0
    p11: float = 1.0
    meas_std: float = 0.012
    accel_std: float = 43.5

    def step(self, measured, dt):
        d2 = dt * dt
        q = self.accel_std ** 2
        a = self.p00 + 2 * dt * self.p01 + d2 * self.p11 + q * d2 * d2 / 4
        b = self.p01 + dt * self.p11 + q * d2 * dt / 2
        c = self.p11 + q * d2
        k = a / (a + self.meas_std ** 2)
        h = b / (a + self.meas_std ** 2)
        predicted = self.pos + dt * self.vel
        self.pos = predicted + k * (measured - predicted)
        self.vel += h * (measured - predicted)
        self.p00, self.p01, self.p11 = (1 - k) * a, (1 - k) * b, c - h * b
        return self.pos

    @classmethod
    def load(cls, path):
        try:
            values = json.loads(path.read_text())
            if not isinstance(values, dict) or set(values) != set(cls.__dataclass_fields__):
                raise ValueError("invalid fields")
            if not all(type(x) in (float, int) and math.isfinite(x) for x in values.values()):
                raise ValueError("invalid numbers")
            f = cls(**values)
            if not (0 <= f.pos <= 3.3 and abs(f.vel) < 100 and
                    0 < f.p00 <= 10 and 0 < f.p11 < 1000 and f.p01**2 <= f.p00*f.p11
                    and 0 < f.meas_std < 1 and 0 < f.accel_std < 1000):
                raise ValueError("invalid covariance, state or noise")
            return f
        except FileNotFoundError:
            return cls()
        except (ValueError, TypeError, OverflowError):
            LOG.warning("Invalid steering filter file, using defaults")
            return cls()

    def save(self, path):
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        out = tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False)
        try:
            with out:
                json.dump(asdict(self), out, allow_nan=False)
                out.flush()
                os.fsync(out.fileno())
            os.replace(out.name, path)
        finally:
            Path(out.name).unlink(missing_ok=True)


@contextmanager
def persistent_filter(path=STATE):
    state = KalmanCV.load(path)
    if not path.exists():
        state.save(path)
    try:
        yield state
    finally:
        state.save(path)


def targets(cal):
    left, center, right = (float(cal["wheel_" + key + "_v"]) for key in ("left", "center", "right"))
    low, high = sorted((left, right))
    if not (0.1 <= low < center < high <= 3.2 and min(center-low, high-center) >= 0.03):
        raise ValueError("Invalid wheel calibration")
    return {"left": left, "center": center, "right": right}


class PositionController:
    """Closed-loop position in volts. No persistent PWM, even if I2C hangs.

    Measured on Leo: a 50 ms burst at 70% moves about 0.21-0.24 V,
    including coast. A single 5 ms cycle from rest moves only 0.01 V.
    Approach in bounded bursts, observe motion between them, then hold
    with hysteresis so noise and backlash do not cause constant reversals.
    """

    def __init__(self, lockout_enabled=True):
        self.lockout_enabled = lockout_enabled
        self.target = None
        self.end = -math.inf
        self.duration = 0.
        self.direction = 0
        self.check_progress = False
        self.coasting = deque(maxlen=3)
        self.holding = False
        self.drift_since = None
        self.stalled = self.count = 0
        self.history = deque()

    def decide(self, now, target, measured, filtered, *, returning=False):
        if target != self.target:
            self.target = target
            self.holding = self.check_progress = False
            self.drift_since = None
            self.count = self.stalled = 0
        if target is None:
            return None
        if not all(math.isfinite(x) for x in (target, measured, filtered)):
            raise ValueError("Invalid steering feedback")
        age = now - self.end
        if age < .024 or abs(measured - filtered) > .035:
            return None

        # Use the closer of the median and Kalman estimate. Never drive
        # through a target that either estimate has already crossed.
        sign = 1 if target > filtered else -1
        distance = min(abs(target - filtered), sign * (target - measured))
        if self.holding:
            if distance <= HOLD_BAND:
                self.drift_since = None
                return None
            if self.drift_since is None:
                self.drift_since = now
            if now - self.drift_since < .035:
                return None
            self.holding = False
            self.count = self.stalled = 0
            self.drift_since = None

        # Near a target or before reversing, wait for the measured coast
        # to finish. Far away we can overlap the coast with the next burst.
        settle = .040 + self.duration * .55
        # A0 still moved 28 mV in 16 ms after a pair of overlapping
        # bursts on Leo. Don't trim or reverse while the linkage coasts.
        self.coasting.append(measured)
        if sign != self.direction or distance < .140:
            # Even a briefly flat median can precede another 30 mV of
            # travel. Wait out the linkage response after longer trains.
            if age < settle or (self.duration >= .015 and age < .078):
                return None
            if age < .095 and (len(self.coasting) < 3 or
                               abs(measured - self.coasting[0]) > .008):
                return None
        if self.check_progress:
            progress = self.direction * (measured - self.before)
            if self.lockout_enabled and progress < -.035:
                raise RuntimeError("Reversed steering feedback")
            self.stalled = self.stalled + 1 if progress < .004 else 0
            self.check_progress = False
        if distance <= TOLERANCE:
            if max(abs(target-measured), abs(target-filtered)) <= HOLD_BAND:
                self.holding = True
            return None
        if self.stalled >= 3 or self.count >= 24:
            raise RuntimeError("No steering progress or pulse budget exhausted")

        # Estimated remaining travel decays with time since motor-off.
        # A0 increases faster than it decreases at the first valid window.
        # Reserve 45/65 mV after a full burst, none at rest.
        coast_gain = 1.1 if sign > 0 else 1.6
        coast = coast_gain * self.duration * max(0., (settle - age) / .045)
        if age < settle and sign == self.direction:
            # At the first reading after PWM, A0 can lag travel by over
            # 100 mV. Bound the next burst by the predicted endpoint of
            # the previous one. Travel per second of PWM is higher
            # returning to center than approaching the mechanical limits.
            travel_rate = TRAVEL_V_PER_S if returning else (4.45 if sign > 0 else 4.35)
            travel = self.duration * travel_rate
            progress = sign * (measured - self.before)
            coast = max(coast, min(.11, travel - progress))
        error = distance - coast
        if error < .045 and age < settle:
            return None
        cycles = round((error - .003) * HZ / TRAVEL_V_PER_S)
        # A single 5 ms cycle from rest barely takes up backlash.
        if age >= settle and error >= .028:
            cycles = max(2, cycles)
        cycles = min(MAX_CYCLES, max(1, cycles))

        # Limit cumulative on-time even if the operator switches targets.
        while self.history and now - self.history[0][0] >= 1.5:
            self.history.popleft()
        if sum(n for _, n in self.history) + cycles > .60 * HZ:
            return None
        return (AIN2 if sign > 0 else AIN1), cycles

    def issued(self, now, measured, pin, cycles):
        """Account only for PWM trains actually accepted by the driver."""
        self.coasting.clear()
        self.before = measured
        self.direction = 1 if pin == AIN2 else -1
        self.duration = cycles / HZ
        self.end = now + self.duration
        self.check_progress = True
        self.count += 1
        self.history.append((now, cycles))


@contextmanager
def hardware(enabled):
    import fcntl
    with (Path.home() / ".leo-steering-test.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        channel = ADCReader(lock.fileno())
        try:
            if not enabled:
                yield channel, None
                return
            import lgpio
            chip = lgpio.gpiochip_open(0)
            try:
                if "rp1" not in lgpio.gpio_get_chip_info(chip)[3]:
                    raise RuntimeError("Expected RP1 GPIO on gpiochip0")
                for pin in (AIN1, AIN2):
                    lgpio.gpio_claim_output(chip, pin, 0)

                def pulse(pin, cycles):
                    # Finite PWM train, including when the next I2C call blocks.
                    if not 1 <= cycles <= MAX_CYCLES:
                        raise ValueError("Invalid pulse duration")
                    if any(lgpio.tx_busy(chip, p, lgpio.TX_PWM) for p in (AIN1, AIN2)):
                        raise RuntimeError("Previous steering pulse still active")
                    lgpio.tx_pwm(chip, pin, HZ, DUTY, 0, cycles)

                yield channel, pulse
            finally:
                lgpio.gpiochip_close(chip)
        finally:
            channel.close()


@contextmanager
def steering_log(path):
    """Keep A0 failures and recovery across reboots, independently of journald."""
    try:
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        handler = RotatingFileHandler(path, maxBytes=1024 * 1024, backupCount=3,
                                      encoding="utf-8")
    except OSError:
        LOG.exception("Cannot persist A0 diagnostics at %s", path)
        yield
        return
    handler.setFormatter(logging.Formatter(
        "%(asctime)s %(levelname)s pid=%(process)d %(message)s"))
    LOG.addHandler(handler)
    try:
        LOG.info("Steering monitor started, uptime=%.3f", time.monotonic())
        yield
    finally:
        LOG.info("Steering monitor stopped")
        LOG.removeHandler(handler)
        handler.close()


class Steering:
    def __init__(self, cal, state, enabled=True):
        self.enabled = enabled
        self.cal = cal
        self.state = state
        self.request = (None, 0.0)
        self.sample = (None, 0.0)
        # Overlap telemetry packets so a missed frame does not hide a short pulse.
        self.trace = deque(maxlen=16)
        self.failed = self.armed = False
        self.fault = None
        self.lockout_enabled = cal.get("steering_lockout_enabled", True)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="steering", daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.stop.set()
        if self.thread.ident is not None:
            self.thread.join(timeout=1)
        if self.thread.is_alive():
            LOG.error("Steering sensor did not stop in time")
        else:
            try:
                self.state.save(STATE)
            except OSError:
                LOG.exception("Cannot checkpoint steering filter")

    def command(self, name):
        if self.failed:
            return
        now = time.monotonic()
        if now >= self.request[1]:
            self.armed = False
        if name in ("left", "right"):
            self.armed = True
        elif name != "center" or not self.armed:
            name = None
            self.armed = False
        if name != self.request[0]:
            LOG.info("Steering target %s (outputs %s)", name, "on" if self.enabled else "off")
        self.request = (name, now + 0.15)

    def voltage(self):
        value, stamp = self.sample
        return value if time.monotonic() - stamp < 0.15 else None

    def diagnostics(self):
        # Immutable once appended. Snapshot the ADC and both controller inputs
        # together so calibration and the chart refer to exactly the same tick.
        rows = list(self.trace.copy())
        if not rows or time.monotonic() - rows[-1][0] >= .15:
            return None, []
        return rows[-1][3], rows

    def _run(self):
        with steering_log(STATE.with_name("steering.log")):
            self._run_hardware()

    def _run_hardware(self):
        try:
            with hardware(self.enabled) as (channel, pulse):
                self._control(channel, pulse)
        except Exception as exc:
            self.failed = True
            self.fault = str(exc) or type(exc).__name__
            self.trace.clear()
            self.sample = (None, 0.0)
            LOG.exception("Steering stopped")

    def _control(self, channel, pulse):
        plan = PositionController(self.lockout_enabled)
        stopped_target = None
        window = deque(maxlen=5)
        last = None
        period = 1 / 128
        recovering = False
        while not self.stop.wait(period):
            started = time.monotonic()
            try:
                raw = float(channel.voltage)
            except OSError:
                raw = math.nan
            now = time.monotonic()
            if self.stop.is_set():
                break
            if (not 0.1 <= raw <= 3.2 or now - started > .05
                    or (last is not None and now - last > .15)):
                # One slow I2C transaction must not permanently stop the sensor.
                # Drop the entire sample window and any outstanding move.
                if not recovering and (last is not None or math.isfinite(raw)):
                    LOG.warning("Discarded steering ADC sample %.4f V, read %.1f ms, gap %.1f ms",
                                raw, 1000*(now-started), 1000*(now-last) if last else 0.)
                recovering = True
                self.sample = (None, 0.)
                self.trace.clear()
                window.clear()
                last = None
                period = 1 / 128
                plan.decide(now, None, 0., 0.)
                if not self.failed:
                    self.fault = "Waiting for fresh steering ADC samples"
                continue
            window.append(raw)
            if len(window) < window.maxlen:
                continue
            period = 1 / 128
            measured = statistics.median(window)
            # The loaded position is only a prior. The wheels may have moved offline.
            if last is None and (recovering or abs(self.state.pos - measured) > 0.035):
                self.state.pos, self.state.vel = measured, 0.0
            filtered = self.state.step(measured, 1 / 128 if last is None else min(now-last, 0.05))
            last = now
            self.sample = (filtered, now)
            name, expires = self.request
            target = None
            step = None
            if now >= expires:
                name = None
            if recovering and not self.failed:
                # A held key cannot re-arm a move after losing position.
                if name in ("left", "right"):
                    self.fault = "Release steering to resume"
                else:
                    self.armed = False
                    stopped_target = None
                    self.fault = None
                    recovering = False
                    LOG.info("Steering ADC recovered at %.4f V", filtered)
                name = None
            if stopped_target is not None and not recovering and name != stopped_target:
                stopped_target = None
                self.fault = None
            if not self.failed and pulse is not None and stopped_target is None:
                try:
                    if name is not None:
                        limits = targets(self.cal)
                        if not min(limits.values()) - 0.075 <= measured <= max(limits.values()) + 0.075:
                            raise RuntimeError("Steering outside calibrated range")
                        target = limits[name]
                    if name is None or expires - now > MAX_CYCLES / HZ + .005:
                        step = plan.decide(now, target, measured, filtered, returning=name == "center")
                except (RuntimeError, ValueError) as exc:
                    # Always stop this move. Only latch across new commands
                    # when configured. Neither path stops ADC sampling.
                    if self.lockout_enabled:
                        self.failed = True
                        self.armed = False
                        self.request = (None, 0.0)
                    else:
                        stopped_target = name
                        plan.decide(now, None, measured, filtered)
                    self.fault = str(exc)
                    LOG.error("Steering inhibited: %s (median=%.4f, filtered=%.4f, target=%s)",
                              self.fault, measured, filtered, target)
                    target = None
            # Pi monotonic seconds, raw A0, median, Kalman, target, signed PWM ms.
            row = [now, raw, measured, filtered, target, 0]
            if (step and self.request[0] == name and not self.stop.is_set()
                    and time.monotonic() + step[1] / HZ + .005 < expires):
                pin, cycles = step
                pulse(pin, cycles)
                plan.issued(time.monotonic(), measured, pin, cycles)
                row[5] = (1 if pin == AIN2 else -1) * round(1000 * cycles / HZ)
            self.trace.append(row)
            if row[5]:
                # Never mix PWM sag or old samples into the new median.
                # Allow one 5 ms PWM scheduling cycle and one ADC conversion.
                self.stop.wait(cycles / HZ + .010)
                window.clear()
                period = 1 / ADC_HZ
