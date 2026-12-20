"""Local time limits and read-only steering feedback for calibration."""
import time

from leo_client.calibration import throttle_from_speed
from leo_client.hardware.servos import Servos


class Bench:
    def __init__(self, calibration, servos, manual):
        self.cal = calibration
        self.servos = servos
        self.available = manual and isinstance(servos, Servos)
        self.preview = None
        self.last_packet = 0.0
        self.pulse_id = None
        self.deadline = 0.0

    def limit(self, current, target, dt, speed=None):
        rate = speed or self.cal.get("head_speed_deg_s")
        if not rate:
            return target
        step = rate * dt
        return current + max(-step, min(step, target - current))

    def handle(self, command, dt):
        if not self.available:
            return False
        now = time.monotonic()
        if command is not None:
            data = command.calibration or {}
            if data.get("saved"):
                self.cal.update(data["saved"])
            self.preview = data.get("preview")
            self.last_packet = now
        if not self.preview:
            self.deadline = 0
            return False
        if now - self.last_packet > 0.15:
            # Stop the drive immediately without switching back to the mode's head pose.
            self.deadline = 0
            self.servos.apply(throttle_from_speed(0.0, self.cal), 0.0,
                              self.servos.pan_servo_deg, self.servos.tilt_servo_deg)
            return True
        trial = self.preview
        power = throttle_from_speed(0.0, self.cal)
        pulse = trial.get("pulse")
        if pulse:
            if pulse != self.pulse_id:
                self.pulse_id = pulse
                self.deadline = now + 1.0
            if now < self.deadline:
                power = max(-1.0, min(1.0, trial["power"]))
        else:
            self.deadline = 0
        pan = self.limit(self.servos.pan_servo_deg, trial["pan"], dt, trial["rate"])
        tilt = self.limit(self.servos.tilt_servo_deg, trial["tilt"], dt, trial["rate"])
        self.servos.apply(power, 0.0, pan, tilt)
        return True

    def feedback(self):
        if not self.available:
            return None
        steering = self.servos.steering
        voltage, trace = steering.diagnostics() if steering else (None, [])
        return {"voltage": voltage, "steering_trace": trace,
                "steering_fault": steering.fault if steering else None,
                "steering_lockout_enabled": steering.lockout_enabled if steering else None, "active": self.servos.enabled and bool(self.preview),
                "motor": time.monotonic() < self.deadline, "outputs": self.servos.enabled}
