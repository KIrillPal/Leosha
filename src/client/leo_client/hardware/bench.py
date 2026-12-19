"""Local time limits and read-only steering feedback for calibration."""
import logging
import statistics
import threading
import time
from collections import deque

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
        self.voltage = None
        self.sample_time = 0.0
        self.stop = threading.Event()
        self.reader = None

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
        if trial.get("read_wheel") and self.reader is None:
            self.reader = threading.Thread(target=self._sample, daemon=True)
            self.reader.start()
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
        voltage = self.voltage if time.monotonic() - self.sample_time < 0.25 else None
        return {"voltage": voltage, "active": bool(self.preview),
                "motor": time.monotonic() < self.deadline}

    def _sample(self):
        while not self.stop.is_set():
            if not (self.preview or {}).get("read_wheel"):
                self.stop.wait(0.1)
                continue
            try:
                from adafruit_extended_bus import ExtendedI2C
                from adafruit_ads1x15.ads1115 import ADS1115
                from adafruit_ads1x15.analog_in import AnalogIn

                bus = ExtendedI2C(3)
                try:
                    adc = ADS1115(bus, address=0x48)
                    adc.gain = 1
                    channel = AnalogIn(adc, 0)
                    samples = deque(maxlen=5)
                    while (self.preview or {}).get("read_wheel") and not self.stop.wait(0.02):
                        samples.append(float(channel.voltage))
                        if len(samples) == samples.maxlen:
                            self.voltage = statistics.median(samples)
                            self.sample_time = time.monotonic()
                finally:
                    bus.deinit()
            except Exception:
                logging.exception("Cannot read steering potentiometer")
                self.stop.wait(2)

    def close(self):
        self.stop.set()
        if self.reader:
            self.reader.join(timeout=0.5)
