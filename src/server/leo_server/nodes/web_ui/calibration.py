"""Exclusive, heartbeat-driven calibration sessions for the web console."""
import json
import os
import secrets
import tempfile
import threading
import time
from pathlib import Path

import yaml
from std_msgs.msg import String

from leo_server.common.config import load_config


def save_fields(path, original, changes):
    # Edit only calibration values, keeping comments and the rest of robot.yaml.
    def child(node, name):
        return next(v for k, v in node.value if k.value == name)

    section = child(child(yaml.compose(original), "client"), "calibration")
    edits = []
    remaining = changes.copy()
    for key, value in section.value:
        if key.value in remaining:
            edits.append((value.start_mark.index, value.end_mark.index,
                          json.dumps(remaining.pop(key.value), allow_nan=False)))
    first = section.value[0][0].start_mark
    text = original
    for start, end, replacement in reversed(edits):
        text = text[:start] + replacement + text[end:]
    extra = "".join(f"{key}: {value}\n" + " " * first.column for key, value in remaining.items())
    text = text[:first.index] + extra + text[first.index:]
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False, mode="w") as file:
        tmp = Path(file.name)
        try:
            file.write(text)
            file.flush()
            os.fsync(file.fileno())
            tmp.chmod(path.stat().st_mode & 0o777)
            load_config(tmp)
            if path.read_text() != original:
                raise ValueError("Configuration changed. Cancel and reopen calibration.")
            os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)
    return text


def fields(client):
    cal = client["calibration"]
    pan = cal["head_pan_zero_deg"]
    tilt = cal["head_tilt_zero_deg"]
    servos = client["servos"]
    horizontal = servos["neck_actuation_range"]
    vertical = servos["face_actuation_range"]
    reverse, neutral, cruise, maximum = cal["speed_throttle"]
    return [
        ("up", "Upper limit", 0, vertical, tilt + cal["head_tilt_min_deg"]),
        ("down", "Lower limit", 0, vertical, tilt + cal["head_tilt_max_deg"]),
        ("left", "Left limit", 0, horizontal, pan + cal["head_pan_max_deg"]),
        ("right", "Right limit", 0, horizontal, pan + cal["head_pan_min_deg"]),
        ("tilt", "Vertical center", 0, vertical, tilt),
        ("pan", "Horizontal center", 0, horizontal, pan),
        ("rate", "Turn speed", 1, 180, cal.get("head_speed_deg_s", 60)),
        ("cruise", "Normal forward", 0, 1, cruise),
        ("maximum", "Maximum forward", 0, 1, maximum),
        ("neutral", "Neutral", -0.2, 0.2, neutral),
        ("reverse", "Maximum reverse", -1, 0, reverse),
    ]


def validated(spec, values):
    result = {}
    for key, label, low, high, _ in spec:
        value = values.get(key)
        if type(value) not in (int, float) or not low <= value <= high:
            raise ValueError(f"{label} must be between {low} and {high}.")
        result[key] = value
    return result


class Calibration:
    def __init__(self, path, state):
        self.path = path
        self.state = state
        self.lock = threading.RLock()
        self.token = None
        self.last = self.received = self.motor_until = 0
        self.feedback = None
        self.saved = None
        self.dirty = False

    def receive(self, message):
        with self.lock:
            self.feedback = json.loads(message.data)
            self.received = time.monotonic()

    def busy(self):
        with self.lock:
            return self.token is not None

    def waiting_reason(self):
        if self.state.mode != "teleoperation":
            return "Waiting for Teleoperation mode."
        if time.monotonic() - self.received >= 0.5:
            return "No recent feedback from the robot."
        if not (self.feedback or {}).get("active"):
            return "Waiting for the robot to confirm calibration."
        return ""

    def home(self):
        cal = self.client["calibration"]
        self.preview = dict(pan=cal["head_pan_zero_deg"], tilt=cal["head_tilt_zero_deg"],
                            rate=cal.get("head_speed_deg_s", 60), read_wheel=self.stage == 1)
        self.motor_until = 0
        self.dirty = True

    def finish(self):
        self.token = None
        self.dirty = True

    def tick(self, publisher):
        with self.lock:
            now = time.monotonic()
            if self.token and now - self.last > 3:
                self.finish()
            if not self.token and not self.dirty:
                return
            if self.preview.get("pulse") and (self.waiting_reason() or now >= self.motor_until):
                self.home()
            # Feedback gates new actions. A missing sample must not erase the head target.
            active = self.token is not None
            payload = dict(active=active, expires=now + 0.25,
                           preview=self.preview if active else None, saved=self.saved)
            publisher.publish(String(data=json.dumps(payload)))
            self.dirty = False

    def action(self, data):
        with self.lock:
            now = time.monotonic()
            op = data["op"]
            if op == "begin":
                if self.token:
                    raise ValueError("Calibration is open in another tab.")
                self.original = self.path.read_text()
                self.client = load_config(self.path).client
                self.spec = fields(self.client)
                self.stage = 0
                self.points = {}
                self.home()
                self.token = secrets.token_urlsafe(24)
            elif not self.token or self.token != data.get("token"):
                return {"expired": True, "error": "Session expired. Confirm to reconnect."}
            self.last = now
            waiting = self.waiting_reason()
            ready = not waiting
            feedback = self.feedback or {}
            voltage = feedback.get("voltage") if ready and self.stage == 1 else None
            if op == "cancel":
                self.finish()
                return {"done": True}
            if op == "reset":
                self.home()
            if op in ("try", "set"):
                if waiting:
                    raise ValueError(waiting)
                if self.stage != data.get("stage"):
                    raise ValueError("Step changed. Reload calibration.")
                if now < self.motor_until or feedback.get("motor", False):
                    raise ValueError("Wait for the motor to stop.")
                if self.stage == 1:
                    if op != "set" or data.get("point") != len(self.points):
                        raise ValueError("Wheel step changed.")
                    if voltage is None or not 0.1 <= voltage <= 3.2:
                        raise ValueError("Waiting for a valid A0 reading.")
                    self.record_wheel(round(voltage, 4))
                else:
                    spec = self.spec[:7] if self.stage == 0 else self.spec[7:]
                    values = validated(spec, data["values"])
                    if op == "try":
                        self.attempt(data["key"], values)
                    else:
                        self.commit(self.settings(values))
            if self.stage == 3:
                self.finish()
                return {"done": True}
            return dict(token=self.token, stage=self.stage, spec=self.spec, points=self.points,
                        voltage=voltage, ready=ready, waiting=waiting,
                        moving=now < self.motor_until or (ready and feedback.get("motor", False)))

    def attempt(self, key, values):
        value = values[key]
        if self.stage == 2:
            self.motor_until = time.monotonic() + 1
            self.preview.update(pulse=secrets.token_hex(12), power=value)
            return
        self.preview["rate"] = values["rate"]
        if key == "rate":
            if not values["right"] < values["pan"] < values["left"]:
                raise ValueError("Check horizontal limits and center.")
            value = values["left"] if self.preview["pan"] != values["left"] else values["pan"]
        axis = "tilt" if key in ("up", "down", "tilt") else "pan"
        self.preview[axis] = value

    def settings(self, v):
        if self.stage == 2:
            curve = [v[k] for k in ("reverse", "neutral", "cruise", "maximum")]
            if not all(a < b for a, b in zip(curve, curve[1:])):
                raise ValueError("Use reverse < neutral < normal forward < maximum forward.")
            return {"speed_throttle": curve}
        if not v["up"] < v["tilt"] < v["down"] or not v["right"] < v["pan"] < v["left"]:
            raise ValueError("Use upper < vertical center < lower and right < horizontal center < left.")
        return dict(head_tilt_zero_deg=v["tilt"], head_pan_zero_deg=v["pan"],
                    head_tilt_min_deg=v["up"] - v["tilt"], head_tilt_max_deg=v["down"] - v["tilt"],
                    head_pan_min_deg=v["right"] - v["pan"], head_pan_max_deg=v["left"] - v["pan"],
                    head_speed_deg_s=v["rate"])

    def record_wheel(self, voltage):
        count = len(self.points)
        name = ("wheel_center_v", "wheel_left_v", "wheel_right_v")[count]
        if count and abs(voltage - self.points["wheel_center_v"]) < 0.03:
            raise ValueError("Move the wheels farther from center.")
        if count == 2:
            center, left = self.points.values()
            if (voltage - center) * (left - center) >= 0:
                raise ValueError("Right and left must be on opposite sides of center.")
            self.commit({**self.points, name: voltage})
        else:
            self.points[name] = voltage

    def commit(self, changes):
        self.original = save_fields(self.path, self.original, changes)
        self.client["calibration"].update(changes)
        self.saved = self.client["calibration"].copy()
        self.stage += 1
        self.home()
