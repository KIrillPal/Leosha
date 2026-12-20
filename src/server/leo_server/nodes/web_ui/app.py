"""Flask pages. They publish ROS messages through callbacks and never tick the controller."""

from __future__ import annotations

import json
import math
import time

from leo_protocol.protocol import valid_camera_settings
from flask import Flask, Response, jsonify, render_template, request

from leo_server.nodes.web_ui.motion import linear_acceleration

_MODULE_ORDER = ("lidar", "IMU", "camera", "motor", "wheel servo", "neck servo", "face servo")


def robot_status(reply_age_sec: float | None, reply_timeout_sec: float) -> str:
    """English link status. Silence longer than the timeout is not a reply."""
    if reply_age_sec is None:
        return "Waiting"
    if reply_age_sec > reply_timeout_sec:
        return "Not responding"
    return "Connected"


def lidar_payload(scan) -> dict:
    """Scan JSON. Empty bins are null because NaN is not valid JSON."""
    if not scan:
        return {
            "ranges": [],
            "intensities": [],
            "angle_min": 0,
            "angle_increment": 0,
            "range_min": 0,
            "range_max": 0,
        }
    return {
        "ranges": [_json_range(value) for value in scan["ranges"]],
        "intensities": [_json_range(value) for value in scan.get("intensities") or []],
        "angle_min": float(scan["angle_min"]),
        "angle_increment": float(scan["angle_increment"]),
        "range_min": float(scan.get("range_min") or 0),
        "range_max": float(scan.get("range_max") or 0),
    }


def _json_range(value) -> float | None:
    number = float(value)
    if math.isfinite(number):
        return number
    return None


def ordered_modules(modules: dict) -> list[dict]:
    """Return module rows in a stable order."""
    rank = {name: index for index, name in enumerate(_MODULE_ORDER)}
    rows = [(str(name), bool(ok)) for name, ok in modules.items()]
    rows.sort(key=lambda item: (rank.get(item[0], len(rank)), item[0]))
    return [{"name": name, "ok": ok} for name, ok in rows]


def create_app(state, publish, calibration=None, camera=None, replay_config=None) -> Flask:
    camera = camera or {"exposure_time": 10000, "analogue_gain": 10.0}
    controls = {key: camera[key] for key in ("exposure_time", "analogue_gain")}
    app = Flask(__name__, template_folder="templates")

    @app.context_processor
    def _ports():
        path = request.path
        tab = "settings" if path == "/" else path.strip("/").split("/")[0]
        return {"record_available": replay_config is not None, "monitor_port": state.monitor_port, "active_tab": tab}

    @app.get("/")
    def home():
        payload = state.status_payload()
        return render_template(
            "settings.html",
            modes=state.modes,
            mode=payload["mode"],
            robot_ip=payload["robot_ip"],
            robot_status=payload["robot_status"],
            modules=payload["modules"],
        )

    @app.get("/calibration")
    def calibration_page():
        return render_template("calibration.html")

    @app.post("/api/calibration")
    def calibration_action():
        if not request.is_json or request.headers.get("X-Leo-Calibration") != "1":
            return jsonify(error="Use the Calibration tab."), 403
        try:
            return jsonify(calibration.action(request.get_json()))
        except (ValueError, KeyError, TypeError) as exc:
            return jsonify(error=str(exc)), 400
        except OSError:
            app.logger.exception("Calibration configuration error")
            return jsonify(error="Could not read or save robot.yaml."), 500

    @app.get("/teleop")
    def teleop():
        with state.lock:
            settings = controls.copy()
        return render_template("teleop.html", camera=settings)

    @app.post("/api/camera")
    def camera_controls():
        data = request.get_json(silent=True)
        if not valid_camera_settings(data):
            return jsonify(error="Invalid camera settings."), 400
        with state.lock:
            publish("camera", data)
            controls.update(data)
        return jsonify(data)

    @app.get("/voltage")
    def voltage():
        return render_template("voltage.html")

    @app.get("/api/voltage")
    def voltage_data():
        return jsonify(calibration.voltage_page(request.args.get("after", 0, type=float)))

    @app.get("/imu")
    def imu():
        return render_template("imu.html")

    @app.route("/api/imu", methods=["GET", "POST"])
    def imu_data():
        if request.method == "GET":
            page = calibration.imu_page()
            page["data"]["linear_mps2"] = linear_acceleration(page["data"], page["settings"]["reference"])
            page["lidar"] = state.acceleration_snapshot()
            return jsonify(page)
        if not request.is_json or request.headers.get("X-Leo-IMU") != "1":
            return jsonify(error="Use the IMU tab."), 403
        try:
            return jsonify(calibration.imu_page(request.get_json() or {}))
        except (ValueError, KeyError, TypeError) as exc:
            return jsonify(error=str(exc)), 400
        except OSError:
            return jsonify(error="Could not save robot.yaml."), 500

    @app.get("/lidar")
    def lidar():
        return render_template("lidar.html")

    @app.get("/slam")
    def slam():
        return render_template("slam.html")

    @app.get("/network")
    def network():
        return render_template("network.html")

    @app.post("/api/mode")
    def set_mode():
        if calibration and calibration.busy():
            return jsonify(error="Finish calibration first."), 409
        mode = request.json["mode"]
        publish("mode", mode)
        return jsonify({"mode": mode})

    @app.post("/api/input")
    def input_state():
        data = request.json or {}
        with state.lock:
            if state.mode == "pause":
                return jsonify(error="Robot paused. Select a mode in Settings."), 409
            if data.get("mode_revision", state.mode_revision) != state.mode_revision:
                return jsonify(error="Mode changed. Enable control again."), 409
        publish("input", data)
        return jsonify({"ok": True})

    @app.post("/api/ip")
    def set_ip():
        publish("ip", request.json["ip"])
        return jsonify({"ok": True})

    @app.get("/api/status")
    def status():
        return jsonify(state.status_payload())

    @app.get("/api/lidar")
    def lidar_data():
        with state.lock:
            scan = state.scan
        return jsonify(lidar_payload(scan))

    @app.get("/api/map")
    def map_image():
        with state.lock:
            png = state.map_png
        return Response(png, mimetype="image/png")

    @app.get("/video_feed")
    def video():
        return Response(_frames(state), mimetype="multipart/x-mixed-replace; boundary=frame")

    if replay_config is not None:
        from .replays import LiveCapture, install
        capture = LiveCapture(replay_config, state, calibration, controls)
        install(app, capture.root, capture, state.modes)
        from .connections import install as install_connections
        install_connections(app, capture.root.parent, state, calibration)
    return app


def _frames(state):
    import time

    while True:
        with state.lock:
            jpeg = state.jpeg
        if jpeg:
            yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
        time.sleep(0.05)


class UiState:
    def __init__(self, modes: list[str], robot_ip: str, reply_timeout_sec: float = 2.0) -> None:
        import threading

        self.lock = threading.Lock()
        self.modes = list(modes)
        self.mode = "pause"
        self.mode_revision = str(time.monotonic_ns())
        self.ui: dict = {}
        self.stats: dict = {}
        self.scan = None
        self.lidar_accel = None
        self.jpeg = b""
        self.map_png = b""
        self.robot_ip = robot_ip
        self.monitor_port = 8081
        self.reply_timeout_sec = float(reply_timeout_sec)
        self.reply_age_sec: float | None = None
        self.reply_noted_at: float | None = None
        self.modules: dict[str, bool] = {}

    def note_mode(self, mode):
        with self.lock:
            if self.mode != mode:
                self.mode = mode
                self.mode_revision = str(time.monotonic_ns())

    def note_reply(self, reply_age_sec: float | None, modules: dict) -> None:
        """Remember a robot-status sample and the time it was observed."""
        with self.lock:
            self.reply_age_sec = None if reply_age_sec is None else float(reply_age_sec)
            self.reply_noted_at = None if reply_age_sec is None else time.monotonic()
            self.modules = {str(name): bool(ok) for name, ok in modules.items()}

    def acceleration_snapshot(self):
        with self.lock:
            if self.lidar_accel is None or self.modules.get("lidar") is False:
                return {"status": "Waiting for LiDAR"}
            received, reading = self.lidar_accel
            if time.monotonic() - received > .45:
                return {"status": "No recent scans"}
            return reading.copy()

    def status_payload(self) -> dict:
        with self.lock:
            age = self._reply_age(time.monotonic())
            return {
                "mode": self.mode,
                "mode_revision": self.mode_revision,
                "ui": self.ui,
                "stats": self.stats,
                "robot_ip": self.robot_ip,
                "robot_status": robot_status(age, self.reply_timeout_sec),
                "modules": ordered_modules(self.modules),
            }

    def _reply_age(self, now: float) -> float | None:
        if self.reply_age_sec is None or self.reply_noted_at is None:
            return None
        return self.reply_age_sec + (now - self.reply_noted_at)

    def snapshot(self) -> str:
        with self.lock:
            return json.dumps({"mode": self.mode})
