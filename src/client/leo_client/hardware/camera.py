"""Picamera2 capture thread. Frames are JPEG bytes plus a capture timestamp."""

from __future__ import annotations

from contextlib import closing
import logging
import threading
import time

from leo_client.modules import fresh
from leo_protocol import console
from leo_protocol.protocol import valid_camera_settings

LOGGER = logging.getLogger("leo.client.camera")


class Camera:
    def __init__(self, cfg: dict) -> None:
        self._cfg = cfg
        self._lock = threading.Lock()
        self._jpeg = b""
        self.error = None
        self._manual = self._last_request = None
        self._stamp_ns = 0
        self.frame_period = 1.0 / float(cfg["fps"])
        self._width = int(cfg["width"])
        self._height = int(cfg["height"])
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def configure_manual(self, settings):
        if valid_camera_settings(settings):
            with self._lock:
                self._manual = (settings["exposure_time"], settings["analogue_gain"])

    def _apply_controls(self, camera):
        with self._lock:
            requested = self._manual
        if requested is None or requested == self._last_request:
            return
        exposure, gain = requested
        try:
            # Allow for sensor readout, then restore nominal FPS at short exposures.
            frame_us = max(round(1_000_000 / self._cfg["fps"]), exposure + 500)
            camera.set_controls({"AeEnable": False, "ExposureTime": exposure,
                                 "AnalogueGain": gain, "FrameDurationLimits": (frame_us, frame_us)})
            self.frame_period = frame_us / 1_000_000
        except (ValueError, RuntimeError, OSError):
            LOGGER.exception("Camera rejected manual controls %s", requested)
        self._last_request = requested

    def start(self) -> None:
        if not self._cfg["enabled"] or not self._attached():
            return
        self._thread = threading.Thread(target=self._run, name="camera", daemon=True)
        self._thread.start()

    def latest(self) -> tuple[bytes, int, int, int]:
        with self._lock:
            return self._jpeg, self._stamp_ns, self._width, self._height

    def check(self) -> bool:
        if not self._cfg.get("enabled", True):
            return False
        jpeg, stamp, _width, _height = self.latest()
        if not jpeg:
            return False
        return fresh(stamp, self.frame_period)

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _attached(self) -> bool:
        try:
            from picamera2 import Picamera2

            return bool(Picamera2.global_camera_info())
        except Exception:
            return False

    def _run(self) -> None:
        from picamera2 import Picamera2

        while not self._stop.is_set():
            try:
                # stop() alone keeps the sensor acquired across Leo sessions.
                with closing(Picamera2(tuning=self._cfg["tuning_file"] or None)) as camera:
                    self._last_request = None
                    self._capture(camera)
            except Exception as exc:
                if self._stop.is_set():
                    break
                self.error = str(exc)[:240]
                LOGGER.exception("Camera unavailable, retrying in 3 s")
                console.report_exception("camera stopped", exc)
                self._stop.wait(3.0)

    def _capture(self, camera) -> None:
        import cv2

        config = camera.create_video_configuration(
            main={"size": (self._width, self._height), "format": "RGB888"},
            buffer_count=2,
        )
        camera.configure(config)
        camera.set_controls(
            {
                "ExposureTime": int(self._cfg["exposure_time"]),
                "AnalogueGain": float(self._cfg["analogue_gain"]),
                "AwbEnable": bool(self._cfg["awb_enable"]),
                "AeEnable": bool(self._cfg["ae_enable"]),
            }
        )
        camera.start()
        period = 1.0 / float(self._cfg["fps"])
        quality = int(self._cfg["jpeg_quality"])
        while not self._stop.is_set():
            started = time.monotonic()
            self._apply_controls(camera)
            frame = camera.capture_array()
            ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
            if ok:
                with self._lock:
                    self.error = None
                    self._jpeg = encoded.tobytes()
                    self._stamp_ns = time.monotonic_ns()
            self._stop.wait(max(0.0, period - (time.monotonic() - started)))
