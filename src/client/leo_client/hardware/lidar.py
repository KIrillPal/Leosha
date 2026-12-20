"""YDLidar capture. Each revolution is resampled onto the fixed ROS ray grid."""

from __future__ import annotations

import logging
import math
import os
import sys
import threading
import time

import numpy as np

from leo_client.hardware.scan_grid import resample
from leo_client.modules import fresh
from leo_protocol.protocol import Scan

LOGGER = logging.getLogger("leo.client.lidar")
# SDK enumeration keys ports by devpath alone, which collides across USB buses.
DEFAULT_PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def _silence_sdk_stdout() -> None:
    """Drop YDLidar printf when stdout is the operator terminal.

    A launch pipe stays attached, so the same text still lands in the log file.
    """
    if not sys.stdout.isatty():
        return
    devnull = os.open(os.devnull, os.O_WRONLY)
    try:
        os.dup2(devnull, 1)
    finally:
        os.close(devnull)
    sys.stdout = open(os.devnull, "w", encoding="utf-8", errors="replace")


class Lidar:
    def __init__(self, cfg: dict) -> None:
        self._cfg = cfg
        self._lock = threading.Lock()
        self._scan: Scan | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if not self._cfg["enabled"]:
            return
        self._thread = threading.Thread(target=self._run, name="lidar", daemon=True)
        self._thread.start()

    def latest(self) -> Scan | None:
        with self._lock:
            return self._scan

    def check(self) -> bool:
        if not self._cfg.get("enabled", True):
            return False
        scan = self.latest()
        if scan is None:
            return False
        period = 1.0 / float(self._cfg["scan_hz"])
        return fresh(scan.capture_time_ns, period)

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _run(self) -> None:
        _silence_sdk_stdout()
        import ydlidar

        ydlidar.os_init()
        while not self._stop.is_set():
            try:
                self._capture(ydlidar)
            except (OSError, RuntimeError) as exc:
                LOGGER.warning("lidar connection failed: %s", exc)
            if self._stop.wait(3.0):
                break

    def _capture(self, ydlidar) -> None:
        # Open the stable symlink itself on every retry, even after USB renumbering.
        port = self._cfg.get("port", DEFAULT_PORT)
        if not os.path.exists(port):
            raise RuntimeError(f"LiDAR port unavailable: {port}")
        if os.path.realpath(port) == os.path.realpath(getattr(self, "imu_port", "/dev/imu")):
            raise RuntimeError("IMU port is reserved")
        laser = ydlidar.CYdLidar()
        try:
            self._configure(ydlidar, laser, port)
            if not laser.initialize() or self._stop.is_set() or not laser.turnOn():
                return
            try:
                self._read_scans(laser, ydlidar.LaserScan())
            finally:
                laser.turnOff()
        finally:
            laser.disconnecting()

    def _read_scans(self, laser, scan) -> None:
        period = 1.0 / float(self._cfg["scan_hz"])
        last_success = time.monotonic()
        while not self._stop.is_set():
            started = time.monotonic()
            if laser.doProcessSimple(scan):
                built = self._build(scan)
                with self._lock:
                    self._scan = built
                last_success = time.monotonic()
            elif time.monotonic() - last_success >= max(3.0, 3 * period):
                LOGGER.warning("lidar stopped returning scans, reconnecting")
                return
            self._stop.wait(max(0.0, period - (time.monotonic() - started)))

    def _configure(self, ydlidar, laser, port: str) -> None:
        cfg = self._cfg
        laser.setlidaropt(ydlidar.LidarPropSerialPort, port)
        laser.setlidaropt(ydlidar.LidarPropSerialBaudrate, int(cfg["baudrate"]))
        laser.setlidaropt(ydlidar.LidarPropLidarType, ydlidar.TYPE_TRIANGLE)
        laser.setlidaropt(ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL)
        laser.setlidaropt(ydlidar.LidarPropScanFrequency, float(cfg["scan_hz"]))
        laser.setlidaropt(ydlidar.LidarPropSampleRate, int(cfg["sample_rate"]))
        laser.setlidaropt(ydlidar.LidarPropSingleChannel, False)
        laser.setlidaropt(ydlidar.LidarPropMaxAngle, float(cfg["max_angle_deg"]))
        laser.setlidaropt(ydlidar.LidarPropMinAngle, float(cfg["min_angle_deg"]))
        laser.setlidaropt(ydlidar.LidarPropMaxRange, float(cfg["range_max_m"]))
        laser.setlidaropt(ydlidar.LidarPropMinRange, float(cfg["range_min_m"]))
        laser.setlidaropt(ydlidar.LidarPropIntenstiy, bool(cfg.get("intensity_enabled", True)))

    def _build(self, scan_obj) -> Scan:
        cfg = self._cfg
        sign = -1.0 if cfg["invert_to_ccw"] else 1.0
        zero = math.radians(float(cfg["zero_angle_deg"]))
        points = list(scan_obj.points)
        angles = np.array([sign * float(point.angle) - zero for point in points], dtype=np.float64)
        ranges = np.array([float(point.range) for point in points], dtype=np.float32)
        return resample(
            angles,
            ranges,
            num_rays=int(cfg["num_rays"]),
            range_min=float(cfg["range_min_m"]),
            range_max=float(cfg["range_max_m"]),
            capture_time_ns=time.monotonic_ns(),
            scan_time_sec=1.0 / float(cfg["scan_hz"]),
            blind_start_deg=float(cfg["blind_start_deg"]),
            blind_end_deg=float(cfg["blind_end_deg"]),
            blind_max_m=float(cfg["blind_max_m"]),
        )
