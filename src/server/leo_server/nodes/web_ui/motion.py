"""Acceleration readouts only. No command, control or odometry feedback."""
from collections import deque
import math

import numpy as np
from scipy.spatial.transform import Rotation

from leo_server.nodes.odometry.scan_matcher import match_scans, scan_points


def linear_acceleration(sample, reference):
    """Gravity-compensated specific force, in the sensor's own axes (m/s^2)."""
    if not sample.get("valid"):
        return None
    try:
        # The Pi reports a relative attitude. Restore the original tilt even
        # when calibration was performed on a slope. Device uses w,x,y,z.
        ref, relative = np.asarray([reference, sample["quaternion"]], dtype=float)
        acceleration = np.asarray(sample["acceleration"], dtype=float)
        if acceleration.shape != (3,) or not np.isfinite(acceleration).all():
            return None
        attitude = Rotation.from_quat(np.roll(ref, -1)) * Rotation.from_quat(np.roll(relative, -1))
        up = attitude.inv().apply([0., 0., 1.])
        result = (acceleration - up) * 9.80665
        return result.tolist() if np.isfinite(result).all() else None
    except (KeyError, TypeError, ValueError):
        return None


class LidarAcceleration:
    """Fit planar positions in a fixed local frame over a short trailing window."""

    def __init__(self, cfg, geometry):
        self.cfg = cfg
        yaw = geometry["lidar_yaw"]
        c, s = math.cos(yaw), math.sin(yaw)
        self.rotation = np.array([[c, s], [-s, c]])
        self.offset = np.array([geometry["lidar_x"], geometry["lidar_y"]])
        self.track = deque(maxlen=32)
        self.previous = None

    def _restart(self, stamp, points, status):
        self.previous = points
        self.track.clear()
        self.track.append((stamp, 0., 0.))
        self.yaw = 0.
        return {"status": status}

    def update(self, scan):
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if self.track and self.track[-1][0] == stamp:
            return None  # repeated frames must not extend freshness
        cfg = self.cfg
        points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                             max(scan.range_min, cfg["scan_match_min_range_m"]),
                             min(scan.range_max, cfg["scan_match_max_range_m"]), len(scan.ranges))
        if len(points) < 24 or not np.isfinite(points).all():
            return self._restart(stamp, None, "Too few usable returns")
        limit = max(24, cfg["scan_match_max_points"])
        if len(points) > limit:
            points = points[np.linspace(0, len(points)-1, limit, dtype=int)]
        # Account for the scanner's lever arm during turns.
        points = points @ self.rotation + self.offset
        if self.previous is None or not .015 <= stamp - self.track[-1][0] <= .35:
            return self._restart(stamp, points, "Collecting scans")
        motion = match_scans(self.previous, points, (0., 0., 0.),
                             cfg["scan_match_max_iters"], cfg["scan_match_outlier_m"], strict=True)
        if motion is None:
            return self._restart(stamp, points, "Unreliable scan match")
        dx, dy, turn = motion
        if math.hypot(dx, dy) > cfg["scan_match_outlier_m"] or abs(turn) > .5:
            return self._restart(stamp, points, "Large scan displacement")
        self.previous = points
        _, x, y = self.track[-1]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.track.append((stamp, x+c*dx-s*dy, y+s*dx+c*dy))
        self.yaw += turn
        while stamp - self.track[0][0] > .81:
            self.track.popleft()
        span = stamp - self.track[0][0]
        if len(self.track) < 5 or span < .49:
            return {"status": "Collecting scans"}
        # p = p0 + v*t + a*t^2/2. Fitting actual capture times reduces
        # noise amplification compared with differencing adjacent frames.
        path = np.asarray(self.track)
        t = path[:, 0] - stamp + span/2
        design = np.column_stack((np.ones_like(t), t, .5*t*t))
        fit, _, rank, _ = np.linalg.lstsq(design, path[:, 1:], rcond=None)
        errors = np.linalg.norm(design @ fit - path[:, 1:], axis=1)
        if rank != 3 or max(errors) > .025:
            return {"status": "Inconsistent scans"}
        return {"status": "Live", "planar_mps2": math.hypot(*fit[2]), "window_s": span}
