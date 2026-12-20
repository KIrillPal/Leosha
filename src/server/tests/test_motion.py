import math
from pathlib import Path
from types import SimpleNamespace
import time

import numpy as np
import pytest

from leo_server.common.config import load_config
from leo_server.nodes.web_ui.app import UiState, create_app
from leo_server.nodes.web_ui.motion import LidarAcceleration, linear_acceleration

CONFIG = load_config(Path(__file__).resolve().parents[3] / "config/robot.yaml")
GEOMETRY = dict(lidar_x=.12, lidar_y=-.04, lidar_yaw=.22)


def scan(t, x=0., yaw=0., wall=False):
    # Ray cast a rectangular room from an offset, rotated scanner.
    sx = x + .12*math.cos(yaw) + .04*math.sin(yaw)
    sy = .12*math.sin(yaw) - .04*math.cos(yaw)
    step = math.tau / 720
    angle = np.arange(720)*step + GEOMETRY["lidar_yaw"] + yaw
    c, s = np.cos(angle), np.sin(angle)
    rx = np.where(c > 0, 2.8-sx, -2.-sx) / c
    ry = np.where(s > 0, 1.7-sy, -1.2-sy) / s
    ranges = np.where(c > .65, rx, np.inf) if wall else np.minimum(rx, ry)
    sec, nanosec = divmod(round(t*1e9), 10**9)
    stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp), ranges=ranges,
                           angle_min=0., angle_increment=step, range_min=.05, range_max=8.)


@pytest.mark.parametrize("a,v,spin", [(0,0,0),(0,.3,0),(.6,0,0),(-.5,.5,0),(0,0,.4),(.45,0,.25)])
def test_planar_acceleration(a,v,spin):
    estimator = LidarAcceleration(CONFIG.odometry, GEOMETRY)
    for t in (0., .095, .2, .31, .408, .51, .6, .7, .8):
        result = estimator.update(scan(t, v*t + a*t*t/2, spin*t))
    assert result["status"] == "Live"
    assert result["planar_mps2"] == pytest.approx(abs(a), abs=.035)


def test_lidar_invalid_gap_duplicate_and_degenerate():
    estimator = LidarAcceleration(CONFIG.odometry, GEOMETRY)
    for i in range(9):
        result = estimator.update(scan(i*.1))
    assert "planar_mps2" in result
    assert estimator.update(scan(.8)) is None
    assert "planar_mps2" not in estimator.update(scan(2.))
    assert "planar_mps2" not in estimator.update(scan(1.))
    invalid = scan(1.1)
    invalid.ranges[:] = np.nan
    assert "planar_mps2" not in estimator.update(invalid)
    for i in range(10):
        assert "planar_mps2" not in estimator.update(scan(2+i*.1, wall=True))


def test_gravity_and_units():
    identity = [1,0,0,0]
    tilted = [math.sqrt(.5),0,math.sqrt(.5),0]
    sample = dict(valid=True, acceleration=[-1,.25,0], quaternion=identity)
    assert linear_acceleration(sample, tilted) == pytest.approx([0,2.4516625,0])
    sample.update(quaternion=tilted)
    assert linear_acceleration(sample, identity) == pytest.approx([0,2.4516625,0])
    sample.update(quaternion=[0]*4)
    assert linear_acceleration(sample, identity) is None
    assert linear_acceleration({"valid":False}, identity) is None


def test_independent_readouts_and_expiry():
    state = UiState([], "")
    cal = SimpleNamespace(imu_page=lambda: dict(data=dict(valid=False), settings=dict(reference=[1,0,0,0])))
    client = create_app(state, lambda *_: None, cal).test_client()
    assert "planar_mps2" not in client.get("/api/imu").json["lidar"]
    reading = dict(status="Live", planar_mps2=.4)
    state.lidar_accel = (time.monotonic(), reading)
    page = client.get("/api/imu").json
    assert page["lidar"] == reading and page["data"]["linear_mps2"] is None
    state.lidar_accel = (time.monotonic()-1, reading)
    assert "planar_mps2" not in client.get("/api/imu").json["lidar"]
