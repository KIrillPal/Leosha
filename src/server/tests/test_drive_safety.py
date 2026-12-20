"""Regression tests for interrupted drive input and passive calibration."""
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from leo_server.common.config import load_config
from leo_server.common.drive import drive_type, fill_drive
from leo_server.nodes.robot_bridge.node import RobotBridge
from leo_server.nodes.web_ui.app import UiState, create_app
from leo_server.nodes.web_ui.calibration import Calibration


def test_only_fresh_drive_can_renew_motion(monkeypatch):
    now = [1.]
    monkeypatch.setattr("leo_server.nodes.robot_bridge.node.time.monotonic", lambda: now[0])
    bridge = RobotBridge.__new__(RobotBridge)
    bridge.get_clock = Mock()
    bridge.get_clock().now.return_value.nanoseconds = 10_000_000_000
    bridge._link = Mock()
    bridge._heartbeat = bridge._cycle = Mock()
    bridge._publish_robot_ip = Mock()
    bridge._camera_settings = None
    bridge._preview = bridge._saved = bridge._imu_settings = bridge._reported_head = None
    bridge._wheel, bridge._wheel_until = "left", 3.
    bridge._pan_deg = bridge._tilt_deg = bridge._expires = bridge._seq = 0

    def sent():
        cmd = bridge._link.send_command.call_args.args[0]
        return cmd.speed_mps, cmd.steering_rad, cmd.wheel_target

    msg = drive_type()()
    fill_drive(msg, .4, -.5)
    msg.header.stamp.sec = 10
    bridge._on_drive(msg)
    assert sent() == pytest.approx((.4, -.5, "left"))
    now[0] += .14
    bridge._on_head(SimpleNamespace(position=[0., 0.]))
    assert sent()[0] == pytest.approx(.4)
    now[0] += .011
    bridge._repeat_command()
    assert sent() == (0., 0., "idle")
    bridge._on_head(SimpleNamespace(position=[0., 0.]))
    assert sent() == (0., 0., "idle")
    msg.header.stamp.sec = 9
    bridge._on_drive(msg)
    assert sent() == (0., 0., "idle")
    msg.header.stamp.nanosec = 900_000_000
    bridge._on_drive(msg)
    assert sent()[0] == pytest.approx(.4)
    now[0] += .06
    bridge._preview = dict(pulse="test", power=.4, pan=135, tilt=15, rate=60)
    bridge._expires = 3.
    bridge._repeat_command()
    assert "pulse" not in bridge._link.send_command.call_args.args[0].calibration["preview"]
    bridge._preview = None
    bridge._repeat_command()
    assert sent() == (0., 0., "idle")


def test_passive_wheel_calibration_via_api(tmp_path):
    path = tmp_path / "robot.yaml"
    path.write_text((Path(__file__).resolve().parents[3] / "config/robot.yaml").read_text())
    original = path.read_text()
    state = UiState(["teleoperation"], "localhost")
    state.mode = "teleoperation"
    cal = Calibration(path, state)
    client = create_app(state, Mock(), cal).test_client()
    token = None

    def post(op, **data):
        return client.post("/api/calibration", json=dict(op=op, token=token, **data),
                           headers={"X-Leo-Calibration": "1"}).get_json()

    def sample(voltage):
        cal.receive(SimpleNamespace(data=json.dumps(dict(active=False, outputs=False, voltage=voltage))))

    sample(.95)
    start = post("begin")
    token = start["token"]
    assert not start["ready"] and "error" in post("try", stage=0)
    wheels = post("skip", stage=0)
    assert wheels["ready"] and wheels["voltage"] == .95
    cal.received -= 1
    assert "error" in post("set", stage=1, point=0)
    for invalid in [None, 0, 3.4, True]:
        sample(invalid)
        assert not post("poll")["ready"]
        assert "error" in post("set", stage=1, point=0)
    for index, value in enumerate([.95, .58, 1.31]):
        assert path.read_text() == original
        sample(value)
        result = post("set", stage=1, point=index)
        assert "error" not in result
    assert result["stage"] == 2 and not result["ready"]
    assert "error" in post("try", stage=2)
    saved = load_config(path).client["calibration"]
    assert [saved["wheel_" + k + "_v"] for k in ("center", "left", "right")] == [.95, .58, 1.31]
