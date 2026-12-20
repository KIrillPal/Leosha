"""Leo reports head elevation positive up, with an absolute servo zero."""
import math
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from leo_client.calibration import tilt_command_deg, tilt_servo_deg
from leo_client.sim import camera_render
from leo_server.common.config import load_config
from leo_server.nodes.mode_manager.modes import Keys, ModeController, Sense
from leo_server.nodes.robot_bridge.node import RobotBridge
from leo_server.nodes.web_ui.app import UiState
from leo_server.nodes.web_ui.calibration import Calibration, fields

CONFIG = Path(__file__).resolve().parents[3] / "config/robot.yaml"


def head_values(spec):
    return {key: value for key, _, _, _, value in spec[:7]}


def test_limits_preview_save_reopen_and_client(tmp_path):
    path = tmp_path / "robot.yaml"
    path.write_text(CONFIG.read_text())
    ui = UiState(["teleoperation"], "localhost")
    ui.mode = "teleoperation"
    cal = Calibration(path, ui)
    session = cal.action({"op": "begin"})
    values = head_values(session["spec"])
    assert values["down"] < values["tilt"] < values["up"]
    values.update(down=7, tilt=22, up=84)
    args = dict(token=session["token"], stage=0, values=values)
    cal.receive(SimpleNamespace(data='{"active":true,"outputs":true}'))
    for key in ("up", "down", "tilt"):
        cal.action(dict(args, op="try", key=key))
        assert cal.preview["tilt"] == values[key]
    for op in ("try", "set"):
        with pytest.raises(ValueError, match="lower limit"):
            cal.action(dict(args, op=op, key="up", values=dict(values, up=7, down=84)))
        assert cal.preview["tilt"] == 22
    cal.action(dict(args, op="set"))
    client = load_config(path).client
    assert head_values(fields(client)) == values
    saved = client["calibration"]
    assert saved["head_tilt_min_deg"] == -15
    assert saved["head_tilt_max_deg"] == 62
    for cmd, angle in [(-15, 7), (0, 22), (62, 84)]:
        assert tilt_servo_deg(cmd, saved) == angle
        assert tilt_command_deg(angle, saved) == cmd
    assert tilt_servo_deg(-180, saved) == 7
    assert tilt_servo_deg(180, saved) == 84


@pytest.mark.parametrize("mode", ["teleoperation", "teleop_slam"])
def test_live_limit_change_and_mouse_direction(tmp_path, mode):
    cfg = load_config(CONFIG)
    robot = ModeController(dict(client=deepcopy(cfg.client), modes=cfg.modes), tmp_path/"friends.json")
    robot.set_mode(mode)
    saved = dict(head_tilt_min_deg=-6, head_tilt_max_deg=37)
    robot.update_calibration(saved)
    for dy, expected in [(-2000, 37), (2000, -6)]:
        result = robot.tick(Sense(.02, 1., Keys(tracking=True, head_dy=dy)))
        assert result.head_tilt_deg == expected
        robot.update_calibration(saved)
        assert robot.tick(Sense(.02, 2., Keys())).head_tilt_deg == expected


@pytest.mark.parametrize("y, direction", [(20, 1), (420, -1)])
def test_tracker_vertical_sign(tmp_path, y, direction):
    cfg = load_config(CONFIG)
    robot = ModeController(dict(client=cfg.client, modes=cfg.modes), tmp_path/"friends.json")
    robot.set_mode("staring")
    person = dict(track_id=7, bbox=[270, y, 370, y+50], keypoints=[],
                  face_embedding=[], face_visible=True, confidence=.9)
    for frame in range(cfg.modes["tracking"]["stable_track_frames"]+2):
        result = robot.tick(Sense(.02, frame*.02, Keys(tracking=True), persons=[person], frame_id=frame))
    assert direction * result.head_tilt_deg > 0


@pytest.mark.parametrize("angle", [-10, 0, 75])
def test_upward_joint_and_ros_camera_transform(angle):
    bridge = RobotBridge.__new__(RobotBridge)
    bridge.get_clock = Mock()
    from builtin_interfaces.msg import Time
    bridge.get_clock().now.return_value.to_msg.return_value = Time()
    bridge._joint_pub = Mock()
    bridge._tf = Mock()
    bridge._publish_joints(SimpleNamespace(head_pan_deg=0., head_tilt_deg=angle))
    joint = bridge._joint_pub.publish.call_args.args[0]
    assert joint.position[1] == pytest.approx(math.radians(angle))
    camera = bridge._tf.sendTransform.call_args.args[0][1]
    q = camera.transform.rotation
    # The transformed forward vector must gain height at positive elevation.
    assert -2*q.y*q.w == pytest.approx(math.sin(math.radians(angle)))


def test_looking_up_moves_simulated_horizon_down(monkeypatch):
    cfg = dict(world=dict(persons=[]), camera_width=100, camera_height=120, camera_fov_deg=90)
    monkeypatch.setattr(camera_render, "cast_ranges", lambda *a, **k: np.full(100, 8.))
    sky_rows = []
    for angle in (-10, 0, 30):
        image = camera_render.render((0, 0, 0), 0, angle, cfg, 0)
        sky_rows.append(np.sum(np.all(image[:, 0] == [70,90,110], axis=1)))
    assert sky_rows[0] < sky_rows[1] < sky_rows[2]
