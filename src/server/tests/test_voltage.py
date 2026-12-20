import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from leo_client.hardware import steering as st
from leo_client.hardware.bench import Bench
from leo_client.hardware.servos import Servos
from leo_server.common.config import load_config
from leo_server.nodes.web_ui.app import UiState, create_app
from leo_server.nodes.web_ui.calibration import Calibration

CONFIG = Path(__file__).resolve().parents[3] / "config/robot.yaml"


def test_scope_matches_controller_inputs_and_pulse(monkeypatch):
    cfg = load_config(CONFIG).client
    cal = cfg["calibration"]
    center = cal["wheel_center_v"]
    steering = st.Steering(cal, st.KalmanCV(pos=center))
    bench = Bench(cal, Servos(cfg["servos"], cal, steering=steering), True)
    events = []
    decide = st.PositionController.decide

    def capture(self, now, target, measured, filtered, **kwargs):
        events.append((now, target, measured, filtered))
        return decide(self, now, target, measured, filtered, **kwargs)

    monkeypatch.setattr(st.PositionController, "decide", capture)
    steering.stop.wait = Mock(side_effect=[False]*6+[True])
    steering.command("left")
    pulse = Mock()
    steering._control(SimpleNamespace(voltage=center+.01), pulse)
    pulse.assert_called_once()
    packet = bench.feedback()
    row, = packet["steering_trace"]
    stamp, target, median, filtered = events[0]
    assert row == [stamp, center+.01, median, filtered, target, -5*pulse.call_args.args[1]]
    assert packet["voltage"] == filtered
    ui = UiState(["pause"], "localhost")
    receiver = Calibration(CONFIG, ui)
    client = create_app(ui, Mock(), receiver).test_client()
    msg = SimpleNamespace(data=json.dumps(packet))
    receiver.receive(msg)
    receiver.receive(msg)
    data = client.get("/api/voltage").get_json()
    assert data["rows"] == [row] and data["live"]
    assert client.get("/api/voltage", query_string=dict(after=stamp)).get_json()["rows"] == []
    assert client.get("/api/voltage", query_string=dict(after=stamp+1)).get_json()["reset"]
    receiver.last_voltage -= 1
    assert not client.get("/api/voltage").get_json()["live"]
    assert b"Steering potentiometer" in client.get("/voltage").data
    assert not receiver.busy()


def test_passive_trace_and_expiry(monkeypatch):
    steering = st.Steering({}, st.KalmanCV(), enabled=False)
    monkeypatch.setattr(st.time, "monotonic", lambda: 10.)
    steering.stop.wait = Mock(side_effect=[False]*6+[True])
    steering._control(SimpleNamespace(voltage=1.65), None)
    value, rows = steering.diagnostics()
    assert value == pytest.approx(1.65)
    assert rows[-1][4:] == [None, 0]
    monkeypatch.setattr(st.time, "monotonic", lambda: 11.)
    assert steering.diagnostics() == (None, [])


def test_reverse_feedback_stops_pwm_but_keeps_live_a0(monkeypatch):
    cfg = load_config(CONFIG).client
    cal = dict(cfg["calibration"], steering_lockout_enabled=True,
               wheel_left_v=.5755, wheel_center_v=.96, wheel_right_v=1.3084)
    steering = st.Steering(cal, st.KalmanCV(pos=1.164))
    board = Servos(cfg["servos"], cal, steering=steering)
    bench = Bench(cal, board, True)
    now = [5.]
    monkeypatch.setattr(st.time, "monotonic", lambda: now[0])
    channel = SimpleNamespace(voltage=1.164)
    pulse = Mock()

    def wait(seconds):
        now[0] += seconds
        if pulse.called:
            channel.voltage = 1.124 if not steering.failed else 1.09
        steering.command("right" if not steering.failed else "left")
        return now[0] >= 6.

    steering.stop.wait = wait
    steering._control(channel, pulse)
    pulse.assert_called_once_with(st.AIN2, 6)
    assert steering.failed and steering.request[0] is None
    assert steering.fault == "Reversed steering feedback"
    assert board.check()["wheel servo"] is False
    feedback = bench.feedback()
    assert feedback["voltage"] == pytest.approx(1.09, abs=.001)
    assert all(r[4] is None and r[5] == 0 for r in feedback["steering_trace"])
    ui = UiState(["pause"], "localhost")
    receiver = Calibration(CONFIG, ui)
    receiver.receive(SimpleNamespace(data=json.dumps(feedback)))
    view = receiver.voltage_page(0)
    assert view["live"] and not view["outputs"]
    assert view["fault"] == steering.fault
    assert view["rows"][-1][3] == feedback["voltage"]
    now[0] += 1
    assert not receiver.voltage_page(0)["live"]
    assert receiver.voltage_page(0)["fault"] is None

def test_no_lockout_after_deflection_and_stall(monkeypatch):
    cfg = load_config(CONFIG).client
    cal = dict(cfg["calibration"], steering_lockout_enabled=False,
               wheel_left_v=.5755, wheel_center_v=.96, wheel_right_v=1.3084)
    steering = st.Steering(cal, st.KalmanCV(pos=1.164))
    now = [5.]
    monkeypatch.setattr(st.time, "monotonic", lambda: now[0])
    channel = SimpleNamespace(voltage=1.164)
    pulses = []

    def wait(seconds):
        now[0] += seconds
        if pulses:
            channel.voltage = 1.124
        if now[0] < 6.5:
            steering.command("right")
        else:
            assert not steering.failed
            steering.command("left")
        return now[0] >= 6.54

    steering.stop.wait = wait
    steering._control(channel, lambda pin, cycles: pulses.append(pin))
    assert pulses == [st.AIN2, st.AIN2, st.AIN2, st.AIN1]
    assert not steering.fault and not steering.failed
    assert steering.diagnostics()[0] == pytest.approx(1.124, abs=.001)


def test_config_selects_steering_lockout(tmp_path):
    import yaml
    from leo_server.common.config import ConfigError
    path = tmp_path / "robot.yaml"
    data = yaml.safe_load(CONFIG.read_text())
    for enabled in (False, True):
        data["client"]["calibration"]["steering_lockout_enabled"] = enabled
        path.write_text(yaml.safe_dump(data))
        cal = load_config(path).client_payload()["calibration"]
        assert st.Steering(cal, st.KalmanCV()).lockout_enabled is enabled
    data["client"]["calibration"]["steering_lockout_enabled"] = "false"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ConfigError):
        load_config(path)
