from contextlib import contextmanager
import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from leo_client.hardware import steering as st
from leo_client.hardware.servos import Servos
from leo_client.session import Session
from leo_protocol.protocol import Command, pack_command, unpack_command

CAL = dict(wheel_center_v=1.654, wheel_left_v=1.258, wheel_right_v=1.98,
           head_pan_zero_deg=135, head_tilt_zero_deg=15)


@pytest.mark.parametrize("name,pin", [("left", 20), ("right", 21)])
@pytest.mark.parametrize("gain,tau", [(4.6,.022), (3.4,.016), (5.6,.030)])
def test_actuator_inertia_and_hold(monkeypatch, name, pin, gain, tau):
    """Run the real controller, sensor timing and filter on a damped motor."""
    import math
    import random
    rnd = random.Random(12)
    cal = dict(CAL, wheel_center_v=.96, wheel_left_v=.5755, wheel_right_v=1.3084)
    center = cal["wheel_center_v"]
    goal = st.targets(cal)[name]
    pos, vel, now, off, drive = center, 0., 0., 0., 0.
    motor = st.Steering(cal, st.KalmanCV(pos=center))
    monkeypatch.setattr(st.time, "monotonic", lambda: now)
    channel = SimpleNamespace(voltage=pos)
    history, pulses = [], []

    def pulse(out, cycles):
        nonlocal off, drive
        assert 1 <= cycles <= 10 and now >= off
        assert out in (20, 21)
        pulses.append((now, out, cycles))
        off = now + cycles / st.HZ
        drive = (1 if out == 21 else -1) * gain * min(1., .32+.16*cycles)

    def wait(seconds):
        nonlocal pos, vel, now
        end = now + seconds
        while now < end:
            dt = min(.001, end-now)
            speed = drive if now < off else 0.
            vel += (speed-vel)*(1-math.exp(-dt/tau))
            pos += vel*dt
            now += dt
            if now-dt < .85 <= now:
                pos += math.copysign(.060, center-goal)
        channel.voltage = pos + rnd.gauss(0, .0025)
        history.append((now, pos))
        motor.command(name if now < 1.55 else "center")
        return now > 2.5

    motor.stop.wait = wait
    motor._control(channel, pulse)
    assert pulses[0][1] == pin and not motor.fault
    for start, end, target in [(.5,.84,goal), (1.2,1.54,goal), (2.05,2.5,center)]:
        assert max(abs(p-target) for t,p in history if start < t < end) < .024
        assert not any(start < t < end for t, _, _ in pulses)
    assert max(abs(p-center) for _, p in history) < abs(goal-center)+.05


def test_wrong_direction_stall_and_overshoot():
    plan = st.PositionController()
    plan.issued(0, 1.7, st.AIN2, 4)
    plan.target = 1.98
    with pytest.raises(RuntimeError, match="Reversed"):
        plan.decide(1, 1.98, 1.6, 1.6)
    plan = st.PositionController()
    for i in range(3):
        step = plan.decide(i, 1.98, 1.7, 1.7)
        plan.issued(i, 1.7, *step)
    with pytest.raises(RuntimeError, match="progress"):
        plan.decide(3, 1.98, 1.7, 1.7)
    plan = st.PositionController()
    plan.issued(0, 1.7, *plan.decide(0, 1.98, 1.7, 1.7))
    assert plan.decide(.08, 1.98, 2.01, 2.01) is None
    assert plan.decide(.15, 1.98, 2.01, 2.01)[0] == st.AIN1
    with pytest.raises(ValueError):
        st.targets(dict(CAL, wheel_center_v=2.1))


def test_deadband_and_sustained_drift():
    plan = st.PositionController()
    assert plan.decide(0, 1., 1.006, 1.008) is None
    assert plan.decide(.1, 1., .985, .984) is None
    assert plan.decide(.2, 1., .94, .94) is None
    assert plan.decide(.21, 1., .997, .997) is None
    assert plan.decide(.22, 1., .94, .94) is None
    assert plan.decide(.26, 1., .94, .94)[0] == st.AIN2
    assert plan.decide(.3, None, .94, .94) is None


def test_burst_budget_survives_target_changes():
    plan = st.PositionController()
    sent = []
    for i in range(16):
        t = i*.08
        step = plan.decide(t, 1.5 if i%2 else 1.6, 1., 1.)
        if step:
            sent.append(step[1])
            plan.issued(t, 1., *step)
    assert sum(sent) == 120
    assert plan.decide(2., 1.6, 1., 1.) is not None


def test_filter_survives_exit_and_invalid_file(tmp_path):
    p = tmp_path / "state.json"
    with pytest.raises(KeyboardInterrupt):
        with st.persistent_filter(p) as state:
            state.meas_std = 0.01
            state.step(1.70, 0.01)
            raise KeyboardInterrupt
    with st.persistent_filter(p) as again:
        assert again == state
    p.write_text('{"pos":NaN}')
    with st.persistent_filter(p) as fresh:
        assert fresh == st.KalmanCV()
    assert json.loads(p.read_text()) == vars(fresh)


def test_no_old_target_after_timeout(monkeypatch):
    s = st.Steering(CAL, st.KalmanCV())
    now = [1.]
    monkeypatch.setattr(st.time, "monotonic", lambda: now[0])
    s.command("center")
    assert s.request[0] is None
    s.command("left")
    s.command("center")
    assert s.request[0] == "center"
    now[0] += 1
    s.command("center")
    assert s.request[0] is None
    s.command("right")
    s.command("idle")
    assert s.request[0] is None


def test_passive_client_never_opens_outputs(monkeypatch, tmp_path):
    monkeypatch.setattr(st, "STATE", tmp_path/"state.json")
    s = st.Steering(CAL, st.KalmanCV(), enabled=False)
    board = Servos({}, CAL, steering=s, enabled=False)
    opened = Mock()
    monkeypatch.setattr(board, "_open", opened)

    @contextmanager
    def sensor_only(enabled):
        assert not enabled
        yield SimpleNamespace(voltage=1.7), None

    monkeypatch.setattr(st, "hardware", sensor_only)
    s.command("left")
    board.start()
    try:
        board.apply(0.5, 1, 15, 40)
        for _ in range(50):
            if s.voltage() is not None:
                break
            s.stop.wait(.01)
        assert s.voltage() == pytest.approx(1.7)
        assert not any(board.check().values())
    finally:
        board.close()
    opened.assert_not_called()


def test_session_teleop_bypasses_kit_and_calibration_cancels():
    cal = dict(CAL, speed_mps=[-1, 0, 1], speed_throttle=[-1, 0, 1],
               steering_max_rad=.5, steering_invert=True, steering_max_throttle=1,
               head_pan_min_deg=-135, head_pan_max_deg=135,
               head_tilt_min_deg=-10, head_tilt_max_deg=75)
    cfg = dict(calibration=cal, watchdog=dict(timeout_ms=100, critical_ms=500),
               waiting_timeout_sec=1.5, known_ip_sec=2.0)
    steering = st.Steering(cal, st.KalmanCV())
    steering.sample = (1.65, st.time.monotonic())
    board = Servos(dict(motor_channel=0, neck_channel=2, face_channel=3, wheel_channel=1),
                   cal, steering=steering)
    board._kit = SimpleNamespace(continuous_servo={0: Mock()}, servo={2: Mock(), 3: Mock()})
    board._write_wheel = Mock()
    session = Session(None, cfg, None, None, board, None)
    for name in ("left", "right", "center"):
        cmd = Command(1, 1, 0, -.5, 0, 0, wheel_target=name)
        session._apply(unpack_command(pack_command(cmd)), .01, 0)
        assert steering.request[0] == name
    preview = dict(pan=135, tilt=15, rate=60, read_wheel=True)
    session._apply(Command(2, 1, 0, 0, 0, 0, calibration={"preview": preview},
                           wheel_target="right"), .01, 0)
    assert steering.request[0] is None
    board._write_wheel.assert_not_called()

def test_link_loss_during_motion_leaves_no_active_train(monkeypatch):
    center = CAL["wheel_center_v"]
    motor = st.Steering(CAL, st.KalmanCV(pos=center))
    now = [0.]
    monkeypatch.setattr(st.time, "monotonic", lambda: now[0])
    motor.command("right")
    end_times = []

    def advance(dt):
        now[0] += dt
        return now[0] > .7

    motor.stop.wait = advance
    motor._control(SimpleNamespace(voltage=center),
                   lambda pin, n: end_times.append(now[0] + n/st.HZ))
    assert len(end_times) == 1
    assert end_times[0] < .15
    assert not motor.fault
    assert motor.trace[-1][4] is None


@pytest.mark.parametrize("value", [float("nan"), 0., 3.3])
def test_bad_sensor_reading_never_drives(value):
    motor = st.Steering(CAL, st.KalmanCV())
    motor.command("right")
    pulse = Mock()
    motor.stop.wait = Mock(side_effect=[False]*10+[True])
    motor._control(SimpleNamespace(voltage=value), pulse)
    assert motor.voltage() is None and "ADC" in motor.fault
    pulse.assert_not_called()


def test_inverted_limits_and_intermediate_target():
    cal = dict(CAL, wheel_left_v=1.98, wheel_right_v=1.258)
    plan = st.PositionController()
    pos = cal["wheel_center_v"]
    for target, expected in [(st.targets(cal)["left"], st.AIN2),
                             (1.50, st.AIN1), (st.targets(cal)["right"], st.AIN1)]:
        step = plan.decide(1., target, pos, pos)
        assert step[0] == expected


@pytest.mark.parametrize("reason", ["late", "io", "voltage"])
def test_adc_recovers_without_replaying_held_key(monkeypatch, reason):
    now = [1.]
    monkeypatch.setattr(st.time, "monotonic", lambda: now[0])
    motor = st.Steering(CAL, st.KalmanCV())
    pulse = Mock()
    reads = [0]

    class Sensor:
        @property
        def voltage(self):
            reads[0] += 1
            if reads[0] == 3:
                if reason == "late":
                    now[0] += .06
                if reason == "io":
                    raise OSError("I2C unavailable")
                if reason == "voltage":
                    return 0.
            return 1.65

    def advance(dt):
        now[0] += dt
        if reads[0] == 7:
            assert motor.voltage() is None
        if reads[0] == 12:
            assert motor.voltage() == pytest.approx(1.65)
            assert "Release" in motor.fault
            pulse.assert_not_called()
        motor.command("right" if reads[0] < 12 else "center" if reads[0] < 15 else "left")
        return reads[0] >= 16

    motor.stop.wait = advance
    motor._control(Sensor(), pulse)
    pulse.assert_called_once()
    assert pulse.call_args.args[0] == st.AIN1
    assert not motor.fault and not motor.failed


def test_trim_waits_for_coast_before_reversing():
    # Replay of a right-to-center return. A 5 ms correction at 159 ms
    # used to carry the wheels past center and require a reversal.
    plan = st.PositionController()
    goal = .960
    for t, median, filtered, cycles in [(0., 1.298, 1.297, 10), (.082, 1.126, 1.132, 4)]:
        step = plan.decide(t, goal, median, filtered, returning=True)
        assert step == (st.AIN1, cycles)
        plan.issued(t, median, *step)
    for t, median, filtered in [(.134, 1.014, 1.010), (.143, 1.012, 1.009),
                                (.151, 1.002, 1.003), (.159, .984, .990),
                                (.168, .974, .977), (.176, .965, .965),
                                (.184, .964, .962), (.192, .964, .963)]:
        assert plan.decide(t, goal, median, filtered, returning=True) is None
    assert plan.holding


@pytest.mark.parametrize("median", [.698, .716, .728])
def test_center_return_with_lagging_adc(median):
    # First valid A0 window after a 50 ms burst, from three physical runs.
    plan = st.PositionController()
    step = plan.decide(0., .96, .574, .574)
    plan.issued(0., .574, *step)
    assert plan.decide(.082, .96, median, median-.005, returning=True) == (st.AIN2, 6)


@pytest.mark.parametrize("start,median,target,pin,cycles", [
    (1.292, 1.140, .960, st.AIN1, 4),
    (1.292, 1.160, .960, st.AIN1, 4),
    (.970, 1.126, 1.3084, st.AIN2, 5),
    (.962, .812, .5755, st.AIN1, 7),
])
def test_center_vs_outward_travel(start, median, target, pin, cycles):
    plan = st.PositionController()
    plan.issued(0., start, *plan.decide(0., target, start, start))
    step = plan.decide(.083, target, median, median, returning=target == .960)
    assert step == (pin, cycles)


def test_no_third_burst_during_delayed_center_return():
    plan = st.PositionController()
    goal = .96
    for t, median, filtered, cycles in [(0., .584, .585, 10), (.082, .758, .752, 6)]:
        step = plan.decide(t, goal, median, filtered, returning=True)
        assert step == (st.AIN2, cycles)
        plan.issued(t, median, *step)
    assert plan.decide(.145, goal, .846, .851, returning=True) is None
    for t in (.155, .164, .172, .182):
        assert plan.decide(t, goal, .924, .926, returning=True) is None
    assert plan.decide(.195, goal, .958, .959, returning=True) is None
    assert plan.decide(.210, goal, .958, .959, returning=True) is None
    assert plan.holding


def test_right_turn_and_breakaway():
    plan = st.PositionController()
    goal = 1.3084
    plan.issued(0., .962, *plan.decide(0., goal, .962, .962))
    assert plan.decide(.082, goal, 1.144, 1.138) == (st.AIN2, 5)
    assert plan.decide(.25, goal, 1.274, 1.279) == (st.AIN2, 2)
    assert plan.decide(.26, goal, 1.292, 1.295) == (st.AIN2, 1)
