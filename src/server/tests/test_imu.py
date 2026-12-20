import json
import math
import struct
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from leo_client.hardware.imu import Imu, Stream
from leo_protocol.protocol import Command, pack_command, unpack_command
from leo_server.common.config import load_config
from leo_server.nodes.web_ui.app import create_app, UiState
from leo_server.nodes.web_ui.calibration import Calibration

CONFIG = Path(__file__).resolve().parents[3] / "config/robot.yaml"
CFG = dict(load_config(CONFIG).client["imu"], enabled=True, window=5, sample_hz=25,
           gyro_bias=[0,0,0], reference=[1,0,0,0], accel_scale=1.)
# Real packets captured from Leo's YB-MRA02.
RAW = bytes.fromhex("7e2317048ffeb8fffe070b000000ebffd70108017fff59")
Q = bytes.fromhex("7e2315162844753f5efe173caf26b33d906a88bea0")
TEMP = bytes.fromhex("7e23153228b6144250d5ad417204c54782e3c54722")


def frame(mid, payload):
    data = bytes([126,35,len(payload)+5,mid]) + payload
    return data + bytes([sum(data) % 256])


def test_real_imu_split_stream_and_scaling():
    s = Stream()
    for b in TEMP+RAW+Q:
        s.feed(bytes([b]), 1., CFG)
    d = s.latest
    assert .90 < math.hypot(*d["acceleration"]) < 1.10
    assert d["gyro"][2] == pytest.approx(-21/16.384)
    assert d["temperature"] == pytest.approx(21.73, abs=.2)
    assert d["angles"][2] == pytest.approx(-31.9, abs=1.)
    assert math.hypot(*d["quaternion"]) == pytest.approx(1.)


def test_invalid_packets_resync():
    s = Stream()
    bad = RAW[:-1]+b"\0"
    s.feed(b"noise\x7e\x23\x02"+bad+Q+RAW+frame(22,struct.pack("<4f",math.nan,0,0,0)),0,CFG)
    s.feed(frame(4,bytes(12))+Q, .01, CFG)
    assert not s.latest
    assert s.errors == {"checksum":1,"length":1,"invalid":2}
    s.feed(RAW+Q,.03,CFG)
    assert s.latest["valid"]


def test_stale_and_unpaired(monkeypatch):
    im = Imu(CFG)
    im.error = ""
    im.stream.feed(RAW,0,CFG)
    im.stream.feed(Q,.3,CFG)
    assert im.stream.latest is None
    im.stream.feed(RAW+Q,1,CFG)
    monkeypatch.setattr("leo_client.hardware.imu.time.monotonic", lambda:1.4)
    assert not im.snapshot()["valid"]


def test_window_rate_and_quaternion_sign():
    s=Stream()
    cfg=dict(CFG,window=2,sample_hz=10)
    for i in range(21):
        s.accept(i*.01,[0,0,1],[i,0,0],[(-1)**(i//10),0,0,0],cfg)
    assert s.latest["id"] == 3 and s.latest["gyro"][0] == 15
    assert s.latest["angles"] == pytest.approx([0]*3)
    s.accept(.21,[0,0,1],[7,0,0],[1,0,0,0],dict(cfg,window=1))
    assert s.latest["gyro"][0] == 7


def test_stationary_reference_and_movement():
    s = Stream()
    for i in range(55):
        s.feed(RAW+Q, i*.04, CFG)
    bias = s.latest["calibration"]
    assert bias
    s.feed(RAW+Q,2.2,dict(CFG,**bias))
    assert s.latest["gyro"] == pytest.approx([0,0,0])
    assert s.latest["angles"] == pytest.approx([0,0,0],abs=1e-5)
    assert math.hypot(*s.latest["acceleration"]) == pytest.approx(1)
    s.accept(2.24,[0,0,1],[0,20,0],[1,0,0,0],CFG)
    assert not s.latest["calibration"]


def test_skip_and_imu_settings(tmp_path):
    path=tmp_path/"robot.yaml"
    path.write_text(CONFIG.read_text())
    ui=UiState(["pause"], "localhost")
    ui.mode="teleoperation"
    cal=Calibration(path,ui)
    cal.publish_imu=Mock()
    web=create_app(ui,Mock(),cal).test_client()
    assert web.get("/imu").status_code == 200
    assert b'Skip' in web.get("/calibration").data
    headers={"X-Leo-IMU":"1"}
    assert web.post("/api/imu",json={"sample_hz":0,"window":5},headers=headers).status_code == 400
    assert web.post("/api/imu",json={"sample_hz":10,"window":3},headers=headers).status_code == 200
    settings=cal.publish_imu.call_args.args[0]
    assert settings["sample_hz"] == 10 and settings["window"] == 3
    cmd=Command(1,2,0,0,0,0,imu_settings=settings)
    assert unpack_command(pack_command(cmd)) == cmd
    original=path.read_text()
    def skip_to_imu():
        token=cal.action({"op":"begin"})["token"]
        for stage in range(3):
            info=cal.action(dict(op="skip",stage=stage,token=token))
            assert info["stage"] == stage+1
        return token
    token=skip_to_imu()
    assert cal.action(dict(op="skip",stage=3,token=token))["skipped"] == [0,1,2,3]
    assert path.read_text()==original
    token=skip_to_imu()
    cal.receive(SimpleNamespace(data='{"outputs":false,"active":false}'))
    cal.imu_started-=3
    with pytest.raises(ValueError):
        cal.action(dict(op="set",stage=3,token=token))
    sample=Stream()
    for i in range(55):
        sample.feed(RAW+Q, i*.04, CFG)
    cal.receive_imu(SimpleNamespace(data=json.dumps(sample.latest)))
    assert cal.action(dict(op="set",stage=3,token=token))["done"]
    assert load_config(path).client["imu"]["gyro_bias"] == sample.latest["calibration"]["gyro_bias"]
    assert load_config(path).client["calibration"] == load_config(CONFIG).client["calibration"]


def test_partial_wheel_skip_never_saves(tmp_path):
    path=tmp_path/"robot.yaml"
    path.write_text(CONFIG.read_text())
    ui=UiState(["pause"], "localhost")
    ui.mode="teleoperation"
    cal=Calibration(path,ui)
    token=cal.action({"op":"begin"})["token"]
    cal.action(dict(op="skip",stage=0,token=token))
    cal.receive(SimpleNamespace(data='{"active":true,"voltage":1.51}'))
    cal.action(dict(op="set",stage=1,point=0,token=token))
    assert cal.action(dict(op="skip",stage=1,token=token))["points"]=={}
    assert path.read_text()==CONFIG.read_text()


def test_physical_session_separates_imu_and_lidar():
    from leo_client.hardware.servos import Servos
    from leo_client.session import Session
    cfg = dict(load_config(CONFIG).client, imu=CFG)
    lidar = SimpleNamespace()
    board = Servos(cfg["servos"], cfg["calibration"], enabled=False)
    session = Session(None, cfg, None, lidar, board, None)
    assert lidar.imu_port == CFG["port"]
    assert session._imu.snapshot()["valid"] is False
