import sqlite3
import time
from contextlib import closing

import numpy as np
import pytest

from leo_protocol.protocol import Command, Scan, Telemetry, pack_command, pack_telemetry
from leo_server.recording import Recorder, Tape, pack, rpc, unpack
from leo_server.nodes.web_ui.replay_reader import Reader
from leo_server.nodes.web_ui.replays import offline_app


def sample(seq):
    scan = Scan(1, .1, -1., .01, .1, 10., np.array([.5, np.nan], np.float32))
    return pack_telemetry(Telemetry(
        seq, 2**60+seq, scan, b"jpeg"+bytes([seq]), 3, 10, 10, 0, 0, 0, 0, None,
        100, 30, 10, 30, None, modules={"lidar": True, "camera":seq!=1},
        calibration_feedback={"voltage": 1.2, "steering_trace":[[seq,1,1,1,None,0]]},
        diagnostics={"command_seq": seq+1}))


@pytest.fixture
def archive(tmp_path):
    ui = dict(status=dict(mode="teleoperation", robot_ip="test", modules=[], ui={},
                          stats={}, robot_status="Waiting"), timeout=2, modes=["pause"])
    tape = Tape(tmp_path, "Robot <test>", {"client":{}}, dict(ui=ui, seed={"jpeg": b"seed"}))
    tape.start = time.monotonic_ns()-8_000_000_000
    tape._insert(1000000000, "rx", "pi", sample(1), 0)
    tape._insert(2000000000, "rx", "pi", (b"\xc1",), 0)
    tape._insert(2000000010, "error", "pi", "Telemetry: invalid packet", 0)
    tape._insert(3200000000, "tx", "pi", (pack_command(Command(6,123,1,0,0,0)),), 0)
    tape._insert(7000000000, "rx", "pi", sample(5), 0)
    tape.finish()
    return tape


def test_loss_seek_and_recovery(archive):
    with closing(Reader(archive.path)) as r:
        assert r.meta["missing"] == 3 and r.meta["max_gap"] == 6
        assert r.status()["robot_status"] == "Waiting" and r.jpeg() == b"seed"
        assert r.seek(1).status()["modules"][1] == {"name":"camera","ok":False}
        assert r.scan()["ranges"] == [.5,None]
        assert r.voltage(0)["live"]
        assert r.summary()["applied"]["diagnostics"]["command_seq"] == 2
        assert r.seek(3).status()["robot_status"] == "Connected"
        assert r.seek(4).status()["robot_status"] == "Not responding"
        assert not r.voltage(0)["live"] and not r.imu()["data"]["valid"]
        assert r.jpeg() == b"seed"
        assert r.summary()["command"]["seq"] == 6 and r.summary()["age"] == 3
        assert r.summary()["error"][1].startswith("Telemetry")
        assert r.seek(7).status()["robot_status"] == "Connected"
        assert r.jpeg() == b"jpeg\x05" and r.status()["modules"][0]["ok"]
        assert r.last("gap")["missing"] == 3
        assert r.voltage(0)["rows"][-1][0] == 5
        assert r.seek(1).voltage(5)["reset"] and not r.summary()["command"]
        assert r.summary()["error"][1]["module"] == "camera"
        assert tuple(r.last("rx")) == sample(1)


def test_offline_isolation(archive):
    app = offline_app(archive.root)
    app.testing = True
    c = app.test_client()
    prefix = "/replay/"+archive.key+"/"
    assert b"Robot &lt;test&gt;" in c.get("/").data
    for page in ("", "teleop","network","graph","slam","voltage","lidar","imu","calibration","packets"):
        r = c.get(prefix+page+"?at=1")
        assert r.status_code == 200 and b"READ ONLY" in r.data
        assert b"/video_feed" not in r.data and b"recordLeo" not in r.data
        assert b"fetch('/api/" not in r.data and b':8081/' not in r.data
    for topic in ("frame","summary","events","voltage","imu","status","lidar","markers","graph","calibration","detail"):
        assert c.get(prefix+"api/"+topic+"?at=4").status_code == 200
    assert c.get(prefix+"api/summary?at=4").json["age"] == 3
    assert c.get(prefix+"api/frame?at=4").data == b"seed"
    assert c.get(prefix+"api/frame?at=7").data == b"jpeg\x05"
    assert c.post(prefix+"api/input", json={"w":True}).status_code == 405
    assert c.post("/api/input").status_code == 404
    assert c.post("/api/recording").status_code == 403
    assert c.get("/replay/bad/teleop").status_code == 404


def test_recorder_rpc(tmp_path):
    root = tmp_path
    rec = Recorder(root, lambda: {})
    try:
        arg = dict(description="test",snapshot=dict(ui={}))
        key = rpc(root, "start",arg)["active"]["id"]
        assert rpc(root,"start",arg)["error"]
        rec.emit("hello",(b"hello",))
        rec.emit("reply",(b"reply",))
        rec.emit("rx",sample(2))
        rec.emit("tx_failed",(b"failed",))
        assert rpc(root,"stop","stale")["error"]
        meta = rpc(root,"stop",key)["saved"]
        assert meta["state"] == "complete" and meta["counts"]["rx"] == 1
        with closing(sqlite3.connect(root/(key+".sqlite"))) as db:
            assert db.execute("PRAGMA integrity_check").fetchone()[0] == "ok"
            assert tuple(unpack(db.execute("SELECT body FROM events WHERE kind='rx'").fetchone()[0])) == sample(2)
    finally:
        rec.close()


def test_interrupted_and_overload(tmp_path):
    tape = Tape(tmp_path,"test",{})
    tape.emit("tx",(b"frame",))
    tape.drain()
    tape.flush()
    with closing(Reader(tape.path)) as r:
        assert r.meta["state"] == "interrupted"
    tape.pending = 64*1024**2
    tape.emit("tx",(b"frame",))
    assert tape.finish()["state"] == "incomplete"
    with closing(Reader(tape.path)) as r:
        assert r.meta["counts"]["tx"] == 1 and r.meta["errors"] == 1


def test_disk_reserve(tmp_path,monkeypatch):
    monkeypatch.setattr("leo_server.recording.RESERVE",2**63)
    with pytest.raises(OSError):
        Tape(tmp_path,"test",{})
