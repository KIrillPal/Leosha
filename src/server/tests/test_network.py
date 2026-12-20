import time

from leo_client.wifi import WifiSignal, parse_signal
from leo_server.traffic import Traffic
from leo_server.recording import Tape, pack, Recorder, rpc
from leo_server.nodes.web_ui.replays import offline_app
from leo_server.nodes.web_ui.app import UiState, create_app


def test_wifi_sample_priority_and_expiry():
    assert parse_signal("signal: -256 dBm\nsignal avg: -13 dBm\nbeacon signal avg: -60 dBm") == -60
    assert parse_signal(" signal: -64 [-60, -64] dBm") == -64
    for invalid in ("", "signal: -256 dBm", "signal avg: 0 dBm"):
        assert parse_signal(invalid) is None
    wifi = WifiSignal()
    wifi._sample = (time.monotonic() - 3, -64)
    assert wifi.latest() is None


def test_exact_bytes_and_silence():
    now = [0.]
    meter = Traffic(lambda: now[0])
    meter.observe("rx", (b"hdr", b"JPEG"))
    meter.note_wifi({"wifi_dbm": -63})
    meter.observe("tx", (b"drive",))
    meter.observe("tx_failed", (b"dropped",))
    meter.observe("error", "bad")
    assert not meter.history(60)["rows"]
    now[0] = 2.
    meter.observe("hello", (b"hey",))
    meter.observe("reply", (b"settings",))
    meter.note_wifi({"wifi_dbm": -256})
    now[0] = 3.
    a,b,c = meter.history(60)["rows"]
    assert a == dict(rx=1, tx=1, rx_bytes=7, tx_bytes=5, dbm=-63)
    assert b == dict(rx=0, tx=0, rx_bytes=0, tx_bytes=0, dbm=None)
    assert c == dict(rx=1, tx=1, rx_bytes=3, tx_bytes=8, dbm=None)
    now[0] = 9999.
    assert len(meter.history(300)["rows"]) == 300
    assert not any(row["rx"] for row in meter.history(60)["rows"])


def test_live_bridge_without_recording(tmp_path):
    now = [0.]
    meter = Traffic(lambda: now[0])
    rec = Recorder(tmp_path, lambda: {}, meter)
    try:
        meter.observe("rx", (b"data",))
        now[0] = 1.
        assert rpc(tmp_path,"network",60)["rows"][0]["rx_bytes"] == 4
        assert not list(tmp_path.glob("*.sqlite"))
    finally:
        rec.close()


def test_replay_history_seek_and_window(tmp_path):
    tape = Tape(tmp_path, "network", {})
    tape.start = time.monotonic_ns() - 75_000_000_000
    for seq in range(75):
        if seq == 25:
            continue
        header = pack(dict(seq=seq, diagnostics={"wifi_dbm":-60} if seq>30 else None))
        tape._insert(seq*10**9, "rx", "", (header,b"img"), 0)
    tape._insert(74*10**9+300, "tx", "", (b"cmd",), 0)
    tape.finish()
    c = offline_app(tmp_path).test_client()
    url = "/replay/"+tape.key+"/api/network"
    rows = c.get(url+"?at=75&seconds=60").json["rows"]
    assert len(rows)==60 and rows[10]["rx"]==0 and rows[9]["dbm"] is None
    assert rows[-1]["rx_bytes"]==len(header)+3 and rows[-1]["dbm"]==-60
    assert rows[-1]["tx_bytes"]==3
    assert len(c.get(url+"?at=74.99&seconds=120").json["rows"])==74
    assert c.get(url+"?at=25").json["rows"][-1]["dbm"] is None
    assert not c.get(url+"?at=0").json["rows"]
    assert c.get("/api/network").status_code==403


def test_status_on_tabs():
    app = create_app(UiState(["pause"], "test"), lambda *args: None)
    client = app.test_client()
    for path in ("/","/teleop","/network","/imu","/voltage","/calibration","/slam","/lidar"):
        html = client.get(path).data
        assert html.count(b'id="robotStatus"') == 1
        assert html.index(b'id="robotStatus"') < html.index(b'class="content"')

def test_network_routes_with_live_capture(tmp_path):
    from leo_server.nodes.web_ui.replays import install
    now = [0.]
    meter = Traffic(lambda: now[0])
    rec = Recorder(tmp_path, lambda: {}, meter)
    try:
        app = create_app(UiState(["pause"], "test"), lambda *args: None)
        install(app, tmp_path, capture=object())
        meter.observe("rx", (b"hello", b"frame"))
        meter.note_wifi({"wifi_dbm": -48})
        now[0] = 2.
        c = app.test_client()
        assert c.get("/network").status_code == 200
        assert c.get("/api/network").json["rows"] == [
            dict(rx=1,tx=0,rx_bytes=10,tx_bytes=0,dbm=-48),
            dict(rx=0,tx=0,rx_bytes=0,tx_bytes=0,dbm=None),
        ]
    finally:
        rec.close()
