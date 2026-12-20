import time
from pathlib import Path

from leo_server.nodes.monitor.app import create_monitor_app
from leo_server.nodes.monitor.graph import Edge, build_view
from leo_server.nodes.web_ui.app import UiState, create_app, lidar_payload, robot_status


def test_graph_marks_a_quiet_node_stale_and_keeps_client_fps_separate():
    view = build_view(
        {"robot_bridge": {"fps": 40, "stamp": time.time() - 10}},
        [Edge("/scan", "robot_bridge", "odometry", 9.5)],
        {"system_fps": 28.0, "client": {"loop": 100, "camera": 15, "lidar": 10}, "latency_ms": 12},
        time.time(),
        2.5,
    )
    bridge = next(node for node in view["nodes"] if node["name"] == "robot_bridge")
    assert bridge["stale"] is True
    assert view["system_fps"] == 28.0
    assert view["client"]["loop"] == 100
    assert view["edges"][0]["hz"] == 9.5


def test_monitor_serves_the_graph_at_the_site_root():
    app = create_monitor_app("<html>graph</html>", lambda: {"nodes": []})
    client = app.test_client()
    assert client.get("/").status_code == 200
    assert client.get("/graph").status_code == 200
    assert b"graph" in client.get("/").data
    assert client.get("/api/graph").get_json() == {"nodes": []}


def test_monitor_page_matches_the_site_and_the_architecture_layout():
    page = Path(__file__).resolve().parents[1] / "leo_server" / "nodes" / "monitor" / "page.html"
    app = create_monitor_app(page.read_text(encoding="utf-8"), lambda: {"nodes": [], "edges": [], "client": {}}, 8080)
    html = app.test_client().get("/").data
    assert b"topbar" in html
    assert b"tabs" in html
    assert b"tab active" in html
    assert b"Node graph" in html
    assert b":8080/teleop" in html
    for name in (
        b"leo_client",
        b"robot_bridge",
        b"odometry",
        b"vision",
        b"mode_manager",
        b"slam_toolbox",
        b"web_ui",
        b"monitor",
    ):
        assert name in html


def test_settings_page_keeps_the_known_robot_report():
    state = UiState(["pause"], "10.0.0.1")
    state.note_reply(0.1, {"lidar": True, "camera": False})
    html = create_app(state, lambda *_args: None).test_client().get("/").data
    assert b'id="robotStatus">Connected' in html
    assert b"lidar" in html
    assert b"camera" in html
    assert b">ok<" in html
    assert b">failed<" in html


def test_settings_renders_the_live_robot_ip():
    state = UiState(["pause"], "192.168.31.6")
    html = create_app(state, lambda *_args: None).test_client().get("/").data
    assert b'value="192.168.31.6"' in html
    assert b"data.robot_ip" in html
    assert b"robotStatus" in html
    assert b"Modules" in html


def test_robot_status_waits_then_connects_then_goes_quiet():
    assert robot_status(None, 2.0) == "Waiting"
    assert robot_status(2.0, 2.0) == "Connected"
    assert robot_status(2.01, 2.0) == "Not responding"


def test_status_reports_modules_in_display_order():
    state = UiState(["pause"], "10.0.0.1", reply_timeout_sec=2.0)
    state.note_reply(0.1, {"face servo": False, "lidar": True, "camera": True})
    payload = create_app(state, lambda *_args: None).test_client().get("/api/status").get_json()
    assert payload["robot_status"] == "Connected"
    assert payload["modules"] == [
        {"name": "lidar", "ok": True},
        {"name": "camera", "ok": True},
        {"name": "face servo", "ok": False},
    ]
    state.note_reply(3.0, {"lidar": True})
    assert state.status_payload()["robot_status"] == "Not responding"


def test_status_reports_the_robot_ip_held_in_memory():
    state = UiState(["pause"], "10.0.0.1")
    client = create_app(state, lambda *_args: None).test_client()
    assert client.get("/api/status").get_json()["robot_ip"] == "10.0.0.1"
    state.robot_ip = "192.168.31.71"
    assert client.get("/api/status").get_json()["robot_ip"] == "192.168.31.71"


def test_lidar_api_sends_null_for_empty_bins():
    state = UiState(["pause"], "10.0.0.1")
    state.scan = {
        "angle_min": -3.14,
        "angle_increment": 0.02,
        "ranges": [1.25, float("nan"), float("inf"), 2.5],
    }
    response = create_app(state, lambda *_args: None).test_client().get("/api/lidar")
    body = response.get_data(as_text=True)
    assert response.status_code == 200
    assert "NaN" not in body
    assert "Infinity" not in body
    assert response.get_json() == {
        "ranges": [1.25, None, None, 2.5],
        "intensities": [],
        "angle_min": -3.14,
        "angle_increment": 0.02,
        "range_min": 0,
        "range_max": 0,
    }
    assert lidar_payload(None)["ranges"] == []


def test_camera_sliders_without_drive_control():
    from unittest.mock import Mock
    from leo_protocol.protocol import Command, pack_command, unpack_command
    from leo_client.hardware.camera import Camera

    published = []
    state = UiState(["pause"], "localhost")
    client = create_app(state, lambda k, v: published.append((k, v))).test_client()
    settings = dict(exposure_time=12500, analogue_gain=3.5)
    for invalid in [None, [], {}, dict(settings, exposure_time=100001),
                    dict(settings, analogue_gain=True), dict(settings, analogue_gain=.9),
                    dict(settings, w=True)]:
        assert client.post("/api/camera", json=invalid).status_code == 400
    assert not published
    for exposure, gain in [(100, 1), (100000, 10), (12500, 3.5)]:
        data = dict(exposure_time=exposure, analogue_gain=gain)
        assert client.post("/api/camera", json=data).status_code == 200
        assert published[-1] == ("camera", data)
    html = client.get("/teleop").data
    assert b'value="12.5"' in html and b'value="3.5"' in html
    command = Command(1, 2, 0, 0, 0, 0, camera_settings=published[-1][1])
    received = unpack_command(pack_command(command)).camera_settings
    camera = Camera(dict(width=640, height=480, fps=30))
    sensor = Mock()
    for _ in range(3):
        camera.configure_manual(received)
        camera._apply_controls(sensor)
    sensor.set_controls.assert_called_once_with(
        {"AeEnable": False, "ExposureTime": 12500, "AnalogueGain": 3.5,
         "FrameDurationLimits": (33333, 33333)})
    assert b'max="100"' in html
    camera.configure_manual(dict(settings, exposure_time=100000))
    camera._apply_controls(sensor)
    assert sensor.set_controls.call_args.args[0]["ExposureTime"] == 100000
    assert camera.frame_period == .1005
    camera.configure_manual(settings)
    camera._apply_controls(sensor)
    assert camera.frame_period == .033333


def test_web_pages_only_publish():
    sent = []
    state = UiState(["pause", "teleoperation"], "127.0.0.1")
    app = create_app(state, lambda kind, payload: sent.append((kind, payload)))
    client = app.test_client()
    home = client.get("/")
    assert home.status_code == 200
    assert b"topbar" in home.data
    assert b"tab active" in home.data
    teleop = client.get("/teleop")
    assert teleop.status_code == 200
    assert b"requestPointerLock" in teleop.data
    assert teleop.data.count(b"<button ") == 2
    assert b'id="btnCapture"' in teleop.data
    assert b"captureBtn.disabled" not in teleop.data
    assert b"captureBtn.addEventListener('click', captureImage)" in teleop.data
    assert b"drawImage(videoFeed" in teleop.data
    assert b"Escape" in teleop.data
    lidar = client.get("/lidar").data.decode("utf-8")
    assert "0° is forward, at the top." in lidar
    assert "ctx.arc(" in lidar
    assert client.post("/api/mode", json={"mode": "teleoperation"}).status_code == 200
    # A mode request alone is not confirmation from mode_manager.
    assert b'class="tracking-btn" disabled' in teleop.data
    assert client.post("/api/input", json={"w": True}).status_code == 409
    assert not any(kind == "input" for kind, _ in sent)
    state.note_mode("teleoperation")
    revision = client.get("/api/status").get_json()["mode_revision"]
    data = {"mode_revision": revision, "tracking": True, "w": True}
    assert client.post("/api/input", json=data).status_code == 200
    count = len(sent)
    state.note_mode("pause")
    assert client.post("/api/input", json=data).status_code == 409
    state.note_mode("teleoperation")
    assert client.post("/api/input", json=data).status_code == 409
    assert len(sent) == count
    assert ("mode", "teleoperation") in sent
    assert sent[-1][0] == "input"
