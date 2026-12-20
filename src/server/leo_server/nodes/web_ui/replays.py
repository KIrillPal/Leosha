"""Replay library and isolated, read-only rendering. No ROS imports needed offline."""
import argparse
import json
import re
from werkzeug.exceptions import HTTPException
import sqlite3
import threading
import time
from contextlib import closing
from pathlib import Path
from urllib.request import urlopen

from flask import Flask, Response, abort, jsonify, render_template, request, send_file

from leo_server.recording import directory, rpc
from leo_server.traffic import replay_history
from .app import lidar_payload
from .replay_reader import Reader, safe


class LiveCapture:
    def __init__(self, config, state, calibration, controls):
        self.root = directory(config.path)
        self.state, self.calibration, self.controls = state, calibration, controls
        self.last_map = None
        self.current = None
        self.graph = None
        self.monitor = int(config.monitor["port"])
        threading.Thread(target=self._sample, daemon=True, name="replay-ui").start()
        threading.Thread(target=self._graph, daemon=True, name="replay-graph").start()

    def snapshot(self, seed=False):
        state, cal = self.state, self.calibration
        ui = dict(status=state.status_payload(), modes=state.modes, acceleration=state.acceleration_snapshot(),
                  timeout=state.reply_timeout_sec)
        result = dict(id=self.current, ui=ui)
        with cal.lock:
            ui["imu"] = cal.imu_config.copy()
            ui["observed"] = True
            ui["calibration"] = dict(active=bool(cal.token), stage=getattr(cal, "stage", None),
                                     points=dict(getattr(cal, "points", {})),
                                     saved=cal.saved, skipped=list(getattr(cal, "skipped", [])),
                                     preview=getattr(cal, "preview", None) if cal.token else None)
        with state.lock:
            ui["camera"] = self.controls.copy()
            if seed:
                result["seed"] = dict(jpeg=state.jpeg, scan=lidar_payload(state.scan))
            if seed or state.map_png is not self.last_map:
                result["map"] = state.map_png
                self.last_map = state.map_png
        if self.graph and not seed:
            result["graph"], self.graph = self.graph, None
        return result

    def _graph(self):
        while True:
            if self.current:
                try:
                    with urlopen(f"http://127.0.0.1:{self.monitor}/api/graph",timeout=.4) as response:
                        graph = json.load(response)
                    self.graph = graph
                except Exception:
                    pass
            time.sleep(1)

    def _sample(self):
        while True:
            try:
                if self.current:
                    result = rpc(self.root, "snapshot", self.snapshot())
                else:
                    result = rpc(self.root, "status")
                self.current = (result.get("active") or {}).get("id")
            except Exception:
                self.last_map = None
                time.sleep(.5)
            time.sleep(.05 if self.current else 1)

    def command(self):
        if request.method == "GET":
            return rpc(self.root, "status")
        if not request.is_json:
            abort(400)
        data = request.get_json()
        if data.get("action") == "start":
            text = str(data.get("description", "")).strip() or "Leo session"
            self.graph = None
            result = rpc(self.root, "start", dict(description=text, snapshot=self.snapshot(True)))
        elif data.get("action") == "stop":
            result = rpc(self.root, "stop", data.get("id"), timeout=5000)
        else:
            abort(400)
        if not result.get("error"):
            self.current = (result.get("active") or {}).get("id")
        return result


def install(app, root, capture=None, modes=()):
    root = Path(root)
    offline = capture is None

    def file(key):
        if not re.fullmatch("[a-f0-9]{32}", key):
            abort(404)
        path = root / (key+".sqlite")
        if path.is_symlink() or not path.is_file():
            abort(404)
        return path

    @app.route("/api/recording", methods=["GET","POST"])
    def recording():
        if offline:
            abort(403)
        try:
            result = capture.command()
        except HTTPException:
            raise
        except Exception as exc:
            return jsonify(error="Recorder unavailable: " + str(exc)), 503
        return jsonify(result), 409 if result.get("error") and request.method == "POST" else 200

    @app.get("/api/network")
    def network_data():
        if offline:
            abort(403)
        try:
            return jsonify(rpc(root, "network", window_seconds()))
        except Exception:
            return jsonify(error="Bridge unavailable"), 503

    @app.get("/replays")
    def library():
        items = []
        active = None
        if capture:
            try:
                active = (rpc(root, "status").get("active") or {}).get("id")
            except Exception:
                pass
        for path in root.glob("*.sqlite"):
            if not re.fullmatch("[a-f0-9]{32}",path.stem) or path.is_symlink():
                continue
            try:
                with closing(Reader(path)) as r:
                    entry = dict(r.meta, id=path.stem, size=path.stat().st_size)
                if active == path.stem:
                    entry["state"] = "recording"
                items.append(entry)
            except (sqlite3.Error, ValueError, TypeError, KeyError, OSError):
                items.append(dict(id=path.stem, created=0, state="unreadable",
                                  description="Unreadable recording", duration=0, size=0, counts={}))
        return render_template("replays.html", active_tab="replays", offline=offline,
                               items=sorted(items,key=lambda m:m["created"],reverse=True))

    @app.get("/replays/<key>/download")
    def download(key):
        path = file(key)
        if not offline and (rpc(root,"status").get("active") or {}).get("id") == key:
            abort(409)
        # A recovered WAL may contain committed pages not yet in the main file.
        wal = Path(str(path)+"-wal")
        if wal.exists() and wal.stat().st_size:
            abort(409, "Copy the database together with its recovery journal.")
        return send_file(path, as_attachment=True, download_name=path.name)

    @app.get("/replay/<key>/")
    @app.get("/replay/<key>/<path:page>")
    def replay(key, page=""):
        with closing(Reader(file(key))) as reader:
            reader.seek(request.args.get("at",0.,type=float))
            if page.startswith("api/"):
                return api(reader, page[4:])
            if page not in ("","teleop","lidar","slam","network","voltage","imu",
                            "calibration","graph","packets"):
                abort(404)
            meta = reader.meta
            prefix = "/replay/"+key
            status = reader.status()
            camera = reader.ui().get("camera") or dict(exposure_time=10000,analogue_gain=1)
            template = {"":"settings","calibration":"replay_calibration"}.get(page,page)
            if page == "graph":
                template = "replay_graph"
            return render_template(template+".html", replay=meta, replay_base=prefix, offline=offline,
                                   active_tab=page or "settings", camera=camera,
                                   modes=reader.ui().get("modes") or modes,
                                   mode=status["mode"], robot_ip=status["robot_ip"],
                                   robot_status=status["robot_status"],modules=status["modules"])

    @app.after_request
    def no_cache(response):
        if request.path.startswith(("/replay/", "/replays", "/api/recording", "/api/network")):
            response.headers["Cache-Control"] = "no-store"
        return response


def window_seconds():
    seconds = request.args.get("seconds", 60, type=int)
    return seconds if seconds in (60, 120, 300) else 60


def api(reader, topic):
    if topic == "network":
        return jsonify(replay_history(reader, window_seconds()))
    if topic == "status":
        return jsonify(reader.status())
    if topic == "lidar":
        return jsonify(reader.scan())
    if topic == "imu":
        return jsonify(safe(reader.imu()))
    if topic == "voltage":
        return jsonify(safe(reader.voltage(request.args.get("after",0.,type=float))))
    if topic == "graph":
        return jsonify(reader.last("graph", {}))
    if topic == "map":
        return Response(reader.last("map", b""), mimetype="image/png")
    if topic == "frame":
        frame = reader.jpeg()
        return Response(frame, status=200 if frame else 204, mimetype="image/jpeg")
    if topic == "summary":
        return jsonify(reader.summary())
    if topic == "detail":
        return jsonify(reader.detail(request.args.get("id",type=int)))
    if topic == "events":
        kind = request.args.get("kind","")
        sql = "SELECT id,ns,kind,length(body) FROM events WHERE ns<=?"
        args = [reader.ns]
        if kind:
            sql += " AND kind=?"
            args.append(kind)
        rows = reader.db.execute(sql+" ORDER BY ns DESC,id DESC LIMIT 80",args)
        return jsonify([dict(id=i,time=ns/1e9,kind=k,size=n) for i,ns,k,n in rows])
    if topic == "markers":
        rows = reader.db.execute("SELECT id,ns,kind FROM events WHERE kind IN "
                                 "('gap','connection','restored','hello','error','tx_failed','reply_failed') ORDER BY ns LIMIT 1000")
        return jsonify([dict(id=i,time=ns/1e9,kind=k) for i,ns,k in rows])
    if topic == "calibration":
        session = reader.ui().get("calibration") or {}
        settings = reader.last("config",{}).get("client",{}).get("calibration",{})
        return jsonify(settings=session.get("saved") or settings, session=session)
    abort(404)


def offline_app(root):
    app = Flask(__name__, template_folder="templates")
    install(app, root)
    app.add_url_rule("/", "offline_home", app.view_functions["library"])
    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--port", type=int, default=8090)
    args = parser.parse_args()
    offline_app(args.directory).run(host="127.0.0.1", port=args.port, threaded=True)
