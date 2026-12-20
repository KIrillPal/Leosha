"""Private NetworkManager control. No ROS, recorder, or historical command playback."""
import ipaddress
import json
import os
from pathlib import Path
import secrets
import threading
import time
import uuid

from flask import abort, jsonify, render_template, request


class Connections:
    def __init__(self, directory, state, calibration):
        self.dir = Path(directory)
        self.state, self.calibration = state, calibration
        self.lock = threading.Lock()
        self.addresses = self.load("connections-addresses.json")
        self.access = self.load("connections-access.json")
        self.last_try = self.load("connections-try.json")
        self.last = None
        self.snapshot = {}
        self.pending = self.job = None

    def load(self, name):
        try:
            return json.loads((self.dir/name).read_text())
        except (OSError, ValueError):
            return {}

    def remember(self, data):
        def clean(value):
            try:
                return str(ipaddress.IPv4Address(str(value)))
            except ValueError:
                return None

        now = int(time.time())
        changed = False
        for key in ("local","public","netbird"):
            values = data.get(key) if key == "local" else [data.get(key)]
            values = [ip for v in (values or []) if (ip := clean(v))]
            prev = self.addresses.get(key, {})
            if values and (prev.get("values") != values or now - prev.get("seen",0) >= 60):
                self.addresses[key] = dict(values=values, seen=now)
                changed = True
        if changed:
            tmp = self.dir/"connections-addresses.tmp"
            with tmp.open("w") as f:
                os.fchmod(f.fileno(), 0o600)
                json.dump(self.addresses, f)
            tmp.replace(self.dir/"connections-addresses.json")

    def ready(self):
        return (self.state.mode == "pause" and not self.calibration.busy()
                and self.state.status_payload()["robot_status"] == "Connected")

    def expire(self):
        if self.job and self.job["busy"] and time.monotonic() > self.job["deadline"]:
            self.pending = None
            self.job.update(status="timeout", busy=False)

    def report(self, data):
        with self.lock:
            self.expire()
            self.last = time.monotonic()
            self.snapshot = data.get("snapshot") or {}
            if self.job and self.job["action"] == "scan" and self.job.get("sent") is not None:
                scan = self.snapshot.get("scan_age")
                if scan is not None and scan <= self.last-self.job["sent"]+.25:
                    self.job.update(status="scanned", busy=False)
            self.remember(data)
            reply = {}
            trial = data.get("trial")
            if trial:
                if self.last_try.get("id") != trial["id"]:
                    tmp = self.dir/"connections-try.tmp"
                    with tmp.open("w") as f:
                        os.fchmod(f.fileno(), 0o600)
                        json.dump(trial, f)
                        f.flush()
                        os.fsync(f.fileno())
                    tmp.replace(self.dir/"connections-try.json")
                    self.last_try = trial
                reply["ack"] = trial["id"]
                if self.job and self.job["id"] == trial["id"]:
                    self.job.update(busy=False, status="tried" if trial["restored"] else "return_failed")
            result = data.get("result") or {}
            if self.job and result.get("id") == self.job["id"]:
                status = result.get("status")
                if status in ("scanning","added","connected","rollback","failed"):
                    if status == "scanning":
                        if self.job["status"] != "scanned":
                            self.job.update(busy=True, status=status,deadline=self.last+32)
                    else:
                        self.job.update(busy=False, status=status)
            if not self.pending:
                return reply
            cmd, self.pending = self.pending, None
            if not self.ready() or not self.snapshot.get("ok"):
                self.job.update(busy=False,status="cancelled")
                return reply
            self.job.update(status="working",deadline=time.monotonic()+80,sent=self.last)
            return dict(reply, job=cmd)

    def view(self):
        self.expire()
        age = time.monotonic()-self.last if self.last is not None else None
        healthy = age is not None and age < 9 and bool(self.snapshot.get("ok"))
        allowed = healthy and self.ready()
        profiles = []
        for p in self.snapshot.get("profiles", []):
            seen = p["seen_age"]
            available = healthy and seen is not None and seen+age <= 45
            profiles.append(dict(p, available=available, connected=healthy and p["connected"]))
        profiles.sort(key=lambda p: (not p["connected"], not p["available"], p["ssid"].casefold()))
        scan = self.snapshot.get("scan_age")
        testing = bool(self.job and self.job["busy"] and self.job["action"] == "try")
        elapsed = (time.monotonic()-self.job["sent"]) if testing and "sent" in self.job else None
        return dict(profiles=profiles, healthy=healthy, allowed=allowed, addresses=self.addresses,
                    last_try=self.last_try, testing=testing, elapsed=elapsed,
                    can_try=allowed and any(p["connected"] for p in profiles),
                    adapter=self.snapshot.get("adapter"), scan_age=round(scan+age) if scan is not None else None,
                    status=self.job["status"] if self.job else "", busy=bool(self.job and self.job["busy"]))

    def submit(self, data):
        view = self.view()
        if not view["allowed"] or view["busy"]:
            return "Wait for the robot, finish calibration and select Pause."
        action = data.get("action")
        job = dict(action=action, id=uuid.uuid4().hex)
        if action in ("connect", "try"):
            if action == "try" and not view["can_try"]:
                return "Connect to a Wi-Fi network first so the robot can return."
            uid = data.get("uuid")
            if not any(p["uuid"] == uid and p["available"] and not p["connected"]
                       for p in view["profiles"]):
                return "Network not confirmed. Scan again."
            job.update(uuid=uid)
        elif action == "add":
            ssid, security, password = (data.get(key) for key in ("ssid","security","password"))
            if not isinstance(ssid,str) or not 1 <= len(ssid.encode()) <= 32 or "\0" in ssid:
                return "Enter an SSID of 1 to 32 bytes."
            if any(p["ssid"]==ssid for p in view["profiles"]):
                return "This network is already saved."
            if security not in ("open","wpa-psk","sae") or not isinstance(password,str):
                return "Choose a security type."
            if security=="open":
                password = ""
            elif not 8 <= len(password.encode()) <= 63 or "\0" in password:
                return "Use a passphrase of 8 to 63 bytes."
            job.update(ssid=ssid,security=security,password=password)
        elif action != "scan":
            return "Unknown action."
        self.pending = job
        self.job = dict(id=job["id"], action=action, status="queued", busy=True, deadline=time.monotonic()+8)
        timer = threading.Timer(8.1, self.clear_expired)
        timer.daemon = True
        timer.start()
        return None

    def clear_expired(self):
        with self.lock:
            self.expire()


def install(app, directory, state, calibration):
    broker = Connections(directory, state, calibration)
    access = broker.access

    @app.get("/connections")
    def connections_page():
        return render_template("connections.html")

    @app.before_request
    def hold_pause():
        if request.method == "POST" and request.path in ("/api/mode", "/api/calibration"):
            with broker.lock:
                broker.expire()
                if broker.job and broker.job["busy"] and broker.job["action"] in ("connect", "try"):
                    return jsonify(error="Wi-Fi change in progress."), 409

    def checked_json():
        if not request.is_json or not request.content_length or request.content_length > 65536:
            abort(400)
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            abort(400)
        return data

    @app.post("/api/connections/robot")
    @app.post("/api/connections/probe")
    def robot_report():
        token = access.get("token")
        if (not token or request.remote_addr != access.get("robot")
                or not secrets.compare_digest(request.headers.get("X-Leo-Agent",""), token)):
            abort(403)
        data = checked_json()
        if request.path.endswith("/probe"):
            # A probe cannot fetch jobs or report a completed switch.
            return jsonify(id=data.get("id"))
        return jsonify(broker.report(data))

    @app.route("/api/connections", methods=["GET","POST"])
    def connections_data():
        if request.remote_addr != access.get("operator") or request.host != access.get("host"):
            return jsonify(error="Open Connections from the paired computer via the server's NetBird address."), 403
        with broker.lock:
            if request.method == "POST":
                if (request.headers.get("X-Leo-Connections") != "1" or
                        request.headers.get("Origin") != request.host_url.rstrip("/")):
                    abort(403)
                error = broker.submit(checked_json())
                if error:
                    return jsonify(error=error), 409
            return jsonify(broker.view())

    @app.after_request
    def private(response):
        if request.path.startswith(("/api/connections", "/connections")):
            response.headers["Cache-Control"] = "no-store"
            response.headers["X-Frame-Options"] = "DENY"
        return response

    return broker
