"""Indexed, read-only views of a replay. Time is always server monotonic time."""
import json
import math
import sqlite3

from leo_protocol.protocol import unpack_telemetry
from leo_server.recording import unpack
from .app import lidar_payload, ordered_modules
from .motion import linear_acceleration


def safe(data):
    if isinstance(data, bytes):
        return {"bytes": len(data)}
    if isinstance(data, dict):
        return {str(k): safe(v) for k, v in data.items()}
    if isinstance(data, (tuple, list)):
        return [safe(v) for v in data]
    if isinstance(data, float) and not math.isfinite(data):
        return None
    if isinstance(data, int) and abs(data) > 2**53-1:
        return str(data)
    return data


class Reader:
    def __init__(self, path):
        self.uri = path.resolve().as_uri() + "?mode=ro"
        self.db = sqlite3.connect(self.uri, uri=True)
        self.db.execute("PRAGMA query_only=ON")
        self.meta = unpack(self.db.execute("SELECT meta FROM info").fetchone()[0])
        if self.meta["version"] != 1:
            raise ValueError("Unsupported recording version")
        self.ns = 0

    def close(self):
        self.db.close()

    def seek(self, seconds):
        self.ns = round(max(0., min(seconds, self.meta["duration"])) * 1e9)
        return self

    def last(self, kind, default=None):
        row = self.db.execute("SELECT body FROM events WHERE kind=? AND ns<=? "
                              "ORDER BY ns DESC,id DESC LIMIT 1", (kind,self.ns)).fetchone()
        return unpack(row[0]) if row else default

    def ui(self):
        return self.last("ui", {})

    def packet(self, flag=""):
        where = {"image": "image=1", "scan": "scan=1", "": "kind='rx'"}[flag]
        rows = self.db.execute(f"SELECT ns,body FROM events WHERE {where} AND ns<=? "
                               "ORDER BY ns DESC,id DESC", (self.ns,))
        for ns, blob in rows:
            try:
                return (self.ns-ns)/1e9, unpack_telemetry(*unpack(blob))
            except Exception:
                continue
        return None, None

    def status(self):
        ui = self.ui()
        status = ui.get("status", dict(mode="pause", robot_ip="", modules=[], ui={},
                                       stats={}, robot_status="Waiting"))
        age, packet = self.packet()
        if ui.get("observed"):
            # Prefer what the web UI actually saw, including the handshake and
            # ROS status delay. Fall back to the wire when snapshots stop.
            row = self.db.execute("SELECT max(ns) FROM events WHERE kind='ui' AND ns<=?",
                                  (self.ns,)).fetchone()
            if self.ns-row[0] < 250_000_000:
                return status
        if packet is not None:
            status["modules"] = ordered_modules(packet.modules)
            timeout = ui.get("timeout", 5)
            status["robot_status"] = "Not responding" if age > timeout else "Connected"
            status["rx_age"] = age
        elif status["robot_status"] == "Connected" and self.ns/1e9 > ui.get("timeout", 5):
            status["robot_status"] = "Not responding"
        return status

    def scan(self):
        age, packet = self.packet("scan")
        if packet is None:
            return self.last("seed", {}).get("scan") or lidar_payload(None)
        scan = packet.scan
        step = max(1, len(scan.ranges) // 360)
        return lidar_payload(vars(scan) | {"ranges": scan.ranges[::step].tolist(),
                                          "angle_increment": scan.angle_increment * step})

    def jpeg(self):
        _, packet = self.packet("image")
        return packet.jpeg if packet else self.last("seed", {}).get("jpeg", b"")

    def imu(self):
        ui = self.ui()
        settings = ui.get("imu") or self.last("config", {}).get("client", {}).get("imu", {})
        age, packet = self.packet()
        data = (packet.imu if packet and age <= .6 else None) or dict(valid=False, error="No recent IMU telemetry")
        data["linear_mps2"] = linear_acceleration(data, settings.get("reference", [1,0,0,0]))
        lidar = ui.get("acceleration") if age is not None and age < .5 else None
        return dict(data=data, settings=settings, lidar=lidar or {"status":"No recent scans"})

    def voltage(self, after):
        # Search backwards only as far as the browser needs. Drop pre-reboot samples.
        rows = {}
        last = None
        first = None
        live = False
        reset = False
        for ns, blob in self.db.execute("SELECT ns,body FROM feedback WHERE ns BETWEEN ? AND ? "
                                        "ORDER BY ns DESC", (self.ns-71_000_000_000,self.ns)):
            data = unpack(blob) or {}
            trace = data.get("steering_trace") or []
            if first is None:
                first = data
                live = bool(self.ns-ns < 500_000_000 and trace and data.get("voltage") is not None)
                reset = bool(trace and after > trace[-1][0])
            if not trace:
                continue
            if last is not None and trace[-1][0] > last:
                break
            last = trace[-1][0]
            for row in trace:
                if reset or row[0] > after:
                    rows[row[0]] = row
            if not reset and trace[0][0] <= after:
                break
        first = first or {}
        fault = first.get("steering_fault") if live else None
        return dict(rows=[rows[k] for k in sorted(rows)], reset=reset, live=live, fault=fault,
                    outputs=bool(first.get("outputs") and not fault) if live else None,
                    lockout_enabled=first.get("steering_lockout_enabled") if live else None)

    def detail(self, event_id=None):
        if event_id:
            row = self.db.execute("SELECT * FROM events WHERE id=?", (event_id,)).fetchone()
        else:
            row = self.db.execute("SELECT * FROM events WHERE ns<=? ORDER BY ns DESC,id DESC LIMIT 1",
                                  (self.ns,)).fetchone()
        if not row:
            return {}
        i, ns, kind, peer, blob, image, scan = row
        body = unpack(blob)
        lengths = []
        if kind in ("hello","reply","tx","rx","reply_failed","tx_failed"):
            lengths = list(map(len,body))
            try:
                body = unpack(body[0])
            except Exception:
                body = {"malformed": True}
        elif kind.startswith("/"):
            try:
                body = json.loads(body)
            except ValueError:
                pass
        return dict(id=i, ns=str(ns), time=ns/1e9, kind=kind, peer=peer, lengths=lengths, data=safe(body))

    def summary(self):
        status = self.status()
        age, packet = self.packet()
        tx = self.last("tx")
        command = unpack(tx[0]) if tx else {}
        applied = None
        if packet:
            applied = dict(speed=packet.speed_mps, steer=packet.steering_rad,
                           pan=packet.head_pan_deg, tilt=packet.head_tilt_deg,
                           diagnostics=packet.diagnostics, feedback=packet.calibration_feedback)
        last_error = self.db.execute("SELECT ns,body FROM events WHERE kind='error' AND ns<=? "
                                     "ORDER BY ns DESC LIMIT 1", (self.ns,)).fetchone()
        return safe(dict(status=status, age=age, command=command, applied=applied,
                         controls=self.ui().get("camera"), keys=self.last("/teleop/input"),
                         error=[last_error[0]/1e9,unpack(last_error[1])] if last_error else None))
