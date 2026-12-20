"""Bounded capture of the bridge's wire messages. No disk I/O in ROS callbacks."""
import logging
import os
import queue
import shutil
import sqlite3
import threading
import time
import uuid
from collections import Counter
from pathlib import Path

import msgpack
import zmq

LOG = logging.getLogger(__name__)
RESERVE = 2 * 1024**3


def directory(config_path):
    return Path(os.getenv("LEO_REPLAYS", Path(config_path).parent.parent / "data/replays")).resolve()


def endpoint(root):
    return "ipc://" + str(root / "control.sock")


def pack(value):
    return msgpack.packb(value, use_bin_type=True)


def unpack(blob):
    return msgpack.unpackb(blob, raw=False, strict_map_key=False)


def rpc(root, action, data=None, timeout=1500):
    with zmq.Context.instance().socket(zmq.REQ) as sock:
        sock.setsockopt(zmq.LINGER, 0)
        sock.setsockopt(zmq.SNDTIMEO, timeout)
        sock.setsockopt(zmq.RCVTIMEO, timeout)
        sock.connect(endpoint(root))
        sock.send(pack([action, data]))
        return unpack(sock.recv())


class Tape:
    """One writer, ordered high-resolution monotonic timestamps, periodic commits."""
    def __init__(self, root, description, config, snapshot=None):
        self.root = root
        if shutil.disk_usage(root).free < RESERVE:
            raise OSError("Less than 2 GiB free. Recording disabled.")
        self.key = uuid.uuid4().hex
        self.path = root / (self.key + ".sqlite")
        self.db = sqlite3.connect(self.path)
        self.db.executescript("""
            PRAGMA journal_mode=WAL;
            PRAGMA synchronous=NORMAL;
            CREATE TABLE info(meta BLOB NOT NULL);
            CREATE TABLE events(id INTEGER PRIMARY KEY, ns INTEGER, kind TEXT, peer TEXT,
                                body BLOB, image INTEGER, scan INTEGER);
            CREATE TABLE feedback(ns INTEGER PRIMARY KEY, body BLOB);
            CREATE INDEX timeline ON events(ns);
            CREATE INDEX stream ON events(kind, ns);
            CREATE INDEX pictures ON events(ns) WHERE image=1;
            CREATE INDEX scans ON events(ns) WHERE scan=1;
        """)
        self.start = time.monotonic_ns()
        self.meta = dict(version=1, id=self.key, description=description, created=time.time(),
                         origin_ns=self.start, duration=0., state="interrupted", bytes=0,
                         counts=Counter(), missing=0, max_gap=0., errors=0, peak_queue=0)
        self.db.execute("INSERT INTO info VALUES (?)", (pack(self.meta),))
        self.q = queue.Queue(4096)
        self.guard = threading.Lock()
        self.pending = 0
        self.error = ""
        self.accept = True
        self.prev = self.last_seq = None
        self.modules = {}
        self.connection = None
        self.last_flush = time.monotonic()
        self._insert(0, "config", "", config, 0)
        for key in ("ui", "map", "graph", "seed"):
            if snapshot and key in snapshot:
                self._insert(0, key, "", snapshot[key], 0)
        self.flush()

    def emit(self, kind, value, peer=""):
        # The producer hands off immutable frame bytes, never a reused ZMQ buffer.
        size = sum(map(len, value)) if isinstance(value, tuple) else 0
        with self.guard:
            if not self.accept:
                return
            if self.q.full() or self.pending + size > 64 * 1024**2:
                self.error = "Recording stopped: queue full. Incomplete recording."
                self.accept = False
                return
            self.q.put_nowait((time.monotonic_ns()-self.start, kind, peer, value, size))
            self.pending += size
            self.meta["peak_queue"] = max(self.meta["peak_queue"], self.q.qsize())

    def _insert(self, ns, kind, peer, value, size):
        image = scan = 0
        m = self.meta
        if kind == "ui":
            connection = value.get("status", {}).get("robot_status")
            if connection and connection != self.connection:
                self._insert(ns, "connection", peer, connection, 0)
                self.connection = connection
        if kind == "hello":
            self.last_seq = None
        if kind == "rx":
            try:
                header = unpack(value[0])
                if len(value) != 2:
                    raise ValueError("Invalid frame count")
                seq = int(header["seq"])
                modules = header.get("modules") or {}
                for name, ok in modules.items():
                    if self.modules.get(name, True) != ok:
                        self._insert(ns, "restored" if ok else "error", peer,
                                     dict(module=name, ok=ok), 0)
                self.modules = modules
                self.db.execute("INSERT OR REPLACE INTO feedback VALUES (?,?)",
                                (ns, pack(header.get("calibration_feedback"))))
                image = int(bool(value[1]) and modules.get("camera") is not False)
                scan = int(bool(header.get("scan")) and modules.get("lidar") is not False)
                if self.prev is not None:
                    gap = (ns-self.prev)/1e9
                    m["max_gap"] = max(m["max_gap"], gap)
                    lost = max(0, seq-self.last_seq-1) if self.last_seq is not None else 0
                    m["missing"] += lost
                    if lost or gap > .25 or (self.last_seq is not None and seq <= self.last_seq):
                        self._insert(ns, "gap", peer, dict(seconds=gap, missing=lost,
                                                           previous=self.last_seq, current=seq), 0)
                self.prev, self.last_seq = ns, seq
            except (KeyError, ValueError, TypeError, IndexError, AttributeError, OverflowError, msgpack.UnpackException):
                pass  # Keep malformed bytes. The bridge records the decode error.
        self.db.execute("INSERT INTO events(ns,kind,peer,body,image,scan) VALUES(?,?,?,?,?,?)",
                        (ns, kind, peer, pack(value), image, scan))
        m["counts"][kind] += 1
        m["bytes"] += size
        if kind == "error":
            m["errors"] += 1
        m["duration"] = max(m["duration"], ns/1e9)

    def drain(self, limit=512):
        for _ in range(limit):
            try:
                item = self.q.get_nowait()
            except queue.Empty:
                break
            with self.guard:
                self.pending -= item[-1]
            self._insert(*item)
        if time.monotonic()-self.last_flush > .25:
            self.flush()
            if shutil.disk_usage(self.root).free < RESERVE:
                self.error = "Recording stopped: less than 2 GiB free."

    def flush(self):
        self.db.execute("UPDATE info SET meta=?", (pack(self.meta),))
        self.db.commit()
        self.last_flush = time.monotonic()

    def finish(self, state="complete"):
        with self.guard:
            self.accept = False
            end = time.monotonic_ns()-self.start
        self.drain(self.q.maxsize)
        if self.prev is not None:
            self.meta["max_gap"] = max(self.meta["max_gap"], (end-self.prev)/1e9)
        if self.error:
            self._insert(end, "error", "", self.error, 0)
        self.meta.update(duration=end/1e9, state="incomplete" if self.error else state,
                         reason=self.error)
        self.flush()
        self.db.close()
        return self.meta


class Recorder:
    """Runs in robot_bridge. Local control and UI snapshots share one IPC socket."""
    def __init__(self, root, config, traffic=None):
        self.traffic = traffic
        self.root, self.config = root, config
        self.active = None
        self.error = ""
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self._serve, daemon=True, name="replay-writer")
        self.worker.start()

    def emit(self, kind, value, peer=""):
        tape = self.active
        if tape is not None:
            tape.emit(kind, value, peer)

    def close(self):
        self.stop.set()
        self.worker.join(2)

    def _request(self, action, data):
        if action == "network" and self.traffic is not None:
            return self.traffic.history(data if data in (60, 120, 300) else 60)
        if action == "start":
            if self.active:
                return dict(error="Already recording")
            self.active = Tape(self.root, data["description"][:240], self.config(), data["snapshot"])
            self.error = ""
        elif action == "stop":
            if not self.active or data != self.active.key:
                return dict(error="Recording changed. Refresh and retry.")
            return self._finish()
        elif action == "snapshot" and self.active and data["id"] == self.active.key:
            self._snapshot(data)
        return dict(active=self.active.meta if self.active else None, error=self.error,
                    free=shutil.disk_usage(self.root).free)

    def _snapshot(self, data):
        self.emit("ui", data["ui"])
        for name in ("map", "graph", "seed"):
            if name in data:
                self.emit(name, data[name])

    def _finish(self, state="complete"):
        tape = self.active
        meta = tape.finish(state)
        self.active = None
        self.error = tape.error
        return dict(active=None, saved=meta, error=self.error)

    def _failed(self, exc):
        self.error = str(exc)
        LOG.exception("Recording failed")
        if self.active:
            self.active.accept = False
            self.active.db.close()
            self.active = None

    def _serve(self):
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        with zmq.Context.instance().socket(zmq.REP) as sock:
            sock.bind(endpoint(self.root))
            while not self.stop.is_set():
                if sock.poll(15):
                    try:
                        result = self._request(*unpack(sock.recv()))
                    except Exception as exc:
                        self._failed(exc)
                        result = dict(error=self.error)
                    sock.send(pack(result))
                if self.active:
                    try:
                        self.active.drain()
                        if self.active.error:
                            self._finish()
                    except Exception as exc:
                        self._failed(exc)
            if self.active:
                self._finish("interrupted")
