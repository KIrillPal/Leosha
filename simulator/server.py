"""HTTP front end. Physics runs on its own thread; the page polls JSON."""

from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from simulator.config import HOST, PHYSICS_DT, PORT
from simulator.sim import GLOBAL_MODES, Simulation

STATIC = Path(__file__).resolve().parent / "static" / "index.html"


class App:
    def __init__(self) -> None:
        self.sim = Simulation()
        self.running = True
        self.thread = threading.Thread(target=self._loop, name="physics", daemon=True)
        self.thread.start()

    def _loop(self) -> None:
        next_tick = time.perf_counter()
        while self.running:
            started = time.perf_counter()
            try:
                self.sim.step()
            except Exception as exc:  # keep the clock alive if one plan fails
                print(f"step failed: {exc}", flush=True)
            next_tick += PHYSICS_DT
            delay = next_tick - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            elif time.perf_counter() - started > 0.05:
                next_tick = time.perf_counter()


APP: App | None = None


class Server(ThreadingHTTPServer):
    allow_reuse_address = True
    request_queue_size = 128
    daemon_threads = True


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    timeout = 8

    def log_message(self, fmt: str, *args) -> None:
        return

    def _send(self, code: int, body: bytes, content_type: str) -> None:
        # SSH port-forward buffers a keep-alive response until the socket
        # closes, so the browser never finishes /api/state and the page
        # reports that the simulator is unreachable.
        self.close_connection = True
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Connection", "close")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self) -> None:
        self.close_connection = True
        self.send_response(204)
        self.send_header("Content-Length", "0")
        self.send_header("Connection", "close")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def _read_json(self) -> dict:
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(length) if length else b"{}"
        return json.loads(raw.decode("utf-8") or "{}")

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        if parsed.path == "/":
            self._send(200, STATIC.read_bytes(), "text/html; charset=utf-8")
            return
        if parsed.path == "/api/state":
            payload = json.dumps(APP.sim.snapshot()).encode("utf-8")
            self._send(200, payload, "application/json")
            return
        if parsed.path == "/api/map":
            payload = json.dumps(APP.sim.grid_payload()).encode("utf-8")
            self._send(200, payload, "application/json")
            return
        self._send(404, b"not found", "text/plain; charset=utf-8")

    def do_POST(self) -> None:
        parsed = urlparse(self.path)
        try:
            body = self._read_json()
        except json.JSONDecodeError:
            self._send(400, b"bad json", "text/plain; charset=utf-8")
            return
        if parsed.path == "/api/goal":
            APP.sim.set_goal(float(body.get("x", 0.0)), float(body.get("y", 0.0)))
            self._send(200, b"{}", "application/json")
            return
        if parsed.path == "/api/reset":
            name = body.get("map")
            APP.sim.reset(name if isinstance(name, str) and name else None)
            self._send(200, b"{}", "application/json")
            return
        if parsed.path == "/api/odom":
            mode = body.get("mode")
            if mode not in ("estimate", "real"):
                self._send(400, b"bad odom", "text/plain; charset=utf-8")
                return
            APP.sim.set_odom_mode(mode)
            self._send(200, b"{}", "application/json")
            return
        if parsed.path == "/api/planner":
            mode = body.get("mode")
            if mode not in ("mppi", "mpc", "icem", "dial", "inverse", "cpp"):
                self._send(400, b"bad planner", "text/plain; charset=utf-8")
                return
            APP.sim.set_planner(mode)
            self._send(200, b"{}", "application/json")
            return
        if parsed.path == "/api/global":
            mode = body.get("mode")
            if mode not in GLOBAL_MODES:
                self._send(400, b"bad global", "text/plain; charset=utf-8")
                return
            APP.sim.set_global_mode(mode)
            self._send(200, b"{}", "application/json")
            return
        self._send(404, b"not found", "text/plain; charset=utf-8")


def main() -> None:
    global APP
    APP = App()
    server = Server((HOST, PORT), Handler)
    print(f"simulator http://{HOST}:{PORT}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        APP.running = False
        server.server_close()
