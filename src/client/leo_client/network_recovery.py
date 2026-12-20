"""Keep monitoring Leo independently of the robot session and operator actions."""
import json
import logging
import os
from pathlib import Path
import secrets
import socket
import sys
import time

if __package__:
    from .connections import CONFIG, nm, probe
else:
    # Installed alongside a root-owned copy of connections.py under python -I.
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from connections import CONFIG, nm, probe

OUTAGE = 180
ATTEMPT = 60
STABLE = 10
POLL = 2
SCAN_INTERVAL = 20


def notify(message):
    address = os.getenv("NOTIFY_SOCKET")
    if address:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
            sock.sendto(message.encode(), address.replace("@", "\0", 1) if address.startswith("@") else address)


def manager(command):
    try:
        result = nm(command)
        if result.get("ok"):
            return result
    except Exception:
        pass
    logging.warning("NetworkManager %s unavailable", command["action"])
    return {}


class Recovery:
    def __init__(self):
        self.lost = None
        self.since = None
        self.last_ok = None
        self.link = None
        self.deadline = 0
        self.last_scan = -SCAN_INTERVAL
        self.attempted = {}
        self.online = False

    def observe(self, now, success, state, run):
        rows = state.get("profiles", [])
        current = next((p["uuid"] for p in rows if p["connected"]), None)
        adapter = state.get("adapter")
        if success:
            if self.online:
                return "Connected"
            # During verification a profile change or a long gap breaks the streak.
            link = (adapter, current)
            if self.since is None or self.link != link or now - self.last_ok > 2 * POLL:
                self.since = now
            self.link = link
            self.last_ok = now
            if now - self.since > STABLE:
                self.online = True
                self.lost = None
                self.deadline = 0
                self.attempted.clear()
                logging.info("Leo connection stable for %.1fs", now - self.since)
                return "Connected"
            return "Verifying Leo connection"

        self.online = False
        self.since = None
        # The clock belongs to the outage, never to the current Wi-Fi profile.
        if self.lost is None:
            self.lost = now
            self.deadline = now + OUTAGE
            logging.warning("Leo unreachable, monitoring for %ds", OUTAGE)
        if now < self.deadline - SCAN_INTERVAL:
            return "Waiting for Leo"
        if not adapter:
            return "Waiting for Wi-Fi adapter"

        age = state.get("scan_age")
        if (age is None or age >= SCAN_INTERVAL) and now - self.last_scan >= SCAN_INTERVAL:
            self.last_scan = now
            run({"action": "scan"})
        if now < self.deadline:
            return "Waiting for Leo"

        candidates = [p for p in rows if not p["connected"] and p["strength"] is not None
                      and p["seen_age"] is not None and 0 <= p["seen_age"] <= 45]
        if not candidates:
            return "Scanning for saved networks"
        # Least recently attempted first, including after NM falls back by itself.
        if current:
            self.attempted[current] = now
        target = min(candidates, key=lambda p: (
            self.attempted.get(p["uuid"], -1), -p["strength"], p["uuid"]))
        uid = target["uuid"]
        self.attempted[uid] = now
        result = run(dict(action="recover", adapter=adapter, current=current, uuid=uid))
        if result.get("ok"):
            self.deadline = now + ATTEMPT
            logging.info("Trying saved profile %s for %ds", uid, ATTEMPT)
            return "Trying saved network"
        # A stale snapshot or rejected activation never buys another minute.
        return "Refreshing Wi-Fi state"

    def tick(self):
        try:
            cfg = json.loads(CONFIG.read_text())
            if not all(cfg.get(k) for k in ("server", "port", "robot", "token")):
                raise ValueError
        except (OSError, ValueError, AttributeError):
            self.since = None
            return "Waiting for Leo pairing"
        try:
            success = probe(cfg, secrets.token_hex(16))
        except PermissionError:
            self.since = None
            return "Leo rejected pairing"
        except Exception:
            success = False
        now = time.monotonic()
        need_state = (success and not self.online) or (
            not success and self.lost is not None and now >= self.deadline - SCAN_INTERVAL)
        state = manager({"action": "status"}) if need_state else {}
        return self.observe(now, success, state, manager)


def main():
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    recovery = Recovery()
    notify("READY=1")
    previous = None
    while True:
        start = time.monotonic()
        status = recovery.tick()
        if status != previous:
            logging.info("%s", status)
            previous = status
        notify("WATCHDOG=1\nSTATUS=" + status)
        time.sleep(max(0.2, POLL - (time.monotonic() - start)))


if __name__ == "__main__":
    main()
