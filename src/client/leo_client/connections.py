"""Private, outbound Wi-Fi control channel. Never use the recorded robot link."""
import http.client
import ipaddress
import json
from pathlib import Path
import subprocess
import threading
import time

CONFIG = Path.home()/".config/leo/connections.json"
HELPER = "/usr/local/lib/leo-network-manager.py"


def nm(command):
    args = ["/usr/bin/python3", "-I", HELPER]
    if command["action"] not in ("status", "trial_state"):
        args = ["/usr/bin/sudo", "-n"] + args
    result = subprocess.run(args, input=json.dumps(command).encode(), timeout=12,
                            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, check=True)
    return json.loads(result.stdout)


def addresses(peer):
    def ip(*args):
        return json.loads(subprocess.check_output(
            ["/usr/sbin/ip","-j","-4",*args], timeout=2, stderr=subprocess.DEVNULL))
    route = ip("route","get",peer)[0]
    if route["dev"] != "wt0":
        raise RuntimeError("No NetBird route")
    local = []
    for dev in ip("address","show","up"):
        if dev["ifname"].startswith(("eth","wl","en")):
            local.extend(a["local"] for a in dev["addr_info"] if a.get("scope")=="global")
    return dict(local=local, netbird=route["prefsrc"])


def public_ip():
    conn = http.client.HTTPSConnection("api.ipify.org", timeout=3)
    try:
        conn.request("GET", "/")
        response = conn.getresponse()
        address = ipaddress.IPv4Address(response.read(64).decode().strip())
        if response.status == 200 and address.is_global:
            return str(address)
    finally:
        conn.close()


def exchange(cfg, payload, probe=False):
    conn = http.client.HTTPConnection(cfg["server"], cfg["port"], timeout=2 if probe else 4,
                                      source_address=(cfg["robot"], 0))
    try:
        endpoint = "/api/connections/probe" if probe else "/api/connections/robot"
        conn.request("POST", endpoint, json.dumps(payload),
                     {"Content-Type":"application/json","X-Leo-Agent":cfg["token"]})
        response = conn.getresponse()
        if response.status in (401, 403):
            raise PermissionError("Check Leo pairing")
        if response.status != 200:
            raise RuntimeError("Server unavailable")
        return json.loads(response.read(4096))
    finally:
        conn.close()


def probe(cfg, ident):
    ips = addresses(cfg["server"])
    if ips["netbird"] != cfg["robot"]:
        return False
    return exchange(cfg, {"id":ident}, probe=True).get("id") == ident


class Worker:
    def __init__(self, cfg):
        self.cfg = cfg
        self.result = None
        self.switch = None
        self.public = None
        self.next_lookup = 0
        self.local = None
        from leo_client.network_trial import Trial
        self.trial = Trial(CONFIG.parent / "pending-try.json", nm, self.probe)

    def probe(self, ident):
        return probe(self.cfg, ident)

    def step(self):
        ips = addresses(self.cfg["server"])
        if ips["netbird"] != self.cfg["robot"]:
            return
        if self.local != ips["local"]:
            self.local = ips["local"]
            self.public = None
            self.next_lookup = 0
        if self.switch and time.monotonic() >= self.switch["deadline"]:
            self.result = dict(id=self.switch["id"], status="rollback")
            self.switch = None
        if not self.switch and time.monotonic() >= self.next_lookup:
            try:
                self.public = public_ip()
            except Exception:
                self.public = None
            self.next_lookup = time.monotonic() + (120 if self.public else 25)
        snapshot = nm(dict(action="status"))
        report = self.trial.report(snapshot)
        reply = exchange(self.cfg, dict(**ips, public=self.public, snapshot=snapshot,
                                        result=self.result, trial=report))
        if report and reply.get("ack") == report["id"]:
            self.trial.clear()
        self.result = None
        if self.switch:
            uid = self.switch["uuid"]
            if any(p["connected"] and p["uuid"] == uid for p in snapshot.get("profiles", [])):
                # This exchange succeeded *after* activation on the requested profile.
                result = nm(dict(action="confirm", uuid=uid, checkpoint=self.switch["checkpoint"]))
                if result["ok"]:
                    self.result = dict(id=self.switch["id"], status="connected")
                    self.switch = None
                    self.next_lookup = 0
            return
        job = reply.get("job")
        if not job:
            return
        ident = job.pop("id")
        action = job.get("action")
        self.result = dict(id=ident, status="failed")
        if action == "try":
            self.trial.run(ident, job["uuid"], snapshot)
            self.next_lookup = 0
            self.result = None
            return
        if action not in ("scan", "add", "connect"):
            return
        start = time.monotonic()
        result = nm(job)
        if not result["ok"]:
            return
        if action == "connect":
            self.switch = dict(id=ident, uuid=job["uuid"], checkpoint=result["checkpoint"],
                               deadline=start+60)
            self.result = None
        else:
            self.result = dict(id=ident, status="scanning" if action=="scan" else "added")

    def run(self):
        while True:
            try:
                self.step()
            except Exception:
                # The robot session continues even during network or D-Bus outages.
                pass
            time.sleep(2.5)


def start():
    if CONFIG.is_file():
        try:
            cfg = json.loads(CONFIG.read_text())
            threading.Thread(target=Worker(cfg).run, name="connections", daemon=True).start()
        except (OSError, ValueError):
            return
