"""A bounded Wi-Fi test. The timer belongs to NetworkManager on the Pi."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
import subprocess
import time

SITES = ("google.com", "ya.ru")
WINDOW = 30


def website(host, adapter):
    # No proxy, redirects, custom curl config or insecure TLS. A checked HTTPS
    # redirect from the requested origin is already evidence of reachability.
    if host not in SITES:
        raise ValueError("Unexpected site")
    code = subprocess.check_output(
        ["/usr/bin/curl", "-q", "-4", "--silent", "--noproxy", "*",
         "--interface", adapter, "--max-time", "2", "--output", "/dev/null",
         "--write-out", "%{http_code}", "https://"+host+"/"],
        timeout=2.5, stderr=subprocess.DEVNULL)
    return 200 <= int(code) < 400


def default_wifi(adapter):
    # A working tunnel over Ethernet or another uplink is not a Wi-Fi success.
    routes = json.loads(subprocess.check_output(
        ["/usr/sbin/ip","-j","-4","route","show","default"],
        timeout=1, stderr=subprocess.DEVNULL))
    return bool(routes) and all(route.get("dev") == adapter for route in routes)


class Trial:
    def __init__(self, path, nm, probe):
        self.path, self.nm, self.probe = path, nm, probe
        try:
            self.data = json.loads(path.read_text())
        except (OSError, ValueError):
            self.data = None
        if self.data and self.data["status"] == "testing":
            self.data["status"] = "interrupted"

    def save(self):
        tmp = self.path.with_suffix(".tmp")
        with tmp.open("w") as stream:
            os.fchmod(stream.fileno(), 0o600)
            json.dump(self.data, stream)
            stream.flush()
            os.fsync(stream.fileno())
        tmp.replace(self.path)

    def clear(self):
        self.path.unlink(missing_ok=True)
        self.data = None

    def report(self, snapshot):
        if not self.data:
            return None
        if any(p["connected"] and p["uuid"] == self.data["previous"]
               for p in snapshot.get("profiles", [])):
            self.data["restored"] = True
        return dict(self.data)

    def current(self):
        try:
            return self.nm(dict(action="trial_state", adapter=self.data["adapter"])).get("uuid")
        except Exception:
            return None

    def run(self, ident, uid, snapshot):
        profiles = snapshot.get("profiles", [])
        prior = next((p for p in profiles if p["connected"]), None)
        target = next((p for p in profiles if p["uuid"] == uid and not p["connected"]), None)
        if not prior or not target or self.data:
            raise ValueError("No previous network or unacknowledged result")
        self.data = dict(id=ident, uuid=uid, previous=prior["uuid"], adapter=snapshot["adapter"],
                         ssid=target["ssid"], original=prior["ssid"], started=int(time.time()),
                         status="testing", joined=False, restored=False,
                         checks={name:None for name in ("server", *SITES)})
        self.save()
        start = time.monotonic()
        try:
            reply = self.nm(dict(action="try", uuid=uid, previous=prior["uuid"],
                                 adapter=snapshot["adapter"]))
            if not reply["ok"]:
                self.data["status"] = "rejected"
                self.save()
                return
            start = reply["started"]
            self.measure(start)
            self.data["status"] = "complete"
        except Exception:
            self.data["status"] = "interrupted"
        # The checkpoint is deliberately never confirmed, even on a successful probe.
        time.sleep(max(0, start+WINDOW-time.monotonic()))
        self.restore()
        self.save()

    def measure(self, start):
        deadline = start+WINDOW
        data = self.data
        checks = data["checks"]
        def timed(fn, *args):
            if time.monotonic() < deadline and fn(*args):
                at = time.monotonic()
                if at < deadline and self.current() == data["uuid"]:
                    return round(at-start, 2)
            return None

        with ThreadPoolExecutor(max_workers=3) as pool:
            while time.monotonic() < deadline:
                if self.current() == data["uuid"] and time.monotonic() < deadline:
                    if not data["joined"]:
                        data["joined"] = True
                        self.save()
                    tests = {}
                    for host in SITES:
                        if checks[host] is None:
                            tests[host] = pool.submit(timed, website, host, data["adapter"])
                    if checks["server"] is None:
                        try:
                            if default_wifi(data["adapter"]):
                                tests["server"] = pool.submit(timed, self.probe, data["id"])
                        except (OSError, ValueError, subprocess.SubprocessError):
                            pass
                    if not tests and all(v is not None for v in checks.values()):
                        break
                    changed = False
                    for name, future in tests.items():
                        try:
                            elapsed = future.result(timeout=3)
                        except Exception:
                            continue
                        if elapsed is not None:
                            checks[name] = elapsed
                            changed = True
                    if changed:
                        self.save()
                time.sleep(min(.45, max(0, deadline-time.monotonic())))

    def restore(self):
        # Wait for the autonomous rollback. Retry the saved profile once if
        # activation did not return after a driver reset.
        start = time.monotonic()
        retried = False
        while time.monotonic() - start < 25:
            if self.current() == self.data["previous"]:
                self.data["restored"] = True
                return
            if not retried and time.monotonic() - start >= 10:
                retried = True
                try:
                    self.nm(dict(action="return", adapter=self.data["adapter"],
                                 previous=self.data["previous"], uuid=self.data["uuid"]))
                except Exception:
                    pass
            time.sleep(.6)
