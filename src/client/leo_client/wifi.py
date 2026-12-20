"""Sample Wi-Fi independently of the client control and camera threads."""
from pathlib import Path
import re
import shutil
import subprocess
import time


def parse_signal(text):
    # On rtw_8822bu the per-station signal can read -256 or refer to a
    # different antenna chain. Prefer the AP beacon average when available.
    for field in ("beacon signal avg", "signal avg", "signal"):
        match = re.search(r"^\s*" + field + r":\s*(-?\d+)\b", text, re.MULTILINE)
        if match and -127 <= int(match[1]) < 0:
            return int(match[1])
    return None


def read_signal():
    iw = shutil.which("iw") or "/usr/sbin/iw"
    interfaces = sorted(Path("/sys/class/net").glob("wl*"),
                        key=lambda dev: (dev.name != "wlan1", dev.name))
    for dev in interfaces:
        try:
            if (dev / "carrier").read_text().strip() != "1":
                continue
            result = subprocess.run([iw, "dev", dev.name, "station", "dump"],
                                    text=True, timeout=.45, check=True,
                                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                    env={"LC_ALL": "C"})
            value = parse_signal(result.stdout)
            if value is not None:
                return value
        except (OSError, subprocess.SubprocessError, UnicodeError):
            continue
    return None


class WifiSignal:
    def __init__(self):
        self._sample = (0., None)

    def poll(self, stop):
        while not stop.is_set():
            self._sample = (time.monotonic(), read_signal())
            stop.wait(1.)

    def latest(self):
        stamp, value = self._sample
        return value if time.monotonic()-stamp < 2.5 else None
