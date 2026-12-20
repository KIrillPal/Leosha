"""Local NetworkManager adapter. Read status as KIR, privileged mutations via stdin only."""
import json
import re
import sys
import time
import uuid

NM = "org.freedesktop.NetworkManager"
BASE = "/org/freedesktop/NetworkManager"
WIFI = "802-11-wireless"
FRESH = 45


def compatible(key, prop):
    flags = int(prop["RsnFlags"]) | int(prop["WpaFlags"])
    if key == "open":
        return not int(prop["Flags"]) & 1 and not flags
    return bool(flags & {"wpa-psk": 0x100, "wpa-eap": 0x200,
                         "sae": 0x400, "owe": 0x800}.get(key, 0))


def profile(ssid, key, password):
    if not isinstance(ssid, str) or not 1 <= len(ssid.encode()) <= 32 or "\0" in ssid:
        raise ValueError("Invalid SSID")
    if key not in ("open", "wpa-psk", "sae") or not isinstance(password, str):
        raise ValueError("Invalid security")
    if key == "open":
        if password:
            raise ValueError("Unexpected password")
    elif not 8 <= len(password.encode()) <= 63 or "\0" in password:
        raise ValueError("Use 8 to 63 bytes")
    return {"connection": {"type": WIFI, "id": ssid, "uuid": str(uuid.uuid4()),
                           "autoconnect": False},
            WIFI: {"ssid": ssid.encode(), "mode": "infrastructure"},
            **({} if key == "open" else {WIFI + "-security": {"key-mgmt": key, "psk": password}})}


class Manager:
    def __init__(self):
        import dbus
        self.dbus = dbus
        self.bus = dbus.SystemBus()
        self.manager = self.iface(BASE, "")
        self.settings = self.iface(BASE+"/Settings", ".Settings")

    def iface(self, path, suffix):
        obj = self.bus.get_object(NM, path, introspect=False)
        return self.dbus.Interface(obj, NM+suffix)

    def props(self, path, suffix):
        obj = self.bus.get_object(NM, path, introspect=False)
        return obj.GetAll(NM+suffix, dbus_interface="org.freedesktop.DBus.Properties")

    def profiles(self):
        for path in self.settings.ListConnections():
            data = self.iface(path, ".Settings.Connection").GetSettings()
            if WIFI in data and data["connection"]["type"] == WIFI:
                yield path, data

    def device(self):
        devices = []
        for path in self.manager.GetDevices():
            dev = self.props(path, ".Device")
            if dev["DeviceType"] == 2 and dev["Managed"]:
                devices.append((dev["State"] == 100, dev["Interface"] == "wlan1", path, dev))
        if not devices:
            raise ValueError("No Wi-Fi adapter")
        return max(devices)[2:]

    def snapshot(self):
        try:
            path, dev = self.device()
        except ValueError:
            path, dev = None, {}
        now = time.clock_gettime(time.CLOCK_BOOTTIME)
        aps, active, last = [], "", -1
        if path:
            wifi = self.props(path, ".Device.Wireless")
            last = int(wifi["LastScan"]) / 1000
            if dev["State"] == 100:
                active = self.props(dev["ActiveConnection"], ".Connection.Active")["Uuid"]
            for ap in wifi["AccessPoints"]:
                try:
                    p = self.props(ap, ".AccessPoint")
                except self.dbus.DBusException:
                    continue
                seen = int(p["LastSeen"])
                if seen >= 0 and 0 <= now-seen <= FRESH:
                    aps.append((ap, p, seen))
        rows = []
        self.targets = {}
        for profile_path, data in self.profiles():
            settings, wlan = data["connection"], data[WIFI]
            if wlan.get("mode", "infrastructure") != "infrastructure":
                continue
            uid = str(settings["uuid"])
            key = str(data.get(WIFI+"-security", {}).get("key-mgmt", "open"))
            ssid = bytes(wlan.get("ssid", b""))
            matches = [(p["Strength"], ap, seen) for ap, p, seen in aps
                       if bytes(p["Ssid"]) == ssid and compatible(key, p)
                       and (not settings.get("interface-name") or
                            settings.get("interface-name") == dev.get("Interface"))
                       and (not wlan.get("bssid") or bytes(wlan["bssid"]).hex() ==
                            str(p["HwAddress"]).replace(":", "").lower())]
            strength, ap, seen = max(matches, default=(None, None, None))
            if ap and uid != active:
                self.targets[uid] = (profile_path, path, ap)
            rows.append(dict(uuid=uid, name=str(settings["id"]), ssid=ssid.decode(errors="replace"),
                             security=key, connected=uid == active, strength=strength,
                             seen_age=round(now-seen, 1) if seen is not None else None))
        return dict(profiles=rows, adapter=dev.get("Interface"),
                    scan_age=round(now-last, 1) if last >= 0 else None)

    def run(self, cmd):
        action = cmd["action"]
        if action == "status":
            return self.snapshot()
        if action == "scan":
            path, _ = self.device()
            self.iface(path, ".Device.Wireless").RequestScan(self.dbus.Dictionary({},signature="sv"))
            return {}
        if action == "add":
            item = profile(cmd["ssid"], cmd["security"], cmd["password"])
            if any(bytes(data[WIFI].get("ssid", b"")) == item[WIFI]["ssid"]
                   for _, data in self.profiles()):
                raise ValueError("Already saved")
            item[WIFI]["ssid"] = self.dbus.ByteArray(item[WIFI]["ssid"])
            self.settings.AddConnection(self.dbus.Dictionary(
                {k: self.dbus.Dictionary(v, signature="sv") for k,v in item.items()},
                signature="sa{sv}"))
            return {}
        if action == "trial_state":
            path = self.manager.GetDeviceByIpIface(cmd["adapter"])
            dev = self.props(path, ".Device")
            uid = ""
            if dev["DeviceType"] == 2 and dev["State"] == 100:
                uid = str(self.props(dev["ActiveConnection"], ".Connection.Active")["Uuid"])
            return dict(uuid=uid)
        if action == "return":
            # Use only a saved profile on the original adapter after a failed rollback.
            path = self.manager.GetDeviceByIpIface(cmd["adapter"])
            dev = self.props(path, ".Device")
            if dev["DeviceType"] != 2:
                raise ValueError("Not a Wi-Fi adapter")
            if dev["State"] == 100:
                current = str(self.props(dev["ActiveConnection"], ".Connection.Active")["Uuid"])
                if current != cmd["uuid"]:
                    return {}
            prior = next(p for p, d in self.profiles() if d["connection"]["uuid"] == cmd["previous"])
            self.manager.ActivateConnection(prior, path, self.dbus.ObjectPath("/"))
            return {}
        if action in ("connect", "try", "recover"):
            state = self.snapshot()
            target = self.targets.get(cmd["uuid"])
            if not target:
                raise ValueError("Network not confirmed")
            if action == "recover":
                # The independent recovery loop owns the deadline. A checkpoint
                # here would undo a working connection after the minute expires.
                active = next((p["uuid"] for p in state["profiles"] if p["connected"]), None)
                if state["adapter"] != cmd["adapter"] or active != cmd["current"]:
                    raise ValueError("Wi-Fi state changed")
                self.manager.ActivateConnection(*target)
                return {}
            trial = action == "try"
            if trial:
                if not any(row["connected"] and row["uuid"] == cmd["previous"]
                           for row in state["profiles"]) or state["adapter"] != cmd["adapter"]:
                    raise ValueError("Original network changed")
            # NetworkManager itself rolls back, even if the agent or tunnel disappears.
            started = time.monotonic()
            checkpoint = self.manager.CheckpointCreate(
                self.dbus.Array([target[1]],signature="o"), self.dbus.UInt32(40 if trial else 60),
                self.dbus.UInt32(0))
            try:
                self.manager.ActivateConnection(*target)
            except Exception:
                self.manager.CheckpointRollback(checkpoint)
                raise
            return dict(checkpoint=str(checkpoint), started=started)
        if action == "confirm":
            checkpoint = cmd["checkpoint"]
            if not re.fullmatch(BASE+r"/Checkpoint/[0-9]+", checkpoint):
                raise ValueError("Bad checkpoint")
            if not any(r["connected"] and r["uuid"]==cmd["uuid"] for r in self.snapshot()["profiles"]):
                raise ValueError("Wrong network")
            self.manager.CheckpointDestroy(self.dbus.ObjectPath(checkpoint))
            return {}
        raise ValueError("Unknown request")


if __name__ == "__main__":
    try:
        result = Manager().run(json.loads(sys.stdin.buffer.read(4096)))
        print(json.dumps({"ok": True, **result}))
    except Exception:
        # Never pass D-Bus messages or user-supplied secrets to the web UI or logs.
        print(json.dumps({"ok": False}))
