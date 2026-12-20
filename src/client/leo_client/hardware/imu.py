"""Yahboom YB-MRA02 USB stream. The device is read-only, rates are host-side."""
from collections import deque
import logging
import math
import os
import struct
import threading
import time

LOG = logging.getLogger("leo.client.imu")
SYNC = b"\x7e\x23"
DEFAULT_PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"


def frames(buf, errors):
    while len(buf) >= 3:
        i = buf.find(SYNC)
        if i < 0:
            del buf[:len(buf) - int(buf[-1] == 0x7e)]
            return
        del buf[:i]
        if len(buf) < 3:
            return
        n = buf[2]
        if not 5 <= n <= 80:
            errors["length"] += 1
            del buf[0]
            continue
        if len(buf) < n:
            return
        if sum(buf[:n-1]) % 256 != buf[n-1]:
            errors["checksum"] += 1
            del buf[0]
            continue
        mid, payload = buf[3], bytes(buf[4:n-1])
        del buf[:n]
        yield mid, payload


def mean(vectors):
    return [sum(col)/len(col) for col in zip(*vectors)]


def normalize(q):
    length = math.hypot(*q)
    if not 0.90 <= length <= 1.10:
        raise ValueError("Invalid quaternion norm")
    return [v/length for v in q]


def average_q(qs):
    # Antipodal quaternions represent the same pose.
    ref = qs[-1]
    aligned = [q if sum(x*y for x,y in zip(q,ref)) >= 0 else [-x for x in q] for q in qs]
    avg = mean(aligned)
    return normalize(avg) if math.hypot(*avg) >= .9 else ref


def relative(ref, q):
    a,b,c,d = ref
    w,x,y,z = q
    return normalize([a*w+b*x+c*y+d*z, a*x-b*w-c*z+d*y,
                      a*y+b*z-c*w-d*x, a*z-b*y+c*x-d*w])


def euler(q):
    w,x,y,z = q
    return [math.degrees(v) for v in (
        math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
        math.asin(max(-1., min(1., 2*(w*y-z*x)))),
        math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))]


class Stream:
    def __init__(self):
        self.errors = dict(length=0, checksum=0, invalid=0)
        self.buf = bytearray()
        self.pending = None
        self.temp = None
        self.raw = deque(maxlen=400)
        self.window = deque(maxlen=200)
        self.settings = None
        self.latest = None
        self.next_at = 0.
        self.count = 0
        self.last = None

    def feed(self, chunk, now, cfg):
        self.buf.extend(chunk)
        for mid,p in frames(self.buf, self.errors):
            try:
                if mid == 0x04:
                    self.pending = None
                    ax,ay,az,gx,gy,gz = struct.unpack_from("<6h", p)
                    acc = [v / 2048 for v in (ax,ay,az)]
                    gyro = [v / 16.384 for v in (gx,gy,gz)]
                    if not .02 <= math.hypot(*acc) <= 16 or max(map(abs,gyro)) >= 1999:
                        raise ValueError("Invalid or saturated sensor vector")
                    self.pending = (now, acc, gyro)
                elif mid == 0x16:
                    pending, self.pending = self.pending, None
                    q = normalize(struct.unpack_from("<4f", p))
                    if pending and now - pending[0] <= .15:
                        self.accept(now, pending[1], pending[2], q, cfg)
                elif mid == 0x32:
                    temp = struct.unpack_from("<f", p, 4)[0]
                    self.temp = temp if -40 <= temp <= 85 else None
            except (ValueError, struct.error):
                self.errors["invalid"] += 1
                self.pending = None

    def accept(self, now, acc, gyro, q, cfg):
        if self.last is not None and now - self.last > .25:
            self.raw.clear()
            self.window.clear()
            self.next_at = 0.
        self.last = now
        self.raw.append((now, acc, gyro, q))
        while self.raw[0][0] < now - 2.2:
            self.raw.popleft()
        if self.settings != cfg:
            self.settings = cfg.copy()
            self.window = deque(maxlen=cfg["window"])
            self.next_at = 0.
        if now < self.next_at - .004:
            return
        period = 1. / cfg["sample_hz"]
        self.next_at = max(self.next_at + period, now + .5*period) if self.next_at else now + period
        self.window.append((acc, gyro, q))
        aa, gg, qq = zip(*self.window)
        avg = average_q(qq)
        pose = relative(cfg["reference"], avg)
        elapsed = now-self.raw[0][0]
        self.count += 1
        self.latest = dict(
            id=self.count, valid=True, sample_hz=cfg["sample_hz"], window=cfg["window"],
            samples=len(self.window), raw_hz=round((len(self.raw)-1)/elapsed,1) if elapsed else 0,
            acceleration=[x*cfg["accel_scale"] for x in mean(aa)],
            gyro=[x-b for x,b in zip(mean(gg), cfg["gyro_bias"])],
            quaternion=pose, angles=euler(pose), temperature=self.temp,
            calibration=self.stationary(), errors=self.errors.copy())

    def stationary(self):
        # Use the raw stream so a long display window cannot conceal motion.
        if len(self.raw) < 20 or self.raw[-1][0] - self.raw[0][0] < 2:
            return None
        _, aa, gg, qq = zip(*self.raw)
        a, g = mean(aa), mean(gg)
        norm = math.hypot(*a)
        if not .90 <= norm <= 1.1 or math.hypot(*g) > 5:
            return None
        if any(math.dist(v,a) > .06 for v in aa) or any(math.dist(v,g) > 2.0 for v in gg):
            return None
        ref = average_q(qq)
        if any(abs(sum(x*y for x,y in zip(v,ref))) < .99985 for v in qq):
            return None
        return dict(reference=ref, gyro_bias=g, accel_scale=1/norm)


class Imu:
    def __init__(self, cfg):
        self.cfg = cfg.copy()
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.read, name="imu", daemon=True)
        self.stream = Stream()
        self.error = "Waiting for USB data"

    def start(self):
        self.worker.start()

    def close(self):
        self.stop.set()
        if self.worker.ident is not None:
            self.worker.join(timeout=1)

    def configure(self, settings):
        if settings and any(self.cfg.get(k) != v for k,v in settings.items()):
            # Never change serial device or baud from a command packet.
            self.cfg = dict(self.cfg, **{k: settings[k] for k in
                ("sample_hz","window","gyro_bias","reference","accel_scale")})

    def snapshot(self):
        stream = self.stream
        if not self.error and stream.latest and time.monotonic() - stream.last < .3:
            return stream.latest
        return dict(valid=False, error=self.error or "No fresh valid IMU frames",
                    errors=stream.errors.copy())

    def read(self):
        import serial
        while not self.stop.is_set():
            try:
                with serial.Serial(self.cfg["port"], self.cfg["baudrate"], timeout=.1, exclusive=True) as dev:
                    stream = self.stream = Stream()
                    self.error = ""
                    opened = time.monotonic()
                    while not self.stop.is_set():
                        chunk = dev.read(1)
                        if chunk:
                            stream.feed(chunk + dev.read(dev.in_waiting), time.monotonic(), self.cfg)
                        if time.monotonic() - (stream.last or opened) > 3:
                            raise OSError("No valid IMU frames")
            except (OSError, ValueError, serial.SerialException) as exc:
                reason = "IMU USB port not found" if not os.path.exists(self.cfg["port"]) else str(exc)
                if self.error != reason:
                    LOG.warning("IMU: %s", reason)
                self.error = reason
                self.stop.wait(2)
