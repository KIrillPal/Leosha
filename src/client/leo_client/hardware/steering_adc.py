"""Supervised ADS1115 reader. Only the parent owns the motor outputs."""
from __future__ import annotations

import logging
import math
import socket
import subprocess
import sys
import time
from pathlib import Path

LOG = logging.getLogger("leo.client.steering")
ADC_HZ = 250
READ_TIMEOUT = .25
START_TIMEOUT = 5.


def _serve(sock):
    from adafruit_extended_bus import ExtendedI2C
    from adafruit_ads1x15.ads1115 import ADS1115
    from adafruit_ads1x15.ads1x15 import Mode
    from adafruit_ads1x15.analog_in import AnalogIn

    bus = ExtendedI2C(3)
    try:
        adc = ADS1115(bus, address=0x48)
        adc.gain, adc.data_rate, adc.mode = 1, ADC_HZ, Mode.CONTINUOUS
        channel = AnalogIn(adc, 0)
        _ = channel.voltage
        sock.send(b"ready")
        # No sample queue. Read only on demand after the PWM settling delay.
        while sock.recv(1):
            sock.send(repr(float(channel.voltage)).encode())
    finally:
        bus.deinit()


def _spawn(fd, lock_fd):
    # Keep the hardware lock even if a kernel I/O call outlives the parent.
    return subprocess.Popen([sys.executable, str(Path(__file__).resolve()), str(fd)],
                            pass_fds=(fd, lock_fd), stdin=subprocess.DEVNULL)


class ADCReader:
    def __init__(self, lock_fd):
        self.lock_fd = lock_fd
        self.proc = self.sock = None
        self.retry_at = self.deadline = 0.
        self.delay = .5
        self.invalid = 0

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None
        if self.proc is not None:
            if self.proc.poll() is None:
                self.proc.kill()
            try:
                self.proc.wait(timeout=.15)
            except subprocess.TimeoutExpired:
                LOG.error("A0 worker %d still in kernel I/O, waiting before replacement",
                          self.proc.pid)
                return
            self.proc = None

    def _open(self):
        self.sock, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
        with child:
            self.proc = _spawn(child.fileno(), self.lock_fd)
        self.sock.settimeout(.02)
        self.deadline = time.monotonic() + START_TIMEOUT
        self.invalid = 0

    def _recv(self):
        msg = self.sock.recv(512)
        if not msg or msg.startswith(b"error "):
            raise OSError(msg.decode(errors="replace") or "ADC reader exited")
        return msg

    def _restart(self, reason):
        LOG.error("A0 reader restart in %.1f s (I2C-3, 0x48): %s", self.delay, reason)
        self.close()
        self.retry_at = time.monotonic() + self.delay
        self.delay = min(5., self.delay * 2)

    @property
    def voltage(self):
        if self.sock is None and (time.monotonic() < self.retry_at or
                                  (self.proc is not None and self.proc.poll() is None)):
            return math.nan
        try:
            if self.sock is None:
                self._open()
            if self.deadline:
                try:
                    msg = self._recv()
                except socket.timeout:
                    if time.monotonic() < self.deadline:
                        return math.nan
                    raise TimeoutError("ADC startup timed out")
                if msg != b"ready":
                    raise OSError("Invalid ADC startup response")
                self.deadline = 0.
                self.sock.settimeout(READ_TIMEOUT)
                LOG.info("A0 reader ready, pid=%d", self.proc.pid)
            self.sock.send(b"r")
            value = float(self._recv())
            if .1 <= value <= 3.2:
                self.invalid = 0
                self.delay = .5
            else:
                self.invalid += 1
                if self.invalid >= 16:
                    self._restart(f"16 invalid samples, last={value!r} V")
            return value
        except (OSError, ValueError) as exc:
            self._restart(repr(exc))
            return math.nan


if __name__ == "__main__":
    with socket.socket(fileno=int(sys.argv[1])) as channel_socket:
        try:
            _serve(channel_socket)
        except Exception as exc:
            try:
                channel_socket.send(("error " + repr(exc)).encode()[:500])
            except OSError:
                pass
