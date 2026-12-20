import logging
import math
import subprocess
import sys
import time
from unittest.mock import Mock

import pytest

from leo_client.hardware import steering as st
from leo_client.hardware import steering_adc as adc


@pytest.mark.parametrize("failure", ["hang", "startup", "exit", "invalid", "io"])
def test_worker_recovery(monkeypatch, tmp_path, failure):
    children = []
    code = """
import os, socket, sys, time
s = socket.socket(fileno=int(sys.argv[1]))
mode = sys.argv[2]
if mode == "startup":
    time.sleep(20)
s.send(b"ready")
while s.recv(1):
    if mode == "hang":
        time.sleep(20)
    if mode == "exit":
        os._exit(1)
    if mode == "io":
        s.send(b"error simulated bus failure")
        break
    s.send(b"0" if mode == "invalid" else b"0.976")
"""

    def spawn(fd, lock):
        assert all(p.poll() is not None for p in children)
        mode = failure if not children else "ok"
        p = subprocess.Popen([sys.executable, "-c", code, str(fd), mode], pass_fds=(fd,))
        children.append(p)
        return p

    monkeypatch.setattr(adc, "_spawn", spawn)
    monkeypatch.setattr(adc, "START_TIMEOUT", .6)
    monkeypatch.setattr(adc, "READ_TIMEOUT", .1)
    path = tmp_path / "steering.log"
    reader = adc.ADCReader(-1)
    monkeypatch.setattr(st.LOG, "level", logging.INFO)
    try:
        with st.steering_log(path):
            limit = time.monotonic() + 4
            while time.monotonic() < limit:
                if reader.voltage == .976:
                    break
                time.sleep(.005)
            else:
                pytest.fail("A0 did not recover")
            assert len(children) == 2
            assert children[0].poll() is not None
            assert reader.voltage == .976
    finally:
        reader.close()
    assert children[-1].poll() is not None
    assert "reader restart" in path.read_text()
    assert "reader ready" in path.read_text()


def test_never_duplicate_blocked_reader(monkeypatch):
    reader = adc.ADCReader(-1)
    reader.proc = Mock()
    reader.proc.poll.return_value = None
    reader.proc.wait.side_effect = subprocess.TimeoutExpired("adc", .15)
    spawn = Mock()
    monkeypatch.setattr(adc, "_spawn", spawn)
    reader.close()
    assert math.isnan(reader.voltage)
    spawn.assert_not_called()
