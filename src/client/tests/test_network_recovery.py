from unittest.mock import Mock, patch

import pytest

from leo_client import connections, network_recovery as recovery
from leo_client.network_manager import Manager


def snapshot(current, *available):
    rows = [dict(uuid=uid, strength=90-i, seen_age=3, connected=uid == current)
            for i, uid in enumerate(available)]
    return dict(adapter="wlan1", profiles=rows, scan_age=0)


class Simulation:
    def __init__(self):
        self.loop = recovery.Recovery()
        self.requests = []

    def step(self, t, current="A", available="ABC", good=False):
        def run(command):
            self.requests.append((t, command["uuid"]))
            return {"ok": True}
        return self.loop.observe(t, good, snapshot(current, *available), run)


def test_manual_switches_do_not_pause_or_restart_the_outage():
    s = Simulation()
    for t in range(13):
        s.step(t, good=True)
    assert s.loop.online
    s.step(13, "B")
    s.step(44, "C")
    s.step(190, "B", good=True)
    s.step(192, "B")
    assert not s.requests
    s.step(193, "B")
    s.step(221, "C")
    s.step(252, "B")
    assert s.requests == [(193, "A")]
    s.step(253, "B")
    assert s.requests == [(193, "A"), (253, "C")]


def test_rounds_survive_failed_association_and_automatic_fallback():
    s = Simulation()
    for t in range(421):
        s.step(t)
    assert s.requests == [(180, "B"), (240, "C"), (300, "B"), (360, "C"), (420, "B")]


def test_revisit_original_and_resume_after_a_new_loss():
    s = Simulation()
    s.step(0)
    s.step(180)
    s.step(240, "B")
    s.step(300, "C")
    assert s.requests == [(180, "B"), (240, "C"), (300, "A")]
    for t in range(356, 367):
        s.step(t, good=True)
    assert not s.loop.online  # exactly ten seconds
    assert s.step(367, good=True) == "Connected"
    assert s.loop.lost is None
    s.step(500, good=True)
    s.step(501)
    s.step(680)
    assert len(s.requests) == 3
    s.step(681)
    assert s.requests[-1] == (681, "B")


def test_stability_is_continuous_on_one_profile():
    s = Simulation()
    s.step(0)
    for t in range(172, 182):
        s.step(t, good=True)
    for t in range(182, 190):
        s.step(t, "B", good=True)
    assert not s.loop.online
    s.step(195, "B", good=True)
    assert not s.loop.online
    s.step(196, "B")
    assert s.requests == [(196, "A")]
    for t in range(197, 209):
        s.step(t, "A", good=True)
    assert s.loop.online


def test_usb_loss_stale_aps_and_return_without_current_profile():
    loop = recovery.Recovery()
    run = Mock(return_value={"ok": True})
    for t in (0, 180, 240):
        loop.observe(t, False, {}, run)
    run.assert_not_called()
    state = snapshot(None, "A", "B")
    state["scan_age"] = None
    state["profiles"][0]["seen_age"] = 46
    state["profiles"][1]["strength"] = None
    for t in range(241, 262):
        loop.observe(t, False, state, run)
    assert [c.args[0]["action"] for c in run.call_args_list] == ["scan", "scan"]
    loop.observe(262, False, snapshot(None, "B"), run)
    run.assert_called_with(dict(action="recover", adapter="wlan1", current=None, uuid="B"))


def test_rejected_activation_does_not_block_next_network():
    loop = recovery.Recovery()
    run = Mock(side_effect=[{}, {"ok": True}])
    for t in (0, 180, 182):
        loop.observe(t, False, snapshot("A", "A", "B", "C"), run)
    assert [c.args[0]["uuid"] for c in run.call_args_list] == ["B", "C"]


def test_helper_rechecks_profile_and_does_not_create_rollback():
    helper = Mock(targets={"B": ("profile", "dev", "ap")})
    helper.snapshot.return_value = snapshot("A", "A", "B")
    command = dict(action="recover", adapter="wlan1", current="A", uuid="B")
    for change in (dict(current="C"), dict(uuid="C"), dict(adapter="eth0")):
        with pytest.raises(ValueError):
            Manager.run(helper, {**command, **change})
    helper.manager.ActivateConnection.assert_not_called()
    assert Manager.run(helper, command) == {}
    helper.manager.ActivateConnection.assert_called_once_with("profile", "dev", "ap")
    helper.manager.CheckpointCreate.assert_not_called()


def test_pairing_failure_never_rotates():
    loop = recovery.Recovery()
    with patch.object(recovery, "CONFIG") as cfg, patch.object(recovery, "manager") as run:
        cfg.read_text.return_value = "{}"
        assert loop.tick() == "Waiting for Leo pairing"
        cfg.read_text.return_value = '{"server":"s","port":1,"robot":"r","token":"t"}'
        with patch.object(recovery, "probe", side_effect=PermissionError):
            assert loop.tick() == "Leo rejected pairing"
        run.assert_not_called()


def test_read_only_probe_requires_netbird_and_fresh_reply():
    cfg = dict(server="s", robot="r")
    with patch.object(connections, "addresses") as ips, patch.object(connections, "exchange") as send:
        ips.return_value = {"netbird": "wrong"}
        assert not connections.probe(cfg, "id")
        send.assert_not_called()
        ips.return_value = {"netbird": "r"}
        send.return_value = {"id": "stale"}
        assert not connections.probe(cfg, "id")
        send.return_value = {"id": "id"}
        assert connections.probe(cfg, "id")
        send.assert_called_with(cfg, {"id": "id"}, probe=True)
