import json
from types import SimpleNamespace
import pytest

from leo_client import connections as worker
from leo_client.network_manager import Manager, compatible, profile, WIFI
from leo_server.nodes.web_ui.app import create_app, UiState
from leo_server.nodes.web_ui.connections import install, Connections

HOST = "100.98.1.1:8080"
ROBOT, OP = "100.98.1.2", "100.98.1.3"
URL = "/api/connections"
BASE = "http://"+HOST
AUTH = {"Origin":BASE, "X-Leo-Connections":"1"}


def sample(age=10):
    return dict(local=["10.0.0.3","10.0.0.4"], public="203.0.113.1", netbird=ROBOT,
                snapshot=dict(ok=True, adapter="wlan1", scan_age=age, profiles=[
                    dict(name="home",ssid="home",uuid="A",connected=True,seen_age=age),
                    dict(name="work",ssid="lab",uuid="B",connected=False,seen_age=age)]))


@pytest.fixture
def setup(tmp_path):
    (tmp_path/"connections-access.json").write_text(json.dumps(
        dict(operator=OP,robot=ROBOT,host=HOST,token="test-only")))
    state = UiState(["pause"],ROBOT)
    state.note_reply(.1,{})
    app = create_app(state, lambda *args:None)
    cal = SimpleNamespace(busy=lambda:False)
    broker = install(app,tmp_path,state,cal)
    app.testing=True
    c=app.test_client()
    def call(data=None, headers=AUTH):
        return c.open(URL, method="POST" if data else "GET", base_url=BASE,
                      json=data, headers=headers,environ_base={"REMOTE_ADDR":OP})
    return broker, state, c, call


def test_access_and_last_known(setup,tmp_path):
    b,state,c,call=setup
    assert c.get("/connections").status_code==200
    assert c.get(URL).status_code==403
    assert c.post(URL+"/robot",json=sample()).status_code==403
    assert c.post(URL+"/robot",json=sample(),headers={"X-Leo-Agent":"test-only"},
                  environ_base={"REMOTE_ADDR":ROBOT}).status_code==200
    assert call({"action":"scan"},{}).status_code==403
    assert call({"action":"scan"},dict(AUTH,Origin="http://other")).status_code==403
    assert call().json["profiles"][1]["available"]
    b.last-=12
    assert not call().json["profiles"][1]["available"]
    assert not call().json["allowed"]
    restored=Connections(tmp_path,state,b.calibration)
    assert restored.addresses["local"]["values"]==sample()["local"]
    assert not restored.view()["allowed"]


def test_confirm_filters_and_one_shot(setup):
    b,state,c,call=setup
    connect=dict(action="connect",uuid="B")
    b.report(sample(80))
    assert call(connect).status_code==409
    b.report(sample())
    assert call(dict(action="connect",uuid="A")).status_code==409
    state.note_mode("teleoperation")
    assert call(connect).status_code==409
    state.note_mode("pause")
    assert call(connect).status_code==200
    assert call(connect).status_code==409
    assert c.post("/api/mode",json=dict(mode="teleoperation")).status_code==409
    job=b.report(sample())["job"]
    assert job["uuid"]=="B"
    assert not b.report(sample())
    b.report(dict(sample(),result=dict(id=job["id"],status="connected")))
    assert call().json["status"]=="connected"


def test_add_secret_never_echoed_or_saved(setup,tmp_path):
    b,_,_,call=setup
    b.report(sample())
    req=dict(action="add",ssid="guest",security="wpa-psk",password="test-only-secret")
    assert call(dict(req,password="x")).status_code==409
    assert call(dict(req,ssid="lab")).status_code==409
    res=call(req)
    assert res.status_code==200 and req["password"].encode() not in res.data
    assert all(req["password"] not in p.read_text() for p in tmp_path.iterdir())
    assert b.report(sample())["job"]["password"]==req["password"]
    assert not b.pending and not b.report(sample())
    assert req["password"].encode() not in call().data


def test_nm_credentials_and_security():
    props=dict(Flags=1,RsnFlags=0x100,WpaFlags=0)
    assert compatible("wpa-psk",props) and not compatible("open",props)
    assert not compatible("wpa-psk",dict(props,RsnFlags=0,Flags=0))
    data=profile("New wifi","wpa-psk","test-only-secret")
    assert not data["connection"]["autoconnect"]
    assert data[WIFI]["ssid"]==b"New wifi"
    assert WIFI+"-security" not in profile("Open","open","")
    with pytest.raises(ValueError):
        profile("New","wpa-psk","short")


def test_checkpoint_rollback_on_failed_activation():
    calls=[]
    def activate(*args):
        raise RuntimeError("Could not activate")
    manager=Manager.__new__(Manager)
    manager.dbus=SimpleNamespace(UInt32=int,Array=lambda v,signature:v)
    manager.snapshot=lambda: {}
    manager.targets={"B":("profile","device","ap")}
    manager.manager=SimpleNamespace(CheckpointCreate=lambda *args: calls.append(args) or "cp",
                                    CheckpointRollback=calls.append,ActivateConnection=activate)
    with pytest.raises(ValueError):
        manager.run(dict(action="connect",uuid="missing"))
    assert not calls
    with pytest.raises(RuntimeError):
        manager.run(dict(action="connect",uuid="B"))
    assert calls==[(["device"],60,0),"cp"]


def test_switch_requires_new_profile_and_netbird_reply(monkeypatch):
    agent=worker.Worker(dict(server=HOST,robot=ROBOT))
    agent.switch=dict(uuid="B",checkpoint="cp",deadline=10**14,id="job")
    calls=[]
    snap=sample()["snapshot"]
    monkeypatch.setattr(worker,"addresses",lambda _:dict(local=[],netbird=ROBOT))
    monkeypatch.setattr(worker,"nm",lambda cmd: snap if cmd["action"]=="status"
                        else calls.append(cmd["action"]) or {"ok":True})
    monkeypatch.setattr(worker,"exchange",lambda *_:{})
    agent.step()
    assert not calls
    snap["profiles"][1]["connected"]=True
    def lost(*_):
        raise OSError()
    monkeypatch.setattr(worker,"exchange",lost)
    with pytest.raises(OSError):
        agent.step()
    assert not calls
    monkeypatch.setattr(worker,"exchange",lambda *_:{})
    agent.step()
    assert calls==["confirm"] and agent.result["status"]=="connected"

def test_try_authorization_state_and_durable_result(setup,tmp_path):
    b,state,c,call=setup
    cmd=dict(action="try",uuid="B")
    b.report(sample(80))
    assert call(cmd).status_code==409
    no_previous=sample()
    no_previous["snapshot"]["profiles"][0]["connected"]=False
    b.report(no_previous)
    assert call(cmd).status_code==409
    b.report(sample())
    assert call(cmd).json["testing"]
    assert c.post("/api/mode",json=dict(mode="teleoperation")).status_code==409
    assert c.post("/api/connections/probe",json={"id":"abc"}).status_code==403
    response=c.post("/api/connections/probe",json={"id":"abc"},
                    headers={"X-Leo-Agent":"test-only"},environ_base={"REMOTE_ADDR":ROBOT})
    assert response.json=={"id":"abc"} and b.pending
    job=b.report(sample())["job"]
    assert call().json["elapsed"] is not None
    b.last-=20
    assert not call().json["healthy"] and call().json["testing"]
    result=dict(id=job["id"],restored=True,checks={"server":5.2})
    for i in range(2):
        assert b.report(dict(sample(),trial=result))["ack"]==job["id"]
    assert not call().json["busy"]
    assert Connections(tmp_path,state,b.calibration).view()["last_try"]==result


def test_try_checkpoint_and_original_guard():
    calls=[]
    manager=Manager.__new__(Manager)
    manager.dbus=SimpleNamespace(UInt32=int,Array=lambda v,signature:v)
    manager.snapshot=lambda: sample()["snapshot"]
    manager.targets={"B":("profile","device","ap")}
    manager.manager=SimpleNamespace(CheckpointCreate=lambda *args: calls.append(args) or "cp",
                                    ActivateConnection=lambda *args:calls.append(args))
    cmd=dict(action="try",uuid="B",previous="A",adapter="wlan1")
    with pytest.raises(ValueError):
        manager.run(dict(cmd,previous="other"))
    assert not calls
    assert manager.run(cmd)["checkpoint"]=="cp"
    assert calls==[(["device"],40,0),("profile","device","ap")]


@pytest.mark.parametrize("joined,server,web",[
    (True,True,{"google.com","ya.ru"}),
    (True,False,{"ya.ru"}),
    (True,True,set()),
    (True,False,set()),
    (False,False,set()),
])
def test_local_trial_even_without_server(monkeypatch,tmp_path,joined,server,web):
    from leo_client import network_trial as t
    elapsed=[0.]
    def sleep(sec):
        elapsed[0]+=sec
    monkeypatch.setattr(t,"time",SimpleNamespace(time=lambda:123,monotonic=lambda:elapsed[0],sleep=sleep))
    monkeypatch.setattr(t,"default_wifi",lambda _:True)
    probes=[]
    def nm(cmd):
        if cmd["action"]=="try":
            return dict(ok=True, started=0)
        assert cmd["action"]=="trial_state"
        return dict(uuid="B" if joined and 3<=elapsed[0]<40 else "A")
    def check(host,adapter):
        probes.append(elapsed[0])
        return host in web
    def probe(_):
        probes.append(elapsed[0])
        if not server:
            raise ConnectionError()
        return True
    monkeypatch.setattr(t,"website",check)
    path=tmp_path/"pending.json"
    trial=t.Trial(path,nm,probe)
    trial.run("abc","B",sample()["snapshot"])
    assert elapsed[0]==pytest.approx(40)
    assert all(3<=v<40 for v in probes)
    assert bool(probes)==joined
    assert trial.data["joined"]==joined and trial.data["restored"]
    assert (trial.data["checks"]["server"] is not None)==server
    assert {h for h in t.SITES if trial.data["checks"][h] is not None}==web
    assert t.Trial(path,nm,probe).report(sample()["snapshot"])==trial.data
    trial.clear()
    assert not path.exists()


def test_retry_delivery_after_lost_ack(monkeypatch,tmp_path):
    from leo_client import network_trial as t
    a=worker.Worker(dict(server=HOST,robot=ROBOT))
    a.trial=t.Trial(tmp_path/"outbox.json",None,None)
    a.trial.data=dict(id="test",previous="A",status="complete",restored=True)
    a.trial.save()
    monkeypatch.setattr(worker,"addresses",lambda _:dict(local=[],netbird=ROBOT))
    monkeypatch.setattr(worker,"public_ip",lambda:None)
    monkeypatch.setattr(worker,"nm",lambda _:sample()["snapshot"])
    monkeypatch.setattr(worker,"exchange",lambda *_:{})
    a.step()
    assert a.trial.path.exists()
    monkeypatch.setattr(worker,"exchange",lambda _,data:dict(ack=data["trial"]["id"]))
    a.step()
    assert not a.trial.path.exists()
