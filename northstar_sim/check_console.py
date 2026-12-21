"""Exercise an isolated local console. Start with Start-Northstar.ps1 -Port 8773 -NoBrowser."""
from __future__ import annotations
import csv
import io
import json
from pathlib import Path
from urllib import request,error
import time
from PIL import Image
import argparse

def run(port):
    if not 1024<=port<=65535 or port==8772:
        raise ValueError("Use a dedicated test instance on another port")
    root=f"http://127.0.0.1:{port}"
    op=request.build_opener(request.ProxyHandler({}))
    def get(path,body=None,expect=200,origin=root):
        req=request.Request(root+path,json.dumps(body).encode() if body is not None else None,
                            headers={"Origin":origin,"Content-Type":"application/json"})
        try:
            with op.open(req,timeout=8) as r:
                assert r.status==expect,(path,r.status,expect)
                return r.read()
        except error.HTTPError as e:
            assert e.code==expect,(path,e.code,expect)
            return e.read()
    def state():
        row=json.loads(get("/state"))
        assert row["app"]=="Northstar" and row["version"]==2 and not row["error"]
        return row
    def cmd(act,**options):
        return json.loads(get("/command",dict(action=act,**options)))
    def until(test,timeout=7):
        start=time.monotonic()
        while time.monotonic()-start<timeout:
            s=state()
            if test(s):return s
            time.sleep(.04)
        raise AssertionError(("state timeout",s))
    def reset(**kw):
        n=state()["run"]
        assert cmd("reset",**kw)["ok"]
        return until(lambda a:a["run"]==n+1 and not a["busy"] and a["time_s"]>.12,20)

    state()
    for p in ("/","/ui.css","/ui.js","/icon.svg","/manual.css","/report","/combined",
              "/files/chassis/include/ns_observe.h","/files/generated/contact_sweep.json"):
        assert len(get(p))>120,p
    for p in ("/guide","/model","/code","/results"):
        content=get(p)
        assert b"<main>" in content and b"<table>" in content and b"<script" not in content
    get("/files/../config/northstar.json",expect=404)
    get("/files/config/northstar.json",expect=404)
    get("/config/northstar.json",expect=404)
    get("/command",{"action":"stop"},403,origin="https://example.invalid")
    for b in ({"action":"drive","v":9},{"action":"height","height":0},
              {"action":"reset","vmc":1},{"action":"reset","gas":90},{"action":"bench"},[]):
        get("/command",b,400)
    s=reset(profile="cad",gas=0,mode="balance",scenario="clean",vmc=False,compliant=False,native=False)
    assert s["mask"]==63 and s["contact"]==3 and not s["fault"]
    assert cmd("drive",run=s["run"]-1,v=.4)["ignored"]
    info={"views":{}}
    for v in ("side","front","top","linkage","follow"):
        n=state()["frame"]
        cam=json.loads(get("/camera",{"view":v}))
        assert cam["view"]==v
        until(lambda a:a["frame"]>=n+2)
        img=Image.open(io.BytesIO(get("/frame.jpg")))
        img.load()
        assert img.size==(1056,688) and img.format=="JPEG"
        assert (max(a[1]-a[0] for a in img.getextrema()))>90
        info["views"][v]=list(img.size)
    start=state()["time_s"]
    while True:
        cmd("drive",v=.24,w=0)
        s=state()
        if s["time_s"]-start>1.25:break
        assert not s["fault"]
        time.sleep(.06)
    assert s["velocity"]>.14
    info["drive_mps"]=s["velocity"]
    s=until(lambda a:a["expired"] and not a["requested_mps"])
    info["expiry_ms"]=s["key_timeout_ms"]
    cmd("brake")
    until(lambda a:abs(a["velocity"])<.05 and not a["expired"])
    cmd("pause")
    until(lambda a:a["paused"])
    time.sleep(.07)
    paused=state()["time_s"]
    time.sleep(.15)
    assert paused==state()["time_s"]
    cmd("play")
    until(lambda a:not a["paused"] and a["time_s"]>paused)
    cmd("push")
    until(lambda a:abs(a["pitch_deg"])>.1)
    s=reset(profile="split",gas=150,mode="balance",scenario="noisy",vmc=True)
    assert s["vmc"] and s["profile"]=="split" and s["gas_n"]==150 and s["scenario"]=="noisy"
    cmd("height",height=227)
    s=until(lambda a:abs(a["target_mm"]-227)<.5 and max(abs(h-227) for h in a["length_mm"])<2)
    info["vmc_height_mm"]=s["length_mm"]
    assert not s["fault"]
    s=reset(mode="bench")
    assert not s["vmc"] and s["vmc_selected"] and s["mask"]==27
    cmd("drive",v=.5,w=1.2)
    cmd("height",height=210)
    s=until(lambda a:a["target_mm"]>209)
    assert s["torque_nm"][2]==s["torque_nm"][5]==s["requested_mps"]==s["requested_rps"]==0
    cmd("stop")
    s=until(lambda a:a["stopped"] and a["first_stop"] and a["mask"]==0)
    cmd("drive",v=.1)
    assert not any(state()["torque_nm"])
    for p in ("trace","prior"):
        records=list(csv.DictReader(io.StringIO(get("/"+p+".csv").decode("utf-8-sig"))))
        assert len(records)>25
        assert all("torque_nm_Rwheel" in r and "virtual_n_L" in r and "first_stop_reason" in r for r in records)
        info[p+"_records"]=len(records)
        if p=="trace":assert records[-1]["first_stop_reason"]=="用户停止"
        else:assert records[-1]["profile"]=="split" and records[-1]["vmc"]=="True"
    s=reset(profile="cad",gas=0,mode="balance",scenario="bias",vmc=False)
    assert abs(s["pitch_sensed_deg"]-s["pitch_deg"]-.5)<.001
    s=reset(scenario="com")
    until(lambda a:a["x_m"]>.02)
    s=reset(scenario="lag8")
    s=until(lambda a:a["stopped"] and a["first_stop"])
    assert s["first_stop"]["code"]==131072 and s["mask"]==0 and not any(s["torque_nm"])
    info["delay_trip_s"]=s["first_stop"]["time_s"]
    s=reset(scenario="clean",vmc=True,transfer=True,compliant=True)
    assert s["transfer"] and s["vmc"] and s["compliant"]
    for k in range(30):
        cmd("drive",v=.3,w=1.)
        time.sleep(.065)
        s=state()
        if s["turn_transfer_n"]>1:break
    assert s["turn_transfer_n"]>1 and not s["fault"]
    info["transfer_n"]=s["turn_transfer_n"]
    s=reset(profile="cad",gas=0,mode="balance",scenario="clean",vmc=False,compliant=False,native=True)
    assert s["tire"]=="native" and s["native"]
    assert s["mask"]==63 and abs(s["target_mm"]-200)<.1 and not s["fault"]
    info.update(bench_wheels_zero=True,stop_latched=True,idle_reset=True,strict_validation=True)
    (Path(__file__).parent/"generated/console_checks.json").write_text(json.dumps(info,indent=2),encoding="utf8")
    print(info)
if __name__=="__main__":
    a=argparse.ArgumentParser()
    a.add_argument("--port",type=int,default=8773)
    run(a.parse_args().port)
