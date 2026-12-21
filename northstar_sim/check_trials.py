"""Replay archived benchmark trajectories against the running UI backend."""
import csv
import io
import json
from pathlib import Path
from urllib import request
import time
import argparse

ROOT=Path(__file__).resolve().parent
def test(port):
    if not 1024<=port<=65535 or port==8772:raise ValueError("Use only an isolated service")
    api=f"http://127.0.0.1:{port}"
    op=request.build_opener(request.ProxyHandler({}))
    def get(path,body=None):
        req=request.Request(api+path,json.dumps(body).encode() if body is not None else None,
                            headers={"Origin":api,"Content-Type":"application/json"})
        with op.open(req,timeout=10) as r:return r.read()
    def send(action,**kwargs):return json.loads(get("/command",dict(action=action,**kwargs)))
    def state():return json.loads(get("/state"))
    def until(f,timeout=8):
        start=time.monotonic()
        while True:
            s=state()
            if s["error"] or time.monotonic()-start>timeout:raise AssertionError((s["error"],s["trial_phase"],s["time_s"]))
            if f(s):return s
            time.sleep(.075)
    def run(name,vmc=False,transfer=False,**settings):
        n=state()["run"]
        cfg=dict(mode="balance",profile="cad",gas=0,scenario="clean",vmc=vmc,transfer=transfer,compliant=False,native=True)
        cfg.update(settings)
        assert send("reset",program=name,**cfg)["ok"]
        return until(lambda r:r["run"]==n+1 and r["time_s"]>=.10 and not r["busy"],15)
    test_evidence=[]
    for action in ("brake","stop"):
        s=run("combo")
        assert send("drive",v=.5)["ignored"]
        assert send("height",height=249)["ignored"]
        send("pause")
        s=until(lambda r:r["paused"])
        time.sleep(.12)
        assert state()["trial_elapsed"]==s["trial_elapsed"]
        send("play")
        s=until(lambda r:r["trial_elapsed"]>s["trial_elapsed"]+.09)
        send(action)
        s=until(lambda r:r["trial_phase"]=="cancelled" and
                ((action=="stop" and r["stopped"] and r["mask"]==0) or
                 (action=="brake" and not r["stopped"] and r["mask"]==63)))
        assert s["requested_mps"]==0 and s["requested_rps"]==0
        print(action,s["mask"],flush=True)
    for name,vmc,transfer,reference in [("regular",False,False,"native"),("regular",True,False,"native_vmc"),
                                        ("combo",True,True,"native_combined_turn")]:
        s=run(name,vmc,transfer)
        if name=="regular" and vmc:
            assert s["comparison"]["trial_controller"]=="lqr" and s["comparison"]["trial_elapsed"]==23.
        else:assert s["comparison"] is None
        s=until(lambda r:r["trial_phase"]!="running",105)
        assert s["trial_phase"]=="done" and s["paused"] and not s["stopped"]
        length=23 if name=="regular" else 34
        assert s["time_s"]==length and s["trial_elapsed"]==length
        rows=list(csv.DictReader(io.StringIO(get("/trace.csv").decode("utf-8-sig"))))
        assert len(rows)==length*50+1 and rows[-1]["trial_phase"]=="done"
        with (ROOT/"generated"/(reference+".csv")).open(encoding="utf-8-sig") as file:
            expected=list(csv.DictReader(file))
        # Browser rows include an additional initial t=0 sample.
        assert len(rows)-1==len(expected) or name=="combo" and len(expected)==3*(len(rows)-1)
        for i,r in enumerate(rows[1:]):
            for k in ("time_s","requested_mps","requested_rps","requested_height_mm","pitch_deg","velocity",
                      "length_mm_L","length_mm_R","torque_nm_L217","torque_nm_Rwheel","turn_transfer_n"):
                if abs(float(r[k])-float(expected[i][k]))>1e-6:
                    raise AssertionError((i,k,r[k],expected[i][k]))
        info={k:v for k,v in s.items() if k.startswith("trial_")}
        info["verified_rows"]=len(rows)-1
        info["reference"]=reference
        test_evidence.append(info)
        print(reference, info["verified_rows"], s["trial_delta_mm"],flush=True)
    s=run("none")
    assert not s["comparison"] and s["mask"]==63
    (ROOT/"generated/trial_checks.json").write_text(json.dumps(test_evidence,indent=2),encoding="utf8")

if __name__=="__main__":
    a=argparse.ArgumentParser()
    a.add_argument("--port",type=int,default=8773)
    test(a.parse_args().port)
