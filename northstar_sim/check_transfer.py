"""Verify provenance, signal conversion, bench isolation and both local UI backends."""
import csv
import json
import math
import threading
import time
import xml.etree.ElementTree as ET

from sim2real import evidence_hash,jobs
from reality import CASES,GAS,RATIO,STOCK,TransferSim
import console
import identify
from plant import GENERATED
import report
import transmission
from telemetry import as_csv


def check_evidence():
    meta=json.loads((GENERATED/"sim2real.json").read_text(encoding="utf8"))
    assert evidence_hash()==meta["sha256"],"Regenerate sim2real.py evidence after source changes"
    data,proof=transmission.analyze()
    assert data==json.loads((GENERATED/"transmission.json").read_text(encoding="utf8"))
    svg=(GENERATED/"transmission.svg").read_text(encoding="utf8")
    ET.fromstring(svg)
    assert svg.rstrip()==transmission.drawing(data,proof).rstrip()
    scenarios=meta["results"]
    with (GENERATED/"sim2real.csv").open(encoding="utf-8-sig",newline="") as f:
        csv_data=list(csv.DictReader(f))
    assert len(csv_data)==len(scenarios)==len(list(jobs()))==74
    for row,r,(case,task,cap) in zip(csv_data,scenarios,jobs()):
        assert row=={k:("" if v is None else str(v)) for k,v in r.items()}
        assert (r["name"],r["task"],r["max_height_mm"])==(case.name,task,cap)
        if task=="bench":assert r["wheel_cmd_nm"]==r["wheel_physics_nm"]==0
    assert len({r["table"] for r in scenarios})==1
    sel=lambda n,t,h=260:next(r for r in scenarios if (r["name"],r["task"],r["max_height_mm"])==(n,t,h))
    assert sel("measured","regular")["screen_pass"] and sel("measured","combo")["screen_pass"]
    assert sel("stock_read","regular")["forward"]>.30 and sel("stock_read","regular")["forward_est"]<.26
    assert sel("com","positive",200)["equal_height_mps"]>.29
    assert sel("com","negative",200)["equal_height_mps"]>-.21
    assert 19.80<sel("measured","bench")["hip_cmd_nm"]<19.82
    for k in ("spring_lr","moving","spring_hi"):
        assert sel(k,"bench")["fault"]==8192 and sel(k,"bench",230)["screen_pass"]
    lhs=[r for r in scenarios if r["name"].startswith("lhs")]
    assert len(lhs)==24 and all(r["completed"] for r in lhs) and sum(r["screen_pass"] for r in lhs)==16
    with (GENERATED/"ratio_trace.csv").open(encoding="utf-8-sig",newline="") as f:
        trace=list(csv.DictReader(f))
    assert len(trace)==3450
    for k in ("measured","stock_read","stock_both"):
        plateau=[float(x["true_mps"]) for x in trace if x["scenario"]==k and 3.5<float(x["time_s"])<=4.4]
        assert len(plateau)==45 and abs(sum(plateau)/45-sel(k,"regular")["forward"])<1.e-7
    result=json.loads((GENERATED/"identification.json").read_text(encoding="utf8"))
    assert result["simulated_data_only"] and result["crc_gap_test"] and not result["physical_parameters_updated"]
    print("Evidence OK. 74 trials, 3450 speed samples, two sides of CAD and a fixed gain table.")

def check_runtime():
    report.verify()
    for key in CASES:
        sim=TransferSim(CASES[key])
        sim.d.qvel[sim.wheel_vel]=[12.,-12.]
        sim.read_inputs()
        for i,sign in enumerate((1,-1)):
            expected=sign*round(12*RATIO*30/math.pi)*math.pi/30/(STOCK if key.startswith("stock") else RATIO)
            assert abs(sim.c.input.wheel_rate[i]-expected)<1.e-5
        sim=TransferSim(CASES[key],bench=True)
        for _ in range(30):
            o=sim.advance(.5,1.5)
            assert o.enable_mask==27 and not o.fault and not sim.cmd[2] and not sim.cmd[5]
        assert not sim.advance(stop=True).enable_mask and not sim.cmd.any()
    assert not console.World().status().get("sim2real")
    w=console.World(True)
    t=threading.Thread(target=w.physics,daemon=True)
    try:
        t.start()
        for key in ("stock_read","com","lag","measured"):
            mode="bench" if key=="lag" else "balance"
            assert w.apply(dict(action="reset",mode=mode,scenario=key))["ok"]
            until=time.monotonic()+6
            while time.monotonic()<until:
                row=w.status()
                if not row["busy"] and row["time_s"]>.05:break
                time.sleep(.015)
            assert row["scenario"]==key and row["mode"]==mode and not row["fault"] and not row["error"]
            assert row["sim2real"] and row["gas_n"]==GAS and "rpm_p19" not in row and "current_est_a" not in row
            assert len(row["cases"])==16 and b"rotor_rpm_L" in as_csv([row])
            console.encode(row)
        try:w.apply(dict(action="reset",gas=0))
        except ValueError:pass
        else:raise AssertionError("Controller reference should be fixed")
    finally:
        w.done.set()
        t.join(timeout=3)
    print("Runtime OK. 16 conversion paths, bench stop, scenario changes and baseline checks.")

if __name__=="__main__":
    check_evidence()
    check_runtime()
    identify.selftest()
    print("NSL1 synthetic fit, holdout and CRC gap OK.")
