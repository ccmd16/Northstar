"""Reproducible fixed-controller challenges, independent of physical I/O."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
os.environ["OMP_NUM_THREADS"]="1"
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import asdict
import hashlib
import json
import math
from statistics import mean

import mujoco as mj
import numpy as np
from scipy.stats import qmc

from reality import CASES,Case,TransferSim,PROFILE,GAS,RATIO,STOCK
from plant import ROOT,GENERATED
from trials import commands,inputs,DURATION

SEED=20261213
RANGES={"left_n":(285,315),"right_n":(285,315),"base_shift_mm":(-5,5),
        "payload_kg":(-1,1),"pitch_bias_deg":(-.3,.3),"friction":(.55,1.05),
        "wheel_gain":(.95,1.05),"inertia_scale":(.8,1.2),"lag_ms":(.5,2.),
        "delay_ticks":(0,2)}
LIMITS={"length_mm":12.,"pitch_deg":7.,"speed_error_mps":.035,"clip_ticks":0}
HIP=[0,1,3,4]
WHEEL=[2,5]

def random_cases(n=24):
    rows=qmc.LatinHypercube(d=len(RANGES),seed=SEED).random(n)
    for i,row in enumerate(rows):
        params={k:float(a+v*(b-a)) for (k,(a,b)),v in zip(RANGES.items(),row)}
        params["delay_ticks"]=int(params["delay_ticks"])
        yield Case(f"lhs{i+1:02d}",f"联合扰动 {i+1:02d}",seed=SEED+i,noise=True,**params)

def jobs():
    for c in CASES.values():yield c,"regular",260
    yield CASES["measured"],"combo",260
    for k in ("measured","stock_read","moving","com","imu","spring_lr","lag_delay"):
        for task in ("neutral","positive","negative"):yield CASES[k],task,200
    for k in ("measured","spring_lr","spring_hi","spring_curve","lag_delay","moving"):
        for cap in (260,230):yield CASES[k],"bench",cap
    for case in random_cases():yield case,"regular",260

def run(job):
    case,task,cap=job
    bench=task=="bench"
    s=TransferSim(case,bench=bench)
    flat=task in ("positive","negative","neutral")
    tmax=5 if flat else DURATION["regular" if bench else task]
    dt=s.dt
    n=round(tmax/dt)
    clips=0
    hp=wp=ap=aw=raw=th=le=dl=0.
    sample=[[],[]]
    limited=False
    trace=[]
    record=case.name in ("measured","stock_read","stock_both") and task=="regular"
    for i in range(n):
        t=i*dt
        if flat:
            v,w,h,p=({"positive":.25,"negative":-.25,"neutral":0.}[task] if t>=1 else 0.),0.,.2,0.
        else:
            v,w,h,p=commands(t,True) if bench else inputs(task,t)
        out=s.advance(v,w,min(h,cap/1000),p)
        if bench and (out.enable_mask&36 or s.cmd[2] or s.cmd[5] or any(s.d.actuator_force[WHEEL])):
            raise RuntimeError("bench wheel isolation")
        clips+=int(bool(out.clipped))
        hp=max(hp,*(abs(out.torque[k]) for k in HIP))
        raw=max(raw,*(abs(out.raw[k]) for k in HIP))
        wp=max(wp,abs(out.torque[2]),abs(out.torque[5]))
        f=s.d.actuator_force
        ap=max(ap,abs(f[0]),abs(f[1]),abs(f[3]),abs(f[4]))
        aw=max(aw,abs(f[2]),abs(f[5]))
        th=max(th,abs(math.degrees(s.last_pitch)))
        limited|=bool(abs(f[2])>=2.999999 or abs(f[5])>=2.999999)
        if (i+1)%10==0 or out.fault:
            r=s.telemetry()
            l,rgt=r["length_mm"]
            le=max(le,abs(l-r["target_mm"]),abs(rgt-r["target_mm"]))
            dl=max(dl,abs(l-rgt))
            if (task=="regular" or flat) and not out.fault:
                for j,(a,b) in enumerate(((3.5,4.4),(9.5,10.4))):
                    if a<r["time_s"]<=b:
                        sample[j].append((r["velocity"],r["velocity_est"]))
            if record:
                trace.append([case.name,r["time_s"],v,r["v_target"],r["velocity"],r["velocity_est"],
                              *r["rotor_rpm"],l,rgt,r["pitch_deg"],out.fault])
        if out.fault:break
    flags=[]
    speeds={}
    if flat:
        single=sample[0]
        if not out.fault and len(single)!=45:raise RuntimeError("Missing plateau")
        if len(single)==45 and abs(mean(x[0] for x in single)-v)>LIMITS["speed_error_mps"]:flags.append("车速")
    else:single=[]
    speeds["equal_height_mps"]=mean(x[0] for x in single) if len(single)==45 else None
    speeds["equal_height_est_mps"]=mean(x[1] for x in single) if len(single)==45 else None
    if flat:sample=[[],[]]
    if out.fault:flags.append(s.first_stop["reason"])
    if clips>LIMITS["clip_ticks"] or limited:flags.append("限幅")
    if le>LIMITS["length_mm"]:flags.append("腿长")
    if th>LIMITS["pitch_deg"]:flags.append("俯仰")
    for j,sign in enumerate(("forward","reverse")):
        pair=sample[j]
        ok=len(pair)==45
        speeds[sign]=mean(x[0] for x in pair) if ok else None
        speeds[sign+"_est"]=mean(x[1] for x in pair) if ok else None
        if task=="regular" and ok and abs(speeds[sign]-(.25 if j==0 else -.25))>LIMITS["speed_error_mps"]:
            flags.append(sign)
        if task=="regular" and not ok and not out.fault:raise RuntimeError("Missing plateau")
    result=dict(scenario=case.name,task=task,max_height_mm=cap,completed=bool(i+1==n and not out.fault),
                seconds=round(s.counter*dt,6),fault=int(out.fault),reason=" / ".join(flags),screen_pass=not flags,
                clipped_ticks=clips,plant_at_wheel_limit=limited,hip_cmd_nm=hp,hip_raw_nm=raw,wheel_cmd_nm=wp,
                hip_physics_nm=ap,wheel_physics_nm=aw,peak_pitch_deg=th,length_error_mm=le,delta_mm=dl,
                **speeds,first_fault_s=s.first_stop["time_s"] if s.first_stop else None,
                table=s.table["fingerprint"],**asdict(case))
    return {k:round(float(v),8) if isinstance(v,(float,np.floating)) else v for k,v in result.items()},trace

def evidence_hash():
    names=["sim2real.py","reality.py","simulation.py","plant.py","mechanism.py","bridge.py",
           "design.py","trials.py","config/as_built.json","config/northstar.json","measurements.json",
           "generated/lqr_single_300N.json","source/northstar.urdf","generated/imported.xml"]
    names+=["chassis/"+d+"/ns_"+n+ext for d,ext in [("src",".c"),("include",".h")] for n in ["chassis","vmc"]]
    return {n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in names}

def produce(workers):
    checks=evidence_hash()
    tasks=list(jobs())
    with ProcessPoolExecutor(max_workers=workers) as pool:
        results=list(pool.map(run,tasks))
    rows=[x[0] for x in results]
    assert len({r["table"] for r in rows})==1 and checks==evidence_hash()
    meta=dict(virtual_only=True,simulator=mj.__version__,seed=SEED,profile=PROFILE,gas=GAS,
              ratio=RATIO,stock_ratio=STOCK,limits=LIMITS,ranges=RANGES,sha256=checks,results=rows)
    (GENERATED/"sim2real.json").write_text(json.dumps(meta,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    with (GENERATED/"sim2real.csv").open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    with (GENERATED/"ratio_trace.csv").open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.writer(f)
        w.writerow("scenario time_s requested_mps v_ref true_mps est_mps motor_rpm_l motor_rpm_r length_l_mm length_r_mm pitch_deg fault".split())
        for _,trace in results:w.writerows(trace)
    for r in rows:
        print(r["name"],r["task"],r["max_height_mm"],r["seconds"],r["reason"] or "ok",
              *(round(r[k] or 0,4) for k in ["hip_cmd_nm","peak_pitch_deg","length_error_mm","delta_mm","forward","forward_est","reverse"]))

if __name__=="__main__":
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument("--workers",type=int,choices=range(1,9),default=3)
    produce(p.parse_args().workers)
