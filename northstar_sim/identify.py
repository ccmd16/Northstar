"""Offline static identification from NSL1 bench holds. Never writes back parameters."""
import argparse
from collections import deque
import hashlib
import io
import json
import math
from pathlib import Path
import zlib

import mujoco as mj
import numpy as np
import design
import plant
import read_log
from reality import PROFILE,GAS,TransferSim,CASES

Q="q_l217 q_l117 q_r217 q_r117".split()
U="tau_l217 tau_l117 tau_r217 tau_r117".split()
S=read_log.HEADER
M=read_log.ROW
WINDOW=200  # 0.4 seconds at one NSL1 sample per controller tick

def quiet(r):
    return (all(math.isfinite(x) for x in r.values()) and
            r["gate"]==2 and r["phase"]==2 and r["mode"]==1 and r["enable_mask"]==27 and
            r["fresh"]==63 and r["dm_enabled"]==27 and not any(r[x] for x in
                ("clipped","motor_fault","fault","tau_lw","tau_rw","supported")) and
            r["imu_ok"]==r["rc_ok"]==r["safety_ok"]==1 and
            abs(r["dt_s"]-.002)<.0002 and .1699<=r["length_ref"]<=.2601 and
            max(abs(r[k]) for k in ("pitch_rad","roll_rad"))<.012 and
            max(abs(r[k]) for k in ("pitch_rad_s","yaw_rad_s"))<.025 and
            max(abs(r["d"+k]) for k in Q)<.025 and max(abs(r[k]) for k in U)<20.)

def windows(stream):
    stats={}
    buf=deque(maxlen=WINDOW)
    good=[]
    for record in read_log.records(stream,stats):
        r=dict(zip(S,record))
        if not quiet(r):
            buf.clear()
            continue
        if buf:
            prev=buf[-1]
            dt=(r["tick_us"]-prev["tick_us"])&0xffffffff
            if (r["seq"]-prev["seq"])&0xffffffff!=1 or not 1750<=dt<=2250 or r["drops"]!=prev["drops"]:
                buf.clear()
        buf.append(r)
        if len(buf)<WINDOW:continue
        a=np.array([[x[k] for k in Q+U+["length_ref"]] for x in buf])
        spread=np.ptp(a,axis=0)
        if max(spread[:4])>.002 or max(spread[4:8])>.2 or spread[8]>.0001:continue
        good.append(a.mean(axis=0))
        buf.clear()
    if not good:raise ValueError("No clean, level, static 400 ms NSL1 bench window at 500 Hz")
    return good,stats

class Estimate:
    def __init__(self):
        self.models=[plant.model(PROFILE,False,gas=f,native=True) for f in (0,GAS)]
    def project(self,avg):
        poses=[]
        for u,v in avg[:4].reshape(2,2):
            p=plant.kin.solve_difference(v-u)
            if not .160<=p["length"]<=.270 or abs(p["length"]-avg[-1])>.012 or abs(p["angle"]+u)>.05:
                raise ValueError("Check CAD zero and pose before estimating")
            p["arm217"]+=u
            p["arm117"]+=u
            poses.append(p)
        torques=[]
        for m in self.models:
            d=mj.MjData(m)
            for side,p in zip(plant.SIDES,poses):
                for name in plant.kin.NAMES:
                    d.joint(f"{side}_{name}_joint").qpos[0]=p[name]
            mj.mj_forward(m,d)
            tau=design.support(m,d,False)[-1]
            torques.append(tau[[0,1,3,4]].reshape(2,2))
        base,full=torques
        return (full-base)/GAS,avg[4:8].reshape(2,2)-base

def evaluate(train,holdout):
    estimator=Estimate()
    def dataset(src):
        good,stats=windows(src)
        b,y=map(np.array,zip(*(estimator.project(x) for x in good)))
        levels=sorted({round(x[-1]*1000) for x in good})
        return b,y,dict(reader=stats,windows=len(good),target_mm=levels)
    b,y,info=dataset(train)
    test_b,test_y,test_info=dataset(holdout)
    weight=(b*b).sum(axis=(0,2))
    if min(weight)<1e-8:raise ValueError("Insufficient strut sensitivity")
    fit=(b*y).sum(axis=(0,2))/weight
    def residual(f):
        err=test_y-test_b*np.array(f).reshape(1,2,1)
        return np.sqrt((err*err).mean(axis=(0,2))).tolist()
    return dict(fit=info,holdout=test_info,equivalent_left_right_n=fit.tolist(),
                holdout_nominal_rmse_nm=residual([GAS,GAS]),holdout_fitted_rmse_nm=residual(fit),
                interpretation="Command-equivalent force only. Unmodelled friction, external loads and torque scale can bias it.",
                physical_parameters_updated=False)

def synthetic(height,case="spring_lr"):
    s=TransferSim(CASES[case],bench=True)
    out=io.BytesIO()
    for i in range(1200):
        o=s.advance(height=height)
        if i<900:continue
        a=s.c.input
        r=dict.fromkeys(S,0)
        r.update(seq=i,tick_us=2000*i,gate=2,phase=o.phase,mode=a.mode,enable_mask=o.enable_mask,
                 fresh=a.feedback_mask,dm_enabled=27,fault=o.fault,clipped=o.clipped,motor_fault=a.fault_mask,
                 imu_ok=a.fresh_imu,rc_ok=a.fresh_rc,safety_ok=a.safety_ok,supported=a.supported,
                 pitch_rad=a.pitch,roll_rad=a.roll,pitch_rad_s=a.pitch_rate,yaw_rad_s=a.yaw_rate,
                 length_ref=o.target_length,dt_s=a.dt,voltage_v=a.voltage,request_length_m=a.length_cmd,
                 left_m=o.estimated_length[0],right_m=o.estimated_length[1])
        r.update(zip(Q,a.hip_q))
        r.update(zip(["d"+k for k in Q],a.hip_rate))
        r.update(zip(S[42:48],o.torque))
        r.update(zip(S[48:54],o.raw))
        payload=M.pack(b"NSL1",*(r[k] for k in S),0)[:-4]
        out.write(payload+zlib.crc32(payload).to_bytes(4,"little"))
    out.seek(0)
    return out

def selftest():
    a,b=synthetic(.2),synthetic(.215)
    raw=bytearray(a.getvalue())
    raw[149*M.size+77]^=0x80
    try:windows(io.BytesIO(raw))
    except ValueError:pass
    else:raise AssertionError("Corrupt data incorrectly accepted across a gap")
    result=evaluate(a,b)
    result.update(simulated_data_only=True,truth_left_right_n=[285,315],crc_gap_test=True)
    assert np.max(np.abs(np.subtract(result["equivalent_left_right_n"],[285,315])))<1
    assert max(result["holdout_fitted_rmse_nm"])<.05
    (plant.GENERATED/"identification.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
    return result

def digest(path):
    with path.open("rb") as stream:return hashlib.file_digest(stream,"sha256").hexdigest()

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--selftest",action="store_true")
    p.add_argument("--fit",type=Path)
    p.add_argument("--holdout",type=Path)
    a=p.parse_args()
    if a.selftest and not a.fit and not a.holdout:ret=selftest()
    elif a.fit and a.holdout and not a.selftest:
        hashes=[digest(path) for path in (a.fit,a.holdout)]
        if hashes[0]==hashes[1]:p.error("Separate recordings required")
        with a.fit.open("rb") as f,a.holdout.open("rb") as h:ret=evaluate(f,h)
        ret["source_sha256"]=hashes
    else:p.error("Use --selftest or --fit file1.nsl --holdout file2.nsl")
    print(json.dumps(ret,indent=2,allow_nan=False))
