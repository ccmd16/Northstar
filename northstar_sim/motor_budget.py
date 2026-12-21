"""Reproduce shaft loads for the stated motor families, at the 2 ms controller rate."""
import json
import os
import numpy as np
from concurrent.futures import ProcessPoolExecutor
from simulation import Simulation
from endurance import combo
import design
from plant import CONFIG, GENERATED, SIM
from telemetry import AXES

HIP=[0,1,3,4]
WHEEL=[2,5]


def duty(task):
    name,profile,gas,bench=task
    s=Simulation(profile=profile,gas=gas,bench=bench,vmc=not bench,transfer=not bench,native=True)
    torque=[];rates=[]
    clips=0
    for i in range(round(34/s.dt)):
        v,w,h=combo(i*s.dt)
        o=s.advance(v,w,h)
        clips+=int(bool(o.clipped or s.rpm_clip))
        if s.first_stop:raise RuntimeError((task,s.first_stop))
        torque.append(s.cmd.copy())
        inp=s.c.input
        rates.append([inp.hip_rate[0],inp.hip_rate[1],inp.wheel_rate[0],
                      inp.hip_rate[2],inp.hip_rate[3],inp.wheel_rate[1]])
    p=CONFIG["reference"]["M3508_P19_C620"]
    hip=CONFIG["reference"]["DM_J8009P_2EC"]
    tor=np.asarray(torque)
    speed=np.asarray(rates)
    peak=np.max(np.abs(tor),axis=0)
    rms=np.sqrt(np.mean(tor**2,axis=0))
    rpm=np.max(np.abs(speed),axis=0)*30/np.pi
    ratio=SIM["wheel_extra_reduction"]
    eta=SIM["wheel_efficiency"]
    output_nm=peak[WHEEL]/(ratio*eta)
    output_rpm=rpm[WHEEL]*ratio
    motor_current=output_nm/p["output_nm_per_a"]
    per_shaft=tor*speed
    positive=np.maximum(per_shaft,0).sum(axis=1)
    negative=np.maximum(-per_shaft,0).sum(axis=1)
    if bench and np.any(peak[WHEEL]>0): raise AssertionError("bench wheel command")
    if s.d.warning.number.any():raise RuntimeError("Solver warning")
    return dict(name=name,profile=profile,gas_n=gas,bench=bench,clip_ticks=clips,
                sample_count=len(tor),seconds=round(float(s.d.time),3),
                shaft_peak_nm=peak.tolist(),shaft_rms_nm=rms.tolist(),peak_rpm=rpm.tolist(),
                hip_peak_nm=float(peak[HIP].max()),hip_rms_nm=float(rms[HIP].max()),
                hip_peak_rpm=float(rpm[HIP].max()),hip_pct_ref=float(100*peak[HIP].max()/hip["rated_nm"]),
                wheel_peak_nm=float(peak[WHEEL].max()),p19_peak_nm=float(output_nm.max()),
                p19_peak_rpm=float(output_rpm.max()),wheel_current_est_a=float(motor_current.max()),
                wheel_pct_ref=float(100*output_nm.max()/p["rated_output_nm"]),
                power_pos_peak_w=float(positive.max()),power_pos_mean_w=float(positive.mean()),
                power_neg_peak_w=float(negative.max()),mean_signed_w=float(np.mean(per_shaft.sum(axis=1))),
                peak_time_hip_s=float(np.argmax(np.abs(tor[:,HIP]).max(axis=1))*s.dt),
                peak_time_wheel_s=float(np.argmax(np.abs(tor[:,WHEEL]).max(axis=1))*s.dt))


if __name__=="__main__":
    tasks=[("cad","cad",0,False),("cad_g150","cad",150,False),("cad_g300","cad",300,False),
           ("split_g150","split",150,False),("single_g150","single",150,False),("pair_g150","pair",150,False),
           ("bench0","cad",0,True),("bench150","cad",150,True),("bench300","cad",300,True)]
    with ProcessPoolExecutor(max_workers=int(os.getenv("NORTHSTAR_WORKERS","2"))) as pool:
        results=[]
        for r in pool.map(duty,tasks):
            results.append(r)
            print(r["name"],*(round(r[k],3) for k in ["hip_peak_nm","hip_rms_nm","hip_peak_rpm","wheel_peak_nm",
                  "p19_peak_rpm","wheel_current_est_a","power_pos_peak_w","power_neg_peak_w","clip_ticks"]),flush=True)
    data=dict(simulation_only=True,model=design.fingerprint(),axes=AXES,
              note="Independent peaks. Shaft mechanical power only. No motor heating or electrical load model.",
              drive="P19 reference, no further reduction, direct hips. Contact native, VMC and turn compensation on ground.",
              runs=results)
    (GENERATED/"motor_budget.json").write_text(json.dumps(data,indent=2,allow_nan=False),encoding="utf-8")
