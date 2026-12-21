"""Reproducible nonlinear tests, model mismatch probes and geometry sanity checks."""
from __future__ import annotations
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path
from datetime import datetime,timezone
from concurrent.futures import ProcessPoolExecutor

import mujoco as mj
import numpy as np
import design
import plant
from plant import ROOT, GENERATED
import mechanism as kin
from simulation import Simulation
from telemetry import as_csv
from trials import commands

def digest(files):
    h=hashlib.sha256()
    for path in files:
        h.update(path.read_bytes())
    return h.hexdigest()

def geometry():
    rows=kin.verify_pins()
    assert len(rows)==12 and max(item["error_mm"] for item in rows)<.001
    report={"fit":rows,"ground_models":{},"full_xml":{}}
    for name in ("ground","bench"):
        full=plant.compile_xml((GENERATED/f"northstar_{name}.xml").read_text(encoding="utf8"))
        assert full.neq==6 and full.nu==6 and full.nkey==1 and full.nmesh==57
        df=mj.MjData(full)
        mj.mj_resetDataKeyframe(full,df,0)
        mj.mj_forward(full,df)
        assert plant.closure_error(full,df)<1e-6
        fast=plant.model(floating=name=="ground")
        assert np.allclose(full.body_mass,fast.body_mass,atol=1.e-11)
        assert np.allclose(full.body_inertia,fast.body_inertia,atol=1.e-11)
        df2=mj.MjData(fast)
        df2.qpos[:]=df.qpos
        mj.mj_forward(fast,df2)
        for _ in range(25):
            mj.mj_step(full,df)
            mj.mj_step(fast,df2)
        delta=float(np.max(np.abs(df.qpos-df2.qpos)))
        assert delta<1.e-7
        report["full_xml"][name]=dict(nq=full.nq,nv=full.nv,neq=full.neq,nu=full.nu,
                                      mesh_count=full.nmesh,passive_diff_25ms=delta)
    for profile in plant.MASS_NAMES:
        m=plant.model(profile)
        mass=plant.get_mass_profile(profile)
        d=mj.MjData(m)
        by_gas={}
        for gas in (0,150,300):
            table=design.schedule(profile,gas)
            points=table["points"]
            assert len(points)==7 and abs(sum(mass.values())-18)<.001
            assert max(p["reduced_spectral_radius"] for p in points)<1
            row=points[2]
            by_gas[gas]=dict(max_spectral_radius=max(p["reduced_spectral_radius"] for p in points),
                             gravity_residual=max(p["gravity_residual"] for p in points),
                             static_200mm_nm=row["support_nm"],static_bench_200mm_nm=row["bench_nm"],
                             static_peak_nm=max(abs(t) for p in points for t in p["support_nm"]))
        errors=[]
        for i in range(170,261):
            length=i/1000
            q=kin.pose(length)
            for angle in (-.2,0.,.4):
                plant.place(m,d,length,angle,clearance=.0001)
                for side in kin.SIDES:
                    a=d.xpos[m.body(side+"_wheel").id]-d.xpos[m.body("base_link").id]
                    errors.append([float(plant.closure_error(m,d)),abs(np.hypot(a[0],a[2])-length)])
                    assert not d.ncon,(profile,i,angle,d.ncon)
        assert max(np.max(errors,axis=0))<1.e-6
        a=plant.equilibrium(m,.2)
        plant.place(m,d,.2,a)
        before=d.qpos[2]
        mj.mj_step(m,d,100)
        drop=(before-d.qpos[2])*1000
        assert drop>10
        report["ground_models"][profile]=dict(total_mass_kg=sum(mass.values()),
                  leg_mass_kg=[sum(v for k,v in mass.items() if k.startswith(s+"_")) for s in plant.SIDES],
                  base_kg=mass["base_link"],equilibrium_leg_deg=math.degrees(a),
                  static=by_gas,passive_drop_mm_100ms=drop,
                  max_fk_pin_error_mm=float(np.max(errors,axis=0)[0]*1000),
                  max_fk_length_error_mm=float(np.max(errors,axis=0)[1]*1000))
    return report


def evaluate(job):
    name,kw,seconds,strict,save=job
    before=time.perf_counter()
    sim=Simulation(**kw)
    s=sim
    maxima=np.zeros(6)
    rates=[]
    rows=[]
    peak_pin=0.
    peak_pitch=0.
    peak_roll=0.
    wheel_request=0.
    max_clip=0
    long_missing=0
    missing=0
    nonwheel=set()
    first_fault=None
    for i in range(int(round(seconds/s.dt))):
        t=i*s.dt
        v,w,h,push=commands(t,s.bench)
        o=s.advance(v,w,h,push)
        peak_pitch=max(peak_pitch,abs(math.degrees(s.c.input.pitch)))
        peak_roll=max(peak_roll,abs(math.degrees(s.c.input.roll)))
        wheel_request=max(wheel_request,abs(o.raw[2]),abs(o.raw[5]))
        maxima=np.maximum(maxima,np.abs(s.cmd))
        max_clip+=int(bool(o.clipped or s.rpm_clip))
        peak_pin=max(peak_pin,1000*float(plant.closure_error(s.m,s.d)))
        missing=missing+1 if not s.bench and s.contact_mask!=3 else 0
        long_missing=max(missing,long_missing)
        nonwheel.update(s.extra_contacts)
        if 0.3<t<.95:
            rates.append(s.cmd[[2,5]].copy())
        if i%10==9 or o.fault:
            r=s.telemetry()
            r["push_n"]=push
            rows.append(r)
        if o.fault:
            first_fault=s.first_stop
            assert not o.enable_mask and not np.any(s.cmd)
            break
    if save:(GENERATED/(name+".csv")).write_bytes(as_csv(rows))
    t=np.array([a["time_s"] for a in rows])
    def col(k):return np.array([a[k] for a in rows])
    def window(a,b):return (t>a)&(t<=b)
    def avg(k,a,b):
        mask=window(a,b)
        return float(np.mean(col(k)[mask])) if np.any(mask) else None
    def ends(k,seconds=.5):
        return float(np.max(np.abs(col(k)[t>t[-1]-seconds])))
    def return_dist(a,b,direction):
        if t[-1]<b:return None
        x=col("x_m")[window(a,b)]*direction
        return float(1000*(np.max(x)-x[-1]))
    def height_final(a,b):
        if t[-1]<b:return None
        return float(np.max(np.abs(errors[window(a,b)])))
    def peak(k):return float(np.max(np.abs(col(k))))
    lengths=col("length_mm")
    errors=lengths-col("target_mm")[:,None]
    hip=np.array([0,1,3,4])
    result=dict(name=name,settings=kw,required=strict,seconds=float(t[-1]),first_fault=first_fault,
        numerical_warnings=[int(v) for v in s.d.warning.number],
        peak_axis_nm=maxima.tolist(),peak_hip_nm=float(np.max(maxima[hip])),
        peak_wheel_nm=float(np.max(maxima[[2,5]])),peak_pin_mm=peak_pin,
        clip_ticks=max_clip,non_wheel_contacts=sorted(nonwheel),longest_contact_gap_ms=long_missing*s.dt*1000,
        max_pitch_deg=peak_pitch,peak_roll_deg=peak_roll,max_requested_wheel_nm=wheel_request,
        terminal_pitch_deg=ends("pitch_deg"),terminal_velocity=ends("velocity"),
        terminal_yaw_rps=ends("yaw_rate"),peak_speed=peak("velocity"),
        forward_mps=avg("velocity",3.4,4.4),reverse_mps=avg("velocity",9.4,10.4),
        left_rps=avg("yaw_rate",14,14.9),right_rps=avg("yaw_rate",17.5,18.4),
        return_forward_mm=return_dist(4.5,6.98,1),return_reverse_mm=return_dist(10.5,12.98,-1),
        max_left_right_mm=float(np.max(np.abs(lengths[:,0]-lengths[:,1]))),
        max_estimator_error_mm=float(np.max(np.abs(col("length_est_mm")-lengths))),
        max_tracking_error_mm=float(np.max(np.abs(errors))),
        settled_upper_mm=height_final(3.7,4.4),settled_lower_mm=height_final(10,10.4),
        settled_final_mm=height_final(22.4,23),
        peak_current_est_a=peak("current_est_a"),peak_rpm_p19=peak("rpm_p19"),
        wheel_ripple_std_nm=float(np.max(np.std(rates,axis=0))) if len(rates)>2 else None,
        elapsed_host_s=time.perf_counter()-before)
    checks={
      "no_stop":not first_fault and t[-1]>=seconds-.01,
      "no_solver_warning":not any(result["numerical_warnings"]),
      "pin_residual":peak_pin<.25,
      "no_foreign_contacts":not nonwheel,
      "pitch":result["max_pitch_deg"]<7,
      "roll":result["peak_roll_deg"]<2,
      "rest":result["terminal_velocity"]<.019 and result["terminal_pitch_deg"]<.4 and result["terminal_yaw_rps"]<.08,
      "height":result["max_tracking_error_mm"]<12 and result["max_left_right_mm"]<3,
      "no_clipping":not max_clip,
    }
    if strict:
        checks["height_settled"]=all(result[k]!=None and result[k]<3 for k in
            ("settled_upper_mm","settled_lower_mm","settled_final_mm"))
        if s.bench:
            checks["zero_wheels"]=result["peak_wheel_nm"]==0 and all(a["mask"]==27 for a in rows)
        else:
            checks["motion"]=all(result[k]!=None and abs(result[k]-goal)<tol for k,goal,tol in
                  (("forward_mps",.25,.035),("reverse_mps",-.25,.035),("left_rps",.8,.17),("right_rps",-.8,.17)))
            checks["brake"]=all(result[k]!=None and result[k]<45 for k in ("return_forward_mm","return_reverse_mm"))
    result["failed_checks"]=[k for k,ok in checks.items() if not ok]
    return result

def protection():
    events=[]
    for changes,flag in [({"fresh_rc":0},4),({"fresh_imu":0},8),({"feedback_mask":62},16),
                         ({"voltage":21.6},32),({"peak_temperature":65.},2048),
                         ({"pitch":.4},64),({"supported":0},1024),({"yaw_cmd":float("nan")},512)]:
        s=Simulation()
        for i in range(120):s.advance()
        s.fault_overrides=changes
        for i in range(15):
            o=s.advance()
            if o.fault:break
        assert o.fault&flag and o.enable_mask==0 and not np.any(s.cmd)
        event=dict(field=next(iter(changes)),flag=flag,ticks=i+1,first_stop=s.first_stop)
        s.fault_overrides={}
        for _ in range(3):
            o=s.advance()
            assert o.fault&flag and not np.any(s.cmd)
        events.append(event)
    s=Simulation()
    o=s.advance(stop=True)
    assert not o.enable_mask and not np.any(s.cmd)
    for _ in range(100):
        assert not s.advance(v=.5).enable_mask and not np.any(s.cmd)
    return events

def jobs():
    for profile in plant.MASS_NAMES:
        for gas in [0,150,300]:
            name=f"ground_{profile}_{gas}"
            yield name,dict(profile=profile,gas=gas),23,True,name=="ground_cad_0"
            yield f"vmc_{profile}_{gas}",dict(profile=profile,gas=gas,vmc=True),23,True,name=="ground_cad_0"
            yield f"turn_{profile}_{gas}",dict(profile=profile,gas=gas,vmc=True,transfer=True),23,True,False
    for name,kw in [("soft",dict()),("soft_vmc",dict(vmc=True)),("soft_turn",dict(vmc=True,transfer=True))]:
        yield name,dict(compliant=True,**kw),23,True,False
        base_name=name.replace("soft","native")
        yield base_name,dict(native=True,**kw),23,True,True
    for name,kw in [("native_noise",dict(noise=True)),("native_delay",dict(delay_ticks=1)),
                    ("native_tilt",dict(tilt=4.)),("native_tilt_minus",dict(tilt=-4.)),
                    ("native_split",dict(profile="split",gas=150)),("native_single",dict(profile="single",gas=300))]:
        yield name,dict(native=True,transfer=True,vmc=True,**kw),23,True,False
    for gas in [0,300]:
        yield "bench_"+str(gas),dict(bench=True,gas=gas),23,True,gas==0
    for name,kw in [("tilt_4deg",dict(tilt=4)),("tilt_minus_4deg",dict(tilt=-4)),
            ("surface_mu045",dict(friction=.45)),("half_step",dict(step=.0005)),
            ("sensor_noise",dict(noise=True)),("latency_2ms",dict(delay_ticks=1))]:
        yield name,kw,23,True,False
        yield "vmc_"+name,dict(**kw,vmc=True),23,True,False
        yield "turn_"+name,dict(**kw,vmc=True,transfer=True),23,True,False
    for name,kw in [("gas_150_as_0",dict(gas=150,controller_gas=0)),
            ("gas_300_as_0",dict(gas=300,controller_gas=0)),
            ("single_as_cad",dict(profile="single",controller_profile="cad")),
            ("latency_4ms",dict(delay_ticks=2)),("latency_6ms",dict(delay_ticks=3)),
            ("latency_8ms",dict(delay_ticks=4))]:
        yield name,kw,23,False,name=="gas_150_as_0"

def main():
    checks=geometry()
    faults=protection()
    print("Geometry, unpowered drop, mesh parity and fault injections passed",flush=True)
    results=[]
    tasks=list(jobs())
    workers=int(os.getenv("NORTHSTAR_WORKERS","2"))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for r in pool.map(evaluate,tasks):
            results.append(r)
            print(r["name"],r["seconds"],r["failed_checks"],"hip %.2f pitch %.2f pin %.3f"%(r["peak_hip_nm"],r["max_pitch_deg"],r["peak_pin_mm"]),flush=True)
    required=[r for r in results if r["required"]]
    passed=sum(1 for r in required if not r["failed_checks"])
    report=dict(timestamp_utc=datetime.now(timezone.utc).isoformat(),simulation_only=True,
          source=design.fingerprint(),mujoco=mj.__version__,controller=digest([ROOT/"chassis/src/ns_chassis.c",
          ROOT/"chassis/include/ns_chassis.h",ROOT/"chassis/src/ns_vmc.c",ROOT/"chassis/include/ns_vmc.h",
          ROOT/"bridge.py",ROOT/"simulation.py"]),
          required=len(required),passed=passed,geometry=checks,faults=faults,runs=results)
    (GENERATED/"dynamic_validation.json").write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False),encoding="utf8")
    print(f"Required nonlinear regressions {passed}/{len(required)}. Mismatch probes reported separately.")
    if passed!=len(required):sys.exit(1)
if __name__=="__main__":main()
