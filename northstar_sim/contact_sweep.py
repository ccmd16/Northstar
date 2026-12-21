"""Resolve short gaps at physics rate, independent of the controller contact screen."""
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor

import mujoco as mj
import numpy as np

import design
from endurance import combo
from plant import GENERATED
from simulation import Simulation


def run(task):
    contact, mode, step = task
    s = Simulation(step=step, native=contact=="native", compliant=contact=="soft",
                   vmc=mode!="lqr", transfer=mode=="turn")
    m, d = s.m, s.d
    ids = sorted(s.wheel_geoms)
    where = {g:i for i,g in enumerate(ids)}
    assert m.geom(s.floor).type[0]==mj.mjtGeom.mjGEOM_PLANE
    assert abs(d.geom_xpos[s.floor,2]) < 1e-12 and abs(d.geom_xmat[s.floor,8]-1)<1e-12
    for idx, g in enumerate(ids):
        assert m.geom(g).type[0]==mj.mjtGeom.mjGEOM_CYLINDER
        assert m.geom(g).name==("contact_left_wheel","contact_right_wheel")[idx]
    size = [m.geom_size[g] for g in ids]
    # Integrate mj_step one physics substep at a time only in this independent
    # probe. Use identical torque, external forces, control rate and controller
    # sampling. mj_step calls mj_forward before integration, so d.contact and
    # geom_xpos refer to the beginning of that substep on implicitfast.
    assert m.opt.integrator==mj.mjtIntegrator.mjINT_IMPLICITFAST
    count=s.steps
    assert round(count*step,8)==round(s.dt,8)
    original=mj.mj_step
    force = np.zeros(6)
    gap=longest=lost=ctrl_lost=touch_zero=both_off=0
    sides=[0,0]
    clearance=[-1.,-1.]
    peak_normal=[0.,0.]
    first_gap=None
    impulse=[0.,0.]
    def every_tick(model,data,nstep):
        nonlocal gap,longest,lost,first_gap,touch_zero,both_off
        assert model is m and data is d and count==nstep
        for _ in range(count):
            t=float(data.time)
            original(model,data)
            seen=0
            normal=[0.,0.]
            for i,c in enumerate(data.contact):
                a,b = c.geom
                if a==s.floor: g=b
                elif b==s.floor: g=a
                else: continue
                if g not in where: raise ValueError(f"Unexpected contact {g}")
                j=where[g]
                seen|=1<<j
                mj.mj_contactForce(model,data,i,force)
                normal[j]+=float(force[0])
            if seen!=3:
                lost+=1
                gap+=1
                if first_gap is None:first_gap=t
                longest=max(longest,gap)
                if not seen:both_off+=1
            else:
                gap=0
                if min(normal)<=1e-6:touch_zero+=1
            for j,g in enumerate(ids):
                r,w=size[j][0:2]
                z=abs(float(data.geom_xmat[g,8]))
                dist=float(data.geom_xpos[g,2])-r*math.sqrt(max(0,1-z*z))-w*z
                clearance[j]=max(clearance[j],float(dist)*1000)
                if not (seen & (1<<j)):sides[j]+=1
                peak_normal[j]=max(peak_normal[j],normal[j])
                impulse[j]+=normal[j]*step
    # Local process only. No code or integrator setting changed in Simulation.
    mj.mj_step=every_tick
    try:
        for i in range(round(34/s.dt)):
            s.advance(*combo(i*s.dt))
            ctrl_lost+=int(s.contact_mask!=3)
            if s.first_stop:break
    finally:
        mj.mj_step=original
    elapsed=float(s.d.time)
    out=dict(contact=contact, mode=mode, step_ms=step*1000, duration_s=round(elapsed,5),
             faults=s.first_stop, warnings=sum(int(x) for x in d.warning.number),
             physics_missing=lost, missing_left_right=sides, both_missing=both_off,
             first_s=first_gap, missing_total_ms=1000*lost*step, longest_ms=1000*longest*step,
             zero_load_while_touching_ms=touch_zero*step*1000, ctrl_missing=ctrl_lost,
             max_signed_clearance_mm=clearance, peak_normal_n=peak_normal,
             mean_normal_n=[v/elapsed for v in impulse])
    if s.first_stop or out["warnings"] or abs(sum(out["mean_normal_n"])-float(m.body_mass.sum())*9.81)>1.:
        raise RuntimeError(out)
    return out


if __name__=="__main__":
    tasks=[(kind,mode,dt) for kind,mode in (("stiff","lqr"),("stiff","vmc"),("stiff","turn"),
                                             ("soft","turn"),("native","turn"))
           for dt in (.001,.0005,.00025)]
    with ProcessPoolExecutor(max_workers=int(os.getenv("NORTHSTAR_WORKERS","2"))) as pool:
        out=[]
        for r in pool.map(run,tasks):
            print(r["contact"],r["mode"],r["step_ms"],r["missing_total_ms"],r["longest_ms"],
                  round(max(r["max_signed_clearance_mm"]),5),r["ctrl_missing"],flush=True)
            out.append(r)
    report=dict(simulation_only=True,model=design.fingerprint(),runs=out)
    (GENERATED/"contact_sweep.json").write_text(json.dumps(report,indent=2,allow_nan=False),encoding="utf-8")
