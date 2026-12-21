"""What makes the simulated chassis creep with sticks centred?
Only the PLANT changes. Controller, start pose and commands always remain nominal.
Independent experiments, not a statistical confidence interval.
"""
from __future__ import annotations
import json
import math
from xml.etree import ElementTree as ET
import numpy as np
import plant
import design
from simulation import Simulation
from telemetry import as_csv

def altered(dx=0.,mass=0.,gas=0.,profile="cad",bench=False,compliant=False,native=False):
    root=ET.fromstring(plant.build_xml(profile,not bench,False,gas=gas,compliant=compliant,native=native))
    body=root.find("./worldbody/body[@name='base_link']/inertial")
    com=np.fromstring(body.get("pos"),sep=" ")
    com[0]+=dx/1000
    body.set("pos",plant.fmt(com))
    m=float(body.get("mass"))
    if mass:
        body.set("mass",str(m+mass))
        # Keep the same normalized distribution. This is not a payload pose model.
        for key in ("fullinertia","diaginertia"):
            if body.get(key):
                body.set(key,plant.fmt(np.fromstring(body.get(key),sep=" ")*(m+mass)/m))
    return plant.compile_xml(ET.tostring(root,encoding="unicode"))

def test(dx=0.,mass=0.,bias=0.,gas=0.,vmc=False,save=False):
    m=altered(dx,mass,gas)
    nominal=design.schedule()["points"][2]["angle_rad"]
    actual=plant.equilibrium(m,.2)
    s=Simulation(experiment_model=m,vmc=vmc,start_angle=nominal,pitch_bias=math.radians(bias),
                 gas=gas,controller_gas=0.)
    x0=s.telemetry()["x_m"]
    rows=[];clips=0
    for k in range(round(6/s.dt)):
        o=s.advance()
        clips+=int(bool(o.clipped))
        if k%10==9 or o.fault:rows.append(s.telemetry())
        if o.fault:
            assert o.enable_mask==0 and not np.any(s.cmd)
            break
    if save:
        path=plant.GENERATED/"com_10mm_centered.csv"
        path.write_bytes(as_csv(rows))
    val=lambda name:np.array([r[name] for r in rows])
    dx_mm=1000*(val("x_m")-x0)
    quiet=(val("time_s")>5)
    def avg(key):return float(np.mean(val(key)[quiet])) if np.any(quiet) and not o.fault else None
    return dict(base_dx_mm=dx,base_dm_kg=mass,pitch_sensor_bias_deg=bias,gas_n=gas,vmc=vmc,
                true_equilibrium_leg_deg=math.degrees(actual),
                equilibrium_axle_dx_mm=-200*(math.sin(actual)-math.sin(nominal)),
                end_s=rows[-1]["time_s"],first_stop=s.first_stop,clip_ticks=clips,
                final_axle_dx_mm=float(dx_mm[-1]),max_abs_x_mm=float(np.max(np.abs(dx_mm))),
                peak_speed_mps=float(np.max(np.abs(val("velocity")))),
                mean_last_speed_mps=avg("velocity"),mean_last_pitch_deg=avg("pitch_deg"),
                peak_length_error_mm=float(np.max(np.abs(val("length_mm")-200.))),
                solver_warnings=sum(int(w.number) for w in s.d.warning))
def main():
    cases=[{},*[dict(dx=v,save=v==10) for v in (-20,-10,-5,5,10,20)],
           *[dict(bias=v) for v in (-1.,-.5,.5,1.)],*[dict(mass=v) for v in (-2,2)],
           *[dict(gas=v) for v in (25,50,100,150)],
           dict(dx=10,vmc=True),dict(gas=50,vmc=True),dict(gas=150,vmc=True)]
    results=[]
    for kw in cases:
        r=test(**kw)
        assert not r["solver_warnings"]
        results.append(r)
        print(kw, *(None if x is None else round(x,5) for x in
              [r["end_s"],r["max_abs_x_mm"],r["final_axle_dx_mm"],r["mean_last_speed_mps"],r["mean_last_pitch_deg"],r["peak_length_error_mm"]]),flush=True)
    data=dict(simulation_only=True,source=design.fingerprint(),controller="CAD, 0 N",
              neutral_duration_s=6,start_pose="nominal CAD 200 mm",cases=results)
    (plant.GENERATED/"sensitivity.json").write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False),encoding="utf-8")
if __name__=="__main__":main()
