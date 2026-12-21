"""Combined drive, yaw, lift and braking exercise. No external support."""
import math
import json
import numpy as np
from simulation import Simulation
from telemetry import as_csv
from trials import combo
from plant import GENERATED
import design


def evaluate(name,kw,cycles,save=False):
    s=Simulation(**kw)
    hist=[]
    clip=0
    peak_pitch=peak_roll=peak_hip=peak_wheel=0
    worst_gap=gap=lost=0
    first_missing=None
    peak_transfer=0.
    for i in range(round(cycles*34/s.dt)):
        v,w,h=combo(i*s.dt)
        o=s.advance(v,w,h)
        clip+=int(bool(o.clipped or s.rpm_clip))
        peak_pitch=max(peak_pitch,abs(math.degrees(s.c.input.pitch)))
        peak_roll=max(peak_roll,abs(math.degrees(s.c.input.roll)))
        peak_hip=max(peak_hip,*map(abs,s.cmd[[0,1,3,4]]))
        peak_wheel=max(peak_wheel,abs(s.cmd[2]),abs(s.cmd[5]))
        gap=gap+1 if s.contact_mask!=3 else 0
        if gap:
            lost+=1
            if first_missing is None:first_missing=i*s.dt
        peak_transfer=max(peak_transfer,abs(o.turn_transfer_n))
        worst_gap=max(worst_gap,gap)
        if i%10==9 or o.fault:
            hist.append(s.telemetry())
        if o.fault:break
    if save:(GENERATED/(name+".csv")).write_bytes(as_csv(hist))
    col=lambda field:np.array([t[field] for t in hist])
    legs=col("length_mm")
    t=(col("time_s")-1.e-7)%34
    def avg(field,a,b):
        values=col(field)[(t>a)&(t<b)]
        return float(values.mean()) if len(values) else None
    metrics=dict(name=name,settings=kw,cycles_requested=cycles,end_s=hist[-1]["time_s"],stop=s.first_stop,
            pitch_abs_deg=peak_pitch,roll_abs_deg=peak_roll,peak_hip_nm=peak_hip,peak_wheel_nm=peak_wheel,
            max_tracking_mm=float(np.max(np.abs(legs-col("target_mm")[:,None]))),
            leg_asymmetry_mm=float(np.max(np.abs(legs[:,0]-legs[:,1]))),
            contact_gap_ms=worst_gap*s.dt*1000,clip_ticks=clip,solver_warnings=sum(int(v.number) for v in s.d.warning),
            ticks_not_dual_contact=lost,first_missing_s=first_missing,peak_transfer_n=peak_transfer,
            max_abs_speed=float(max(abs(col("velocity")))),max_abs_yaw=float(max(abs(col("yaw_rate")))),
            fwd=avg("velocity",5.,6.),rev=avg("velocity",16.,17.),
            fwd_curve=avg("velocity",9,10),reverse_curve=avg("velocity",20,21),
            yaw_left=avg("yaw_rate",9,10),yaw_right=avg("yaw_rate",20,21),
            rest_speed=float(max(abs(col("velocity")[-25:]))),rest_pitch=float(max(abs(col("pitch_deg")[-25:]))),
            torque_rms_nm=np.sqrt(np.mean(col("torque_nm")**2,axis=0)).tolist())
    metrics["screen_ok"]=bool(not s.first_stop and not clip and not metrics["solver_warnings"] and
               metrics["rest_speed"]<.02 and metrics["rest_pitch"]<.4 and metrics["max_tracking_mm"]<12 and
               metrics["pitch_abs_deg"]<7 and metrics["roll_abs_deg"]<3 and not worst_gap and
               metrics["fwd"]>.4 and metrics["rev"]<-.4 and metrics["yaw_left"]>1 and metrics["yaw_right"]<-1)
    return metrics

def main():
    cases=[("combined",{},3),("combined_vmc",dict(vmc=True),3),
           ("combined_turn",dict(vmc=True,transfer=True),3),
           ("combined_split",dict(profile="split",gas=150,noise=True,vmc=True,delay_ticks=1),1),
           ("combined_single",dict(profile="single",gas=300,vmc=True,friction=.45),1)]
    original=list(cases)
    cases.extend([("soft_"+n,dict(**k,compliant=True),c) for n,k,c in original])
    cases.extend([("native_"+n,dict(**k,native=True),c) for n,k,c in original])
    for n,k in (("split",dict(profile="split",gas=150,noise=True,delay_ticks=1)),
                ("single",dict(profile="single",gas=300,friction=.45))):
        for compliant in (False,True):
            cases.append((("soft_" if compliant else "")+n+"_turn",dict(**k,vmc=True,transfer=True,compliant=compliant),1))
        cases.append(("native_"+n+"_turn",dict(**k,vmc=True,transfer=True,native=True),1))
    result=[]
    for n,k,c in cases:
        r=evaluate(n,k,c,save=n in {"combined_vmc","soft_combined_turn","native_combined_turn"})
        print(n,r["screen_ok"],r["contact_gap_ms"],r["ticks_not_dual_contact"],r["clip_ticks"],
              round(r["leg_asymmetry_mm"],3),round(r["peak_hip_nm"],3),flush=True)
        result.append(r)
    (GENERATED/"endurance.json").write_text(json.dumps(dict(simulation_only=True,
                model=design.fingerprint(),runs=result),indent=2,ensure_ascii=False,allow_nan=False),encoding="utf-8")
    # Keep the original strict screen, even for cases where gaps are expected.
    if any(not r["screen_ok"] for r in result):raise SystemExit(1)

if __name__=="__main__":main()
