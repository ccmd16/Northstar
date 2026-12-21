"""Offline cross-check for near-hip encoder zero and polarity from 3+ measured poses.
Coordinates are signed mm relative to each coaxial hip in the BODY frame.
Never talks to hardware and never modifies deployment settings.
"""
from __future__ import annotations

import csv
import json
import math
import argparse
from pathlib import Path
import numpy as np
from mechanism import pose,solve_difference,ROOT
from plant import SIM

FIELDS="side,pose_id,x_forward_mm,z_down_mm,raw_217_rad,raw_117_rad,ratio_217,ratio_117".split(",")

def inspect(rows):
    if len(rows)<3 or len({r["pose_id"] for r in rows})!=len(rows):raise ValueError("Use at least three distinct poses per side")
    x,z,r0,r1,t0,t1=np.array([[float(row[k]) for k in FIELDS[2:]] for row in rows]).T
    if not np.all(np.isfinite([x,z,r0,r1,t0,t1])) or min(z)<=0:raise ValueError("Invalid geometry or encoder")
    if min(np.min(t0),np.min(t1))<=0 or np.ptp(t0)>1e-6 or np.ptp(t1)>1e-6:raise ValueError("Provide fixed positive ratios")
    h=np.hypot(x,z)
    if min(h)<min(SIM["height_grid_mm"])-.01 or max(h)>max(SIM["height_grid_mm"])+.01:
        raise ValueError("Measure only in the geometric study range and within physical limits")
    angles=np.arctan2(-x,z)
    target=[pose(length/1000,angle) for length,angle in zip(h,angles)]
    report={"candidates_only":True,"points":len(rows),"axes":{}}
    qs=[]
    for name,raw,ratio in (("arm217",r0,t0[0]),("arm117",r1,t1[0])):
        ideal=np.array([p[name] for p in target])
        if np.ptp(ideal)<.1:raise ValueError("Insufficient variation to determine sign for "+name)
        options=[]
        for sign in (1,-1):
            zero=np.mean(raw-ratio*sign*ideal)
            q=sign*(raw-zero)/ratio
            rms=np.sqrt(np.mean((q-ideal)**2))
            options.append((float(rms),sign,float(zero),q))
        options.sort(key=lambda x:x[0])
        fit,other=options
        if other[0]-fit[0]<.03 or fit[0]>.04:
            raise ValueError("Ambiguous or inconsistent sign / ratio / pose for "+name)
        qs.append(fit[3])
        report["axes"][name]=dict(sign=fit[1],zero_rad=fit[2],rms_deg=math.degrees(fit[0]),
                                      opposite_rms_deg=math.degrees(other[0]))
    errs=[]
    for a,b,xm,zm in zip(qs[0],qs[1],x,z):
        result=solve_difference(b-a)
        angle=result["angle"]+a
        dx=-1000*result["length"]*math.sin(angle)-xm
        dz=1000*result["length"]*math.cos(angle)-zm
        errs.append(math.hypot(dx,dz))
    report["max_axle_residual_mm"]=max(errs)
    report["pose_residuals_mm"]=dict(zip([row["pose_id"] for row in rows],errs))
    if max(errs)>5:raise ValueError("Measured axle residual above the 5 mm diagnostic screen")
    return report

def process(rows):
    if not rows or any(r.get("side") not in ("L","R") for r in rows):raise ValueError("Supply L and R side measurements")
    return {side:inspect([r for r in rows if r["side"]==side]) for side in ("L","R")}

def self_test():
    records=[]
    for side,sign in (("L",1),("R",-1)):
        for i,(length,angle) in enumerate(((.18,.22),(.2,.15),(.23,.12),(.24,.23))):
            q=pose(length,angle)
            vals=(side,str(i),-1000*length*math.sin(angle),1000*length*math.cos(angle),
                  .7+sign*q["arm217"],-.3-2*sign*q["arm117"],1.,2.)
            records.append(dict(zip(FIELDS,vals)))
    out=process(records)
    for key,sign in (("L",1),("R",-1)):
        assert out[key]["axes"]["arm217"]["sign"]==sign
        assert out[key]["axes"]["arm117"]["sign"]==-sign
        assert abs(out[key]["axes"]["arm217"]["zero_rad"]-.7)<1e-6
        assert out[key]["max_axle_residual_mm"]<1e-5
    for invalid in (records[:2],records*2,records[:-1]+[dict(records[-1],raw_117_rad=2.5)]):
        try:process(invalid)
        except ValueError:continue
        raise AssertionError("Invalid calibration unexpectedly accepted")
    print("Synthetic left/right signs, zero, 2:1 ratios, forward check and corrupt poses passed")

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("file",type=Path,nargs="?")
    ap.add_argument("--self-test",action="store_true")
    args=ap.parse_args()
    if args.self_test:self_test()
    elif args.file:
        with args.file.open(encoding="utf-8-sig",newline="") as f:rows=list(csv.DictReader(f))
        print(json.dumps(process(rows),indent=2,allow_nan=False))
    else:ap.error("supply a CSV file or --self-test")
