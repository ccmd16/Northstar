"""Check virtual-work mapping against the independent circle-intersection linkage."""
import ctypes as ct
import json
import numpy as np

import bridge
import design
import mechanism as kin
from plant import GENERATED

def verify():
    c=bridge.Controller(design.schedule(),.2)
    pair=bridge.F*2
    leg=bridge.Leg()
    errors=[]
    rng=np.random.default_rng(2026)
    for mm in range(170,261):
        for angle in (-.15,.0,.3):
            q=kin.pose(mm/1000,angle)
            pos=[q["arm217"],q["arm117"]]
            dq=rng.uniform(-2,2,2)
            assert c.lib.ns_vmc_state(ct.byref(c.cfg),pair(*pos),pair(*dq),ct.byref(leg))
            step=1.e-6
            exact=[]
            for sign in (-1,1):
                a,b=pos+sign*step*dq
                p=kin.solve_difference(b-a)
                exact.append([p["length"],a+p["angle"]])
            true_rate=np.subtract(exact[1],exact[0])/(2*step)
            f,m=rng.uniform(-140,140),rng.uniform(-8,8)
            tau=pair()
            assert c.lib.ns_vmc_torque(ct.byref(leg),f,m,tau)
            fs,ms=bridge.F(),bridge.F()
            assert c.lib.ns_vmc_force(ct.byref(leg),tau,ct.byref(fs),ct.byref(ms))
            errors.append([abs(leg.length*1000-mm),abs(leg.angle-angle),
                           abs(np.dot(tau,dq)-f*leg.dlength-m*leg.dangle),
                           abs(np.dot(tau,dq)-np.dot([f,m],true_rate)),abs(fs.value-f),abs(ms.value-m)])
    assert not c.lib.ns_vmc_state(ct.byref(c.cfg),pair(0,2),pair(),ct.byref(leg))
    assert not c.lib.ns_vmc_torque(ct.byref(leg),10.,0.,tau)
    peaks=np.max(errors,axis=0)
    report=dict(valid_poses=len(errors),out_of_range_rejected=True,
            max_error=dict(zip(["length_mm","angle_rad","virtual_work_w","fk_power_w","force_n","swing_nm"],peaks.tolist())))
    print(report)
    assert np.all(peaks<[.005,.00001,.00002,.04,.00005,.000005])
    (GENERATED/"vmc_validation.json").write_text(json.dumps(report,indent=2),encoding="utf-8")

if __name__=="__main__":verify()
