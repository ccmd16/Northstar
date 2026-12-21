"""Closed-loop software-in-the-loop test with independently encoded CAN byte streams.
Hardware transport is absent. IDs, signs, protocol ranges and latency are test vectors.
"""
from __future__ import annotations

import ctypes as ct
import json
import math
import os
import struct
import hashlib

import numpy as np
import mujoco as mj

from bridge import F,U,Cfg,Input,Output
from build_chassis import BUILD,SOURCES,FLAGS,run
from simulation import Simulation
from plant import GENERATED
from validate import commands

def build():
    BUILD.mkdir(exist_ok=True)
    files=[BUILD.parent/"chassis"/p for p in [*SOURCES,"tests/virtual_bus.c"]]+sorted((BUILD.parent/"chassis/include").glob("*.h"))
    fingerprint=hashlib.sha256(b"".join(p.read_bytes() for p in files)).hexdigest()
    name="bus_fixture_"+fingerprint[:12]+(".dll" if os.name=="nt" else ".so")
    flags=["-static-libgcc","-Wl,--export-all-symbols"] if os.name=="nt" else ["-fPIC","-lm"]
    run(os.environ.get("CC","gcc"),*FLAGS,*SOURCES,"tests/virtual_bus.c","-shared",*flags,"-o","../build/"+name)
    lib=ct.CDLL(str(BUILD/name))
    lib.fixture_open.argtypes=[F,ct.c_int,F]
    lib.fixture_open.restype=ct.c_int
    lib.fixture_tick.argtypes=[ct.POINTER(Cfg),ct.POINTER(Input),ct.POINTER(Output),U,ct.c_void_p,U,ct.c_void_p]
    lib.fixture_tick.restype=U
    return lib,fingerprint

def quant(value,full,bits):
    if abs(value)>full:raise ValueError("test fixture range exceeded")
    return round((value+full)*((1<<bits)-1)/(2*full))

def cycle(lib,bench=False,mirrored=True,extra=1.,dropped=None,duration=23,vmc=False,transfer=False):
    sim=Simulation(bench=bench,vmc=vmc,transfer=transfer)
    c=sim.c
    assert lib.fixture_open(.2,int(mirrored),extra)
    rx=ct.create_string_buffer(48)
    tx=ct.create_string_buffer(40)
    signs=[1,1,1]+([-1,-1,-1] if mirrored else [1,1,1])
    tstamp=0xfffea000
    reference=ct.byref(c.cfg)
    out=ct.byref(c.output)
    snapshot=ct.byref(c.input)
    enc=np.zeros(2)
    prev=0
    stages=[]
    peak=np.zeros(6)
    feedback_peak=np.zeros(6)
    hist=[]
    for k in range(-81,int(duration/sim.dt)+3):
        s=sim
        stop=k>=int(duration/s.dt)
        v,w,h,push=commands(max(0.,s.d.time+1e-9),bench)
        # Keep the operator neutral until all acknowledgements are received.
        # Once active, deliberately request motion during the suspended test.
        if stop or k<=0:v=w=0.
        s.requested=(v,w,h)
        s.read_inputs()
        sample=c.input
        sample.mode=0 if k< -1 or stop else s.mode
        for idx,axis in enumerate((0,1,3,4)):
            sign=signs[axis]
            status=(prev>>axis)&1
            p=quant(sign*sample.hip_q[idx],12.5,16)
            dq=quant(sign*sample.hip_rate[idx],30.,12)
            tau=quant(sign*s.cmd[axis],50.,12)
            struct.pack_into(">BHBHBB",rx,8*axis,(status<<4)|(idx+1),p,dq>>4,((dq&15)<<12)|tau,29,30)
        for i,axis in enumerate((2,5)):
            rotor=signs[axis]*sample.wheel_rate[i]*(3591/187)*extra
            enc[i]+=rotor*s.dt/(2*math.pi)*8192
            struct.pack_into(">HhhBB",rx,8*axis,round(enc[i])&8191,round(rotor*30/math.pi),0,32,0)
        sample.hip_q[:]=[float("nan")]*4
        sample.hip_rate[:]=[float("nan")]*4
        sample.wheel_rate[:]=[float("nan")]*2
        mask=63 if dropped is None or k<300 else 63^(1<<dropped)
        bits=lib.fixture_tick(reference,snapshot,out,tstamp,rx,mask,tx)
        assert bits!=0xffffffff
        gate,nframes=bits&255,(bits>>8)&255
        if not stages or gate!=stages[-1]:stages.append(gate)
        prev=0
        tstamp=(tstamp+2000)&0xffffffff
        o=c.output
        if gate==3:
            assert dropped is not None and o.fault&16, (k,gate,o.fault)
            assert nframes==5 and tx.raw[:8]==bytes(8)
            assert all(tx.raw[i*8+7]==253 for i in range(1,5))
            return dict(drop_axis=dropped,fault=int(o.fault),off_ms=(k-300)*2,stages=stages)
        if gate==1:
            assert not k>=0 and nframes==5 and not any(tx.raw[:8])
            assert all(tx.raw[i*8+7]==252 for i in range(1,5))
            prev=27
            continue
        if gate in (0,4):
            assert nframes==5 and not any(tx.raw[:8]) and not o.enable_mask
            assert all(tx.raw[i*8+7]==253 for i in range(1,5))
            if stop and gate==0:
                assert bits>>24
                break
            continue
        assert gate==2 and k>=0 and not stop and nframes==5
        prev=27
        applied=np.zeros(6)
        for i,axis in enumerate((2,5)):
            raw=struct.unpack_from(">h",tx,i*2)[0]
            applied[axis]=signs[axis]*raw/16384*20*.3*extra
        for i,axis in enumerate((0,1,3,4)):
            word=int.from_bytes(tx.raw[(i+1)*8:(i+2)*8],"big")
            assert (word>>12)&0xffffff==0
            applied[axis]=signs[axis]*((word&4095)*100/4095-50)
        if bench:assert applied[2]==applied[5]==0.
        peak=np.maximum(peak,np.abs(applied))
        feedback_peak=np.maximum(feedback_peak,np.abs(applied-o.torque))
        s.d.ctrl[:6]=applied
        s.cmd[:]=applied
        s.d.xfrc_applied[s.body,:3]=s.d.xmat[s.body].reshape(3,3)[:,0]*push
        mj.mj_step(s.m,s.d,s.steps)
        mj.mj_forward(s.m,s.d)
        if k%10==9:
            s.read_inputs()
            r=s.telemetry()
            hist.append([r["time_s"],r["velocity"],r["yaw_rate"],r["pitch_deg"],*r["length_mm"],r["target_mm"]])
    assert stages==[0,1,2,4,0] and len(hist)==round(duration*50),(stages,len(hist))
    assert np.max(feedback_peak[[0,1,3,4]])<=.0123
    assert np.max(feedback_peak[[2,5]])<=.00019*extra
    trace=np.asarray(hist)
    v=trace[:,1]; w=trace[:,2]; t=trace[:,0]
    avg=lambda a,x,y:float(np.mean(a[(t>x)&(t<y)]))
    metrics=dict(bench=bench,mirror=mirrored,extra=extra,vmc=vmc,transfer=transfer,stages=stages,peak_nm=peak.tolist(),
        max_pack_error_nm=feedback_peak.tolist(),peak_pitch_deg=float(np.max(abs(trace[:,3]))),
        max_leg_error_mm=float(np.max(np.abs(trace[:,4:6]-trace[:,6,None]))),
        forward_mps=avg(v,3.4,4.4),reverse_mps=avg(v,9.4,10.4),
        left_radps=avg(w,14.,14.9),right_radps=avg(w,17.5,18.4),
        last_velocity=float(np.max(np.abs(v[-25:]))),frames=int(duration/sim.dt)*11)
    assert metrics["peak_pitch_deg"]<6 and metrics["last_velocity"]<.03 and metrics["max_leg_error_mm"]<12
    if not bench:
        assert metrics["forward_mps"]>.2 and metrics["reverse_mps"]<-.2 and metrics["left_radps"]>.6 and metrics["right_radps"]<-.6
    return metrics

if __name__=="__main__":
    lib,fingerprint=build()
    data=[]
    for kw in ({},{"bench":True},{"extra":2.,"mirrored":False},{"vmc":True},
               {"vmc":True,"transfer":True},*[dict(dropped=i) for i in range(6)]):
        report=cycle(lib,**kw)
        print(kw,report["stages"],report.get("off_ms",report.get("max_leg_error_mm")),flush=True)
        data.append(report)
    (GENERATED/"virtual_bus.json").write_text(json.dumps(dict(software_only=True,
        fixture_fingerprint=fingerprint,control_hz=500,stream=data),indent=2),encoding="utf8")
