"""Closed-loop MuJoCo plant using only the board-portable C controller for torque."""
from __future__ import annotations
import math
from collections import deque

import mujoco as mj
import numpy as np

import bridge
import design
import plant
from plant import SIM, SIDES, AXES, RADIUS, TRACK

FAULTS = {1:"配置", 2:"周期异常", 4:"遥控失联", 8:"IMU 失联", 16:"电机反馈",
          32:"欠压", 64:"倾角过大", 128:"超速", 256:"机构范围", 512:"无效数值",
          1024:"轮地接触丢失", 2048:"过温", 4096:"模式或启动条件", 8192:"持续饱和",
          131072:"腿长跟踪偏差"}


def fault_text(value):
    return "、".join(name for bit,name in FAULTS.items() if bit & value)


class Simulation:
    """One instance is owned by the physics thread. No hardware I/O."""
    def __init__(self, profile="cad", gas=0., bench=False, height=.2, tilt=0.,
                 friction=None, step=None, delay_ticks=0, noise=False, seed=20261212,
                 controller_profile=None, controller_gas=None, p19_envelope=True,vmc=False,
                 experiment_model=None,start_angle=None,pitch_bias=0.,transfer=False,compliant=False,native=False):
        self.profile,self.gas,self.bench=profile,gas,bench
        self.vmc=bool(vmc and not bench)
        self.transfer=bool(transfer and not bench)
        self.compliant=compliant
        self.native=native
        self.pitch_bias=pitch_bias
        self.m=m=(experiment_model if experiment_model is not None else
                  plant.model(profile,not bench,gas=gas,friction=friction,dt=step,compliant=compliant,native=native))
        self.d=d=mj.MjData(m)
        self.table=design.schedule(controller_profile or profile, gas if controller_gas is None else controller_gas)
        self.c=c=bridge.Controller(self.table,height,self.vmc,self.transfer)
        self.dt=float(self.table["period_s"])
        self.steps=int(round(self.dt/m.opt.timestep))
        if self.steps<1 or abs(self.dt-self.steps*m.opt.timestep)>1e-8:
            raise ValueError("Control period must be an integer multiple of the physics step")
        self.rng=np.random.default_rng(seed)
        self.noise=noise
        if not isinstance(delay_ticks,int) or delay_ticks<0 or delay_ticks>100:
            raise ValueError("Invalid delay length")
        self.time_delay_ticks=delay_ticks
        self.body=m.body("base_link").id
        self.axes=design.axes(m)
        self.hip_vel=self.axes[[0,1,3,4]]
        self.hip_pos=m.jnt_qposadr[m.actuator_trnid[[0,1,3,4],0]]
        self.wheel_vel=self.axes[[2,5]]
        self.wheel_ids=[m.body(s+"_wheel").id for s in SIDES]
        self.gas_q=[m.joint(n).qposadr[0] for n in plant.GAS_JOINTS]
        self.wheel_geoms={m.geom("contact_"+s+"_wheel").id for s in SIDES}
        self.floor=m.geom("floor").id
        self.initial_angle=0. if bench else (plant.equilibrium(m,height) if start_angle is None else start_angle)
        plant.place(m,d,height,self.initial_angle,pitch=math.radians(tilt),clearance=-.000015)
        self.mode=1 if bench else 2
        self.requested=(0.,0.,height)
        self.actual_mode=self.mode
        self.counter=0
        self.first_stop=None
        self.cmd=np.zeros(6,dtype=float)
        self.contact_mask=0
        self.extra_contacts=[]
        self.last_pitch=0.
        self.last_length=np.zeros(2)
        self.last_yaw=0.
        self.p19_envelope=p19_envelope
        self.rpm_clip=0
        self.fault_overrides={}
        self.read_inputs()
        # Initialize a simulated neutral/GPS history without running uncontrolled physics.
        # A real board must acquire timed input samples and pass its own independent output gate.
        for _ in range(int(.17/self.dt)):
            c.step()
        if c.output.phase!=1:
            raise RuntimeError(f"Simulated arming sequence failed: {fault_text(c.output.fault)}")
        c.input.mode=self.mode
        c.step()
        if c.output.fault:
            raise RuntimeError(f"Initial conditions rejected: {fault_text(c.output.fault)}")
        self.delay=deque([np.array(c.output.torque) for _ in range(delay_ticks)])

    def read_inputs(self):
        d,m,inp=self.d,self.m,self.c.input
        rot=d.xmat[self.body].reshape(3,3)
        self.last_pitch=math.asin(max(-1.,min(1.,-rot[2,0])))
        self.last_yaw=math.atan2(rot[1,0],rot[0,0])
        inp.pitch=self.last_pitch+self.pitch_bias
        inp.roll=math.atan2(rot[2,1],rot[2,2])
        gyro=d.sensordata[:3]
        inp.pitch_rate,inp.yaw_rate=gyro[1],gyro[2]
        inp.hip_q[:]=d.qpos[self.hip_pos]
        inp.hip_rate[:]=d.qvel[self.hip_vel]
        inp.wheel_rate[:]=d.qvel[self.wheel_vel]
        if self.noise:
            inp.pitch+=self.rng.normal(0,.00025)
            inp.pitch_rate+=self.rng.normal(0,.003)
            inp.yaw_rate+=self.rng.normal(0,.003)
            inp.hip_q[:]=np.round(d.qpos[self.hip_pos]/.00038)*.00038
            inp.hip_rate[:]=np.round(d.qvel[self.hip_vel]/.022)*.022
            inp.wheel_rate[:]=np.round(d.qvel[self.wheel_vel]/.00545)*.00545
        # Only the virtual contact interlock uses simulator contact truth.
        contacts=set()
        if d.ncon:
            for g1,g2 in d.contact.geom:
                if g1==self.floor: contacts.add(int(g2))
                if g2==self.floor: contacts.add(int(g1))
        self.contact_mask=sum(1<<i for i,g in enumerate(sorted(self.wheel_geoms)) if g in contacts)
        self.extra_contacts=[m.geom(k).name for k in contacts-self.wheel_geoms]
        inp.supported=int(self.contact_mask==3 and not self.bench)
        inp.velocity_cmd,inp.yaw_cmd,inp.length_cmd=self.requested
        for field,val in self.fault_overrides.items():
            setattr(inp,field,val)

    def advance(self,v=0.,w=0.,height=None,push=0.,stop=False):
        if height is None:
            height=self.requested[2]
        if not all(math.isfinite(float(x)) for x in (v,w,height,push)):
            raise ValueError("Non-finite command")
        self.requested=(0.,0.,height) if stop else (v,w,height)
        if stop:
            self.actual_mode=0
        self.read_inputs()
        self.c.input.mode=self.actual_mode
        o=self.c.step()
        if (o.fault or not self.actual_mode) and self.first_stop is None:
            self.first_stop=dict(time_s=float(self.d.time),code=int(o.fault),reason=fault_text(o.fault) or "用户停止",
                                 voltage_v=float(self.c.input.voltage),pitch_deg=math.degrees(self.last_pitch),
                                 previous_torque_nm=self.cmd.tolist())
        if self.time_delay_ticks:
            self.delay.append(np.array(o.torque))
            self.cmd[:]=self.delay.popleft()
        else:
            self.cmd[:]=o.torque
        if not o.enable_mask:
            self.cmd[:]=0.
        if self.bench:
            self.cmd[2]=self.cmd[5]=0.
        self.rpm_clip=0
        if self.p19_envelope:
            # Provisional P19 at 24 V. No claim of a measured motor map. Never
            # remove braking effort merely because positive drive is limited.
            p=plant.CONFIG["reference"]["M3508_P19_C620"]
            for axis,rate in zip((2,5),self.c.input.wheel_rate):
                if self.cmd[axis]*rate<=0: continue
                rpm=abs(rate)*SIM["wheel_extra_reduction"]*(30/math.pi)
                f=(p["no_load_rpm"]-rpm)/(p["no_load_rpm"]-p["continuous_rpm"])
                cap=max(0.,min(1.,f))*self.c.cfg.wheel_limit
                if abs(self.cmd[axis])>cap:
                    self.cmd[axis]=math.copysign(cap,self.cmd[axis])
                    self.rpm_clip|=1<<axis
        self.d.ctrl[:6]=self.cmd
        # External force only for an explicit, time-limited perturbation experiment.
        self.d.xfrc_applied[self.body,:3]=self.d.xmat[self.body].reshape(3,3)[:,0]*float(push)
        mj.mj_step(self.m,self.d,self.steps)
        # Synchronize the gyro, body poses and contact list to the integrated
        # qpos/qvel before the next sample. No kinematic correction is applied.
        mj.mj_forward(self.m,self.d)
        self.counter+=1
        return o

    def telemetry(self):
        d,m,c=self.d,self.m,self.c
        o=c.output
        mat=d.xmat[self.body].reshape(3,3)
        # Feedback fields are the controller's sample. Truth fields describe
        # the instant after the two physics substeps (one control tick later).
        vels=[]
        for ident in self.wheel_ids:
            buf=np.zeros(6)
            mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_BODY,ident,buf,0)
            vels.append(buf[3:])
        fwd=np.array([math.cos(self.last_yaw),math.sin(self.last_yaw),0.])
        axles=(d.xpos[self.wheel_ids]-d.xpos[self.body])@mat
        lengths=np.hypot(axles[:,0],axles[:,2])
        xy=np.mean(d.xpos[self.wheel_ids],axis=0)[:2]
        ratios=plant.CONFIG["reference"]["M3508_P19_C620"]
        reduction=SIM["wheel_extra_reduction"]
        shaft_speed=d.qvel[self.wheel_vel]*reduction*60/(2*np.pi)
        est_a=self.cmd[[2,5]]/(ratios["output_nm_per_a"]*reduction*SIM["wheel_efficiency"])
        work=[c.virtual_work(side,self.cmd[3*side:3*side+2]) for side in (0,1)]
        return dict(time_s=round(d.time,6), phase=int(o.phase), fault=int(o.fault), fault_text=fault_text(o.fault),
                    mode="bench" if self.bench else "balance", mask=int(o.enable_mask),sat=int(o.clipped),
                    rpm_clip=self.rpm_clip, sample_s=max(0,round(d.time-self.dt,6)),
                    profile=self.profile,gas_n=self.gas, vmc=self.vmc, voltage_v=float(c.input.voltage),
                    transfer=self.transfer,compliant=self.compliant,turn_transfer_n=float(o.turn_transfer_n),
                    native=self.native,tire="native" if self.native else "soft" if self.compliant else "stiff",
                    pitch_deg=math.degrees(self.last_pitch),pitch_sensed_deg=math.degrees(c.input.pitch),
                    roll_deg=math.degrees(c.input.roll),
                    yaw_deg=math.degrees(self.last_yaw), yaw_rate=float(c.input.yaw_rate),
                    requested_mps=self.requested[0], requested_rps=self.requested[1], requested_height_mm=1000*self.requested[2],
                    velocity=float(np.mean(vels,axis=0)@fwd),velocity_est=float(o.filtered_velocity),
                    v_target=float(o.target_velocity), w_target=float(o.target_yaw),
                    travel_error=float(o.position_error), yaw_error=float(o.yaw_error),
                    x_m=float(xy[0]),y_m=float(xy[1]),hip_z_mm=d.xpos[self.body,2]*1000,
                    length_mm=(1000*lengths).tolist(),length_est_mm=(1000*np.array(o.estimated_length)).tolist(),
                    target_mm=1000*o.target_length, spring_mm=(1000*(plant.kin.ZERO_SPRING+d.qpos[self.gas_q])).tolist(),
                    virtual_n=[a[0] for a in work],swing_nm=[a[1] for a in work],leg_angle_rad=[a[2] for a in work],
                    pin_error_mm=1000*float(plant.closure_error(m,d)),contact=int(self.contact_mask),
                    other_contacts=self.extra_contacts,hip_q=c.input.hip_q[:],hip_ref=o.target_q[:],
                    rpm_p19=shaft_speed.tolist(),current_est_a=est_a.tolist(),
                    torque_nm=self.cmd.tolist(),raw_nm=o.raw[:], wheel_radps=c.input.wheel_rate[:],
                    peak_motor_torque_ratio=float(max(abs(self.cmd)/m.actuator_ctrlrange[:6,1])),
                    feedback_mask=int(c.input.feedback_mask), motor_fault_mask=int(c.input.fault_mask),
                    fresh_imu=int(c.input.fresh_imu),fresh_rc=int(c.input.fresh_rc),
                    hip_rate=c.input.hip_rate[:],pitch_rate=c.input.pitch_rate,
                    first_stop=self.first_stop)
