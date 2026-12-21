"""Northstar transfer experiments. The C side always receives the same nominal schedule."""
from dataclasses import dataclass
import json
import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

import design
import plant
from simulation import Simulation

SOURCE=json.loads((plant.ROOT/"config/as_built.json").read_text(encoding="utf-8"))
SPEC=SOURCE["simulation"]
REPORT=SOURCE["reported"]
PROFILE=SPEC["profile"]
GAS=SPEC["controller_gas_n_per_side"]
A,B=SOURCE["cad_inference"]["wheel"]["ratio_abs"]
RATIO=A/B
STOCK=3591/187
SPRING_REF=SPEC["spring_reference_mm"]-1000*plant.kin.ZERO_SPRING
EXTRA=(REPORT["with_connectors_g_per_side"]-REPORT["moving_g_per_side"])/1000
SIDE_KG=REPORT["moving_g_per_side"]/1000
WHEELS=[2,5]


@dataclass(frozen=True)
class Case:
    name: str
    title: str
    left_n: float=GAS
    right_n: float=GAS
    gradient: float=0.                 # N per mm compression
    connector_share: float=0.
    base_shift_mm: float=0.
    payload_kg: float=0.               # about current base COM
    pitch_bias_deg: float=0.
    friction: float=plant.SIM["friction"]
    delay_ticks: int=0
    lag_ms: float=0.
    wheel_gain: float=1.
    inertia_scale: float=1.
    true_ratio: float=RATIO
    read_ratio: float=RATIO
    noise: bool=False
    seed: int=20261213

CASES={e.name:e for e in (
    Case("measured","实测单腿 · 推定轮速比"),
    Case("stock_read","错用 P19 转速换算",read_ratio=STOCK),
    Case("stock_both","错用 P19 转速与转矩",read_ratio=STOCK,wheel_gain=RATIO/STOCK),
    Case("spring_lr","左 285 N · 右 315 N",left_n=285,right_n=315),
    Case("spring_hi","两侧均为 330 N",left_n=330,right_n=330),
    Case("spring_curve","每压缩 1 mm 增加 0.8 N",gradient=.8),
    Case("moving","连接件全部随腿运动",connector_share=1),
    Case("com","基座重心前移 5 mm",base_shift_mm=5),
    Case("imu","IMU 安装偏差 +0.3°",pitch_bias_deg=.3),
    Case("delay2","额外指令延迟 2 ms",delay_ticks=1),
    Case("delay4","额外指令延迟 4 ms",delay_ticks=2),
    Case("delay6","额外指令延迟 6 ms",delay_ticks=3),
    Case("lag","电机一阶滞后 2 ms",lag_ms=2),
    Case("lag_delay","指令延迟 2 ms + 一阶滞后 2 ms",delay_ticks=1,lag_ms=2),
    Case("inertia","轮端附加惯量 × 1.5",inertia_scale=1.5),
    Case("noise","IMU 噪声与关节量化",noise=True),
)}


def model(case,bench,native=True,compliant=False):
    xml=plant.build_xml(PROFILE,not bench,False,gas=GAS,friction=case.friction,
                        native=native,compliant=compliant)
    root=ET.fromstring(xml)
    assign=plant.get_mass_profile(PROFILE)
    assert all(abs(sum(m for k,m in assign.items() if k.startswith(s+"_"))-SIDE_KG)<1.e-6
               for s in plant.SIDES), "Check the single-leg mass definition"
    add=case.connector_share*EXTRA
    for body in root.findall(".//body"):
        name=body.get("name")
        item=body.find("inertial")
        if item is None:continue
        mass=float(item.get("mass"))
        if name=="base_link":
            fac=1+(case.payload_kg-2*add)/mass
            p=np.fromstring(item.get("pos"),sep=" ")
            p[0]+=case.base_shift_mm*.001
            item.set("pos",plant.fmt(p))
        elif name in assign and name.startswith(("left_","right_")):
            fac=1+add/SIDE_KG
        else:continue
        if fac!=1:
            item.set("mass",str(fac*mass))
            item.set("fullinertia",plant.fmt(fac*np.fromstring(item.get("fullinertia"),sep=" ")))
        if name.endswith("_wheel"):
            j=body.find("joint")
            j.set("armature",str(float(j.get("armature"))*case.inertia_scale))
    for side,f in zip(plant.SIDES,(case.left_n,case.right_n)):
        gas=root.find(f"./actuator/general[@name='{side}_spring_rod_joint_gas']")
        gas.set("biasprm",plant.fmt([f+case.gradient*SPRING_REF,-1000*case.gradient,0]))
    motors=root.findall("./actuator/motor")
    assert len(motors)==6
    for index,drive in enumerate(motors):
        if case.lag_ms or (index in WHEELS and case.wheel_gain!=1.):
            drive.tag="general"
            if case.lag_ms:
                drive.set("dyntype","filterexact")
                drive.set("dynprm",str(case.lag_ms*.001))
            if index in WHEELS:drive.set("gainprm",str(case.wheel_gain))
    m=plant.compile_xml(ET.tostring(root,encoding="unicode"))
    assert abs(m.body_mass.sum()-SPEC["nominal_mass_kg"]-case.payload_kg)<1.e-5
    return m


class TransferSim(Simulation):
    """A controller never receives the randomized plant's equilibrium or true wheel speed."""
    def __init__(self,case=CASES["measured"],bench=False,vmc=True,transfer=True,
                 native=True,compliant=False):
        self.case=case
        m=model(case,bench,native,compliant)
        a=design.schedule(PROFILE,GAS)["points"][2]
        assert abs(a["length_m"]-.2)<1.e-8
        super().__init__(profile=PROFILE,gas=GAS,bench=bench,noise=case.noise,seed=case.seed,
                         controller_profile=PROFILE,controller_gas=GAS,experiment_model=m,
                         vmc=vmc,transfer=transfer,delay_ticks=case.delay_ticks,p19_envelope=False,
                         start_angle=a["angle_rad"],pitch_bias=math.radians(case.pitch_bias_deg),
                         native=native,compliant=compliant)
        if case.lag_ms:
            # All trials start from a static hold, not from unpowered motion.
            assert m.na==6
            self.d.act[m.actuator_actadr[:6]]=self.c.output.torque[:]
            mj.mj_forward(m,self.d)

    def read_inputs(self):
        super().read_inputs()
        # Logical shaft signs only. No CAN or hardware polarity is inferred here.
        rpm=self.d.qvel[self.wheel_vel]*(30/math.pi)*self.case.true_ratio
        self.rotor=np.rint(rpm)
        self.c.input.wheel_rate[:]=self.rotor*(math.pi/30)/self.case.read_ratio

    def telemetry(self):
        row=super().telemetry()
        del row["rpm_p19"],row["current_est_a"]
        row.update(sim2real=True,ratio=self.case.true_ratio,read_ratio=self.case.read_ratio,
                   rotor_rpm=self.rotor.tolist(),wheel_output_rpm=(self.d.qvel[self.wheel_vel]*30/math.pi).tolist(),
                   motor_force_nm=self.d.actuator_force[:6].tolist(),gas_actual_n=self.d.actuator_force[6:8].tolist(),
                   plant_mass_kg=float(self.m.body_mass.sum()),lag_ms=self.case.lag_ms,
                   transport_ms=self.time_delay_ticks*self.dt*1.e3)
        return row
