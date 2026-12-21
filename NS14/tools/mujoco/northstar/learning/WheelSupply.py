"""两轮共用的上游电源与超容模型。未挂接电表时，训练和驾驶沿用原来的行为。"""
import ctypes as ct
from dataclasses import dataclass
import math

import numpy as np

from NorthstarEnv import Episode
from WbrMotorTelemetry import WbrMotorTelemetry


@dataclass(frozen=True)
class Supply:
    voltage: float = 24.
    source_w: float = 240.
    extra_a: float = 0.
    charge_a: float = 10.
    capacity_j: float = 2000.
    start: float = 1.
    efficiency: float = .95
    curve: bool = False

    def __post_init__(self):
        if not (0. < self.voltage < math.inf and self.source_w > 0. and self.extra_a >= 0.
                and 0. <= self.charge_a < math.inf and 0. <= self.capacity_j < math.inf
                and 0. <= self.start <= 1. and 0. < self.efficiency <= 1.):
            raise ValueError("无效的仿真供电参数")


class Meter(ct.Structure):
    # 与 WheelSupply.h 保持同序。上游能量和回充能量按母线侧计，储能按电容侧计。
    _fields_ = [("k", ct.c_double*6)] + [(name, ct.c_double) for name in """
        ratio torquePerAmp voltage sourceW extraA chargeA capacityJ energyJ efficiency driveCurve
        steps requestW outputW drawW peakRequestW peakOutputW peakDrawW peakSourceW peakShaftW peakHipW
        outputJ sourceJ drawJ chargeJ lackJ lowJ hipJ hipSq wheelSq peakHipNm peakWheelNm
        aboveMs shortMs curveMs idleMs excessJ peakFreeW initialJ
        """.split()] + [("motorSq", ct.c_double*6)]

    def report(self):
        if not self.steps:
            raise ValueError("该试验没有物理采样")
        duration = self.steps*.001
        if self.idleMs:
            raise ValueError("空转损耗已超供电范围，当前估算不适用")
        if abs(self.outputJ+self.chargeJ-self.sourceJ-self.drawJ) > 1e-5:
            raise ArithmeticError("母线侧能量不守恒")
        expected = self.initialJ+self.chargeJ*self.efficiency-self.drawJ/self.efficiency
        if abs(expected-self.energyJ) > 1e-5 or not 0. <= self.lowJ <= self.energyJ <= self.capacityJ:
            raise ArithmeticError("超容储能收支或上下界不符")
        return dict(duration_s=duration, peak_request_w=self.peakRequestW, peak_demand_w=self.peakFreeW,
                    peak_w=self.peakOutputW, mean_w=self.outputJ/duration, peak_bus_a=self.peakOutputW/self.voltage,
                    source_peak_w=self.peakSourceW, source_j=self.sourceJ, wheel_j=self.outputJ,
                    above_ms=int(self.aboveMs), short_ms=int(self.shortMs), curve_ms=int(self.curveMs),
                    excess_j=self.excessJ, unmet_j=self.lackJ, cap_peak_w=self.peakDrawW, cap_out_j=self.drawJ,
                    charge_in_j=self.chargeJ, minimum_j=self.lowJ, remaining_j=self.energyJ,
                    wheel_peak_nm=self.peakWheelNm, wheel_rms_a=math.sqrt(self.wheelSq/(2*self.steps))/self.torquePerAmp,
                    hip_rms_nm=math.sqrt(self.hipSq/(4*self.steps)), hip_peak_nm=self.peakHipNm,
                    hip_mechanical_peak_w=self.peakHipW, hip_positive_j=self.hipJ)


class Plant:
    def __init__(self, car):
        self.lib = car.lib
        wheel = car.vehicle.config["wheel_motor"]
        self.telemetry = WbrMotorTelemetry(car.m, wheel["output_nm_per_a"], wheel["reduction"])
        if (self.lib.WsSize() != ct.sizeof(Meter) or car.m.opt.timestep != .001 or
                [axis[1] for axis in self.telemetry.axes] != list(range(6)) or
                not np.array_equal(car.m.actuator_gear[:, 0], np.ones(6))):
            raise ValueError("检查仿真步长、力矩方向和电表数据格式")

    def meter(self, spec):
        model = self.telemetry
        capacity = spec.capacity_j if spec.extra_a > 0. else 0.
        initial = spec.start*capacity
        return Meter((ct.c_double*6)(*model.coefficients), model.reduction, model.torquePerAmpNm,
                     spec.voltage, spec.source_w, spec.extra_a, spec.charge_a, capacity,
                     initial, spec.efficiency, float(spec.curve), lowJ=initial, initialJ=initial)

    def start(self, snapshot, spec):
        env = Episode(snapshot.car).restore(snapshot)
        env.meter = self.meter(spec)
        return env
