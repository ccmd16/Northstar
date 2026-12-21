"""核对轮端估算、独立储能、充放电边界和零干预轨迹。"""
import argparse
import ctypes as ct
from pathlib import Path

import numpy as np

from NorthstarEnv import DEFAULT, Episode, fleet, mj
from WheelSupply import Plant, Supply


def check(car):
    plant = Plant(car)
    origin = Episode(car).reset()
    if origin.advance(2100):
        raise RuntimeError("站稳前仿真报错")
    test = Episode(car).restore(origin)
    d = test.data
    wheel = [2, 5]
    dof = [plant.telemetry.axes[i][2] for i in wheel]
    rng = np.random.default_rng(1213)
    peak_error = 0.

    def apply(meter, torque):
        d.ctrl[wheel] = torque
        car.lib.WsApply(ct.byref(meter), d._address)

    unlimited = plant.meter(Supply(source_w=np.inf))
    for _ in range(160):
        d.qvel[dof] = rng.uniform(-75, 75, 2)
        torque = rng.uniform(-5.2, 5.2, 2)
        d.ctrl[wheel] = torque
        mj.mj_forward(car.m, d)
        expected = sum(max(0., w["electrical_power_estimate_w"]) for w in plant.telemetry.snapshot(d)["wheels"])
        apply(unlimited, torque)
        peak_error = max(peak_error, abs(unlimited.outputW-expected))
        np.testing.assert_array_equal(d.ctrl[wheel], torque)
    assert peak_error < 1e-8

    d.qvel[dof] = [-55., 55.]
    mj.mj_forward(car.m, d)
    # 固定驱动需求，混合充放电，从很少的电量起步核对末尾不足一个物理步的情况。
    for rate in (0., 10.):
        partial = plant.meter(Supply(extra_a=20., charge_a=rate, start=.0001))
        apply(partial, [-5., 5.])
        assert partial.energyJ < 1e-6 and abs(partial.drawJ-.19) < 1e-7
        # 共同倍率用二分法求下界，上一毫秒可能留下极少量可用储能。
        remaining_w = partial.energyJ*partial.efficiency/.001
        apply(partial, [-5., 5.])
        assert partial.peakSourceW <= 240. and partial.outputW <= 240.+remaining_w+1e-9
        previous = partial.energyJ
        apply(partial, [0., 0.])
        charged = min(rate*partial.voltage, 240.-partial.outputW)*.001
        assert abs(partial.chargeJ-charged) < 1e-9 and (partial.energyJ > previous) == bool(rate)
        partial.report()
    for voltage in (22., 24., 26.):
        for rate in (0., 5., 10., 20.):
            meter = plant.meter(Supply(voltage=voltage, extra_a=rate))
            for _ in range(200):
                apply(meter, [-5., 5.])
            assert meter.peakSourceW <= 240.+1e-6 and meter.peakDrawW <= voltage*rate+1e-6
            assert abs(meter.capacityJ-meter.energyJ-meter.drawJ/meter.efficiency) < 1e-7
            meter.report()
    # 单侧制动不承担另一侧的驱动缺口，制动不抵扣正功率。
    no_cap = plant.meter(Supply())
    apply(no_cap, [2., 5.])
    assert d.ctrl[2] == 2. and 0. < d.ctrl[5] < 5.
    cap = plant.meter(Supply(extra_a=20.))
    for _ in range(9500):
        apply(cap, [-5., 5.])
    assert cap.energyJ < 1e-6 and abs(cap.drawJ-1900.) < 1e-6 and cap.outputW <= 240.+1e-6
    # 电机不出力时只允许用上游余量回充。满电后不得继续消耗充电功率。
    d.qvel[dof] = 0.
    mj.mj_forward(car.m, d)
    for _ in range(10500):
        apply(cap, [0., 0.])
    assert abs(cap.energyJ-2000.) < 1e-7 and abs(cap.chargeJ*.95-2000.) < 1e-6
    cap.report()
    # 电压敏感性只改变驱动方向。制动请求不因当前转速超出空载点而消失。
    for voltage in (22., 24., 26.):
        curve = plant.meter(Supply(source_w=np.inf, voltage=voltage, curve=True))
        for rpm, bound in ((0., 4.5), (469., 3.), (475.5, 1.5), (482., 0.)):
            d.qvel[dof] = np.array([-1., 1.]) * rpm * (2*np.pi/60.) * (voltage/24.)
            mj.mj_forward(car.m, d)
            apply(curve, [-5., 5.])
            np.testing.assert_allclose(d.ctrl[wheel], [-bound, bound], atol=1e-9)
        apply(curve, [2., -2.])
        np.testing.assert_array_equal(d.ctrl[wheel], [2., -2.])
        curve.report()
    plain = Episode(car).restore(origin)
    opened = plant.start(origin, Supply(source_w=np.inf))
    powered = plant.start(origin, Supply(extra_a=np.inf))
    for speed, count in ((2.5, 1100), (-2.5, 1400), (0., 1300)):
        for env in (plain, opened, powered):
            env.u[0] = speed
            if env.advance(count):
                raise RuntimeError("对照回放失败")
        for env in (opened, powered):
            np.testing.assert_array_equal(env.data.qpos, plain.data.qpos)
            np.testing.assert_array_equal(env.data.ctrl, plain.data.ctrl)
            np.testing.assert_allclose(env.out[48:50], plain.out[48:50], rtol=1e-6)
    # 单独核对实际执行的轮矩和髋力矩，供电不足时它们可能与控制请求不同。
    for supply in (Supply(), Supply(extra_a=5.)):
        limited = plant.start(origin, supply)
        limited.u[0] = 3.
        if limited.advance(1150):
            raise RuntimeError("核对实际输出前已失稳")
        power = limited.meter.report()
        assert power["short_ms"] > 0 and power["hip_rms_nm"] > 0
        measured = [power["hip_rms_nm"]**2, (power["wheel_rms_a"]*limited.meter.torquePerAmp)**2]
        np.testing.assert_allclose(limited.out[48:50], measured, rtol=1e-6)
        axes = np.asarray(limited.meter.motorSq)/limited.meter.steps
        np.testing.assert_allclose([axes[[0, 1, 3, 4]].mean(), axes[wheel].mean()], measured, rtol=1e-9)
    clone = Episode(car).restore(powered)
    before = powered.meter.energyJ
    clone.meter.energyJ = 0.
    assert powered.meter.energyJ == before
    print(car.mass, "电功率最大误差", peak_error, "充放电与轨迹核验通过", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    args = parser.parse_args()
    with fleet(args.output) as cars:
        for vehicle in cars.values():
            check(vehicle)
