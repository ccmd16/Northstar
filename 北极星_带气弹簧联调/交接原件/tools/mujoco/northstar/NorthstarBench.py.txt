"""北极星 14 kg 无气弹簧板凳演示。四髋固定角度，只有轮端参与平衡。"""
import argparse
from contextlib import contextmanager
import math
from pathlib import Path
from queue import SimpleQueue
import sys
import time

import mujoco as mj
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "reference"))
from WbrVehicle import WbrVehicle

HIPS = [0, 1, 3, 4]
WHEELS = [2, 5]
RATIO = 268 / 17
PERIOD = .003


class BareChassis(WbrVehicle):
    def __init__(self):
        super().__init__(HERE / "arbatos_vehicle.json", chassis_only=True)
        self.config["gas_force_n"] = 0.
        for name in ("spring_barrel", "spring_rod"):
            del self.config["standing_joints_rad_or_m"][name]

    def prepare_spec(self, spec, terrain):
        # 拆掉缸筒、活塞和对应闭链，避免零推力的滑杆仍限制行程。
        base = spec.body("base_link")
        for side, closure in (("left", "closure_3"), ("right", "closure_6")):
            spec.delete(spec.equality(closure))
            barrel = spec.body(side + "_spring_barrel")
            mass = barrel.mass + spec.body(side + "_spring_rod").mass
            spec.delete(barrel)
            # 14 kg 是缺件状态的总称重，余量暂归车架，沿用原车架的惯量估算。
            base.fullinertia[:] *= (base.mass + mass) / base.mass
            base.mass += mass
        # 初始静力矩求解使用完整的闭链约束矩阵。
        spec.option.jacobian = mj.mjtJacobian.mjJAC_DENSE


def preload(model, data, hip_dofs):
    # 只在初始姿态解一次静力平衡，包含闭链反力及左右轮载。运行时不做腿端力分配。
    rows = data.efc_type == mj.mjtConstraint.mjCNSTR_EQUALITY
    forces = [np.eye(model.nv)[hip_dofs]]
    for name in ("lwlink", "rwlink"):
        jac = np.empty((3, model.nv))
        mj.mj_jacBody(model, data, jac, None, model.body(name).id)
        forces.append(jac[2:3])
    forces.append(data.efc_J.reshape(-1, model.nv)[rows])
    return np.linalg.lstsq(np.vstack(forces).T, data.qfrc_bias, rcond=None)[0][:4]


def wheel_gain(model, data, wheel, dofs, signs, radius):
    # 仅在设计增益时把车视作刚体，按轮轴平移和绕轮轴俯仰投影整车惯量。
    basis = np.zeros((model.nv, 2))
    basis[0, 0] = basis[4, 1] = 1.
    dx, _, dz = data.qpos[:3] - wheel
    basis[0, 1], basis[2, 1] = dz, -dx
    basis[dofs, 0], basis[dofs, 1] = signs / radius, -signs
    mass = np.empty((model.nv, model.nv))
    mj.mj_fullM(model, data, mass)
    inertia = basis.T @ mass @ basis
    mgh = -mj.mj_getTotalmass(model) * model.opt.gravity[2] * (data.subtree_com[0, 2] - wheel[2])
    # 状态为位移、速度、俯仰偏差、俯仰角速度。输入为每轮同向力矩。
    a, b = np.zeros((4, 4)), np.zeros((4, 1))
    a[0, 1] = a[2, 3] = 1.
    a[[1, 3], 2] = np.linalg.solve(inertia, [0., mgh])
    b[[1, 3], 0] = np.linalg.solve(inertia, [2 / radius, -2.])
    ad, bd, *_ = cont2discrete((a, b, np.eye(4), np.zeros((4, 1))), PERIOD)
    q, r = np.diag([2000., 1000., 3000., 100.]), np.eye(1)
    p = solve_discrete_are(ad, bd, q, r)
    return np.linalg.solve(r + bd.T @ p @ bd, bd.T @ p @ ad)[0]


class Bench:
    def __init__(self):
        vehicle = BareChassis()
        self.model = model = vehicle.load_model(terrain="flat", noslip_iterations=0, enabled=False)
        # 3508 用替换箱，执行器输入为转子力矩。保留原模型轮端限幅，不叠乘原装减速比。
        model.actuator_gear[WHEELS, 0] = RATIO
        model.actuator_ctrlrange[WHEELS] /= RATIO
        model.actuator_forcerange[WHEELS] /= RATIO
        self.data = data = mj.MjData(model)
        self.base = model.body("base_link").id
        self.radius = vehicle.config["wheel_radius_m"]
        self.signs = np.array(vehicle.config["axis_signs"])[WHEELS]
        joints = model.actuator_trnid[:, 0]
        self.pos, self.vel = model.jnt_qposadr[joints], model.jnt_dofadr[joints]
        self.substeps = round(PERIOD / model.opt.timestep)
        if not math.isclose(self.substeps * model.opt.timestep, PERIOD):
            raise ValueError("物理步长与板凳控制周期不匹配")
        data.qpos[:] = vehicle.standing_pose(model)
        mj.mj_forward(model, data)
        wheel = data.body("lwlink").xpos
        dx, _, dz = data.subtree_com[0] - wheel
        self.trim = -math.atan2(dx, dz)
        data.qpos[3:7] = [math.cos(self.trim / 2), 0., math.sin(self.trim / 2), 0.]
        mj.mj_forward(model, data)
        data.qpos[2] += self.radius - wheel[2]
        mj.mj_forward(model, data)
        self.home = data.qpos.copy()
        self.hold = preload(model, data, self.vel[HIPS])
        self.gain = wheel_gain(model, data, wheel, self.vel[WHEELS], self.signs, self.radius)
        self.rotor_limit = model.actuator_ctrlrange[WHEELS, 1].min()
        self.reset()

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        self.data.qpos[:] = self.home
        mj.mj_forward(self.model, self.data)
        self.stopped = False
        self.target = self.speed = self.request = 0.
        self.disturbance = (0., 0.)
        self.push_end = 0.

    def command(self, key):
        if key == "R":
            self.reset()
        elif key == "X":
            self.stopped = True
            self.data.ctrl[:] = 0.
        elif not self.stopped:
            if key in ("W", "S", "C"):
                self.request = {"W": .35, "S": -.35, "C": 0.}[key]
            if key in ("P", "F"):
                # 短时水平推力或倾覆力矩只用于仿真测试，不直接改姿态和停机标志。
                self.disturbance = (20., 0.) if key == "P" else (0., 85.)
                self.push_end = self.data.time + (.1 if key == "P" else .12)

    def rotor_rpm(self):
        return self.data.actuator_velocity[WHEELS] * self.signs * 30 / math.pi

    def observe(self):
        d = self.data
        pitch = math.atan2(-d.xmat[self.base, 6], d.xmat[self.base, 8]) - self.trim
        rate = d.qvel[4]
        pos = d.qpos[self.pos[WHEELS]] @ self.signs / 2
        speed = d.qvel[self.vel[WHEELS]] @ self.signs / 2
        return np.array([(pos + pitch) * self.radius, (speed + rate) * self.radius, pitch, rate])

    def step(self):
        d = self.data
        state = self.observe()
        if d.xmat[self.base, 8] < math.cos(math.radians(40)) or abs(state[2]) > math.radians(32):
            self.stopped = True
        if self.stopped:
            d.ctrl[:] = 0.
            self.speed = self.request = 0.
        else:
            error = self.home[self.pos[HIPS]] - d.qpos[self.pos[HIPS]]
            d.ctrl[HIPS] = np.clip(self.hold + 280 * error - 4 * d.qvel[self.vel[HIPS]], -20, 20)
            self.speed += np.clip(self.request - self.speed, -PERIOD, PERIOD)
            self.target += self.speed * PERIOD
            state[0] -= self.target
            state[1] -= self.speed
            torque = -(self.gain @ state) / RATIO
            d.ctrl[WHEELS] = self.signs * np.clip(torque, -self.rotor_limit, self.rotor_limit)
        d.xfrc_applied[self.base, [0, 4]] = self.disturbance if d.time < self.push_end else 0.
        mj.mj_step(self.model, d, nstep=self.substeps)


@contextmanager
def no_springs():
    # 通用加载器在零推力时也注册 Python 回调，原生窗口的渲染线程不能执行它。
    callback = mj.get_mjcb_passive()
    try:
        mj.set_mjcb_passive(None)
        yield
    finally:
        mj.set_mjcb_passive(callback)


def demo(bench):
    import mujoco.viewer

    keys = SimpleQueue()
    data = bench.data
    with no_springs(), mujoco.viewer.launch_passive(
            bench.model, data, key_callback=keys.put, show_left_ui=False, show_right_ui=False) as view:
        view.cam.distance = 1.12
        view.cam.azimuth = -56
        view.cam.elevation = -17
        last = time.perf_counter()
        pending = 0.
        while view.is_running():
            while not keys.empty():
                key = keys.get()
                if 0 <= key < 128:
                    bench.command(chr(key).upper())
            now = time.perf_counter()
            pending += min(now - last, .2)
            last = now
            while pending >= PERIOD:
                bench.step()
                pending -= PERIOD
            _, speed, pitch, _ = bench.observe()
            left, right = bench.rotor_rpm()
            state = "STOPPED   |   R: manual reset" if bench.stopped else "Wheel LQR   |   Fixed hips"
            view.cam.lookat[:] = [data.qpos[0] - .04, data.qpos[1], .17]
            view.set_texts([
                (mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_TOPLEFT,
                 f"Northstar 14 kg   |   {state}\nSpeed {speed:+.2f} m/s    Pitch error {math.degrees(pitch):+.1f} deg"
                 f"\n3508 rpm   L {left:+.0f}   R {right:+.0f}", ""),
                (mj.mjtFont.mjFONT_NORMAL, mj.mjtGridPos.mjGRID_BOTTOMLEFT,
                 "W/S drive   C brake   P push   F tip over   X stop   R reset", "")])
            view.sync(state_only=True)
            time.sleep(.006)


def check(bench):
    d = bench.data

    def run(key, seconds):
        bench.command(key)
        peak = drift = 0.
        start = d.qpos[0]
        for _ in range(round(seconds / PERIOD)):
            bench.step()
            peak = max(peak, abs(math.degrees(bench.observe()[2])))
            drift = max(drift, abs(d.qpos[0] - start))
            if not np.isfinite(d.qpos).all() or d.warning.number.any():
                raise RuntimeError("仿真数值异常")
            if bench.stopped and np.any(d.ctrl):
                raise RuntimeError("停机后仍有输出")
        print(f"{key}  {seconds:g} 秒，最大位移 {drift:.3f} m，峰值俯仰偏差 {peak:.2f}°，"
              f"结束速度 {d.qvel[0]:+.3f} m/s，停机 {bench.stopped}")
        return drift, peak

    drift, peak = run("R", 10)
    if bench.stopped or drift > .03 or peak > 1.:
        raise RuntimeError("原地平衡未通过")
    for key, direction in (("W", 1), ("S", -1)):
        start = d.qpos[0]
        run(key, 2)
        run("C", 4)
        if bench.stopped or direction * (d.qpos[0] - start) < .5 or abs(d.qvel[0]) > .04:
            raise RuntimeError("起步或停车未通过")
    drift, peak = run("P", 4)
    if bench.stopped or not 1. < peak < 8. or drift > .12 or abs(bench.observe()[2]) > math.radians(.5):
        raise RuntimeError("轻推恢复未通过")
    run("F", 2)
    if not bench.stopped:
        raise RuntimeError("倾倒未停机")
    run("W", 3)
    if not bench.stopped:
        raise RuntimeError("意外自动重启")
    run("R", 2)
    if bench.stopped or not np.any(d.ctrl[HIPS]):
        raise RuntimeError("手动复位未恢复")
    run("X", 1)
    if not bench.stopped:
        raise RuntimeError("手动停机未通过")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="离线检查平衡、行驶、受推、倾倒停机及手动复位")
    args = parser.parse_args()
    bench = Bench()
    print("北极星 14 kg | 四髋保持力矩（牛米）", bench.hold.round(2), "轮端增益", bench.gain.round(2))
    if args.check:
        check(bench)
    else:
        print("W 前进，S 后退，C 停车，P 轻推，F 推倒，X 停机，R 模拟人工扶正并重新开始。")
        demo(bench)
