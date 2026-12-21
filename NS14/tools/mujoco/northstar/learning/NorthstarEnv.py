"""北极星的独立训练进程，使用驾驶场景的原模型、气弹簧和控制周期。"""
import ctypes as ct
import json
import os
from pathlib import Path
import subprocess
import sys
from contextlib import contextmanager

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
REF = HERE.parents[1] / "reference"
sys.path.insert(0, str(REF))
from RunOwnWbr import load_core
from RunWbr import MOTORS, ROOT
from WbrTerrain import ground_geom_ids, scenario_pose, set_rmul_gate
from WbrVehicle import WbrVehicle

DEFAULT = ROOT / "local/diagnostics/northstar-rl"
CONFIG = HERE.parent / "arbatos_vehicle.json"
TICKS = 10
DT = .003 * TICKS


def build(directory, vehicle):
    """沿用驾驶端的车型编译参数。Windows 版 MuJoCo 的 Python 包只带动态库。"""
    directory.mkdir(parents=True, exist_ok=True)
    _, command = load_core(directory, vehicle)
    package = Path(mj.__file__).parent
    include = next(package.rglob("mujoco.h")).parents[1]
    source = HERE / "NorthstarStep.c"
    library = directory / f"ns_{os.getpid()}{'.dll' if os.name == 'nt' else '.so'}"
    if os.name == "nt":
        if command[1] != "cc":
            raise RuntimeError("Windows 下请使用与驾驶端相同的 Zig 编译器")
        exports = "mj_name2id mj_applyFT mj_contactForce mj_step mj_forward"
        (directory / "mj.def").write_text("LIBRARY mujoco.dll\nEXPORTS\n" +
            "\n".join(exports.split()) + "\n", encoding="ascii")
        subprocess.run([command[0], "dlltool", "-d", "mj.def", "-l", "mj.a", "-m", "i386:x86-64"],
                       cwd=directory, check=True)
        link = ["mj.a"]
    else:
        link = ["-fPIC", str(next(package.glob("libmujoco.so*"))), f"-Wl,-rpath,{package}", "-lm"]
    flags = [f"-I{include}", f"-DNS_SPRING_N={float(vehicle.config['gas_force_n'])}"]
    start = command.index(str(REF / "OwnWbrBridge.c"))
    sources = [str(source), str(HERE / "WheelSupply.c")]
    subprocess.run(command[:start] + flags + [*sources, *link, "-o", str(library)],
                   cwd=directory, check=True)
    lib = ct.CDLL(str(library))
    ptr = ct.c_void_p
    lib.NsInit.argtypes = [ptr]*5 + [ct.c_float]
    lib.NsAdvance.argtypes = [ptr]*4 + [ct.c_int, ct.c_int, ptr, ptr]
    lib.NsDirect.argtypes = [ptr]*4 + [ct.c_float, ptr]
    lib.WsApply.argtypes = [ptr, ptr]
    lib.WsApply.restype = None
    lib.NsSchedule.argtypes = [ptr] + [ct.c_float]*4
    lib.NsSpring.argtypes = [ptr, ptr]
    lib.NsSpring.restype = lib.NsSchedule.restype = None
    return lib


class Car:
    def __init__(self, output, mass, terrain):
        self.mass = mass
        self.terrain = terrain
        self.vehicle = vehicle = WbrVehicle(CONFIG, chassis_only=mass == 14)
        self.lib = build(output.resolve() / "build" / terrain / str(mass), vehicle)
        self.m = m = vehicle.load_model(terrain=terrain, noslip_iterations=10 if terrain == "course" else 0)
        if (vehicle.config["mass_kg"] != mass or vehicle.config["knee_range"] != "cad120" or
                m.opt.integrator != mj.mjtIntegrator.mjINT_IMPLICITFAST):
            raise ValueError("北极星模型或积分器已变化，需要重新核对训练接口")
        for side in ("left", "right"):
            for end in ("upper", "lower"):
                m.site(f"{side}_gas_{end}")
        m.opt.timestep = .001
        hips = [0, 1, 3, 4]
        m.actuator_ctrlrange[hips] = m.actuator_forcerange[hips] = (-40, 40)
        m.jnt_actfrcrange[m.actuator_trnid[hips, 0]] = (-40, 40)
        self.ground = np.zeros(m.ngeom, dtype=np.uint8)
        self.ground[list(ground_geom_ids(m))] = 1
        names = ["imu_quat", "imu_gyro", "imu_accel"]
        names += [f"{motor}_{kind}" for motor in MOTORS for kind in ("pos", "vel", "tor")]
        self.indices = np.array([m.sensor(n).adr[0] + j for n in names
                                 for j in range(m.sensor(n).dim[0])], np.int32)
        profile = vehicle.profile(json.loads((REF / "OwnWbrProfile.json").read_text(encoding="utf-8")))
        keys = ("theta0", "tp0", "wheel0", "support_n", "length_m", "radius_m", "length_kp", "length_kd")
        self.config = np.array([*np.ravel(profile["negative_k"]), *[profile[k] for k in keys]], np.float32)
        if self.indices.shape != (28,) or self.config.shape != (20,):
            raise ValueError("传感器或控制接口不匹配")


@contextmanager
def fleet(output, terrain="flat", masses=(14, 18)):
    cars = {kg: Car(output, kg, terrain) for kg in masses}
    if len({c.vehicle.config["gas_force_n"] for c in cars.values()}) != 1:
        raise ValueError("同批模型的气弹簧推力不一致")
    # MuJoCo 的被动力回调是进程全局设置，只在模型全部加载后切换。
    original = mj.get_mjcb_passive()
    mj.set_mjcb_passive(next(iter(cars.values())).lib.NsSpring)
    try:
        yield cars
    finally:
        mj.set_mjcb_passive(original)


class Episode:
    def __init__(self, car):
        self.car = car
        self.data = mj.MjData(car.m)
        self.core = ct.create_string_buffer(car.lib.NsSize())
        self.out = np.zeros(52, np.float32)
        self.u = np.zeros(6, np.float32)
        self._args = self.core, car.m._address, self.data._address, self.u.ctypes.data
        self._result = self.out.ctypes.data
        self.meter = None

    def reset(self, length=.20, location="start", dx=0., dy=0., yaw=0.):
        c, d, m = self.car, self.data, self.car.m
        if not c.lib.NsInit(self.core, m._address, c.config.ctypes.data, c.indices.ctypes.data,
                            c.ground.ctypes.data, length):
            raise RuntimeError("控制器初始化失败")
        mj.mj_resetDataKeyframe(m, d, m.key("home").id)
        d.qpos[:] = scenario_pose(m, c.vehicle.standing_pose(m), location)
        d.qpos[:2] += (dx, dy)
        if yaw:
            mj.mju_mulQuat(d.qpos[3:7], np.array([np.cos(yaw/2), 0, 0, np.sin(yaw/2)]), d.qpos[3:7].copy())
        if c.terrain == "course":
            set_rmul_gate(m, d, True)
        mj.mj_forward(m, d)
        d.ctrl[:] = 0
        self.meter = None
        self.out.fill(0)
        self.u.fill(0)
        return self

    def restore(self, other):
        if self.car is not other.car:
            raise ValueError("须在同一车型和场地内恢复")
        mj.mj_copyData(self.data, self.car.m, other.data)
        ct.memmove(self.core, other.core, len(self.core))
        self.out[:] = other.out
        self.u[:] = other.u
        self.meter = None if other.meter is None else type(other.meter).from_buffer_copy(other.meter)
        return self

    def meter_ptr(self):
        return ct.byref(self.meter) if self.meter is not None else None

    def direct(self, push):
        return self.car.lib.NsDirect(*self._args, push, self.meter_ptr())

    def advance(self, ticks=TICKS, until_contact=False):
        if ticks <= 0:
            raise ValueError("仿真需要正的控制周期数")
        return self.car.lib.NsAdvance(*self._args, ticks, int(until_contact), self._result, self.meter_ptr())
