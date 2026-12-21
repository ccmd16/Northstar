"""在仿真里学习平衡所需的轮端余量。实际车速始终与操作者原始指令比较。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from itertools import product
import json
import math
from pathlib import Path

import numpy as np

from DriveTrials import Rollouts
from NorthstarEnv import DEFAULT, fleet
from PowerStudy import drive, sources
from WheelSupply import Plant

BASE = (2.8, .8, 4., 0., 0.)


def reference(car, plant, spec, params):
    # 根据转速、估算滚阻和预留的平衡轮矩，预测两只轮需要的电功率。
    acceleration, reserve, horizon, accel, brake = params
    wheel = car.vehicle.config["drive_joint_physics"]["wheel"]
    r = car.vehicle.config["wheel_radius_m"]
    ratio = plant.telemetry.reduction
    kt = plant.telemetry.torquePerAmpNm
    i0 = (wheel["frictionloss"]+acceleration*car.mass*r*.5)/kt
    i1 = wheel["damping"]/(r*kt)
    rotor = ratio/r
    half_track = car.vehicle.config["track_m"]*.5
    # 左右转向相反，拟合式的一次电流项相消。单轮电功率约为 a*v²+b*v+c。
    k0, _, k2, k3, k4, k5 = plant.telemetry.coefficients
    a = k3*i1*rotor+k4*i1*i1+k5*rotor*rotor
    b = k2*rotor+k3*i0*rotor+2*k4*i0*i1
    c = k0+k4*i0*i0
    full = spec.voltage*spec.extra_a
    traction = 482.*(2.*math.pi/60.)*spec.voltage/24.*r*reserve if spec.curve else math.inf

    def plan(e, command):
        v = float(command[0])
        buffer = min(full, e.meter.energyJ*spec.efficiency/horizon)
        power = (spec.source_w+buffer)*.5
        available = (math.sqrt(max(0., b*b+4*a*(power-c)))-b)/(2*a)
        # 接近轮端能提供的速度时平滑地减少加速请求，保留对原始指令的误差计分。
        envelope = min(available, traction)
        fast_side = abs(v)+half_track*abs(float(command[1]))
        e.u[0] = v/(1.+(fast_side/max(envelope, 1e-6))**16)**(1./16.)
        e.u[3] = accel if v else brake
    return plan


@dataclass(frozen=True)
class Case:
    mass: int
    length: float
    speed: float
    voltage: float
    supply: str
    curve: bool = False
    kind: str = "reverse"
    start: float = 1.


class Bench:
    def __init__(self, cars, pool, lengths):
        self.pool = pool
        self.plants = {kg: Plant(car) for kg, car in cars.items()}
        self.starts = Rollouts(cars, pool, lengths).starts

    def run(self, case, params, recording=None):
        e = self.starts[case.mass, case.length]
        plant = self.plants[case.mass]
        spec = replace(sources(case.voltage, case.curve)[case.supply], start=case.start)
        planner = reference(e.car, plant, spec, params) if params is not None else None
        return drive(e, plant, spec, case.speed, case.kind, planner=planner, recording=recording)

    def batch(self, cases, options):
        trials = list(product(options, cases))
        rows = self.pool.map(lambda item: self.run(item[1], item[0]), trials)
        return [dict(**vars(case), **result) for (_, case), result in zip(trials, rows)]


def passed(r):
    return r["stopped"] and r.get("reversed", True)


def cost(r):
    if not passed(r):
        return 10.+5.*r["fell"]
    # 要完成换向和停车，也要尽量跟上指令。低速磨蹭或把指令改小不能拿高分。
    return (r["mae"] + .35*abs(r["cruise_mps"]-r["speed"]) + .15*r["yaw_mae"] +
            .06*r["brake_m"] + .04*r["settled_s"] + .01*r["peak_deg"] + .001*r["power"]["wheel_rms_a"]**2)


def params(x):
    # 加速度余量、转速余量、供电预测秒数、加速与松键参考变化率。
    return (5.6/(1.+math.exp(-.65*x[0])), 1./(1.+.25*math.exp(-.6*x[1])),
            4.*math.exp(.8*x[2]), math.tanh(.35*x[3]), math.tanh(.35*x[4]))


def train(bench, args):
    rng = np.random.default_rng(args.seed)
    dev = [Case(kg, h, speed, v, supply, curve, kind, amount)
           for kg in (14, 18)
           for h, speed, v, supply, curve, kind, amount in [
               (.20, 1.65, 24., "cap10", False, "turn", 1.),
               (.31, 2.18, 22., "source", True, "reverse", 1.),
               (.20, 2.65, 26., "source", False, "reverse", 1.),
               (.31, 3.20, 24., "cap5", False, "reverse", .12),
               (.20, 3.40, 22., "cap10", False, "reverse", .23),
               (.31, 2.45, 26., "cap10", True, "turn", .6)]]
    center = np.zeros(5)
    scale = np.ones(5)
    best = (math.inf, math.inf)
    history = []
    for epoch in range(args.rounds+1):
        if epoch:
            noise = rng.standard_normal((4, 5))
            options = center+scale*np.vstack((noise, -noise))
            trials = [Case(kg, float(rng.choice([.2, .31])), float(rng.uniform(1.85, 3.55)),
                           float(rng.uniform(22., 26.)), supply, curve, kind, float(rng.uniform(.05, 1.)))
                      for kg in (14, 18) for supply, curve, kind in
                      (("source", False, "reverse"), ("cap5", False, "reverse"),
                       ("cap10", False, "reverse"), ("cap10", True, "turn" if epoch%2 else "reverse"))]
            rows = bench.batch(trials, list(map(params, options)))
            scores = np.array([cost(r) for r in rows]).reshape(len(options), -1).mean(axis=1)
            elite = options[np.argsort(scores)[:3]]
            center = .4*center + .6*elite.mean(axis=0)
            scale = .5*scale + .5*np.sqrt(elite.var(axis=0)+.12**2)
        result = bench.batch(dev, [params(center)])
        score = sum(not passed(r) for r in result), float(np.mean([cost(r) for r in result]))
        row = dict(seed=args.seed, epoch=epoch, parameters=params(center), failures=score[0], cost=score[1])
        history.append(row)
        if score < best:
            best = score
            (args.output/"reserve.json").write_text(json.dumps(row, allow_nan=False), encoding="utf-8")
        (args.output/"search.json").write_text(json.dumps(history, indent=2), encoding="utf-8")
        print(row, flush=True)


def held_out():
    # 与训练指令不同的腿长和速度。每个供电条件与每种车成对复测。
    cases = []
    for mass, h, supply, curve in product((14, 18), (.215, .295), ("source", "cap5", "cap10"), (False, True)):
        cases.extend((Case(mass, h, 1.83, 25., supply, curve, "turn"),
                      Case(mass, h, 2.38, 22., supply, curve),
                      Case(mass, h, 2.96, 24., supply, curve, start=.18),
                      Case(mass, h, 3.37, 26., supply, curve)))
    return cases


def endurance(bench, path, case, name, params):
    samples = []
    result = bench.run(case, params, samples)
    # 用每个物理步的平方和按 15 秒滑窗计算等效负荷，保留瞬态，避免只抽样某个时刻。
    data = np.asarray(samples)
    key = f"{name}-{case.mass}-{case.kind}-{case.start}-{case.supply}"
    fields = ("time_s", "target", "reference", "actual", "energy_j", "wheel_j", "a2_s", "nm2_s", "tilt_deg")
    signals = dict(zip(fields, data[:, :len(fields)].T, strict=True))
    motors = data[:, len(fields):]
    np.savez_compressed(path/(key+".npz"), **signals, motor_nm2_s=motors)
    if len(data) >= 500:
        # 分开看每台电机，避免左右、前后合并后的均值掩盖单电机持续用力。
        sums = np.vstack((np.zeros(8), np.column_stack((data[:, 6:8], motors))))
        rms = np.sqrt((sums[500:]-sums[:-500])/15.)
        kt = bench.plants[case.mass].telemetry.torquePerAmpNm
        result.update(peak_15s_wheel_a=float(rms[:, 0].max()), peak_15s_hip_nm=float(rms[:, 1].max()),
                      wheels_15s_a=(rms[:, [4, 7]].max(axis=0)/kt).tolist(),
                      hips_15s_nm=rms[:, [2, 3, 5, 6]].max(axis=0).tolist())
    return dict(**vars(case), policy=name, **result)


def evaluate(bench, args):
    path = args.policy or args.output / "reserve.json"
    chosen = json.loads(path.read_text(encoding="utf-8"))["parameters"]
    cases = held_out()
    for name, option in (("original", None), ("initial", BASE), ("trained", chosen)):
        rows = bench.batch(cases, [option])
        print(name, sum(map(passed, rows)), len(rows), flush=True)
        (args.output/f"reserve-{name}.json").write_text(json.dumps(rows, allow_nan=False), encoding="utf-8")
    # 逐步用完储能与初始低电量。每段长测共用一个电表，不在换向时重置。
    long = [Case(kg, .20, 3.5, 24., supply, kind=kind, start=start)
            for kg, start, kind, supply in product((14, 18), (1., .25), ("hold", "repeat"), ("cap10", "cap20"))]
    # 补一组日常速度连续转弯，直行耗尽储能的失败样本不能代表正常运行的热负担。
    turns = [Case(kg, .295, 1.5, 24., "cap10", curve=True, kind="weave") for kg in (14, 18)]
    jobs = list(product(long+turns, [("original", None), ("trained", chosen)]))
    rows = list(bench.pool.map(lambda job: endurance(bench, args.output, job[0], *job[1]), jobs))
    (args.output/"reserve-long.json").write_text(json.dumps(rows, allow_nan=False), encoding="utf-8")
    for name in ("original", "trained"):
        print("long", name, sum(passed(r) for r in rows if r["policy"] == name), len(long)+len(turns))


LOAD_LENGTHS = (.20, .24, .28, .295, .31)


def loads(bench, args):
    # 相同电源和轮速模型下比较站立、直行、连续转弯。只改站姿，不用失败轨迹评选腿长。
    motions = ((0., "hold"), (1.5, "hold"), (1.5, "weave"))
    cases = [Case(kg, h, speed, 24., "cap10", curve=True, kind=kind)
             for kg, h, (speed, kind) in product((14, 18), LOAD_LENGTHS, motions)]

    def run(case):
        path = args.output / f"load-{case.length}-{case.speed}"
        path.mkdir(parents=True, exist_ok=True)
        return endurance(bench, path, case, "original", None)

    rows = list(bench.pool.map(run, cases))
    (args.output/"loads.json").write_text(json.dumps(rows, allow_nan=False), encoding="utf-8")
    print("loads", sum(map(passed, rows)), len(rows))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    tasks = parser.add_mutually_exclusive_group()
    tasks.add_argument("--test", dest="task", action="store_const", const=(evaluate, (.20, .215, .295)))
    tasks.add_argument("--loads", dest="task", action="store_const", const=(loads, LOAD_LENGTHS),
                       help="对照五种站立腿长下各电机最重的连续 15 秒负荷")
    parser.set_defaults(task=(train, (.20, .31)))
    parser.add_argument("--policy", type=Path)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--seed", type=int, default=8327)
    parser.add_argument("--rounds", type=int, default=8)
    args = parser.parse_args()
    with fleet(args.output) as cars, ThreadPoolExecutor(args.workers) as pool:
        task, lengths = args.task
        task(Bench(cars, pool, lengths), args)
