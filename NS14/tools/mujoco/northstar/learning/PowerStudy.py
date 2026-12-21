"""比较两轮共用 240 瓦上游与 2000 焦耳超容的差别。只用于独立离线仿真。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from itertools import cycle, product
import json
import math
from pathlib import Path

import numpy as np

from NorthstarEnv import DEFAULT, DT, fleet
from WheelSupply import Supply, Plant
from DriveTrials import LENGTHS, Rollouts, observations


def sources(voltage, curve=False):
    base = Supply(voltage=voltage, curve=curve)
    return {"open": replace(base, source_w=math.inf), "source": base,
            **{f"cap{a}": replace(base, extra_a=a) for a in (5, 10, 20)},
            "ideal": replace(base, extra_a=math.inf, efficiency=1., charge_a=240./voltage)}


def commands(speed, kind, push_n=0.):
    # 每个采样点 30 毫秒。反向指令持续 4.5 秒，最后留 4.5 秒停车。
    turn = kind in ("turn", "weave")
    reverse = kind in ("reverse", "repeat")
    count = {"hold": 2700, "repeat": 1800, "turn": 200, "weave": 2700, "reverse": 300, "brake": 150}[kind]
    u = np.zeros((count+150, 3), np.float32)
    u[:count, 0] = speed
    # 松键前最后 120 毫秒受推，松键与撤力在同一时刻，策略无法读取测试外力。
    u[count-4:count, 2] = push_n
    if reverse:
        u[:count, 0] *= (-1.)**(np.arange(count)//150)
    if turn:
        u[:count, 1] = 1.9*np.cos(np.arange(count)*DT*np.pi)
    return u, count


def steady_time(mask):
    # 以最后一次越界为准，排除只在过零的瞬间看起来站稳。
    start = int(np.flatnonzero(~mask)[-1]+1) if not mask.all() else 0
    return round(start*DT, 3) if (len(mask)-start)*DT >= .5 else None


def drive(start, plant, spec, speed, kind, policy=None, planner=None, recording=None, push_n=0.):
    e = plant.start(start, spec)
    u, release = commands(speed, kind, push_n)
    mass = np.array([e.car.mass], np.float32)
    trace = []
    for command in u:
        e.u[:3] = command
        if planner is not None:
            planner(e, command)
        if policy is not None:
            e.u[3:] = policy(observations(e.out[None], command[None], mass))[0]
        rc = e.advance()
        if rc:
            if rc != 60:
                raise RuntimeError(f"物理或控制异常 {rc}")
            break
        o = e.out
        if recording is not None:
            m = e.meter
            recording.append((m.steps*.001, command[0], e.u[0], o[51], m.energyJ, m.outputJ,
                              m.wheelSq*.001/(2*m.torquePerAmp**2), m.hipSq*.001/4, np.degrees(o[47]),
                              *(x*.001 for x in m.motorSq)))
        trace.append((o[51], o[47], o[40], o[41], e.meter.energyJ, e.meter.shortMs, e.data.qpos[0]))
    row = dict(fell=bool(rc), stopped=False, settled_s=None, power=e.meter.report())
    if not trace:
        return row
    v, tilt, gyro, yaw, energy, shortage, x = np.array(trace).T
    empty = np.flatnonzero(energy < 1e-5)
    row.update(peak_deg=float(np.degrees(tilt.max())), max_mps=float(v.max()),
               empty_s=round((int(empty[0])+1)*DT, 3) if len(empty) and e.meter.capacityJ else None,
               limited_s=round((int(np.argmax(shortage > 0))+1)*DT, 3) if shortage[-1] else None,
               end_x=float(x[-1]))
    if rc:
        return row
    brake = v[release:]
    stable = steady_time((abs(brake) < .12) & (tilt[release:] < np.radians(3.)) &
                         (abs(gyro[release:]) < .35) & (abs(yaw[release:]) < .35))
    row.update(mae=float(np.mean(abs(v-u[:, 0]))), cruise_mps=float(v[134:150].mean()),
               yaw_mae=float(np.mean(abs(yaw-u[:, 1]))), release_mps=float(v[release-1]),
               brake_m=float(np.sum(abs(brake))*DT), end_mps=float(np.mean(abs(v[-12:]))),
               stopped=stable is not None, settled_s=stable, before_stop_j=float(energy[release-1]))
    if kind in ("reverse", "repeat"):
        backward = np.flatnonzero(v[150:300] < -.2)
        row.update(reverse_s=round((int(backward[0])+1)*DT, 3) if len(backward) else None,
                   reversed=bool(v[284:300].mean() < -.2))
    return row


@dataclass(frozen=True)
class Run:
    mass: int
    length: float
    kind: str
    speed: float
    label: str
    spec: Supply
    push_n: float = 0.


def scenarios(suite):
    if suite in ("brake", "brake-curve"):
        specs = sources(24., suite == "brake-curve")
        profiles = product((14, 18), (.20, .31), (0., 1.5, 2.25, 2.5, 3.), (-45., 0., 45.))
        for kg, length, speed, force in profiles:
            for tag in ("open", "source", "cap10"):
                yield Run(kg, length, "brake", speed, tag, specs[tag], force)
        return
    if suite == "burst":
        # 分开改变瞬时供电和起始储能。先固定充满，再固定额外 240 瓦并比较有无回充。
        for kg, length in product((14, 18), (.20, .31)):
            for watts, v in product((*range(0, 261, 20), 320, 480), (2.5, 2.8, 3., 3.5)):
                yield Run(kg, length, "reverse", v, "burst", Supply(extra_a=watts/24.))
            for joules, amps in product((0, 100, 200, 300, 400, 500, 1000, 2000), (0., 10.)):
                spec = Supply(extra_a=10., start=joules/2000., charge_a=amps)
                yield Run(kg, length, "reverse", 3.5, "storage", spec)
        return
    if suite == "long":
        runs = [("hold", 2.5), ("hold", 3.), ("hold", 3.5), ("repeat", 2.5), ("repeat", 3.5)]
        configs = sources(24.)
        configs["quarter"] = replace(configs["cap20"], start=.25)
        configs["discharge"] = replace(configs["cap20"], charge_a=0.)
        for mass, (kind, speed), (label, spec) in product((14, 18), runs, configs.items()):
            yield Run(mass, .20, kind, speed, label, spec)
        return
    runs = [("reverse", v) for v in (1.5, 2.25, 2.5, 2.8, 3., 3.5)]
    runs += [("turn", 1.4), ("turn", 2.25)]
    for kg, length, volts, (kind, speed) in product((14, 18), (.20, .31), (24., 22., 26.), runs):
        for name, spec in sources(volts, suite == "curve").items():
            # 未启用转速曲线时，只有按安培指定的充放电功率会随电压变化。
            if suite == "power" and volts != 24. and name in ("open", "source", "ideal"):
                continue
            yield Run(kg, length, kind, speed, name, spec)


def study(driver, plants, case):
    spec = case.spec
    start = driver.starts[case.mass, case.length]
    row = drive(start, plants[case.mass], spec, case.speed, case.kind, push_n=case.push_n)
    return dict(mass=case.mass, length=case.length, kind=case.kind, speed=case.speed, supply=case.label,
                voltage=spec.voltage, curve=spec.curve, push_n=case.push_n,
                initial_j=spec.start*spec.capacity_j if spec.extra_a else 0.,
                extra_w=spec.extra_a*spec.voltage if math.isfinite(spec.extra_a) else None,
                charge_a=spec.charge_a if spec.extra_a else 0., **row)


def climb(cars, plants, case):
    from TrainClimb import Approach, SCHEDULES, contact, finish
    mass, location, action, supply = case
    spec = sources(24.)[supply]
    rows = []
    # 每次放回同一起点，下一次继承上次结束时的电量。准备站立的时间也参与回充。
    for speed in (.11, .15, .23, .63):
        meter = plants[mass].meter(spec)
        initial = meter.energyJ
        snapshot = contact(cars[mass], Approach(mass, speed, location), meter)
        outcome = (finish(snapshot, SCHEDULES[action], location) if snapshot else
                   dict(ok=False, error="no_contact", power=meter.report()))
        rows.append(dict(mass=mass, location=location, action_id=action, speed=speed, supply=supply,
                         initial_j=initial, **outcome))
        if spec.extra_a:
            spec = replace(spec, start=outcome["power"]["remaining_j"]/spec.capacity_j)
    return rows


class PoweredTrials(Rollouts):
    def __init__(self, cars, pool, lengths):
        super().__init__(cars, pool, lengths)
        self.plants = {kg: Plant(car) for kg, car in cars.items()}
        self.supplies = (Supply(),)
        self.meters = []

    def reset(self, trials):
        envs = super().reset(trials)
        self.meters = [self.plants[e.car.mass].meter(spec) for e, spec in zip(envs, cycle(self.supplies))]
        for e, meter in zip(envs, self.meters):
            e.meter = meter
        return envs

    def run(self, trials, policy, learn=False, broad=False):
        rows = super().run(trials, policy, learn=learn, broad=broad)
        if not learn:
            for row, meter in zip(rows, self.meters, strict=True):
                row["power"] = meter.report()
        return rows


class SupplyTraining(PoweredTrials):
    """只改变训练环境。策略仍只看到原来的 14 个输入，移除电表也能回放。"""
    def __init__(self, cars, pool, seed):
        super().__init__(cars, pool, LENGTHS)
        self.rng = np.random.default_rng([seed, 240, 2000])

    def run(self, trials, policy, learn=False, broad=False):
        if learn:
            rng = self.rng
            self.supplies = [Supply(voltage=rng.uniform(22., 26.), extra_a=rng.choice([0., 0., 5., 10., 20.]),
                                    charge_a=rng.uniform(0., 10.), start=rng.random()) for _ in trials]
        else:
            # 验证时每条指令重复三次，覆盖无超容、低电量和满电；不按测试集挑权重。
            self.supplies = (Supply(), Supply(voltage=22., extra_a=5., start=.1), Supply(extra_a=10.))
            trials = [t for t in trials for _ in self.supplies]
        return super().run(trials, policy, learn=learn, broad=broad)


def replay(args):
    from CompareDrive import evaluate
    from DrivePolicy import load_policy, slope
    from DriveTrials import broad_trials
    # 本次新抽的 64 组指令，两车各重复一遍。同一条指令分别从三种供电条件重启。
    lengths = (.205, .225, .265, .295)
    fresh = broad_trials(np.random.default_rng(args.trial_seed), 64, lengths)
    cases = [replace(t, mass=m) for t in fresh for m in (14, 18)]
    policies = {"original": slope(0., 0.)}
    for file in args.policies:
        label = file.parent.name if file.stem == "policy" else file.stem
        if label in policies:
            raise ValueError(f"行驶策略重名 {label}")
        policies[label] = load_policy(file)
    with fleet(args.output) as cars, ThreadPoolExecutor(args.workers) as pool:
        trials = PoweredTrials(cars, pool, lengths)
        for label in ("open", "source", "cap10"):
            trials.supplies = (sources(24.)[label],)
            evaluate(trials, policies, cases, args.output, "drive-"+label, args.workers)


def main(args):
    if "climb" in args.suite:
        with fleet(args.output, "course") as cars, ThreadPoolExecutor(args.workers) as pool:
            plants = {kg: Plant(car) for kg, car in cars.items()}
            cases = product((14, 18), ("climb200", "rmul_high"), (0, 5), ("open", "source", "cap10"))
            with (args.output / "climb.jsonl").open("w", encoding="utf-8") as stream:
                for batch in pool.map(lambda case: climb(cars, plants, case), cases):
                    for row in batch:
                        print(json.dumps(row, allow_nan=False), file=stream, flush=True)
                    print("climb", batch[0]["mass"], batch[0]["location"], batch[0]["supply"], flush=True)
    flat = [name for name in args.suite if name != "climb"]
    if not flat:
        return
    with fleet(args.output) as cars, ThreadPoolExecutor(args.workers) as pool:
        driver = Rollouts(cars, pool, [.20, .31])
        plants = {kg: Plant(car) for kg, car in cars.items()}
        for name in flat:
            cases = list(scenarios(name))
            with (args.output / (name+".jsonl")).open("w", encoding="utf-8") as stream:
                for idx, row in enumerate(pool.map(lambda case: study(driver, plants, case), cases), 1):
                    print(json.dumps(row, allow_nan=False), file=stream, flush=True)
                    if idx % 24 == 0 or idx == len(cases):
                        print(name, idx, "/", len(cases), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--trial-seed", type=int, default=91751, help="策略复测的路线随机种子")
    suites = ["power", "curve", "long", "climb", "burst", "brake", "brake-curve"]
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--suite", nargs="+", choices=suites, default=suites)
    mode.add_argument("--policies", type=Path, nargs="+", help="复测行驶策略，按三种供电条件保存逐例结果")
    args = parser.parse_args()
    if args.policies:
        replay(args)
    else:
        main(args)
