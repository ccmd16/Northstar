"""受推后的再平衡。把更多动力学样本与继续优化反馈代价的影响分开测。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path

import numpy as np

from DriveTrials import Rollouts
from LearnBalance import COST, LENGTHS, feedback, improve
from NorthstarEnv import DEFAULT, HERE, fleet
from PowerStudy import sources
from TrainDirect import run
from WheelSupply import Plant, Supply

DT = .012
DEV = (.21, .25, .29)
TEST = (.205, .225, .245, .265, .285, .305)
HEIGHTS = (.20, .255, .31)
POSES = {"dev": DEV, "test": TEST, "strong": TEST, "angles": (.208, .234, .276, .302),
         "pulse": HEIGHTS, "still": HEIGHTS}
SPEEDS = (.06, .09, .12, .15, .18)


def supply_cases(voltage):
    return {**sources(voltage), **{"curve-"+name: spec for name, spec in sources(voltage, True).items()}}


class Monitor:
    def __init__(self, plants, supply, release, steps):
        self.plants, self.supply = plants, supply
        self.bounds = np.asarray(SPEEDS)[:, None]
        self.last = np.broadcast_to(release, (len(SPEEDS), len(release))).copy()
        self.release, self.steps = release, steps

    def start(self, envs):
        self.gyros = [e.data.qvel[3:6] for e in envs]
        self.meters = []
        for e in envs:
            e.meter = self.plants[e.car.mass].meter(self.supply)
            self.meters.append(e.meter)

    def sample(self, t, tilt, speed, alive):
        # 扰动撤去后，连续保持稳定到结束至少 0.5 秒。中间反复穿过零点不计。
        slow = np.max(np.abs(np.asarray(self.gyros)), axis=1) < .35
        stable = alive & slow & (tilt < math.radians(3.)) & (speed < self.bounds)
        self.last = np.maximum(self.last, np.where(stable, 0, t+1))

    def append(self, rows, pushes):
        for i, (row, meter) in enumerate(zip(rows, self.meters)):
            # 同一条轨迹按多档速度重新计时，只有 0.12 米/秒参与选参。
            timing = {str(v): round(float(last-self.release[i])*DT, 3)
                      if row["held"] and (self.steps-last)*DT >= .5 else None
                      for v, last in zip(SPEEDS, self.last[:, i])}
            settled = timing["0.12"]
            row.update(push_n=float(pushes[i]), stable=settled is not None, settled_s=settled,
                       settled_by_mps=timing, power=meter.report())


def experiment(driver, plants, policies, length, pushes, widths, when, steps, supply, lateral=None):
    # 每种候选都从同一组站姿副本出发。两种重量收到相同的外力和时序。
    n = 2*len(pushes)
    names = list(policies)
    masses = np.tile([14, 18], n*len(names)//2)
    forces, widths, start = [np.tile(np.repeat(x, 2), len(names)) for x in (pushes, widths, when)]
    release = start+widths
    t = np.arange(steps)[:, None]
    active = (t >= start) & (t < release)
    inputs = np.where(active, forces, 0.)
    side = None if lateral is None else np.where(active, np.tile(np.repeat(lateral, 2), len(names)), 0.)

    def bind(sensor, kg, h):
        chunks = np.arange(len(kg)).reshape(len(names), n)
        controls = [p(sensor[ix], kg[ix], h) for p, ix in zip(policies.values(), chunks)]
        return lambda x: np.vstack([func(x[ix]) for func, ix in zip(controls, chunks)])

    monitor = Monitor(plants, supply, release, steps)
    control = bind if any(policies.values()) else None
    rows = run(driver, masses, inputs, control, length=length, monitor=monitor, lateral=side)
    monitor.append(rows, forces)
    if side is not None:
        for row, y in zip(rows, side[start, np.arange(len(rows))]):
            row["lateral_n"] = float(y)
    return {key: rows[i*n:(i+1)*n] for i, key in enumerate(names)}


def disturbance(phase, rng, push_scale):
    # 扫描推力时固定施力时刻和持续时间，避免把脉宽差异当成供电差异。
    if phase == "pulse":
        pushes = (np.arange(60., 161., 10.)[:, None]*[-1., 1.]).ravel()
        return pushes, np.full(len(pushes), 10), np.full(len(pushes), 60), 500, None
    if phase == "still":
        return np.zeros(1), np.zeros(1, int), np.zeros(1, int), round(120/DT), None
    lateral = None
    if phase == "dev":
        pushes = np.array([-32., -17., 17., 32.])*push_scale
    elif phase == "strong":
        pushes = np.array([-55., -43., 43., 55.])
    elif phase == "angles":
        # 单独保留四档新腿长与八个方向的推力，不参与选参。
        azimuth = np.tile(np.arange(8), 2)*np.pi/4
        force = np.repeat([24., 49.], 8)
        pushes, lateral = force*np.cos(azimuth), force*np.sin(azimuth)
    else:
        pushes = np.repeat(rng.uniform([4, 12, 20, 29], [11, 19, 28, 36]), 2)*np.tile([-1, 1], 4)
    return (pushes, rng.integers(9, 13, len(pushes)), rng.integers(38, 108, len(pushes)),
            334 if phase == "dev" else 500, lateral)


def evaluate(driver, plants, configs, phase, supply, push_scale=1.):
    validation = phase == "dev"
    rng = np.random.default_rng(27491 if validation else 539893)
    result = {name: [] for name in configs}
    groups = {}
    for name, cfg in configs.items():
        mode = cfg["mode"] if cfg else "original"
        groups.setdefault(mode, {})[name] = feedback(cfg) if cfg else None
    for length in POSES[phase]:
        pushes, widths, times, steps, lateral = disturbance(phase, rng, push_scale)
        for group in groups.values():
            rows = experiment(driver, plants, group, length, pushes, widths, times, steps, supply, lateral)
            for name in group:
                result[name].extend(rows[name])
    return result


def objective(rows, gentle=False):
    tilt, wheel, hip = (.42, .28, .012) if gentle else (.105, .009, .002)
    # 同时考核回稳时间、倾角、位移、腿高和电机负担，失稳场次不能用短轨迹刷分。
    def loss(r):
        p = r["power"]
        if not r["stable"]:
            return 12.+(not r["survived"])*4.
        return (r["settled_s"] + tilt*r["peak_deg"] + 3.*r["drift_m"] + 10.*r["height_error_m"]
                + wheel*p["wheel_rms_a"]**2 + hip*p["hip_rms_nm"]**2)

    return float(np.mean([loss(r) for r in rows]))


def design(models, params):
    # 在对数空间选相对代价，保持代价矩阵正定，每次重算一整套连续反馈。
    angle, gyro, arm, position, velocity, effort = np.exp(params)
    cost = COST*np.array([angle]*3+[gyro]*3+[arm, arm, position]*2+[1., 1., velocity]*2)
    gains = {m: [improve(models[m, h], cost, .03*effort).tolist() for h in LENGTHS] for m in (14, 18)}
    return dict(mode="feedback", lengths=LENGTHS, gains=gains, log_cost=params.tolist())


def parameterization(args):
    if args.assist:
        # 只用速度时，零速下没有修正，静态支撑完全交给原控制。
        cols = [1, 3, 5] if args.assist == "rates" else list(range(6))

        def make(x):
            w = np.zeros((2, 6))
            w[:, cols] = (.25*x).reshape(2, len(cols))
            return dict(mode="assist", inputs=args.assist, weights=w.tolist())

        return 2*len(cols), make
    with np.load(args.models) as data:
        models = dict(zip(map(tuple, data["poses"]), data["dynamics"], strict=True))
    return 6, lambda x: design(models, x)


def train(driver, plants, args):
    size, make = parameterization(args)
    rng = np.random.default_rng(args.seed)
    path = args.output / f"tune-{args.seed}"
    path.mkdir(parents=True, exist_ok=True)
    history = []
    avg, scale = np.zeros(size), np.ones(size)
    best = math.inf
    for trial in range(args.rounds+1):
        params = avg
        if trial:
            noise = rng.standard_normal((args.population//2, len(avg)))
            options = avg+scale*np.vstack((noise, -noise))
            configs = {str(i): feedback(make(x)) for i, x in enumerate(options)}
            # 同一轮只用一个腿长，按周期覆盖全部站姿。正反动作和两车一同参与评分。
            length = LENGTHS[(trial-1) % len(LENGTHS)]
            pushes = np.repeat(rng.uniform([12., 27.], [24., 38.]), 2)*[1., -1., 1., -1.]*args.push_scale
            sample = experiment(driver, plants, configs, length, pushes, rng.integers(8, 14, 4),
                                rng.integers(30, 75, 4), 300, Supply(extra_a=10.))
            scores = np.array([objective(rows, args.gentle) for rows in sample.values()])
            elite = options[np.argsort(scores)[:max(2, len(options)//4)]]
            avg = .4*avg+.6*elite.mean(0)
            scale = .6*scale+.4*np.sqrt(elite.var(0)+.1**2)
            params = avg
        if trial % 4 and trial != args.rounds:
            continue
        config = make(params)
        rows = evaluate(driver, plants, {"candidate": config}, "dev", Supply(extra_a=10.), args.push_scale)["candidate"]
        score = objective(rows, args.gentle)
        record = dict(iteration=trial, score=score, stable=sum(r["stable"] for r in rows),
                      tilt=max(r["peak_deg"] for r in rows), params=params.tolist())
        history.append(record)
        print(args.seed, record, flush=True)
        if score < best:
            best = score
            config.update(seed=args.seed, iteration=trial, validation=score, gentle=args.gentle, push_scale=args.push_scale)
            (path / "feedback.json").write_text(json.dumps(config, allow_nan=False), encoding="utf-8")
        (path / "history.json").write_text(json.dumps(history, indent=2, allow_nan=False), encoding="utf-8")


def compare(driver, plants, args):
    def read(path):
        return json.loads(path.read_text(encoding="utf-8"))

    # 评测只读取按验证集选定的参数，保留原车和旧版模型两项对照。
    configs = {"original": None, "prior": read(HERE / "results" / "balance" / "feedback.json")}
    for file in args.compare:
        label = file.parent.name if file.stem == "feedback" else file.stem
        if label in configs:
            raise ValueError(f"反馈参数重名 {label}")
        configs[label] = read(file)
    specs = supply_cases(args.voltage)
    for phase in args.tests:
        for tag in args.supply:
            results = evaluate(driver, plants, configs, phase, specs[tag])
            for key, rows in results.items():
                ok = [r for r in rows if r["stable"]]
                delay = np.mean([r["settled_s"] for r in ok]) if ok else None
                print(phase, tag, key, len(ok), len(rows), delay, max(r["power"]["peak_w"] for r in rows), flush=True)
            file = args.output / f"balance-{phase}-{tag}.json"
            file.write_text(json.dumps(results, allow_nan=False), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--models", type=Path, help="LearnBalance.py 保存的 dynamics.npz")
    parser.add_argument("--seed", type=int, default=3617)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--rounds", type=int, default=24)
    parser.add_argument("--population", type=int, default=12)
    parser.add_argument("--assist", choices=["all", "rates"], nargs="?", const="all",
                        help="保留原控制，学习两项力矩修正。rates 只用角速度和编码器速度")
    parser.add_argument("--gentle", action="store_true", help="加重倾角和电机持续负荷的评分权重")
    parser.add_argument("--push-scale", type=float, default=1., help="只放大训练和选参的推力，复测始终使用相同外力")
    parser.add_argument("--compare", type=Path, nargs="+", help="复测反馈参数")
    parser.add_argument("--tests", nargs="+", choices=sorted(POSES.keys()-{"dev"}), default=["test", "strong"])
    parser.add_argument("--supply", nargs="+", choices=supply_cases(24.), default=["open"])
    parser.add_argument("--voltage", type=float, default=24., help="复测时固定的母线电压，不改变训练条件")
    args = parser.parse_args()
    if args.population < 4 or args.population % 2 or args.rounds < 1:
        parser.error("训练轮数必须为正，候选数须为不小于 4 的偶数")
    if not 0. < args.push_scale < math.inf:
        parser.error("推力倍率必须是正的有限值")
    args.models = args.models or args.output / "dynamics.npz"
    with fleet(args.output) as cars, ThreadPoolExecutor(args.workers) as pool:
        lengths = {h for phase in args.tests for h in POSES[phase]} if args.compare else set(LENGTHS+DEV)
        trials = Rollouts(cars, pool, sorted(lengths))
        models = {m: Plant(c) for m, c in cars.items()}
        if args.compare:
            compare(trials, models, args)
        else:
            train(trials, models, args)
