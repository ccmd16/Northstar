"""高台单步策略。接触前按原车走，接触后从同一状态试验不同收轮时机。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np

from NorthstarEnv import DEFAULT, HERE, Episode, fleet
sys.path.insert(0, str(HERE.parent))
from TestNorthstarClimb import RMUL_EAST_TOP
from ViewOwnWbr import LiveSimulation

# 每个动作依次为收轮距离增量、前推时长增量、回滚轮矩增量、前推轮矩增量。
# 保留零动作。正的回滚增量减弱后拉，前推增量的正方向为向前。
SCHEDULES = ((0., 0., 0., 0.), (.025, .055, 0., 0.), (.025, .055, .55, 0.),
             (.025, .055, .75, 0.), (.025, .055, .80, -.35), (.025, .055, .65, -.70),
             (0., 0., -.18, 0.))


@dataclass(frozen=True)
class Approach:
    kg: int
    speed: float
    location: str
    dx: float = 0.
    dy: float = 0.
    yaw: float = 0.


def contact(car, case, meter=None):
    e = Episode(car).reset(.31, case.location, case.dx, case.dy, case.yaw)
    e.meter = meter
    if e.advance(2100) or abs(e.out[10]) >= .08 or min(e.out[12], e.out[18]) < .30:
        raise RuntimeError(f"接近台沿前未站稳 {case}")
    e.u[0] = case.speed
    # 只用于设置试验截止时间。控制器和策略均不知道台阶位置、类型或高度。
    travel = (3.0 if case.location == "climb200" else 4.) - case.dx
    rc = e.advance(round((travel/case.speed+1.5)/.003), until_contact=True)
    if rc:
        raise RuntimeError(f"触台前控制异常 {rc}，试验条件为 {case}")
    return e if e.out[42] == 1 else None


def support(env, view, surfaces):
    data = env.data
    if not (env.out[42] == 7 and data.body("base_link").xmat[8] > math.cos(math.radians(8))
            and np.linalg.norm(data.qvel[:2]) < .12 and min(LiveSimulation.wheel_loads(view)) > 12):
        return False
    on_top = all(surfaces.intersection(side) for side in LiveSimulation._wheel_support_surfaces(view))
    return on_top and min(data.body(body).xpos[2] for body in ("lwlink", "rwlink")) > .20


def finish(start, action, location):
    e = Episode(start.car).restore(start)
    e.car.lib.NsSchedule(e.core, *action)
    m = e.car.m
    view = SimpleNamespace(model=m, data=e.data, ground_geoms=set(np.flatnonzero(e.car.ground)),
                           wheel_side={m.body("lwlink").id: 0, m.body("rwlink").id: 1})
    surfaces = RMUL_EAST_TOP if location == "rmul_high" else {"terrain_climb200_platform"}
    # 连续核验末尾的双轮承重、顶面、姿态和车速，避免把短暂腾空记为成功。
    rc = e.advance(1000)
    stable = 0.
    peak = float(e.out[47])
    hip = float(e.out[50])
    if not rc:
        for _ in range(100):
            rc = e.advance(4)
            if rc:
                break
            stable = stable + .012 if support(e, view, surfaces) else 0.
            peak = max(peak, float(e.out[47]))
            hip = max(hip, float(e.out[50]))
    passed = rc == 0 and stable >= 1.
    result = dict(action=action, ok=passed, error=rc, stable_s=round(stable, 3),
                  peak_deg=math.degrees(peak) if not rc else None, peak_hip_nm=hip if not rc else None,
                  reward=(1. - .15*peak - .001*hip if passed else -1.))
    if e.meter is not None:
        result["power"] = e.meter.report()
    return result


def features(e):
    # 只读触台时的型号、车速估计、俯仰、俯仰角速度和腿长。
    o = e.out
    return [e.car.mass, *map(float, (o[10], o[7], o[40], .5*(o[12]+o[18])))]


def fit(rows):
    # 固定动作和条件策略共用同一批回报，拟合时不保留台阶名称和位置。
    samples = [r for r in rows if r["obs"]]
    return dict(actions=SCHEDULES, observations=[r["obs"] for r in samples],
                returns=[[a["reward"] for a in r["outcomes"]] for r in samples])


def choose(policy, feature):
    # 单步动作价值用邻近接触状态的加权回报估计。型号不同的样本不互借。
    observations = np.array(policy["observations"])
    same = observations[:, 0] == feature[0]
    rewards = np.array(policy["returns"])[same]
    distance = (observations[same, 1:] - feature[1:]) / [.055, .016, .35, .006]
    d = np.sum(distance**2, axis=1)
    weights = np.exp(-.5*(d-d.min()))
    fixed = int(np.argmax(np.mean(rewards, axis=0)))
    learned = int(np.argmax(np.average(rewards, axis=0, weights=weights)))
    return fixed, learned


def rollout(cars, case, training):
    e = contact(cars[case.kg], case)
    row = dict(case=asdict(case), obs=features(e) if e else None)
    if e:
        row.update(time_s=e.data.time, v_at_trigger=float(e.out[51]), reach_m=float(e.out[43]))
    if training is None:
        row["outcomes"] = [finish(e, action, case.location) for action in SCHEDULES] if e else []
    else:
        fixed, selected = choose(training, row["obs"]) if e else (0, 0)
        common = int(np.argmax(np.mean(training["returns"], axis=0)))
        row.update(selected=selected, fixed_index=fixed, common_index=common)
        result = {i: finish(e, SCHEDULES[i], case.location) if e else dict(ok=False, error="no_trigger")
                  for i in {0, common, fixed, selected}}
        row.update(original=result[0], common=result[common], fixed=result[fixed], learned=result[selected])
    return row


def train_cases():
    rng = np.random.default_rng(1213)
    for base in (.058, .071, .08, .092, .105, .122, .136, .156, .19, .25, .36, .51, .68):
        for dx in (1.28, 1.58):
            for kg in (14, 18):
                yield Approach(kg, round(base + rng.uniform(-.004, .004), 5), "climb200", dx,
                               float(rng.uniform(-.32, .32)), float(rng.uniform(-.009, .009)))


def test_cases():
    # 先测驾驶台预设位置，再按同一组速度增加未训练过的起点和朝向偏差。
    rng = np.random.default_rng(2413)
    nominal = [Approach(kg, speed, location)
               for speed in (.065, .075, .085, .095, .11, .13, .15, .23, .40, .63)
               for location in ("climb200", "rmul_high") for kg in (14, 18)]
    yield from nominal
    for case in nominal:
        yield Approach(case.kg, case.speed, case.location, float(rng.uniform(-.2, .2)),
                       float(rng.uniform(-.18, .18)), float(rng.uniform(-.025, .025)))


def run(args):
    start = time.monotonic()
    training = None
    if args.test:
        if args.policy:
            training = json.loads(args.policy.read_text(encoding="utf-8"))
        else:
            lines = (args.output / "climb-train.jsonl").read_text(encoding="utf-8").splitlines()
            if len(lines) != len(list(train_cases())):
                raise ValueError("训练样本尚未全部完成")
            training = fit([json.loads(line) for line in lines])
            (args.output / "climb.json").write_text(json.dumps(training), encoding="utf-8")
        if not np.array_equal(training["actions"], SCHEDULES):
            raise ValueError("试验动作和策略不一致")
    cases = list(test_cases() if args.test else train_cases())
    dest = args.output / ("climb-test.jsonl" if args.test else "climb-train.jsonl")
    with fleet(args.output, "course") as cars, ThreadPoolExecutor(args.workers) as pool:
        with dest.open("w", encoding="utf-8") as file:
            for i, row in enumerate(pool.map(lambda case: rollout(cars, case, training), cases), 1):
                print(json.dumps(row, allow_nan=False), file=file, flush=True)
                if args.test:
                    outcome = tuple(row[k]["ok"] for k in ("original", "common", "fixed", "learned"))
                else:
                    outcome = "".join("+" if a["ok"] else "-" for a in row["outcomes"]) or "no_contact"
                print(f'{i}/{len(cases)} {time.monotonic()-start:.1f}s', row["case"]["kg"],
                      row["case"]["speed"], outcome, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--test", action="store_true")
    parser.add_argument("--policy", type=Path, help="回放已有上台策略，配合 --test 使用")
    run(parser.parse_args())
