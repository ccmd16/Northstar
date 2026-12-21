"""在验证集挑选常数和策略，在独立指令上一次性对跑并保存逐例结果。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, replace
import json
from pathlib import Path
import shutil

import numpy as np

from NorthstarEnv import DEFAULT, fleet
from DriveTrials import Rollouts, Trial, broad_trials, score, validation
from DrivePolicy import load_policy, slope


def select_fixed(driver, output):
    results = []
    dev = validation()
    for a in (0., .2, .4, .6, .8, 1.):
        for b in (-.2, 0., .2, .4, .6, .8, 1.):
            rows = driver.run(dev, slope(a, b))
            results.append(dict(mode="fixed", accel=a, brake=b, score=score(rows),
                                failures=sum(row["failure"] for row in rows)))
        print("constant", a, min(r["score"] for r in results), flush=True)
    (output / "constants.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    return min(results, key=lambda r: (r["failures"], r["score"]))


def test_cases():
    trials = []
    for kg in (14, 18):
        for i, length in enumerate((.20, .23, .28, .31)):
            for j, v in enumerate((.35, .65, 1.21, 1.58)):
                for direction in (1, -1):
                    style = (i+j) % 4
                    turn = direction*.92 if style == 1 else 0.
                    push = -direction*36. if style == 2 else 0.
                    trials.append(Trial(kg, length, v*direction, (68, 77, 72, 83)[style],
                                        turn, push, style == 3))
    return trials


def stress_cases():
    return [Trial(kg, h, sign*v, 84, turn, push)
            for kg in (14, 18) for h in (.20, .31) for sign in (-1, 1)
            for v, turn, push in ((2.5, 0., 0.), (1.85, -1.8*sign, 65.*sign))]


def unseen_cases():
    # 扩大训练范围后另留一批全新指令，两个重量接受相同目标、换向和外力时序。
    cases = broad_trials(np.random.default_rng(52271), 48, (.205, .235, .275, .305))
    return [replace(case, mass=kg) for case in cases for kg in (14, 18)]


def stop_cases():
    # 持续驾驶 5.1 秒再松开 6.9 秒，另测不碰按键时的自行漂移。
    return [Trial(kg, h, v, 170, steps=400)
            for kg in (14, 18) for h in (.20, .31) for v in (0., .65, 1.5)]


def aggregate(rows):
    good = [r for r in rows if not r["failure"]]
    if not good:
        return dict(total=len(rows), failures=len(rows))
    metrics = ("mae", "moving_mae", "brake_m", "final_mps", "yaw_mae", "hip_rms_nm", "wheel_rms_nm")
    return dict(total=len(rows), failures=len(rows)-len(good), score=score(rows),
                peak_deg=max(r["peak_deg"] for r in good),
                peak_hip_nm=max(r["peak_hip_nm"] for r in good),
                **{key: float(np.mean([r[key] for r in good])) for key in metrics})


def evaluate(driver, policies, trials, output, label, batch):
    comparison = []
    for name, policy in policies.items():
        outcomes = []
        for i in range(0, len(trials), batch):
            outcomes.extend(driver.run(trials[i:i+batch], policy))
        summary = aggregate(outcomes)
        print(label, name, {k: round(v, 5) for k, v in summary.items()}, flush=True)
        comparison.append(dict(name=name, metrics=summary, rows=outcomes))
    result = dict(trials=[asdict(t) for t in trials], results=comparison)
    (output / f"{label}.json").write_text(json.dumps(result, allow_nan=False, indent=2), encoding="utf-8")


def select(driver, output):
    selected = output / "policies"
    selected.mkdir(parents=True, exist_ok=True)
    fixed_path = output / "constants.json"
    if fixed_path.is_file():
        rows = json.loads(fixed_path.read_text(encoding="utf-8"))
        fixed = min(rows, key=lambda r: (r["failures"], r["score"]))
    else:
        fixed = select_fixed(driver, output)
    (selected / "fixed.json").write_text(json.dumps(fixed, indent=2), encoding="utf-8")
    records = {}
    for path in sorted(output.glob("*/policy.json")):
        family = path.parent.name.rsplit("-", 1)[0]
        broad = family == "ppo-broad"
        dev_score = score(driver.run(validation(broad), load_policy(path), broad=broad))
        records.setdefault(family, []).append((dev_score, path))
    if not records:
        raise RuntimeError("没有找到训练结果")
    for family, options in records.items():
        best, path = min(options)
        print("selected", family, path.parent.name, best)
        shutil.copyfile(path, selected / (family + ".json"))
    return selected


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--policies", type=Path, help="待回放的权重目录，省略时从本次训练结果中选择")
    parser.add_argument("--workers", type=int, default=12)
    args = parser.parse_args()
    normal, extra, unseen = test_cases(), stress_cases(), unseen_cases()
    lengths = sorted({t.length for t in normal + extra + validation() + unseen})
    with fleet(args.output) as cars, ThreadPoolExecutor(args.workers) as pool:
        driver = Rollouts(cars, pool, lengths)
        directory = args.policies or select(driver, args.output)
        paths = sorted(directory.glob("*.json"))
        if not paths:
            parser.error("权重目录中没有可回放策略")
        policies = {"original": slope(0., 0.)}
        policies.update({p.stem: load_policy(p) for p in paths})
        for trials, name in ((normal, "test"), (extra, "stress"), (stop_cases(), "stop"), (unseen, "unseen")):
            evaluate(driver, policies, trials, args.output, name, args.workers)
