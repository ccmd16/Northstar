"""用未参加优化的连续转向、坡桥和起伏路检查已冻结的行驶策略。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path

import numpy as np

from DrivePolicy import load_policy, slope
from DriveTrials import observations
from NorthstarEnv import DEFAULT, DT, Episode, fleet


def run(start, policy, location, speed):
    env = Episode(start.car).restore(start)
    turn = location == "playground"
    distance = {"ramps": 19., "rough": 25., "playground": 6.*speed}[location]
    release = round(distance/speed/DT)
    command = np.zeros((release+120, 3), np.float32)
    command[:release, 0] = speed
    if turn:
        command[:release, 1] = 1.9*np.cos(np.arange(release)*DT*np.pi)
    mass = np.array([env.car.mass], np.float32)
    trajectory = []
    for u in command:
        env.u[:3] = u
        env.u[3:] = policy(observations(env.out[None, :], u[None, :], mass))[0]
        rc = env.advance()
        if rc:
            return dict(completed=False, error=rc, seconds=len(trajectory)*DT)
        o = env.out
        trajectory.append((*env.data.qpos[:2], o[51], o[41], o[47], o[42]))
    x, y, v, yaw, tilt, phase = np.asarray(trajectory).T
    end = {"rough": 38.2, "ramps": 32., "playground": start.data.qpos[0]+distance*.7}[location]
    drift = float(np.max(abs(y-start.data.qpos[1])))
    # 防止偏出车道、从坡旁绕行却算通过。单独保留停车和倾角读数。
    completed = min(x[-12:]) >= end and drift < (3.0 if turn else 1.25) and not phase.any()
    return dict(completed=bool(completed), error=0, end_x=float(x[-1]), drift_m=drift,
                peak_deg=float(np.degrees(tilt.max())), phase=int(phase.max()),
                mae=float(np.mean(abs(v-command[:, 0]))), yaw_mae=float(np.mean(abs(yaw-command[:, 1]))),
                brake_m=float(np.sum(abs(v[release:]))*DT), final_mps=float(np.max(abs(v[-16:]))))


def main(args):
    directory = args.policies or args.output / "policies"
    policies = {"original": slope(0., 0.)}
    policies.update({p.stem: load_policy(p) for p in sorted(directory.glob("*.json"))})
    if len(policies) == 1:
        raise FileNotFoundError(f"没有可对比的行驶策略 {directory}")
    rows = []
    with fleet(args.output, "course") as cars, ThreadPoolExecutor(args.workers) as pool:
        for location in ("playground", "ramps", "rough"):
            for length in (.20, .31):
                starts = {kg: Episode(car).reset(length, location) for kg, car in cars.items()}
                if any(pool.map(lambda e: e.advance(2100), starts.values())):
                    raise RuntimeError("初始状态异常")
                cases = [(kg, speed, name) for speed in (1.4, 2.25) for kg in starts for name in policies]
                futures = [pool.submit(run, starts[kg], policies[name], location, speed) for kg, speed, name in cases]
                for (kg, speed, name), future in zip(cases, futures):
                    rows.append(dict(location=location, length=length, mass=kg, speed=speed,
                                     policy=name, **future.result()))
                print(location, length, "completed", sum(r["completed"] for r in rows), "/", len(rows), flush=True)
                (args.output / "course.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--policies", type=Path)
    parser.add_argument("--workers", type=int, default=12)
    main(parser.parse_args())
