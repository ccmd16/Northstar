"""相同起点、相同指令，比速度跟踪、制动、倾角和执行器负荷。"""
from dataclasses import dataclass
import json
import math
import time

import numpy as np

from NorthstarEnv import DT, Episode

STEPS = 144
LENGTHS = (.20, .25, .31)
ACTIONS = {"ramp": slice(0, 1), "torque": slice(1, 3), "both": slice(0, 3), "broad": slice(0, 3)}


@dataclass(frozen=True)
class Trial:
    mass: int
    length: float
    speed: float
    release: int
    turn: float = 0.
    push: float = 0.
    reverse: bool = False
    steps: int = STEPS
    push_at: int = 51
    turn_at: int = 29
    reverse_at: int = 42

    def commands(self):
        u = np.zeros((self.steps, 3), np.float32)
        u[:self.release, 0] = self.speed
        if self.reverse:
            u[self.reverse_at:self.release, 0] *= -1
        u[self.turn_at:self.turn_at+25, 1] = self.turn
        u[self.push_at:self.push_at+4, 2] = self.push
        return u


def random_trials(rng, size):
    trials = []
    for i in range(size):
        trials.append(Trial((14, 18)[i%2], float(rng.choice(LENGTHS)),
                            float(rng.uniform(.28, 1.65)*rng.choice([-1, 1])),
                            int(rng.integers(59, 85)), float(rng.uniform(-1.3, 1.3)) if rng.random() < .4 else 0.,
                            float(rng.uniform(-40, 40)) if rng.random() < .5 else 0., rng.random() < .1))
    return trials


def broad_trials(rng, size, lengths=LENGTHS):
    """独立一组训练分布，随机化大扰动、转弯和换向时刻。"""
    return [Trial((14, 18)[i%2], float(rng.choice(lengths)),
                  float(rng.uniform(.24, 2.7)*rng.choice([-1, 1])), int(rng.integers(62, 91)),
                  float(rng.uniform(-2., 2.)) if rng.random() < .6 else 0.,
                  float(rng.uniform(-72., 72.)) if rng.random() < .7 else 0., rng.random() < .2,
                  push_at=int(rng.integers(15, 95)), turn_at=int(rng.integers(8, 49)),
                  reverse_at=int(rng.integers(31, 55))) for i in range(size)]


def validation(broad=False):
    return [Trial(kg, *case) for kg in (14, 18) for case in (
        (.20, .49, 64), (.25, -.82, 73, 1.), (.31, 1.12, 79, 0., -34.),
        (.20, -1.56, 75, -.7, 21.), (.31, -.64, 62), (.25, 1.37, 82, 0., 0., True))] + (
        broad_trials(np.random.default_rng(1799), 12) if broad else [])


def observations(o, cmd, mass):
    """只给当前驾驶指令、控制器状态、惯导和腿部估计。外力和物理真值留给评分。"""
    return np.column_stack((
        cmd[:, 0], cmd[:, 1], o[:, 10], o[:, 26], cmd[:, 0]-o[:, 26],
        (o[:, 26]-o[:, 10])*2, (o[:, 25]-o[:, 9])*3, o[:, 7]*15, o[:, 40],
        (o[:, 14]+o[:, 20]-.55335)*4, (o[:, 15]+o[:, 21])*.25,
        (o[:, 12]+o[:, 18]-.50)*8, o[:, 41], (mass-16)*.5
    )).astype(np.float32)


def costs(trace, actions, commands, ok, broad):
    error = abs(trace[:, :, 51] - commands[:, :, 0])
    yaw = trace[:, :, 41] - commands[:, :, 1]
    jerk = np.diff(actions, axis=0, prepend=np.zeros_like(actions[:1]))
    # 用实际速度打分，避免靠修改参考速度得分。力矩只进评分，不添加功率限制。
    tilt, wheel, fault = (28., .012, 35.) if broad else (5., .003, 10.)
    loss = (error + .35*error**2 + tilt*trace[:, :, 47]**2 + .025*yaw**2 +
            .00025*trace[:, :, 48] + wheel*trace[:, :, 49] + .008*(jerk**2).sum(2))
    loss[-1] += 8*abs(trace[-1, :, 51])
    return np.where(ok, loss, fault).astype(np.float32)


def summary(trial, trace, action, command, ok, loss):
    speed = trace[:, 51]
    error = abs(speed - command[:, 0])
    brake = speed[trial.release:]
    return dict(cost=float(np.mean(loss)), failure=not bool(ok.all()),
                mae=float(np.mean(error)), moving_mae=float(np.mean(error[:trial.release])),
                brake_m=float(np.sum(abs(brake))*DT), final_mps=float(np.mean(abs(speed[-12:]))),
                last_second_m=float(np.sum(abs(speed[-33:]))*DT),
                release_mps=float(speed[trial.release-1]),
                peak_deg=math.degrees(float(np.max(trace[:, 47]))),
                yaw_mae=float(np.mean(abs(trace[:, 41] - command[:, 1]))),
                hip_rms_nm=math.sqrt(float(np.mean(trace[:, 48]))),
                wheel_rms_nm=math.sqrt(float(np.mean(trace[:, 49]))),
                peak_hip_nm=float(np.max(trace[:, 50])), mean_action=np.mean(action, axis=0).tolist())


def step(env):
    return env.advance()


class Rollouts:
    """从同一站稳快照分叉。每个副本只在本次物理计算结束后复用。"""
    def __init__(self, cars, pool, lengths=LENGTHS):
        self.pool = pool
        self.cache = {m: [] for m in cars}

        def standing(key):
            kg, length = key
            env = Episode(cars[kg]).reset(length)
            # 抬到最高腿长后还需等待俯仰和纵向速度稳定。
            if env.advance(2100) or abs(env.out[10]) >= .08 or abs(env.out[7]) >= .0524:
                raise RuntimeError(f"无法站稳 {key}")
            return key, env

        self.starts = dict(pool.map(standing, [(kg, h) for kg in cars for h in lengths]))

    def reset(self, trials):
        envs = []
        counts = {kg: 0 for kg in self.cache}
        for trial in trials:
            kg = trial.mass
            start = self.starts[kg, trial.length]
            batch = self.cache[kg]
            if counts[kg] == len(batch):
                batch.append(Episode(start.car))
            envs.append(batch[counts[kg]].restore(start))
            counts[kg] += 1
        return envs

    def run(self, trials, policy, learn=False, broad=False):
        envs = self.reset(trials)
        kg = np.array([t.mass for t in trials], np.float32)
        commands = np.stack([t.commands() for t in trials], axis=1)
        trace = np.empty((*commands.shape[:2], 52), np.float32)
        actions = np.zeros_like(commands)
        ok = np.ones(commands.shape[:2], dtype=bool)
        state = np.stack([e.out for e in envs])
        alive = np.ones(len(envs), dtype=bool)
        for i, cmd in enumerate(commands):
            x = observations(state, cmd, kg)
            actions[i] = policy(x)
            if not np.isfinite(actions[i]).all() or np.max(abs(actions[i])) > 1:
                raise ValueError("策略动作超出归一化范围")
            for e, u, a in zip(envs, cmd, actions[i]):
                e.u[:3], e.u[3:] = u, a
            active = np.flatnonzero(alive)
            rc = list(self.pool.map(step, [envs[j] for j in active]))
            alive[active] = np.array(rc) == 0
            ok[i] = alive
            state = trace[i]
            state[:] = [e.out for e in envs]
        loss = costs(trace, actions, commands, ok, broad)
        if learn:
            return -loss, ok
        return [summary(t, trace[:, j], actions[:, j], commands[:, j], ok[:, j], loss[:, j])
                for j, t in enumerate(trials)]


def score(rows):
    return float(np.mean([row["cost"] for row in rows]))


class TrainingLog:
    def __init__(self, output, name, seed):
        self.seed = seed
        self.directory = output / f"{name}-{seed}"
        self.directory.mkdir(parents=True, exist_ok=True)
        self.start = time.monotonic()
        self.history = []
        self.best = float("inf")

    def record(self, iteration, rows, config, **metrics):
        error = score(rows)
        row = dict(iteration=iteration, seconds=round(time.monotonic()-self.start, 1),
                   score=error, failures=sum(r["failure"] for r in rows),
                   mae=float(np.mean([r["mae"] for r in rows])),
                   brake_m=float(np.mean([r["brake_m"] for r in rows])),
                   peak_deg=max(r["peak_deg"] for r in rows), **metrics)
        if error < self.best:
            self.best = error
            policy = dict(seed=self.seed, iteration=iteration, **config)
            (self.directory / "policy.json").write_text(json.dumps(policy, separators=(",", ":")), encoding="utf-8")
        print(self.directory.name, {k: round(v, 5) for k, v in row.items()}, flush=True)
        self.history.append(row)
        (self.directory / "history.json").write_text(json.dumps(self.history, indent=2), encoding="utf-8")
