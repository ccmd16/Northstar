"""原车站稳后交出六路电机。只练原地平衡，交接后不读原控制器的输出。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time

import numpy as np

from NorthstarEnv import DEFAULT, fleet
from DriveTrials import Rollouts, Trial

EXTRA_LENGTHS = (.215, .255, .295)


def observe(sensor, initial, mass):
    # 轮子编码器从交接时刻开始计相对转角。惯导和关节只做量纲归一化。
    pos = sensor[:, 10::3] - initial
    return np.column_stack(((mass-16)*.5, sensor[:, 1:3]*14, sensor[:, 4:7]*.4,
                            pos*([7., 7., .08]*2), sensor[:, 11::3]*([.25, .25, .04]*2))).astype(np.float32)


def network(policy):
    def bind(initial, masses, length):
        zero = initial[:, 10::3]
        return lambda sensor: policy(observe(sensor, zero, masses))
    return bind


def load_balance(path):
    from DrivePolicy import from_config
    from LearnBalance import feedback
    config = json.loads(path.read_text(encoding="utf-8"))
    if config["mode"] in ("feedback", "assist"):
        return feedback(config)
    if config["mode"] != "direct":
        raise ValueError(f"不支持的独立平衡策略 {path}")
    return network(from_config(config))


def run(driver, masses, force, policy, train=False, length=.20, monitor=None, lateral=None):
    steps, n = force.shape
    envs = driver.reset([Trial(kg, length, 0., 1) for kg in masses])
    if monitor is not None:
        monitor.start(envs)
    indices = envs[0].car.indices
    if not all(np.array_equal(e.car.indices, indices) for e in envs):
        raise ValueError("传感器次序不一致")
    sensors = [e.data.sensordata for e in envs]
    poses = [e.data.qpos[:7] for e in envs]
    rates = [e.data.qvel[:2] for e in envs]
    start = np.array(poses)[:, :3]
    control = policy(np.array(sensors)[:, indices], masses, length) if policy is not None else None
    alive = np.ones(n, dtype=bool)
    reward = np.zeros((steps, n), np.float32)
    valid = np.zeros((steps, n), bool)
    peak = np.zeros((n, 3))
    # 纵向力由两种控制入口的同一物理步施加，侧向力只写到仿真外力数组。
    side = [e.data.xfrc_applied[e.car.m.body("base_link").id] for e in envs] if lateral is not None else []
    for t in range(steps):
        ids = np.flatnonzero(alive)
        for j, load in enumerate(side):
            load[1] = lateral[t, j]
        # 两个输出只修正原控制的腿矩和轮矩，六个输出则直接接管电机。
        direct = False
        if control is not None:
            a = control(np.array(sensors)[:, indices])
            if a.shape not in ((n, 2), (n, 6)):
                raise ValueError("平衡策略须给出两项修正或六路电机指令")
            direct = a.shape[1] == 6
            for j in ids:
                envs[j].u[-a.shape[1]:] = a[j]
        if direct:
            rc = list(driver.pool.map(lambda j: envs[j].direct(force[t, j]), ids))
        else:
            for j in ids:
                envs[j].u[2] = force[t, j]
            rc = list(driver.pool.map(lambda j: envs[j].advance(4), ids))
        if any(code not in (0, 60) for code in rc):
            raise RuntimeError(f"独立平衡仿真异常 {rc}")
        alive[ids] = np.array(rc) == 0
        valid[t] = alive
        q = np.array(poses)
        tilt = np.arccos(np.clip(1-2*(q[:, 4]**2 + q[:, 5]**2), -1, 1))
        travel = np.linalg.norm(q[:, :2] - start[:, :2], axis=1)
        height = abs(q[:, 2] - start[:, 2])
        speed = np.linalg.norm(np.array(rates), axis=1)
        peak = np.maximum(peak, np.column_stack((tilt, travel, height)))
        if monitor is not None:
            monitor.sample(t, tilt, speed, alive)
        error = 16*tilt**2 + 6*travel**2 + 250*height**2 + 1.5*speed**2
        reward[t] = np.where(alive, np.exp(-error), -4.)
        if not alive.any():
            break
    if train:
        return reward[:t+1], valid[:t+1]
    return [dict(mass=int(masses[j]), length=length, duration_s=.012*steps,
                 survived=bool(alive[j]), seconds=round(.012*int(valid[:, j].sum()), 3),
                 peak_deg=float(np.degrees(peak[j, 0])), drift_m=float(peak[j, 1]),
                 height_error_m=float(peak[j, 2]), end_mps=float(speed[j]),
                 held=bool(alive[j] and peak[j, 0] < np.radians(15) and peak[j, 1] < .4
                           and peak[j, 2] < .05 and speed[j] < .12),
                 score=float(np.mean(reward[:, j]))) for j in range(n)]


def imitate(driver, model, seed):
    """在受推的原控制轨迹上学习六路输出。交接后不再查询示范。"""
    import torch
    rng = np.random.default_rng(seed+1)
    mass = np.resize([14, 18], 32)
    envs = driver.reset([Trial(kg, .20, 0., 1) for kg in mass])
    force = rng.uniform(-36., 36., size=(len(envs), 8))
    inputs = np.empty((200, len(envs), 18), np.float32)
    labels = np.empty((200, len(envs), 6), np.float32)

    def demonstrate(j):
        e = envs[j]
        scale = np.array([20., 20., 5.2]*2)
        zero = e.data.sensordata[e.car.indices][10::3]
        for t in range(len(inputs)):
            sensor = e.data.sensordata[e.car.indices]
            inputs[t, j] = observe(sensor[None], zero, mass[j:j+1])[0]
            e.u[2] = force[j, t//25] if 5 <= t%25 < 13 else 0.
            if e.advance(1):
                raise RuntimeError("示范输出无效")
            labels[t, j] = e.data.ctrl / scale
            if e.advance(3):
                raise RuntimeError("示范中断")

    list(driver.pool.map(demonstrate, range(len(envs))))
    x = torch.from_numpy(inputs.reshape(-1, 18))
    y = torch.from_numpy(labels.reshape(-1, 6))
    opt = torch.optim.Adam(model.actor.parameters(), lr=.003)
    for epoch in range(80):
        opt.param_groups[0]["lr"] = .003*(1.-.95*epoch/80)
        for ix in torch.randperm(len(x)).split(256):
            loss = (model.actor(x[ix]).tanh()-y[ix]).square().mean()
            opt.zero_grad(set_to_none=True)
            loss.backward()
            opt.step()


def train(driver, args):
    import torch
    from TrainDrive import Learner
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    rng = np.random.default_rng(args.seed)
    model = Learner("direct", slice(0, 6), inputs=18, outputs=6)
    mass = np.resize([14, 18], args.batch)
    dev = np.zeros((250, 6))
    dev[43:51] = [0, 0, -9, -9, 9, 9]
    name = "finetune" if args.imitate else "direct"
    folder = args.output / f"{name}-{args.seed}"
    folder.mkdir(parents=True, exist_ok=True)
    if args.imitate:
        imitate(driver, model, args.seed)
        config = dict(seed=args.seed, iteration=0, **model.config())
        (folder / "imitation.json").write_text(json.dumps(config, separators=(",", ":")), encoding="utf-8")
    sigma, lr = (.018, .00008) if args.imitate else (.12, .0006)
    best, history = -np.inf, []
    start = time.monotonic()
    for i in range(1, args.iterations+1):
        fraction = i/args.iterations
        model.sigma = sigma*(1-.75*fraction)
        model.actor_opt.param_groups[0]["lr"] = lr*(1-.8*fraction)
        pushes = np.zeros((125, len(mass)))
        for j in range(len(mass)):
            t = rng.integers(15, 84)
            pushes[t:t+8, j] = rng.uniform(-1, 1)*(4+18*fraction)
        reward, ok = run(driver, mass, pushes, network(model.sample), train=True)
        model.update(reward, ok)
        if i == 1 or i%20 == 0 or i == args.iterations:
            rows = run(driver, np.resize([14, 18], 6), dev, network(model.act))
            score = float(np.mean([r["score"] for r in rows]))
            record = dict(iteration=i, score=round(score, 5), seconds=round(time.monotonic()-start, 1),
                          held=sum(r["held"] for r in rows), alive_s=[r["seconds"] for r in rows],
                          max_drift_m=round(max(r["drift_m"] for r in rows), 3))
            if score > best:
                best = score
                config = dict(seed=args.seed, iteration=i, **model.config())
                (folder / "actor.json").write_text(json.dumps(config, separators=(",", ":")), encoding="utf-8")
            print(name, record, flush=True)
            history.append(record)
            (folder / "history.json").write_text(json.dumps(history, indent=2), encoding="utf-8")


def extra_cases():
    extra = np.zeros((500, 14))
    extra[135:147] = np.repeat([0., 8., -8., 22., -22., 32., -32.], 2)
    return [(length, extra) for length in EXTRA_LENGTHS]


def evaluate(driver, args):
    masses = np.tile([14, 18], 11)
    pushes = np.repeat([0., 4.5, -4.5, 10.5, -10.5, 17.5, -17.5, 25., -25., 35., -35.], 2)
    force = np.zeros((500, len(masses)))
    force[60:70] = pushes
    cases = [(.20, force), (.22, force), (.20, np.zeros((2500, 2)))]
    cases.extend(extra_cases())
    policies = {"original": None, "zero": network(lambda x: np.zeros((len(x), 6)))}
    for path in args.policy:
        name = path.parent.name if path.stem == "actor" else path.stem
        if name in policies:
            raise ValueError(f"平衡策略重名 {name}")
        policies[name] = load_balance(path)
    compare(driver, policies, cases, args.output / "direct.json")


def compare(driver, policies, cases, output):
    results = {}
    for name, policy in policies.items():
        results[name] = []
        # 同腿长、未练过的腿长及长时间静置分开计分。每一组都重新交接。
        for length, disturbance in cases:
            masses = np.resize([14, 18], disturbance.shape[1])
            rows = run(driver, masses, disturbance, policy, length=length)
            for row, forces in zip(rows, disturbance.T):
                row["push_n"] = float(forces[np.argmax(abs(forces))])
            results[name].extend(rows)
            print(name, length, "held", sum(r["held"] for r in rows),
                  "survived", sum(r["survived"] for r in rows), "total", len(rows), flush=True)
    output.write_text(json.dumps(results, indent=2, allow_nan=False), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--seed", type=int, default=3613)
    parser.add_argument("--batch", type=int, default=24)
    parser.add_argument("--iterations", type=int, default=320)
    parser.add_argument("--imitate", action="store_true", help="先用原控制示范初始化，再微调策略")
    parser.add_argument("--policy", type=Path, nargs="+", help="复测平衡策略，与原车和零力矩对照")
    args = parser.parse_args()
    with fleet(args.output) as cars, ThreadPoolExecutor(args.workers) as pool:
        driver = Rollouts(cars, pool, [.20, .22, *EXTRA_LENGTHS] if args.policy else [.20])
        if args.policy:
            evaluate(driver, args)
        else:
            train(driver, args)
