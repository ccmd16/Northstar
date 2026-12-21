"""站立点附近的模型学习。用短时试探辨识动力学，再用二次代价做价值迭代。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path

import numpy as np

from DriveTrials import Rollouts
from NorthstarEnv import DEFAULT, Episode, fleet

LENGTHS = (.20, .24, .28, .31)
TORQUE = np.array([20., 20., 5.2]*2)
ACTION_SCALE = np.array([.6, .6, .2]*2)
COST = np.array([1, 1, .2, .05, .05, .02]+[1, 1, 50]*2+[.03, .03, .1]*2)


def state(sensor, initial):
    """姿态和编码器相对交接时的站姿，角速度保留绝对值。只用于朝前站稳后的局部平衡。"""
    return np.concatenate(((sensor[..., 1:4]-initial[..., 1:4])*[50, 50, 10],
                           sensor[..., 4:7]*[2, 2, 1],
                           (sensor[..., 10::3]-initial[..., 10::3])*([40, 40, .7]*2),
                           sensor[..., 11::3]*([2, 2, .25]*2)), axis=-1)


def identify(start, seed, pairs=90):
    rng = np.random.default_rng(seed)
    env = Episode(start.car)
    base = start.car.m.body("base_link").id
    indices = start.car.indices
    initial = start.data.sensordata[indices]
    hold = initial[12::3]
    if pairs < 1:
        raise ValueError("每个站姿至少要有一对试探")
    samples = np.zeros((pairs, 15, 42))
    # 从相同快照施加相反的短时扰动，再撤去外力。两条轨迹相减以抵消静置漂移。
    for history in samples:
        actions = rng.normal(size=(len(history), 6))*.3
        push = rng.uniform(-1, 1, 6)*[33, 25, 45, 5, 5, 5]
        for sign in (1, -1):
            env.restore(start)
            env.u[:] = hold/TORQUE
            env.data.xfrc_applied[base, 1:] = sign*push[1:]
            for _ in range(2):
                if env.direct(sign*push[0]):
                    raise RuntimeError("站姿扰动异常")
            env.data.xfrc_applied[:] = 0.
            x = state(env.data.sensordata[indices], initial)
            for row, action in zip(history, sign*actions):
                env.u[:] = (hold+action*ACTION_SCALE)/TORQUE
                if env.direct(0.):
                    raise RuntimeError("试探力矩后仿真异常")
                y = state(env.data.sensordata[indices], initial)
                row += .5*sign*np.concatenate((x, action, y))
                x = y
    # 用当前 18 个状态和 6 个动作预测 12 毫秒后的状态。
    rows = samples.reshape(-1, samples.shape[-1])
    features = rows[:, :24]
    # 扩大样本量时保持每个样本的正则权重不变。
    penalty = .025*(pairs/90)*np.eye(24)
    return np.linalg.solve(features.T@features+penalty, features.T@rows[:, 24:]).T


def improve(model, cost=COST, effort=.03):
    # 轮子转角直接反映累计走了多远。只惩罚瞬时车速容易学出持续慢漂。
    q = np.diag(cost)
    r = np.eye(6)*effort
    a, b = model[:, :18], model[:, 18:]
    value = q
    for _ in range(400):
        gain = np.linalg.solve(r+b.T@value@b, b.T@value@a)
        closed = a-b@gain
        value = q+gain.T@r@gain+closed.T@value@closed
    return -gain*ACTION_SCALE[:, None]/TORQUE[:, None]


def assist(config):
    """保留原控制，只学前后方向的腿矩与轮矩修正，两种重量和所有腿长共用 12 个系数。"""
    gains = np.asarray(config["weights"]).reshape(2, 6)

    def bind(initial, masses, length):
        def act(sensor):
            x = state(sensor, initial)
            # 两侧编码器沿相反方向安装。相减取纵向运动，不把转向差速当成前后偏移。
            q = (x[:, 9:12]-x[:, 6:9])*.5
            v = (x[:, 15:18]-x[:, 12:15])*.5
            features = np.column_stack((x[:, 1], x[:, 4], q[:, :2].mean(1), v[:, :2].mean(1), q[:, 2], v[:, 2]))
            return np.tanh(features @ gains.T)
        return act
    return bind


def feedback(config):
    if config["mode"] == "assist":
        return assist(config)
    lengths = np.asarray(config["lengths"])
    gains = {int(k): np.asarray(v) for k, v in config["gains"].items()}

    def bind(initial, masses, length):
        if not lengths[0] <= length <= lengths[-1]:
            raise ValueError("腿长超出已辨识的站姿范围")
        # 只在交接时按指令腿长插值一次，后续不再读原控制的输出。
        hi = max(1, int(np.searchsorted(lengths, length)))
        w = (length-lengths[hi-1])/(lengths[hi]-lengths[hi-1])
        gain = np.array([(1-w)*gains[m][hi-1]+w*gains[m][hi] for m in masses])
        hold = initial[:, 12::3]/TORQUE

        def act(sensor):
            correction = np.einsum("ijk,ik->ij", gain, state(sensor, initial))
            return np.clip(hold+correction, -1., 1.)

        return act
    return bind


def train(args):
    with fleet(args.output) as cars, ThreadPoolExecutor(args.workers) as pool:
        starts = Rollouts(cars, pool, LENGTHS).starts
        models = dict(zip(starts, pool.map(lambda e: identify(e, args.seed, args.pairs), starts.values()), strict=True))
        np.savez(args.output / "dynamics.npz", poses=np.array(list(models)), dynamics=np.array(list(models.values())))
        gains = {key: improve(model) for key, model in models.items()}
        config = dict(mode="feedback", seed=args.seed, pairs=args.pairs, lengths=LENGTHS,
                      gains={kg: [gains[kg, h].tolist() for h in LENGTHS] for kg in cars})
        dest = args.output / "feedback.json"
        dest.write_text(json.dumps(config, allow_nan=False, separators=(",", ":")), encoding="utf-8")
        print("站姿数量", len(gains), "保存到", dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--seed", type=int, default=6789)
    parser.add_argument("--pairs", type=int, default=90, help="每种车型和站姿的正反试探对数")
    train(parser.parse_args())
