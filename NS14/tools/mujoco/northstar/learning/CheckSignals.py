"""单独改变交接时的力矩读数、指令腿长或反馈延迟，检查平衡策略依赖哪些信号。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path

import numpy as np

from DriveTrials import Rollouts
from LearnBalance import feedback
from NorthstarEnv import DEFAULT, fleet
from TrainDirect import EXTRA_LENGTHS, compare, extra_cases


def change(policy, scale=1., fixed_length=None, delay=False):
    def bind(initial, masses, length):
        initial = initial.copy()
        initial[:, 12::3] *= scale
        act = policy(initial, masses, length if fixed_length is None else fixed_length)
        previous = initial

        def delayed(current):
            nonlocal previous
            result = act(previous)
            previous = current
            return result

        return delayed if delay else act
    return bind


def noisy(policy):
    """只扰动学习模块读到的信号，所有候选复用同一批噪声。量级是假设，未标定实车。"""
    def bind(initial, masses, length):
        rng = np.random.default_rng([20261213, round(1000*length)])

        def read(sensor):
            x = sensor.copy()
            # 在站立点附近，四元数的向量部分约为小角度的一半。
            x[:, 1:4] += rng.normal(0., np.radians(.1)/2, (len(x), 3))
            x[:, :4] /= np.linalg.norm(x[:, :4], axis=1, keepdims=True)
            x[:, 4:7] += rng.normal(0., .01, (len(x), 3))
            x[:, 10::3] += rng.normal(0., np.radians(.1), (len(x), 6))
            x[:, 11::3] += rng.normal(0., .05, (len(x), 6))
            return x

        act = policy(read(initial), masses, length)
        return lambda sensor: act(read(sensor))
    return bind


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--policy", type=Path, help="模型学习得到的反馈参数，默认用本次实验结果")
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--noise", action="store_true", help="同时复测惯导与编码器噪声、噪声加一帧延迟")
    args = parser.parse_args()
    path = args.policy or args.output / "feedback.json"
    config = json.loads(path.read_text(encoding="utf-8"))
    if config["mode"] not in ("feedback", "assist"):
        parser.error("需要站立反馈或站立修正的参数")
    policy = feedback(config)
    policies = dict(feedback=policy, delay=change(policy, delay=True))
    if config["mode"] == "feedback":
        policies.update(no_hold=change(policy, scale=0.), low=change(policy, scale=.95),
                        high=change(policy, scale=1.05), fixed_leg=change(policy, fixed_length=.20))
    if args.noise:
        policies.update(noise=noisy(policy), noise_delay=noisy(change(policy, delay=True)))
    with fleet(args.output) as cars, ThreadPoolExecutor(args.workers) as pool:
        driver = Rollouts(cars, pool, EXTRA_LENGTHS)
        compare(driver, policies, extra_cases(), args.output / "signals.json")
