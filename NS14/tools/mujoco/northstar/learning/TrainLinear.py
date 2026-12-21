"""成对扰动线性策略，使用整段驾驶回报更新系数，作为神经网络策略的独立对照。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from NorthstarEnv import DEFAULT, fleet
from DrivePolicy import linear
from DriveTrials import Rollouts, TrainingLog, random_trials, validation


def train(driver, seed, args):
    rng = np.random.default_rng(seed)
    log = TrainingLog(args.output, "linear", seed)
    weights = np.zeros((3, 9), np.float32)
    mean, variance = np.zeros_like(weights), np.zeros_like(weights)
    dev = validation()
    for i in range(1, args.iterations+1):
        fraction = (i-1) / max(1, args.iterations-1)
        step, sigma = .045*(1-.90*fraction), .11*(1-.78*fraction)
        noise = rng.standard_normal((args.pairs, *weights.shape)).astype(np.float32)
        trials = random_trials(rng, args.pairs)
        # 同一对从相同快照出发，收到完全一样的扰动和驾驶指令，只改变系数。
        candidates = weights + sigma*np.concatenate((noise, -noise))
        reward, _ = driver.run(trials+trials, linear(candidates), learn=True)
        pos, neg = np.split(np.mean(reward, axis=0), 2)
        # 压低单次摔倒对整批更新的影响，回报仍保留完整失败惩罚。
        gradient = np.einsum("i,ijk->jk", np.tanh((pos-neg)/.04), noise) / args.pairs
        mean = .9*mean + .1*gradient
        variance = .99*variance + .01*gradient**2
        weights += step*(mean/(1-.9**i))/(np.sqrt(variance/(1-.99**i))+1e-6)
        if i == 1 or i%12 == 0 or i == args.iterations:
            log.record(i, driver.run(dev, linear(weights)), dict(mode="linear", weights=weights.tolist()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--seeds", type=int, nargs="+", default=[1213, 2413])
    parser.add_argument("--iterations", type=int, default=180)
    parser.add_argument("--pairs", type=int, default=6)
    parser.add_argument("--workers", type=int, default=12)
    args = parser.parse_args()
    with fleet(args.output) as cars, ThreadPoolExecutor(args.workers) as pool:
        driver = Rollouts(cars, pool)
        for seed in args.seeds:
            train(driver, seed, args)
