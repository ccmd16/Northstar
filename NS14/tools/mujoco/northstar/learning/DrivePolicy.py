"""只用 NumPy 读取实验权重，回放无需安装训练框架。"""
import json
from pathlib import Path

import numpy as np

from DriveTrials import ACTIONS


def slope(accel, brake):
    def act(x):
        y = np.zeros((len(x), 3), np.float32)
        y[:, 0] = np.where(x[:, 0] == 0., brake, accel)
        return y
    return act


def linear(weights):
    """只学 27 个系数。前后换向时保留斜率，对轮腿反馈使用有符号的量。"""
    def act(x):
        ratio = np.column_stack((np.ones(len(x), np.float32), abs(x[:, [0, 2, 3, 4, 6, 7]]), x[:, 11], x[:, 13]))
        feedback = x[:, [0, 2, 3, 5, 6, 7, 8, 9, 10]]
        features = np.stack((ratio, feedback, feedback), axis=1)
        return np.tanh((weights*features).sum(2))
    return act


def load_policy(path):
    return from_config(json.loads(Path(path).read_text(encoding="utf-8")))


def from_config(config):
    mode = config["mode"]
    if mode == "fixed":
        return slope(config["accel"], config["brake"])
    if mode == "linear":
        return linear(np.array(config["weights"], np.float32))
    width, channels = (6, slice(0, 6)) if mode == "direct" else (3, ACTIONS[mode])
    params = [np.array(p, np.float32) for p in config["layers"]]

    def act(x):
        y = np.zeros((len(x), width), np.float32)
        for weights, bias in zip(params[::2], params[1::2], strict=True):
            x = np.tanh(x @ weights.T + bias)
        y[:, channels] = x
        return y
    return act
