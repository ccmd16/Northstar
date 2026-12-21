"""用完整驾驶回合做近端策略优化（PPO）。保留验证集最优策略，测试集不参与训练。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import torch
from torch import nn

from NorthstarEnv import DEFAULT, fleet
from DriveTrials import ACTIONS, Rollouts, TrainingLog, broad_trials, random_trials, score, validation


def network(inputs, outputs):
    return nn.Sequential(nn.Linear(inputs, 32), nn.Tanh(), nn.Linear(32, 32), nn.Tanh(), nn.Linear(32, outputs))


class Learner:
    def __init__(self, mode, channels, inputs=14, outputs=3):
        self.mode, self.channels, self.outputs = mode, channels, outputs
        self.actor = network(inputs, channels.stop - channels.start)
        self.value = network(inputs, 1)
        nn.init.zeros_(self.actor[-1].weight)
        nn.init.zeros_(self.actor[-1].bias)
        self.actor_opt = torch.optim.Adam(self.actor.parameters(), lr=.00075)
        self.value_opt = torch.optim.Adam(self.value.parameters(), lr=.002)
        self.batch = []

    @torch.no_grad()
    def act(self, obs, explore=False):
        x = torch.from_numpy(obs)
        mean = self.actor(x)
        raw = mean
        if explore:
            raw = mean + self.sigma * torch.randn_like(mean)
            self.batch.append((x, raw, mean, self.value(x).squeeze(-1)))
        actions = np.zeros((len(x), self.outputs), np.float32)
        actions[:, self.channels] = torch.tanh(raw).numpy()
        return actions

    def sample(self, x):
        return self.act(x, True)

    def update(self, reward, valid):
        x, raw, old, values = (torch.stack(column) for column in zip(*self.batch))
        self.batch.clear()
        # 发生故障的那一步仍需学习，后面未执行的补齐帧不进入损失。
        alive = torch.from_numpy(valid)
        mask = torch.cat((torch.ones_like(alive[:1]), alive[:-1]))
        advantage = torch.empty_like(values)
        future = next_value = 0.
        for i in reversed(range(len(reward))):
            td = torch.from_numpy(reward[i]) + .985*alive[i]*next_value - values[i]
            future = td + .985*.955*alive[i]*future
            advantage[i] = future
            next_value = values[i]
        x, raw, old, targets, adv = (item[mask] for item in (x, raw, old, values+advantage, advantage))
        adv = (adv - adv.mean()) / (adv.std()+1e-6)
        # tanh 前后的概率比相同，直接用采样时的高斯变量避免饱和后反算。
        for epoch in range(6):
            for idx in torch.randperm(len(x)).split(384):
                mean = self.actor(x[idx])
                diff = ((raw[idx]-old[idx])**2 - (raw[idx]-mean)**2).sum(-1)/(2*self.sigma**2)
                ratio = diff.exp()
                actor_loss = -torch.minimum(ratio*adv[idx], ratio.clamp(.8, 1.2)*adv[idx]).mean()
                value_loss = (self.value(x[idx]).squeeze(-1)-targets[idx]).square().mean()
                for opt, model, loss in ((self.actor_opt, self.actor, actor_loss),
                                         (self.value_opt, self.value, value_loss)):
                    opt.zero_grad(set_to_none=True)
                    loss.backward()
                    nn.utils.clip_grad_norm_(model.parameters(), 1.)
                    opt.step()
            with torch.no_grad():
                kl = (self.actor(x)-old).square().sum(-1).mean()/(2*self.sigma**2)
            if kl > .025:
                break

    def config(self):
        return dict(mode=self.mode, layers=[param.detach().numpy().tolist() for param in self.actor.parameters()])


def train(rollouts, mode, seed, args):
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    agent = Learner(mode, ACTIONS[mode])
    name = f"ppo-{mode}" + ("-supply" if args.vary_supply else "")
    log = TrainingLog(args.output, name, seed)
    broad = mode == "broad"
    sample = broad_trials if broad else random_trials
    dev = validation(broad)
    for iteration in range(1, args.iterations+1):
        progress = (iteration-1) / max(1, args.iterations-1)
        agent.sigma = .48 - .33*progress
        agent.actor_opt.param_groups[0]["lr"] = .00075*(1-.85*progress)
        trials = sample(rng, args.batch)
        reward, ok = rollouts.run(trials, agent.sample, learn=True, broad=broad)
        agent.update(reward, ok)
        if iteration == 1 or iteration % 12 == 0 or iteration == args.iterations:
            rows = rollouts.run(dev, agent.act, broad=broad)
            log.record(iteration, rows, agent.config(), train_loss=float(-reward.mean()))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--modes", nargs="+", choices=ACTIONS, default=["ramp", "torque", "both"])
    parser.add_argument("--seeds", type=int, nargs="+", default=[1213, 2413])
    parser.add_argument("--iterations", type=int, default=180)
    parser.add_argument("--batch", type=int, default=12)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--vary-supply", action="store_true", help="随机化两轮供电、可用储能和母线电压")
    args = parser.parse_args()
    torch.set_num_threads(1)
    with fleet(args.output) as cars, ThreadPoolExecutor(args.workers) as pool:
        driver = Rollouts(cars, pool)
        print("baseline", score(driver.run(validation(), lambda x: (0., 0., 0.))), flush=True)
        for seed in args.seeds:
            for mode in args.modes:
                if args.vary_supply:
                    from PowerStudy import SupplyTraining
                    driver = SupplyTraining(cars, pool, seed)
                train(driver, mode, seed, args)
