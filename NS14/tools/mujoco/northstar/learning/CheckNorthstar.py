"""录制驾驶端实际控制输入，再由零动作训练环境从相同初态逐帧复算。"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

from NorthstarEnv import CONFIG, DEFAULT, HERE, Episode, WbrVehicle, fleet
sys.path.insert(0, str(HERE.parent))
from OfflineDrive import run_physics
from ViewOwnWbr import LiveSimulation


def record(output, mass, terrain, location, length):
    car = WbrVehicle(CONFIG, chassis_only=mass == 14)
    sim = LiveSimulation(output / "drive" / terrain / str(mass), terrain=terrain, vehicle=car)
    sim.leg_length, sim.location = length, location
    frames = []

    def command(s):
        t = s.data.time
        road = terrain == "course"
        if t >= (13.5 if road else 5.4) - 1e-6:
            return False
        keys = ["w"] if 1.8 <= t and (road or t < 3.6) else []
        look = None if road or t < 2.7 else [min(22., (t - 2.7)*40), 0.]
        s.command(keys, drive_speed=.65 if road else 1.1, look_deg=look,
                  controller="own", stage=3, leg_length=length, location=location)
        return True

    def sample(s):
        if round(1000*s.data.time) % 3 == 0:
            frames.append((s.last_control_input["command"][:2], s.data.qpos.copy(),
                           s.data.ctrl.copy(), s.step_climb_phase))

    run_physics(sim, command, sample)
    if not frames or not any(row[0][0] for row in frames):
        raise RuntimeError("驾驶端未进入行驶")
    return frames


def run(output, terrain):
    location, length = ("start", .20) if terrain == "flat" else ("climb200", .31)
    traces = {kg: record(output, kg, terrain, location, length) for kg in (14, 18)}
    results = []
    with fleet(output, terrain) as cars:
        for mass, car in cars.items():
            env = Episode(car).reset(length, location)
            errors = []
            for command, pose, ctrl, phase in traces[mass]:
                env.u[:2] = command
                rc = env.advance(1)
                if rc:
                    raise RuntimeError(f"{mass} kg 在 {env.data.time:.3f} 秒返回 {rc}")
                errors.append([np.max(abs(env.data.qpos[:3] - pose[:3])),
                               np.max(abs(env.data.qpos - pose)), np.max(abs(env.data.ctrl - ctrl)),
                               abs(env.out[42] - phase)])
            delta = np.array(errors)
            result = dict(mass=mass, terrain=terrain, frames=len(errors),
                          max_xyz_m=float(delta[:, 0].max()), max_qpos=float(delta[:, 1].max()),
                          max_ctrl_nm=float(delta[:, 2].max()), max_phase=float(delta[:, 3].max()),
                          first_diff_s=next((i*.003 for i, e in enumerate(errors, 1) if e[0] > 1e-6), None),
                          phase=int(env.out[42]), x=float(env.data.qpos[0]), z=float(env.data.qpos[2]))
            print(result, flush=True)
            results.append(result)
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    args = parser.parse_args()
    rows = run(args.output.resolve(), "flat") + run(args.output.resolve(), "course")
    (args.output / "check.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")
    if any(r["max_qpos"] > 1e-5 or r["max_ctrl_nm"] > 1e-3 or r["max_phase"] or
           (r["terrain"] == "course" and r["phase"] != 7) for r in rows):
        raise SystemExit("与驾驶端不一致，请在训练前复查轨迹")
