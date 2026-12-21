"""在原版驾驶台的起身验收里旁路记录电功率，避免让电源假设改变动作。"""
import argparse
import gc
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

from NorthstarEnv import DEFAULT, HERE
sys.path.insert(0, str(HERE.parent))
import TestNorthstarRiseRecovery as rise
from TestNorthstarPosture import verify


def run(output, mass, name, impulse, hold=1.):
    sim = rise.make_sim(output / name, "flat", mass == 14)
    sample = sim.motor_telemetry.snapshot
    step = sim._step_physics_locked
    trace = []

    def measure():
        step()
        motors = sample(sim.data)
        wheels, hips = motors["wheels"], motors["hips"]
        trace.append((float(sim.data.time),
                      sum(max(0., x["electrical_power_estimate_w"]) for x in wheels),
                      sum(max(0., x["mechanical_power_w"]) for x in hips),
                      sum(x["current_estimate_a"]**2 for x in wheels)/2,
                      sum(x["torque_nm"]**2 for x in hips)/4,
                      *(x["torque_nm"] for x in hips)))

    with patch.object(sim, "_step_physics_locked", measure), patch.object(rise, "make_sim", return_value=sim):
        if impulse is None:
            record = verify(sim, press_at=3., hold=hold)
            duration = record["duration_s"]["up"]
            # verify 先趴稳再等 hold 秒请求起身。收腿阶段早于双轮抬升，同样计入。
            since = next((t for t, phase in record["phases"] if phase == "prone"), float("inf"))
            start = next((r[0] for r in trace if r[0]-since >= hold), None)
        else:
            record, _ = rise.run_case(name, impulse, output, "flat", wait_for_rest=True, chassis_only=mass == 14)
            duration = record["rise_stable_s"]
            start = record["fall_snapshot"]["time_s"] if record["r_requested"] else None
    data = np.array(trace)
    # 统计从起身请求到确认站稳这段时间，剔除随后两秒的驾驶。
    row = dict(mass=mass, case=name, started=start is not None, stable_s=duration,
               passed=record["passed"], failures=record.get("failures", []), full_peak_w=float(data[:, 1].max()))
    if impulse is None and start is not None and hold >= 15.:
        # 单独量趴稳、尚未请求起身的末尾 15 秒，避免把收腿瞬间当成持续支撑。
        rest = data[(data[:, 0] > since+1e-6) & (data[:, 0] <= start+1e-6)][-15000:]
        if len(rest) != 15000:
            raise ValueError("趴姿未满 15 秒")
        row.update(prone_hips_nm=np.sqrt(np.mean(rest[:, 5:]**2, axis=0)).tolist(),
                   prone_wheel_a=float(np.sqrt(rest[:, 3].mean())), prone_mean_w=float(rest[:, 1].mean()))
    if start is not None:
        selected = data[data[:, 0] > start+1e-6]
        if duration is not None:
            selected = selected[:round(duration*1000)]
        if len(selected):
            row.update(peak_w=float(selected[:, 1].max()), mean_w=float(selected[:, 1].mean()),
                       above_ms=int(np.sum(selected[:, 1] > 240)), wheel_j=float(selected[:, 1].sum()*.001),
                       hip_mechanical_peak_w=float(selected[:, 2].max()),
                       wheel_rms_a=float(np.sqrt(selected[:, 3].mean())),
                       hip_rms_nm=float(np.sqrt(selected[:, 4].mean())))
    return row


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--mass", type=int, choices=(14, 18), nargs="+", default=(14, 18))
    parser.add_argument("--rest", action="store_true", help="两种车各趴稳 20 秒再起身，单测趴姿持续负荷")
    args = parser.parse_args()
    for kg in args.mass:
        directory = args.output.resolve() / f"rise-{kg}"
        directory.mkdir(parents=True, exist_ok=True)
        cases = [("prone", None)] if args.rest else [("prone", None), *rise.CASES.items()]
        filename = "rest.jsonl" if args.rest else "samples.jsonl"
        with (directory / filename).open("w", encoding="utf-8") as file:
            for case, initial in cases:
                gc.collect()
                result = run(directory, kg, case, initial, 20. if args.rest else 1.)
                print(json.dumps(result, allow_nan=False), file=file, flush=True)
                print(kg, case, result["stable_s"], result.get("peak_w"), result["failures"], flush=True)
