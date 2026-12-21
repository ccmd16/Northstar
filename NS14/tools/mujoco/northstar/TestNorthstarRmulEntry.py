"""用驾驶台的 W 指令核对北极星从 RMUL 西门外真实驶入。"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "reference"))
from OfflineDrive import run_physics
from ViewOwnWbr import LiveSimulation
from WbrTerrain import RMUL_BOUNDS_M, ground_height
from WbrVehicle import WbrVehicle


def run_case(output, opened, close_in_passing=False):
    vehicle = WbrVehicle(HERE / "arbatos_vehicle.json")
    live = LiveSimulation(output, terrain="course", vehicle=vehicle)
    speed, leg = .65, .20
    wall_x = RMUL_BOUNDS_M["x"][0]
    inside_x = wall_x + .30
    samples = []
    safety_event = None
    close_requested = False

    def before_step(sim):
        nonlocal close_requested
        t = float(sim.data.time)
        if t >= 12. or safety_event is not None or (samples and samples[-1]["base_x_m"] >= 37.5):
            return False
        if close_in_passing and sim.data.qpos[0] >= wall_x:
            close_requested = True
        sim.command(["w"] if t >= 3. else [], drive_speed=speed, turn_speed=1.2, controller="own",
                    stage=3, leg_length=leg, location="rmul_entry", rmul_gate_open=opened and not close_requested)
        return True

    def after_step(sim):
        nonlocal safety_event
        if sim.active_location != "rmul_entry":
            return
        t = float(sim.data.time)
        with sim.lock:
            state = sim.state
            pitch, roll = (float(state.get(f"{axis}_deg") or 0.) for axis in ("pitch", "roll"))
            ready = bool(state.get("own_ready"))
            status = str(state.get("status", ""))
        if max(abs(pitch), abs(roll)) >= 35. or "已倒地" in status:
            safety_event = status
        if samples and t - samples[-1]["time_s"] < .004:
            return
        samples.append(dict(time_s=t, base_x_m=float(sim.data.qpos[0]), gate_open=sim.rmul_gate_open,
            wheel_x_m=[float(sim.data.body(name).xpos[0]) for name in ("lwlink", "rwlink")],
            speed_x_mps=float(sim.data.qvel[0]), pitch_deg=pitch, roll_deg=roll,
            ready=ready, wheel_loads_n=sim.wheel_loads(), surfaces=sim._wheel_support_surfaces(),
            body_contact=sim._has_nonwheel_floor_contact()))

    run_physics(live, before_step, after_step)
    driving = [row for row in samples if row["time_s"] >= 3.]
    outside = next((row for row in driving if row["ready"]), None)
    crossed = next((row for row in driving if min(row["base_x_m"], *row["wheel_x_m"]) >= inside_x), None)
    final = driving[-1] if driving else None
    tail = [row for row in driving if final and row["time_s"] >= final["time_s"] - .5]
    loaded_fraction = sum(min(row["wheel_loads_n"]) > 15. and all(row["surfaces"])
                          for row in tail) / len(tail) if tail else 0.
    speed_tail = float(np.mean([row["speed_x_mps"] for row in tail])) if tail else 0.
    body_fraction = sum(row["body_contact"] for row in driving) / len(driving) if driving else 1.
    step_displacement = max((abs(b["base_x_m"] - a["base_x_m"]) for a, b in
                             zip(driving, driving[1:])), default=0.)
    center_height = ground_height(live.model, wall_x + .15, .1, data=live.data)
    wall_height = ground_height(live.model, wall_x + .15, .9, data=live.data)
    report = dict(opened=opened, close_in_passing=close_in_passing, commanded_speed_mps=speed, center_height_m=center_height,
                  adjacent_wall_height_m=wall_height, outside=outside, crossed=crossed, final=final,
                  tail_speed_mps=speed_tail, tail_wheel_load_fraction=loaded_fraction,
                  body_contact_fraction=body_fraction, max_sample_displacement_m=step_displacement,
                  safety_event=safety_event)
    from_outside = outside and max(outside["base_x_m"], *outside["wheel_x_m"]) < wall_x - 1.
    if opened:
        passed = (from_outside and crossed and final and final["base_x_m"] >= 37.5
                  and step_displacement < .04 and speed_tail >= .75 * speed and all(row["ready"] for row in tail)
                  and loaded_fraction >= .95 and body_fraction <= .01 and safety_event is None)
        if close_in_passing:
            passed = passed and close_requested and crossed["gate_open"] and not final["gate_open"] and center_height >= .419
        else:
            passed = passed and abs(center_height) < .002
    else:
        passed = (from_outside and final and final["base_x_m"] >= wall_x - .7 and crossed is None
                  and center_height >= .419)
    report["passed"] = bool(passed and wall_height >= .419)
    (output / "states.json").write_text(json.dumps(samples, ensure_ascii=False), encoding="utf-8")
    (output / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False), flush=True)
    return report["passed"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("local/diagnostics/northstar-rmul-entry"))
    args = parser.parse_args()
    cases = (("open", True, False), ("closed", False, False), ("close_in_passing", True, True))
    return 0 if all([run_case(args.output.resolve() / name, opened, closing)
                     for name, opened, closing in cases]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
