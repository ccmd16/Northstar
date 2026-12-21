"""按真实按键时序验证北极星上台后驻车、短移和松键制动。"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "reference"))
from OfflineDrive import run_physics
from TestNorthstarClimb import RMUL_EAST_TOP, RMUL_WEST_TOP
from ViewOwnWbr import LiveSimulation
from WbrVehicle import WbrVehicle


def run_case(location, mode, output, drive_speed=None, wait_after_reset=2., focus_loss=False):
    vehicle = WbrVehicle(HERE / "arbatos_vehicle.json")
    preset = vehicle.config["course_presets"][location]
    speed, length = preset["drive_speed_mps"], preset["leg_length_m"]
    target_surfaces = {
        "rmul_entry": RMUL_WEST_TOP,
        "rmul_high": RMUL_EAST_TOP,
        "step_auto": {"terrain_large100"},
        "climb200": {"terrain_climb200_platform"},
    }[location]
    live = LiveSimulation(output, terrain="course", vehicle=vehicle)
    live.location = location
    live.leg_length = length
    first_top = settled = mark = resumed = key_released = gate_passed = None
    controls, samples = [], []
    phases = []

    def before_step(sim):
        t = float(sim.data.time)
        if t < wait_after_reset:
            keys = []
        elif mark is None:
            keys = ["w", "g"] if location != "rmul_entry" or gate_passed is not None else ["w"]
        else:
            since = t - mark
            if mode == "release_before_park":
                keys = ["w"] if since < 1.00 else []
            else:
                if since < .40:
                    keys = ["w", "g"]
                elif since < 1.50:
                    keys = ["w"]
                elif mode == "creep" and 2.00 <= since < 2.70:
                    keys = ["w"]
                else:
                    keys = []
        if not controls or controls[-1]["keys"] != keys:
            controls.append(dict(t=t, keys=keys, x=float(sim.data.qpos[0])))
        resumed_drive = mode == "creep" and mark is not None and t - mark >= 2
        speed_request = drive_speed if resumed_drive and drive_speed is not None else speed
        sim.command(keys, drive_speed=speed_request, leg_length=length,
                    location=location, rmul_gate_open=True,
                    stop=focus_loss and resumed_drive and not keys)
        return t < (mark + 7 if mark is not None else wait_after_reset + 24.)

    def after_step(sim):
        nonlocal first_top, settled, mark, resumed, key_released, gate_passed
        t = float(sim.data.time)
        p = sim.step_climb_phase
        if not phases or p != phases[-1]["phase"]:
            phases.append(dict(t=t, phase=p, x=float(sim.data.qpos[0])))
        wheels = [sim.data.body(n) for n in ("lwlink", "rwlink")]
        if location == "rmul_entry" and gate_passed is None and all(w.xpos[0] > 36. for w in wheels):
            gate_passed = t
        if mark is not None or p >= 3:
            support = sim._wheel_support_surfaces()
            loads = sim.wheel_loads()
            on_top = all(target_surfaces.intersection(side) for side in support) and min(loads) > 12.
            if first_top is None and on_top:
                first_top = t
            if settled is None and p == 7:
                settled = t
            if mark is None:
                if (mode == "release_before_park" and p in (4, 5) and on_top or
                        mode != "release_before_park" and settled is not None):
                    mark = t
            if mark is not None and mode == "creep":
                if resumed is None and t >= mark + 2.00:
                    resumed = float(sim.data.qpos[0])
                if key_released is None and t >= mark + 2.70:
                    key_released = float(sim.data.qpos[0])
            sample = (not samples or t - samples[-1]["t"] >= .010)
            if sample:
                s = sim.state
                samples.append(dict(t=t, phase=p, x=float(sim.data.qpos[0]), vx=float(sim.data.qvel[0]),
                    ready=sim.own_ready, running=s.get("running"), pitch=s.get("pitch_deg"),
                    roll=s.get("roll_deg"), loads=loads, top=on_top, contact=support,
                    note=s.get("status")))

    run_physics(live, before_step, after_step)
    post = [r for r in samples if mark is not None and r["t"] >= mark]
    early = [r for r in post if r["t"] <= mark + (2.0 if mode == "creep" else 7.)]
    driving = [r for r in post if mode == "creep" and mark + 2.00 <= r["t"] < mark + 2.70]
    coast = [r for r in post if mode == "creep" and r["t"] >= mark + 2.70]
    tail = [r for r in post if r["t"] >= mark + 6.]
    early_motion = max((abs(r["x"] - early[0]["x"]) for r in early), default=math.inf)
    coast_distance = max((r["x"] - key_released for r in coast), default=None)
    creep_distance = key_released - resumed if resumed is not None and key_released is not None else None
    speed_tail = max((abs(r["vx"]) for r in tail), default=math.inf)
    continued_support = sum(r["top"] for r in tail) / len(tail) if tail else 0.
    no_loss = all(r["running"] and r["ready"] and max(abs(r["pitch"]), abs(r["roll"])) < 15. for r in post)
    passed = (first_top is not None and no_loss and continued_support >= .95
              and speed_tail < .04 and early_motion <= (.35 if mode == "release_before_park" else .15))
    creep_speed = max((r["vx"] for r in driving), default=None)
    if mode == "creep":
        passed = (passed and creep_speed is not None and creep_speed > .08
                  and creep_distance is not None and coast_distance is not None
                  and creep_distance + coast_distance >= .04 and coast_distance <= .18)
    stats = dict(location=location, mode=mode, focus_loss=focus_loss, passed=bool(passed),
        triggered=live.last_climb_resistance_n, gate_crossing_s=gate_passed,
        already_on_top_s=first_top, parked_s=settled, marked_s=mark, phase_transitions=phases, controls=controls,
        held_key_displacement_m=early_motion if math.isfinite(early_motion) else None,
        deliberate_creep_m=creep_distance, deliberate_creep_peak_mps=creep_speed, release_overrun_m=coast_distance,
        peak_speed_after_mark_mps=max((abs(r["vx"]) for r in post), default=None),
        peak_speed_after_second_release_mps=max((abs(r["vx"]) for r in coast), default=None),
        tail_max_speed_mps=speed_tail if math.isfinite(speed_tail) else None, tail_supported_fraction=continued_support,
        final=samples[-1] if samples else None)
    (output / "trace.json").write_text(json.dumps(samples, ensure_ascii=False), encoding="utf-8")
    (output / "summary.json").write_text(json.dumps(stats, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(stats, ensure_ascii=False), flush=True)
    return stats


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("hold", "creep", "release_before_park"), required=True)
    parser.add_argument("--location", choices=("rmul_high", "rmul_entry", "step_auto", "climb200"), default="rmul_high")
    parser.add_argument("--wait", type=float, default=2.)
    parser.add_argument("--drive-speed", type=float, default=1.05)
    parser.add_argument("--focus-loss", action="store_true", help="复现短按后切出页面，后台同时收到停止指令")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = run_case(args.location, args.case, args.output.resolve(), args.drive_speed, args.wait,
                      args.focus_loss)
    raise SystemExit(not result["passed"])
