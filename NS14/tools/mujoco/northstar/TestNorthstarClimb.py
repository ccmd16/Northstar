"""按网页驾驶的物理循环验证自动攀台、G 辅助、真实触台和台顶双轮站稳。"""
import argparse
import gc
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "reference"))
from OfflineDrive import run_physics
from ViewOwnWbr import LiveSimulation
from WbrTerrain import RMUL_BOUNDS_M, RMUL_GATE_Y_M
from WbrVehicle import WbrVehicle
from TestNorthstarTerrain import run_case as drive_terrain


# 只接受实际 CAD 平台的 200 mm 顶面。
RMUL_EAST_TOP = {f"terrain_rmul_{index:04d}" for index in (1629, 1630, 1632, 1633)}
RMUL_WEST_TOP = {"terrain_rmul_1627"}
RMUL_GATE_INNER_X_M = 36.0


def run_case(name, output, speed=None, chassis_only=False):
    if name == "small":
        road = drive_terrain(output / name, 0., speed or .55, .31, 17., climb_assist=True, chassis_only=chassis_only)
        crossed = "4.0" in road["checkpoints"]
        return dict(case=name, passed=crossed and road["passed"] and road["max_step_climb_phase"] == 0,
                    crossed_15mm_edge=crossed, max_climb_phase=road["max_step_climb_phase"],
                    ordinary_driving_passed=road["passed"])
    vehicle = WbrVehicle(HERE / "arbatos_vehicle.json", chassis_only=chassis_only)
    location = {"high": "climb200", "high_auto": "climb200", "high_auto_fast": "climb200",
                "release": "climb200", "flat": "playground",
                "slow": "step_climb", "rmul_high": "rmul_high", "rmul_high_wait": "rmul_high",
                "rmul_no_g": "rmul_high", "rmul_gate_high": "rmul_entry",
                "rmul_gate_high_wait": "rmul_entry"}.get(name, "step_auto")
    through_gate = location == "rmul_entry"
    at_rmul = location in ("rmul_high", "rmul_entry")
    presets = vehicle.config["course_presets"]
    preset = presets[location]
    if name == "high_auto_fast":
        preset = dict(preset, drive_speed_mps=1.0)
    if at_rmul:
        target_surfaces = RMUL_WEST_TOP if through_gate else RMUL_EAST_TOP
    else:
        target_surfaces = {"terrain_climb200_platform" if location == "climb200" else "terrain_large100"}
    duration = {"rmul_entry": 24.0, "rmul_high": 15.0, "climb200": 14.0}.get(location, 9.0)
    press_at = {"rmul_high_wait": 20., "rmul_gate_high_wait": 20.,
                "high_auto": 8., "high_auto_fast": 8., "narrow_wait": 8.}.get(name, 2.)
    duration += press_at - 2.0
    # 低速只延长接近台阶的观察时间，触台后的动作、轮载和驻车判据不变。
    deadline = duration
    if speed is not None:
        deadline = max(duration, press_at + (duration - press_at) * preset["drive_speed_mps"] / speed)
        preset = dict(preset, drive_speed_mps=speed)
    automatic = name in ("no_g", "rmul_no_g", "high_auto", "high_auto_fast", "narrow_wait")
    check_opposition = name == "disabled"
    sim = LiveSimulation(output / name, terrain="course", vehicle=vehicle)
    sim.location = location
    sim.leg_length = preset["leg_length_m"]
    transitions = []
    trigger = None
    released = None
    cancelled = None
    min_foot_x = math.inf
    rearward_at = None
    max_return = 0.0
    final_support_s = 0.0
    last_sample = 0.0
    peak_opposition = 0.0
    peak_approach_speed = 0.0
    reached_top = False
    final_wheel_surfaces = []
    start_position = None
    gate_crossing = None
    first_face_contact = None
    final_position = None
    drive_start_position = None
    forward_speed = 0.0

    def before_step(s):
        nonlocal released
        t = float(s.data.time)
        if name == "release" and released is None and s.step_climb_phase == 2:
            released = t
        keys = []
        if t >= press_at:
            if name != "g_only":
                keys.append("w")
            # 只仿真驾驶员过门再按 G。控制器仍仅收到按键和自身测力。
            if (not automatic and released is None
                    and (not through_gate or gate_crossing is not None)):
                keys.append("g")
        s.command(keys, drive_speed=preset["drive_speed_mps"], leg_length=preset["leg_length_m"],
                  location=location, climb_assist_enabled=name != "disabled",
                  rmul_gate_open=True if through_gate else None)
        return t < deadline

    def after_step(s):
        nonlocal trigger, cancelled, min_foot_x, rearward_at, max_return
        nonlocal final_support_s, last_sample, peak_opposition
        nonlocal peak_approach_speed, reached_top, final_wheel_surfaces
        nonlocal start_position, gate_crossing, first_face_contact, final_position, forward_speed
        nonlocal drive_start_position, deadline
        t, phase = float(s.data.time), s.step_climb_phase
        if not transitions or transitions[-1][1] != phase:
            transitions.append((round(t, 4), phase))
        if released is not None and phase == 0 and cancelled is None:
            cancelled = t
        base = s.data.body("base_link")
        wheels = (s.data.body("lwlink"), s.data.body("rwlink"))
        heading = base.xmat.reshape(3, 3)[:, 0]
        foot_x = sum(float((wheel.xpos - base.xpos) @ heading) for wheel in wheels) / 2
        previous_speed = forward_speed
        forward_speed = float(s.data.qvel[:2] @ heading[:2])
        if start_position is None:
            start_position = base.xpos.tolist()
        if phase == 0 and t >= press_at:
            if drive_start_position is None:
                drive_start_position = base.xpos.tolist()
            peak_approach_speed = max(peak_approach_speed, forward_speed)
        if through_gate and gate_crossing is None and s.rmul_gate_open:
            y0, y1 = RMUL_GATE_Y_M
            if all(wheel.xpos[0] > RMUL_GATE_INNER_X_M and y0 < wheel.xpos[1] < y1 for wheel in wheels):
                gate_crossing = dict(time_s=t, position_m=base.xpos.tolist(), speed_mps=forward_speed)
        if first_face_contact is None and sum(s.climb_resistance_n) > 0:
            first_face_contact = dict(time_s=t, position_m=base.xpos.tolist(), speed_mps=previous_speed)
        if phase == 1 and trigger is None:
            trigger = dict(time_s=t, foot_x_m=foot_x, g=s.climb_assist_applied,
                           resistance_n=list(s.climb_resistance_n), speed_mps=forward_speed)
            if speed is not None:
                deadline = max(duration, t + 6.)
        if trigger is not None:
            min_foot_x = min(min_foot_x, foot_x)
            if rearward_at is None and trigger["foot_x_m"] - foot_x >= .15:
                rearward_at = t - trigger["time_s"]
            if phase >= 3:
                max_return = max(max_return, foot_x - min_foot_x)
        # 主动攀台关闭后，独立核对车辆确实顶到了台面。
        if check_opposition and phase == 0 and t >= press_at:
            peak_opposition = max(peak_opposition, sum(s.wheel_climb_resistance()))
        if t - last_sample < .010:
            return
        dt, last_sample = t - last_sample, t
        final_position = base.xpos.tolist()
        final_wheel_surfaces = s._wheel_support_surfaces()
        both_on_top = all(target_surfaces.intersection(side) for side in final_wheel_surfaces)
        if at_rmul:
            both_on_top = both_on_top and min(wheel.xpos[2] for wheel in wheels) > .20
        reached_top = reached_top or both_on_top
        upright = base.xmat[8] > math.cos(math.radians(8))
        supported = (phase == 7 and s.own_ready and s.state.get("running") and upright
                     and min(s.wheel_loads()) > 12 and np.linalg.norm(s.data.qvel[:2]) < .12
                     and both_on_top)
        final_support_s = final_support_s + dt if supported else 0.0

    run_physics(sim, before_step, after_step)
    triggered_correctly = (trigger is not None and trigger["g"] == (not automatic)
                           and sum(trigger["resistance_n"]) > 0)
    if automatic or name in ("narrow", "high", "slow", "rmul_high", "rmul_high_wait") or through_gate:
        passed = (triggered_correctly and rearward_at is not None and rearward_at < .45
                  and max_return >= .15 and final_support_s >= 1.0)
        if through_gate:
            passed = (passed and start_position[0] < RMUL_BOUNDS_M["x"][0]
                      and gate_crossing is not None and gate_crossing["speed_mps"] > 0
                      and gate_crossing["time_s"] < trigger["time_s"])
    elif name == "release":
        passed = (triggered_correctly and cancelled is not None and cancelled - released < .005
                  and all(phase == 0 for t, phase in transitions if t >= cancelled + .001))
    else:
        passed = (all(phase == 0 for _, phase in transitions)
                  and (not check_opposition or peak_opposition > 0.0))
        if at_rmul:
            passed = passed and not reached_top
    return dict(case=name, location=location, mass_kg=vehicle.config["mass_kg"], preset=preset, passed=bool(passed),
                phases=transitions, trigger=trigger, final_wheel_surfaces=final_wheel_surfaces,
                start_position_m=start_position, drive_start_position_m=drive_start_position,
                gate_crossing=gate_crossing, final_status=sim.state.get("status"),
                first_face_contact=first_face_contact, final_position_m=final_position,
                peak_approach_speed_mps=peak_approach_speed,
                independent_peak_resistance_n=peak_opposition, retract_150mm_s=rearward_at,
                forward_stroke_m=max_return, final_both_wheels_stable_on_top_s=final_support_s,
                release_s=released, cancelled_s=cancelled)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    cases = ("narrow", "narrow_wait", "high", "high_auto", "high_auto_fast", "slow",
             "rmul_high", "rmul_high_wait", "rmul_no_g",
             "rmul_gate_high", "rmul_gate_high_wait", "no_g", "disabled", "flat", "g_only",
             "release", "small")
    parser.add_argument("--chassis-only", action="store_true")
    parser.add_argument("--case", choices=cases, action="append")
    parser.add_argument("--speed", type=float, help="覆盖入口速度，单位为米/秒，同时记录首次触台前的实际速度")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.speed is not None and not (math.isfinite(args.speed) and args.speed > 0.):
        parser.error("--speed 需要正的有限数值")
    reports = []
    for case in args.case or cases:
        gc.collect()
        reports.append(run_case(case, args.output.resolve(), args.speed, args.chassis_only))
        print(json.dumps(reports[-1], ensure_ascii=False), flush=True)
    (args.output / "summary.json").write_text(
        json.dumps(reports, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    raise SystemExit(0 if all(row["passed"] for row in reports) else 1)
