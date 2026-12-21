"""北极星平地快跑回归：直接跑驾驶台的 LiveSimulation.physics 控制循环。

用法：
  local/cache/wbr-reference-20261003/.venv/Scripts/python.exe tools/mujoco/northstar/TestNorthstarDrive.py
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REFERENCE = HERE.parent / "reference"
if str(REFERENCE) not in sys.path:
    sys.path.insert(0, str(REFERENCE))

from OfflineDrive import run_physics
from ViewOwnWbr import LiveSimulation
from WbrVehicle import WbrVehicle


def cruise_start(raise_at: float | None, speed: float) -> float:
    # 按平衡控制器的起步斜率预留加速时间，再测匀速误差。
    return max(2.0, raise_at or 0.0) + 6.0 + speed


def run_case(output: Path, vehicle: WbrVehicle, requested_speed: float, duration: float,
             leg_length: float, terrain: str, location: str, raise_at: float | None,
             raised_leg_length: float | None, cruise_s: float = 5.,
             steer_s: float = 0., release_s: float = 4., turn_speed: float = 1.2) -> dict:
    """前进、持续、松键滑行、反向制动；每个用例使用驾驶台的完整控制循环。"""
    case_dir = output / (f"leg-{leg_length:.3f}-speed-{requested_speed:.2f}").replace(".", "p")
    case_dir.mkdir(parents=True, exist_ok=True)
    sim = LiveSimulation(case_dir, terrain=terrain, guide_rollers="passive", vehicle=vehicle)
    # 先设定驾驶台将用于 reset() 的腿长，避免用例中途切换高度。
    sim.leg_length = leg_length
    rows: list[dict] = []
    fallen_snapshot = None
    drive_at = 2.0
    cruise_at = cruise_start(raise_at, requested_speed)
    cruise_end = cruise_at + cruise_s
    release_at = cruise_end + steer_s
    reverse_at, stop_at = release_at + release_s, release_at + release_s + 4.

    # 直接对照控制器返回和模型输入，功率遥测不能在两者之间改写轮矩。
    command_step = sim.own_lib.OwnWbrCommandStep
    pending_wheels = None
    checked_steps = changed_steps = 0
    estimated_speed = peak_reference = peak_turn_reference = 0.

    def trace_command(handle, sensor, command, out):
        nonlocal pending_wheels, estimated_speed, peak_reference, peak_turn_reference
        error = command_step(handle, sensor, command, out)
        if not error:
            estimated_speed = float(out[10])
        if not error and drive_at <= sim.data.time < release_at and sim.own_ready:
            pending_wheels = (out[2], out[5])
            peak_reference = max(peak_reference, out[26])
            peak_turn_reference = max(peak_turn_reference, abs(out[28]))
        return error

    def command_for(t: float) -> list[str]:
        # 按 W 起步，按需高速转向，松键停车后再起步倒车，最后显式停机。
        if drive_at <= t < release_at:
            return ["w"]
        if reverse_at <= t < stop_at:
            return ["s"]
        return []

    def leg_length_for(t: float) -> float:
        return raised_leg_length if raise_at is not None and t >= raise_at else leg_length

    def before_step(live: LiveSimulation):
        t = float(live.data.time)
        if t >= duration:
            return False
        # 离线运行没有墙钟延迟，每个物理步刷新真实驾驶台的输入，不能触发 .35 秒失联保护。
        aim = math.degrees(turn_speed * (t - cruise_end))
        look = [math.remainder(aim, 360.), 0.] if cruise_end <= t < release_at else None
        live.command(command_for(t), drive_speed=requested_speed, turn_speed=turn_speed, look_deg=look,
                     controller="own", stage=3, leg_length=leg_length_for(t), location=location,
                     stop=t >= stop_at)
        return True

    def after_step(live: LiveSimulation):
        nonlocal fallen_snapshot, pending_wheels, checked_steps, changed_steps
        if pending_wheels is not None:
            checked_steps += 1
            changed_steps += int(pending_wheels != (live.data.ctrl[2], live.data.ctrl[5]))
            pending_wheels = None
        t = float(live.data.time)
        with live.lock:
            state = dict(live.state)
        if len(rows) == 0 or t - rows[-1]["time_s"] >= .01:
            heading = live.data.body("base_link").xmat.reshape(3, 3)[:2, 0]
            body_speed = float(live.data.qvel[:2] @ heading / max(1.e-8, np.linalg.norm(heading)))
            motors = live.motor_telemetry.snapshot(live.data)
            rows.append(dict(time_s=t, command="".join(command_for(t)),
                             x_m=float(live.data.qpos[0]), y_m=float(live.data.qpos[1]),
                             z_m=float(live.data.qpos[2]),
                             v_mps=body_speed, planar_speed_mps=float(np.linalg.norm(live.data.qvel[:2])),
                             controller_v_mps=estimated_speed, pitch_deg=state.get("pitch_deg"),
                             yaw_deg=math.degrees(math.atan2(float(heading[1]), float(heading[0]))),
                             roll_deg=state.get("roll_deg"), status=state.get("status"),
                             own_ready=state.get("own_ready"), qpos=live.data.qpos.tolist(),
                             qvel=live.data.qvel.tolist(),
                             wheel_pair_power_w=motors["electrical_power_estimate_w"],
                             wheel_peak_torque_nm=max(abs(axis["torque_nm"]) for axis in motors["wheels"]),
                             hip_peak_torque_nm=max(abs(axis["torque_nm"]) for axis in motors["hips"]),
                             leg_length_command_m=leg_length_for(t), explicit_stop=t >= stop_at,
                             nonwheel_floor_contact=live._has_nonwheel_floor_contact()))
        pitch = float(state.get("pitch_deg") or 0.0)
        roll = float(state.get("roll_deg") or 0.0)
        if fallen_snapshot is None and (abs(pitch) >= 60.0 or abs(roll) >= 60.0 or
                                        "已倒地" in str(state.get("status", ""))):
            fallen_snapshot = dict(time_s=t, requested_speed_mps=requested_speed,
                                   pitch_deg=pitch, roll_deg=roll,
                                   qpos=live.data.qpos.tolist(), qvel=live.data.qvel.tolist(),
                                   status=state.get("status"))

    sim.own_lib.OwnWbrCommandStep = trace_command
    try:
        run_physics(sim, before_step, after_step)
    finally:
        sim.own_lib.OwnWbrCommandStep = command_step
    if not rows:
        raise RuntimeError("驾驶台没有产生采样")
    scalar_fields = [key for key in rows[0] if key not in ("qpos", "qvel")]
    with (case_dir / "trace.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=scalar_fields)
        writer.writeheader()
        writer.writerows([{key: row[key] for key in scalar_fields} for row in rows])
    # 完整状态单独保留给受限自起用例；不写进 CSV 以免难以处理嵌套数组。
    (case_dir / "states.json").write_text(json.dumps(rows, ensure_ascii=False), encoding="utf-8")
    if fallen_snapshot is not None:
        (case_dir / "fall_snapshot.json").write_text(
            json.dumps(fallen_snapshot, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    forward = [r for r in rows if "w" in r["command"]]
    driving = [r for r in rows if cruise_at <= r["time_s"] < cruise_end]
    decel = [r for r in rows if reverse_at <= r["time_s"] < stop_at and r["v_mps"] is not None]
    released = [r for r in rows if release_at <= r["time_s"] < reverse_at]
    release_tail = [r for r in released if r["time_s"] >= reverse_at - .40]
    steering = [r for r in rows if cruise_end <= r["time_s"] < release_at]
    # 末段必须真正静止，避免只看刚撤力的瞬态。
    stopped = [r for r in rows if duration - 1.0 <= r["time_s"] <= duration and r["v_mps"] is not None]
    peak_pitch = max(abs(float(r["pitch_deg"] or 0.0)) for r in rows)
    peak_roll = max(abs(float(r["roll_deg"] or 0.0)) for r in rows)
    nonwheel_fraction = sum(bool(r["nonwheel_floor_contact"]) for r in forward) / len(forward) if forward else 1.0
    cruise_nonwheel_fraction = (
        sum(bool(r["nonwheel_floor_contact"]) for r in driving) / len(driving) if driving else 1.0)
    steady_speeds = [r["v_mps"] for r in driving]
    steady_speed = float(np.mean(steady_speeds)) if steady_speeds else None
    steady_speed_std = float(np.std(steady_speeds)) if steady_speeds else None
    reverse_mean = float(np.mean([r["v_mps"] for r in decel])) if decel else None
    stopped_peak_speed = max((abs(r["v_mps"]) for r in stopped), default=None)
    accelerate_time = next((r["time_s"] - drive_at for r in forward
                            if r["v_mps"] >= 0.90 * requested_speed), None)
    reverse_time = next((r["time_s"] - reverse_at for r in decel if r["v_mps"] < -0.05), None)
    release_time = next((r["time_s"] - release_at for r in released if r["planar_speed_mps"] < .08), None)
    last_moving = next((r for r in reversed(released) if r["planar_speed_mps"] >= .08), None)
    settled_time = next((r["time_s"] - release_at for r in released
                         if last_moving is None or r["time_s"] > last_moving["time_s"]), None)
    release_tail_speed = max((r["planar_speed_mps"] for r in release_tail), default=None)
    release_distance = sum(math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"])
                           for a, b in zip(released, released[1:]))
    # 分段累计，转过半圈或跨越正负 180° 时保留总转角。
    turn_deg = (abs(sum(math.remainder(b["yaw_deg"] - a["yaw_deg"], 360.)
                        for a, b in zip(steering, steering[1:]))) if steering else None)
    turn_min_speed = min((r["planar_speed_mps"] for r in steering), default=None)
    turn_passed = not steer_s or (turn_deg is not None and turn_deg >= 20. and turn_min_speed >= .65 * requested_speed)
    report = dict(requested_speed_mps=requested_speed, leg_length_m=leg_length,
                  raised_leg_length_m=raised_leg_length, terrain=terrain, location=location,
                  steer_s=steer_s, requested_turn_radps=turn_speed, turn_deg=turn_deg, turn_min_speed_mps=turn_min_speed,
                  simulated_s=rows[-1]["time_s"], cruise_at_s=cruise_at,
                  cruise_s=cruise_s,
                  steady_speed_mps=steady_speed, steady_speed_std_mps=steady_speed_std,
                  peak_reference_mps=peak_reference, peak_turn_reference_radps=peak_turn_reference,
                  wheel_steps_checked=checked_steps, wheel_steps_changed=changed_steps,
                  peak_forward_speed_mps=max((r["v_mps"] for r in forward), default=None),
                  accelerate_to_90pct_s=accelerate_time, reverse_to_negative_s=reverse_time,
                  released_to_below_point08_s=release_time, released_settled_s=settled_time,
                  release_window_s=release_s, released_distance_m=release_distance,
                  released_tail_speed_mps=release_tail_speed,
                  forward_wheel_pair_peak_w=max((r["wheel_pair_power_w"] for r in forward), default=None),
                  cruise_wheel_pair_peak_w=max((r["wheel_pair_power_w"] for r in driving), default=None),
                  wheel_peak_torque_nm=max(r["wheel_peak_torque_nm"] for r in rows),
                  hip_peak_torque_nm=max(r["hip_peak_torque_nm"] for r in rows),
                  peak_pitch_deg=peak_pitch, peak_roll_deg=peak_roll,
                  final_speed_mps=rows[-1]["v_mps"], fell=fallen_snapshot is not None,
                  fall_snapshot=str(case_dir / "fall_snapshot.json") if fallen_snapshot else None,
                  reverse_mean_mps=reverse_mean, stopped_peak_speed_mps=stopped_peak_speed,
                  nonwheel_floor_fraction_during_forward=nonwheel_fraction,
                  reference_reached=math.isclose(peak_reference, requested_speed, abs_tol=1.e-5),
                  nonwheel_floor_fraction_during_cruise=cruise_nonwheel_fraction,
                  stable=(checked_steps > 0 and changed_steps == 0 and
                          math.isclose(peak_reference, requested_speed, abs_tol=1.e-5) and
                          fallen_snapshot is None and peak_pitch < 30.0 and peak_roll < 30.0 and
                          nonwheel_fraction <= .05 and requested_speed > 0.0 and
                          steady_speed is not None and abs(steady_speed - requested_speed) <= .10 * requested_speed and
                          steady_speed_std is not None and steady_speed_std <= .05 and
                          turn_passed and release_time is not None and release_tail_speed is not None and
                          release_tail_speed < .08 and not any(r["nonwheel_floor_contact"] for r in released) and
                          reverse_time is not None and reverse_mean is not None and reverse_mean < 0.0 and
                          stopped_peak_speed is not None and stopped_peak_speed < .05))
    (case_dir / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                                               encoding="utf-8")
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("local/diagnostics/northstar-drive-1129"))
    parser.add_argument("--speeds", type=float, nargs="+", help="默认测试车型初始速度和平地入口速度")
    parser.add_argument("--leg-lengths", type=float, nargs="+", default=[.20, .26, .32])
    parser.add_argument("--raise-at", type=float, help="运行中切换腿高的时刻")
    parser.add_argument("--raised-leg-length", type=float)
    parser.add_argument("--terrain", choices=("flat", "course"), default="flat")
    parser.add_argument("--location", default="start")
    parser.add_argument("--cruise-seconds", type=float, default=5., help="加速后持续快跑的秒数")
    parser.add_argument("--steer-seconds", type=float, default=0., help="巡航后继续前进并向左移动鼠标的秒数")
    parser.add_argument("--turn-speed", type=float, default=1.2, help="底盘跟随的目标角速度，单位为弧度/秒")
    parser.add_argument("--chassis-only", action="store_true")
    parser.add_argument("--release-seconds", type=float, default=4., help="松键后观测的秒数，随后执行倒车")
    parser.add_argument("--duration", type=float, help="整段仿真时长，默认按各驾驶阶段计算")
    args = parser.parse_args()
    vehicle = WbrVehicle(HERE / "arbatos_vehicle.json", chassis_only=args.chassis_only)
    if args.speeds is None:
        args.speeds = [vehicle.config["initial_drive_speed_mps"],
                       vehicle.config["course_presets"]["playground"]["drive_speed_mps"]]
    heights = list(args.leg_lengths) + ([] if args.raised_leg_length is None else [args.raised_leg_length])
    if args.raise_at is not None and (not math.isfinite(args.raise_at) or args.raise_at < 0):
        parser.error("动态升腿时刻须为非负有限数")
    minimum_duration = (cruise_start(args.raise_at, max(args.speeds)) + args.cruise_seconds +
                        args.steer_seconds + args.release_seconds + 11.)
    if args.duration is None:
        args.duration = minimum_duration
    if (not math.isfinite(args.cruise_seconds) or args.cruise_seconds <= 0. or
            not math.isfinite(args.steer_seconds) or args.steer_seconds < 0. or
            not math.isfinite(args.turn_speed) or args.turn_speed < 0. or
            not math.isfinite(args.release_seconds) or args.release_seconds < 1. or
            not math.isfinite(args.duration) or args.duration < minimum_duration or
            not all(math.isfinite(v) and v > 0. for v in args.speeds)
            or not all(math.isfinite(v) and .18 <= v <= .32 for v in heights)
            or (args.raise_at is None) != (args.raised_leg_length is None)):
        parser.error(f"巡航时间须为正数，总时长至少 {minimum_duration:g} 秒。"
                     "速度须为正有限数，转向速度和持续时间须为非负有限数，腿长须为 0.18–0.32 m，动态升腿参数须成对给出")
    output = args.output.resolve()
    reports = [run_case(output, vehicle, speed, args.duration, leg, args.terrain, args.location,
                        args.raise_at, args.raised_leg_length, args.cruise_seconds,
                        args.steer_seconds, args.release_seconds, args.turn_speed)
               for leg in args.leg_lengths for speed in args.speeds]
    (output / "summary.json").write_text(json.dumps(dict(cases=reports,
        criterion=f"轮矩与控制器输出一致、参考速度达到输入目标、持续行驶 {args.cruise_seconds:g} 秒无翻倒、峰值俯仰/横滚均小于 30°、前进时非轮支撑不超过 5%、"
                  "巡航均速误差不超过输入目标的 10%、标准差不超过 0.05 m/s、松键末段低于 0.08 m/s、"
                  "若尝试转向则要求实际转角至少 20° 且保持至少 65% 目标速度、反向段均速小于零且达到 -0.05 m/s、"
                  "显式停机后小于 0.05 m/s"),
        ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(reports, ensure_ascii=False, indent=2))
    return 0 if all(item["stable"] for item in reports) else 1


if __name__ == "__main__":
    raise SystemExit(main())
