"""北极星真实浅坑、小台沿与 100/200 mm 下沿验收；场地坐标只用于测量。"""
from __future__ import annotations

import argparse
import csv
import gc
import hashlib
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "reference"))
from OfflineDrive import run_physics
from ViewOwnWbr import LiveSimulation
from WbrTerrain import COURSE_SEGMENTS
from WbrVehicle import WbrVehicle


class TerrainVehicle(WbrVehicle):
    def __init__(self, height, chassis_only=False):
        super().__init__(HERE / "arbatos_vehicle.json", chassis_only=chassis_only)
        self.height = height

    def prepare_spec(self, spec, terrain):
        if self.height:
            # 复用正式场地的相同盒体、碰撞和材质，平台尾沿固定在 1.5 m。
            for name, *_ in COURSE_SEGMENTS:
                if name not in ("terrain_step20", "terrain_finish"):
                    spec.delete(spec.geom(name))
            platform = spec.geom("terrain_step20")
            platform.pos[:] = [-3.5, 0, (self.height - .30) / 2]
            platform.size[:] = [5, .6, (self.height + .30) / 2]
            ground = spec.geom("terrain_finish")
            ground.pos[:] = [10.75, 0, -.15]
            ground.size[:] = [9.25, .6, .15]
        else:
            # 保留正式 15 mm 浅坑、波形、15/20 mm 小台；尾部平地便于验证恢复。
            spec.delete(spec.geom("terrain_step30"))
            ground = spec.geom("terrain_finish")
            ground.pos[:] = [12.625, 0, -.15]
            ground.size[:] = [7.375, .6, .15]

    def standing_pose(self, model):
        pose = super().standing_pose(model)
        data = mujoco.MjData(model)
        data.qpos[:] = pose
        mujoco.mj_forward(model, data)
        wheel_x = np.mean([data.body(name).xpos[0] for name in ("lwlink", "rwlink")])
        pose[0] += (-1.5 if self.height else 0.) - wheel_x
        pose[2] += self.height
        return pose


def evaluate_features(rows, target_speed):
    """按第一次穿过两端的时刻取整段，停在上沿前也必须保留失败记录。"""
    reports = {}
    for name, start, end in (("pit15", 1.8, 2.8), ("wave10", 2.8, 3.8),
                             ("step15", 3.8, 4.7), ("step20", 4.8, 5.8)):
        begin = next((r for r in rows if r["x_m"] >= start), None)
        finish = next((r for r in rows if r["x_m"] >= end), None)
        segment = [r for r in rows if begin and r["time_s"] >= begin["time_s"] and
                   (finish is None or r["time_s"] <= finish["time_s"])]
        tail = [r for r in segment if finish and r["time_s"] >= finish["time_s"] - .3]
        nonwheel = sum(r["nonwheel_floor_contact"] for r in segment) / len(segment) if segment else 1.
        tilt = max((max(abs(r["pitch_deg"]), abs(r["roll_deg"])) for r in segment), default=180.)
        supported = sum(min(r["wheel_loads"]) > 15. for r in tail) / len(tail) if tail else 0.
        tail_speed = float(np.mean([r["v_mps"] for r in tail])) if tail else None
        reports[name] = dict(start_time_s=begin["time_s"] if begin else None,
                             finish_time_s=finish["time_s"] if finish else None,
                             nonwheel_fraction=nonwheel, peak_tilt_deg=tilt,
                             tail_mean_speed_mps=tail_speed, tail_loaded_fraction=supported,
                             passed=bool(finish and tilt < 30. and nonwheel <= .05 and
                                         supported >= .95 and tail_speed >= .75 * target_speed))
    return reports


def run_case(output, height, speed, leg, duration, climb_assist=False, verify_reverse=False,
             verify_stop=False, chassis_only=False):
    case = output / (f"drop{round(height * 1000):03d}-v{speed:.2f}-leg{leg:.2f}" +
                     ("-G" if climb_assist else "") + ("-reverse" if verify_reverse else "") +
                     ("-stop" if verify_stop else ""))
    case.mkdir(parents=True, exist_ok=True)
    bridge_source = (HERE.parent / "reference" / "OwnWbrBridge.c").read_bytes()
    (case / "OwnWbrBridge-source.c").write_bytes(bridge_source)
    live = LiveSimulation(case, terrain="course", guide_rollers="passive",
                          vehicle=TerrainVehicle(height, chassis_only))
    live.leg_length = leg
    control_out = np.zeros(40)
    command_step = live.own_lib.OwnWbrCommandStep

    def observed_step(handle, sensor, command, out):
        result = command_step(handle, sensor, command, out)
        control_out[:] = out[:40]
        return result

    live.own_lib.OwnWbrCommandStep = observed_step
    edge_x = 1.5 if height else 5.25
    initial_surface = "terrain_step20" if height else "floor"
    checkpoints = [edge_x] if height else [2., 2.6, 4., 4.25, 5., 5.25]
    rows, crossed = [], {}
    fallen = None
    release = None
    stop_observation_s = 2.5

    def before_step(sim):
        nonlocal release
        t = float(sim.data.time)
        last_edge = crossed.get(str(edge_x))
        continuation_s = 9. if verify_reverse else 2.5
        if (t >= duration or fallen is not None or
                release is not None and t - release["time_s"] >= stop_observation_s):
            return False
        if last_edge and t >= last_edge["time_s"] + continuation_s and rows[-1]["x_m"] >= edge_x + 1.:
            if not verify_stop:
                return False
            if release is None:
                release = dict(time_s=t, base_x_m=float(sim.data.qpos[0]))
        keys = (["w", "g"] if climb_assist else ["w"]) if t >= 4. else []
        if verify_reverse and last_edge and 2.5 <= t - last_edge["time_s"] < 5.5:
            keys = ["s"]
        if release is not None:
            keys = []
        sim.command(keys, drive_speed=speed, turn_speed=1.2,
                    controller="own", stage=3, leg_length=leg, location="start")
        return True

    def after_step(sim):
        nonlocal fallen
        t = float(sim.data.time)
        if rows and t - rows[-1]["time_s"] < .003:
            return
        with sim.lock:
            state = dict(sim.state)
        heading = sim.data.body("base_link").xmat.reshape(3, 3)[:2, 0]
        wheel_x = float(np.mean([sim.data.body(n).xpos[0] for n in ("lwlink", "rwlink")]))
        sensors = sim.last_control_input.get("sensor", []) if sim.last_control_input else []
        row = dict(time_s=t, x_m=wheel_x, base_x_m=float(sim.data.qpos[0]), z_m=float(sim.data.qpos[2]),
                   v_mps=float(sim.data.qvel[:2] @ heading / max(np.linalg.norm(heading), 1.e-8)),
                   pitch_deg=float(state.get("pitch_deg") or 0.),
                   roll_deg=float(state.get("roll_deg") or 0.),
                   gyro_pitch=float(sensors[5]) if sensors else None,
                   accel_z=float(sensors[9]) if sensors else None,
                   accel_x=float(sensors[7]) if sensors else None,
                   status=str(state.get("status", "")), ready=state.get("own_ready"), running=state.get("running"),
                   leg_applied_m=state.get("leg_length_applied_m"),
                   left_leg_m=state.get("left_leg_m"), right_leg_m=state.get("right_leg_m"),
                   theta_rad=float(control_out[14]), d_theta_radps=float(control_out[15]),
                   hip_tp_nm=float(control_out[16]), leg_f0_n=float(control_out[17]),
                   controller_v_mps=float(control_out[10]), v_ref_mps=float(control_out[26]),
                   step_climb_phase=int(state.get("step_climb_phase") or 0),
                   nonwheel_floor_contact=sim._has_nonwheel_floor_contact(),
                   wheel_support_surfaces=sim._wheel_support_surfaces(),
                   wheel_loads=sim.wheel_loads(), controls=sim.data.ctrl.tolist())
        rows.append(row)
        for checkpoint in checkpoints:
            if str(checkpoint) not in crossed and wheel_x >= checkpoint:
                crossed[str(checkpoint)] = {k: row[k] for k in ("time_s", "x_m", "base_x_m", "v_mps", "pitch_deg", "roll_deg")}
        if max(abs(row["pitch_deg"]), abs(row["roll_deg"])) >= 60. or "已倒地" in row["status"]:
            fallen = row

    run_physics(live, before_step, after_step)
    (case / "states.json").write_text(json.dumps(rows, ensure_ascii=False), encoding="utf-8")
    fields = [k for k in rows[0] if k not in ("controls", "wheel_loads", "wheel_support_surfaces")]
    with (case / "trace.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows({k: row[k] for k in fields} for row in rows)
    initial = [r for r in rows if 3. <= r["time_s"] < 4.]
    approach = [r for r in rows if edge_x - .8 <= r["x_m"] < edge_x - .1]
    edge = crossed.get(str(edge_x))
    stop = [r for r in rows if release and r["time_s"] > release["time_s"]]
    post = [r for r in rows if edge and r["time_s"] >= edge["time_s"] and
            (release is None or r["time_s"] <= release["time_s"])]
    final = [r for r in post if r["time_s"] >= post[-1]["time_s"] - 1.]
    initial_support = bool(initial) and all(r["wheel_support_surfaces"] == [[initial_surface], [initial_surface]]
                                          and min(r["wheel_loads"]) > 15. and r["ready"] for r in initial)
    initial_leg = float(np.mean([r["leg_applied_m"] for r in initial if r["leg_applied_m"] is not None]))
    landing = [r for r in post if not verify_reverse or r["time_s"] < edge["time_s"] + 2.5]
    post_fraction = sum(r["nonwheel_floor_contact"] for r in landing) / len(landing) if landing else 1.
    initial_fraction = sum(r["nonwheel_floor_contact"] for r in initial) / len(initial) if initial else 1.
    approach_speed = float(np.mean([r["v_mps"] for r in approach])) if approach else None
    final_speed = float(np.mean([r["v_mps"] for r in final])) if final else None
    reverse = [r for r in post if 4.5 <= r["time_s"] - edge["time_s"] < 5.5] if verify_reverse else []
    reverse_speed = float(np.mean([r["v_mps"] for r in reverse])) if reverse else None
    peak_pitch = max((abs(r["pitch_deg"]) for r in post), default=180.)
    peak_roll = max((abs(r["roll_deg"]) for r in post), default=180.)
    # 覆盖整段小障碍的触地与倾斜，不只检查末尾下沿。
    driving = [r for r in rows if r["time_s"] >= 4.]
    drive_nonwheel = sum(r["nonwheel_floor_contact"] for r in driving) / len(driving)
    stopped_tail = [r for r in stop if r["time_s"] >= stop[-1]["time_s"] - .5]
    stop_speed = max((abs(r["v_mps"]) for r in stopped_tail), default=None)
    stop_advance = max((r["base_x_m"] - release["base_x_m"] for r in stop), default=None)
    last_moving = next((r for r in reversed(stop) if abs(r["v_mps"]) >= .04), None)
    stop_time = last_moving["time_s"] - release["time_s"] if last_moving else None
    stop_passed = bool(release and stop and stop[-1]["time_s"] - release["time_s"] >= stop_observation_s - .005
        and stop_time is not None and stop_time <= 2.0 and stop_speed < .04 and stop_advance < .60
        and all(r["running"] and r["ready"] and min(r["wheel_loads"]) > 15. for r in stopped_tail))
    report = dict(height_m=height, requested_speed_mps=speed, leg_length_m=leg, climb_assist=climb_assist,
                  features=evaluate_features(rows, speed) if height == 0. else {},
                  bridge_sha256=hashlib.sha256(bridge_source).hexdigest(),
                  compiled_platform_pos_m=live.model.geom("terrain_step20").pos.tolist(),
                  compiled_platform_half_size_m=live.model.geom("terrain_step20").size.tolist(),
                  initial_wheel_support=initial[0]["wheel_support_surfaces"] if initial else None,
                  initial_support_ok=initial_support, initial_leg_applied_m=initial_leg,
                  initial_nonwheel_fraction=initial_fraction,
                  approach_mean_speed_mps=approach_speed, checkpoints=crossed,
                  fell=fallen is not None, fall=fallen, edge=edge,
                  peak_pitch_after_edge_deg=peak_pitch, peak_roll_after_edge_deg=peak_roll,
                  peak_pitch_driving_deg=max(abs(r["pitch_deg"]) for r in driving),
                  peak_roll_driving_deg=max(abs(r["roll_deg"]) for r in driving),
                  nonwheel_fraction_after_edge=post_fraction, nonwheel_fraction_driving=drive_nonwheel,
                  continued_distance_m=max((r["x_m"] for r in post), default=edge_x) - edge_x,
                  continued_body_distance_m=(post[-1]["base_x_m"] - edge["base_x_m"]) if post else 0.,
                  post_edge_duration_s=post[-1]["time_s"] - edge["time_s"] if post else 0.,
                  final_mean_speed_mps=final_speed,
                  reverse_requested=verify_reverse, reverse_final_mean_mps=reverse_speed,
                  stop_requested=verify_stop, stop_speed_tail_mps=stop_speed, stop_advance_m=stop_advance,
                  no_motion_after_s=stop_time,
                  stop_passed=stop_passed if verify_stop else None,
                  final_supported_fraction=sum(all(r["wheel_support_surfaces"]) for r in final) / len(final) if final else 0.,
                  final_loaded_fraction=sum(min(r["wheel_loads"]) > 15. for r in final) / len(final) if final else 0.,
                  max_step_climb_phase=max(r["step_climb_phase"] for r in driving),
                  passed=False)
    report["passed"] = bool(initial_support and abs(initial_leg - leg) < .008 and initial_fraction <= .05
        and len(crossed) == len(checkpoints) and fallen is None and edge
        and approach_speed >= .75 * speed and edge["v_mps"] >= .75 * speed
        and min(report["continued_distance_m"], report["continued_body_distance_m"]) >= 1.
        and report["post_edge_duration_s"] >= 2.5 - .005
        and final_speed >= .75 * speed and min(report["final_supported_fraction"], report["final_loaded_fraction"]) >= .95
        and all(r["running"] and r["ready"] for r in final)
        and (not verify_stop or stop_passed)
        and (not verify_reverse or (report["post_edge_duration_s"] >= 9. - .005 and reverse_speed is not None and reverse_speed < -.15))
        and max(report["peak_pitch_driving_deg"], report["peak_roll_driving_deg"]) < 30.
        and drive_nonwheel <= .05 and post_fraction <= .05 and report["max_step_climb_phase"] == 0)
    (case / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("local/diagnostics/northstar-control-1207/terrain"))
    parser.add_argument("--chassis-only", action="store_true")
    parser.add_argument("--heights", type=float, nargs="+", default=[0., .1, .2])
    parser.add_argument("--speeds", type=float, nargs="+", default=[.65])
    parser.add_argument("--leg-lengths", type=float, nargs="+", default=[.2, .31])
    parser.add_argument("--duration", type=float, default=24.)
    parser.add_argument("--climb-assist", action="store_true", help="持续按住 G+W，另外核验小坎不误触攀台")
    parser.add_argument("--verify-reverse", action="store_true", help="落地前行2.5秒后倒车3秒，再前进3.5秒，检验继续可驾驶")
    parser.add_argument("--verify-stop", action="store_true", help="保持前进离开障碍后松开 W，验证两秒内停稳和后续保持")
    args = parser.parse_args()
    if (not math.isfinite(args.duration) or args.duration <= 4.
        or not all(math.isfinite(h) and h in (0., .02, .1, .2) for h in args.heights)
        or not all(math.isfinite(v) and v > 0. for v in args.speeds)
        or not all(math.isfinite(l) and .18 <= l <= .32 for l in args.leg_lengths)):
        parser.error("高度须为0/20/100/200毫米，速度须为正有限数，腿长0.18–0.32 m，时长须超过4秒")
    args.output.mkdir(parents=True, exist_ok=True)
    reports = []
    for height in args.heights:
        for leg in args.leg_lengths:
            for speed in args.speeds:
                gc.collect()
                report = run_case(args.output.resolve(), height, speed, leg, args.duration,
                                  args.climb_assist, args.verify_reverse, args.verify_stop, args.chassis_only)
                reports.append(report)
                print(json.dumps({k: v for k, v in report.items() if k != "fall"}, ensure_ascii=False), flush=True)
    (args.output / "summary.json").write_text(json.dumps(reports, ensure_ascii=False, indent=2), encoding="utf-8")
    return 0 if all(r["passed"] for r in reports) else 1


if __name__ == "__main__":
    raise SystemExit(main())
