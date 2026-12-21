"""北极星 20 mm 直角平台下沿验收，复用驾驶台 LiveSimulation 完整控制循环。

专用场景把综合场地已有的 terrain_step20 沿行驶方向扩成宽平台，保留原碰撞
材质、20 mm 高度和垂直边缘。这样车辆可先达到稳态，再单独驶下后沿，不会先受
浅坑、15 mm 上沿和短平台间隔干扰。
"""
from __future__ import annotations

import argparse
import csv
import gc
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
REFERENCE = HERE.parent / "reference"
if str(REFERENCE) not in sys.path:
    sys.path.insert(0, str(REFERENCE))

from OfflineDrive import run_physics
from ViewOwnWbr import LiveSimulation
from WbrVehicle import WbrVehicle


EDGE_X_M = 5.25
START_X_M = -1.0
PLATFORM_HEIGHT_M = 0.020


class Drop20Vehicle(WbrVehicle):
    """仅供离线验收使用的宽 20 mm 平台，不改变正式综合场地。"""

    def __init__(self, path, original: bool):
        super().__init__(path)
        self.original = original

    def prepare_spec(self, spec, terrain):
        if terrain != "course" or self.original:
            return
        step = spec.geom("terrain_step20")
        step.pos[0] = 0.25
        step.size[0] = 5.0

    def standing_pose(self, model):
        pose = super().standing_pose(model)
        data = mujoco.MjData(model)
        data.qpos[:] = pose
        mujoco.mj_forward(model, data)
        wheel_x = float(np.mean([data.body(name).xpos[0] for name in ("lwlink", "rwlink")]))
        target_wheel_x = EDGE_X_M - .165 if self.original else START_X_M
        pose[0] += target_wheel_x - wheel_x
        step = model.geom("terrain_step20")
        pose[2] += float(step.pos[2] + step.size[2])
        return pose


def run_case(output: Path, requested_speed: float, duration: float, leg_length: float,
             original: bool) -> dict:
    prefix = "original" if original else "wide"
    case = output / (f"{prefix}-speed-{requested_speed:.2f}-leg-{leg_length:.3f}").replace(".", "p")
    case.mkdir(parents=True, exist_ok=True)
    vehicle = Drop20Vehicle(HERE / "arbatos_vehicle.json", original)
    live = LiveSimulation(case, terrain="course", guide_rollers="passive", vehicle=vehicle)
    live.leg_length = leg_length
    rows = []
    edge = None
    fallen = None

    def before_step(sim: LiveSimulation):
        t = float(sim.data.time)
        if (t >= duration or fallen is not None or
                rows and rows[-1]["x_m"] >= EDGE_X_M + .55):
            return False
        sim.command(["w"] if t >= 2.0 else [], drive_speed=requested_speed,
                    turn_speed=1.2, controller="own", stage=3,
                    leg_length=leg_length, location="start")
        return True

    def after_step(sim: LiveSimulation):
        nonlocal edge, fallen
        t = float(sim.data.time)
        if rows and t - rows[-1]["time_s"] < .005:
            return
        with sim.lock:
            state = dict(sim.state)
        wheel_x = float(np.mean([sim.data.body(name).xpos[0] for name in ("lwlink", "rwlink")]))
        heading = sim.data.body("base_link").xmat.reshape(3, 3)[:2, 0]
        speed = float(sim.data.qvel[:2] @ heading / max(np.linalg.norm(heading), 1.e-8))
        row = dict(time_s=t, x_m=wheel_x, base_x_m=float(sim.data.qpos[0]),
                   z_m=float(sim.data.qpos[2]),
                   v_mps=speed, pitch_deg=float(state.get("pitch_deg") or 0.0),
                   roll_deg=float(state.get("roll_deg") or 0.0),
                   status=str(state.get("status", "")),
                   step_climb_phase=int(state.get("step_climb_phase") or 0),
                   nonwheel_floor_contact=sim._has_nonwheel_floor_contact(),
                   wheel_support_surfaces=sim._wheel_support_surfaces())
        rows.append(row)
        if edge is None and row["x_m"] >= EDGE_X_M:
            edge = dict(time_s=t, speed_mps=speed, pitch_deg=row["pitch_deg"],
                        roll_deg=row["roll_deg"])
        if (abs(row["pitch_deg"]) >= 60.0 or abs(row["roll_deg"]) >= 60.0 or
                "已倒地" in row["status"]):
            fallen = dict(time_s=t, x_m=row["x_m"], speed_mps=speed,
                          pitch_deg=row["pitch_deg"], roll_deg=row["roll_deg"],
                          status=row["status"])

    run_physics(live, before_step, after_step)
    with (case / "trace.csv").open("w", encoding="utf-8", newline="") as stream:
        fields = [name for name in rows[0] if name != "wheel_support_surfaces"]
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows([{name: row[name] for name in fields} for row in rows])
    after_edge = [row for row in rows if edge is not None and row["time_s"] >= edge["time_s"]]
    continued = [row for row in after_edge if row["x_m"] >= EDGE_X_M + .50]
    approach = [row for row in rows if EDGE_X_M - 1.0 <= row["x_m"] < EDGE_X_M - .10]
    nonwheel_fraction = (sum(row["nonwheel_floor_contact"] for row in after_edge) /
                         len(after_edge) if after_edge else 1.0)
    approach_support = next((row["wheel_support_surfaces"] for row in reversed(approach)
                             if all(row["wheel_support_surfaces"])), None)
    landed_support = next((row["wheel_support_surfaces"] for row in after_edge
                           if all("terrain_flat_before_step30" in side
                                  for side in row["wheel_support_surfaces"])), None)
    report = dict(
        geometry="original_narrow" if original else "wide_20mm",
        requested_speed_mps=requested_speed,
        leg_length_m=leg_length,
        edge_height_m=PLATFORM_HEIGHT_M,
        edge_x_m=EDGE_X_M,
        compiled_step_pos_m=live.model.geom("terrain_step20").pos.tolist(),
        compiled_step_half_size_m=live.model.geom("terrain_step20").size.tolist(),
        approach_support_surfaces=approach_support,
        landed_support_surfaces=landed_support,
        approach_mean_speed_mps=float(np.mean([row["v_mps"] for row in approach])) if approach else None,
        edge=edge,
        fell=fallen is not None,
        fall=fallen,
        peak_pitch_after_edge_deg=max((abs(row["pitch_deg"]) for row in after_edge), default=None),
        peak_roll_after_edge_deg=max((abs(row["roll_deg"]) for row in after_edge), default=None),
        max_step_climb_phase_after_edge=max((row["step_climb_phase"] for row in after_edge), default=0),
        nonwheel_contact_fraction_after_edge=nonwheel_fraction,
        continued_distance_m=(max((row["x_m"] for row in after_edge), default=EDGE_X_M) - EDGE_X_M),
        final_speed_mps=rows[-1]["v_mps"],
        # 工程判据：越过真实 20 mm 垂直边缘后继续前进至少 0.5 m，未误触
        # 自动上台，未翻倒，俯仰/横滚不超过 30°，非轮触地不超过 5%。
        passed=(approach_support == [["terrain_step20"], ["terrain_step20"]] and
                landed_support == [["terrain_flat_before_step30"],
                                   ["terrain_flat_before_step30"]] and
                edge is not None and bool(continued) and fallen is None and
                max((abs(row["pitch_deg"]) for row in after_edge), default=180.0) < 30.0 and
                max((abs(row["roll_deg"]) for row in after_edge), default=180.0) < 30.0 and
                all(row["step_climb_phase"] == 0 for row in after_edge) and
                nonwheel_fraction <= .05))
    (case / "summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path,
                        default=Path("local/diagnostics/northstar-drive-step-revision/drop20"))
    parser.add_argument("--speeds", type=float, nargs="+", default=[.65, .90, 1.05])
    parser.add_argument("--leg-lengths", type=float, nargs="+", default=[.20])
    parser.add_argument("--duration", type=float, default=16.0)
    parser.add_argument("--original", action="store_true",
                        help="保留原 0.25 m 窄台，从后沿前 0.165 m 的站姿直接起步")
    args = parser.parse_args()
    if (not math.isfinite(args.duration) or args.duration <= 2.0 or
            not all(math.isfinite(speed) and speed > 0. for speed in args.speeds) or
            not all(math.isfinite(length) and .18 <= length <= .32 for length in args.leg_lengths)):
        parser.error("时长、速度或腿长超出可验收范围")
    args.output.mkdir(parents=True, exist_ok=True)
    reports = []
    for length in args.leg_lengths:
        for speed in args.speeds:
            gc.collect()
            reports.append(run_case(args.output.resolve(), speed, args.duration,
                                    length, args.original))
    summary = dict(
        criterion="下 20 mm 垂直边缘后继续前进至少 0.5 m、自动上台阶段始终为零、无翻倒、峰值俯仰/横滚小于 30°、非轮触地采样不超过 5%",
        cases=reports)
    (args.output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(reports, ensure_ascii=False, indent=2))
    return 0 if all(report["passed"] for report in reports) else 1


if __name__ == "__main__":
    raise SystemExit(main())
