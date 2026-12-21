"""北极星离线自起验收，复用驾驶台的 LiveSimulation 完整控制循环。"""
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
for item in (REFERENCE, HERE):
    if str(item) not in sys.path:
        sys.path.insert(0, str(item))

from OfflineDrive import run_physics
from ViewOwnWbr import LiveSimulation
from WbrVehicle import WbrVehicle


FALL_TIMEOUT_S = 4.0
# 这是离线用例的观察上限，只负责结束测试进程；控制器不因它停止恢复。
RECOVERY_OBSERVE_S = 35.0
POST_DRIVE_S = 2.0
CRITERIA = {
    "recovery_observation_limit_s": RECOVERY_OBSERVE_S,
    "max_horizontal_displacement_m": 0.40,
    "max_airborne_wheel_radps": 10.0,
    "max_airborne_hip_radps": 5.0,
    "stable_window_s": 0.50,
    "stable_roll_pitch_deg": 5.0,
    "stable_base_angular_speed_radps": 0.35,
    "post_drive_min_displacement_m": 0.20,
    "post_drive_max_roll_pitch_deg": 8.0,
    "stable_horizontal_speed_mps": 0.12,
    "wheel_support_min_n": 12.0,
}

# 站姿起始仅施加一次非零自由度速度，随后零输出自然摔倒。
CASES = {
    "forward": (0.60, 0.00, 0.00, 0.0, 16.0, 0.0),
    "backward": (-0.55, 0.00, 0.00, 0.0, -16.0, 0.0),
    "left": (0.00, 0.55, 0.00, -16.0, 0.0, 0.0),
    "right": (0.00, -0.55, 0.00, 16.0, 0.0, 0.0),
    "forward_left": (0.42, 0.42, 0.00, -12.0, 12.0, 0.0),
    "forward_right": (0.42, -0.42, 0.00, 12.0, 12.0, 0.0),
    "backward_left": (-0.42, 0.42, 0.00, -12.0, -12.0, 0.0),
    "backward_right": (-0.42, -0.42, 0.00, 12.0, -12.0, 0.0),
}

# 家用强度：仅保留中等翻倒角速度，不叠加平移冲量；与上面的剧烈组分目录输出。
MILD_CASES = {name: (0.0, 0.0, 0.0, *tuple(value / 3.2 for value in impulse[3:]))
              for name, impulse in CASES.items()}


def wheel_support_n(sim):
    """按接触法向力的竖直分量计每侧承重；擦过台阶侧面不算支撑。"""
    wheel_bodies = {sim.model.body("lwlink").id: 0, sim.model.body("rwlink").id: 1}
    supported = [0.0, 0.0]
    for index, contact in enumerate(sim.data.contact):
        if contact.geom1 in sim.ground_geoms:
            other = contact.geom2
        elif contact.geom2 in sim.ground_geoms:
            other = contact.geom1
        else:
            continue
        side = wheel_bodies.get(int(sim.model.geom_bodyid[other]))
        if side is not None:
            force = np.empty(6)
            mujoco.mj_contactForce(sim.model, sim.data, index, force)
            supported[side] += max(0.0, float(force[0])) * abs(float(contact.frame[2]))
    return tuple(supported)


def contact_surfaces(sim):
    """记录 R 瞬间真实参与接触的地形面及对方机身，供台边复核。"""
    rows = []
    for contact in sim.data.contact:
        if contact.geom1 in sim.ground_geoms:
            ground, other = contact.geom1, contact.geom2
        elif contact.geom2 in sim.ground_geoms:
            ground, other = contact.geom2, contact.geom1
        else:
            continue
        rows.append(dict(surface=sim.model.geom(ground).name,
                         body=sim.model.body(int(sim.model.geom_bodyid[other])).name,
                         geom=sim.model.geom(other).name))
    return rows


def attitude_deg(sim):
    matrix = np.empty(9)
    mujoco.mju_quat2Mat(matrix, sim.data.sensor("imu_quat").data)
    return (math.degrees(math.atan2(matrix[7], matrix[8])),
            math.degrees(math.asin(-max(-1.0, min(1.0, matrix[6])))))


def make_sim(output, terrain, chassis_only=False):
    return LiveSimulation(output, terrain=terrain,
                          vehicle=WbrVehicle(HERE / "arbatos_vehicle.json", chassis_only=chassis_only))


def run_case(name, impulse, output, terrain, settle_delay_s=0.0, wait_for_rest=False,
             fixture_hold_s=17.0, chassis_only=False):
    sim = make_sim(output / name, terrain, chassis_only)
    if isinstance(impulse, dict):
        # 现场按 R 会保留驾驶档位；相同姿态在不同续驾速度、腿高下可能有不同结果。
        sim.command([], leg_length=impulse.get("leg_length_m"),
                    drive_speed=impulse.get("drive_speed_mps"), location=impulse.get("location"))
    edge_case = name.startswith("edge100")
    edge_contact_case = name.startswith("edge100_contact")
    fixture_case = name.startswith("fixture_")
    phase, failure, failure_at, max_ctrl_after_failure = "fall", None, None, 0.0
    fall_snapshot = rise_start_xy = ready_at = post_start_xy = stable_since = recovery_started_at = None
    rows, max_displacement, max_air_wheel, max_air_hip = [], 0.0, 0.0, 0.0
    powered_air_speed = [0.0, 0.0]
    coast_air_speed = [0.0, 0.0]
    fixture_anchor, fixture_max_error, fixture_released_at, fixture_release_phase = None, 0.0, None, None
    jam_angles, jam_max_error = None, 0.0
    fixture_orientation = np.array([math.sqrt(.5), 0., math.sqrt(.5), 0.])
    post_heading = None
    resting_since = None
    wheel_joints = sim.model.actuator_trnid[[2, 5], 0]
    wheel_dofs = [sim.model.jnt_dofadr[joint] for joint in wheel_joints]
    hip_dofs = list(sim._hip_dofs)

    def sample_unloaded(current, support):
        nonlocal max_air_wheel, max_air_hip
        for side, load in enumerate(support):
            if load < CRITERIA["wheel_support_min_n"]:
                max_air_wheel = max(max_air_wheel, abs(float(current.data.qvel[wheel_dofs[side]])))
                hips = hip_dofs[2*side:2*side+2]
                max_air_hip = max(max_air_hip, float(np.max(np.abs(current.data.qvel[hips]))))

    def before_step(current):
        nonlocal phase, failure, failure_at, fall_snapshot, rise_start_xy, ready_at, post_start_xy, post_heading, stable_since, recovery_started_at, fixture_anchor, fixture_max_error, fixture_released_at, fixture_release_phase
        nonlocal resting_since, jam_angles, jam_max_error
        now = float(current.data.time)
        base = current.model.body("base_link").id
        if jam_angles is not None:
            angles = current.data.qpos[current.model.jnt_qposadr[current._hip_joints]]
            jam_max_error = max(jam_max_error, float(np.max(np.abs(angles - jam_angles))))
        if (fixture_anchor is not None and recovery_started_at is not None and
                now - recovery_started_at >= fixture_hold_s):
            # 先架空超过旧的 15 秒总时限，再撤掉支架，让同一次 R 从落地后继续恢复。
            fixture_released_at = now
            fixture_release_phase = int(current.state.get("rise_phase") or 0)
            fixture_anchor = None
            current.data.xfrc_applied[base] = 0.0
        if fixture_anchor is not None:
            pos = current.data.xpos[base]
            force = -1800.0 * (pos - fixture_anchor) - 150.0 * current.data.qvel[:3]
            force[2] += mujoco.mj_getTotalmass(current.model) * 9.81
            angle_error = np.empty(3)
            mujoco.mju_subQuat(angle_error, fixture_orientation, current.data.qpos[3:7])
            rotation = current.data.xmat[base].reshape(3, 3)
            torque = rotation @ (360.0 * angle_error - 35.0 * current.data.qvel[3:6])
            current.data.xfrc_applied[base] = np.r_[force, torque]
            fixture_max_error = max(fixture_max_error, float(np.linalg.norm(pos - fixture_anchor)))
        if now == 0.0:
            if fixture_case:
                # 留出无接触间隙即可，避免撤支架时从过高位置制造额外碰撞峰值。
                current.data.qpos[:3] = (0.0, 0.0, .45)
                current.data.qpos[3:7] = fixture_orientation
                current.data.qvel[:] = 0.0
                mujoco.mj_forward(current.model, current.data)
                fixture_anchor = current.data.xpos[base].copy()
                roll, pitch = attitude_deg(current)
                fall_snapshot = dict(time_s=now, qpos=current.data.qpos.tolist(), qvel=current.data.qvel.tolist(),
                                     roll_deg=roll, pitch_deg=pitch, support_surfaces=current._wheel_support_surfaces(),
                                     fixture="external_rigid_support")
                rise_start_xy = current.data.qpos[:2].copy()
                phase = "settle_wait"
                current.command([], emergency_stop=True)
                return True
            if isinstance(impulse, dict):
                # 该状态由另一轮完整 LiveSimulation 快跑摔倒实测保存；仅作为本轮的初态。
                current.data.qpos[:] = impulse["qpos"]
                current.data.qvel[:] = impulse["qvel"]
                current.data.ctrl[:] = 0.0
                mujoco.mj_forward(current.model, current.data)
                roll, pitch = attitude_deg(current)
                fall_snapshot = dict(impulse, source_time_s=impulse.get("source_time_s", impulse.get("time_s", 0.)),
                                     time_s=now, roll_deg=roll, pitch_deg=pitch)
                rise_start_xy = current.data.qpos[:2].copy()
                current.command([], emergency_stop=True)
                phase = "settle_wait"
            else:
                if edge_case:
                    # 课程中一直存在 terrain_large100（x=7.0..7.5，y=-1.5）。
                    # 仅设置本轮摔倒前的初态；之后零输出、重力和台阶碰撞决定落地姿态。
                    current.data.qpos[0:3] = ((7.25 if edge_contact_case else 6.96), -1.50,
                                               current.data.qpos[2] + (.10 if edge_contact_case else .16))
                    mujoco.mj_forward(current.model, current.data)
                current.data.qvel[:6] = impulse
                current.data.ctrl[:] = 0.0
                # 紧急停机只用于制造无支撑的真实自由落体；恢复仍走公开 R 解锁路径。
                current.command([], emergency_stop=True)
        if phase == "fall":
            roll, pitch = attitude_deg(current)
            on_required_step = (not edge_contact_case or any(row["surface"] == "terrain_large100"
                                for row in contact_surfaces(current)))
            belly_down = (not edge_case and current.data.qpos[2] < .18 and
                          current._has_nonwheel_floor_contact() and max(current.wheel_loads()) < 12.)
            if now >= .35 and (max(abs(roll), abs(pitch)) > 45 or belly_down) and current.data.qpos[2] < .30 and on_required_step:
                fall_snapshot = dict(time_s=now, qpos=current.data.qpos.tolist(), qvel=current.data.qvel.tolist(),
                                     roll_deg=roll, pitch_deg=pitch,
                                     support_surfaces=current._wheel_support_surfaces(), contacts=contact_surfaces(current))
                rise_start_xy = current.data.qpos[:2].copy()
                # 真正驾驶台 R：reset(recover) 明确保留包括 qvel 在内的全部物理状态。
                phase = "settle_wait"
            elif now > FALL_TIMEOUT_S:
                failure = "did_not_reach_fallen_contact_state"
                return False
        elif phase == "settle_wait":
            if wait_for_rest:
                near_rest = (np.linalg.norm(current.data.qvel[:3]) < .08 and
                             np.linalg.norm(current.data.qvel[3:6]) < .25 and bool(contact_surfaces(current)))
                if not near_rest:
                    resting_since = None
                elif resting_since is None:
                    resting_since = now
                if now-fall_snapshot["time_s"] > 8.:
                    failure = "did_not_come_to_rest_before_R"
                    return False
            rested = not wait_for_rest or resting_since is not None and now-resting_since >= .25
            if now - fall_snapshot["time_s"] >= settle_delay_s and rested:
                rise_start_xy = current.data.qpos[:2].copy()
                if name == "jammed_hips":
                    # 翻倒后用双向机械限位夹住当时的四髋。轮轴和浮动机身仍由动力学积分。
                    hips = current._hip_joints
                    jam_angles = current.data.qpos[current.model.jnt_qposadr[hips]].copy()
                    current.model.jnt_limited[hips] = 1
                    current.model.jnt_range[hips] = np.column_stack((jam_angles-.001, jam_angles+.001))
                    mujoco.mj_forward(current.model, current.data)
                fall_snapshot["fall_detected_at_s"] = fall_snapshot["time_s"]
                roll, pitch = attitude_deg(current)
                fall_snapshot.update(time_s=now, qpos=current.data.qpos.tolist(), qvel=current.data.qvel.tolist(),
                                     roll_deg=roll, pitch_deg=pitch, wheel_radps=current.data.qvel[wheel_dofs].tolist(),
                                     hip_radps=current.data.qvel[hip_dofs].tolist(), wheel_load_n=current.wheel_loads(),
                                     contacts=contact_surfaces(current), support_surfaces=current._wheel_support_surfaces())
                sample_unloaded(current, wheel_support_n(current))
                fall_snapshot.update(initial_airborne_wheel_radps=max_air_wheel, initial_airborne_hip_radps=max_air_hip)
                current.command([], reset=True, reset_mode="recover", clear_emergency_stop=True,
                                stop_generation=current.motor_stop_generation)
                recovery_started_at, phase = now, "request_recovery"
        elif phase == "request_recovery":
            phase = "rise"
        elif phase == "rise":
            rise_phase = int(current.state.get("rise_phase") or 0)
            if rise_phase < 0:
                failure = f"controller_stopped_{rise_phase}"
                failure_at, phase = now, "failure_watch"
            roll, pitch = attitude_deg(current)
            base_omega = max(abs(float(v)) for v in current.data.qvel[3:6])
            support_n = wheel_support_n(current)
            settled = (current.own_ready and abs(roll) <= CRITERIA["stable_roll_pitch_deg"] and
                       abs(pitch) <= CRITERIA["stable_roll_pitch_deg"] and
                       base_omega <= CRITERIA["stable_base_angular_speed_radps"] and min(support_n) >= 12.0
                       and np.linalg.norm(current.data.qvel[:2]) <= .12)
            stable_since = stable_since if settled else None
            if settled and stable_since is None:
                stable_since = now
            if stable_since is not None and now - stable_since >= CRITERIA["stable_window_s"]:
                ready_at, post_start_xy, phase = now, current.data.qpos[:2].copy(), "post_drive"
                post_heading = current.data.body("base_link").xmat.reshape(3, 3)[:2, 0].copy()
                current.command(["w"])
            if (jam_angles is not None and recovery_started_at is not None and
                    now - recovery_started_at >= fixture_hold_s):
                # 受机械限位约束时保持有界尝试，超过旧时限后由驾驶者路径明确停止。
                current.command([], emergency_stop=True)
                failure_at, phase = now, "manual_stop_watch"
            if recovery_started_at is not None and now - recovery_started_at > RECOVERY_OBSERVE_S:
                failure = "recovery_observation_limit_reached"
                return False
        elif phase == "post_drive":
            current.command(["w"])
            if now - ready_at >= POST_DRIVE_S:
                return False
        elif phase == "failure_watch" and now - failure_at >= 1.0:
            return False
        elif phase == "manual_stop_watch" and now - failure_at >= 1.0:
            return False
        return True

    def after_step(current):
        nonlocal max_displacement, max_air_wheel, max_air_hip, max_ctrl_after_failure
        now = float(current.data.time)
        support_n = wheel_support_n(current)
        sim_load_n = current.wheel_loads()
        wheel_speed = [abs(float(current.data.qvel[dof])) for dof in wheel_dofs]
        hip_speed = [abs(float(current.data.qvel[dof])) for dof in hip_dofs]
        if phase in ("request_recovery", "rise"):
            sample_unloaded(current, support_n)
        if phase in ("request_recovery", "rise", "failure_watch", "manual_stop_watch"):
            for side, load in enumerate(support_n):
                if load >= CRITERIA["wheel_support_min_n"]:
                    continue
                for joint in range(3):
                    motor = 3*side + joint
                    is_hip = int(joint < 2)
                    speed = hip_speed[2*side+joint] if is_hip else wheel_speed[side]
                    if phase in ("failure_watch", "manual_stop_watch"):
                        coast_air_speed[is_hip] = max(coast_air_speed[is_hip], speed)
                    elif current.data.actuator_force[motor]*current.data.actuator_velocity[motor] > .01:
                        powered_air_speed[is_hip] = max(powered_air_speed[is_hip], speed)
        displacement = float(np.linalg.norm(current.data.qpos[:2] - rise_start_xy)) if rise_start_xy is not None else 0.0
        if phase in ("request_recovery", "rise", "failure_watch", "manual_stop_watch"):
            max_displacement = max(max_displacement, displacement)
        if phase in ("failure_watch", "manual_stop_watch"):
            max_ctrl_after_failure = max(max_ctrl_after_failure, float(np.max(np.abs(current.data.ctrl))))
        if not rows or now - rows[-1]["time_s"] >= .01:
            roll, pitch = attitude_deg(current)
            rows.append(dict(time_s=now, phase=phase, x_m=float(current.data.qpos[0]), y_m=float(current.data.qpos[1]),
                             z_m=float(current.data.qpos[2]),
                             hip_target_error_rad=float(np.max(np.abs((current.prone.up -
                                 current.data.qpos[current.model.jnt_qposadr[current._hip_joints]] + math.pi) %
                                 (2*math.pi) - math.pi))),
                             roll_deg=roll, pitch_deg=pitch, support_left_n=support_n[0], support_right_n=support_n[1],
                             sim_load_left_n=sim_load_n[0], sim_load_right_n=sim_load_n[1],
                             wheel_speed_radps=max(wheel_speed), hip_speed_radps=max(hip_speed),
                             base_angular_speed_radps=max(abs(float(v)) for v in current.data.qvel[3:6]),
                             horizontal_speed_mps=float(np.linalg.norm(current.data.qvel[:2])),
                             prone_stable_s=current.prone.stable_time,
                             lift_goal_z_m=getattr(current.prone, "standing_z", 0.),
                             rise_phase=int(current.state.get("rise_phase") or 0), own_ready=bool(current.own_ready),
                             recovery_active=bool(current.prone.from_fall),
                             prone_phase=current.prone.phase,
                             displacement_m=displacement))

    run_physics(sim, before_step, after_step)
    post_displacement = float((sim.data.qpos[:2] - post_start_xy) @ post_heading) if post_start_xy is not None else 0.0
    failures = ([failure] if failure else [])
    if fall_snapshot is None: failures.append("no_real_fall_snapshot")
    if ready_at is None and jam_angles is None: failures.append("did_not_stabilize")
    if max_displacement > CRITERIA["max_horizontal_displacement_m"]: failures.append("excessive_recovery_displacement")
    if max_air_wheel > CRITERIA["max_airborne_wheel_radps"]: failures.append("excessive_airborne_wheel_speed")
    if max_air_hip > CRITERIA["max_airborne_hip_radps"]: failures.append("excessive_airborne_hip_speed")
    if ready_at is not None and post_displacement < CRITERIA["post_drive_min_displacement_m"]:
        failures.append("post_rise_drive_under_0p20m")
    final_roll, final_pitch = attitude_deg(sim)
    if ready_at is not None and (not sim.own_ready or not sim.state["running"] or
            max(abs(final_roll), abs(final_pitch)) > CRITERIA["post_drive_max_roll_pitch_deg"]):
        failures.append("post_drive_not_upright")
    report = dict(case=name, terrain=terrain, drive_speed_mps=sim.drive_speed, leg_length_m=sim.leg_length,
                passed=not failures, failures=failures, fall_snapshot=fall_snapshot,
                r_requested=recovery_started_at is not None,
                rise_stable_s=(ready_at - fall_snapshot["time_s"] if ready_at is not None and fall_snapshot else None),
                rise_max_horizontal_displacement_m=max_displacement, max_airborne_wheel_radps=max_air_wheel,
                max_airborne_hip_radps=max_air_hip, post_drive_displacement_m=post_displacement,
                positive_power_unloaded_wheel_hip_radps=powered_air_speed,
                after_stop_unloaded_wheel_hip_radps=coast_air_speed,
                max_abs_ctrl_after_negative_phase=max_ctrl_after_failure,
                stop_after_r_s=(failure_at-recovery_started_at if failure_at is not None else None),
                final_roll_pitch_deg=(final_roll, final_pitch), final_qpos=sim.data.qpos.tolist(), final_qvel=sim.data.qvel.tolist())
    if edge_case:
        report["edge_geometry"] = {"name": "terrain_large100", "x_m": [7.0, 7.5], "y_m": -1.5,
                                    "height_m": 0.10, "initial_base_xy_m": [(7.25 if edge_contact_case else 6.96), -1.50]}
        if ready_at is None:
            final_motor_speed = max([abs(float(sim.data.qvel[dof])) for dof in wheel_dofs + hip_dofs], default=0.)
            final_body_speed = float(np.max(np.abs(sim.data.qvel[:6])))
            expected_wait = failures == ["recovery_observation_limit_reached", "did_not_stabilize"]
            report["support_wait_passed"] = bool(expected_wait and rows and
                rows[-1]["rise_phase"] > 0 and rows[-1]["prone_phase"] == "lifting" and
                final_motor_speed < .20 and final_body_speed < .20 and
                max_displacement <= CRITERIA["max_horizontal_displacement_m"] and
                max_air_wheel <= CRITERIA["max_airborne_wheel_radps"] and
                max_air_hip <= CRITERIA["max_airborne_hip_radps"])
            # 台边仍要完成稳定站起及续驾，安全等待只能作为诊断信息，不能替代通过判定。
    if fixture_case:
        report["fixture"] = {"base_max_position_error_m": fixture_max_error,
                             "hold_after_r_s": fixture_hold_s,
                             "released_at_s": fixture_released_at,
                             "rise_phase_before_release": fixture_release_phase,
                             "description": "测试专用外部刚性支架只作用于 base_link；架空超过旧总时限后撤除，轮腿始终自由。"}
        if fixture_released_at is None:
            failures.append("fixture_was_not_released")
        elif fixture_release_phase is None or fixture_release_phase <= 0:
            failures.append("controller_stopped_before_fixture_release")
    if jam_angles is not None:
        report["jam_max_hip_travel_rad"] = jam_max_error
        report["protection_passed"] = bool(failure_at is not None and sim.data.time-failure_at >= 1.
            and failure is None and failure_at-recovery_started_at >= fixture_hold_s
            and max_ctrl_after_failure <= 1e-6
            and jam_max_error < .05 and max_displacement <= CRITERIA["max_horizontal_displacement_m"]
            and max_air_wheel <= CRITERIA["max_airborne_wheel_radps"]
            and max_air_hip <= CRITERIA["max_airborne_hip_radps"])
    report["passed"] = not report["failures"]
    return report, rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("local/diagnostics/northstar-rise-1129"))
    parser.add_argument("--chassis-only", action="store_true")
    parser.add_argument("--terrain", choices=("flat", "course"))
    parser.add_argument("--case", choices=tuple(CASES), action="append")
    parser.add_argument("--snapshot", type=Path, action="append",
                        help="完整 LiveSimulation 快跑摔倒保存的 qpos/qvel JSON，可重复给出")
    parser.add_argument("--edge100", action="store_true", help="实际 terrain_large100 台阶前缘动力学摔倒")
    parser.add_argument("--edge100-contact", action="store_true", help="R 时仍接触 terrain_large100 的台边摔倒")
    parser.add_argument("--fixture", action="store_true", help="外部刚性支架先架空，超过旧时限后撤除并验证继续自起")
    parser.add_argument("--fixture-hold-seconds", type=float, default=17.0,
                        help="架空或受阻后等待人工处理的仿真秒数，默认 17 秒，长于旧 15 秒总时限")
    parser.add_argument("--jammed-hips", action="store_true", help="侧翻后夹住四髋，验证持续有界尝试及人工停止归零")
    parser.add_argument("--mild", action="store_true", help="执行较温和、可自然落稳的八方向动力学组")
    parser.add_argument("--settle-delay", type=float, default=0.0,
                        help="真实摔倒后延迟多少仿真秒再按 R，覆盖家用落稳场景")
    parser.add_argument("--wait-for-rest", action="store_true",
                        help="车身接地、线速低于 0.08 m/s 且角速低于 0.25 rad/s 连续 0.25 秒后才按 R")
    args = parser.parse_args()
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    if not math.isfinite(args.settle_delay) or args.settle_delay < 0.:
        parser.error("按 R 前的延迟需要是非负有限秒数")
    if ((args.fixture or args.jammed_hips) and (not math.isfinite(args.fixture_hold_seconds) or
            not 16.0 < args.fixture_hold_seconds < RECOVERY_OBSERVE_S)):
        parser.error("等待人工处理的时间需长于旧 16 秒验收上限，且短于当前观察上限")
    if (args.edge100 or args.edge100_contact) and args.terrain == "flat":
        parser.error("台阶工况需要综合场地")
    terrain = args.terrain or ("course" if args.edge100 or args.edge100_contact else "flat")
    reports = []
    selected = []
    if args.case or args.mild or not (args.snapshot or args.edge100 or args.edge100_contact or args.fixture or args.jammed_hips):
        directions = MILD_CASES if args.mild else CASES
        selected.extend((("mild_" if args.mild else "")+name, directions[name]) for name in args.case or directions)
    for snapshot_path in args.snapshot or []:
        snapshot_path = snapshot_path.resolve()
        selected.append((snapshot_path.stem, json.loads(snapshot_path.read_text(encoding="utf-8"))))
    if args.edge100:
        # 不给前向平移，防止跨过 0.5m 窄台；仅以俯仰角速度从前缘翻落。
        selected.append(("edge100_forward", (0.0, 0.0, 0.0, 0.0, 16.0, 0.0)))
    if args.edge100_contact:
        selected.append(("edge100_contact_forward", (0.0, 0.0, 0.0, 0.0, 9.0, 0.0)))
    if args.fixture:
        selected.append(("fixture_no_support", (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)))
    if args.jammed_hips:
        selected.append(("jammed_hips", CASES["left"]))
    if len({name for name, _ in selected}) != len(selected):
        parser.error("工况重名，请分目录测试以保留各条轨迹")
    for name, initial_state in selected:
        # 每个工况都独立编译两份大模型。及时回收上一轮驾驶台及其回调。
        gc.collect()
        case_terrain = initial_state.get("terrain", terrain) if isinstance(initial_state, dict) else terrain
        if case_terrain not in ("flat", "course") or args.terrain and args.terrain != case_terrain:
            parser.error(f"{name} 的初态与所选地形不符")
        report, rows = run_case(name, initial_state, args.output, case_terrain, args.settle_delay,
                                args.wait_for_rest, args.fixture_hold_seconds, args.chassis_only)
        reports.append(report)
        with (args.output / f"{name}.csv").open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0].keys() if rows else ["time_s"])
            writer.writeheader()
            writer.writerows(rows)
        print(json.dumps(report, ensure_ascii=False), flush=True)
    states = [dict(case=row["case"], terrain=row["terrain"], r_initial=row["fall_snapshot"] if row["r_requested"] else None,
                   final_qpos=row["final_qpos"], final_qvel=row["final_qvel"]) for row in reports]
    (args.output / "r_initial_states.json").write_text(json.dumps(states, ensure_ascii=False, indent=2), encoding="utf-8")
    terrain_names = {row["terrain"] for row in reports}
    recoveries = [row for row in reports if row["r_requested"] and "protection_passed" not in row]
    summary = dict(criteria=CRITERIA, chassis_only=args.chassis_only, terrain=next(iter(terrain_names)) if len(terrain_names) == 1 else "mixed", settle_delay_s=args.settle_delay,
                   wait_for_rest=args.wait_for_rest, cases=reports,
                   success_rate=sum(row["passed"] for row in recoveries) / len(recoveries) if recoveries else None,
                   attempted_recoveries=len(recoveries),
                   note="从自然翻倒、实跑快照或架空工装开始。按 R 后仅用电机力矩控制，持续记录真实姿态与速度。")
    (args.output / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"success_rate": summary["success_rate"], "output": str(args.output)}, ensure_ascii=False))
    raise SystemExit(0 if all(row.get("protection_passed", row["passed"]) for row in reports) else 1)


if __name__ == "__main__":
    main()
