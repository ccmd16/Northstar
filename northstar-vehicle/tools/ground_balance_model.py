"""固定腿高的北极星平地平衡模型。只在电脑上计算与仿真。"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass, replace
import hashlib
import json
import math
import os
from pathlib import Path
import struct
import sys

import numpy as np
from scipy.linalg import solve_continuous_are

REFERENCE = Path(os.environ.get("NS_REFERENCE_ROOT", Path(__file__).resolve().parents[2]))
CAPTURE = Path(os.environ.get("NS_MC02_CAPTURE", REFERENCE / "northstar-handoff" / "capture"))
GRAVITY = 9.80665
CONTROL_PERIOD_S = 0.003


@dataclass(frozen=True)
class GroundPlant:
    """状态为前移、前向速度、相对配平俯仰和俯仰角速度。两个轮子共用输入。"""

    body_mass_kg: float
    rotating_mass_kg: float
    centre_height_above_axle_m: float
    body_inertia_at_centre_kgm2: float
    radius_m: float

    def inertia(self, pitch_rad: float) -> np.ndarray:
        body_moment = self.body_mass_kg * self.centre_height_above_axle_m
        return np.array([
            [self.body_mass_kg + self.rotating_mass_kg, body_moment * math.cos(pitch_rad)],
            [body_moment * math.cos(pitch_rad),
             self.body_inertia_at_centre_kgm2 + body_moment * self.centre_height_above_axle_m],
        ])

    def derivative(self, state: np.ndarray, axle_torque_nm: float) -> np.ndarray:
        _, velocity, pitch, pitch_rate = state
        body_moment = self.body_mass_kg * self.centre_height_above_axle_m
        cart_accel, pitch_accel = np.linalg.solve(self.inertia(pitch), [
            axle_torque_nm / self.radius_m + body_moment * pitch_rate**2 * math.sin(pitch),
            body_moment * GRAVITY * math.sin(pitch) - axle_torque_nm,
        ])
        return np.array([velocity, cart_accel, pitch_rate, pitch_accel])

    def step(self, state: np.ndarray, axle_torque_nm: float) -> np.ndarray:
        t = CONTROL_PERIOD_S
        k1 = self.derivative(state, axle_torque_nm)
        k2 = self.derivative(state + 0.5*t*k1, axle_torque_nm)
        k3 = self.derivative(state + 0.5*t*k2, axle_torque_nm)
        k4 = self.derivative(state + t*k3, axle_torque_nm)
        return state + (t/6) * (k1 + 2*k2 + 2*k3 + k4)

    def feedback(
        self, cap_per_wheel_nm: float, state_scales: tuple[float, float, float, float] = (0.12, 0.35, 0.10, 0.85)
    ) -> np.ndarray:
        vertical_response = np.linalg.solve(
            self.inertia(0), [0, self.body_mass_kg * GRAVITY * self.centre_height_above_axle_m]
        )
        torque_response = np.linalg.solve(self.inertia(0), [1 / self.radius_m, -1])
        a = np.zeros((4, 4))
        a[0, 1] = a[2, 3] = 1.0
        a[[1, 3], 2] = vertical_response
        b = np.zeros((4, 1))
        b[[1, 3], 0] = torque_response
        q = np.diag(1.0 / np.square(state_scales))
        r = np.array([[1 / ((2 * cap_per_wheel_nm)**2)]])
        p = solve_continuous_are(a, b, q, r)
        gain = np.linalg.solve(r, b.T @ p)
        if np.max(np.linalg.eigvals(a - b @ gain).real) >= 0:
            raise ValueError("配平点线性化后的闭环不稳定")
        return gain[0]


def load_physical_model(hip_angles_rad: tuple[float, float, float, float] | None = None) -> tuple[GroundPlant, float, dict]:
    # 复用为这台车建立的闭链几何。避免向交接仓库写入 Python 缓存。
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(REFERENCE / "northstar_sim"))
    import mechanism as linkage

    flash = (CAPTURE / "MC02-readback.bin").read_bytes()
    readback = json.loads((CAPTURE / "readback.json").read_text(encoding="utf-8"))
    if hashlib.sha256(flash).hexdigest() != readback["flash_sha256"]:
        raise ValueError("板上读回摘要不匹配")
    if b"NS14 3e94d8a46661" not in flash:
        raise ValueError("板上回读不是用于本模型的固件版本")
    profile = struct.unpack_from("<I", flash, 0xDF0)[0] - 0x08000000
    if profile != 0xF398 or struct.unpack_from("<i", flash, profile)[0] != 4:
        raise ValueError("板上配置结构或模式不匹配")

    def configured_float(offset: int) -> float:
        return struct.unpack_from("<f", flash, profile + offset)[0]

    radius = configured_float(0x50)
    position_targets = list(hip_angles_rad) if hip_angles_rad is not None else [
        configured_float(0x11C + 48 * index + 16) for index in range(4)
    ]
    # 两轮每安静态换算与电流限幅均来自该镜像，仅做仿真上界。
    current_limit = [configured_float(0x8C + 24 * index + 8) for index in range(2)]
    wheel_nm_per_amp = [configured_float(0x54 + 4 * index) for index in range(2)]
    cap = min(limit * rate for limit, rate in zip(current_limit, wheel_nm_per_amp, strict=True))
    if not math.isclose(radius, linkage.RADIUS, abs_tol=1e-5) or cap <= 0:
        raise ValueError("板上与模型轮径不一致，或模拟力矩上界无效")

    with (REFERENCE / "docs/hardware/2026-12-22-handoff/ac_model.csv").open(
        encoding="utf-8", newline=""
    ) as stream:
        a320 = next(row for row in csv.DictReader(stream) if row["case"] == "A320")
    front_reference = math.radians(float(a320["arm117_model_deg"]))
    rear_reference = math.radians(float(a320["arm217_model_deg"]))

    handoff = json.loads((REFERENCE / "northstar_sim/config/as_built.json").read_text(encoding="utf-8"))
    # 实车交接的称重口径包含 TB47S 和两根气弹簧。各固定/活动件相对分布沿用 CAD。
    body_parameters = json.loads(
        (Path(__file__).resolve().parents[1] / "data/vehicle-baseline.json")
        .read_text(encoding="utf-8")
    )["chassis"]
    total_mass = body_parameters["reported_kg"]
    side_mass = body_parameters["one_side_moving_group_kg"]

    components = {}
    for link in linkage.URDF.findall("link"):
        name = link.get("name")
        inertial = link.find("inertial")
        if inertial is None:
            continue
        origin = inertial.find("origin")
        centre = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        rotation = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
        if not np.allclose(rotation, 0):
            raise ValueError(f"惯量坐标未对齐 {name}")
        components[name] = (
            float(inertial.find("mass").get("value")), centre,
            float(inertial.find("inertia").get("iyy")),
        )

    def rotate_y(angle: float, point: np.ndarray) -> np.ndarray:
        s, c = math.sin(angle), math.cos(angle)
        x, y, z = point
        return np.array([c*x+s*z, y, -s*x+c*z])

    locked_parts = []
    free_wheels = []
    lengths = []
    wheel_centres = []
    for index, side in enumerate(linkage.SIDES):
        front = front_reference + position_targets[2 * index]
        rear = rear_reference + position_targets[2 * index + 1]
        pose = linkage.solve_difference(front - rear)
        virtual_angle = rear + pose["angle"]
        length = pose["length"]
        pose = linkage.pose(length, virtual_angle)
        if not math.isclose(pose["arm117"], front, abs_tol=1e-8) or not math.isclose(
            pose["arm217"], rear, abs_tol=1e-8
        ):
            raise ValueError(f"{side} 的板上目标不能通过闭链几何复核")
        lengths.append(length)
        positions = {"base_link": (np.zeros(3), 0.0)}
        links = [joint for joint in linkage.URDF.findall("joint")
                 if joint.find("child").get("link").startswith(side + "_")]
        scale = side_mass / sum(components[joint.find("child").get("link")][0] for joint in links)
        for joint in links:
            name = joint.find("child").get("link")
            effector = name.removeprefix(side + "_")
            parent_point, parent_angle = positions[joint.find("parent").get("link")]
            origin = linkage.REL[name]
            rotation = pose[effector]
            if joint.get("type") == "prismatic":
                origin = origin + rotation * np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                rotation = 0.0
            point = parent_point + rotate_y(parent_angle, origin)
            angle = parent_angle + rotation
            positions[name] = (point, angle)
            mass, centre, inertia = components[name]
            if effector == "wheel":
                wheel_centres.append(point[[0, 2]])
                free_wheels.append((mass*scale, inertia*scale))
            else:
                locked_parts.append((mass*scale, (point + rotate_y(angle, centre))[[0, 2]], inertia*scale))

    base_mass, base_origin, base_inertia = components["base_link"]
    measured_base_mass = total_mass - 2 * side_mass
    if measured_base_mass <= 0:
        raise ValueError("底盘和单侧活动组的称重口径不一致")
    # 按旧无上装模型以髋轴平面作为基座质心高度估计，未测量的横向配重不参与矢状面方程。
    base_centre = np.array([base_origin[0], 0.0])
    locked_parts.append((measured_base_mass, base_centre, base_inertia * measured_base_mass / base_mass))
    body_mass = sum(part[0] for part in locked_parts)
    centre = sum(mass * coord for mass, coord, _ in locked_parts) / body_mass
    axle = np.mean(wheel_centres, axis=0)
    distance = float(np.linalg.norm(centre - axle))
    inertia = sum(iyy + mass * np.sum((coord - centre)**2) for mass, coord, iyy in locked_parts)
    spin = sum(iyy for _, iyy in free_wheels) + 2 * linkage.CONFIG["simulation"]["wheel_armature_kgm2"]
    rotating_mass = sum(mass for mass, _ in free_wheels) + spin / radius**2
    if distance <= radius or inertia <= 0:
        raise ValueError("固定腿形的估算惯量或质心距离无效")

    return GroundPlant(body_mass, rotating_mass, distance, float(inertia), radius), cap, {
        "readback_firmware": "NS14 3e94d8a46661",
        "mass_kg": total_mass,
        "cad_pitch_trim_rad": -math.atan2(centre[0] - axle[0], centre[1] - axle[1]),
        "hip_target_model_rad": position_targets,
        "wheel_nm_per_amp": wheel_nm_per_amp,
        "wheel_current_limit_a": current_limit,
        "left_and_right_leg_length_mm": [round(length*1000, 1) for length in lengths],
        "wheel_radius_mm": round(radius*1000, 2),
        "spring_nominal_n_each": handoff["reported"]["gas_rated_n"],
        "spring_note": "腿形已被保持的约束模型。气弹簧承载过程与四髋力矩不在此模型中演算。",
        "modelled_centre_distance_mm": round(distance*1000, 1),
    }


def run_case(model: GroundPlant, gain: np.ndarray, cap: float, pitch_deg: float, rate: float, seconds: float) -> dict:
    state = np.array([0.0, 0.0, math.radians(pitch_deg), rate])
    peak_wheel_torque = 0.0
    furthest_travel = 0.0
    for _ in range(round(seconds / CONTROL_PERIOD_S)):
        total_torque = float(np.clip(-gain @ state, -2*cap, 2*cap))
        peak_wheel_torque = max(peak_wheel_torque, abs(total_torque)/2)
        state = model.step(state, total_torque)
        furthest_travel = max(furthest_travel, abs(state[0]))
        if not np.isfinite(state).all() or abs(state[2]) > math.radians(15):
            raise RuntimeError("模型越出配平附近的小角度范围")
    return {
        "initial_pitch_deg": pitch_deg,
        "initial_pitch_rate_rad_s": rate,
        "final_pitch_deg": round(math.degrees(state[2]), 5),
        "final_speed_m_s": round(state[1], 6),
        "furthest_wheel_travel_mm": round(furthest_travel*1000, 1),
        "peak_simulated_torque_nm_per_wheel": round(peak_wheel_torque, 3),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pitch-deg", type=float, default=None)
    ap.add_argument("--emit-firmware-header", type=Path)
    args = ap.parse_args()
    ground, cap, inputs = load_physical_model()
    gain = ground.feedback(cap)
    if args.emit_firmware_header:
        def c_floats(values):
            return ", ".join(f"{v:.9e}f" for v in values)

        args.emit_firmware_header.write_text(
            "/* Generated from ground_balance_model.py and the verified MC02 readback. */\n"
            "#ifndef NS_GROUND_MODEL_GENERATED_H\n#define NS_GROUND_MODEL_GENERATED_H\n"
            f"#define NS_GROUND_PERIOD_US {round(CONTROL_PERIOD_S * 1e6)}u\n"
            f"#define NS_GROUND_PITCH_TRIM_RAD {inputs['cad_pitch_trim_rad']:.9e}f\n"
            f"#define NS_GROUND_WHEEL_RADIUS_M {ground.radius_m:.9e}f\n"
            f"static const float ns_ground_gain[4] = {{{c_floats(gain)}}};\n"
            f"static const float ns_ground_hip_target[4] = {{{c_floats(inputs['hip_target_model_rad'])}}};\n"
            f"static const float ns_ground_wheel_nm_per_amp[2] = {{{c_floats(inputs['wheel_nm_per_amp'])}}};\n"
            f"static const float ns_ground_wheel_limit_a[2] = {{{c_floats(inputs['wheel_current_limit_a'])}}};\n"
            "#endif\n",
            encoding="ascii",
        )
    if args.pitch_deg is not None and (not math.isfinite(args.pitch_deg) or abs(args.pitch_deg)>5):
        ap.error("本模型只验证相对配平点 ±5° 内的起始扰动")
    scenarios = ([(ground, args.pitch_deg, 0.0)] if args.pitch_deg is not None else [
        (ground, 0.0, 0.0),
        (ground, 2.0, 0.0),
        (ground, -2.0, 0.0),
        (replace(ground, centre_height_above_axle_m=ground.centre_height_above_axle_m*1.15), 2.0, 0.12),
    ])
    traces = [run_case(model, gain, cap, pitch, rate, 4.) for model, pitch, rate in scenarios]
    passed = all(abs(case["final_pitch_deg"]) <= 0.1 and abs(case["final_speed_m_s"]) <= 0.01
                 for case in traces)
    print(json.dumps({
        "scope": "simulation_only_fixed_leg_shape_flat_no_slip",
        "model_input": inputs,
        "duration_s": 4.0,
        "cases": traces,
        "passed": passed,
    }, indent=2))
    return int(not passed)


if __name__ == "__main__":
    raise SystemExit(main())
