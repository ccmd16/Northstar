"""从驾驶台请求两次 Z，测量趴下、起身和恢复驾驶。"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "reference"))
from OfflineDrive import run_physics
from ViewOwnWbr import LiveSimulation
from WbrVehicle import WbrVehicle


def verify(sim, press_at=0., hold=1.):
    anchors = {}
    request_time = {}
    maximum = {}
    phases = []
    trace = []
    wheel_peak = hip_peak = 0.
    drive_start = None

    def before(live):
        nonlocal drive_start
        t = float(live.data.time)
        phase = live.prone.phase
        if not phases or phase != phases[-1][1]:
            phases.append((t, phase))
        if not anchors and live.own_ready and t >= press_at:
            anchors["down"] = live.data.qpos[:2].copy()
            request_time["down"] = t
            live.command([], prone=True)
        elif phase == "prone" and "up" not in anchors and t-phases[-1][0] >= hold:
            anchors["up"] = live.data.qpos[:2].copy()
            request_time["up"] = t
            live.command([], prone=False)
        elif "up" in anchors and phase == "standing" and live.own_ready:
            if drive_start is None:
                drive_start = (t, live.data.qpos[:2].copy())
            live.command(["w"], drive_speed=.40)
            if t-drive_start[0] >= 2.:
                return False
        return t < 22.+press_at+hold and phase != "blocked"

    def after(live):
        nonlocal wheel_peak, hip_peak
        if not anchors or drive_start is not None:
            return
        key = "up" if "up" in anchors else "down"
        distance = np.linalg.norm(live.data.qpos[:2]-anchors[key])
        maximum[key] = max(maximum.get(key, 0.), float(distance))
        loads = live.wheel_loads()
        vel = live.data.qvel
        for side, force in enumerate(loads):
            if force < 12.:
                wheel_peak = max(wheel_peak, abs(float(vel[live._wheel_dofs[side]])))
                hip_peak = max(hip_peak, *np.abs(vel[live._hip_dofs[2*side:2*side+2]]))
        if round(live.data.time*1000) % 50 == 0:
            base = live.data.body("base_link")
            rot = base.xmat.reshape(3, 3)
            rel = (live.data.body("lwlink").xpos-base.xpos) @ rot
            trace.append([round(live.data.time,3), live.prone.phase, round(distance,4),
                          np.round(base.xpos,4).tolist(), round(math.degrees(math.asin(-rot[2,0])),2),
                          rel.round(3).tolist(), np.round(loads,1).tolist(), live.data.ctrl.round(1).tolist()])

    run_physics(sim, before, after)
    distance = float(sim.data.qpos[0]-drive_start[1][0]) if drive_start is not None else 0.
    prone_time = next((t for t, phase in phases if phase == "prone"), None)
    durations = dict(down=prone_time-request_time["down"] if prone_time is not None else None,
                     up=drive_start[0]-request_time["up"] if drive_start is not None else None)
    passed = (drive_start is not None and distance > .20 and sim.own_ready and sim.state["running"] and
              min(sim.wheel_loads()) >= 12. and max(abs(sim.state[k]) for k in ("roll_deg", "pitch_deg")) <= 8. and
              max(maximum.values()) <= .40 and wheel_peak <= 10 and hip_peak <= 5.)
    return dict(passed=bool(passed), phases=phases, duration_s=durations, max_displacement_m=maximum, unloaded_wheel_radps=wheel_peak,
                unloaded_hip_radps=hip_peak, post_drive_forward_m=distance, trace=trace)


def check_actions(sequence, samples):
    summary, errors = [], []
    for index, (name, duration, _) in enumerate(sequence):
        data = np.array(samples[index])
        if len(data) < .95*duration*100:
            errors.append(f"{name} 未完成")
            break
        dx = data[-1, :2] - data[0, :2]
        dist = float(np.linalg.norm(dx))
        angle = math.degrees(np.unwrap(data[:, 2])[-1]-data[0, 2])
        speed = float(data[-50:, 3].mean())
        length = float(min(data[-50:, 5]))
        hip = float(max(data[-50:, 6]))
        action = dict(action=name, distance_m=dist, yaw_deg=angle, speed_mps=speed,
                      min_length_m=length, peak_hip_nm=hip)
        summary.append(action)
        if length < .338:
            errors.append(f"{name} 未伸到长端")
        if name in ("idle", "stop"):
            loaded = np.flatnonzero(data[:, 6] > .10)
            action["unload_s"] = (int(loaded[-1])+1)*.01 if loaded.size else 0.
            if max(abs(data[-50:, 3])) > .005 or max(abs(data[-50:, 4])) > .09 or hip > .10:
                errors.append(f"{index} 未停稳或未卸力")
            if name == "idle" and dist > .01:
                errors.append("趴停时溜车")
        if name in ("forward", "reverse", "curve"):
            if dist < .60 or speed * (-1 if name == "reverse" else 1) < .5:
                errors.append(f"{name} 行驶不足")
        if name in ("left", "right", "curve") and angle * (-1 if name == "right" else 1) < 20.:
            errors.append(f"{name} 转向不足")
        if name in ("left", "right") and dist > .20:
            errors.append(f"{name} 转向滑移")
    return summary, errors


def verify_crawl(sim, press_at, hold, emergency_stop=False):
    """用驾驶台按键测真实位移、航向和停车时的关节输出，不用轮速代替整车运动。"""
    # 直行、倒车和转向之间都松键，最后一次行驶中直接按 Z 或 X。
    sequence = [("idle", max(hold, 2.), ""), ("forward", 1.6, "w"), ("stop", 1.6, ""),
                ("reverse", 1.6, "s"), ("stop", 1.6, ""), ("left", 1.8, ""),
                ("stop", 1.6, ""), ("right", 1.8, ""), ("stop", 1.6, ""),
                ("curve", 1.6, "w")]
    # 鼠标是位置目标。原地转 45 度后检验实际回正和自动卸力，最后边走边转。
    headings = {"left": 45., "right": 0., "curve": 65.}
    boundaries = np.cumsum([duration for _, duration, _ in sequence])
    samples = [[] for _ in sequence]
    phases = []
    start = down = finish = post = None
    max_stop_torque = 0.
    errors = []

    def before(live):
        nonlocal start, down, finish, post, max_stop_torque
        d = live.data
        t = float(d.time)
        phase = live.prone.phase
        if not phases or phases[-1][1] != phase:
            phases.append((round(t, 3), phase))
        if phase == "blocked" or t > press_at + hold + 40.:
            return False
        if down is None:
            if live.own_ready and t >= press_at:
                down = t
                live.command([], prone=True)
        elif finish is not None:
            if emergency_stop:
                if t-finish > .003:
                    max_stop_torque = max(max_stop_torque, float(max(abs(d.ctrl))))
                return t-finish < .75
            if phase == "standing" and live.own_ready:
                if post is None:
                    rot = d.body("base_link").xmat.reshape(3, 3)
                    post = t, d.qpos[:2].copy(), rot[:2, 0].copy()
                live.command(["w"], drive_speed=.40)
                return t - post[0] < 2.
        elif live.prone.drive_ready:
            if start is None:
                start = t
            index = int(np.searchsorted(boundaries, t-start, side="right"))
            if index == len(sequence):
                finish = t
                if emergency_stop:
                    live.command([], emergency_stop=True)
                else:
                    live.command([], prone=False)
                return True
            name, _, keys = sequence[index]
            look = [headings[name], 0.] if name in headings else None
            live.command(list(keys) + ["g", " "], drive_speed=.65, turn_speed=1.2, look_deg=look)
            if live.keys != set(keys) or live.own_ready or live.step_climb_phase:
                errors.append("趴姿按键状态不符")
                return False
            if round(t*1000) % 10 == 0:
                base = d.body("base_link")
                rot = base.xmat.reshape(3, 3)
                wheels = [(d.body(w).xpos-base.xpos) @ rot for w in ("lwlink", "rwlink")]
                length = min(math.hypot(p[0], p[2]) for p in wheels)
                samples[index].append([
                    *d.qpos[:2], math.atan2(rot[1, 0], rot[0, 0]),
                    d.qvel[:2] @ rot[:2, 0], d.qvel[5], length,
                    max(abs(d.ctrl[[0, 1, 3, 4]]))])
        return True

    run_physics(sim, before)
    summary, failures = check_actions(sequence, samples)
    errors.extend(failures)
    distance = float((sim.data.qpos[:2]-post[1]) @ post[2]) if post else 0.
    if emergency_stop:
        if not sim.motor_stop_latched or max_stop_torque > 0.:
            errors.append("X 未切断全部电机")
    elif not sim.own_ready or distance < .20 or not any(p == "stopping" for _, p in phases):
        errors.append("行驶中按 Z 未完成停车、站起及续驾")
    return dict(passed=not errors, failures=errors, phases=phases, actions=summary,
                stop_torque_nm=max_stop_torque, post_drive_forward_m=distance)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--chassis-only", action="store_true")
    parser.add_argument("--course", action="store_true")
    parser.add_argument("--height", type=float, default=.20)
    parser.add_argument("--press-at", type=float, default=0.)
    parser.add_argument("--hold", type=float, default=1.)
    parser.add_argument("--crawl", action="store_true", help="趴姿前后、转向，行驶中按 Z 站起")
    parser.add_argument("--crawl-stop", action="store_true", help="趴姿行驶中按 X 停机")
    args = parser.parse_args()
    sim = LiveSimulation(args.output.resolve(), terrain="course" if args.course else "flat",
                         vehicle=WbrVehicle(HERE/"arbatos_vehicle.json", chassis_only=args.chassis_only))
    sim.leg_length = args.height
    if args.crawl or args.crawl_stop:
        result = verify_crawl(sim, args.press_at, args.hold, args.crawl_stop)
    else:
        result = verify(sim, args.press_at, args.hold)
    (args.output/"result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print({key: value for key, value in result.items() if key != "trace"})
    sys.exit(0 if result["passed"] else 1)
