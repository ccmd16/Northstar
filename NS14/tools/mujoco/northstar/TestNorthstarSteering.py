"""用实际车身、头部姿态和质心轨迹验收鼠标跟随与 Shift 行驶。"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "reference"))

import mujoco
from OfflineDrive import run_physics
from ViewOwnWbr import LiveSimulation
from WbrVehicle import WbrVehicle


def yaw_deg(body):
    return math.degrees(math.atan2(body.xmat[3], body.xmat[0]))


def angle_error(yaw, target):
    return abs(math.remainder(yaw - target, 360.))


def verify(sim, speed, length):
    cfg = sim.vehicle.config
    bare = cfg["chassis_only"]
    model, data = sim.model, sim.data
    body = data.body("base_link")
    head = None if bare else data.body("head_pitch")
    sim.leg_length = length
    if sim.terrain == "course":
        sim.location = "playground"

    # 先分别按 A、D，再只移一次鼠标。随后让底盘连续自转，中途改变视线。
    follow = 2.5 + max(0., length - .20) / .04
    spin = follow + 2.6
    period = math.tau / cfg["spin_rate_radps"]
    segments = []
    for index, keys in enumerate(("w", "a", "s", "d", "wd")):
        start = spin + 2. + index * 4 * period
        segments.append((keys, start, start + 3 * period, 55. if index < 2 else -35.))
    change = segments[1][2]
    release = segments[-1][2] + period
    end = release + 4.5
    samples = []
    next_sample = 0.
    look_sent = None

    def before_step(live):
        nonlocal next_sample, look_sent
        t = data.time
        if t >= end or (t > 1. and not live.state.get("running")):
            return False
        if t < next_sample:
            return True
        next_sample += .01
        keys = []
        if follow - 1. < t < follow:
            keys.append("a" if t < follow - .5 else "d")
        if spin <= t < release:
            keys.append("shift")
            for buttons, start, stop, _ in segments:
                if start <= t < stop:
                    keys.extend(buttons)
        look = None
        target = -35. if t >= change else 55.
        if t >= follow and target != look_sent:
            look = [target, 9.]
            look_sent = target
        live.command(keys, drive_speed=speed, look_deg=look)
        # 坐标取自物理模型，不用轮速积分推断横移，也不用界面目标角替代头部姿态。
        xy = data.subtree_com[body.id, :2]
        samples.append((t, *xy, yaw_deg(body), yaw_deg(head) if head else 0.,
                        math.degrees(math.asin(np.clip(head.xmat[6], -1., 1.))) if head else 0.,
                        live.state.get("command_v", 0.), live.state.get("command_yaw", 0.),
                        live.driver.spinning, live.own_ready, live.step_climb_phase))
        return True

    run_physics(sim, before_step)
    if not samples or samples[-1][0] < end - .03:
        raise RuntimeError(f"驾驶提前中断，{sim.state.get('status')}")
    trace = np.array(samples)
    np.savetxt(sim.output / "steering.csv", trace, fmt="%.7f", delimiter=",", comments="",
               header="time_s,x_m,y_m,yaw_deg,head_yaw_deg,head_pitch_deg,drive_mps,turn_radps,spin,ready,climb")

    def window(start, stop):
        return trace[(trace[:, 0] >= start) & (trace[:, 0] < stop)]

    idle = window(follow - .9, follow)
    early = window(follow + .15, follow + .18)[0]
    aligned = window(spin - .1, spin)[0]
    stationary = window(spin, spin + 2.)
    drift = np.linalg.norm(stationary[-1, 1:3] - stationary[0, 1:3])
    tracking = window(follow, end)
    mass = mujoco.mj_getTotalmass(model)
    head_parts = [model.body(i).name for i in range(model.nbody) if model.body(i).name.startswith("head_")]
    checks = {
        "mass": abs(mass - (14. if bare else 18.)) < .001,
        "assembly": head_parts == ([] if bare else ["head_yaw", "head_pitch"]) and model.nu == 6,
        "normal_ad_idle": np.max(np.abs(idle[:, 6:8])) == 0. and np.ptp(idle[:, 3]) < .5,
        "head_first": angle_error(early[3], 55.) > 30. and
                      (bare or (angle_error(early[4], 55.) < 2. and abs(early[5] - 9.) < 3.)),
        "chassis_follows": angle_error(aligned[3], 55.) < 1.,
        "spin_in_place": drift < .12 and np.min(stationary[4:, 8]) == 1.,
        "head_holds_view": bare or (np.max(abs(stationary[4:, 4] - 55.)) < 1. and
                                    np.max(abs(stationary[4:, 5] - 9.)) < 1.),
        "balanced": np.min(tracking[:, 9]) == 1. and np.max(tracking[:, 10]) == 0.,
        "return_to_view": angle_error(trace[-1, 3], -35.) < 1. and trace[-1, 8] == 0.,
    }
    moves = {}
    for keys, start, stop, heading in segments:
        move = window(start, stop)
        dt = move[-1, 0] - move[0, 0]
        vx, vy = (move[-1, 1:3] - move[0, 1:3]) / dt
        direction = math.radians(heading) + math.atan2(("a" in keys) - ("d" in keys),
                                                      ("w" in keys) - ("s" in keys))
        error = math.degrees(math.remainder(math.atan2(vy, vx) - direction, math.tau))
        rate = np.ptp(np.unwrap(np.radians(move[:, 3]))) / dt
        average = math.hypot(vx, vy)
        moves[keys] = dict(speed_mps=average, direction_error_deg=error, spin_radps=rate)
        checks["shift_" + keys] = (abs(error) < 20. and average > min(.14, speed * .25)
                                   and abs(rate - cfg["spin_rate_radps"]) < .25
                                   and min(move[:, 6]) < 0. < max(move[:, 6]))
    return dict(passed=all(checks.values()), checks={k: bool(v) for k, v in checks.items()},
                mass_kg=mass, drive_speed_mps=speed, leg_length_m=length, terrain=sim.terrain,
                early_body_deg=early[3], early_head_deg=None if bare else early[4],
                settled_deg=aligned[3], drift_m=drift, moves=moves, final_yaw_deg=trace[-1, 3])


def verify_crawl(sim, speed, length):
    """机腹接地后连续自转，左移再前进，松开 Shift 后重新站起。"""
    sim.leg_length = length
    if sim.terrain == "course":
        sim.location = "playground"
    data = sim.data
    body = data.body("base_link")
    samples = []

    def before_step(live):
        t = data.time
        if t >= 29. or (t > 2. and not live.state.get("running")):
            return False
        if samples and t - samples[-1][0] < .0099:
            return True
        keys = ["shift"] if 6. <= t < 18. else []
        if 8. <= t < 12.6:
            keys.append("a")
        if 13.2 <= t < 17.9:
            keys.append("w")
        live.command(keys, prone=2. <= t < 21.5, drive_speed=speed,
                     look_deg=[0., 0.] if 5.5 <= t < 19. else None)
        roll = math.degrees(math.atan2(body.xmat[7], body.xmat[8]))
        samples.append((t, *data.subtree_com[body.id, :2], yaw_deg(body), roll,
                        live.prone_drive_ready, live.driver.spinning))
        return True

    run_physics(sim, before_step)
    trace = np.array(samples)
    np.savetxt(sim.output / "steering.csv", trace, fmt="%.7f", delimiter=",", comments="",
               header="time_s,x_m,y_m,yaw_deg,roll_deg,prone,spin")
    peak = float(max(abs(trace[:, 4])))
    checks = dict(standing=bool(sim.own_ready and trace[-1, 0] > 28.9 and not trace[-1, 6]),
                  level=peak < 10.)
    moves = {}
    for key, start, stop, heading in (("a", 8., 12.6, 90.), ("w", 13.2, 17.9, 0.)):
        move = trace[(trace[:, 0] >= start) & (trace[:, 0] < stop)]
        checks[key] = len(move) > (stop - start) * 95
        if not checks[key]:
            continue
        dx, dy = move[-1, 1:3] - move[0, 1:3]
        error = angle_error(math.degrees(math.atan2(dy, dx)), heading)
        distance = math.hypot(dx, dy)
        rotation = math.degrees(np.sum(np.diff(np.unwrap(np.radians(move[:, 3])))))
        moves[key] = dict(distance_m=distance, direction_error_deg=error, rotation_deg=rotation)
        checks[key] = bool(distance > .50 and error < 20. and rotation > 150. and move[:, 5:].all())
    return dict(passed=all(checks.values()), checks=checks, moves=moves, peak_roll_deg=peak,
                mass_kg=mujoco.mj_getTotalmass(sim.model), drive_speed_mps=speed, final_yaw_deg=trace[-1, 3])



if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--chassis-only", action="store_true")
    parser.add_argument("--crawl", action="store_true", help="趴稳后自转移动，再站起")
    parser.add_argument("--speed", type=float, default=.65)
    parser.add_argument("--height", type=float, default=.20)
    parser.add_argument("--terrain", choices=("flat", "course"), default="flat")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    vehicle = WbrVehicle(HERE / "arbatos_vehicle.json", chassis_only=args.chassis_only)
    sim = LiveSimulation(args.output.resolve(), terrain=args.terrain, vehicle=vehicle)
    run = verify_crawl if args.crawl else verify
    result = run(sim, args.speed, args.height)
    (sim.output / "summary.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result))
    raise SystemExit(0 if result["passed"] else 1)
