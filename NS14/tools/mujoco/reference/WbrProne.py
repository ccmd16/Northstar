"""通过六路电机完成趴姿行驶、倒地翻身和双轮站起。"""
import ctypes
import math

import mujoco
import numpy as np


class WbrProne:
    # 以髋为中心，区分轮子前伸、回到支撑范围和后伸。
    support_reach_m = .10

    labels = {"braking": "趴下前减速", "lowering": "向前趴下", "extending": "机腹支撑，气弹簧伸腿",
              "prone": "趴姿驾驶",
              "stopping": "趴姿减速", "folding": "站起前收腿",
              "levering": "倒地后支撑翻身", "raising": "收腿站起", "lifting": "双轮承重抬升",
              "balancing": "站起后确认平衡", "blocked": "姿态动作已停止 · R 自起"}

    def __init__(self, sim, prone_joints):
        self.sim = sim
        self.continue_until_stop = bool(sim.vehicle and
            sim.vehicle.config.get("controller_profile") == "northstar")
        self.down = np.asarray(prone_joints, dtype=float)
        if self.down.shape != (4,) or not np.isfinite(self.down).all():
            raise ValueError("趴姿需要四个有限的髋关节角")
        self.up = sim.profile_pose[sim.model.jnt_qposadr[sim._hip_joints]]
        ptr = ctypes.POINTER(ctypes.c_float)
        self.hips = sim.own_lib.OwnWbrPostureHips
        self.hips.argtypes = [ctypes.c_void_p, ptr, ptr, ctypes.c_float, ptr]
        self.hips.restype = None
        self.handoff = sim.own_lib.OwnWbrPostureHandoff
        self.handoff.argtypes = [ctypes.c_void_p, ptr, ctypes.c_float]
        self.handoff.restype = None
        self.preview = mujoco.MjData(sim.model)
        slide = sim.vehicle.config["knee_stops"]["slide"]
        rods = [sim.model.joint(f"{side}_{slide}").id for side in ("left", "right")]
        self.rod_indices = sim.model.jnt_qposadr[rods]
        self.rod_ends = sim.model.jnt_range[rods, 1]
        self.wheels = [sim.model.body(link).id for link in ("lwlink", "rwlink")]
        self.radius = sim.profile["radius_m"]
        cfg = sim.vehicle.config
        self.half_track = cfg["track_m"] * .5
        self.load_scale = cfg["mass_kg"] / cfg["complete_mass_kg"]
        self.front_fold = cfg["body_profile"]["front_fold_rad"]
        self.traction_pitch = cfg["body_profile"]["traction_pitch_rad"]
        self.clear()

    def clear(self):
        self.phase = "standing"
        self.started = float(self.sim.data.time)
        self.requested = False
        self.from_fall = False
        self.settled_xy = None
        self.side_fall = False
        self.front_wheels = False
        self.airborne_since = None
        self.align_started = None
        self.alignment_done = False
        self.brake_started = None
        self.support_wait_joints = None
        self.support_ready_time = 0.0
        self.stabilize_leg_shape = False
        self.ground_z = 0.
        self.stable_time = 0.0
        self.traction = 0.
        self.previous_reach = None

    @property
    def standing_z(self):
        return self.ground_z + self.sim.profile_pose[2]

    def wheel_ground(self, combine=np.mean):
        return float(combine(self.sim.data.xpos[self.wheels, 2])) - self.radius

    def wheel_offsets(self, rotation):
        data = self.sim.data
        return (data.xpos[self.wheels] - data.qpos[:3]) @ rotation

    def held(self, ready, duration):
        """连续满足条件才交接，换阶段时从头计时。"""
        self.stable_time = self.stable_time + self.sim.own_dt if ready else 0.
        return self.stable_time >= duration

    def begin(self, phase, joints):
        if phase == "lifting" and self.phase != "lifting":
            error = (self.up - joints + math.pi) % (2 * math.pi) - math.pi
            # 机腹接地后收轮，先把腿形收齐再抬重心，避免轮支点继续向外跑。
            low_body = self.sim.vehicle.config["chassis_only"]
            self.stabilize_leg_shape = ((not self.front_wheels or low_body) and
                                        (self.phase == "raising" or max(abs(error)) > .55))
        if self.from_fall and self.side_fall and phase in ("raising", "lifting"):
            # 在落稳处接住车身。翻滚中按 R 时，不追赶已经滑过的按键位置。
            self.anchor = self.settled_xy.copy() if self.settled_xy is not None else self.sim.data.qpos[:2].copy()
        if self.from_fall and phase in ("levering", "lifting"):
            # 台阶边上壳体与车轮可能分处两层；抬升高度取决于实际承重的两只轮。
            support_z = self.wheel_ground()
            if abs(support_z - self.ground_z) > .02:
                self.ground_z = support_z
        self.phase = phase
        self.started = float(self.sim.data.time)
        self.start_joints = joints
        self.joints = joints.copy()
        self.stable_time = 0.0

    @staticmethod
    def brake(torque, rate, onset, gain, limit):
        """超过起始转速后只允许制动，已有的更强反向力矩不削弱。"""
        if abs(rate) <= onset:
            return torque
        sign = math.copysign(1., rate)
        return sign * min(sign*torque, -min(limit, gain*(abs(rate)-onset)))

    def limit_unloaded_speed(self, sensor, out):
        """只允许失载、过速的电机继续制动。碰撞和按 R 前已有的速度仍由物理积分保留。"""
        tilted = self.sim.data.body("base_link").xmat[8] < .85
        for side, load in enumerate(self.sim.wheel_loads()):
            if load >= 12. and not tilted:
                continue
            for joint, offset in enumerate((11, 14, 17)):
                velocity = sensor[9*side+offset]
                onset, gain, limit = (6., .8, 2.5) if joint == 2 else (3., 8., min(out[31], 20.))
                i = side*3 + joint
                out[i] = self.brake(out[i], velocity, onset, gain, limit)

    def align_side_leg(self, sensor, joints, out):
        """侧翻时让上侧腿承担大部分对齐行程，避免下侧腿把机身推过支点。"""
        sim = self.sim
        data = sim.data
        vertical = data.body("base_link").xmat.reshape(3, 3)[2]
        mirror_error = (joints[:2] + joints[2:] + math.pi) % (2*math.pi) - math.pi
        if self.align_started is None:
            if (vertical[2] >= 0. or abs(vertical[1]) <= abs(vertical[0]) or abs(mirror_error[0]) <= .28
                    or np.linalg.norm(data.qvel[:2]) >= .08 or np.linalg.norm(data.qvel[3:6]) > .25
                    or max(sim.wheel_loads()) >= 12. or not sim._has_nonwheel_floor_contact()):
                return False
            self.align_started = data.time
            self.align_xy = data.qpos[:2].copy()
            self.align_joints = joints.copy()
            lower_side = 1 if vertical[1] > 0. else 0
            shares = np.array([.7, .7])
            shares[lower_side] = .3
            self.align_delta = (-shares[:, None] * mirror_error).ravel()
        elapsed = data.time - self.align_started
        rate = .85
        shifted = np.linalg.norm(data.qpos[:2] - self.align_xy) > .05
        changed = shifted or max(sim.wheel_loads()) >= 12. or not sim._has_nonwheel_floor_contact()
        if changed or elapsed >= max(abs(self.align_delta))/rate + .55:
            # 滚动中再次换支点，等机身落稳再判断有没有对齐。
            self.alignment_done = not changed
            self.align_started = None
            sim.own_lib.OwnWbrRequestRecovery(sim.handle)
            return False
        target = self.align_joints + np.clip(self.align_delta, -rate*elapsed, rate*elapsed)
        velocity = np.array([sensor[i] for i in (11, 14, 20, 23)])
        torque = np.clip(46.*(target-joints) - 6.*velocity, -10., 10.)
        out[:6] = [torque[0], torque[1], 0., torque[2], torque[3], 0.]
        out[31], out[34], out[35] = 10., 11., elapsed
        return True

    def brake_on_rollers(self, sensor, joints, out):
        """机腹导轮仍在滑行时，先把后方的驱动轮送回地面制动，再开始抬身。"""
        sim = self.sim
        data = sim.data
        rotation = data.body("base_link").xmat.reshape(3, 3)
        speed = np.linalg.norm(data.qvel[:2])
        if self.brake_started is None:
            if rotation[2, 2] <= .85 or speed <= .20 or not sim._has_nonwheel_floor_contact():
                return False
            if max(self.wheel_offsets(rotation)[:, 0]) >= -self.support_reach_m:
                return False
            self.brake_started = data.time
            self.brake_joints = joints.copy()
            self.brake_target = joints.copy()
        if rotation[2, 2] < .72:
            # 机腹已翻离地面，不能继续按原来的前后方向压轮。
            self.brake_started = None
            return False
        loads = sim.wheel_loads()
        out[31], out[34] = 20., 11.
        for side, load in enumerate(loads):
            direction = 1. if side == 0 else -1.
            hip = slice(2*side, 2*side+2)
            rate = np.clip((60.-load)/45., -.35, 1.30)
            self.brake_target[hip] += direction * rate * sim.own_dt
            target = self.brake_joints[hip] + np.clip(self.brake_target[hip]-self.brake_joints[hip], -.6, .6)
            velocity = np.array([sensor[11+9*side], sensor[14+9*side]])
            out[3*side:3*side+2] = np.clip(90.*(target-joints[hip])-6.*velocity+5.*direction, -20., 20.)
            out[3*side+2] = np.clip(-.8*sensor[17+9*side], -2.5, 2.5)
        if not self.continue_until_stop and data.time - self.brake_started > 1.4:
            self.phase = "blocked"
            out[:6], out[34] = [0.]*6, -22.
        elif speed < .12 and min(loads) > 15.:
            self.anchor = data.qpos[:2].copy()
            self.ground_z = self.wheel_ground(min)
            self.begin("raising", joints)
        return True

    def gather_wheels(self, rot, joints):
        """机腹接住车身后，从轮子所在一侧向重心收轮，避免绕过整条腿。"""
        data = self.sim.data
        self.front_wheels = min(self.wheel_offsets(rot)[:, 0]) > self.support_reach_m
        self.anchor = data.qpos[:2].copy()
        self.begin("raising", joints)

    def seek_support(self, rot, reliable_support, sensor, out):
        """双轮失载时暂停抬升。恢复承重后从当前高度接续，落回机腹则重新收轮。"""
        sim, data = self.sim, self.sim.data
        joints = data.qpos[sim.model.jnt_qposadr[sim._hip_joints]]
        if self.support_wait_joints is None:
            self.support_wait_joints = joints.copy()
            self.support_lost_at = data.time
        self.support_ready_time = self.support_ready_time + sim.own_dt if reliable_support else 0.
        if self.support_ready_time >= .03:
            self.support_wait_joints = None
            self.support_ready_time = 0.
            self.anchor_z = float(data.qpos[2])
            self.begin("lifting", joints)
            return
        if (data.time - self.support_lost_at > .30 and sim._has_nonwheel_floor_contact()
                and np.linalg.norm(data.qvel[:2]) < .18):
            self.support_wait_joints = None
            self.support_ready_time = 0.
            self.gather_wheels(rot, joints)
            return
        self.hips(sim.handle, sensor, (ctypes.c_float*4)(*self.support_wait_joints), 12., out)
        for side in range(2):
            out[2+3*side] = np.clip(-.8*sensor[17+9*side], -2.5, 2.5)
            for joint in range(2):
                i = 3*side+joint
                out[i] = self.brake(out[i], sensor[11+9*side+3*joint], 2.5, 8., 12.)
        out[31] = 12.

    def carrying(self, loads, each, total=0.):
        # 接地看实际牛数，承重交接看整车重量占比。原整车的交接载荷按当前质量换算。
        return min(loads) > each * self.load_scale and sum(loads) > total * self.load_scale

    def lift(self, rot, pitch, roll, loads, sensor, out):
        sim = self.sim
        m, d = sim.model, sim.data
        elapsed = d.time-self.started
        live = d.qvel
        hip = sim._hip_dofs
        # 重找支点或重启抬升的这一帧也仍在恢复，不能让驾驶台误认零阶段为已站稳。
        out[34] = 23.
        reliable_support = min(loads) >= 12. and sum(loads) >= 80.
        if self.from_fall and reliable_support:
            # 收轮可能改变实际承重地面；抬升目标要跟随两轮，不能继续追原来的台面高度。
            self.ground_z = self.wheel_ground()
        if self.from_fall and self.continue_until_stop and (
                self.support_wait_joints is not None or not reliable_support):
            self.seek_support(rot, reliable_support, sensor, out)
            return
        lift_rate = .055 if self.stabilize_leg_shape else .095
        desired_z = min(self.anchor_z+lift_rate*elapsed, self.standing_z)
        forward = rot[:2,0]
        theta = self.up - d.qpos[m.jnt_qposadr[sim._hip_joints]]
        theta = (theta+math.pi)%(2*math.pi)-math.pi
        speed = float(live[:2] @ forward)
        position_error = float((self.anchor-d.qpos[:2]) @ forward)
        desired_accel = (3. * position_error - 5. * speed if self.stabilize_leg_shape else
                         5. * position_error - 3. * speed)
        pitch_target = np.clip(desired_accel * .085, -.16, .16)
        hip_target = 70*theta-13*live[hip] if self.stabilize_leg_shape else 35*theta-9*live[hip]
        hip_weight = .55 if self.stabilize_leg_shape else .16
        target = np.r_[desired_accel,
                       90*(desired_z-d.qpos[2])-16*live[2],
                       110*(pitch_target-pitch)-18*live[4], -90*roll-15*live[3], -8*live[5],
                       hip_target]
        weights = np.array([2.5,2.2,1.2,1.,.7,*([hip_weight]*4)])
        caps = np.array([30.,30.,2.7,30.,30.,2.7])
        torque = self.support_torques(forward, target, weights, .15, .02, 4., caps)
        for side, load in enumerate(loads):
            if load < 12.:
                i = side*3+2
                torque[i] = np.clip(-.35*live[sim._wheel_dofs[side]],-1.,1.)
        out[:6] = torque
        out[31], out[34] = 30., 23.
        # 趴姿和倒地抬升都要先收稳前进速度，收腿时轮速仍可能比机身线速快。
        ready = (self.carrying(loads, 50.) and abs(pitch) < .065 and abs(roll)<.065 and
                 abs(live[4]) < (.45 if self.from_fall else .28) and
                 abs(speed) < .17 and max(abs(theta)) < .26
                 and (self.from_fall or d.qpos[2] > self.standing_z-.025))
        if self.held(ready, .10):
            self.handoff(sim.handle, sensor, math.atan2(rot[1,0],rot[0,0]))
            self.begin("balancing", self.up)

    def support_torques(self, forward, target, weights, step, damping, slew, caps, angular_axes=None):
        """在副本上计算加速度对六路力矩的响应，实际场景只接收有界力矩。"""
        sim = self.sim
        model, live, probe = sim.model, sim.data, self.preview

        def acceleration():
            a = probe.qacc
            angular = a[[4, 3, 5]] if angular_axes is None else angular_axes @ a[3:6]
            return np.r_[a[:2] @ forward, a[2], angular, a[sim._hip_dofs]]

        mujoco.mj_copyData(probe, model, live)
        mujoco.mj_forwardSkip(model, probe, mujoco.mjtStage.mjSTAGE_VEL, 1)
        base = acceleration()
        columns = []
        for motor in range(6):
            probe.ctrl[:] = live.ctrl
            probe.ctrl[motor] += step
            mujoco.mj_forwardSkip(model, probe, mujoco.mjtStage.mjSTAGE_VEL, 1)
            columns.append((acceleration() - base) / step)
        response = np.asarray(columns).T * weights[:, None]
        residual = weights * (target - base)
        change = np.linalg.solve(response.T @ response + damping*np.eye(6), response.T @ residual)
        if not np.isfinite(change).all():
            raise FloatingPointError("起身加速度求解结果无效")
        return np.clip(live.ctrl + np.clip(change, -slew, slew), -caps, caps)

    def lever(self, rot, pitch, roll, loads, sensor, out):
        sim = self.sim
        data = sim.data
        elapsed = data.time - self.started
        angular_axes = None
        wp, wr, wy = data.qvel[[4, 3, 5]]
        if self.project_roll:
            # 斜倒时按重力方向分解角速度，避免接近竖直时横滚角突跳。
            gx, gy, gz = rot[2]
            span = max(.1, gx*gx + gz*gz)
            pitch = math.atan2(-gx, gz)
            roll = math.asin(np.clip(gy, -1., 1.))
            angular_axes = np.array([[-gy*gx/span, 1., -gy*gz/span],
                                     [gz/math.sqrt(span), 0., -gx/math.sqrt(span)], [gx, gy, gz]])
            wp, wr, wy = angular_axes @ data.qvel[3:6]
        front_rollover = self.start_pitch < 0. and not self.side_fall
        rate = self.roll_rate
        remaining = max(0., abs(self.start_pitch) - elapsed*rate)
        angle = math.copysign(remaining, self.start_pitch)
        pitch_rate = -math.copysign(rate, self.start_pitch) if remaining > .01 else 0.
        forward = rot[:2, 0] / np.linalg.norm(rot[:2, 0])
        vel = data.qvel
        # 翻身时按临界阻尼收回纵向位移，避免刚转正就越过落稳点。
        accel = 4*((self.anchor-data.qpos[:2]) @ forward) - 4*(vel[:2] @ forward)
        height = self.ground_z + .155 + .155*abs(math.sin(angle))
        vz = -.155*rate*math.cos(angle) if pitch_rate else 0.
        if remaining < .18:
            height, vz = self.standing_z, 0.
        error = self.up - data.qpos[sim.model.jnt_qposadr[sim._hip_joints]]
        error = (error + math.pi) % (2*math.pi) - math.pi
        target = np.r_[accel, 70*(height-data.qpos[2]) + 10*(vz-vel[2]),
                       48*(angle-pitch) + 12*(pitch_rate-wp), -80*roll-16*wr, -8*wy,
                       np.clip(12*error-7*vel[sim._hip_dofs], -15., 15.)]
        torque = self.support_torques(forward, target, np.array([3.,2.5,1.4,1.,.5,.10,.10,.10,.10]),
                                      .20, .04, 3., np.array([28.,28.,2.8,28.,28.,2.8]), angular_axes)
        for side, load in enumerate(loads):
            if load < 12. or abs(pitch) > .65:
                torque[3*side+2] = np.clip(-.22*sensor[17+9*side], -1., 1.)
        out[:6] = torque
        out[31], out[34] = 28., 13.
        angle_limit, side_load, total_load = (.38, 20., 80.) if front_rollover else (.25, 40., 123.)
        if abs(pitch) < angle_limit and self.carrying(loads, side_load, total_load):
            self.anchor_z = float(data.qpos[2])
            self.begin("lifting", data.qpos[sim.model.jnt_qposadr[sim._hip_joints]])
        # 机腹前后支点不对称。允许绕支点继续俯仰，侧倾或仍在滑行时先稳住机身。
        elif (-.30 < pitch < .35 and abs(roll) < .12 and max(loads) < 16.
              and sim._has_nonwheel_floor_contact() and np.linalg.norm(vel[:2]) < .30):
            self.gather_wheels(rot, data.qpos[sim.model.jnt_qposadr[sim._hip_joints]])

    @property
    def drive_ready(self):
        return self.phase == "prone" and self.requested and not self.from_fall

    def drive_wheels(self, sensor, out, drive, turn, speed, offsets):
        """按轮面和车身的速度差退让纵向驱动力，保留左右差速。"""
        sim = self.sim
        yaw_rate = float(sensor[6])
        turn_torque = 3.4 * (turn - yaw_rate)
        extending = self.phase == "extending"
        for side, dof in enumerate(sim._wheel_dofs):
            sign = 1. if side == 0 else -1.
            omega = sensor[17+9*side]
            # 转弯时内外轮本来就有速度差。扣除这一项，剩下的才是纵向打滑。
            rolling = -sign*self.radius*omega
            slip = (rolling-speed+sign*self.half_track*yaw_rate) / .05
            target = speed + (drive-speed)/(1. + slip*slip)
            drive_torque = 3.4 * (target - speed)
            reference = (-sign*target + self.half_track*turn)/self.radius
            if extending and self.previous_reach is not None:
                # 伸腿时让轮子顺着轮轴的后移滚动，避免把车身顶出去。
                reference -= sign*(offsets[side, 0]-self.previous_reach[side])/(sim.own_dt*self.radius)
            drag = sim.model.dof_damping[dof]*reference + sim.model.dof_frictionloss[dof]*math.tanh(reference)
            torque = .15*(reference-omega) + drag + turn_torque - sign*drive_torque
            index = 2+3*side
            out[index] = float(np.clip(torque, *sim.model.actuator_ctrlrange[index]))
        if extending:
            self.previous_reach = offsets[:, 0]

    def crawl(self, sensor, command, out, joints, rotation, pitch, offsets):
        """机腹导轮支撑车身。髋只在伸腿时缓冲、行驶时向驱动轮分配载荷。"""
        sim, data = self.sim, self.sim.data
        extending = self.phase == "extending"
        elapsed = data.time - self.started
        forward = rotation[:2, 0]
        speed = float(data.qvel[:2] @ forward)
        yaw_rate = float(sensor[6])
        drive, turn = command[:2] if self.drive_ready else (0., 0.)
        if self.phase == "prone" and not self.requested:
            self.begin("stopping", joints)
        # 两髋同向转动改变轮子落点，反向才改变腿长。长端靠气弹簧自身顶住机械行程。
        at_stop = np.min(data.qpos[self.rod_indices] - self.rod_ends) >= -.0003
        still = abs(speed) < .035 and abs(yaw_rate) < .09 and max(abs(sensor[i]) for i in (17, 26)) < 1.2
        engage = extending or drive != 0. or turn != 0. or not still
        # 机腹导轮空滚阻力小。消掉最后一点溜车速度再卸载，避免轮子提前离地。
        traction = 1. if engage else (.05 if abs(speed) > .005 else 0.)
        self.traction += np.clip(traction - self.traction, -.045, .018)
        blend = min(1., elapsed / .65) if extending else 1.
        # 差速转弯时，轮端反力会抬起内侧轮。按车身纵向速度纠偏，避免原地转弯变成前窜。
        bias = math.tanh(turn*6.) * (.6 + 8.*(speed-drive))
        for side in range(2):
            k, j = 3*side, 9*side
            sign = 1. if side == 0 else -1.
            v1, v2 = sensor[j+11], sensor[j+14]
            common_rate = .5 * (v1+v2)
            spread_rate = .5 * (v1-v2)
            pressure = 4.2 - 16.*(pitch-.045) - 1.6*sensor[5] + sign*bias
            common = sign * self.traction * np.clip(pressure, 0., 7.) - 5.*common_rate
            spread = -23.*spread_rate
            if extending:
                # 平顺卸掉原来的弹簧补偿，避免突然松手把机身弹出去。
                spread += (1.-blend)*self.hold_torque[side]
            elif still and self.traction == 0. and at_stop:
                common = spread = 0.
            out[k:k+2] = np.clip([common+spread, common-spread], -20., 20.)
        self.drive_wheels(sensor, out, drive, turn, speed, offsets)
        out[10], out[34] = speed, 22.
        if extending or self.phase == "stopping":
            ready = still and (at_stop or not self.requested) and max(abs(sensor[i]) for i in (11,14,20,23)) < .18
            if self.held(ready, .12):
                self.anchor = data.qpos[:2].copy()
                self.begin("prone" if self.requested else "folding", joints)
            elif extending and elapsed > 5.:
                self.phase = "blocked"
                out[:6], out[34] = [0.]*6, -21.

    def wait_for_contact(self, sensor, joints, out):
        """接地后才能选翻身方向。空中只缓冲关节和轮速，不扫腿。"""
        sim = self.sim
        if self.brake_on_rollers(sensor, joints, out):
            return True
        if not self.alignment_done and self.align_side_leg(sensor, joints, out):
            return True
        if max(sim.wheel_loads()) >= 3. or sim._has_nonwheel_floor_contact():
            self.airborne_since = None
            return False
        if self.airborne_since is None:
            self.airborne_since = sim.data.time
            self.air_joints = (ctypes.c_float*4)(*joints)
        elapsed = sim.data.time - self.airborne_since
        out[:6] = [0.]*6
        out[31], out[34], out[35] = 20., 11., elapsed
        if not self.continue_until_stop and elapsed > 2.4:
            self.phase = "blocked"
            out[34] = -18.
            return True
        self.hips(sim.handle, sensor, self.air_joints, 20., out)
        # 架空时逐步释放气弹簧，随后只保留阻尼。
        release = np.clip((elapsed - .35) / .65, 0., 1.)
        for side in range(2):
            out[2+3*side] = np.clip(-.35*sensor[17+9*side], -2.5, 2.5)
            for joint in range(2):
                i = 3*side + joint
                rate = sensor[11+9*side+3*joint]
                out[i] = (1.-release)*out[i] + release*np.clip(-12.*rate, -20., 20.)
        return True

    def catch_body(self, sensor, joints, out):
        """扫腿后看支点。双轮能接住就翻身，机腹先着地就从趴姿收轮。"""
        sim = self.sim
        rotation = sim.data.body("base_link").xmat.reshape(3, 3)
        angle = math.atan2(-rotation[2,0], rotation[2,2])
        wheel_loads = sim.wheel_loads()
        entry_angle = 1.30
        if self.side_fall and angle > 0.:
            # 侧撑滚到前置轮时，两腿会先后越过机身纵轴。按较低轮心的位置接住支点。
            lower_wheel_z = min(self.wheel_offsets(rotation)[:, 2])
            entry_angle = 1.40 if lower_wheel_z <= .016 else 1.22
        bank = abs(math.asin(np.clip(rotation[2, 1], -1., 1.)))
        lever_ready = bank < .35 and abs(angle) < entry_angle and min(wheel_loads) >= 26.
        belly_ready = (abs(out[6]) < .30 and abs(out[7]) < .40 and np.linalg.norm(sensor[4:7]) < 1.6
                       and sim._has_nonwheel_floor_contact())
        if not (lever_ready or belly_ready):
            return
        self.anchor = self.settled_xy.copy() if self.settled_xy is not None else sim.data.qpos[:2].copy()
        self.ground_z = max((c.pos[2] for c in sim.data.contact
                        if c.geom1 in sim.ground_geoms or c.geom2 in sim.ground_geoms), default=0.)
        if lever_ready:
            self.start_pitch = angle
            # 侧翻或横滚读数已被俯仰放大时，沿重力轴控制。翻转速度看轮轴实际倾斜程度。
            self.project_roll = self.side_fall or abs(out[6]) > .12
            if bank > .12:
                self.roll_rate = 1.10 if self.side_fall else .75
            else:
                self.roll_rate = .90 if self.side_fall and angle < 0. else .65
            self.begin("levering", joints)
        else:
            self.gather_wheels(rotation, joints)

    def recovery_step(self, sensor, joints, out):
        sim = self.sim
        if not self.continue_until_stop:
            origin = np.asarray(sim.last_reset["origin_qpos"][:2])
            if np.linalg.norm(sim.data.qpos[:2] - origin) > .38 or sim.data.time-sim.recovery_started_at > 15.:
                self.phase = "blocked"
                out[:6], out[34] = [0.]*6, -22.
                return True
        if self.phase != "standing":
            return False
        phase = int(out[34])
        if phase in (0, 11):
            return self.wait_for_contact(sensor, joints, out)
        if phase in (13, 14):
            self.catch_body(sensor, joints, out)
        return False

    def observe_recovery(self, sensor, out):
        sim = self.sim
        if int(out[34]) == 11:
            # 翻滚中的轮、髋先耗散已有动能。只在超速时施加反向扭矩。
            for side in range(2):
                for joint, offset in enumerate((11, 14, 17)):
                    velocity = sensor[offset+9*side]
                    cap, onset = (2.5, 6.) if joint == 2 else (16., 2.5)
                    if abs(velocity) > onset:
                        out[3*side+joint] = -math.copysign(min(cap,(abs(velocity)-onset)*2.), velocity)
            out[31] = 20.
        elif int(out[34]) in (12, 13, 14) and self.settled_xy is None:
            self.settled_xy = sim.data.qpos[:2].copy()
            vertical = sim.data.body("base_link").xmat.reshape(3, 3)[2]
            self.side_fall = abs(vertical[1]) > abs(vertical[0])

    def balance_step(self, sensor, command, out, joints):
        """趴下前制动和起身后交接都用站立控制器，期间不接收油门。"""
        sim = self.sim
        if self.phase != "standing":
            command[:] = [0., 0., 0.]
            sim.own_lib.OwnWbrSetDriveMode(sim.handle, 0)
        if self.phase == "braking":
            sim.own_lib.OwnWbrSetLegLength(sim.handle, .20)
        error = sim.own_lib.OwnWbrCommandStep(sim.handle, sensor, command, out)
        if self.from_fall and self.phase == "standing":
            self.observe_recovery(sensor, out)
        if error or out[34] < 0 or self.phase == "standing":
            return error
        still = np.linalg.norm(sim.data.qvel[:2]) < .10 and np.linalg.norm(sensor[4:7]) < .45
        if self.phase == "braking":
            if not self.requested:
                sim.own_lib.OwnWbrSetLegLength(sim.handle, sim.active_leg_length)
                self.clear()
            elif sim.data.time - self.started > 6.:
                self.phase = "blocked"
            elif (still and max(abs(out[12]-.20),abs(out[18]-.20)) < .014
                  and max(abs(out[13]),abs(out[19])) < .08
                  and int(out[29]) == 0 and sim.step_climb_phase in (0, 8)):
                self.anchor = sim.data.qpos[:2].copy()
                self.ground_z = self.wheel_ground(min)
                self.begin("lowering", joints)
        else:
            steady = still and max(abs(out[6]), abs(out[7])) < .085 and min(sim.wheel_loads()) >= 12.
            if self.held(steady, .50) and int(out[34]) == 0:
                sim.own_lib.OwnWbrSetLegLength(sim.handle, sim.active_leg_length)
                self.clear()
            elif (not self.from_fall or not self.continue_until_stop) and (
                    sim.data.time - self.started > 5. or
                    not self.from_fall and np.linalg.norm(sim.data.qpos[:2]-self.anchor) > .36):
                self.phase = "blocked"
            else:
                out[34] = 24
        if self.phase == "blocked":
            out[:6], out[34] = [0.]*6, -21.
        return 0

    def step(self, sensor, command, out):
        sim = self.sim
        joints = np.array([sensor[i] for i in (10, 13, 19, 22)])
        if self.from_fall and self.recovery_step(sensor, joints, out):
            return 0
        if self.phase == "standing" and self.requested and sim.own_ready:
            self.anchor = sim.data.qpos[:2].copy()
            self.begin("braking", joints)
        if self.phase in ("standing", "braking", "balancing"):
            return self.balance_step(sensor, command, out, joints)

        base = sim.data.body("base_link")
        rot = base.xmat.reshape(3, 3)
        roll = math.atan2(rot[2, 1], rot[2, 2])
        pitch = math.asin(float(np.clip(-rot[2, 0], -1., 1.)))
        yaw = math.atan2(rot[1, 0], rot[0, 0])
        out[:] = [0.] * len(out)
        out[6:9] = [roll, pitch, yaw]
        # 趴下、伸腿和起身期间都用实际轮轴位置显示腿长，不混用站姿设定值。
        offsets = self.wheel_offsets(rot)
        out[12], out[18] = np.hypot(offsets[:, 0], offsets[:, 2])
        out[33] = .5 * (out[12] + out[18])
        out[31] = 20.
        elapsed = float(sim.data.time) - self.started
        out[35] = elapsed
        driving = self.phase in ("prone", "stopping")
        tilt_limit = 1.5 if self.phase == "levering" else .95
        drifted = not self.from_fall and not driving and np.linalg.norm(sim.data.qpos[:2] - self.anchor) > .38
        timed_out = not driving and not (self.from_fall and self.continue_until_stop) and elapsed > 7.
        if drifted or timed_out or max(abs(roll), abs(pitch)) > tilt_limit:
            self.phase = "blocked"
        if self.phase == "blocked":
            out[34] = -21
            return 0
        loads = sim.wheel_loads()
        if self.phase in ("extending", "prone", "stopping"):
            self.crawl(sensor, command, out, joints, rot, pitch, offsets)
        elif self.phase == "levering":
            self.lever(rot, pitch, roll, loads, sensor, out)
        elif self.phase == "lifting":
            self.lift(rot, pitch, roll, loads, sensor, out)
        else:
            self.move_hips(rot, pitch, roll, loads, sensor, out, joints, offsets)
        return 0

    def raise_target(self, elapsed):
        """先折腿，再从轮子所在的一侧收回。伸腿结束后撤掉偏置，让两轮落回髋下。"""
        # 低重心底盘的前置轮少折一点，先接地制动，避免机腹导轮继续向前滑。
        fold = np.array([-1., 1., 1., -1.]) * (self.front_fold if self.front_wheels else .35)
        if elapsed < .60:
            return self.start_joints + fold
        swing = np.array([1., 1., -1., -1.]) * (-.45 if self.front_wheels else .45)
        unfold = min(1., max(0., elapsed - 3.7))
        center = min(1., max(0., elapsed - 4.7))
        return self.up + swing * (1.-center) + fold * (1.-unfold)

    def move_hips(self, rot, pitch, roll, loads, sensor, out, joints, offsets):
        """沿最短关节行程切换趴下、收腿和抬身准备姿态。"""
        sim = self.sim
        elapsed = sim.data.time - self.started
        supported = min(loads) >= 12.
        target = self.raise_target(elapsed) if self.phase == "raising" else self.down
        # 各髋走最近的等价角，避免自起后编码器已转过整圈时反向绕回。
        delta = (target - self.joints + math.pi) % (2*math.pi) - math.pi
        rate = 1.1 if supported and abs(pitch) < .45 else .65
        step = rate * sim.own_dt
        self.joints += np.clip(delta, -step, step)
        limit = 20.
        if self.phase == "raising" and (supported or sim._has_nonwheel_floor_contact()) and abs(pitch) < .45:
            limit = 32.
        out[31] = limit
        self.hips(sim.handle, sensor, (ctypes.c_float*4)(*self.joints), limit, out)
        forward = rot[:2, 0]
        speed = float(sim.data.qvel[:2] @ forward)
        error_x = float((self.anchor - sim.data.qpos[:2]) @ forward)
        wheel = float(np.clip(4.*pitch + 4.*(2.*error_x - speed), -2.5, 2.5))
        for side in range(2):
            omega = sensor[17+9*side]
            # 轮子承重后即可稳住位置，髋的提速仍等俯仰回到小角度。
            out[2+3*side] = ((-1 if side == 0 else 1)*wheel
                              if loads[side] >= 12. and abs(pitch) < self.traction_pitch
                              else float(np.clip(-.22*omega, -1., 1.)))
            if loads[side] < 20. or abs(pitch) > .45:
                for joint in range(2):
                    velocity = sensor[11+9*side+3*joint]
                    i = 3*side+joint
                    out[i] = self.brake(out[i], velocity, 2.5, 8., limit)
            i = 2+3*side
            out[i] = self.brake(out[i], omega, 6., .8, 2.5)
        if self.phase == "lowering":
            ready = (max(offsets[:, 0]) < -.19 and max(abs(delta)) < .06 and sim._has_nonwheel_floor_contact()
                     and abs(pitch) < .35 and abs(roll) < .2 and np.linalg.norm(sensor[4:7]) < .4)
            if self.held(ready, .30):
                self.hold_torque = [.5*(out[k]-out[k+1]) for k in (0, 3)]
                self.traction = 1.
                self.begin("extending", joints)
        elif self.phase == "folding":
            if max(abs(delta)) < .03 and max(abs(sensor[i]) for i in (11,14,20,23)) < .12:
                self.begin("raising", joints)
        elif self.phase == "raising":
            side_load, total_load, pitch_limit = (50., 110., .22) if self.front_wheels else (56., 138., .25)
            # 按收轮方向看较远的轮轴，已越过髋轴的轮子不用等它反向回来。
            reach = max(offsets[:, 0]) if self.front_wheels else -min(offsets[:, 0])
            if (reach < self.support_reach_m and self.carrying(loads, side_load, total_load)
                    and abs(pitch) < pitch_limit and abs(roll) < .12):
                self.begin("lifting", joints)
                self.anchor_z = float(sim.data.qpos[2])
        out[34] = {"lowering": 21, "extending": 22, "folding": 23, "raising": 23,
                   "lifting": 23, "balancing": 24}[self.phase]
