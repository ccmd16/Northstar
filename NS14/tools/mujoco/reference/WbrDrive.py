"""两轮底盘的视线跟随和自转行驶。只产生纵向速度、偏航角速度指令。"""
import math


class WbrDrive:
    def __init__(self, cfg, dt):
        self.dt = dt
        self.spin_rate = cfg["spin_rate_radps"]
        self.bare = cfg["chassis_only"]
        self.response = cfg["spin_response"]
        self.drive_lag = cfg["body_profile"]["drive_lag_s"]
        self.pitch_range = tuple(map(math.radians, cfg["head_pitch_range_deg"]))
        self.reset()

    def reset(self):
        self.heading = None
        self.pitch = 0.
        self.spinning = False
        self.axial = 0.

    @staticmethod
    def validate(look):
        if (not isinstance(look, list) or len(look) != 2 or
                any(type(value) not in (int, float) for value in look) or
                not (-180 <= look[0] <= 180 and -90 <= look[1] <= 90)):
            raise ValueError("无效的鼠标方向")
        return tuple(map(math.radians, look))

    @property
    def look_deg(self):
        if self.heading is None:
            return None
        return [math.degrees(self.heading), math.degrees(self.pitch)]

    def angles(self, imu_rotation):
        if self.heading is None:
            return 0., 0.
        # 把世界视线转到惯导坐标，转弯时的侧倾和加减速引起的点头不会带跑视线。
        level = math.cos(self.pitch)
        direction = (level * math.cos(self.heading), level * math.sin(self.heading), math.sin(self.pitch))
        x, y, z = imu_rotation.T @ direction
        pitch = math.atan2(z, math.hypot(x, y))
        # 相机可以继续俯看地面，上装只转到装配允许的位置。
        lo, hi = self.pitch_range
        return math.atan2(y, x), min(hi, max(lo, pitch))

    def step(self, keys, look, speed, turn, feedback, crawl_rate, follow_ref):
        crawl = crawl_rate is not None
        # 航向来自上个控制周期的惯导反馈。Shift 刚按下时固定视线，不能跟着车身一圈圈重置。
        yaw = feedback[8]
        if look is not None:
            self.heading, self.pitch = look
        self.spinning = "shift" in keys
        forward = ("w" in keys) - ("s" in keys)
        if not self.spinning:
            self.axial = feedback[26] if follow_ref else feedback[10]
            # 站立控制器已经在跟踪偏航参考。外环只推进参考，避免叠加两次跟随误差。
            ref = feedback[27] if follow_ref else yaw
            error = math.remainder(self.heading - ref, math.tau) if self.heading is not None else 0.
            # 着地后需要克服静摩擦。站立时只消掉单精度积分末位留下的微小角差。
            if abs(error) < math.radians(1.2 if crawl else .01):
                return speed * forward, 0.
            rate = (40. if crawl else 4.) * abs(error)
            return speed * forward, math.copysign(min(turn, rate), error)
        if self.heading is None:
            self.heading = yaw
        left = ("a" in keys) - ("d" in keys)
        direction = self.heading + math.atan2(left, forward)
        demand = speed if forward or left else 0.
        response = self.response
        if crawl:
            # 机腹着地后导轮会横滑，实测转速低于差速指令。用陀螺仪决定何时换向。
            response = response["crawl"]
            rate = response["spin_rate_radps"]
            phase_rate = crawl_rate
            lag = response["lag_s"]
        else:
            rate = phase_rate = self.spin_rate
            length = (feedback[12] + feedback[18]) * .5
            lag = self.drive_lag + response["lag_per_m"] * (length - response["reference_length_m"])
        tau = demand / response["reversal_accel_mps2"]
        return self.project(demand, yaw - direction, phase_rate, lag, tau), rate

    def project(self, demand, angle, rate, lag, tau):
        # 在目标方向附近向前，转过半圈后向后，两段弧线在目标方向上的位移相加。
        # 平滑换向，同时补偿滤波和轮腿平衡响应的相位滞后。
        phase = rate * lag + math.atan(rate * tau)
        target = demand * math.cos(angle + phase)
        self.axial += (target - self.axial) * self.dt / (tau + self.dt)
        return self.axial
