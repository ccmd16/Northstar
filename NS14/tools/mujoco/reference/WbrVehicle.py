"""按车型配置把 CAD 场景的轴、传感器和气弹簧接到已有 WBR 仿真接口。"""
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco

from RunWbr import MOTORS
from WbrHead import chassis_profile, configure_head, separate_head_meshes
from WbrGuideRollers import register_guide_rollers
from WbrKneeRange import register_knee_range
from WbrLinkCollision import register_link_collision
from WbrTerrain import apply_terrain


class WbrVehicle:
    def __init__(self, path, *, chassis_only=False):
        self.path = Path(path).resolve()
        self.config = json.loads(self.path.read_text(encoding="utf-8-sig"))
        cfg = self.config
        if cfg.get("controller_profile") not in (None, "northstar"):
            raise ValueError("未知车型控制参数组")
        if cfg.get("controller_profile") == "northstar":
            cfg.update(complete_mass_kg=cfg["mass_kg"], chassis_only=chassis_only)
            cfg["body_profile"] = cfg.pop("body_profiles")["chassis" if chassis_only else "complete"]
            if chassis_only:
                chassis_profile(cfg)
        elif chassis_only:
            raise ValueError("此车型没有无头底盘配置")
        self.scene = self.path.parent / cfg["scene"]
        self.signs = dict(zip(cfg["motors"], cfg["axis_signs"], strict=True))
        if len(self.signs) != 6 or any(value not in (-1, 1) for value in self.signs.values()):
            raise ValueError("车型需要六个独立的电机轴，每个方向取 +1 或 -1")
        geom = cfg["leg_geometry_m"]
        upper_x, upper_z = cfg["gas_upper_xz_m"]
        lower_x, lower_z = cfg["gas_lower_xz_m"]
        back = cfg["encoder_back_rad"]
        self.constants = dict(zip(("L1", "L2", "L3", "L4"), geom, strict=True))
        self.constants.update(FRONT=cfg["encoder_front_rad"], BACK=back, TRACK=cfg["track_m"],
            MOUNT_UPPER=math.hypot(upper_x, upper_z), MOUNT_LOWER=math.hypot(lower_x, lower_z),
            MOUNT_ANGLE=math.remainder(math.atan2(-upper_z,upper_x) + back, 2*math.pi),
            WHEEL_DAMPING=cfg["drive_joint_physics"]["wheel"]["damping"],
            WHEEL_FRICTION=cfg["drive_joint_physics"]["wheel"]["frictionloss"])
        if "body_profile" in cfg:
            body = cfg["body_profile"]
            self.constants.update(CLIMB_REACH=body["climb_reach_m"], CLIMB_LEAD=body["climb_lead_s"])
        if not all(math.isfinite(v) for v in self.constants.values()):
            raise ValueError("车型几何或轮轴参数含非有限值")
        if not all(math.isfinite(v) and v > 0 for v in (*geom, cfg["track_m"], cfg["wheel_radius_m"])):
            raise ValueError("车型尺寸必须为正的有限数")
        if cfg["balance"]["radius_m"] != cfg["wheel_radius_m"]:
            raise ValueError("平衡控制与车型的轮半径不一致")

    def profile(self, reference):
        values = dict(reference)
        values.update(self.config["balance"])
        values["qpos"] = []
        return values

    def standing_pose(self, model):
        q = model.qpos0.copy()
        q[2] = self.config["standing_z_m"]
        for side in ("left", "right"):
            for part, value in self.config["standing_joints_rad_or_m"].items():
                name = f"{side}_{part}_joint"
                q[model.joint(name).qposadr[0]] = self.signs.get(name, 1) * value
        return q

    def load_model(self, *, terrain, noslip_iterations, enabled=True, knee_range=None, **_):
        from WbrGasSpring import register_gas_springs
        cfg = self.config
        knee_range = knee_range or cfg.get("knee_range", "stop180")
        root = ET.parse(self.scene).getroot()
        bodies = {b.get("name"): b for b in root.iter("body")}
        if "head_pitch_pivot_m" in cfg:
            configure_head(root, bodies["base_link"], cfg)
        for before, after in zip(cfg["wheels"], ("lwlink", "rwlink"), strict=True):
            bodies[before].set("name", after)
            for element in root.iter():
                for field in ("body1", "body2", "body"):
                    if element.get(field) == before:
                        element.set(field, after)
        sensors = root.find("sensor")
        if sensors is None:
            sensors = ET.SubElement(root, "sensor")
        ET.SubElement(bodies["base_link"], "site", name="imu", size=".001", rgba="0 0 0 0")
        ET.SubElement(sensors, "framequat", name="imu_quat", objtype="site", objname="imu")
        ET.SubElement(sensors, "gyro", name="imu_gyro", site="imu")
        ET.SubElement(sensors, "accelerometer", name="imu_accel", site="imu")
        motors = {n.get("joint"): n for n in root.findall("actuator/motor")}
        for canonical, joint in zip(MOTORS, cfg["motors"], strict=True):
            actuator = motors[joint]
            actuator.set("name", canonical+"_actuator")
            limit = "5.2" if "wheel" in canonical else "40"
            axis = root.find(f".//joint[@name='{joint}']")
            physics = cfg["drive_joint_physics"]["wheel" if "wheel" in canonical else "hip"]
            for field in ("armature", "damping", "frictionloss"):
                value = float(physics[field])
                if not math.isfinite(value) or value < 0:
                    raise ValueError(f"无效的电机轴参数 {field}")
                axis.set(field, str(value))
            axis.set("axis", " ".join(str(self.signs[joint]*float(v)) for v in axis.get("axis").split()))
            for attr in ("ctrlrange", "forcerange"):
                actuator.set(attr, "-"+limit+" "+limit)
            actuator.set("ctrllimited", "true")
            actuator.set("forcelimited", "true")
            ET.SubElement(sensors, "jointpos", name=canonical+"_pos", joint=joint)
            ET.SubElement(sensors, "jointvel", name=canonical+"_vel", joint=joint)
            ET.SubElement(sensors, "actuatorfrc", name=canonical+"_tor", actuator=canonical+"_actuator")
        for kind in ("upper","lower"):
            x,z = cfg[f"gas_{kind}_xz_m"]
            for side, body in zip(("left","right"), cfg[f"gas_{kind}_body"], strict=True):
                ET.SubElement(bodies[body], "site", name=f"{side}_gas_{kind}",
                              pos=f"{x} 0 {z}", size=".001", rgba="0 0 0 0")
        stops = cfg.get("knee_stops")
        if stops is not None:
            limits = stops["range_rad"][knee_range]
            for side in ("left", "right"):
                knee = root.find(f".//joint[@name='{side}_{stops['joint']}']")
                knee.set("limited", "true")
                knee.set("range", " ".join(map(str, limits)))
                slide = root.find(f".//joint[@name='{side}_{stops['slide']}']")
                for joint in (knee, slide):
                    joint.set("solreflimit", ".002 1")
                    joint.set("solimplimit", ".999 .9999 .001 .5 2")
            for closure in root.findall("equality/connect"):
                closure.set("solimp", ".999 .9999 .001 .5 2")
        keys = root.find("keyframe")
        if keys is None:
            keys = ET.SubElement(root, "keyframe")
        if keys.find("key[@name='home']") is None:
            ET.SubElement(keys, "key", name="home")
        compiler = root.find("compiler")
        meshdir = Path(compiler.get("meshdir", "")) if compiler is not None else Path()
        assets = {(meshdir/node.get("file")).as_posix(): (self.scene.parent/meshdir/node.get("file")).read_bytes()
                  for node in root.findall("asset/mesh")}
        separate_head_meshes(root, meshdir, assets, cfg)
        spec = mujoco.MjSpec.from_string(ET.tostring(root,encoding="unicode"),assets=assets)
        spec.option.noslip_iterations = noslip_iterations
        apply_terrain(spec, terrain, rmul_entry=cfg.get("controller_profile") == "northstar")
        self.prepare_spec(spec, terrain)
        # MuJoCo 编译第二个场景时不能进入首个场景的 Python 被动力回调。
        callback = mujoco.get_mjcb_passive()
        try:
            if callback is not None:
                mujoco.set_mjcb_passive(None)
            model = spec.compile()
        finally:
            if callback is not None:
                mujoco.set_mjcb_passive(callback)
        if abs(mujoco.mj_getTotalmass(model)-cfg["mass_kg"]) > .001:
            raise ValueError("车型配置与已编译的 CAD 整车质量不一致")
        if [model.actuator(i).name for i in range(model.nu)] != [n+"_actuator" for n in MOTORS]:
            raise ValueError("车型电机顺序与原控制器接口不一致")
        count = sum(model.geom(i).name.startswith(cfg["roller_prefix"]) for i in range(model.ngeom))
        register_guide_rollers(model, dict(mode="passive", roller_count=count))
        register_knee_range(model, dict(mode=knee_range if stops else "CAD", source=self.scene.name,
                                       range_rad=limits if stops else None))
        register_link_collision(model, dict(enabled=True, method="CAD独立碰撞体"))
        register_gas_springs(model, cfg["gas_force_n"] if enabled else 0.0)
        return model

    def prepare_spec(self, spec, terrain):
        """给车型专用离线用例留出编译前调整入口；正式车型默认不改场景。"""
        del spec, terrain
