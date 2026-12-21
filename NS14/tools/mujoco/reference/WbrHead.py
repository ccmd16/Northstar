"""北极星上装的两轴随动和无头底盘配置。两版共用原有轮腿和六路驱动。"""
from functools import lru_cache
import math
from xml.etree import ElementTree as ET

import numpy as np


def chassis_profile(cfg):
    """实称的是整个未装齐的底盘，不能用整车差值反推头部质量。"""
    cfg["mass_kg"] = cfg["chassis_mass_kg"]
    balance = cfg["balance"]
    support = balance["support_n"] - (cfg["complete_mass_kg"] - cfg["mass_kg"]) * 9.80665 / 2
    balance["tp0"] *= support / balance["support_n"]
    balance["support_n"] = support
    cfg["assumptions"] = ("未装齐底盘含腿轮共 14 千克，保留原轮腿质量。车架纵向重心沿用整车基体估计，"
                          "横向及高度暂取两髋中点，转动惯量按底盘外包盒估算，待实测。")


def configure_head(root, base, cfg):
    # 固定子体只改变外观和接触位置。原整车的合并惯量保持不变，不虚构两个电机及其质量。
    bare = cfg["chassis_only"]
    if bare:
        inertia = base.find("inertial")
        mass = float(inertia.get("mass")) - (cfg["complete_mass_kg"] - cfg["mass_kg"])
        x, y, z = map(float, base.find("geom[@name='contact_base_link']").get("size").split())
        moments = [mass * (a*a + b*b) / 3 for a, b in ((y, z), (x, z), (x, y))]
        inertia.set("mass", str(mass))
        inertia.set("pos", inertia.get("pos").split()[0] + " 0 0")
        inertia.set("fullinertia", " ".join(map(str, moments)) + " 0 0 0")
    else:
        neck = ET.SubElement(base, "body", name="head_yaw")
        head = ET.SubElement(neck, "body", name="head_pitch")

    for geom in base.findall("geom"):
        name = geom.get("name", "")
        lower = name.startswith(("visual_gooseneck_", "contact_base_link_neck_", "visual_gimbal_exterior_trim",
                                 "visual_gimbal_exterior_alloy"))
        upper = name.startswith(("visual_gimbal_exterior_", "visual_computer_case_",
                                 "contact_base_link_housing", "contact_base_link_computer_cover"))
        if lower or upper:
            base.remove(geom)
            if not bare:
                (neck if lower else head).append(geom)
    if bare:
        assets = root.find("asset")
        used = {g.get("mesh") for g in root.iter("geom")}
        for mesh in assets.findall("mesh"):
            if mesh.get("name") not in used:
                assets.remove(mesh)


@lru_cache(maxsize=4)
def separate_obj(source, count, ranges):
    """原导出按材质合并多个零件。只在内存中按装配分组拆面，保留面序、顶点和法线。"""
    lines = source.splitlines(keepends=True)
    vertices = [line for line in lines if line.startswith(b"v ")]
    normals = [line for line in lines if line.startswith(b"vn ")]
    faces = b" ".join(line[2:] for line in lines if line.startswith(b"f "))
    indices = np.fromstring(faces.replace(b"//", b" "), dtype=np.int32, sep=" ")
    if normals:
        if len(normals) != len(vertices) or not np.array_equal(indices[::2], indices[1::2]):
            raise ValueError("上装网格的法线索引已改变，请更新装配分组")
        indices = indices[::2]
    triangles = indices.reshape(-1, 3) - 1
    if len(triangles) != count:
        raise ValueError("上装网格的面数已改变，请更新装配分组")
    moving = np.zeros(count, dtype=bool)
    for start, end in ranges:
        moving[start:end] = True

    def part(selected):
        used, local = np.unique(triangles[selected].ravel(), return_inverse=True)
        data = bytearray(b"".join(vertices[i] for i in used))
        if normals:
            data.extend(b"".join(normals[i] for i in used))
        fmt = b"f %d//%d %d//%d %d//%d\n" if normals else b"f %d %d %d\n"
        rows = (local+1).reshape(-1, 3)
        if normals:
            rows = rows.repeat(2, axis=1)
        data.extend(b"".join(fmt % tuple(row) for row in rows.tolist()))
        return bytes(data)

    return part(~moving), part(moving)


def separate_head_meshes(root, meshdir, assets, cfg):
    head = root.find(".//body[@name='head_pitch']")
    for name, group in cfg.get("head_pitch_faces", {}).items():
        geom = root.find(f".//geom[@mesh='{name}']")
        if geom is None:
            continue
        mesh = root.find(f"asset/mesh[@name='{name}']")
        file = (meshdir / mesh.get("file")).as_posix()
        assets[file], moving = separate_obj(assets[file], group["count"], tuple(map(tuple, group["ranges"])))
        if head is not None:
            upper = name + "_pitch"
            assets[(meshdir / (upper + ".obj")).as_posix()] = moving
            ET.SubElement(root.find("asset"), "mesh", dict(mesh.attrib, name=upper, file=upper + ".obj"))
            ET.SubElement(head, "geom", dict(geom.attrib, name="visual_" + upper, mesh=upper))


class WbrHead:
    def __init__(self, model, pivot):
        self.neck = model.body("head_yaw")
        self.head = model.body("head_pitch")
        self.pivot = pivot
        self.angles = (0., 0.)

    def pose(self, yaw, pitch):
        if (yaw, pitch) == self.angles:
            return
        self.angles = yaw, pitch
        # 装配轴承在车身 Z 轴上。上仰绕横轴负方向，转动前后保持俯仰孔心不动。
        self.neck.quat[:] = (math.cos(yaw/2), 0., 0., math.sin(yaw/2))
        self.head.quat[:] = (math.cos(pitch/2), 0., -math.sin(pitch/2), 0.)
        x, _, z = self.pivot
        c, s = math.cos(pitch), math.sin(pitch)
        self.head.pos[:] = (x*(1-c) + z*s, 0., z*(1-c) - x*s)
