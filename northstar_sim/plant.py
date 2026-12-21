"""Construct derived MJCF models with full URDF inertials and six CAD-inferred closures."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import brentq

import mechanism as kin
from mechanism import CONFIG, ROOT, URDF, SIDES, PINS, RADIUS, TRACK

SIM = CONFIG["simulation"]
GENERATED = ROOT / "generated"
MASS_NAMES = {"cad": "原包 18 kg", "single": "假设 3140.5 g 为单侧活动组",
              "pair": "假设 3140.5 g 为双侧活动组",
              "split": "每侧 3140.5 g，假设含两台机身固定的 943 g 关节电机"}
AXES = [side+"_"+name for side in SIDES for name in ("arm217", "arm117", "wheel")]
GAS_JOINTS = [s+"_spring_rod_joint" for s in SIDES]


def fmt(values):
    return " ".join(f"{float(v):.14g}" for v in values)


def get_mass_profile(profile):
    # A sensitivity experiment; never add component weights on top of an assembly mass.
    raw = json.loads((ROOT/"measurements.json").read_text(encoding="utf-8"))
    leg_kg = next(r["mass_g"] for r in raw["records"] if r["name"] == "腿") / 1000
    if profile=="split":
        # Lump the motor cases into the base budget. The relative CAD inertia
        # distribution is still approximate. Rotor inertia remains in armature.
        motor_kg=next(r["mass_g"] for r in raw["records"] if r["name"]=="8009p")/1000
        leg_kg-=SIM["approximated_hip_units_per_side"]*motor_kg
        if leg_kg<=0:raise ValueError("Assumed assembly has negative residual mass")
    masses = {l.get("name"): float(l.find("inertial/mass").get("value"))
              for l in URDF.findall("link") if l.find("inertial/mass") is not None}
    base = masses["base_link"]
    if profile not in MASS_NAMES:
        raise ValueError("Unknown mass profile")
    if profile != "cad":
        for side in SIDES:
            keys = [k for k in masses if k.startswith(side+"_")]
            total = sum(masses[k] for k in keys)
            wanted = leg_kg / (2 if profile=="pair" else 1)
            for k in keys:
                masses[k] *= wanted/total
            base -= wanted-total
        masses["base_link"] = base
    if min(masses.values()) <= 0:
        raise ValueError("Inconsistent mass assignment")
    return masses


def build_xml(profile="cad", floating=True, meshes=True, gas=0., friction=None, dt=None,compliant=False,native=False):
    if compliant and native:
        raise ValueError("select one contact model")
    if not np.isfinite(gas) or not 0 <= gas <= 600:
        raise ValueError("Gas value outside simulation sweep")
    src_hash = hashlib.sha256((ROOT/CONFIG["source"]).read_bytes()).hexdigest()
    if json.loads((GENERATED/"audit.json").read_text(encoding="utf-8"))["source_sha256"] != src_hash:
        raise ValueError("URDF changed, rebuild the import audit before generating a new model")
    m = ET.parse(GENERATED/"imported.xml").getroot()
    m.set("model", "northstar_"+profile+("_ground" if floating else "_bench"))
    compiler = m.find("compiler")
    compiler.set("inertiafromgeom", "false")
    compiler.set("autolimits", "true")
    ET.SubElement(m, "option", timestep=str(dt or SIM["timestep_s"]), solver="Newton",
                  iterations="45", tolerance="1e-10", integrator="implicitfast",
                  cone="elliptic", impratio="1" if native else "8", gravity="0 0 -9.81")
    ET.SubElement(m, "statistic", center="0 0 .27", extent="1.2")
    vis = ET.SubElement(m, "visual")
    ET.SubElement(vis, "global", offwidth="1440", offheight="1000", azimuth="135", elevation="-17", fovy="34")
    ET.SubElement(vis, "quality", shadowsize="2048", offsamples="4")
    ET.SubElement(vis, "headlight", ambient=".52 .54 .58", diffuse=".56 .56 .55", specular=".12 .12 .12")
    ET.SubElement(vis, "rgba", haze=".17 .26 .36 1")
    ET.SubElement(vis, "map", znear=".01", zfar="40", fogstart="1.7", fogend="6")
    asset = m.find("asset")
    if not meshes:
        for mesh in list(asset.findall("mesh")):
            asset.remove(mesh)
    else:
        ET.SubElement(asset, "texture", type="skybox", builtin="gradient", rgb1=".06 .105 .17",
                      rgb2=".25 .365 .45", width="256", height="1536")
        ET.SubElement(asset, "texture", type="2d", name="grid", builtin="checker",
                      rgb1=".15 .205 .255", rgb2=".145 .195 .245", mark="edge",
                      markrgb=".275 .355 .425", width="512", height="512")
        ET.SubElement(asset, "material", name="grid", texture="grid", texuniform="true",
                      texrepeat="3 3", reflectance="0", specular=".08", shininess=".12")
    world = m.find("worldbody")
    base = world.find("body[@name='base_link']")
    if floating:
        base.set("pos", "0 0 .22")
        base.insert(0, ET.Element("freejoint", name="base_free"))
    else:
        base.set("pos", "0 0 .47")
    floor = ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 .05", group="2",
                          contype="2", conaffinity="1", friction=".01 .002 .0001",
                          solref=".004 1", solimp=".97 .995 .001", condim="3")
    if meshes:
        floor.set("material", "grid")
        ET.SubElement(world, "light", name="sun", type="directional", pos="1 -1 2",
                      dir="-.4 .35 -1", diffuse=".72 .70 .65", specular=".25 .25 .25", castshadow="true")
        ET.SubElement(world, "light", type="directional", dir=".5 -.8 -.4", diffuse=".24 .31 .38",
                      specular=".1 .1 .1", castshadow="false")
    eq = ET.SubElement(m, "equality")
    act = ET.SubElement(m, "actuator")
    sensors = ET.SubElement(m, "sensor")
    ET.SubElement(base, "site", name="imu", pos="0 0 0", size=".003", group="4", rgba="0 0 0 0")
    for typ in ("gyro", "accelerometer"):
        ET.SubElement(sensors, typ, name=typ, site="imu")
    ET.SubElement(sensors, "framequat", name="attitude", objtype="site", objname="imu")
    assigned = get_mass_profile(profile)
    for body in base.iter("body"):
        name = body.get("name")
        if name in kin.REL:
            body.set("pos", fmt(kin.REL[name]))
        if name in assigned:
            old = URDF.find(f"link[@name='{name}']/inertial")
            i = body.find("inertial")
            i.attrib.clear()
            i.set("mass", str(assigned[name]))
            i.set("pos", old.find("origin").get("xyz"))
            scale = assigned[name]/float(old.find("mass").get("value"))
            tensor = old.find("inertia")
            i.set("fullinertia", fmt(scale*float(tensor.get(a)) for a in ("ixx","iyy","izz","ixy","ixz","iyz")))
        for geom in list(body.findall("geom")):
            if geom.get("type") == "mesh":
                if not meshes:
                    body.remove(geom)
                continue
            # Geometric surrogates overlap at pin joints. Ground contacts remain enabled.
            geom.set("group", "0")
            geom.set("contype", "1")
            geom.set("conaffinity", "2")
            if name.endswith("_wheel"):
                mu = SIM["friction"] if friction is None else friction
                geom.set("friction", fmt([mu, .003, .0001]))
                geom.set("size", fmt([RADIUS, .0125]))
                geom.set("priority", "1")
                geom.set("condim", "3")
                if not native:
                    ref=SIM["wheel_contact"]["compliant_s" if compliant else "stiff_s"]
                    geom.set("solref", fmt([ref,1]))
                    geom.set("solimp", ".97 .995 .001")
        joint = body.find("joint")
        if joint is None:
            continue
        if name.startswith("guide_"):
            # Keep collision shapes and their mass. Passive guide rotation is retained.
            joint.set("armature", "0.0000001")
        elif name.endswith("_wheel"):
            joint.set("damping", "0.002")
            joint.set("armature", str(SIM["wheel_armature_kgm2"]))
        elif name.endswith(("_arm217", "_arm117")):
            joint.set("damping", "0.10")
            joint.set("armature", str(SIM["hip_armature_kgm2"]))
        elif name.endswith("_spring_rod"):
            joint.set("range", fmt(kin.STROKE))
            joint.set("axis", URDF.find(f"joint[@name='{name}_joint']/axis").get("xyz"))
            joint.set("damping", "6")
            joint.set("solreflimit", ".004 1")
        else:
            joint.set("damping", ".012")
    for side in SIDES:
        for pin, a, b in PINS:
            pair = []
            for member in (a, b):
                body = base.find(f".//body[@name='{side}_{member}']")
                site = f"{side}_{pin}_{member}"
                ET.SubElement(body, "site", name=site, pos=fmt(kin.pin_local(side, pin, member)),
                              size=".0035", group="3", rgba="1 .44 .08 1")
                pair.append(site)
            ET.SubElement(eq, "connect", name=side+"_"+pin, site1=pair[0], site2=pair[1],
                          solref=".0025 1", solimp=".998 .9999 .0005")
    for axis in AXES:
        is_wheel = axis.endswith("_wheel")
        cap = (SIM["wheel_output_limit_nm"]*SIM["wheel_extra_reduction"]*SIM["wheel_efficiency"]
               if is_wheel else SIM["joint_output_limit_nm"])
        ET.SubElement(act, "motor", name=axis+"_drive", joint=axis+"_joint", gear="1",
                      ctrlrange=fmt([-cap,cap]), forcerange=fmt([-cap,cap]))
        for kind in ("jointpos", "jointvel"):
            ET.SubElement(sensors, kind, name=f"{axis}_{kind}", joint=axis+"_joint")
    # An internal constant load on each slide. No force is applied to the world or base.
    # Native actuator bias models a passive constant load even with ctrl[:] == 0.
    if gas > 0:
        for joint in GAS_JOINTS:
            ET.SubElement(act, "general", name=joint+"_gas", joint=joint, gainprm="0",
                          biastype="affine", biasprm=fmt([gas,0,0]))
    ET.indent(m)
    return ET.tostring(m, encoding="unicode")


def compile_xml(xml):
    # The native Windows loader does not reliably handle the workspace's Unicode path.
    assets = {}
    if '<mesh ' in xml:
        assets = {"../source/meshes/"+p.name: p.read_bytes() for p in (ROOT/"source/meshes").glob("*.obj")}
    return mj.MjModel.from_xml_string(xml, assets)


def model(profile="cad", floating=True, meshes=False, **kw):
    return compile_xml(build_xml(profile, floating, meshes, **kw))


def place(m, d, length, leg_angle, pitch=0., clearance=0.):
    mj.mj_resetData(m, d)
    q = kin.pose(length,leg_angle)
    for side in SIDES:
        for name in kin.NAMES:
            d.joint(f"{side}_{name}_joint").qpos[0] = q[name]
    if m.body("base_link").jntnum[0]:
        d.qpos[:3] = [length*np.sin(leg_angle+pitch), 0., RADIUS+length*np.cos(leg_angle+pitch)+clearance]
        d.qpos[3:7] = [np.cos(pitch/2),0.,np.sin(pitch/2),0.]
    mj.mj_forward(m, d)


def equilibrium(m, length):
    d = mj.MjData(m)
    def error(a):
        place(m,d,length,a)
        return d.subtree_com[m.body("base_link").id,0] - d.xpos[m.body("left_wheel").id,0]
    return brentq(error,-.8,.8,xtol=1e-13)


def closure_error(m, d):
    return np.max(np.linalg.norm(d.site_xpos[m.eq_obj1id]-d.site_xpos[m.eq_obj2id],axis=1))


def export(profile="cad", gas=0.):
    """Write a portable closed mechanism and an explicit, balanced-geometry reset key."""
    for floating, label in ((True, "ground"),(False,"bench")):
        root = ET.fromstring(build_xml(profile, floating, meshes=True,gas=gas))
        m = model(profile, floating,gas=gas)
        d = mj.MjData(m)
        l = SIM["default_length_m"]
        place(m,d,l,equilibrium(m,l) if floating else 0.)
        keys = ET.SubElement(root, "keyframe")
        ET.SubElement(keys, "key", name="home", qpos=fmt(d.qpos))
        ET.indent(root)
        text = ET.tostring(root, encoding="unicode")
        full = compile_xml(text)
        assert full.nq == m.nq and full.neq == 6
        (GENERATED/f"northstar_{label}.xml").write_text(text,encoding="utf-8")
