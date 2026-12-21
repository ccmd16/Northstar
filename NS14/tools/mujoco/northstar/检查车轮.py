"""北极星车轮检查，使用本目录里的整车物理场景和真实接触。"""
from pathlib import Path
from xml.etree import ElementTree as ET
from collections import Counter
import math
import numpy as np
import mujoco as mj
from preview import drive, leg_targets

ROOT = Path(__file__).resolve().parent
SIDES = ('left', 'right')
DIRECTIONS = (1, -1)


def make_scene(root, assets):
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'), assets=assets)


def warning_free(data):
    if np.any(data.warning.number) or not np.isfinite(data.qpos).all():
        raise RuntimeError('仿真出现数值警告或无效位置')


def contact_count(data, pair):
    return sum({c.geom1, c.geom2} == pair for c in data.contact)


def check_drives(model, capture=None):
    model.opt.gravity[:] = 0
    floor = model.geom('floor')
    floor.contype[0] = floor.conaffinity[0] = 0
    results = []
    for side, other in (SIDES, SIDES[::-1]):
        motor = model.actuator(side + '_wheel_torque').id
        joint = model.joint(side + '_wheel_joint')
        other_joint = model.joint(other + '_wheel_joint')
        for sign in DIRECTIONS:
            d = mj.MjData(model)
            d.eq_active[model.equality('preview_stand').id] = 1
            mj.mj_forward(model, d)
            peak_idle = 0.0
            if capture is not None and side == 'left':
                capture('drive', sign, d)
            for k in range(1000):
                speed = d.qvel[joint.dofadr[0]]
                d.ctrl[motor] = np.clip(.06 * (sign * 5 - speed) + model.dof_damping[joint.dofadr[0]] * sign * 5, -4, 4)
                mj.mj_step(model, d)
                peak_idle = max(peak_idle, abs(d.qvel[other_joint.dofadr[0]]))
                if capture is not None and side == 'left' and (k + 1) % 10 == 0:
                    capture('drive', sign, d)
            warning_free(d)
            angle = math.degrees(d.qpos[joint.qposadr[0]])
            speed = d.qvel[joint.dofadr[0]]
            if abs(speed - sign * 5) > .15 or sign * angle < 200 or peak_idle > .15:
                raise RuntimeError(f'{side} 驱动轮独立转动未通过')
            results.append((side, sign, angle, speed, peak_idle))
    return results


def add_pad(root):
    root.find('option').set('gravity', '0 0 0')
    floor = root.find("worldbody/geom[@name='floor']")
    floor.set('contype', '0')
    floor.set('conaffinity', '0')
    pad = ET.SubElement(root.find('worldbody'), 'body', name='test_slide', pos='0 0 -2')
    ET.SubElement(pad, 'joint', name='test_x', type='slide', axis='1 0 0', damping='0', armature='0')
    ET.SubElement(pad, 'inertial', pos='0 0 0', mass='.25', diaginertia='.001 .001 .001')
    ET.SubElement(pad, 'geom', name='pad', type='box', size='.012 .001 .001', contype='1', conaffinity='2', friction='.8 .005 .0001')
    ET.SubElement(root.find('actuator'), 'velocity', name='belt', joint='test_x', kv='120')


def check_guides(model, capture=None):
    names = [model.body(i).name for i in range(model.nbody) if model.body(i).name.startswith('guide_')]
    if len(names) != 38:
        raise RuntimeError(f'导轮数量异常，读取到 {len(names)} 个')
    belt = model.actuator('belt').id
    rail = model.body('test_slide')
    start = mj.MjData(model)
    mj.mj_forward(model, start)
    readings = []
    for name in names:
        joint = model.joint(name + '_joint')
        if joint.id in model.actuator_trnid[:, 0]:
            raise RuntimeError(f'{name} 应为无电机的导轮')
        wheel = model.geom('contact_' + name)
        pair = {wheel.id, model.geom('pad').id}
        radius = wheel.size[0]
        rail.pos[:] = start.geom(wheel.id).xpos + [0, 0, -radius - .001 + .00012]
        for sign in DIRECTIONS:
            d = mj.MjData(model)
            d.eq_active[model.equality('preview_stand').id] = 1
            d.ctrl[belt] = .04 * sign
            mj.mj_forward(model, d)
            touches = 0
            if capture is not None and name == 'guide_outer_01':
                capture('guide', sign, d)
            for k in range(180):
                mj.mj_step(model, d)
                touches += bool(contact_count(d, pair))
                if capture is not None and name == 'guide_outer_01' and (k + 1) % 2 == 0:
                    capture('guide', sign, d)
            warning_free(d)
            angle = math.degrees(d.qpos[joint.qposadr[0]])
            if -sign * angle < 5.7 or touches < 50 or np.count_nonzero(np.delete(d.ctrl, belt)):
                raise RuntimeError(f'{name} 的摩擦带动检查未通过')
            readings.append((name, round(2000 * radius), sign, angle, touches))
    return readings


def check_ground(model):
    readings = []
    floor = model.geom('floor').id
    for sign in (0, 1, -1):
        d = mj.MjData(model)
        mj.mj_forward(model, d)
        if d.eq_active[model.equality('preview_stand').id]:
            raise RuntimeError('落地试验不能固定车架')
        for _ in range(500):
            drive(model, d, leg_targets())
            mj.mj_step(model, d)
        mj.mj_forward(model, d)
        x0 = d.body('base_link').xpos[0]
        a0 = [d.qpos[model.joint(s + '_wheel_joint').qposadr[0]] for s in SIDES]
        touches = [0, 0]
        for _ in range(600):
            drive(model, d, leg_targets(left_speed=3*sign, right_speed=3*sign))
            mj.mj_step(model, d)
            for i, side in enumerate(SIDES):
                touches[i] += bool(contact_count(d, {floor, model.geom('contact_' + side + '_wheel').id}))
        mj.mj_forward(model, d)
        angles = [math.degrees(d.qpos[model.joint(s + '_wheel_joint').qposadr[0]]-a) for s, a in zip(SIDES, a0)]
        warning_free(d)
        readings.append((sign, 1000*(d.body('base_link').xpos[0]-x0), *angles, *touches))
    drift = readings[0][1]
    for sign, distance, left, right, left_contact, right_contact in readings[1:]:
        if min(left_contact, right_contact) < 300 or min(sign*left, sign*right) < 5 or sign*(distance-drift) < 10:
            raise RuntimeError('落地试验未达到接地、转角或相对位移条件')
    return readings


def run(capture=None):
    root = ET.parse(ROOT / 'northstar_scene.xml').getroot()
    assets = {p.relative_to(ROOT).as_posix(): p.read_bytes() for p in (ROOT/'meshes').glob('*.obj')}
    scene = make_scene(root, assets)
    imported = mj.MjModel.from_xml_string((ROOT/'northstar.urdf').read_text('utf-8'), assets=assets)
    mass = mj.mj_getTotalmass(scene)
    if abs(mass-mj.mj_getTotalmass(imported)) > 1e-6:
        raise RuntimeError('URDF 和物理场景的质量不一致')
    if abs(scene.opt.timestep-.001)>1e-10:
        raise RuntimeError('当前检查按 1 毫秒步长设计')
    ground = check_ground(scene)
    drives = check_drives(scene, capture)
    add_pad(root)
    guides = check_guides(make_scene(root, assets), capture)
    return mass, ground, drives, guides


def report(data):
    mass, ground, drives, guides = data
    print(f'仿真整车质量 {mass:.3f} kg')
    for side, sign, angle, speed, idle in drives:
        print(f'驱动轮 {side:5s} 目标 {sign*5:+d} rad/s，末速 {speed:+.3f} rad/s，转角 {angle:+.1f}°，另一轮峰值 {idle:.3f} rad/s')
    by_diameter = Counter(row[1] for row in guides)
    print('导轮直径及数量', {d: n//2 for d,n in sorted(by_diameter.items())})
    angles = [abs(row[3]) for row in guides]
    print(f'{len(guides)} 次导轮双向摩擦检查通过，转角绝对值 {min(angles):.1f}° 至 {max(angles):.1f}°')
    for sign, dx, left, right, lc, rc in ground:
        print(f'落地 0.6 s，指令 {3*sign:+d} rad/s，车身 X 位移 {dx:+.1f} mm，左右轮转角 {left:+.1f}° / {right:+.1f}°，着地步数 {lc} / {rc}（共 600 步）')


if __name__ == '__main__':
    report(run())

