"""按选择的 A320 和 C140 假设复算模型与闭链。仅输出理论值，不生成电机零偏。"""
import hashlib
import json
import math
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'northstar_sim'))
import mechanism as m
import plant


def calculate():
    if not __debug__:
        raise SystemExit('请关闭 Python 优化模式')
    digest = hashlib.sha256((m.ROOT / m.CONFIG['source']).read_bytes()).hexdigest()
    assert digest == json.loads((m.ROOT / 'generated/transmission.json').read_text('utf8'))['urdf_sha256']
    guides = {}
    for joint in m.URDF.findall('joint'):
        name = joint.find('child').get('link')
        if name.startswith('guide'):
            z = np.fromstring(joint.find('origin').get('xyz'), sep=' ')[2] * 1000
            r = float(m.URDF.find(f"link[@name='{name}']/collision/geometry/cylinder").get('radius')) * 1000
            guides[name] = (z, r)
    hip_height = max(r-z for z, r in guides.values())
    down = hip_height - 1000*m.RADIUS
    model = plant.model(meshes=False, floating=True)
    data = mj.MjData(model)
    print('case,source,length_mm,hip_height_mm,wheel_radius_mm,x_forward_mm,d_down_mm,rear_deg,arm217_model_deg,arm117_model_deg,arm117_minus_217_deg')
    for label, length in [('A320',320), ('C140',140)]:
        angle = math.acos(down/length)
        x = -math.sqrt(length**2-down**2)
        q = m.pose(length/1000, angle)
        plant.place(model, data, length/1000, angle)
        assert plant.closure_error(model,data)<1e-6
        # plant 中的导轮位置按米舍入到小数点后 6 位，允许 1 µm 几何误差。
        assert abs(min(data.body(k).xpos[2]*1000-r for k,(_,r) in guides.items()))<1e-3
        for side in m.SIDES:
            h = data.body(side+'_arm217').xpos
            w = data.body(side+'_wheel').xpos
            assert abs(h[2]*1000-hip_height)<1e-5
            assert abs(w[2]-m.RADIUS)<1e-8
            assert np.allclose(1000*(w-h)[[0,2]], [x,-down], rtol=0,atol=1e-5)
        values = [length, hip_height, 1000*m.RADIUS, x, down, *map(math.degrees,
                  [angle,q['arm217'],q['arm117'],q['arm117']-q['arm217']])]
        print(label + ',model_only,' + ','.join(f'{v:.6f}' for v in values))


if __name__ == '__main__':
    calculate()
