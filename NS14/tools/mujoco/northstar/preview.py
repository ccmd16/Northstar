"""在悬空支架上演示两侧轮腿。直接打开 northstar_scene.xml 可运行自由底盘场景。"""
from pathlib import Path
import math
import time
import mujoco
import numpy as np

ROOT=Path(__file__).resolve().parent
NAMES=['left_arm217','left_arm117','left_wheel','right_arm217','right_arm117','right_wheel']

def leg_targets(left_swing=0.,right_swing=0.,left_bend=0.,right_bend=0.,left_speed=0.,right_speed=0.):
    """前摆取正值。每侧两个同轴输入共同摆腿，改变两者差值可屈伸。"""
    return [left_bend-left_swing, -left_bend-left_swing, left_speed,
            right_bend-right_swing, -right_bend-right_swing, right_speed]

def demo_targets(t):
    phase=t%8.
    swing=.44*math.sin(2*math.pi*(phase%4.)/4.)**3
    if phase<4.:
        return leg_targets(left_swing=swing,left_speed=2.)
    return leg_targets(right_swing=swing,right_speed=2.)

def load_bench():
    scene = (ROOT / 'northstar_scene.xml').read_text(encoding='utf-8')
    assets = {f'meshes/{p.name}': p.read_bytes() for p in (ROOT / 'meshes').iterdir() if p.is_file()}
    model = mujoco.MjModel.from_xml_string(scene, assets=assets)
    model.opt.gravity[:]=0
    floor=model.geom('floor')
    floor.pos[2]=-.4
    floor.contype[0]=floor.conaffinity[0]=0
    model.geom_sameframe[floor.id]=0
    data=mujoco.MjData(model)
    data.eq_active[model.equality('preview_stand').id]=1
    mujoco.mj_forward(model,data)
    return model,data

def drive(model,data,targets):
    for name,target in zip(NAMES,targets):
        joint=model.joint(name+'_joint')
        q=data.qpos[joint.qposadr[0]]
        v=data.qvel[joint.dofadr[0]]
        if name.endswith('wheel'):
            torque=.06*(target-v)+model.dof_damping[joint.dofadr[0]]*target
        else:
            torque=12*(target-q)-.35*v
        data.ctrl[model.actuator(name+'_torque').id]=np.clip(torque,-4,4)

def preview():
    import mujoco.viewer
    model,data=load_bench()
    manual=None
    def on_key(code):
        nonlocal manual
        key=chr(code).upper() if 0<=code<128 else ''
        if key=='R':
            manual=None
        elif key=='0':
            manual=(0.,0.)
        elif key in ('A','D','J','L'):
            left,right=manual or (0.,0.)
            left+=.08*((key=='A')-(key=='D'))
            right+=.08*((key=='J')-(key=='L'))
            manual=(np.clip(left,-.50,.50),np.clip(right,-.50,.50))
    with mujoco.viewer.launch_passive(model,data,key_callback=on_key) as viewer:
        viewer.cam.lookat[:]=[0,0,.245]
        viewer.cam.distance=.98
        viewer.cam.azimuth=-48
        viewer.cam.elevation=-21
        start=time.perf_counter()
        while viewer.is_running():
            end=time.perf_counter()-start
            while data.time<end:
                selected=manual
                drive(model,data,demo_targets(data.time) if selected is None else leg_targets(*selected))
                mujoco.mj_step(model,data)
            viewer.sync()
            time.sleep(1/90)

if __name__=='__main__':
    preview()

