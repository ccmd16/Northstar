"""离线运行同源控制器。仅加载测试库，无串口、调试器或 CAN 依赖。"""
from pathlib import Path
import ctypes as ct
import sys
import hashlib
import json
import numpy as np

root = Path(__file__).resolve().parent
app = root/'projects/NORTHSTAR-M'
sys.path[:0] = [str(app),str(root/'tools/mujoco/northstar')]
from NorthstarBench import Bench, HIPS, WHEELS, RATIO, mj, no_springs
from Profile import blank, render

if not __debug__:
    raise RuntimeError('请去掉 -O')
lib = app/'tests/VehicleTest.dll'
for line in (lib.parent/'test.sha256').read_text(encoding='utf-8').splitlines():
    sig,name = line.split('  ')
    assert hashlib.sha256((app/name).read_bytes()).hexdigest()==sig,name
dll = ct.CDLL(str(lib))
assert dll.tests()==36
print('同源控制器状态、协议、故障注入通过 36 组')
arr = np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
dll.start.argtypes = [arr]
dll.start.restype = None
dll.step.argtypes = [arr,arr]
for key,value in [('mode','balance'),('mode','axis'),('map',[2,1,3]),('mode','support'),('radio','other')]:
    try:
        render(dict(blank(),**{key:value}))
    except ValueError:
        continue
    raise AssertionError(key)
print('5 组无效配置已拒绝')
b = Bench()
d = b.data
idx = WHEELS+HIPS
cmd = np.zeros(6)
with no_springs():
    for scenario in ['hold','drive','push','fall']:
        b.reset()
        dll.start(np.r_[b.radius,b.gain.flatten(),b.hold,b.rotor_limit*RATIO].astype('d'))
        peak = distance = 0
        stop = None
        for i in range(1667):
            x,v,angle,rate = b.observe()
            drive = float(scenario=='drive' and 300<=i<900)
            pos = d.qpos[b.pos[idx]]-b.home[b.pos[idx]]
            vel = d.qvel[b.vel[idx]]
            fault = dll.step(np.r_[angle,rate,drive,pos,vel],cmd)
            if fault and stop is None:
                stop = i
                assert scenario=='fall' and fault==10,(scenario,fault,i,angle,v)
            if stop is not None:
                assert fault==10 and not np.any(cmd)
            peak = max(peak,abs(angle))
            distance = max(distance,abs(x))
            d.ctrl[HIPS] = cmd[2:]
            d.ctrl[WHEELS] = cmd[:2]/RATIO
            d.xfrc_applied[b.base,:] = 0
            if scenario=='push' and 300<=i<333: d.xfrc_applied[b.base,0]=20
            if scenario=='fall' and 300<=i<340: d.xfrc_applied[b.base,4]=85
            mj.mj_step(b.model,d,nstep=b.substeps)
        print(scenario,'最大俯仰 %.3f rad，最大位移 %.3f m，末速 %.3f m/s，停机周期'%(peak,distance,v),stop)
        if scenario=='fall':
            assert stop is not None
            b.reset()
            assert dll.step(np.zeros(15),cmd)==10 and not np.any(cmd)
        else:
            assert peak<.25 and abs(angle)<.025 and abs(v)<.05
            assert .48<distance<.8 if scenario=='drive' else distance<.2
print('离线通过。只覆盖控制律和理想动力学，未验证硬件时序、实际安装和动力安全。')
