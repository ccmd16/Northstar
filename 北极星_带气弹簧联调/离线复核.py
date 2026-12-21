"""离线复核指定的 NS14 交接包。只读原包，在临时目录内重编主机测试库。无设备操作。"""
from pathlib import Path
import hashlib, json, os, re, shutil, subprocess, sys, tempfile, zipfile

def run(root, args):
    subprocess.run(args, cwd=root, check=True, timeout=110,
                   env={**os.environ, "PATH":str(Path(shutil.which('gcc')).parent)+os.pathsep+os.environ['PATH'],
                        "OPENBLAS_NUM_THREADS":"1", "OMP_NUM_THREADS":"1"})

def compare():
    import math
    import numpy as np
    work=Path.cwd()/'tools'/'mujoco'/'northstar'
    sys.path.insert(0,str(work))
    from NorthstarBench import Bench, HIPS, WHEELS, RATIO, mj
    from WbrVehicle import WbrVehicle
    from WbrGasSpring import gas_generalized_force, gas_spring_state
    print('MuJoCo',mj.__version__,'| 以下为初始姿态静力估算，不可作为电机命令或限幅。')
    original=Bench()
    print('原演示模型 kg',round(mj.mj_getTotalmass(original.model),4),'拆除两根气弹簧，髋静力矩 N m',original.hold.round(5))
    class Chassis(WbrVehicle):
        def prepare_spec(self, spec, terrain):
            spec.option.jacobian=mj.mjtJacobian.mjJAC_DENSE
    cfg=json.loads((work/'arbatos_vehicle.json').read_text(encoding='utf-8-sig'))
    cfg.update(chassis_mass_kg=14.85, gas_force_n=300.)
    cf=work/'model_1485.json'
    cf.write_text(json.dumps(cfg),encoding='utf8')
    veh=Chassis(cf,chassis_only=True)
    m=veh.load_model(terrain="flat",noslip_iterations=0,enabled=True)
    d=mj.MjData(m)
    d.qpos[:]=veh.standing_pose(m)
    mj.mj_forward(m,d)
    wheel=d.body('lwlink').xpos
    dx,_,dz=d.subtree_com[0]-wheel
    trim=-math.atan2(dx,dz)
    d.qpos[3:7]=[math.cos(trim/2),0,math.sin(trim/2),0]
    mj.mj_forward(m,d)
    d.qpos[2]+=veh.config["wheel_radius_m"]-wheel[2]
    mj.mj_forward(m,d)
    dofs=m.jnt_dofadr[m.actuator_trnid[HIPS,0]]
    print('顺序', [veh.config['motors'][i] for i in HIPS])
    print('质量 kg',round(mj.mj_getTotalmass(m),6),'模型配平角 deg',round(math.degrees(trim),4),'气弹簧挂点间距 mm', [round(1000*x['length_m'],3) for x in gas_spring_state(m,d)])
    eq=d.efc_type==mj.mjtConstraint.mjCNSTR_EQUALITY
    cols=[np.eye(m.nv)[dofs]]
    for name in ('lwlink','rwlink'):
        j=np.empty((3,m.nv))
        mj.mj_jacBody(m,d,j,None,m.body(name).id)
        cols.append(j[2:3])
    cols.append(d.efc_J.reshape(-1,m.nv)[eq])
    A=np.vstack(cols).T
    g=gas_generalized_force(m,d)
    assert np.allclose(d.qfrc_passive,g,atol=1e-7)
    print('闭链约束行数',sum(eq),'最大位置误差',float(np.max(np.abs(d.efc_pos[eq]))),'矩阵形状',A.shape)
    solutions=[]
    for n in [0,300]:
        rhs=d.qfrc_bias-gas_generalized_force(m,d,n)
        x,_,rank,_=np.linalg.lstsq(A,rhs,rcond=None)
        err=float(np.max(np.abs(A@x-rhs)))
        print('同一姿态，保留两套缸杆，单侧 %d N | 髋静力矩 N m'%n,x[:4].round(5),'左右轴竖向力 N',x[4:6].round(4),'秩',rank,'最大残差 %.2e'%err)
        solutions.append(x[:4])
        null=np.linalg.svd(A,full_matrices=True)[2][rank:]
        assert not null.size or np.max(np.abs(null[:,:4]))<1e-7
        assert err<.0005 and min(x[4:6])>0
    print('只改变气弹簧推力引入的差值 N m',(solutions[1]-solutions[0]).round(5))
    print('该结果仅比较模型敏感性。没有辨识实物挂点、力曲线、质心、限位、传动损失或电机正方向。')
    # 仿照 TestVehicle 的已进入 Run 场景，仅改髋前馈，所有符号均按模型内部顺序。
    import ctypes as ct
    dll=ct.CDLL(str(Path.cwd()/'projects/NORTHSTAR-M/tests/VehicleTest.dll'))
    ar=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
    dll.start.argtypes=[ar]
    dll.start.restype=None
    dll.step.argtypes=[ar,ar]
    dll.step.restype=ct.c_int
    m.actuator_gear[WHEELS,0]=RATIO
    m.actuator_ctrlrange[WHEELS]/=RATIO
    m.actuator_forcerange[WHEELS]/=RATIO
    assert np.isclose(m.opt.timestep,.001) and np.allclose(m.actuator_gear[HIPS,0],1)
    idx=WHEELS+HIPS
    joints=m.actuator_trnid[idx,0]
    pos,vel=m.jnt_qposadr[joints],m.jnt_dofadr[joints]
    home=d.qpos.copy()
    radius=veh.config['wheel_radius_m']
    signs=np.asarray(veh.config['axis_signs'])[WHEELS]
    print('附加对照 | 都使用 14.85 kg、每侧 300 N、同一初始姿态及原轮增益。仅比较仿真中的髋保持偏置。')
    print('原测试驱动直接进入 Run，轮地理想，零摇杆，无外扰，控制步长 3 ms，每组最多 2.001 s，故障处截断。')
    for label,bias in [('原演示偏置',original.hold),('同重零力偏置',solutions[0]),('同重含弹簧偏置',solutions[1])]:
        mj.mj_resetData(m,d)
        d.qpos[:]=home
        mj.mj_forward(m,d)
        dll.start(np.r_[radius,original.gain.flatten(),bias,original.rotor_limit*RATIO].astype('d'))
        cmd=np.zeros(6)
        peak=leg=distance=0.
        for i in range(668):
            pitch=math.atan2(-d.xmat[m.body('base_link').id,6],d.xmat[m.body('base_link').id,8])-trim
            dq=d.qpos[pos]-home[pos]
            peak=max(peak,abs(pitch))
            leg=max(leg,np.max(np.abs(dq[2:])))
            distance=max(distance,abs((dq[:2]@signs/2+pitch)*radius))
            fault=dll.step(np.r_[pitch,d.qvel[4],0.,dq,d.qvel[vel]],cmd)
            if fault or i==667: break
            d.ctrl[HIPS]=cmd[2:]
            d.ctrl[WHEELS]=cmd[:2]/RATIO
            mj.mj_step(m,d,nstep=3)
        print('%s | t=%.3f s 故障码 %d | 最大俯仰偏差 %.2f deg 最大髋角偏差 %.2f deg 轮速里程估计峰值 %.3f m'%(label,i*.003,fault,math.degrees(peak),math.degrees(leg),distance))
    print('未覆盖启用斜坡、失联、机械间隙、实物限位、供电、接收机与电机驱动，不能视为实车验收。')

def check(src,interpreter):
    assert __debug__, '请关闭 Python 优化模式'
    sha=hashlib.sha256()
    with src.open('rb') as stream:
        for chunk in iter(lambda: stream.read(2**20),b''):
            sha.update(chunk)
    if sha.hexdigest()!='6811c0da5d2cfd2e2cf8f6d7782d7f97bc5fef74be9f081ec0da699ae07abacf':
        raise ValueError('不是本次审阅的交接包，停止')
    cc=shutil.which('gcc')
    if not cc: raise RuntimeError('需要本机的 MinGW GCC')
    with tempfile.TemporaryDirectory(prefix='northstar_') as tmp, zipfile.ZipFile(src) as z:
        root=Path(tmp)
        app='projects/NORTHSTAR-M/'
        m='tools/mujoco/northstar/'
        ref='tools/mujoco/reference/'
        files=['TestVehicle.py']+[app+s for s in ['Control.c','Control.h','Profile.py','tests/VehicleTest.c']]
        files+=[m+s for s in ['NorthstarBench.py','northstar_scene.xml','arbatos_vehicle.json']]
        files+=[ref+s+'.py' for s in ['WbrVehicle','WbrHead','WbrGuideRollers','WbrKneeRange','WbrLinkCollision','WbrTerrain','WbrGasSpring']]
        files+=[n[5:] for n in z.namelist() if n.startswith('NS14/'+m+'meshes/') and not n.endswith('/')]
        for name in files:
            p=root/name
            if not p.resolve().is_relative_to(root.resolve()): raise ValueError(name)
            p.parent.mkdir(parents=True,exist_ok=True)
            p.write_bytes(z.read('NS14/'+name))
        # 只用 RunWbr 的轴名常量。其余桥接、编译和运行逻辑与本检查无关。
        motors=re.search(r'^MOTORS = .+$',z.read('NS14/'+ref+'RunWbr.py').decode('utf-8-sig'),re.M)[0]
        (root/ref/'RunWbr.py').write_text(motors+'\n',encoding='utf8')
        args=[interpreter,'-I','-B','-u','-X','utf8']
        print('NS14 ZIP',sha.hexdigest(),flush=True)
        name='tests/VehicleTest.dll'
        testlist=z.read('NS14/'+app+'tests/test.sha256').decode('utf8').splitlines()
        for line in testlist:
            digest,f=line.split('  ')
            assert hashlib.sha256(z.read('NS14/'+app+f)).hexdigest()==digest
        assert testlist[-1].endswith('  '+name)
        run(root,[cc,'-std=c11','-O2','-shared','-I'+app,app+'Control.c',app+'tests/VehicleTest.c','-o',app+name,'-lm'])
        # 临时工作副本仅更新本机重编库的摘要，不修改原包或任何源码的摘要。
        testlist[-1]=hashlib.sha256((root/app/name).read_bytes()).hexdigest()+'  '+name
        (root/app/'tests/test.sha256').write_text('\n'.join(testlist)+'\n',encoding='utf8')
        print('三份 C/H 源码与包内测试清单一致，DLL 由本机 GCC 重新编译。',flush=True)
        run(root,args+[str(Path(__file__).resolve()),'--inside-compare'])
        print('以下为交接包原版 14 kg 无气弹簧对照。',flush=True)
        run(root,args+['TestVehicle.py'])

if __name__=='__main__':
    if sys.argv[1:]==['--inside-compare']:
        compare()
    else:
        check(Path(sys.argv[1] if len(sys.argv)>1 else r'G:\北极星14kg_实车控制与完整调试交接包_ELRS.zip'),sys.argv[2] if len(sys.argv)>2 else sys.executable)
