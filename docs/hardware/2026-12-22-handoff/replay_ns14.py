"""从交接仓库快照重放已有离线对照，不使用串口、调试器或板上设备。"""
from pathlib import Path
import hashlib, os, re, shutil, subprocess, sys, tempfile

repo = Path(__file__).resolve().parents[3]
manifest = Path(__file__).with_name("NS14-原包校验清单.sha256")
expected = {name: digest for digest,name in (s.split("  ",1)
            for s in manifest.read_text("utf-8-sig").splitlines() if s.strip())}


def checked(name):
    root = (repo/"NS14").resolve()
    path = (root/name).resolve()
    if not path.is_relative_to(root):
        raise ValueError(name)
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != expected[name]:
        raise ValueError("原件摘要不匹配 "+name)
    return data


def run(root, args):
    subprocess.run(args, cwd=root, check=True, timeout=110,
                   env={**os.environ, "PATH":str(Path(shutil.which('gcc')).parent)+os.pathsep+os.environ['PATH'],
                        "OPENBLAS_NUM_THREADS":"1", "OMP_NUM_THREADS":"1"})

def check(interpreter):
    if not __debug__:
        raise SystemExit("请关闭 Python 优化模式")
    cc=shutil.which('gcc')
    if not cc: raise RuntimeError('需要本机的 MinGW GCC')
    with tempfile.TemporaryDirectory(prefix='northstar_') as tmp:
        root=Path(tmp)
        app='projects/NORTHSTAR-M/'
        m='tools/mujoco/northstar/'
        ref='tools/mujoco/reference/'
        files=['TestVehicle.py']+[app+s for s in ['Control.c','Control.h','Profile.py','tests/VehicleTest.c']]
        files+=[m+s for s in ['NorthstarBench.py','northstar_scene.xml','arbatos_vehicle.json']]
        files+=[ref+s+'.py' for s in ['WbrVehicle','WbrHead','WbrGuideRollers','WbrKneeRange','WbrLinkCollision','WbrTerrain','WbrGasSpring']]
        files += sorted(key for key in expected if key.startswith(m+'meshes/'))
        for name in files:
            p=root/name
            if not p.resolve().is_relative_to(root.resolve()): raise ValueError(name)
            p.parent.mkdir(parents=True,exist_ok=True)
            p.write_bytes(checked(name))
        # 只用 RunWbr 的轴名常量。其余桥接、编译和运行逻辑与本检查无关。
        motors=re.search(r'^MOTORS = .+$',checked(ref+'RunWbr.py').decode('utf-8-sig'),re.M)[0]
        (root/ref/'RunWbr.py').write_text(motors+'\n',encoding='utf8')
        args=[interpreter,'-I','-B','-u','-X','utf8']
        print('NS14 snapshot: original hashes verified for inputs',flush=True)
        name='tests/VehicleTest.dll'
        testlist=checked(app+'tests/test.sha256').decode('utf8').splitlines()
        for line in testlist[:-1]:
            digest,f=line.split('  ')
            assert hashlib.sha256(checked(app+f)).hexdigest()==digest
        assert testlist[-1].endswith('  '+name)
        run(root,[cc,'-std=c11','-O2','-shared','-I'+app,app+'Control.c',app+'tests/VehicleTest.c','-o',app+name,'-lm'])
        # 临时工作副本仅更新本机重编库的摘要，不修改原包或任何源码的摘要。
        testlist[-1]=hashlib.sha256((root/app/name).read_bytes()).hexdigest()+'  '+name
        (root/app/'tests/test.sha256').write_text('\n'.join(testlist)+'\n',encoding='utf8')
        print('三份 C/H 源码与包内测试清单一致，DLL 由本机 GCC 重新编译。',flush=True)
        run(root,args+[str(repo/'北极星_带气弹簧联调'/'离线复核.py'),'--inside-compare'])
        print('以下为交接包原版 14 kg 无气弹簧对照。',flush=True)
        run(root,args+['TestVehicle.py'])

if __name__ == "__main__":
    check(sys.executable)
