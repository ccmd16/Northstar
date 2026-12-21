"""北极星实车版独立构建。全程不接板，不执行下载。"""
import hashlib
import os
import subprocess
import sys
from pathlib import Path as P
from zipfile import ZipFile

ROOT = P(__file__).resolve().parent
import argparse
args = argparse.ArgumentParser()
args.add_argument('--work', type=P, default=ROOT)
args.add_argument('--profile', type=P)
args.add_argument('--configure', action='store_true')
options = args.parse_args()
kit = options.work.resolve() / 'kit'
build = kit.parent / 'vehicleBuild'
app = ROOT / 'projects/NORTHSTAR-M'
sys.path.insert(0, str(app))
build.mkdir(exist_ok=True)
from Profile import generate
import json
receipt = build / 'release.json'
receipt.unlink(missing_ok=True)
dataIn = generate(options.profile,build)
if not (kit / 'installed.ok').exists():
    with ZipFile(ROOT / '资料/仅复编时解压.zip') as z:
        print('正在解压编译环境，首次使用需要一些时间。', flush=True)
        z.extractall(kit)
    (kit / 'installed.ok').write_text('NS14-v1', encoding='ascii')
# 和原构建一样使用 West 工作区前缀，避免断言文件名变化导致二进制偏移。
west = kit / '.west/config'
if not west.exists():
    west.parent.mkdir(exist_ok=True)
    west.write_text('[manifest]\npath = zephyr\nfile = west.yml\n[zephyr]\nbase = zephyr\n',encoding='ascii')
py = (ROOT / 'runtime/python.exe').as_posix()
env = os.environ.copy()
for key in ('VIRTUAL_ENV','PYTHONPATH','PYTHONHOME','BOARD','BOARD_ROOT','ZEPHYR_MODULES','ZEPHYR_EXTRA_MODULES','WEST_TOPDIR','CMAKE_PREFIX_PATH','ZEPHYR_SDK_INSTALL_DIR'):
    env.pop(key, None)
env.update(ZEPHYR_BASE=(kit / 'zephyr').as_posix(), ZEPHYR_SDK_INSTALL_DIR=(kit / 'sdk').as_posix(),
           ZEPHYR_TOOLCHAIN_VARIANT='zephyr', PYTHONUTF8='1',PYTHONDONTWRITEBYTECODE='1',
           PYTHONNOUSERSITE='1',PATH=os.pathsep.join([str(kit / 'bin'),str(ROOT / 'runtime'),env['PATH']]))
cm = str(kit / 'bin/cmake.exe')
modules = ';'.join((kit/'modules'/folder).as_posix() for folder in ('hal/cmsis','hal/cmsis_6','fs/fatfs','hal/stm32'))
def run(args):
    subprocess.run([cm, *map(str,args)],cwd=ROOT,env=env,check=True)
if options.configure or not (build/'build.ninja').exists():
    run(['-G','Ninja','-S',app,'-B',build,'-DBOARD=dm_mc02_h7','-DBUILD_VERSION=v4.4.0','-DZEPHYR_MODULES='+modules,
     '-DZephyr_DIR='+(kit/'zephyr/share/zephyr-package/cmake').as_posix(),
     '-DCMAKE_MAKE_PROGRAM='+(kit/'bin/ninja.exe').as_posix(),'-DWEST_PYTHON='+py,
     '-DPython3_EXECUTABLE='+py,'-DPYTHON_EXECUTABLE='+py,'-DPython_EXECUTABLE='+py])
run(['--build',build,'--target','zephyr_final','--parallel','2'])
data = (build/'zephyr/zephyr.bin').read_bytes()
print('字节数',len(data),'SHA256',hashlib.sha256(data).hexdigest())
if not 8192 < len(data) <= 131072:
    raise ValueError('镜像尺寸错误')
sig = hashlib.sha256(data).hexdigest()
record = dict(mode=dataIn['mode'], sha256=sig, settings=dataIn,
              tag=(build/'VehicleProfile.h').read_text(encoding='ascii').split('"')[1])
receipt.write_text(json.dumps(record,ensure_ascii=False,indent=4),encoding='utf-8')
print('仅生成文件，不下载。',build/'zephyr/zephyr.bin')
