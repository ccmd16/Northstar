"""另选复核项，在已配置 MSVC 的 x64 开发人员命令行中运行，仅读本地源码。"""
from pathlib import Path
import shutil
import subprocess
import tempfile

folder = Path(__file__).resolve().parent / 'local/diagnostics/northstar/can1-20261217'
compiler = shutil.which('cl.exe')
if compiler is None:
    raise SystemExit('请在 Visual Studio 的 x64 Native Tools 命令行中运行该选测项。')
m = (folder / 'main.c').read_text(encoding='utf-8')
if m.count('can_send(') != 1:
    raise SystemExit('发送位置变动，先重新审核。')
t = (folder/'TestJointRead.c.in').read_text(encoding='utf-8')
t = t.replace('/* INSERT_DEFS */',m[m.index('volatile struct',m.index('调试器只能')):m.index('bool z_arm')])
t = t.replace('/* INSERT_FUNCS */',m[m.index('static void sent('):m.index('int main(void)')])
with tempfile.TemporaryDirectory() as tmp:
    p = Path(tmp)
    (p/'TestJointRead.c').write_text(t,encoding='utf-8')
    shutil.copyfile(folder/'JointRead.h',p/'JointRead.h')
    subprocess.run([compiler,'/nologo','/std:c11','/utf-8','/W3','TestJointRead.c'],cwd=p,check=True)
    subprocess.run([str(p/'TestJointRead.exe')],cwd=p,check=True)
