"""Build the simulation adapter against the user's ARBATOS checkout and cache it per source version."""
import ctypes
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import numpy as np
from RunWheelLeg import find_compiler


def library(repo):
    source = Path(__file__).with_name('northstar_course_core.c')
    includes = [repo / 'shared' / folder for folder in
                ('application/wheelleg', 'application/robot', 'components/support')]
    digest = hashlib.sha256(source.read_bytes())
    dependencies = {p for folder in includes for p in folder.glob('*.h')}
    for path in sorted(dependencies):
        digest.update(path.read_bytes())
    cache = Path(tempfile.gettempdir()) / 'arbatos-northstar-course'
    cache.mkdir(exist_ok=True)
    target = cache / (digest.hexdigest()[:20] + ('.dll' if os.name == 'nt' else '.so'))
    if target.is_file():
        return ctypes.CDLL(str(target))
    compiler = find_compiler()
    env = os.environ.copy()
    if compiler is None and os.name == 'nt':
        pf = Path(os.environ['ProgramFiles(x86)'])
        finder = pf / 'Microsoft Visual Studio/Installer/vswhere.exe'
        install = subprocess.check_output([str(finder), '-latest', '-products', '*', '-requires',
            'Microsoft.VisualStudio.Component.VC.Tools.x86.x64', '-property', 'installationPath'],
            encoding='utf-8').strip()
        setup = Path(install) / 'VC/Auxiliary/Build/vcvars64.bat'
        settings = subprocess.check_output(f'cmd.exe /d /u /s /c ""{setup}" >nul && set"',
                                           encoding='utf-16-le')
        env.update({name.upper(): value for line in settings.splitlines() if '=' in line and
                    not line.startswith('=') for name, value in [line.split('=', 1)]})
        compiler = shutil.which('cl', path=env['PATH']), ['msvc']
    if not compiler or not compiler[0]:
        raise RuntimeError('找不到可用的 C 编译器')
    executable, tags = compiler
    with tempfile.TemporaryDirectory(dir=cache) as tmp:
        built = Path(tmp) / target.name
        if 'msvc' in tags:
            cmd = [executable, '/nologo', '/LD', '/O2', '/utf-8', '/std:c11',
                   *[f'/I{p}' for p in includes], str(source), f'/Fe:{built}']
        else:
            cmd = [executable] + (['cc'] if 'zig' in tags else [])
            cmd += ['-shared', '-O2', '-std=c99', *[f'-I{p}' for p in includes], str(source), '-o', str(built)]
            if os.name != 'nt':
                cmd += ['-fPIC', '-lm']
        subprocess.run(cmd, cwd=tmp, env=env, check=True)
        if not target.exists():
            try:
                os.replace(built, target)
            except PermissionError:
                if not target.exists():
                    raise
    return ctypes.CDLL(str(target))


class CourseCore:
    def __init__(self, repo):
        self.lib = library(repo)
        scalar = ctypes.c_float
        vector = np.ctypeslib.ndpointer(dtype=np.float32, ndim=1, flags='C_CONTIGUOUS')
        self.lib.course_reset.argtypes = [ctypes.c_void_p, scalar, scalar]
        self.lib.course_step.argtypes = [ctypes.c_void_p, scalar, scalar, scalar, scalar, vector, vector]
        self.lib.course_reset.restype = self.lib.course_step.restype = None
        self.memory = ctypes.create_string_buffer(self.lib.course_state_bytes())
        self.obs = np.zeros(18, dtype=np.float32)
        self.output = np.zeros(7, dtype=np.float32)

    def reset(self, dt, heading):
        self.lib.course_reset(self.memory, dt, heading)

    def step(self, dt, speed, turn, length):
        self.lib.course_step(self.memory, dt, speed, turn, length, self.obs, self.output)
        return self.output
