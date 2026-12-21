"""北极星 MC02 专用。默认只检查，--install 仅允许已核过的诊断固件互换。"""
import argparse
import hashlib
import struct
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
LOCAL = HERE.parents[2]
OCD = LOCAL / 'cache/zephyr-sdk/hosttools/openocd'
BUILD = LOCAL / 'build/northstar-can1-monitor/zephyr/zephyr.bin'

# 只收录已审核启动行为的诊断程序。原车程序有非零输出，禁止在这里加载。
IMAGES = {
    'v3': ('monitor-v3-uart1.bin', 'cf4fc265a59310a428d3f6d0bef716d72833f4262ddf64d8fbf8183782aff57c'),
    'v4': ('monitor-v4-joint-read.bin', '305f06e7b37a1d0604727ec6f027d17a5754d86fa1a1e604830f77fab4067623'),
}


def prepare(folder, image):
    data = image.read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    wanted = None
    for version, (filename, approved) in IMAGES.items():
        known = (HERE / filename).read_bytes()
        if hashlib.sha256(known).hexdigest() != approved:
            raise SystemExit(f'诊断固件存档不匹配，已停止 {filename}')
        if digest == approved:
            wanted = version
        # 运行中直接读闪存，无需暂停内核或在板上执行校验程序。
        with (folder / f'{version}.tcl').open('w', encoding='ascii') as script:
            for start in range(0, len(known), 1024):
                words = struct.iter_unpack('<I', known[start:start+1024])
                values = ' '.join(str(v) for v, in words)
                script.write(f'checkBlock {0x08000000+start:#x} {{{values}}}\n')
    if wanted is None:
        raise SystemExit('未审核的固件，不连接主板。')
    # 写入已核对过的同一份数据，避免增量编译在下载中替换文件。
    (folder / 'target.bin').write_bytes(data)
    return wanted


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path, default=BUILD)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--install', action='store_true', help='仅在版本不同时烧录')
    mode.add_argument('--test', action='store_true', help='使用模拟寄存器离线测试，不连接硬件')
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(dir=HERE, prefix='monitor-') as temp:
        folder = Path(temp)
        version = prepare(folder, args.image)
        entry = '../TestMonitorFlash.tcl'
        if not args.test:
            entry = 'run.cfg'
            config = (HERE / 'MonitorFlash.tcl').read_text(encoding='utf-8')
            commands = f'\nattachMonitor\nmonitorDownload {version} {int(args.install)}\nshutdown\n'
            (folder / entry).write_text(config + commands, encoding='utf-8')
        result = subprocess.run([str(OCD / 'bin/openocd.exe'), '-s', str(OCD / 'share/openocd/scripts'),
                                 '-f', entry], cwd=folder)
        raise SystemExit(result.returncode)


if __name__ == '__main__':
    main()
