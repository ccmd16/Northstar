"""实车版专用维护入口。默认只读本地文件，执行安装需原镜像、签字确认和目标摘要。"""
import argparse
from pathlib import Path
import hashlib
import json
import subprocess
import tempfile
import sys

root = Path(__file__).resolve().parent
diag = root/'local/diagnostics/northstar/can1-20261217'
ocd = root/'local/cache/zephyr-sdk/hosttools/openocd'
sys.path.insert(0,str(root/'projects/NORTHSTAR-M'))
from Profile import render,unique


def image(ref):
    if ref == 'v4':
        data = (diag/'monitor-v4-joint-read.bin').read_bytes()
        expected = '305f06e7b37a1d0604727ec6f027d17a5754d86fa1a1e604830f77fab4067623'
        label = 'v4'
    else:
        folder = Path(ref)
        meta = json.loads((folder/'release.json').read_text(encoding='utf-8'),object_pairs_hook=unique)
        data = (folder/'zephyr/zephyr.bin').read_bytes()
        expected = meta['sha256']
        tag = render(meta['settings']).split('"')[1]
        label = meta['mode']+' '+tag
        if meta['mode'] != meta['settings']['mode'] or tag != meta['tag'] or ('NS14 '+tag).encode() not in data:
            raise ValueError('配置与镜像标识不符')
    if len(data) > 131072 or len(data)<8192 or hashlib.sha256(data).hexdigest()!=expected:
        raise ValueError('镜像长度或校验失败')
    sp = int.from_bytes(data[:4],'little')
    entry = int.from_bytes(data[4:8],'little')
    if not (0x24000000 <= sp <= 0x24050000 and entry & 1 and 0x08000000 < entry < 0x08000000+len(data)):
        raise ValueError('中断向量与本工程不符')
    print(label,len(data),expected)
    return data, expected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--current',required=True,help='v4 或上次安装的归档目录')
    parser.add_argument('--target',required=True,help='v4 或本次目标目录')
    parser.add_argument('--install',metavar='SHA256')
    parser.add_argument('--isolated',action='store_true',help='已物理切断执行器动力并固定车架')
    arg = parser.parse_args()
    old,_ = image(arg.current)
    new,sig = image(arg.target)
    if not arg.install:
        print('仅检查文件，未连接设备。第二行为目标。')
        return
    if not arg.isolated or arg.install != sig or new == old:
        raise SystemExit('未确认隔离、目标摘要不匹配或版本相同，未操作。')
    if input('已切断全部电机动力、可靠支承、独立供电、授权并保存原镜像才输入 MC02-OFF > ')!='MC02-OFF':
        raise SystemExit('已取消。')
    cfg = (diag/'MonitorFlash.tcl').read_text(encoding='utf-8') + """
attachMonitor
checkWord 0x5c001000 0x10016483
checkWord 0x1ff1e800 2228260
checkWord 0x1ff1e804 825512201
checkWord 0x1ff1e808 943141682
reset halt
flash probe 0
verify_image before.bin 0x08000000 bin
flash erase_sector 0 0 0
flash write_image target.bin 0x08000000 bin
verify_image target.bin 0x08000000 bin
reset run
echo {NS14 WRITE VERIFIED}
shutdown
"""
    with tempfile.TemporaryDirectory(dir=root) as td:
        base=Path(td)
        (base/'before.bin').write_bytes(old)
        (base/'target.bin').write_bytes(new)
        (base/'install.cfg').write_text(cfg,encoding='utf-8')
        res = subprocess.run([str(ocd/'bin/openocd.exe'),'-s',str(ocd/'share/openocd/scripts'),
                              '-f','install.cfg'],cwd=base,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        sys.stdout.buffer.write(res.stdout)
        if res.returncode or b'NS14 WRITE VERIFIED' not in res.stdout:
            raise SystemExit('安装未确认。保持动力隔离，禁止复位重试，留存完整输出。')
        print('写后比对通过。保持动力隔离，单独检查串口标识、静默和 5V。')


if __name__ == '__main__':
    main()
