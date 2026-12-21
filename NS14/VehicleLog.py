"""UART1 只收，原文与 CSV 同时保存。"""
from pathlib import Path
import argparse
import csv
import time
import re
import serial
from serial.tools.list_ports import comports

root = Path(__file__).resolve().parent
args = argparse.ArgumentParser(description=__doc__)
args.add_argument('--seconds',type=int,default=30)
args.add_argument('--port')
args.add_argument('--replay',type=Path)
opt = args.parse_args()
if not 1 <= opt.seconds <= 7200:
    raise SystemExit('seconds 须在 1 到 7200 之间')
out = root/'现场记录'/time.strftime('vehicle-%Y%m%d-%H%M%S')
out.mkdir(exist_ok=False)
names = 't mode state fault key permit bus imu pitch roll rate yaw rc dt worst lost'.split()
columns = names[:12]+['rcValid','A','B','drive','turn','rcAge','lq','linkAge']+names[13:]
fields = 'valid age state position speed load temp rotor demand out'.split()


def stream():
    if opt.replay:
        yield from opt.replay.read_bytes().splitlines(keepends=True)
        return
    port = opt.port
    if not port:
        ports = [p.device for p in comports() if (p.serial_number or '').lower()=='be784c3e'
                 and (p.vid,p.pid)==(0xfaed,0x4874)]
        if len(ports)!=1:
            raise SystemExit('未识别唯一 Horco。核对端口后可指定 --port COM号。')
        port = ports[0]
    with serial.Serial(port,115200,timeout=.2) as dev:
        end = time.monotonic()+opt.seconds
        while time.monotonic()<end:
            b = dev.readline(512)
            if b:
                yield b


count = 0
pending = []
last = -1
with (out/'uart.txt').open('wb') as f,(out/'samples.csv').open('w',newline='',encoding='utf-8-sig') as file:
    writer = csv.writer(file)
    writer.writerow(['tag']+columns+[f'M{i}_{k}' for i in range(1,7) for k in fields])
    for b in stream():
        f.write(b)
        line = b.decode('ascii','replace').strip()
        if line.startswith('NS14 '):
            print(line,flush=True)
            pending = []
            parts=line.split()
            if len(parts)!=len(names)+2 or not re.fullmatch('[0-9a-f]{12}',parts[1]):
                continue
            if [t.split('=')[0] for t in parts[2:]]!=names:
                continue
            nums = [v for t in parts[2:] for v in t.partition('=')[2].split(',')]
            if len(nums)==len(columns) and all(x.lstrip('-').isdigit() for x in nums):
                pending = [parts[1]]+nums
                idx = 1
        elif pending:
            parts = line.split()
            if len(parts)!=11 or parts[0]!='M'+str(idx) or not all(x.lstrip('-').isdigit() for x in parts[1:]):
                pending = []
                continue
            pending.extend(parts[1:])
            idx+=1
            if idx==7:
                if int(pending[1]) <= last:
                    print('警告，板时回退或重复，本段不能用于连续验收。')
                last = int(pending[1])
                writer.writerow(pending)
                pending = []
                count+=1
                f.flush()
                file.flush()
print(out,'完整快照',count)
if count<2:
    raise SystemExit('未收到两组完整数据。核对镜像版本、线序、波特率和启动报错。')
