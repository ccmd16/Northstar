"""北极星现场入口。无参数仅显示帮助。没有刷写、使能、运动或写电机参数选项。"""
from pathlib import Path
from datetime import datetime
import argparse
import hashlib
import os
import re
import subprocess
import sys
import time

root = Path(__file__).resolve().parent
base = root / 'local/diagnostics/northstar/can1-20261217'
bench = root / 'tools/mujoco/northstar/NorthstarBench.py'
serial_id = 'be784c3e'
log = None

def say(msg):
    print(msg, flush=True)
    if log:
        log.write(str(msg) + '\n')
        log.flush()

def child(script, *args):
    p = subprocess.run([sys.executable,'-I','-B','-X','utf8',str(script),*args],cwd=root,
                       stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    data = p.stdout.decode('utf-8','replace')
    say(data.strip())
    return p.returncode,data

def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)

def integrity():
    source = root/'校验清单.sha256'
    count = 0
    for line in source.read_text(encoding='utf-8').splitlines():
        sha, name = line.split('  ',1)
        f = root/name
        require(f.is_file(), '缺少文件 '+name)
        with f.open('rb') as fp:
            require(hashlib.file_digest(fp,'sha256').hexdigest()==sha, '文件变动 '+name)
        count += 1
    say(f'完整性通过，共 {count} 个原始文件。')

def offline():
    from pyocd.core.helpers import ConnectHelper
    from pyocd.coresight.ap import APv1Address,AccessPort
    import serial.tools.list_ports
    import mujoco.viewer
    import scipy
    say('离线检查，不连接实物。')
    for name,digest in (('monitor-v4-joint-read.bin','305f06e7b37a1d0604727ec6f027d17a5754d86fa1a1e604830f77fab4067623'),
                        ('monitor-v3-uart1.bin','cf4fc265a59310a428d3f6d0bef716d72833f4262ddf64d8fbf8183782aff57c')):
        require(hashlib.sha256((base/name).read_bytes()).hexdigest()==digest,'镜像不符 '+name)
    code,s=child(base/'FlashMonitor.py','--test')
    require(code==0 and len(re.findall(r'^PASS ',s,re.M))==14,'模拟下载未全部通过')
    code,s=child(bench,'--check')
    require(code==0 and 'X  1 ' in s,'板凳离线自检失败')
    say('PASS 离线自检通过。上面的 BOOT OK 属于模拟测试。')

def passive():
    code,s=child(base/'FlashMonitor.py')
    require(code==0 and 'UNCHANGED:' in s,'没有确认正在运行一致的 v4，停止检查，勿直接刷写。')
    code,s=child(base/'ReadMonitor.py')
    require(code==0 and 'PASS' in s and 'PC15 high True' in s,'监听或供电使能检查未通过。')

def uart():
    from serial.tools.list_ports import comports
    import serial
    ports=[p for p in comports() if (p.serial_number or '').lower()==serial_id and (p.vid,p.pid)==(0xfaed,0x4874)]
    require(len(ports)==1,'找不到唯一匹配的 Horco 串口。检查电脑端 USB 和设备管理器。')
    port=ports[0].device
    say(f'{port} 接收 5 秒，115200 8N1 无流控。')
    data=bytearray()
    with serial.Serial(port,115200,timeout=.15) as dev:
        end=time.monotonic()+5
        while time.monotonic()<end and len(data)<65536:
            data.extend(dev.read(512))
    s=data.decode('ascii','backslashreplace')
    say(s)
    rows=re.findall(r'^CAN1 LISTEN ms=(\d+) init=0 ',s,re.M)
    require(len(rows)>=2 and int(rows[-1])>int(rows[0]),'未收到两组板时递增的正常监听行。')
    for dev in ('201','202'):
        m=re.findall(r'RX 0x'+dev+r' \+(\d+) last_ms=(\d+) data=([a-fA-F0-9]{16})',s)
        if not m:
            say('0x'+dev+' 在本窗口无完整新帧。')
            continue
        count,ms,h=m[-1]
        raw=bytes.fromhex(h)
        rpm=int.from_bytes(raw[2:4],'big',signed=True)
        say(f'0x{dev} 末组增量 {count}，板时 {ms} ms，转子 {rpm} rpm，温度字节 {raw[6]}。仅在确认 C620 帧后按摄氏度解释。')
    say('串口接收完成。按原始增量和异常计数判定，串口通过不等于六机通过。')

def query_once():
    passive()
    say('下面将临时接通 CAN1 发送端，最多发送 12 条 0x33 读参请求。无使能、运动、设零或写参数命令。')
    say('仅在负责人同意本轮、车架可靠固定、动力可立即切断、人员远离、总线没有其他控制源且四关节已就绪时操作。')
    require(input('输入 READ-ONCE 确认本轮，其余输入退出 > ').strip()=='READ-ONCE','已取消，未查询。')
    code,s=child(base/'ReadJoints.py','--query-once')
    check,raw=child(base/'ReadMonitor.py')
    require(check==0 and 'PASS' in raw and 'PC15 high True' in raw and 'Restored PC15 high' in s,
            '无法证实已回到只监听。先确保动力隔离，勿重发。')
    ok=re.findall(r'^[3-6] (?:ESC_ID|MST_ID|CTRL_MODE) rx=\S+ value=\d+ OK\s*$',s,re.M)
    require(code==0 and 'rc 0 sent 12 reply 0xfff duplicate 0x0' in s and len(ok)==12,
            '本轮未全部匹配，保留日志，勿自动重发。')
    say('PASS 四组读参均匹配，仍须独立确认实物位置。')

def main():
    global log
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step',choices=['verify','offline','demo','uart','passive','last','query-once'])
    step=parser.parse_args().step
    if step=='demo':
        return subprocess.call([sys.executable,'-I','-B','-X','utf8',str(bench)],cwd=root)
    folder=root/'现场记录'
    folder.mkdir(exist_ok=True)
    path=folder/(datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'-'+step+'.txt')
    with path.open('x',encoding='utf-8') as fp:
        log=fp
        say(f'{datetime.now().astimezone().isoformat()}  {step}  {path.name}')
        try:
            if step=='last':
                code,s=child(base/'ReadJoints.py')
                say('历史缓存，不会发起新查询。掉电后计数重置。')
                require(not code,'上轮不完整或未读到缓存。')
            else:
                {'verify':integrity,'offline':offline,'uart':uart,'passive':passive,'query-once':query_once}[step]()
        except Exception as exc:
            say('STOP '+str(exc))
            return 1
    return 0

if __name__=='__main__':
    raise SystemExit(main())
