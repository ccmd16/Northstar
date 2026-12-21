from pyocd.core.helpers import ConnectHelper
from pyocd.coresight.ap import APv1Address, AccessPort
import time,struct,datetime
from pathlib import Path
serial='be784c3e'
s=ConnectHelper.session_with_chosen_probe(blocking=False,unique_id=serial,auto_open=False,target_override='cortex_m',frequency=8000000,options={'connect_mode':'attach','resume_on_disconnect':False,'no_config':True})
if s is None or s.probe.unique_id!=serial:raise SystemExit('Probe changed')
try:
 s.open(init_board=False)
 print('time',datetime.datetime.now().isoformat(),'probe',s.probe.unique_id)
 dp=s.board.target.dp
 dp.create_connect_sequence().invoke()
 print('DP',hex(dp.read_dp(0)))
 ap=AccessPort.create(dp,APv1Address(0))
 read=ap.read32
 chip=read(0x5c001000)
 print('DBG',hex(chip),'CPUID',hex(read(0xe000ed00)),'DHCSR',hex(read(0xe000edf0)))
 if chip&0xfff!=0x483:raise SystemExit('Not an H72x/H73x')
 # UART1 版增加了分段计数，不能再按旧地址读统计表。
 vectors=(read(0x08000000),read(0x08000004))
 watchBase={(0x24002080,0x0800154d):0x24000428,(0x24002000,0x0800120d):0x24000390,
            (0x24001f00,0x08001071):0x24000290}.get(vectors)
 if watchBase is None:raise SystemExit('Unknown monitor firmware')
 rcc=0x58024400
 can=0x4000a000
 pd=0x58020c00
 def words(addr,n):
  return [read(addr+4*i) for i in range(n)]
 def state():
  if not read(rcc+0xec)&256 or not read(rcc+0xe0)&8:
   raise RuntimeError('clock off')
  ctrl=read(can+24)
  modes=read(pd)&15
  pull=read(pd+12)&15
  tx=[(read(base+0xcc),read(base+0xd8)) for base in [can,can+0x400,can+0x3400]]
  others=[read(base+24) for base in [can+0x400,can+0x3400]]
  flags=read(can+80)
  print('CCCR',hex(ctrl),'PD0/PD1 mode,pull,af',hex(modes),hex(pull),hex(read(pd+32)&255),'TX pending/sent',tx,'other CCCR',others,'IR',hex(flags))
  queried=False
  if watchBase==0x24000428:
   magic,request,running,finished=words(0x240003a8,4)
   if magic!=0x4e53444d or request or running:
    raise RuntimeError('unexpected joint monitor state')
   queried=finished!=0
   print('DM rounds',finished,'PC15 high',bool(read(0x58020810)&32768))
  if ctrl!=32 or modes!=2 or pull&12!=4 or any(p or (sent and (i!=0 or not queried)) for i,(p,sent) in enumerate(tx)) or not all(i&1 for i in others):
   raise RuntimeError('listen-only verification failed')
 def watch():
  meta=words(watchBase,9)
  print('status',hex(meta[0]),'init',meta[1],'ready',meta[2],'uptime',meta[3],'count',meta[4],'ids',meta[5],'overflow,rxErr,overrun',meta[6:])
  if meta[:3]!=[0x4e533031,0,1] or not 0<=meta[5]<=64:
   raise RuntimeError('monitor not ready')
  for i in range(meta[5]):
   a=watchBase+36+28*i
   key,num,ms,flags,length,lo,hi=words(a,7)
   print('ID',hex(key),'count',num,'last',ms,'flags',flags,'DLC',length,'data',struct.pack('<II',lo,hi)[:length].hex())
  return meta[3]
 state()
 first=watch()
 time.sleep(1.6)
 state()
 if watch()<=first: raise RuntimeError('not ticking')
 print('PASS')
finally:
 s.close()
