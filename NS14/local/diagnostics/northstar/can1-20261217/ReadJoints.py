"""默认只读上次结果。动力和车架状态经现场确认后才可使用 --query-once。"""
from pyocd.core.helpers import ConnectHelper
from pyocd.coresight.ap import APv1Address, AccessPort
import struct,time,hashlib,sys
if sys.argv[1:] not in ([],['--query-once']):
 raise SystemExit('ReadJoints.py [--query-once]')
query=bool(sys.argv[1:])
serial='be784c3e'
s=ConnectHelper.session_with_chosen_probe(blocking=False,unique_id=serial,auto_open=False,target_override='cortex_m',frequency=4000000,options={'connect_mode':'attach','resume_on_disconnect':False,'no_config':True})
if s is None or s.probe.unique_id!=serial:raise SystemExit('Probe mismatch')
try:
 s.open(init_board=False)
 print(s.probe.description,s.probe.unique_id)
 dp=s.board.target.dp
 dp.create_connect_sequence().invoke()
 print('DP',hex(dp.read_dp(0)))
 ap=AccessPort.create(dp,APv1Address(0))
 r=ap.read32
 print('Chip',hex(r(0x5c001000)), 'Core',hex(r(0xe000ed00)), 'Halted',bool(r(0xe000edf0)&0x20000))
 same=hashlib.sha256(struct.pack('<III',*[r(0x1ff1e800+i) for i in (0,4,8)])).hexdigest()=='7cecee2373c5a90e8dcfe223ac0ef0c7804d5e2f24585c83f7554d266de0dae0'
 print('Same board',same)
 if not same:raise SystemExit('Different board')
 a,c,d,j=0x24000428,0x58020800,0x58020c00,0x240003a8
 def checked():
  if (r(0x08000000),r(0x08000004))!=(0x24002080,0x0800154d):
   raise SystemExit('Unexpected firmware')
  if r(0x5c001000)!=0x10016483 or r(0xe000edf0)&0x20000 or r(a)!=0x4e533031 or r(a+4)!=0 or r(a+8)!=1:
   raise SystemExit('Monitor not ready')
  if r(j)!=0x4e53444d or r(j+4) or r(j+8):
   raise SystemExit('Unexpected or busy joint monitor')
  if r(c)>>30!=1 or not r(c+20)&32768 or not r(c+16)&32768:
   raise SystemExit('5 V enable not high')
  if r(d)&15!=2 or r(d+12)&12!=4 or r(0x4000a018)!=32 or r(0x4000a0cc):
   raise SystemExit('CAN1 not safely listening')
  for base in (0x4000a400,0x4000d400):
   if r(base+24)!=1 or r(base+0xcc) or r(base+0xd8):
    raise SystemExit('Unexpected CAN2/3 activity')
  return r(j+12)
 n=checked()
 before=r(a+12)
 time.sleep(0.13)
 if r(a+12)<=before or checked()!=n:
  raise SystemExit('Unexpected monitor state')
 print('PC15 high, CAN1 listen only, TX disconnected, pending=0, rounds',n)
 if query:
  # 限定到已审核的二进制文件。本地和板端核对，不向电机发送探测帧。
  fw=bytes(ap.read_memory_block8(0x08000000,42780))
  if hashlib.sha256(fw).hexdigest()!='305f06e7b37a1d0604727ec6f027d17a5754d86fa1a1e604830f77fab4067623':
   raise SystemExit('Firmware mismatch')
  if r(a+20)>64 or r(a+24):
   raise SystemExit('CAN1 table overflow')
  for i in range(r(a+20)):
   x=a+36+28*i
   if r(x) not in (0x201,0x202) and (r(a+12)-r(x+8))&0xffffffff<1000:
    raise SystemExit('Unexpected active CAN1 ID')
  if checked()!=n:
   raise SystemExit('Another request detected')
  # 只写主控内存中的请求字一次，失败不自动重试。
  ap.write32(j+4,0x52443336)
  dp.flush()
  until=time.monotonic()+2
  while time.monotonic()<until and (r(j+12)==n or r(j+8)):
   time.sleep(0.03)
  if checked()!=n+1:
   raise SystemExit('No complete result. Do not retry automatically.')
  print('Restored PC15 high, CAN1 listen only, TX disconnected, pending=0')
 v=struct.unpack('<4Ii27I',bytes(ap.read_memory_block8(j,128)))
 if v[3]!=n+int(query) or checked()!=v[3]:
  raise SystemExit('Monitor changed during readout')
 count,rc,sent,mask,dup=v[3:8]
 print('rounds',count,'rc',rc,'sent',sent,'reply',hex(mask),'duplicate',hex(dup))
 if not count:raise SystemExit(0)
 for i in range(12):
  motor=3+i//3
  field=('ESC_ID','MST_ID','CTRL_MODE')[i%3]
  value,rx=v[20+i],v[8+i]
  status='OK' if value==(motor,16+motor,1)[i%3] and rx==16+motor else 'CHECK'
  if dup&(1<<i):status='DUPLICATE'
  print(motor,field,('rx=0x%03X value=%d %s'%(rx,value,status)) if mask&(1<<i) else 'NO REPLY')
 if rc or sent!=12 or mask!=4095 or dup:raise SystemExit(2)
finally:
 s.close()
