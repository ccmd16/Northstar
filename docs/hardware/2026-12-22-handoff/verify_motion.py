"""只从已归档的 CSV 和文本复核 05:23 一轮，不连接任何设备。"""
from pathlib import Path
import csv,math,statistics
if not __debug__: raise SystemExit('请关闭 Python 优化模式')
folder=Path(__file__).resolve().parents[3]/Path('北极星_带气弹簧联调/07_原版采样/现场记录')
st='20261222-052349-143629'
read=lambda suf:list(csv.DictReader((folder/(st+suf)).read_text('utf-8-sig').splitlines()))
h=read('-dynamic-hip.csv')
w=read('-dynamic-wheel.csv')
baseline={k:statistics.median([float(r['position_deg']) for r in h if r['outcome']=='fresh' and int(r['id'])==k and float(r['seconds'])<4]) for k in range(3,7)}
print('last',h[-1]['seconds'],w[-1]['seconds'])
for i in (3,4,5,6):
 r=[u for u in h if u['outcome']=='fresh' and int(u['id'])==i]
 q=[float(u['position_deg']) for u in r]
 t=[int(u['uptime_ms']) for u in r]
 delta=[b-a for a,b in zip(t,t[1:])]
 print(i,len(r),'deg: first4s_median/diff/start/min/max/end',*[round(v,3) for v in [baseline[i],q[0]-baseline[i],q[0],min(q),max(q),q[-1]]],'time min/max',round(float(r[q.index(min(q))]['seconds']),1),round(float(r[q.index(max(q))]['seconds']),1),'period,max gap ms',statistics.median(delta),max(delta),'speed peak',round(max(abs(float(u['speed_rad_s'])) for u in r),4))
for i in (1,2):
 r=[u for u in w if int(u['id'])==i]; z=[int(u['rpm']) for u in r];f=[float(u['seconds']) for u in r if abs(int(u['rpm']))>=12]
 print(i,len(r),'rpm',min(z),max(z), 'rotor min/max',min(int(u['rotor_raw']) for u in r),max(int(u['rotor_raw']) for u in r), 'rotation window', ([min(f),max(f)] if f else None))
print((folder/(st+'-v4-long-status.txt')).read_text('utf8').splitlines()[-1])
import ast,re
from collections import Counter
log=(folder/(st+'-v4-long-status.txt')).read_text('utf8')
post=(folder/'20261222-052533-702810-v4-long-post-readonly.txt').read_text('utf8')
assert "RECOVERED: MON=1" in log and "PASS: passive state" in log and "V4 EXACT MATCH" in post and "PASS original image and passive session" in post
def regs(txt):return ast.literal_eval(re.search(r'CAN1 controller (\{.+\})',txt).group(1))
print('CAN1 diff', {n:(v,regs(post)[n]) for n,v in regs(log).items() if regs(post)[n]!=v})
preflight=(folder/'20261222-052125-959578-v4-motion-post-readonly.txt').read_text('utf8')
def stable(s):return {k:int(v,16)&(~128 if k=='0x10' else ~0) for k,v in regs(s).items()}
assert stable(log)==stable(post)==stable(preflight)
assert post.count("TX pending/sent [(0, 0), (0, 0), (0, 0)]")==2
for i,x in enumerate(h):
 assert int(x['seq'])==i and int(x['request_id'])==i%4+3
 if x['outcome']=='fresh':
  b=bytes.fromhex(x['raw_data'])
  assert len(b)==8 and b[0]==int(x['request_id'])==int(x['id'])==int(x['feedback_id'],16)-16
  assert int(x['state'])==0 and int(x['position_raw'])==int.from_bytes(b[1:3],'big') and abs(float(x['position_deg'])-math.degrees(int(x['position_raw'])*25/65535-12.5))<1e-7
 else: assert not x['raw_data']
print('result',len(h),Counter(x['outcome'] for x in h))
for k in range(3,7):
 a=[x for x in h if int(x['request_id'])==k and x['outcome']=='fresh']
 ini={3:169,4:167,5:163,6:162}[k];assert [int(x['count']) for x in a]==list(range(ini+1,ini+len(a)+1))
 assert 'CACHED id, count, ms '+hex(k+16)+' '+a[-1]['count']+' '+a[-1]['uptime_ms'] in post
 print('ID',k,'valid',len(a),'missed',len([x for x in h if int(x['request_id'])==k])-len(a),'raw pos variants',len(set(x['position_raw'] for x in a)), 'mean Hz',round(1000*(len(a)-1)/(int(a[-1]['uptime_ms'])-int(a[0]['uptime_ms'])),3))
for x in w:
 b=bytes.fromhex(x['raw_data'])
 assert len(b)==8 and int.from_bytes(b[:2],'big')==int(x['rotor_raw']) and int.from_bytes(b[2:4],'big',signed=True)==int(x['rpm'])
assert len(h)==338 and sum(x['outcome']=='fresh' for x in h)==326
for k, expected in [(3, -32.11), (4, -31.06), (5, 44.15), (6, 45.35)]:
    samples=[(float(x['seconds']),float(x['position_deg'])) for x in h if x['outcome']=='fresh' and int(x['id'])==k]
    initial=statistics.median(p for _,p in samples[:2])
    peak=max((p-initial for s,p in samples if 29<=s<=34),key=abs)
    print(k,'first forward excursion [deg]',round(peak,2),'last vs start',round(samples[-1][1]-initial,2))
    assert abs(peak-expected)<0.01
for k in (1,2):
    data=[int(x['rpm']) for x in w if int(x['id'])==k]
    assert len(data)==4131
    main=[rpm for rpm in data if abs(rpm)>=20]
    count=sum(1 for rpm in main if rpm*(-1 if k==1 else 1)>0)
    assert (count,len(main))=={1:(347,350),2:(214,215)}[k]
    print(k,'matching primary direction',count,'/',len(main))
print('verification pass')
