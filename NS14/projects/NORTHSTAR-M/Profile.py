"""将现场签字记录转为只读参数。无有效文件只允许 observe。"""
import math
import json
import hashlib
from pathlib import Path

MODES = ['observe', 'axis', 'support', 'preview', 'balance']
MOTOR = 'feedback output limit measuredMax speedMax temperature'.split()
HIP = 'zero scale min max hold tolerance bias kp kd'.split()
BASE = 'pulse duration ramp saturation maxPitch maxRoll armTilt trim radius maxSpeed maxYaw accel yawGain maxError rcMs wheelMs hipMs'.split()
EXTRA = ['mode','axis','activeHips','radio','map','forward','turn','wheelNmPerAmp','gain','motor','hip','review','evidence']


def blank():
    return dict(dict.fromkeys(BASE), mode='observe',axis=None, activeHips=True,radio='CRSF',
                map=[1,2,3],forward=None,turn=None,wheelNmPerAmp=[None]*2,gain=[None]*4,
                motor=[dict.fromkeys(MOTOR) for _ in range(6)],
                hip=[dict.fromkeys(HIP) for _ in range(4)],review='',evidence='')


def demand(ok, msg):
    if not ok:
        raise ValueError('参数未通过，停止构建。请检查 ' + msg)


def check(d):
    demand(type(d) is dict and set(d) == set(BASE+EXTRA), '字段名和模板一致')
    mode = d['mode']
    demand(mode in MODES and d['radio'] == 'CRSF', 'mode / radio')
    m = d['map']
    demand(type(m) is list and all(type(i) is int for i in m) and sorted(map(abs,m)) == [1,2,3], 'map')
    perm = [abs(x) for x in m]
    demand((math.prod(m) > 0) == (perm in [[1,2,3],[2,3,1],[3,1,2]]), 'map 必须右手系')
    demand(type(d['activeHips']) is bool, 'activeHips')
    if mode == 'observe':
        return dict(blank(), map=m, radio=d['radio'], activeHips=d['activeHips'])
    for key in ('review','evidence'):
        demand(type(d[key]) is str and len(d[key].strip()) >= 2, key)
    def num(x,lo,hi,key,integer=False):
        demand(type(x) in ((int,) if integer else (int,float)) and math.isfinite(x) and lo <= x <= hi,key)
    def sign(v,k):
        num(v,-1,1,k,True)
        demand(v != 0,k)
    active = d['activeHips']
    axis = d['axis']
    if mode == 'axis':
        num(axis,1,6,'axis',True)
        demand(active == (axis > 2),'轴号与 activeHips')
    else:
        demand(axis is None and d['pulse'] is None,'非单轴请清空 axis 与 pulse')
    if mode == 'support':
        demand(active, 'support 必须使用主动髋')
    for k,low,high in [('duration',.01,3600),('ramp',.01,30),('saturation',.003,2),
                       ('maxPitch',.01,.65),('maxRoll',.01,.65),('armTilt',.001,.15),('trim',-.6,.6),
                       ('rcMs',10,100),('wheelMs',2,15),('hipMs',3,20)]:
        num(d[k],low,high,k,k.endswith('Ms'))
    demand(d['armTilt'] < min(d['maxPitch'],d['maxRoll']) and d['duration'] > d['ramp'],'姿态或时间范围')
    for key,count in [('motor',6),('hip',4),('wheelNmPerAmp',2),('gain',4)]:
        demand(type(d[key]) is list and len(d[key]) == count,key)
    if mode in ['preview','balance']:
        sign(d['forward'],'forward')
        sign(d['turn'],'turn')
        for k,lo,hi in [('radius',.02,.5),('maxSpeed',0,3),('maxYaw',0,4),('accel',.001,10),
                        ('yawGain',0,50),('maxError',.001,2)]:
            num(d[k],lo,hi,k)
        for x in d['wheelNmPerAmp']:
            num(x,.001,20,'wheelNmPerAmp')
        for x in d['gain']:
            num(x,-2000,-.00001,'gain 状态顺序和符号')
    for i,a in enumerate(d['motor'],1):
        k = f'M{i} '
        demand(type(a) is dict and set(a)==set(MOTOR), k+'字段')
        if mode == 'axis' and i != axis or i > 2 and not active or i <= 2 and mode == 'support':
            continue
        sign(a['feedback'],k+'feedback')
        sign(a['output'],k+'output')
        num(a['temperature'],1,100,k+'temperature')
        num(a['speedMax'],.01,150 if i<=2 else 45,k+'speedMax')
        num(a['measuredMax'],.01,20 if i<=2 else 54,k+'measuredMax')
        num(a['limit'],.03,a['measuredMax'],k+'limit')
        if mode == 'axis':
            num(d['pulse'],-a['limit'],a['limit'],'pulse')
            demand(0 < abs(d['pulse']) < a['limit'] and d['duration'] <= 1,'单轴幅值或时间')
        if i<=2:
            continue
        h = d['hip'][i-3]
        demand(type(h) is dict and set(h)==set(HIP),k+'hip')
        for f,lo,hi in [('zero',-12.5,12.5),('scale',.01,100),('min',-12,12),('max',-12,12)]:
            num(h[f],lo,hi,k+f)
        demand(h['min']<h['max'] and all(abs(h['zero']+h[x]*a['feedback']/h['scale'])<12.5
                for x in ('min','max')),k+'行程超出未回绕量程')
        if mode != 'axis':
            for f,lo,hi in [('hold',h['min'],h['max']),('tolerance',.001,1),('bias',-200,200),
                            ('kp',.001,5000),('kd',.001,200)]:
                num(h[f],lo,hi,k+f)
            demand(abs(h['bias']*h['scale']) < a['limit'] and
                   h['min'] < h['hold'] < h['max'],k+'支撑裕量')
    return d


def render(d):
    d = check(d)
    tag = hashlib.sha256(json.dumps(d,sort_keys=True,allow_nan=False).encode()).hexdigest()[:12]
    def emit(obj):
        if type(obj) is list:
            return '{'+', '.join(emit(x) for x in obj)+'}'
        if obj is None:
            return '0'
        demand(type(obj) in (int,float) and math.isfinite(obj) and abs(obj) <= 100000,'数值')
        return str(obj)
    fields = {key:d[key] for key in BASE+['map','forward','turn','wheelNmPerAmp','gain']}
    fields.update(axis=(d['axis'] or 0)-1,mode=MODES.index(d['mode']),activeHips=int(d['activeHips']),
                  motor=[[m[k] for k in MOTOR] for m in d['motor']],
                  hip=[[h[k] for k in HIP] for h in d['hip']])
    return ('#define VEHICLE_TAG "'+tag+'"\nstatic const Profile profile = {\n'+
            ''.join('    .'+k+' = '+emit(v)+',\n' for k,v in fields.items())+'};\n')


def unique(pairs):
    demand(len(pairs)==len(dict(pairs)), '重复字段')
    return dict(pairs)


def generate(path,build):
    data = blank() if path is None else json.loads(path.read_text(encoding='utf-8-sig'),object_pairs_hook=unique)
    text = render(data)
    (build/'VehicleProfile.h').write_text(text,encoding='ascii')
    print('配置',data['mode'],text.splitlines()[0],flush=True)
    return data


if __name__ == '__main__':
    print(json.dumps(blank(),indent=4))
