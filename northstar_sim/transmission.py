"""Northstar CAD inspection. Coordinates refer only to the supplied OBJ revision.

Extract outer rim points of paired tooth-tip edges from axial slices. The
period comes from the data. Component names and slice planes are specific
to this export. No guessed teeth if a new mesh fails these checks.
"""
from pathlib import Path
from fractions import Fraction
from hashlib import sha256
import json
import math
import numpy as np
import mechanism as kin

ROOT=kin.ROOT
CFG=json.loads((ROOT/"config/as_built.json").read_text(encoding="utf8"))
OUT=ROOT/"generated"
FILES={}

def require(ok,why):
    if not ok: raise ValueError(why)

def vertices(name):
    path=ROOT/"source/meshes"/(name+".obj")
    data=path.read_bytes()
    FILES[name]=sha256(data).hexdigest()
    values=np.fromstring(b"\n".join(s[2:] for s in data.splitlines() if s.startswith(b"v ")),sep=" ")
    v=(values.reshape(-1,3)+kin.ORIGIN[name])*1000
    return v

def plane(points,y):
    p=points[np.abs(points[:,1]-y)<0.00065][:,[0,2]]
    require(len(p)>4,f"missing section at {y} mm")
    return np.unique(np.round(p,5),axis=0)

def ring(points,y,clouds,key):
    x,z=points.T
    a=np.column_stack((2*x,2*z,np.ones(len(x))))
    cx,cz,d=np.linalg.lstsq(a,x*x+z*z,rcond=None)[0]
    radius=math.sqrt(d+cx*cx+cz*cz)
    err=np.max(np.abs(np.hypot(x-cx,z-cz)-radius))
    require(err<.0015,f"{key} was not a circle: {err}")
    ang=np.sort(np.degrees(np.arctan2(z-cz,x-cx))%360)
    # There are two edges per tooth tip. Every second point must return
    # to the same edge on the next tooth, even across the +/-pi seam.
    require(len(ang)%2==0 and len(ang)>=12,key+" incomplete ring")
    gaps=np.diff(np.r_[ang,360+ang[0]])
    pitch=gaps+np.roll(gaps,-1)
    count=round(360/np.median(pitch))
    jitter=float(np.max(np.abs(pitch-360/count)))
    require(count*2==len(ang) and jitter<.02 and max(gaps)>min(gaps)*1.25,key+" irregular pitch")
    clouds[key]=points
    return dict(teeth=count,tip_edges=len(ang),pitch_deg=round(360/count,6),
                max_error_deg=round(jitter,6),center_xz_mm=[round(cx,5),round(cz,5)],
                slice_y_mm=round(y,5),radius_mm=round(radius,5),fit_max_mm=round(float(err),6))

def wheels(side,sign,clouds):
    carrier=vertices(side+"_carrier")
    origin=kin.ORIGIN[side+"_wheel"][[0,2]]*1000.
    inp=ring(plane(carrier,sign*218.039),sign*218.039,clouds,"in")
    centers=plane(carrier,sign*223.025)
    # Three identical clusters with their tips separated in polar angle.
    theta=np.arctan2(*(centers-origin).T[::-1])
    mean=np.angle(np.exp(3j*theta).sum())/3
    index=np.rint((theta-mean)/(2*np.pi/3)).astype(int)%3
    P=plane(carrier,sign*232.3)
    pairs=[]
    for i in range(3):
        big=ring(centers[index==i],sign*223.025,clouds,"big"+str(i))
        center=np.array(big["center_xz_mm"])
        nearby=P[np.abs(np.linalg.norm(P-center,axis=1)-3.798)<.002]
        small=ring(nearby,sign*232.3,clouds,"small"+str(i))
        require(np.linalg.norm(center-small["center_xz_mm"])<.001,"compound axes do not match")
        pairs.append(dict(large=big,small=small,axis_distance_mm=round(float(np.linalg.norm(center-origin)),5)))
    p=plane(carrier,sign*229.3)
    inside=ring(p[np.abs(np.linalg.norm(p-origin,axis=1)-19.655)<.002],sign*229.3,clouds,"out")
    for x in (inp,inside):
        require(np.linalg.norm(origin-x["center_xz_mm"])<.001,"wheel centre mismatch")
    z1=inp["teeth"]
    z2,z3=(pairs[0][n]["teeth"] for n in ("large","small"))
    z4=inside["teeth"]
    require(z1+z2==z4-z3,"equal-module centre distances disagree")
    for pair in pairs:
        require((pair["large"]["teeth"],pair["small"]["teeth"])==(z2,z3),"compound gears mismatch")
        require(abs(pair["axis_distance_mm"]-pairs[0]["axis_distance_mm"])<.001,"spacing mismatch")
    ratio=Fraction(z2*z4,z1*z3)
    return dict(input=inp,compound=pairs,internal_ring=inside,
                implied_module_mm=round(2*pairs[0]["axis_distance_mm"]/(z1+z2),5),
                magnitude=[ratio.numerator,ratio.denominator],rotor_per_wheel=float(ratio),
                assumption="intermediate axes fixed in lower leg, input at centre, output at ring",
                measured_on_robot=False)

def analyze():
    base=vertices("base_link")
    case=CFG["cad_inference"]
    data=dict(files_sha256=FILES,urdf_sha256=sha256((ROOT/"source/northstar.urdf").read_bytes()).hexdigest(),
              transmission_tags=len(kin.URDF.findall(".//transmission")),mimic_tags=len(kin.URDF.findall(".//mimic")),
              method="paired tooth-tip edge periodicity at measured axial sections",
              unit="mm",physical_mapping_confirmed=False,sides={})
    proof={}
    for side,sign in zip(("left","right"),(1,-1)):
        clouds={}
        rows={}
        for key,name,y1,y2 in [("positive_x_hip","arm117",156.049,156.049),
                                ("negative_x_hip","arm217",162.336,164.336)]:
            a=ring(plane(base,sign*y1),sign*y1,clouds,name+"driver")
            b=ring(plane(vertices(side+"_"+name),sign*y2),sign*y2,clouds,name+"driven")
            gap=np.linalg.norm(np.subtract(a["center_xz_mm"],b["center_xz_mm"]))
            require(abs(a["radius_mm"]-b["radius_mm"])<.001,"check chain assignment")
            require((a["teeth"],b["teeth"])==(case[key]["driver"],case[key]["driven"]),key)
            rows[key]=dict(target=name,assumed_driver=a,assumed_driven=b,
                           distance_mm=round(float(gap),5),offset_y_mm=abs(round(y1-y2,5)),
                           ratio=b["teeth"]/a["teeth"])
        w=wheels(side,sign,clouds)
        expect=case["wheel"]
        require(w["magnitude"]==expect["ratio_abs"],"wheel ratio")
        require([w["input"]["teeth"],w["compound"][0]["large"]["teeth"],w["compound"][0]["small"]["teeth"],
                 w["internal_ring"]["teeth"]]==[expect[k] for k in ("input","cluster_large","cluster_small","internal")],
                "gear count changed")
        data["sides"][side]=dict(chains=rows,wheel=w)
        proof[side]=clouds
    return data,proof

def drawing(data,proof):
    """CAD witness plate. Dots are real OBJ vertices, lines and text are annotations."""
    import html
    buf=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1120 616" width="1120" height="616">',
         '<rect width="1120" height="616" fill="#0b131d"/>',
         '<g font-family="Segoe UI,Microsoft YaHei,sans-serif" fill="#e4edf5">']
    def label(x,y,txt,sz=15,c="#cedaea",bold=400,anchor="start"):
        buf.append(f'<text x="{x}" y="{y}" font-size="{sz}" fill="{c}" text-anchor="{anchor}" font-weight="{bold}">{html.escape(txt)}</text>')
    def line(x1,y1,x2,y2,col="#466583"):
        buf.append(f'<line x1="{x1}" x2="{x2}" y1="{y1}" y2="{y2}" stroke="{col}" stroke-dasharray="4 5"/>')
    def dots(points,x,y,scale,color,size=1.7):
        for a,b in points:
            buf.append(f'<circle cx="{x+scale*a:.2f}" cy="{y-scale*b:.2f}" r="{size}" fill="{color}"/>')
    mint,amber,blue,muted="#5ce1c6","#ffbd6a","#88b8ff","#95aac1"
    label(32,39,"北极星   /   传动几何复核",24,"#f0f6ff",600)
    label(1088,38,"左侧轴向切片    ·    右侧独立数齿一致",15,muted,400,"end")
    for x,w in [(26,628),(672,422)]:
        buf.append(f'<rect x="{x}" y="66" width="{w}" height="472" rx="14" fill="#111e2c" stroke="#26394d"/>')
    label(50,102,"髋关节   ·   两条独立链路",18,"#fff",600)
    label(629,102,"+ X 车头 →",14,muted,400,"end")
    label(695,102,"轮端   ·   两级齿面叠合投影",18,"#fff",600)
    clouds=proof["left"]
    for y,n,c,tag in [(193,"arm117",mint,"前侧    17 → 17 齿    /    117 臂"),
                      (382,"arm217",amber,"后侧    21 → 21 齿    /    217 臂")]:
        label(49,y-49,tag,15,c,600)
        pts=clouds[n+"driver"];x0,z0=pts.mean(0)
        scale=1.67
        x=418 if n=="arm117" else 440
        line(x,y,x+x0*scale,y-z0*scale)
        dots(pts,x,y,scale,c,2)
        dots(clouds[n+"driven"],x,y,scale,c,2)
        for a,b,txt in [(x+x0*scale,y-z0*scale,"电机侧"),(x,y,"臂侧")]:
            label(a,b+5,txt,14,"#d6e7f5",400,"middle")
        label(49,y+4,"轴距 99.24 mm",15)
        label(49,y+33,"推算 1 ∶ 1",15,c)
    label(49,512,"按半径、轴向位置配对。两组链路分行显示。",14,muted)
    # Different planes of the compound are superimposed about the same axis.
    origin=kin.W*1000
    for key,pts in clouds.items():
        if key.startswith("arm"):continue
        col=blue if key=="out" else amber if key=="in" else mint if key.startswith("big") else "#f6e2c5"
        dots(pts-origin,881,299,5.45,col,1.35 if key=="out" else 1.55)
    label(697,490,"17 齿输入",15,amber,600)
    label(795,490,"40 / 10 齿双联 × 3",15,mint,600)
    label(1069,490,"67 齿内圈",15,blue,600,"end")
    label(697,515,"固定中间轴假设下，推算 268 / 17 ≈ 15.765",14,muted)
    label(32,575,"每个点是 OBJ 中截取的一个齿顶边缘顶点，每齿两点。齿数由圆周周期复核，转向和固定件仍需现场确认。",15)
    label(32,598,"来源   northstar.urdf    /    base_link    /    left & right arm117, arm217, carrier",13,muted)
    return "\n".join(buf+["</g></svg>"])

if __name__=="__main__":
    data,proof=analyze()
    OUT.mkdir(exist_ok=True)
    (OUT/"transmission.json").write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False),encoding="utf8")
    (OUT/"transmission.svg").write_text(drawing(data,proof),encoding="utf8")
    for side,info in data["sides"].items():
        print(side,[v["ratio"] for v in info["chains"].values()],info["wheel"]["magnitude"])
