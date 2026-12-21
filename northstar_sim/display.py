"""Render the physical joint coordinates. Re-use one visual model for both test stands."""
from __future__ import annotations
from io import BytesIO
import math

import mujoco as mj
import numpy as np
from PIL import Image
import plant
from visual_mounts import GROUP, visual_model

VIEWS={"follow":(138,-18,1.43),"side":(90,-5,1.5),"front":(180,-9,1.48),
       "rear":(0,-15,1.53),"top":(90,-87,1.58),"linkage":(83,-7,1.04),
       "guides":(122,-3,.81)}

def camera(name):
    a,e,z=VIEWS[name]
    return dict(view=name,azimuth=a,elevation=e,distance=z,pins=name=="linkage",mounts=True)

class Display:
    def __init__(self,width=1056,height=688):
        self.m=m=visual_model()
        self.d=mj.MjData(m)
        self.renderer=mj.Renderer(m,width=width,height=height)
        self.base=m.body("base_link").id
        self.axles=[m.body(s+"_wheel").id for s in plant.SIDES]
        self.hips=[m.body(s+"_arm217").id for s in plant.SIDES]
        self.opt=mj.MjvOption()
        self.opt.geomgroup[:]=0
        self.opt.geomgroup[1:3]=1
        self.opt.geomgroup[GROUP]=1
        self.opt.sitegroup[:]=0
        self.cam=mj.MjvCamera()
        self.cam.type=mj.mjtCamera.mjCAMERA_FREE
        self.hide=[]
        for i in range(m.ngeom):
            if m.geom_group[i]!=1:continue
            body=m.body(m.geom_bodyid[i]).name
            if not body.startswith(("right_","left_")):self.hide.append(i)
        self.rgba=m.geom_rgba.copy()

    def close(self):
        self.renderer.close()

    def line(self,a,b,color,width=.003):
        sc=self.renderer.scene
        if sc.ngeom>=sc.maxgeom:return
        g=sc.geoms[sc.ngeom]
        mj.mjv_initGeom(g,mj.mjtGeom.mjGEOM_CAPSULE,np.zeros(3),np.zeros(3),np.eye(3).ravel(),
                        np.asarray(color,dtype=np.float32))
        mj.mjv_connector(g,mj.mjtGeom.mjGEOM_CAPSULE,width,a,b)
        sc.ngeom+=1

    def frame(self,qpos,bench,cam):
        m,d=self.m,self.d
        if bench:
            d.qpos[:7]=[0.,0.,.47,1.,0.,0.,0.]
            d.qpos[7:]=qpos
        else:
            d.qpos[:]=qpos
        mj.mj_forward(m,d)
        base=d.xpos[self.base]
        mat=d.xmat[self.base].reshape(3,3)
        yaw=math.degrees(math.atan2(mat[1,0],mat[0,0]))
        axle=np.mean(d.xpos[self.axles],axis=0)
        detail=cam["view"]=="linkage"
        self.opt.geomgroup[GROUP]=int(not detail and cam.get("mounts",True))
        m.geom_rgba[self.hide,3]=.065 if detail else self.rgba[self.hide,3]
        self.cam.lookat[:]=.66*base+.34*axle
        self.cam.lookat[2]=.5*(base[2]+axle[2])+.012 if detail else .57*base[2]+.43*axle[2]+.132
        self.cam.azimuth=cam["azimuth"]+yaw
        self.cam.elevation=cam["elevation"]
        self.cam.distance=cam["distance"]*(1.+min(.38,max(0.,base[2]-axle[2]-.20))*(2.2 if detail else 1.))
        if cam["view"]=="guides":
            self.cam.lookat[:]=base+mat@np.array([.013,-.096,-.086])
            self.cam.distance=cam["distance"]
        self.opt.sitegroup[3]=int(cam["pins"])
        r=self.renderer
        r.update_scene(d,camera=self.cam,scene_option=self.opt)
        if cam["pins"]:
            for i,(hip,wheel) in enumerate(zip(self.hips,self.axles)):
                side=1 if i==0 else -1
                a=d.xpos[hip].copy()
                start=a+mat[:,1]*(side*.27-(a-base)@mat[:,1])
                end=d.xpos[wheel]+mat[:,1]*side*(.27-plant.TRACK/2)
                self.line(start,end,(.1,.98,.87,.92) if i==0 else (1,.72,.24,.96),.0021)
        pixels=r.render()
        image=Image.fromarray(pixels)
        f=BytesIO()
        image.save(f,format="JPEG",quality=89,subsampling=0)
        return f.getvalue()
