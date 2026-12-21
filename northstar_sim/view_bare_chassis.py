"""Generate a view of the chassis in the supplied URDF's left-side orientation.
Use it to identify arms, not as a measured pose or a dynamic simulation."""
import numpy as np
import mujoco as mj
from PIL import Image
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from xml.etree import ElementTree as ET
from visual_mounts import add_mounts
import plant

def render():
    root=ET.fromstring(plant.build_xml(meshes=True))
    add_mounts(root)
    for mesh in root.findall('asset/mesh'):
        if mesh.get("name") not in ("base_link","chassis_electronics"): continue
        source=(plant.ROOT/"source/meshes"/mesh.get("file")).read_bytes().splitlines()
        v=np.fromstring(b" ".join(s[2:] for s in source if s.startswith(b"v ")),sep=" ").reshape(-1,3)
        f=np.fromstring(b" ".join(s[2:] for s in source if s.startswith(b"f ")),sep=" ",dtype=int).reshape(-1,3)-1
        n,ix=connected_components(coo_matrix((np.ones(f.size),(f.ravel(),f[:,[1,2,0]].ravel())),shape=(len(v),len(v))),directed=False)
        # Hide outboard panels and their brackets for a direct view of both hip axes.
        expose=np.ones(n,dtype=bool)
        for i in range(n):
            p=v[ix==i]
            lo,hi=p.min(0),p.max(0)
            if lo[2]>.110 or (lo[1]>.2 and hi[1]>.253) or (hi[1]<-.2 and lo[1]<-.253):
                expose[i]=False
        ind,reduced=np.unique(f[expose[ix[f[:,0]]]],return_inverse=True)
        mesh.attrib.pop("file")
        mesh.attrib.pop("content_type",None)
        mesh.set('vertex',plant.fmt(v[ind].ravel()))
        mesh.set('face',' '.join(map(str,reduced.ravel())))
    m=plant.compile_xml(ET.tostring(root,encoding="unicode"))
    d=mj.MjData(m)
    plant.place(m,d,.195,.018)
    d.qpos[2]+=1.
    mj.mj_forward(m,d)
    for i in range(m.ngeom):
        n=m.geom(i).name
        if m.body(m.geom_bodyid[i]).name in ('gooseneck','gimbal_exterior','computer_case') or n.startswith(('visual_case','visual_mount_','visual_light_')):
            m.geom_rgba[i,3]=0
        if n=="visual_left_arm117":m.geom_rgba[i,:3]=[.08,.77,.88]
        if n=="visual_left_arm217":m.geom_rgba[i,:3]=[.99,.62,.13]
    cam=mj.MjvCamera()
    cam.type=mj.mjtCamera.mjCAMERA_FREE
    cam.azimuth=-90;cam.elevation=-25;cam.distance=.965
    cam.lookat[:]=d.xpos[m.body('base_link').id]+np.array([0,.04,-.060])
    opt=mj.MjvOption()
    opt.geomgroup[:]=0
    opt.geomgroup[1]=opt.geomgroup[4]=1
    opt.sitegroup[:]=0
    with mj.Renderer(m,width=1056,height=688) as rend:
        rend.update_scene(d,camera=cam,scene_option=opt)
        Image.fromarray(rend.render()).save(plant.ROOT/"mc02_rx/overview.jpg",quality=95)
if __name__=='__main__':render()
