"""Northstar URDF import audit and read-only MuJoCo web model viewer.

This is a kinematic model inspection stage, NOT a balance simulation.
Original source files are never modified. No motor or firmware connection.
"""
import argparse
import hashlib
import io
import json
import tempfile
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / "source"
OUT = ROOT / "generated"
VIEWS = {"perspective": (135, -20), "side": (90, -10), "front": (0, -10)}


def load_model():
    text = (SOURCE / "northstar.urdf").read_text(encoding="utf-8-sig")
    assets = {p.relative_to(SOURCE).as_posix(): p.read_bytes()
              for p in (SOURCE / "meshes").glob("*.obj")}
    # VFS avoids MuJoCo native path handling failures on this Chinese Windows path.
    model = mujoco.MjModel.from_xml_string(text, assets)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return text, model, data, assets


def audit(text, model, data, assets):
    root = ET.fromstring(text)
    links, joints = root.findall("link"), root.findall("joint")
    masses, inertia_checks, missing_meshes = {}, [], []
    for link in links:
        item = link.find("inertial")
        if item is not None:
            masses[link.get("name")] = float(item.find("mass").get("value"))
            a = {k: float(v) for k, v in item.find("inertia").attrib.items()}
            tensor = np.array([[a['ixx'], a['ixy'], a['ixz']],
                               [a['ixy'], a['iyy'], a['iyz']],
                               [a['ixz'], a['iyz'], a['izz']]])
            ev = np.linalg.eigvalsh(tensor)
            inertia_checks.append({"link": link.get("name"), "eigenvalues": ev.tolist(),
                "positive": bool(ev.min() > 0),
                "triangle_valid": bool(ev[2] <= ev[0] + ev[1] + 1e-12)})
        for mesh in link.findall(".//mesh"):
            if mesh.get("filename") not in assets:
                missing_meshes.append(mesh.get("filename"))
    rows = []
    for j in joints:
        rows.append({"name": j.get("name"), "type": j.get("type"),
                     "parent": j.find("parent").get("link"),
                     "child": j.find("child").get("link"),
                     "origin": j.find("origin").attrib if j.find("origin") is not None else {},
                     "axis": j.find("axis").attrib if j.find("axis") is not None else {},
                     "limit": j.find("limit").attrib if j.find("limit") is not None else None})
    contacts = []
    for c in data.contact:
        contacts.append({"geom1": model.geom(int(c.geom1)).name,
                         "geom2": model.geom(int(c.geom2)).name, "distance_m": float(c.dist)})
    wheel_centers = {side: data.xpos[model.body(side + "_wheel").id].tolist()
                     for side in ("left", "right")}
    summary = {
        "stage": "model_inspection_only", "dynamics_ready": False,
        "mujoco_version": mujoco.__version__,
        "source_sha256": hashlib.sha256((SOURCE / "northstar.urdf").read_bytes()).hexdigest(),
        "source_mass_note": "18 kg assumed; all masses/inertias proportionally scaled; CAD-estimated COM",
        "urdf_links": len(links), "urdf_joints": len(joints),
        "nq": model.nq, "nv": model.nv, "actuators": model.nu, "equalities": model.neq,
        "guide_joints": sum(j['name'].startswith('guide_') for j in rows),
        "free_joints": int(np.sum(model.jnt_type == mujoco.mjtJoint.mjJNT_FREE)),
        "explicit_mass_kg": sum(masses.values()), "compiled_mass_kg": float(model.body_mass.sum()),
        "explicit_link_masses_kg": masses,
        "side_mass_kg": {s: sum(v for k, v in masses.items() if k.startswith(s + '_')) for s in ('left', 'right')},
        "wheel_centers_at_q0_m": wheel_centers,
        "wheel_track_at_q0_m": abs(wheel_centers['left'][1] - wheel_centers['right'][1]),
        "wheel_radius_from_collision_m": float(root.find("link[@name='left_wheel']/collision/geometry/cylinder").get('radius')),
        "mesh_files": len(assets), "missing_meshes": sorted(set(missing_meshes)),
        "inertias": inertia_checks, "joints": rows, "contacts_at_q0": contacts,
        "limitations": ["Base is fixed to world; no ground or free base in raw import",
                        "URDF tree does not specify closed-chain anchor pairs",
                        "No actuators or chain transmission constraints",
                        "Gas spring geometry and 70 mm slide range exist, but no force law",
                        "Most leg rotation joints are continuous; physical travel limits unknown",
                        "Masses are assumptions, not the supplied weighing results",
                        "Initial contacts need checking before dynamics; not evidence of physical interference"],
    }
    OUT.mkdir(exist_ok=True)
    (OUT / "audit.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    with tempfile.TemporaryDirectory(prefix="northstar_") as temp:
        path = Path(temp) / "imported.xml"
        mujoco.mj_saveLastXML(str(path), model)
        imported = ET.fromstring(path.read_text(encoding="utf-8"))
        imported.find('compiler').set('meshdir', '../source/meshes')
        # Saved names retain meshes/ prefix: normalize within the derived MJCF only.
        for mesh in imported.findall('asset/mesh'):
            mesh.set('file', Path(mesh.get('file')).name)
        ET.indent(imported)
        (OUT / "imported.xml").write_text(ET.tostring(imported, encoding="unicode"), encoding="utf-8")
    return summary


class Viewer:
    def __init__(self, model, data, summary):
        self.model, self.data, self.summary = model, data, summary
        self.camera = "perspective"
        self.frames = {}
        # Render on the main thread, cache immutable q0 views for HTTP threads.
        model.vis.global_.offwidth, model.vis.global_.offheight = 1200, 800
        model.vis.headlight.ambient[:] = [.55, .55, .55]
        model.vis.headlight.diffuse[:] = [.8, .8, .8]
        option = mujoco.MjvOption()
        with mujoco.Renderer(model, height=800, width=1200) as renderer:
            for view, (azimuth, elevation) in VIEWS.items():
                cam = mujoco.MjvCamera()
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                cam.lookat[:] = [0, 0, .04]
                cam.distance, cam.azimuth, cam.elevation = 1.3, azimuth, elevation
                option.geomgroup[:] = 1
                option.geomgroup[0] = 0  # Show visual meshes, not collision overlays.
                renderer.update_scene(data, camera=cam, scene_option=option)
                rgb = renderer.render()
                Image.fromarray(rgb).save(OUT / (view + '.png'))
                stream = io.BytesIO()
                Image.fromarray(rgb).save(stream, format='JPEG', quality=90)
                self.frames[view] = stream.getvalue()


def serve(viewer, port):
    class Handler(BaseHTTPRequestHandler):
        def send(self, content, kind, code=200):
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(content)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(content)

        def do_GET(self):
            route = self.path.split('?', 1)[0]
            if route == '/':
                self.send((ROOT / 'viewer.html').read_bytes(), 'text/html; charset=utf-8')
            elif route == '/state':
                state = dict(viewer.summary, camera=viewer.camera, running=False,
                             status='模型检查：未接入动力学闭环与控制器')
                self.send(json.dumps(state, ensure_ascii=False).encode(), 'application/json; charset=utf-8')
            elif route == '/frame.jpg':
                self.send(viewer.frames[viewer.camera], 'image/jpeg')
            else:
                self.send(b'not found', 'text/plain', 404)

        def do_POST(self):
            if self.path != '/camera':
                self.send(b'Control is not enabled in model inspection stage.', 'text/plain', 409)
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 1024:
                    raise ValueError('bad body size')
                value = json.loads(self.rfile.read(size))['camera']
                if value not in VIEWS:
                    raise ValueError('bad camera')
                viewer.camera = value
                self.send(b'{"ok":true}', 'application/json')
            except (ValueError, KeyError, TypeError):
                self.send(b'bad camera', 'text/plain', 400)

        def log_message(self, *args):
            pass

    print(f'Model inspection: http://127.0.0.1:{port}/', flush=True)
    ThreadingHTTPServer(('127.0.0.1', port), Handler).serve_forever()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serve', action='store_true')
    parser.add_argument('--port', type=int, default=8774)
    args = parser.parse_args()
    text, model, data, assets = load_model()
    summary = audit(text, model, data, assets)
    viewer = Viewer(model, data, summary)
    print(json.dumps({k: summary[k] for k in ('mujoco_version', 'nq', 'nv', 'actuators',
                      'equalities', 'compiled_mass_kg', 'side_mass_kg', 'missing_meshes')}, ensure_ascii=False), flush=True)
    if args.serve:
        serve(viewer, args.port)


if __name__ == '__main__':
    main()
