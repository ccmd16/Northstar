"""Independent fit check on the compiled scene, including MuJoCo mesh transforms."""
import json
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

import plant
from display import Display, camera
from visual_mounts import GROUP, add_mounts


def base_vertices(m, d):
    base = m.body("base_link").id
    chunks = []
    for i in range(m.ngeom):
        if m.geom(i).name == "visual_base_link" or m.geom(i).name.startswith("visual_guide_support"):
            k = m.geom_dataid[i]
            start = m.mesh_vertadr[k]
            vertices = m.mesh_vert[start:start + m.mesh_vertnum[k]]
            world = vertices @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]
            chunks.append((world - d.xpos[base]) @ d.xmat[base].reshape(3, 3))
    return np.vstack(chunks) * 1000.


def check_holes(m, d):
    points = base_vertices(m, d)
    missing, errors = [], []
    for i in range(m.nbody):
        name = m.body(i).name
        if not name.startswith("guide_"):
            continue
        assert m.body_parentid[i] == m.body("base_link").id
        x, y, z = m.body_pos[i] * 1000.
        radius, faces = {"outer": (4.1, (93, 101)), "middle": (3, (93, 98)),
                         "inner": (2.6, (94, 99))}[name.split("_")[1]]
        radial = np.hypot(points[:, 0] - x, points[:, 2] - z)
        ring = points[np.abs(radial - radius) < .002]
        for face in faces:
            section = ring[np.abs(ring[:, 1] - np.sign(y) * face) < .002][:, [0, 2]]
            if len(section) < 10:
                missing.append(name)
                break
            q = section - [x, z]
            a = np.column_stack((2*q, np.ones(len(q))))
            offset = np.linalg.lstsq(a, (q*q).sum(axis=1), rcond=None)[0][:2]
            errors.append(np.linalg.norm(offset))
    return missing, max(errors)


def check_axles(m, d):
    ids = [i for i in range(m.ngeom) if m.geom(i).name.startswith("visual_guide_axle_")]
    assert len(ids) == 20
    used = set()
    for i in range(m.nbody):
        if not m.body(i).name.startswith("guide_"):
            continue
        offset = d.xpos[i] - d.geom_xpos[ids]
        directions = d.geom_xmat[ids].reshape(-1, 3, 3)[:, :, 2]
        along = np.abs((offset*directions).sum(axis=1))
        across = np.linalg.norm(np.cross(offset, directions), axis=1)
        matches = np.flatnonzero((across < 1.e-6) & (along < m.geom_size[ids, 1]))
        assert len(matches) == 1, m.body(i).name
        used.add(ids[matches[0]])
    assert len(used) == 20


def same_physics(ref, model):
    assert (ref.nq, ref.nv, ref.nu, ref.neq, ref.njnt) == (
        model.nq, model.nv, model.nu, model.neq, model.njnt)
    assert all(model.joint(j).name == ref.joint(j).name for j in range(ref.njnt))
    for attr in ("body_mass", "body_inertia", "body_ipos", "body_pos", "jnt_axis",
                 "jnt_range", "actuator_gear", "eq_data", "dof_damping"):
        np.testing.assert_array_equal(getattr(model, attr), getattr(ref, attr))
    mounts = model.geom_group == GROUP
    assert np.count_nonzero(mounts) == 25
    assert not np.any(model.geom_contype[mounts] | model.geom_conaffinity[mounts])
    for attr in ("geom_type", "geom_pos", "geom_size", "geom_bodyid", "geom_contype", "geom_conaffinity"):
        np.testing.assert_array_equal(getattr(model, attr)[~mounts], getattr(ref, attr))


def check():
    ref = plant.model(meshes=True)
    raw = mj.MjData(ref)
    mj.mj_forward(ref, raw)
    missing, _ = check_holes(ref, raw)
    assert set(missing) == {f"guide_{part}_{n:02d}" for part in ("middle","inner") for n in range(9,17)}
    view = Display()
    report = dict(source_unmatched=missing, guide_count=38, mirrored_plates=3,
                  schematic_axles=20, schematic_case_spacers=2, poses=[])
    try:
        m, d = view.m, view.d
        same_physics(ref, m)
        assert sum(m.body(i).name.startswith("guide_") for i in range(m.nbody)) == 38
        for length, pitch in ((.17, -.16), (.20, 0.), (.26, .16)):
            plant.place(ref, raw, length, plant.equilibrium(ref, length), pitch)
            d.qpos[:] = raw.qpos
            mj.mj_forward(m, d)
            absent, error = check_holes(m, d)
            assert not absent and error < .001, (absent, error)
            check_axles(m, d)
            assert plant.closure_error(m, d) < 1.e-6
            np.testing.assert_allclose(raw.xpos, d.xpos, atol=1.e-12)
            report["poses"].append(dict(length_mm=length*1000, pitch_rad=pitch,
                                        missing=absent, max_axis_offset_mm=float(error)))
            if length == .2:
                for enabled, label in ((False,"before"), (True,"after")):
                    cam = dict(camera("guides"), mounts=enabled)
                    jpg = view.frame(raw.qpos, False, cam)
                    assert bool(view.opt.geomgroup[GROUP]) == enabled
                    (plant.GENERATED/f"guides_{label}.jpg").write_bytes(jpg)
        view.frame(raw.qpos[7:], True, camera("linkage"))
        assert not view.opt.geomgroup[GROUP]
        view.frame(raw.qpos[7:], True, camera("follow"))
        assert view.opt.geomgroup[GROUP]
        check_axles(m, d)
    finally:
        view.close()

    for mode in ("ground", "bench"):
        path = plant.GENERATED/f"northstar_{mode}.xml"
        source = path.read_text(encoding="utf-8")
        root = ET.fromstring(source)
        add_mounts(root)
        ET.indent(root)
        annotated = ET.tostring(root, encoding="unicode")
        same_physics(plant.compile_xml(source), plant.compile_xml(annotated))
        (plant.GENERATED/f"northstar_{mode}_visual.xml").write_text(annotated, encoding="utf-8")
    report["physics_unchanged"] = True
    (plant.GENERATED/"visual_checks.json").write_text(json.dumps(report, indent=2),encoding="utf-8")
    print("38 guides, 20 axles. Missing before/after:", len(missing), 0)
    print("Ground + bench physics unchanged. Poses:", report["poses"])


if __name__ == "__main__":
    check()
