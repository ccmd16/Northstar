"""Display-only assembly overlay for the Northstar CAD export. Units below are mm."""
from collections import defaultdict
from xml.etree import ElementTree as ET

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

import plant

GROUP = 4
VISUAL = dict(group=str(GROUP), density="0", contype="0", conaffinity="0")
# Bracket bore radius, bracket Y limits, inset shaft radius. Shafts are illustrative.
BORES = {"middle": (3., 93., 98., 2.9), "inner": (2.6, 94., 99., 2.4),
         "outer": (4.1, 93., 101., 3.9)}


def stacks():
    """Each pair of coaxial guides shares one local Y axis on the same side."""
    groups = defaultdict(list)
    for joint in plant.URDF.findall("joint"):
        name = joint.find("child").get("link")
        if not name.startswith("guide_"):
            continue
        if joint.find("parent").get("link") != "base_link" or joint.find("axis").get("xyz") != "0 1 0":
            raise ValueError("Check guide parent and rotation axis for " + name)
        x, y, z = np.fromstring(joint.find("origin").get("xyz"), sep=" ") * 1000.
        cyl = plant.URDF.find(f'link[@name="{name}"]/collision/geometry/cylinder')
        half = float(cyl.get("length")) * 500.
        key = (name.split("_")[1], int(np.sign(y)), round(x, 4), round(z, 4))
        groups[key].extend((y-half, y+half))
    return groups


def mirror_supports(groups):
    """Recover individual left plates by their bores, not by fragile triangle indices."""
    lines = (plant.ROOT/"source/meshes/base_link.obj").read_bytes().splitlines()
    vertices = np.fromstring(b" ".join(s[2:] for s in lines if s.startswith(b"v ")),
                             sep=" ").reshape(-1, 3) * 1000.
    faces = np.fromstring(b" ".join(s[2:] for s in lines if s.startswith(b"f ")),
                          sep=" ", dtype=int).reshape(-1, 3) - 1
    edges = coo_matrix((np.ones(faces.size, dtype=np.int8),
                        (faces.ravel(), faces[:, [1, 2, 0]].ravel())),
                       shape=(len(vertices), len(vertices)))
    _, islands = connected_components(edges, directed=False)
    plates = set()
    for family, side, x, z in groups:
        if family == "outer" or side != 1:
            continue
        if (family, -1, x, z) not in groups:
            raise ValueError("The guide layout is no longer symmetric")
        radius, lo, hi, _ = BORES[family]
        ring = np.abs(np.hypot(vertices[:, 0]-x, vertices[:, 2]-z)-radius) < .002
        for y in (lo, hi):
            ids = islands[ring & (np.abs(vertices[:, 1]-y) < .002)]
            if len(ids) < 10 or np.unique(ids).size != 1:
                raise ValueError(f"Left plate bore not found at {x}, {y}, {z}")
            if np.count_nonzero(ring & (np.abs(vertices[:, 1]+y) < .002)) >= 10:
                raise ValueError("Right support already present in source. Review overlay.")
            plates.add(ids[0])
    if len(plates) != 3:
        raise ValueError("Expected three separate guide plates")
    for component in sorted(plates):
        triangles = faces[islands[faces[:, 0]] == component]
        indices, local = np.unique(triangles, return_inverse=True)
        # Reflect the vertex positions and undo the reflection of the normals.
        yield vertices[indices] * [.001, -.001, .001], local.reshape(-1, 3)[:, [0, 2, 1]]


def add_mounts(root):
    base = root.find("./worldbody/body[@name='base_link']")
    color = base.find("geom[@name='visual_base_link']").get("rgba")
    groups = stacks()
    for i, (vertices, faces) in enumerate(mirror_supports(groups)):
        name = f"guide_support_right_{i}"
        ET.SubElement(root.find("asset"), "mesh", name=name, vertex=plant.fmt(vertices.ravel()),
                      face=" ".join(map(str, faces.ravel())))
        ET.SubElement(base, "geom", name="visual_"+name, type="mesh", mesh=name, rgba=color, **VISUAL)

    for i, ((family, side, x, z), limits) in enumerate(groups.items()):
        _, lo, hi, shaft = BORES[family]
        lower, upper = min(*limits, side*lo, side*hi), max(*limits, side*lo, side*hi)
        ends = np.array([x, lower-.5, z, x, upper+.5, z]) * .001
        ET.SubElement(base, "geom", name=f"visual_guide_axle_{i}", type="cylinder",
                      fromto=plant.fmt(ends), size=plant.fmt([shaft*.001]),
                      rgba=".60 .65 .71 1", **VISUAL)

    # The fixed enclosure and carrier are separated in the source mesh.
    # Two schematic spacers span the gap along the two rows of enclosure holes.
    # They are NOT measured mounting hardware or part of the mass model.
    for i, (x, z) in enumerate(((-47.074, 201.806), (-45.765, 236.781))):
        ET.SubElement(base, "geom", name=f"visual_case_spacer_{i}", type="box",
                      pos=plant.fmt([x*.001, -.0355359, z*.001]), size=".023 .0085359 .004",
                      euler="0 .03739 0", rgba=".24 .28 .32 1", **VISUAL)


def visual_model():
    root = ET.fromstring(plant.build_xml(meshes=True))
    add_mounts(root)
    return plant.compile_xml(ET.tostring(root, encoding="unicode"))
