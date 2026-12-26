#!/usr/bin/env python3
"""Independent URDF + 57-mesh closed-chain geometry verifier for Northstar.

Reads ONLY northstar-handoff/geometry/northstar.urdf, the 57 mesh .obj files,
source-manifest.csv, ac-model.csv, and cad-transmission.json.
Never imports legacy simulation code and never writes CAD estimates into
calibrated robot parameters.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import pathlib
import xml.etree.ElementTree as ET


def sha256_file(path: pathlib.Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_vec3(attr: str | None) -> tuple[float, float, float]:
    if not attr:
        return (0.0, 0.0, 0.0)
    parts = [float(x) for x in attr.strip().split()]
    return (parts[0], parts[1], parts[2])


def rot_y(rad: float, xz: tuple[float, float]) -> tuple[float, float]:
    """Right-hand rotation around +Y in (X forward, Z up) coordinates:
    x' = x*cos(q) + z*sin(q), z' = -x*sin(q) + z*cos(q).
    """
    c = math.cos(rad)
    s = math.sin(rad)
    return (xz[0] * c + xz[1] * s, -xz[0] * s + xz[1] * c)


def add2(a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float]:
    return (a[0] + b[0], a[1] + b[1])


def dist2(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def audit_urdf_and_meshes(handoff_dir: pathlib.Path) -> dict:
    urdf_path = handoff_dir / "geometry" / "northstar.urdf"
    manifest_path = handoff_dir / "source-manifest.csv"
    ac_model_path = handoff_dir / "data" / "ac-model.csv"
    cad_trans_path = handoff_dir / "data" / "cad-transmission.json"

    with manifest_path.open(encoding="utf-8-sig") as f:
        manifest_rows = list(csv.DictReader(f))

    mesh_rows = [r for r in manifest_rows if r["local_path"].startswith("geometry/meshes/")]
    urdf_manifest = next(r for r in manifest_rows if r["local_path"] == "geometry/northstar.urdf")

    urdf_sha = sha256_file(urdf_path)
    urdf_sha_ok = urdf_sha == urdf_manifest["sha256"]

    mesh_mismatches: list[str] = []
    for r in mesh_rows:
        p = handoff_dir / r["local_path"]
        if not p.exists() or sha256_file(p) != r["sha256"]:
            mesh_mismatches.append(r["local_path"])

    tree = ET.parse(urdf_path)
    root = tree.getroot()

    links = {}
    referenced_meshes = set()
    for link in root.findall("link"):
        lname = link.attrib["name"]
        cols = []
        for col in link.findall("collision"):
            org = col.find("origin")
            geom = col.find("geometry")
            cyl = geom.find("cylinder") if geom is not None else None
            cols.append({
                "name": col.attrib.get("name", ""),
                "xyz": parse_vec3(org.attrib.get("xyz") if org is not None else None),
                "rpy": parse_vec3(org.attrib.get("rpy") if org is not None else None),
                "cylinder_radius": float(cyl.attrib["radius"]) if cyl is not None else None,
                "cylinder_length": float(cyl.attrib["length"]) if cyl is not None else None,
            })
        for vis in link.findall("visual"):
            mesh_el = vis.find("./geometry/mesh")
            if mesh_el is not None:
                referenced_meshes.add(mesh_el.attrib["filename"])
        links[lname] = {"collisions": cols}

    joints = {}
    for j in root.findall("joint"):
        jname = j.attrib["name"]
        org = j.find("origin")
        axis = j.find("axis")
        joints[jname] = {
            "type": j.attrib["type"],
            "parent": j.find("parent").attrib["link"],
            "child": j.find("child").attrib["link"],
            "xyz": parse_vec3(org.attrib.get("xyz") if org is not None else None),
            "axis": parse_vec3(axis.attrib.get("xyz") if axis is not None else None),
        }

    # Extract symmetric planar leg linkage lengths in sagittal (X, Z) plane (unit: mm)
    sides = {}
    for side in ("left", "right"):
        hip_217 = joints[f"{side}_arm217_joint"]["xyz"]
        hip_117 = joints[f"{side}_arm117_joint"]["xyz"]
        j_carrier = joints[f"{side}_carrier_joint"]["xyz"]
        j_wheel = joints[f"{side}_wheel_joint"]["xyz"]
        j_bar100 = joints[f"{side}_bar100_joint"]["xyz"]
        j_bar139 = joints[f"{side}_bar139_joint"]["xyz"]
        j_rocker = joints[f"{side}_rocker_joint"]["xyz"]

        wheel_cyl = links[f"{side}_wheel"]["collisions"][0]
        bar100_cyl = links[f"{side}_bar100"]["collisions"][0]
        rocker_cyl = links[f"{side}_rocker"]["collisions"][0]

        # Zero-pose global (X, Z) positions in URDF assembly pose
        p_hip = (hip_217[0], hip_217[2])
        p_knee_rear = add2(p_hip, (j_carrier[0], j_carrier[2]))
        p_wheel_zero = add2(p_knee_rear, (j_wheel[0], j_wheel[2]))
        p_carrier_bar100 = add2(p_knee_rear, (j_bar100[0], j_bar100[2]))
        # bar100 cylinder center is midpoint of its two pins in zero pose
        v_bar100_tip = (2.0 * bar100_cyl["xyz"][0], 2.0 * bar100_cyl["xyz"][2])
        p_bar100_tip_zero = add2(p_carrier_bar100, v_bar100_tip)

        p_front_elbow = add2((hip_117[0], hip_117[2]), (j_bar139[0], j_bar139[2]))
        p_rocker_pin_zero = add2(p_front_elbow, (j_rocker[0], j_rocker[2]))
        v_rocker_far_zero = (2.0 * rocker_cyl["xyz"][0], 2.0 * rocker_cyl["xyz"][2])
        p_rocker_far_zero = add2(p_rocker_pin_zero, v_rocker_far_zero)

        sides[side] = {
            "hip_y_m": hip_217[1],
            "coaxial_hip_xz_delta_mm": dist2((hip_217[0], hip_217[2]), (hip_117[0], hip_117[2])) * 1000.0,
            "lengths_mm": {
                "arm217": math.hypot(j_carrier[0], j_carrier[2]) * 1000.0,
                "arm117": math.hypot(j_bar139[0], j_bar139[2]) * 1000.0,
                "bar139": math.hypot(j_rocker[0], j_rocker[2]) * 1000.0,
                "carrier_to_wheel": math.hypot(j_wheel[0], j_wheel[2]) * 1000.0,
                "carrier_to_bar100": math.hypot(j_bar100[0], j_bar100[2]) * 1000.0,
                "bar100": math.hypot(v_bar100_tip[0], v_bar100_tip[1]) * 1000.0,
                "rocker_chord": rocker_cyl["cylinder_length"] * 1000.0,
                "wheel_radius": wheel_cyl["cylinder_radius"] * 1000.0,
            },
            "urdf_zero_pose_mm": {
                "wheel_x_forward_mm": p_wheel_zero[0] * 1000.0,
                "wheel_d_down_mm": -p_wheel_zero[1] * 1000.0,
                "effective_leg_length_mm": math.hypot(p_wheel_zero[0], p_wheel_zero[1]) * 1000.0,
                "rocker_far_to_knee_rear_mm": dist2(p_rocker_far_zero, p_knee_rear) * 1000.0,
                "rocker_mid_to_bar100_tip_check_mm": dist2(p_bar100_tip_zero, p_rocker_far_zero) * 1000.0,
            },
        }

    # Guide roller lowest contact plane in base_link frame (for passive A320/C140 ground plane check)
    guide_lowest_z_m = 0.0
    guide_counts = {"outer": 0, "middle": 0, "inner": 0}
    for jname, jinfo in joints.items():
        if jname.startswith("guide_"):
            cname = jinfo["child"]
            rad = links[cname]["collisions"][0]["cylinder_radius"]
            bottom_z = jinfo["xyz"][2] - rad
            if bottom_z < guide_lowest_z_m:
                guide_lowest_z_m = bottom_z
            if "outer" in cname:
                guide_counts["outer"] += 1
            elif "middle" in cname:
                guide_counts["middle"] += 1
            elif "inner" in cname:
                guide_counts["inner"] += 1

    # Independently verify open-tree 2-link reach (arm217 -> carrier -> wheel) against ac-model.csv
    j_carrier_l = (joints["left_carrier_joint"]["xyz"][0], joints["left_carrier_joint"]["xyz"][2])
    j_wheel_l = (joints["left_wheel_joint"]["xyz"][0], joints["left_wheel_joint"]["xyz"][2])

    ac_checks = []
    with ac_model_path.open(encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            target_x = float(row["x_forward_mm"]) / 1000.0
            target_z = -float(row["d_down_mm"]) / 1000.0
            target_len = math.hypot(target_x, target_z)
            # Law of cosines on triangle (Hip, RearKnee, Wheel)
            l1 = math.hypot(*j_carrier_l)
            l2 = math.hypot(*j_wheel_l)
            cos_gamma = (l1 * l1 + l2 * l2 - target_len * target_len) / (2.0 * l1 * l2)
            feasible = -1.0 <= cos_gamma <= 1.0
            hip_height_check_mm = (-guide_lowest_z_m) * 1000.0
            ac_checks.append({
                "case": row["case"],
                "source": "model_only_not_calibrated",
                "target_length_mm": float(row["length_mm"]),
                "recomputed_length_mm": target_len * 1000.0,
                "guide_plane_hip_height_mm": hip_height_check_mm,
                "csv_hip_height_mm": float(row["hip_height_mm"]),
                "hip_height_diff_mm": abs(hip_height_check_mm - float(row["hip_height_mm"])),
                "two_link_triangle_feasible": feasible,
            })

    cad_trans = json.loads(cad_trans_path.read_text(encoding="utf-8"))

    return {
        "schema_version": 1,
        "provenance": "urdf_and_cad_mesh_audit_only",
        "applied_to_vehicle_calibration": False,
        "urdf_sha256": urdf_sha,
        "urdf_sha256_verified": urdf_sha_ok,
        "mesh_files_in_manifest": len(mesh_rows),
        "unique_meshes_referenced_by_urdf": len(referenced_meshes),
        "mesh_sha256_mismatches": mesh_mismatches,
        "guide_roller_counts": guide_counts,
        "guide_lowest_bottom_z_mm": guide_lowest_z_m * 1000.0,
        "leg_geometry": sides,
        "ac_model_cross_check": ac_checks,
        "cad_transmission_summary": {
            "physical_mapping_confirmed": cad_trans.get("physical_mapping_confirmed"),
            "front_chain_teeth": "17:17 (CAD ratio 1.0, unverified on robot)",
            "rear_chain_teeth": "21:21 (CAD ratio 1.0, unverified on robot)",
            "wheel_gearbox_cad_ratio": cad_trans["sides"]["left"]["wheel"]["rotor_per_wheel"],
            "wheel_measured_on_robot": cad_trans["sides"]["left"]["wheel"]["measured_on_robot"],
        },
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--handoff-dir",
        type=pathlib.Path,
        default=pathlib.Path(__file__).resolve().parents[2] / "northstar-handoff",
    )
    ap.add_argument("--json-out", type=pathlib.Path, default=None)
    args = ap.parse_args()

    report = audit_urdf_and_meshes(args.handoff_dir)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )

    print("=== Northstar URDF & 57-Mesh Closed-Chain Geometry Audit ===")
    print(f"URDF SHA-256 verified: {report['urdf_sha256_verified']} ({report['urdf_sha256'][:16]}...)")
    print(
        f"Meshes verified: {report['mesh_files_in_manifest'] - len(report['mesh_sha256_mismatches'])}"
        f"/{report['mesh_files_in_manifest']} "
        f"(referenced in URDF: {report['unique_meshes_referenced_by_urdf']})"
    )
    l_len = report["leg_geometry"]["left"]["lengths_mm"]
    print(
        "Left leg URDF links (mm): "
        f"arm217={l_len['arm217']:.3f}, arm117={l_len['arm117']:.3f}, "
        f"bar139={l_len['bar139']:.3f}, carrier->wheel={l_len['carrier_to_wheel']:.3f}, "
        f"bar100={l_len['bar100']:.3f}, wheel_R={l_len['wheel_radius']:.3f}"
    )
    print(f"Guide rollers: {report['guide_roller_counts']}, lowest Z={report['guide_lowest_bottom_z_mm']:.4f} mm")
    for chk in report["ac_model_cross_check"]:
        print(
            f"  {chk['case']}: L={chk['recomputed_length_mm']:.3f} mm, "
            f"guide_hip_h={chk['guide_plane_hip_height_mm']:.4f} mm "
            f"(diff={chk['hip_height_diff_mm']:.6f} mm), feasible={chk['two_link_triangle_feasible']}"
        )

    if not report["urdf_sha256_verified"] or report["mesh_sha256_mismatches"]:
        return 1
    if report["mesh_files_in_manifest"] != 57:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
