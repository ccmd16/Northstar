"""Planar Northstar linkage in the assembly frame. SI units, positive rotation about +Y."""
from __future__ import annotations

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import brentq

ROOT = Path(__file__).resolve().parent
CONFIG = json.loads((ROOT / "config/northstar.json").read_text(encoding="utf-8"))
URDF = ET.parse(ROOT / CONFIG["source"]).getroot()
SIDES = ("left", "right")
NAMES = ("arm217", "arm117", "bar139", "rocker", "carrier", "bar100", "spring_barrel", "spring_rod", "wheel")
PINS = (("rocker_to_arm217", "rocker", "arm217"),
        ("bar100_to_rocker", "bar100", "rocker"),
        ("spring_rod_to_arm217", "spring_rod", "arm217"))
ORIGIN = {"base_link": np.zeros(3)}
REL = {}
for j in URDF.findall("joint"):
    n = j.find("child").get("link")
    if n.startswith(("left_", "right_")):
        assert j.find("origin").get("rpy", "0 0 0") == "0 0 0"
        REL[n] = np.fromstring(j.find("origin").get("xyz"), sep=" ")
        ORIGIN[n] = ORIGIN[j.find("parent").get("link")] + REL[n]
RADIUS = float(URDF.find("link[@name='left_wheel']/collision/geometry/cylinder").get("radius"))
TRACK = ORIGIN["left_wheel"][1] - ORIGIN["right_wheel"][1]
SLIDE = URDF.find("joint[@name='left_spring_rod_joint']/limit")
STROKE = (float(SLIDE.get("lower")), float(SLIDE.get("upper")))
PIVOTS = {k: np.array(v) for k, v in CONFIG["geometry"]["pins_xz"].items()}
B, C, D, G, W, S = (ORIGIN["left_" + n][[0, 2]] for n in
                  ("bar139", "rocker", "carrier", "bar100", "wheel", "spring_barrel"))
E, F, P = (PIVOTS[n] for n, _, _ in PINS)
norm = np.linalg.norm
ZERO_SPRING = norm(P-S)


def rotate(q, v):
    c, s = math.cos(q), math.sin(q)
    return np.array([c*v[0]+s*v[1], -s*v[0]+c*v[1]])


def angle(v, origin):
    return math.atan2(v[0]*origin[1] - v[1]*origin[0], v @ origin)


def intersection(a, b, ra, rb, sign):
    l = norm(b-a)
    if l < 1e-9:
        raise ValueError("Coincident linkage centres")
    u = (b-a) / l
    along = (ra*ra-rb*rb+l*l) / (2*l)
    normal2 = ra*ra-along*along
    if normal2 < 1e-12:
        raise ValueError("Unreachable or singular linkage branch")
    return a + along*u + sign*math.sqrt(normal2)*np.array([-u[1], u[0]])


def orientation(a, b):
    return math.copysign(1, a[0]*b[1]-a[1]*b[0])


def solve_difference(delta):
    """Fix arm217 at zero. Solve the two four-bar loops and the gas strut."""
    b = rotate(delta, B)
    c = intersection(b, E, norm(C-B), norm(C-E), orientation(E-B, C-B))
    rocker = angle(c-E, C-E)
    bar139 = angle(c-b, C-B)
    f = E + rotate(rocker, F-E)
    g = intersection(D, f, norm(G-D), norm(G-F), orientation(F-D, G-D))
    carrier = angle(g-D, G-D)
    wheel = D + rotate(carrier, W-D)
    spring = D + rotate(carrier, S-D)
    travel = norm(P-spring) - ZERO_SPRING
    return dict(arm217=0., arm117=delta, bar139=bar139-delta,
                rocker=rocker-bar139, carrier=carrier, bar100=angle(f-g, F-G)-carrier,
                spring_barrel=angle(P-spring, P-S)-carrier, spring_rod=travel, wheel=0.,
                length=float(norm(wheel)), angle=math.atan2(-wheel[0], -wheel[1]))


def pose(length, leg_angle=0.0):
    """Effective leg length = hip to wheel centre. Angle > 0 moves wheel rearward."""
    delta = brentq(lambda v: solve_difference(v)["length"]-length, -.25, 1.45, xtol=1e-13)
    q = solve_difference(delta)
    if not STROKE[0] <= q["spring_rod"] <= STROKE[1]:
        raise ValueError("Gas strut travel exceeded")
    q["arm217"] = leg_angle - q["angle"]
    q["arm117"] += q["arm217"]
    q["angle"] = leg_angle
    return q


def pin_local(side, name, body):
    x, z = PIVOTS[name]
    y = ORIGIN[side + ("_spring_rod" if name.startswith("spring") else "_rocker")][1]
    return np.array([x, y, z]) - ORIGIN[side+"_"+body]


def verify_pins():
    """Independent fits on selected circular mesh edges, evaluated in the assembly frame."""
    # Radius pairs picked on the two mating objects. Roundoff is from the OBJ export.
    rings = [(7., 8.025), (7., 4.05), (3., 7.)]
    rows = []
    for side in SIDES:
        for (pin, a, b), radii in zip(PINS, rings):
            for body, radius in zip((a,b), radii):
                name = side+"_"+body
                vertices = np.array([line.split()[1:4] for line in
                    (ROOT/"source/meshes"/(name+".obj")).read_text().splitlines()
                    if line.startswith("v ")], dtype=float)
                pts = (vertices+ORIGIN[name])[:, [0,2]]*1000
                expected = PIVOTS[pin]*1000
                pts = np.unique(pts[np.abs(norm(pts-expected, axis=1)-radius)<.003], axis=0)
                if len(pts) < 6:
                    raise AssertionError((name, pin, "insufficient ring data", len(pts)))
                lhs = np.c_[2*pts, np.ones(len(pts))]
                x, z, r2 = np.linalg.lstsq(lhs, np.sum(pts**2, axis=1), rcond=None)[0]
                fit = np.array([x,z])
                rows.append(dict(pin=pin, body=name, points=len(pts), centre_xz_mm=fit.tolist(),
                                 radius_mm=math.sqrt(r2+fit@fit), error_mm=float(norm(fit-expected))))
    return rows
