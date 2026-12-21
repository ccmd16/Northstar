"""Compute equilibrium, support torques and discrete LQR from the Northstar MJCF.

The physical simulator is never reset or projected onto the design manifold while
stepping. This offline reduction is only used to generate the gain schedule.
"""
from __future__ import annotations
import hashlib
import json
import math
import os
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.linalg import expm, solve_discrete_are

import mechanism as kin
import plant
from plant import ROOT, SIM, GENERATED, AXES, RADIUS, SIDES, TRACK

# Dynamic studies in docs/调试步骤.md and generated/dynamic_validation.json.
# Higher effort cost on both wheels to preserve the provisional 3 Nm envelope.
Q_WEIGHTS = [45., 900., 95., 95., 95., 95., 12., 115., 13., 1.5, 1.5, 1.5, 1.5, 32.]
R_WEIGHTS = [.09, .09, 2., .09, .09, 2.]
COORDS = ["wheel_travel_m", "pitch", "left_arm217", "left_arm117", "right_arm217", "right_arm117", "yaw"]
INPUTS = [a+"_nm" for a in AXES]


def axes(m):
    return np.array([m.joint(a+"_joint").dofadr[0] for a in AXES], dtype=int)


def tangent(m, d, on_ground):
    """Solve 12 projected loop constraints, plus five independent rolling rows on flat ground."""
    keep = [i for i in range(m.nv) if not m.joint(m.dof_jntid[i]).name.startswith("guide_")]
    ident = np.eye(m.nv)
    axes_v = axes(m)
    jac = np.zeros((3, m.nv))
    rows = []
    # The linkage lies in the base XZ plane. Each pin has two independent planar constraints.
    base_R = d.xmat[m.body("base_link").id].reshape(3,3)
    for a,b in zip(m.eq_obj1id, m.eq_obj2id):
        mj.mj_jacSite(m,d,jac,None,a)
        diff = jac.copy()
        mj.mj_jacSite(m,d,jac,None,b)
        rows.extend((base_R.T @ (diff-jac))[[0,2]])
    if on_ground:
        fwd = base_R[:,0].copy()
        fwd[2] = 0.
        fwd /= np.linalg.norm(fwd)
        lateral = np.array([-fwd[1], fwd[0], 0.])
        roll_rows, long_rows = [], []
        for side in SIDES:
            jv, jw = np.zeros_like(jac), np.zeros_like(jac)
            mj.mj_jacBody(m, d, jv, jw, m.body(side+"_wheel").id)
            rows.extend([jv[2], fwd @ jv - RADIUS*(lateral @ jw)])
            roll_rows.append(lateral @ jv + RADIUS*(fwd @ jw))
            long_rows.append(fwd @ jv)
        rows.append(np.mean(roll_rows,axis=0))
        states = [np.mean(long_rows,axis=0), ident[4], *ident[axes_v[[0,1,3,4]]], ident[5]]
    else:
        states = ident[axes_v]
    size = len(states)
    mat = np.vstack((rows, states))[:, keep]
    assert mat.shape == (len(keep), len(keep))
    rhs = np.zeros((len(keep), size))
    rhs[-size:] = np.eye(size)
    proj = np.zeros((m.nv,size))
    proj[keep] = np.linalg.solve(mat, rhs)
    return proj


def support(m,d,ground=True):
    P = tangent(m,d,ground)
    B = P[axes(m)].T
    g = P.T @ (d.qfrc_bias - d.qfrc_actuator - d.qfrc_passive)
    u = np.linalg.lstsq(B,g,rcond=1e-12)[0]
    return P, B, g, u


def lqr_point(m, length, qweights=Q_WEIGHTS, rweights=R_WEIGHTS, period=None):
    period = period or SIM["control_period_s"]
    d = mj.MjData(m)
    a = plant.equilibrium(m,length)
    plant.place(m,d,length,a)
    mass_height=float(m.body_mass.sum()*d.subtree_com[m.body("base_link").id,2])
    P, B, g, u = support(m,d)
    residual = float(np.linalg.norm(g - B @ u, ord=np.inf))
    if residual>1e-6:
        raise ValueError(f"Gravity support residual {residual}")
    d.ctrl[:6] = u
    mj.mj_forward(m,d)
    M = np.empty((m.nv,m.nv))
    mj.mj_fullM(m,d,M)
    H = P.T @ M @ P
    damping = P.T @ np.diag(m.dof_damping) @ P
    x0 = d.qpos.copy()
    K = np.zeros((7,7))
    eps = 1e-6
    for i in range(7):
        for s in (-1,1):
            d.qpos[:] = x0
            mj.mj_integratePos(m,d.qpos,P[:,i],s*eps)
            mj.mj_forward(m,d)
            Pi = tangent(m,d,True)
            K[:,i] += s*(Pi.T @ (d.qfrc_bias - d.qfrc_actuator - d.qfrc_passive))/(2*eps)
    A = np.block([[np.zeros((7,7)), np.eye(7)],[-np.linalg.solve(H,K),-np.linalg.solve(H,damping)]])
    Bu = np.vstack((np.zeros((7,6)),np.linalg.solve(H,B)))
    aug = np.zeros((20,20))
    aug[:14,:14], aug[:14,14:] = A,Bu
    zoh = expm(period*aug)
    Ad,Bd = zoh[:14,:14], zoh[:14,14:]
    Q,R = np.diag(qweights),np.diag(rweights)
    X = solve_discrete_are(Ad,Bd,Q,R)
    feedback = np.linalg.solve(R + Bd.T@X@Bd, Bd.T@X@Ad)
    radius = float(max(abs(np.linalg.eigvals(Ad - Bd@feedback))))
    if not radius < 1.:
        raise ValueError("Unstable reduced linearization")
    q = kin.pose(length,a)
    dh = .00001
    delta = q["arm117"]-q["arm217"]
    plus,minus = (kin.solve_difference(delta+i*dh) for i in (1,-1))
    return dict(length_m=length, angle_rad=a, hip_q_rad=[q["arm217"],q["arm117"]]*2,
                hip_delta_rad=delta, spring_travel_m=q["spring_rod"], mass_height_kgm=mass_height,
                carrier_per_delta=(plus["carrier"]-minus["carrier"])/(2*dh),
                length_per_delta=(plus["length"]-minus["length"])/(2*dh),
                angle_per_delta=(plus["angle"]-minus["angle"])/(2*dh),
                support_nm=u.tolist(), K=feedback.tolist(), gravity_residual=residual,
                reduced_spectral_radius=radius, inertia_condition=float(np.linalg.cond(H)),
                open_growth_per_s=float(max(np.linalg.eigvals(A).real)),
                linear_model=dict(Ad=Ad.tolist(), Bd=Bd.tolist()))


def make_schedule(profile="cad", gas=0., **kwargs):
    m = plant.model(profile, True, gas=gas)
    bench = plant.model(profile, False, gas=gas)
    db = mj.MjData(bench)
    points=[]
    for h in SIM["height_grid_mm"]:
        length = h/1000
        row = lqr_point(m,length,**kwargs)
        plant.place(bench,db,length,0.)
        u = support(bench,db,False)[-1]
        qb = kin.pose(length)
        row.update(bench_hip_rad=[qb["arm217"],qb["arm117"]]*2,bench_nm=u.tolist())
        points.append(row)
    return dict(schema=1, profile=profile, gas_n=gas, kind="simulation_only",
                state_order=COORDS+[n+"_rate" for n in COORDS], input_order=INPUTS,
                period_s=kwargs.get("period",SIM["control_period_s"]),
                q_weights=kwargs.get("qweights",Q_WEIGHTS),r_weights=kwargs.get("rweights",R_WEIGHTS),
                model_mass_kg=float(m.body_mass.sum()), points=points)


def fingerprint():
    files = ["plant.py","mechanism.py","design.py","config/northstar.json",
             "measurements.json","source/northstar.urdf","generated/imported.xml"]
    h = hashlib.sha256()
    for name in files:
        h.update((ROOT/name).read_bytes())
    h.update(mj.__version__.encode())
    return h.hexdigest()


def schedule(profile="cad", gas=0., force=False):
    if profile not in plant.MASS_NAMES or not np.isfinite(gas) or gas < 0 or gas > 600:
        raise ValueError("Bad profile or spring force")
    filename = GENERATED / f"lqr_{profile}_{gas:g}N.json"
    identifier = fingerprint()
    if not force and filename.exists():
        cache = json.loads(filename.read_text(encoding="utf-8"))
        if cache.get("fingerprint") == identifier and cache.get("gas_n")==gas:
            return cache
    data = make_schedule(profile, gas)
    data["fingerprint"] = identifier
    tmp = filename.with_suffix(f".{os.getpid()}.{time.monotonic_ns()}.tmp")
    tmp.write_text(json.dumps(data,indent=2,allow_nan=False),encoding="utf-8")
    tmp.replace(filename)
    return data


if __name__ == "__main__":
    for key in plant.MASS_NAMES:
        table = schedule(key)
        for point in table["points"]:
            print(key, round(point["length_m"]*1000), np.round(point["support_nm"],3),
                  round(point["reduced_spectral_radius"],7), np.round(point["bench_nm"],3))
