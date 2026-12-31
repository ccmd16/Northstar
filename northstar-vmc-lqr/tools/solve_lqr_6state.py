#!/usr/bin/env python3
"""First-principles 6-state coupled LQR + VMC solver & nonlinear verifier for Northstar.

Coordinates (chassis +X forward, +Y left, +Z up):
  State x_vec = [theta, dtheta, x, dx, phi, dphi]^T
    theta  : virtual leg tilt from vertical (rad, + = hip forward of wheel = wheel swept back)
    x      : wheel ground displacement forward (m)
    phi    : chassis pitch angle (rad, + = nose down)
  Input u_vec = [T_w, T_p]^T (PER SIDE, i.e., half of total 2-leg torques):
    T_w    : wheel torque per wheel (N*m, + = drives wheel forward +X)
    T_p    : virtual hip torque per leg (N*m, + = sweeps wheel backward +theta0, reacts nose-UP -phi on body)

Derives linearized (A(L0), B(L0)) from exact 3-body planar Lagrangian
(wheel + leg pendulum + rigid body with CoM above hip), solves LQR across
L0 in [0.14, 0.28] m, fits quadratic K(L0) polynomials, and simulates
forward/backward self-start, variable leg height, and step disturbances.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import numpy as np
from scipy.linalg import solve_continuous_are

G = 9.80665

# Physical parameters for loaded Northstar (18.0 kg URDF / 14.85 kg chassis + ~3.15 kg gimbal/feeder)
PARAMS = {
    "R": 0.050,        # wheel radius (m)
    "m_w": 1.00,       # wheel + rotor equivalent mass per side (kg)
    "I_w": 0.0045,     # wheel + reflected rotor inertia per side (kg*m^2)
    "m_p": 0.70,       # moving leg mass per side (kg)
    "M": 18.50,        # real loaded sprung mass (2026-12-31 #CAL_LEG FN=100 N/leg @ tall)
    "I_M": 0.44,       # sprung body pitch inertia scaled for loaded chassis+gimbal+feeder
    "l_M": 0.165,      # elevated CoM height with gimbal + feeder mounted
    "kt_w": (0.3 / (3591.0 / 187.0)) * (268.0 / 17.0),  # 0.24628 Nm/A per wheel
}


def leg_inertia(L0: float) -> tuple[float, float, float]:
    """Return (L_p, L_m, I_p) for virtual leg length L0 (m)."""
    L_p = 0.50 * L0            # wheel -> leg CoM
    L_m = 0.50 * L0            # leg CoM -> hip
    I_p = PARAMS["m_p"] * (L0 ** 2) / 12.0 + 0.004
    return L_p, L_m, I_p


def linearize_6state(L0: float) -> tuple[np.ndarray, np.ndarray]:
    """Exact linearized 6-state equations around upright equilibrium (theta=0, phi=0).
    Uses total 2-wheel / 2-leg torques U = [2*Tw, 2*Tp], then scales B for per-side input [Tw, Tp].

    Generalized coordinates q = [x, theta, phi]^T:
      wheel center: (x, R)
      leg CoM (2 sides, mass 2*m_p): x_p = x + L_p*sin(theta), z_p = R + L_p*cos(theta)
      hip joint: x_h = x + L0*sin(theta), z_h = R + L0*cos(theta)
      body CoM (mass M): x_b = x_h + l_M*sin(phi), z_b = z_h + l_M*cos(phi)

    Virtual work of per-side (Tw, Tp) (total 2*Tw, 2*Tp):
      delta_q_wheel = delta_x / R - delta_theta (wheel spins relative to leg)
      delta_theta0  = delta_theta - delta_phi   (leg angle relative to chassis!)
      delta_W = (2*Tw)*(delta_x/R - delta_theta) + (2*Tp)*(delta_theta - delta_phi)
      => Q_x     =  (2/R) * Tw
      => Q_theta = -2*Tw + 2*Tp
      => Q_phi   = -2*Tp
    """
    R = PARAMS["R"]
    mw2 = 2.0 * PARAMS["m_w"]
    Iw2 = 2.0 * PARAMS["I_w"]
    mp2 = 2.0 * PARAMS["m_p"]
    M = PARAMS["M"]
    IM = PARAMS["I_M"]
    lM = PARAMS["l_M"]
    Lp, _, Ip1 = leg_inertia(L0)
    Ip2 = 2.0 * Ip1

    # Mass matrix M_mat for q = [x, theta, phi]^T linearized at theta=0, phi=0:
    # Kinetic energy:
    #   T_w = 0.5*mw2*dx^2 + 0.5*Iw2*(dx/R)^2
    #   T_p = 0.5*mp2*(dx + Lp*dtheta)^2 + 0.5*Ip2*dtheta^2
    #   T_b = 0.5*M*(dx + L0*dtheta + lM*dphi)^2 + 0.5*IM*dphi^2
    M_xx = mw2 + Iw2 / (R * R) + mp2 + M
    M_xt = mp2 * Lp + M * L0
    M_xp = M * lM
    M_tt = mp2 * Lp * Lp + Ip2 + M * L0 * L0
    M_tp = M * L0 * lM
    M_pp = M * lM * lM + IM

    M_mat = np.array([
        [M_xx, M_xt, M_xp],
        [M_xt, M_tt, M_tp],
        [M_xp, M_tp, M_pp],
    ], dtype=float)

    # Gravity stiffness -dV/dq linearized at theta=0, phi=0:
    #   V = mp2*g*Lp*cos(theta) + M*g*(L0*cos(theta) + lM*cos(phi))
    #   -dV/dx     = 0
    #   -dV/dtheta = (mp2*Lp + M*L0)*g * theta
    #   -dV/dphi   = (M*lM)*g * phi
    K_g = np.array([
        [0.0, 0.0, 0.0],
        [0.0, (mp2 * Lp + M * L0) * G, 0.0],
        [0.0, 0.0, M * lM * G],
    ], dtype=float)

    # Generalized force mapping B_q for per-side u = [Tw, Tp]^T:
    B_q = np.array([
        [ 2.0 / R,  0.0],
        [-2.0,      2.0],
        [ 0.0,     -2.0],
    ], dtype=float)

    M_inv = np.linalg.inv(M_mat)
    A_q = M_inv @ K_g   # ddq = A_q @ q + B_dd @ u
    B_dd = M_inv @ B_q

    # Reorder into standard 6-state x_vec = [theta, dtheta, x, dx, phi, dphi]
    # q indices: x=0, theta=1, phi=2
    A = np.zeros((6, 6), dtype=float)
    A[0, 1] = 1.0
    A[2, 3] = 1.0
    A[4, 5] = 1.0
    # d(dtheta)/dt = A_q[1, 1]*theta + A_q[1, 2]*phi
    A[1, 0] = A_q[1, 1]
    A[1, 4] = A_q[1, 2]
    # d(dx)/dt = A_q[0, 1]*theta + A_q[0, 2]*phi
    A[3, 0] = A_q[0, 1]
    A[3, 4] = A_q[0, 2]
    # d(dphi)/dt = A_q[2, 1]*theta + A_q[2, 2]*phi
    A[5, 0] = A_q[2, 1]
    A[5, 4] = A_q[2, 2]

    B = np.zeros((6, 2), dtype=float)
    B[1, :] = B_dd[1, :]
    B[3, :] = B_dd[0, :]
    B[5, :] = B_dd[2, :]
    return A, B


def solve_lqr_gain(L0: float) -> np.ndarray:
    """Solve 2x6 coupled LQR gain K(L0) with hardware-respecting Q/R weights.
    Keeps wheel k_dphi moderate (avoiding the real-vehicle 10 Hz structural resonance)
    while giving hip Tp strong body-pitch & leg-angle authority!
    """
    A, B = linearize_6state(L0)
    # Bryson-tuned Q/R for calm, resonance-free real Northstar hardware:
    # State order: [theta, dtheta, x, dx, phi, dphi]
    Q = np.diag([
        130.0,   # theta (leg tilt)
         10.0,   # dtheta
         22.0,   # x (wheel position)
         28.0,   # dx (wheel velocity)
        360.0,   # phi (chassis pitch — held very level!)
         16.0,   # dphi (chassis pitch rate)
    ])
    R = np.diag([
        22.0,    # Tw (calmer 8 Hz wheel gain -> eliminates visible tall-leg shaking!)
         0.90,   # Tp (strong hip pitch authority for 18.5 kg loaded body!)
    ])
    P = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ P)
    eigs = np.linalg.eigvals(A - B @ K)
    assert np.max(eigs.real) < -0.5, f"Unstable closed-loop at L0={L0}: {eigs}"
    return K


def fit_k_polynomials() -> dict:
    L_grid = np.linspace(0.14, 0.28, 15)
    K_all = np.array([solve_lqr_gain(L) for L in L_grid])  # (15, 2, 6)
    coeffs = np.zeros((2, 6, 3), dtype=float)  # c0 + c1*L + c2*L^2
    max_fit_err = 0.0
    for r in range(2):
        for c in range(6):
            p = np.polyfit(L_grid, K_all[:, r, c], 2)  # [c2, c1, c0]
            coeffs[r, c] = [p[2], p[1], p[0]]
            pred = coeffs[r, c, 0] + coeffs[r, c, 1] * L_grid + coeffs[r, c, 2] * (L_grid ** 2)
            max_fit_err = max(max_fit_err, float(np.max(np.abs(pred - K_all[:, r, c]))))
    return {
        "L_grid": L_grid.tolist(),
        "K_140": K_all[0].tolist(),
        "K_200": solve_lqr_gain(0.20).tolist(),
        "K_280": K_all[-1].tolist(),
        "coeffs_c0_c1_c2": coeffs.tolist(),
        "max_fit_err": max_fit_err,
    }


def eval_K(coeffs: np.ndarray, L0: float) -> np.ndarray:
    L = max(0.13, min(0.29, L0))
    return coeffs[:, :, 0] + coeffs[:, :, 1] * L + coeffs[:, :, 2] * (L * L)


def simulate_case(coeffs: np.ndarray, L0: float, x0: np.ndarray, dur_s: float = 4.0,
                  tw_max: float = 1.60, tp_max: float = 12.0, vel_cmd: float = 0.0) -> dict:
    """Nonlinear 3-body simulation (dt = 2 ms, 500 Hz) verifying 6-state LQR stability."""
    A, B = linearize_6state(L0)
    # Use full nonlinear gravity + inertia at each step
    R = PARAMS["R"]
    mw2, Iw2, mp2, M, IM, lM = (
        2.0 * PARAMS["m_w"], 2.0 * PARAMS["I_w"], 2.0 * PARAMS["m_p"],
        PARAMS["M"], PARAMS["I_M"], PARAMS["l_M"]
    )
    Lp, _, Ip1 = leg_inertia(L0)
    Ip2 = 2.0 * Ip1

    def rhs(s: np.ndarray, tw: float, tp: float) -> np.ndarray:
        th, dth, x, dx, ph, dph = s
        ct, st = math.cos(th), math.sin(th)
        cp, sp = math.cos(ph), math.sin(ph)
        M_mat = np.array([
            [mw2 + Iw2/(R*R) + mp2 + M, (mp2*Lp + M*L0)*ct, M*lM*cp],
            [(mp2*Lp + M*L0)*ct, mp2*Lp*Lp + Ip2 + M*L0*L0, M*L0*lM*math.cos(th - ph)],
            [M*lM*cp, M*L0*lM*math.cos(th - ph), M*lM*lM + IM],
        ])
        # Centrifugal/Coriolis + gravity + generalized torque
        rhs_q = np.array([
            (2.0/R)*tw + (mp2*Lp + M*L0)*st*dth*dth + M*lM*sp*dph*dph,
            -2.0*tw + 2.0*tp + (mp2*Lp + M*L0)*G*st - M*L0*lM*math.sin(th - ph)*dph*dph,
            -2.0*tp + M*lM*G*sp + M*L0*lM*math.sin(th - ph)*dth*dth,
        ])
        ddx, ddth, ddph = np.linalg.solve(M_mat, rhs_q)
        return np.array([dth, ddth, dx, ddx, dph, ddph])

    dt = 0.002
    s = x0.astype(float).copy()
    K = eval_K(coeffs, L0)
    peak_v = 0.0
    peak_tw = 0.0
    peak_tp = 0.0
    for _ in range(int(dur_s / dt)):
        err = s.copy()
        err[3] -= vel_cmd
        if abs(vel_cmd) > 0.01:
            err[2] = 0.0
        u = -K @ err
        tw = max(-tw_max, min(tw_max, float(u[0])))
        tp = max(-tp_max, min(tp_max, float(u[1])))
        peak_tw = max(peak_tw, abs(tw))
        peak_tp = max(peak_tp, abs(tp))
        # RK4
        k1 = rhs(s, tw, tp)
        k2 = rhs(s + 0.5*dt*k1, tw, tp)
        k3 = rhs(s + 0.5*dt*k2, tw, tp)
        k4 = rhs(s + dt*k3, tw, tp)
        s = s + (dt/6.0) * (k1 + 2*k2 + 2*k3 + k4)
        peak_v = max(peak_v, abs(s[3]))
    return {
        "final_th_deg": math.degrees(s[0]),
        "final_phi_deg": math.degrees(s[4]),
        "final_x_m": float(s[2]),
        "final_v_mps": float(s[3]),
        "peak_v_mps": peak_v,
        "peak_tw_A": peak_tw / PARAMS["kt_w"],
        "peak_tp_Nm": peak_tp,
    }


def main() -> int:
    fit = fit_k_polynomials()
    coeffs = np.array(fit["coeffs_c0_c1_c2"])
    print(f"=== 6-State Coupled LQR K(L0) Fit (max poly err = {fit['max_fit_err']:.5f}) ===")
    for name, K in [("140mm", fit["K_140"]), ("200mm", fit["K_200"]), ("280mm", fit["K_280"])]:
        K = np.array(K)
        print(f"  L0={name}:")
        print(f"    Tw = {K[0,0]:+7.3f}*th {K[0,1]:+7.3f}*dth {K[0,2]:+7.3f}*x {K[0,3]:+7.3f}*dx {K[0,4]:+7.3f}*phi {K[0,5]:+7.3f}*dphi")
        print(f"    Tp = {K[1,0]:+7.3f}*th {K[1,1]:+7.3f}*dth {K[1,2]:+7.3f}*x {K[1,3]:+7.3f}*dx {K[1,4]:+7.3f}*phi {K[1,5]:+7.3f}*dphi")

    print("\n=== Nonlinear 6-State Closed-Loop Verification ===")
    cases = [
        ("140mm Rear Self-Start (-14 deg phi, +7 deg leg)", 0.14, np.array([math.radians(7.0), 0, 0, 0, math.radians(-14.0), 0]), 0.0),
        ("140mm Rear Self-Start (-14 deg phi, 0 deg leg)",  0.14, np.array([0.0, 0, 0, 0, math.radians(-14.0), 0]), 0.0),
        ("140mm Front Self-Start (+14 deg phi)",            0.14, np.array([0.0, 0, 0, 0, math.radians(14.0), 0]), 0.0),
        ("200mm Mid Disturbance (-10 deg phi)",             0.20, np.array([math.radians(-4.0), 0, 0, 0, math.radians(-10.0), 0]), 0.0),
        ("280mm Tall Disturbance (+8 deg phi)",             0.28, np.array([math.radians(4.0), 0, 0, 0, math.radians(8.0), 0]), 0.0),
        ("140mm Drive 1.2 m/s",                             0.14, np.zeros(6), 1.2),
    ]
    for label, L0, x0, vcmd in cases:
        res = simulate_case(coeffs, L0, x0, vel_cmd=vcmd)
        print(f"  {label:48s} -> phi={res['final_phi_deg']:+5.2f} deg, th={res['final_th_deg']:+5.2f} deg, "
              f"v={res['final_v_mps']:+5.2f} (peak {res['peak_v_mps']:.2f}) m/s, "
              f"peak_Tw={res['peak_tw_A']:.2f} A, peak_Tp={res['peak_tp_Nm']:.2f} Nm")

    out_path = Path(r"E:\轮腿\northstar-vmc-lqr\data\lqr_6state_fit.json")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(fit, indent=2) + "\n", encoding="utf-8")
    print(f"\nSaved polynomial table to {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
