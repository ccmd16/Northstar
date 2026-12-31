"""Historical low-stance replay. Local file inputs and analytical reports only."""
from __future__ import annotations

import argparse
import csv
import json
import math as m
import re
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
HISTORY = Path("G:/ChatGPT/rm电控/scratch")
DEFAULT_LOGS = [HISTORY / f"northstar-20261230-{s}" / "retest" for s in ("stance", "reentry")]
JOINTS = ("J3", "J4", "J5", "J6")
KT = (0.3 / (3591 / 187)) * (268 / 17)
RAD = m.pi / 180


def clip(x, limit):
    return max(-limit, min(x, limit))


def check(ok, message):
    if not ok:
        raise ValueError(message)


def load_model(source):
    """Read constants, never import or run any code from the firmware tree."""
    text = (source / "src/core/ns_vmc.c").read_text(encoding="utf-8")
    constants = {key: float(val) * (RAD if deg else 1)
                 for key, val, deg in re.findall(
                     r"static const double k_(\w+)\s*=\s*([-.\d]+)(\s*\* NS_DEG2RAD)?;", text)}
    fit = json.loads((source / "data/lqr_6state_fit.json").read_text(encoding="utf-8"))
    gains = [[a + .14 * (b + .14 * c) for a, b, c in row] for row in fit["coeffs_c0_c1_c2"]]
    check(len(gains) == 2 and all(len(row) == 6 for row in gains), "expected 2x6 fit")
    err = max(abs(a-b) for r, s in zip(gains, fit["K_140"]) for a, b in zip(r, s))
    check(err <= fit["max_fit_err"] + 1e-8, "gain fit mismatch")
    return constants, gains


def rot(q, x, z):
    c, s = m.cos(q), m.sin(q)
    return x*c + z*s, -x*s + z*c


def fk(k, qf, qr):
    """ns_vmc.c:45-91, front/rear radians in software convention."""
    rear = qr + k["qr_a320_model"]
    dq = qf + k["qf_a320_model"] - rear
    ax, az = rot(dq, k["p_bar139_x"], k["p_bar139_z"])
    dx, dz = ax - k["p_piv_x"], az - k["p_piv_z"]
    ld, r = m.hypot(dx, dz), k["r_in_len"]
    cos_a = (r*r + ld*ld - k["bar139_len"]**2) / (2*r*ld)
    check(abs(cos_a) <= 1.000001, "unreachable linkage")
    a = m.atan2(-dz, dx) - m.atan2(-k["r_in0_z"], k["r_in0_x"])
    b = m.acos(clip(cos_a, 1))
    beta = min((m.remainder(a+t, 2*m.pi) for t in (b, -b)), key=lambda v: abs(v-.7*dq))
    rx, rz = rot(beta, k["j_wheel_x"], k["j_wheel_z"])
    x, z = rot(rear, k["p_k_x"]+rx, k["p_k_z"]+rz)
    return m.hypot(x, z), m.atan2(-x, -z)


def leg(k, j, pair):
    qf, qr = [float(j[n+"_angle_deg"])*RAD for n in pair]
    wf, wr = [float(j[n+"_speed_rad_s"]) for n in pair]
    length, angle = fk(k, qf, qr)
    eps = 1e-5
    lp, ap = fk(k, qf+eps, qr)
    dl = (lp-length)/eps
    da = m.remainder(ap-angle, 2*m.pi)/eps
    return length, angle, dl*(wf-wr), wr + da*(wf-wr), dl, da


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def aligned(folder):
    """Match host timestamp AND mode-local clock, not row number or t_ms alone."""
    joint = {r["pc_time"]: r for r in read_csv(folder/"joint_feedback.csv") if r["mode"] == "BALANCE"}
    balance = read_csv(folder/"balance.csv")
    groups = {}
    frame = None
    for line in (folder/"standing.tsv").read_text(encoding="utf-8-sig").splitlines():
        stamp, _, msg = line.partition("\t")
        if msg.startswith("["):
            frame = {} if msg.startswith("[BALANCE]") else None
            if frame is not None:
                groups[stamp] = frame
                frame["main"] = msg
        elif frame is not None and msg.startswith(("@S,", "@V,", "@J,")):
            frame[msg[1]] = msg.split(",")[1:]
    for b in balance:
        stamp = b["pc_local"]
        j, rows = joint.get(stamp), groups.get(stamp)
        check(j and rows and all(k in rows for k in "JSV"), f"missing synchronized log at {stamp}")
        check(all(rows[k][0] == b["t_ms"] == j["t_ms"] for k in "JSV"), f"clock mismatch {stamp}")
        check(rows["main"].endswith("lock=0"), f"not active at {stamp}")
        for i, n in enumerate(JOINTS):
            vr, tr = map(int, rows["J"][4+i*4:6+i*4])
            sign = 1 if i < 2 else -1
            check(float(j[n+"_angle_deg"]) == float(b[f"hip{i+3}_deg"]), f"angle {stamp}")
            check(abs((tr/4095*108-54)*sign-float(j[n+"_reported_Nm"])) < 1e-4, f"torque {stamp}")
            check(abs((vr/4095*90-45)*sign-float(j[n+"_speed_rad_s"])) < 1e-4, f"speed {stamp}")
        yield b, j


def shadow(k, gains, b, j, rear):
    """Compare the same sampled states. No controller rollout, CAN or motor outputs."""
    legs = [leg(k, j, JOINTS[:2]), leg(k, j, JOINTS[2:])]
    length, th0, _, dth0 = [sum(x)/2 for x in zip(*legs)][:4]
    p = float(b["pitch_error_deg"])*RAD
    dp = float(b["pitch_rate_dps"])*RAD
    pitch = p - .005 + (2.70 + float(b["learned_deg"]))*RAD
    theta = th0 + pitch
    vx, ref = float(b["vel_mms"])/1000, float(b["ref_mms"])/1000
    state = [clip(th0 + p - m.asin(.017062/length), .30), dth0+dp,
             float(b["pos_mm"])/1000, vx-ref, clip(p, .28), dp]
    tw, tp = [-sum(a*z for a, z in zip(row, state)) for row in gains]
    old = (float(b["cmdL_A"])+float(b["cmdR_A"]))/2
    phase = ("rear_attempt" if rear
             else "pickup" if int(b["t_ms"]) < 2000
             else "drive" if abs(ref) > .02
             else "turn" if abs(int(b["ch1"])-992) > 49
             else "quiet" if ref == 0 and abs(int(b["ch2"])-992) <= 49 and abs(vx) <= .08
             and abs(float(b["yaw_rads"])) < .2 and abs(p) < 3*RAD
             else "other")
    record = dict(pc_time=b["pc_local"], segment=b["segment"], t_ms=b["t_ms"], phase=phase,
                  phi_deg=p/RAD, theta_deg=theta/RAD, pos_m=state[2], vel_mps=vx, ref_mps=ref,
                  old_common_A=old, lqr_unclipped_A=tw/KT, diff_A=tw/KT-old, tp_common_Nm=tp)
    split = clip(18*(legs[1][1]-legs[0][1])+1.2*(legs[1][3]-legs[0][3]), 6)
    for i, (size, angle, dsize, _, dl, da) in enumerate(legs):
        side = "LR"[i]
        gravity = .5*14.60*9.80665/max(m.cos(theta), .75)
        force = max(-20, min(180, gravity + 900*(.14-size) - 55*dsize))
        torque = clip(tp + (1-2*i)*split, 14)
        record.update({side+"_mm": size*1000, side+"_theta0_deg": angle/RAD,
                       side+"_F0_N": force, side+"_Tp_Nm": torque})
        for n, jl, ja in zip(JOINTS[2*i:2*i+2], [dl,-dl], [da,1-da]):
            measured = float(j[n+"_reported_Nm"])
            support = jl*force
            full = support+ja*torque
            record.update({n+"_reported_Nm": measured, n+"_support_Nm": support,
                           n+"_vmc_lqr_Nm": full, n+"_diff_Nm": full-measured})
    return record


def describe(rows):
    def fmt(vals):
        v = sorted(vals)
        return f"{median(v):.2f} / {v[m.ceil(.95*len(v))-1]:.2f}"

    lines = ["# 北极星低位离线对照", "", "数值为绝对差中位数 / 第95百分位。关节按每帧四髋合并统计。", "",
             "|分组|帧数|轮共模差 A|仅轴向支撑与反馈差 Nm|含摆腿力矩与反馈差 Nm|理论轮请求超 6.5 A|",
             "|---|---:|---:|---:|---:|---:|"]
    for phase in ("quiet", "drive", "turn", "pickup", "rear_attempt", "other"):
        g = [r for r in rows if r["phase"] == phase]
        if not g:
            continue
        wheel = fmt(abs(r["diff_A"]) for r in g)
        axial = fmt(abs(r[n+"_support_Nm"]-r[n+"_reported_Nm"]) for r in g for n in JOINTS)
        full = fmt(abs(r[n+"_diff_Nm"]) for r in g for n in JOINTS)
        high = sum(abs(r["lqr_unclipped_A"]) > 6.5 for r in g)
        lines.append(f"|{phase}|{len(g)}|{wheel}|{axial}|{full}|{high}|")
    lines += ["", "## 低速回中逐关节有符号中位数", "",
              "|关节|历史反馈 Nm|轴向支撑 Nm|叠加 LQR Nm|", "|---|---:|---:|---:|"]
    quiet = [r for r in rows if r["phase"] == "quiet"]
    if quiet:
        for n in JOINTS:
            values = [median(r[n+"_"+s+"_Nm"] for r in quiet) for s in ("reported","support","vmc_lqr")]
            lines.append(f"|{n}|"+"|".join(f"{v:+.2f}" for v in values)+"|")
    lines += ["", "本表比较旧轨迹上的单帧理论值和历史记录。轮侧对比未限幅理论共模与旧版限幅后请求的均值，后倾组包含未站起的记录。模型未扣除气弹簧分担，反馈量程尚需实物核验。差值不能直接作为调参量。"]
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=HERE / "model")
    parser.add_argument("logs", type=Path, nargs="*", default=DEFAULT_LOGS)
    args = parser.parse_args()
    k, gains = load_model(args.model)
    check(abs(fk(k,0,0)[0]-.320) < 1e-5, "A320 length")
    check(abs(fk(k,-k["qf_a320_model"],-k["qr_a320_model"])[0]-.140) < 1e-5, "zero length")
    result, notes = [], []
    for folder in args.logs:
        count = len(result)
        source = folder.parent.name
        total = 0
        rear_start = {}
        geom_path = folder/"vmc_geometry.csv"
        geom = {(r["segment"],r["t_ms"]): r for r in read_csv(geom_path)} if geom_path.exists() else {}
        for b, j in aligned(folder):
            total += 1
            rear = rear_start.setdefault(b["segment"], int(b["t_ms"]) < 200 and float(b["pitch_error_deg"]) < -10)
            if float(j["leg_u"]) >= .002 or abs(float(j["leg_rate_per_s"])) > 0 or int(b["ch7"]) < 1808:
                continue
            row = shadow(k, gains, b, j, rear)
            if geom:
                g = geom[b["segment"],b["t_ms"]]
                for side in "LR":
                    check(abs(row[side+"_mm"]-float(g[side+"_length_mm"])) < .001, "FK length")
                    check(abs(row[side+"_theta0_deg"]-float(g[side+"_angle_deg"])) < .001, "FK angle")
            result.append({"source":source, **row})
        badge = "通过独立几何表交叉复核" if geom else "未提供独立几何表"
        notes.append(f"- {source} 逐拍对齐 {total} 帧，低位纳入 {len(result)-count} 帧，{badge}。")
    check(result, "no static-height low-stance frames")
    with (HERE/"comparison.csv").open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=list(result[0]))
        writer.writeheader()
        for r in result:
            writer.writerow({k: round(v, 6) if isinstance(v, float) else v for k,v in r.items()})
    lines = describe(result) + ["", "## 输入范围", ""] + notes
    (HERE/"summary.md").write_text("\n".join(lines)+"\n", encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
