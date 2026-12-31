#!/usr/bin/env python3
"""Quantitative analyzer for COM22 live_capture logs from northstar-vmc-lqr."""
import re
import sys
import numpy as np

path = sys.argv[1] if len(sys.argv) > 1 else r"E:\轮腿\northstar-vmc-lqr\data\live_capture_20261231.log"
rows = []
cals = []
cur_cal = {}

pat = re.compile(
    r"\[(\w+)\]\s+phi=([-\d.]+)\s+rol=([-\d.]+)\s+th=([-\d.]+)\s+"
    r"L=(\d+)/(\d+)\s+v=([-\d]+)\s+A=([-\d.]+)/([-\d.]+)\s+"
    r"Tp=([-\d.]+)\s+F0=([-\d]+)/([-\d]+)\s+sp=(\d+)\s+lock=(\d+)\s+"
    r"rc=(\d+)/(\d+)\s+c11=(\d+)\s+c5=(\d+)"
)

with open(path, encoding="utf-8") as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split(" ", 1)
        if len(parts) < 2:
            continue
        t = float(parts[0])
        msg = parts[1]
        if msg.startswith("["):
            m = pat.match(msg)
            if m:
                rows.append((
                    t, m.group(1), float(m.group(2)), float(m.group(3)), float(m.group(4)),
                    int(m.group(5)), int(m.group(6)), int(m.group(7)),
                    float(m.group(8)), float(m.group(9)), float(m.group(10)),
                    int(m.group(11)), int(m.group(12)), int(m.group(13)),
                    int(m.group(14)), int(m.group(15)), int(m.group(17)), int(m.group(18)),
                ))
        elif msg.startswith("#CAL_IMU"):
            cur_cal = {"t": t, "imu": msg}
        elif msg.startswith("#CAL_LEG"):
            cur_cal["leg"] = msg
        elif msg.startswith("#CAL_RC"):
            cur_cal["rc"] = msg
            cals.append(cur_cal)
            cur_cal = {}

print(f"Parsed {len(rows)} telemetry rows, {len(cals)} #CAL snapshots")
modes = {}
for r in rows:
    modes[r[1]] = modes.get(r[1], 0) + 1
print("Mode counts:", modes)

bal = [r for r in rows if r[1] == "BALANCE"]
su  = [r for r in rows if r[1] == "STAND_UP"]
flt = [r for r in rows if r[1] == "FAULT"]
sp  = [r for r in rows if r[13] == 1]
print(f"BALANCE={len(bal)} ({len(bal)*0.1:.1f}s), STAND_UP={len(su)}, FAULT={len(flt)}, SPIN_TOP={len(sp)}")

if flt:
    print("FAULT transitions:")
    prev_t = -10.0
    for r in flt:
        if r[0] - prev_t > 1.0:
            print(f"  t={r[0]:6.2f} phi={r[2]:+5.1f} rol={r[3]:+5.1f} L={r[5]}/{r[6]} v={r[7]:+5d} lock={r[14]} c11={r[16]} c5={r[17]}")
        prev_t = r[0]

if su:
    print("STAND_UP samples (up to 20):")
    for r in su[:20]:
        print(f"  t={r[0]:6.2f} phi={r[2]:+5.1f} rol={r[3]:+5.1f} th={r[4]:+5.1f} L={r[5]}/{r[6]} v={r[7]:+5d} A={r[8]:+4.1f}/{r[9]:+4.1f} Tp={r[10]:+5.1f} F0={r[11]}/{r[12]}")

if bal:
    arr = np.array([[r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9], r[10], r[11], r[12]] for r in bal])
    print(f"BALANCE ranges:")
    print(f"  phi=[{arr[:,0].min():+.1f}, {arr[:,0].max():+.1f}] deg, rol=[{arr[:,1].min():+.1f}, {arr[:,1].max():+.1f}] deg, th=[{arr[:,2].min():+.1f}, {arr[:,2].max():+.1f}] deg")
    print(f"  L_L=[{arr[:,3].min():.0f}, {arr[:,3].max():.0f}] mm, L_R=[{arr[:,4].min():.0f}, {arr[:,4].max():.0f}] mm, v=[{arr[:,5].min():.0f}, {arr[:,5].max():.0f}] mm/s")
    print(f"  A_L=[{arr[:,6].min():+.1f}, {arr[:,6].max():+.1f}] A, A_R=[{arr[:,7].min():+.1f}, {arr[:,7].max():+.1f}] A, Tp=[{arr[:,8].min():+.1f}, {arr[:,8].max():+.1f}] Nm")
    print(f"  F0_L=[{arr[:,9].min():.0f}, {arr[:,9].max():.0f}] N, F0_R=[{arr[:,10].min():.0f}, {arr[:,10].max():.0f}] N")

if sp:
    print(f"SPIN_TOP ({len(sp)*0.1:.1f}s) samples:")
    for r in sp[::max(1, len(sp)//15)][:15]:
        print(f"  t={r[0]:6.2f} phi={r[2]:+5.1f} rol={r[3]:+5.1f} th={r[4]:+5.1f} L={r[5]}/{r[6]} v={r[7]:+5d} A={r[8]:+4.1f}/{r[9]:+4.1f} Tp={r[10]:+5.1f} F0={r[11]}/{r[12]}")

print("\nQuiet symmetric BALANCE by leg height (|v|<120, |L_L-L_R|<15, sp=0):")
for lo, hi in [(130, 165), (165, 215), (215, 290)]:
    sub = [r for r in bal if r[13] == 0 and abs(r[7]) < 120 and abs(r[5] - r[6]) < 15 and lo <= 0.5*(r[5] + r[6]) < hi]
    if sub:
        a = np.array([[r[2], r[3], r[4], 0.5*(r[5]+r[6]), r[5]-r[6], r[7], r[10], r[11], r[12]] for r in sub])
        print(f"  L[{lo},{hi}) n={len(sub):3d}: phi={a[:,0].mean():+.2f}(sd {a[:,0].std():.2f}) rol={a[:,1].mean():+.2f} th={a[:,2].mean():+.2f} L={a[:,3].mean():.0f} dL={a[:,4].mean():+.1f} v={a[:,5].mean():+.0f} Tp={a[:,6].mean():+.2f} F0={a[:,7].mean():.1f}/{a[:,8].mean():.1f}")

uneq = [r for r in bal if abs(r[5] - r[6]) >= 20]
print(f"\nUnequal-leg BALANCE (|L_L-L_R|>=20mm): n={len(uneq)} ({len(uneq)*0.1:.1f}s)")
for r in uneq[::max(1, len(uneq)//10)][:10]:
    print(f"  t={r[0]:6.2f} phi={r[2]:+5.1f} rol={r[3]:+5.1f} th={r[4]:+5.1f} L={r[5]}/{r[6]} dL={r[5]-r[6]:+4d} v={r[7]:+4d} A={r[8]:+4.1f}/{r[9]:+4.1f} F0={r[11]}/{r[12]}")

print("\nKey #CAL snapshots:")
for c in cals[::max(1, len(cals)//12)]:
    print(f"  t={c['t']:6.1f} {c.get('imu','')} | {c.get('leg','')} | {c.get('rc','')}")
