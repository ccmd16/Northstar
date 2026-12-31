"""Offline HI91 mounting and balance-angle estimates. Never sends commands."""
import argparse
import csv
import math
from pathlib import Path
import re
from statistics import mean, median, pstdev

FIELDS = ("ms elapsed bmi_ok bmi_pitch bmi_rate bmi_roll target fresh frames rx sensor status "
          "roll pitch yaw gx gy gz ax ay az crc bad uart nbytes late").split()
MD = "bmi_pitch bmi_roll target roll pitch yaw ax ay az".split()
HEADER = re.compile(r"\[(\w+)\].*? H\(tgt/meas/age\): (.*?) W\(preA/outA/rpm\): (.*?) RC\((\w+):.*?\) lock=(\d+)$")


def samples(lines):
    """Join only fields that were printed on the same telemetry tick."""
    frame = {}
    for line in lines:
        text = line.rstrip().split("\t")[-1]
        if text.startswith("["):
            frame = {}
            match = HEADER.fullmatch(text)
            if match:
                mode, hips, wheels, rc, lock = match.groups()
                frame.update(mode=mode, hips=hips, wheels=wheels, rc=rc, lock=int(lock))
        elif text.startswith("@") and frame:
            try:
                tag, *ints = text.split(",")
                numbers = list(map(int, ints))
                if tag != "@I":
                    frame[tag] = numbers
                    continue
                if len(numbers) != len(FIELDS):
                    frame = {}
                    continue
                x = dict(zip(FIELDS, numbers))
                x.update(mode=frame["mode"], lock=frame["lock"], rc=frame["rc"])
                for k in MD:
                    x[k] /= 1000
                for k in ("bmi_rate", "gx", "gy", "gz"):
                    x[k] /= 100
                for k in ("ms", "rx", "sensor", "frames"):
                    x[k] &= 0xffffffff
                x["age"] = (x["ms"] - x["rx"]) & 0xffffffff
                x["valid"] = bool(x["bmi_ok"] and x["fresh"] and x["age"] <= 30
                                  and not (x["status"] & 0xe8))
                x["free"] = False
                if x["mode"] == "BALANCE":
                    add_motion(x, frame)
                yield x
                frame = {}
            except (ValueError, KeyError, IndexError):
                frame = {}


def add_motion(x, frame):
    s, v, j, r = (frame[k] for k in ("@S", "@V", "@J", "@R"))
    if list(map(len, (s, v, j, r))) != [9, 4, 20, 3] or not (
            s[0] == v[0] == j[0] == x["elapsed"]):
        raise ValueError("unsynchronized row")
    hips = [list(map(float, h.split("/"))) for h in frame["hips"].split()]
    wheels = [list(map(float, h.split("/"))) for h in frame["wheels"].split()]
    if len(hips) != 4 or len(wheels) != 2:
        raise ValueError("missing actuators")
    x.update(leg=j[1], speed=s[4], trim=s[6] * 1e-6 * 180 / math.pi)
    x.update({f"q{i+3}": h[1] for i, h in enumerate(hips)})
    x["free"] = (x["valid"] and x["rc"] == "ok" and x["lock"] == 0 and
                 s[0] >= 2500 and abs(s[1]-992) <= 49 and abs(s[2]-992) <= 49 and
                 v[1:3] == [0, 0] and j[2] == 0 and r[0] == 15 and
                 max(h[2] for h in hips) <= 20 and max(abs(h[1]) for h in wheels) < 6.4 and
                 abs(s[4]) < 230 and abs(s[5]) <= 120 and abs(x["bmi_roll"]) < 5 and
                 abs(x["bmi_rate"]) < 12 and 0.86 < math.hypot(x["ax"], x["ay"], x["az"]) < 1.14)

def align(rows):
    """Identify one aligned physical axis. Reject mixed mounts and static traces."""
    a = [x for x in rows if x["valid"] and x["mode"] == "PREVIEW" and
         abs(x["bmi_roll"]) < 6 and abs(x["bmi_rate"]) < 50]
    moving = [x for x in a if 2 <= abs(x["bmi_rate"]) <= 45]
    if len(a) < 20 or len(moving) < 6 or len({x["status"] & 7 for x in a}) != 1:
        return None
    pitch = [x["bmi_pitch"] for x in a]
    if max(pitch)-min(pitch) < 4 or pstdev(pitch) < 0.8:
        return None
    fits = []
    for axis in ("roll", "pitch"):
        for sign in (1, -1):
            delta = [x["bmi_pitch"] - sign*x[axis] for x in a]
            zero = median(delta)
            sigma = math.sqrt(mean((z-zero)**2 for z in delta))
            fits.append((sigma, axis, sign, zero))
    fits.sort()
    spread, axis, sign, zero = fits[0]
    if spread > 0.65 or fits[1][0] < spread+0.45:
        return None
    # Independent rate check. The default RFU frame uses gyro X for pitch.
    ratefits = []
    for gyro in ("gx", "gy", "gz"):
        for polarity in (1, -1):
            err = mean((x["bmi_rate"] - polarity*x[gyro])**2 for x in moving)
            ratefits.append((math.sqrt(err/mean(x["bmi_rate"]**2 for x in moving)), gyro, polarity))
    ratefits.sort()
    relerr, gyro, polarity = ratefits[0]
    if relerr > 0.45 or ratefits[1][0] < relerr+0.25:
        return None
    return dict(axis=axis, sign=sign, offset_deg=round(zero, 4), rms_deg=round(spread, 4),
                gyro=gyro, polarity=polarity, relative_rate_error=round(relerr, 3),
                coord=a[-1]["status"] & 7)


def runs(rows, mount):
    block = []
    for x in rows:
        ok = x["free"] and (x["status"] & 7) == mount["coord"]
        if block:
            prev = block[-1]
            if (not ok or not 80 <= x["ms"]-prev["ms"] <= 120 or
                    x["elapsed"] <= prev["elapsed"] or x["leg"] != prev["leg"] or
                    not 40 <= (x["sensor"]-prev["sensor"]) % 86400000 <= 160 or
                    x["frames"] <= prev["frames"] or
                    any(x[k] != prev[k] for k in ("uart", "crc", "bad", "late"))):
                yield block
                block = []
        if ok:
            block.append(x)
    if block:
        yield block

def windows(block):
    if len(block) < 51:
        return
    # Avoid cherry-picking just one extreme of a slow oscillation.
    if max(abs(x["speed"]) for x in block) <= 32:
        yield "stationary", block
        return
    edges = []
    ready = False
    for i, x in enumerate(block):
        if x["speed"] < -35:
            ready = True
        elif ready and x["speed"] > 35:
            edges.append(i)
            ready = False
    if len(edges) >= 3:
        for start, stop in zip(edges, edges[1:]):
            if stop-start >= 25:
                yield "cycle", block[start:stop]


def candidates(rows, mount):
    for block in runs(rows, mount):
        estimates = []
        for kind, w in windows(block):
            if abs(mean(x["speed"] for x in w)) > 15:
                continue
            if abs(mean(x["bmi_rate"] for x in w)) > 0.3:
                continue
            if any(pstdev(x[f"q{i}"] for x in w) > 1 for i in range(3, 7)):
                continue
            ext = mean(x[mount["axis"]] for x in w)
            mapped = mount["sign"]*ext + mount["offset_deg"]
            board = mean(x["bmi_pitch"] for x in w)
            target = mean(x["target"] for x in w)
            if abs(mapped-board) > 0.55:
                continue
            estimates.append((ext, mapped, board, target))
        if not estimates or (kind == "cycle" and len(estimates) < 2):
            continue
        if max(e[1] for e in estimates)-min(e[1] for e in estimates) > 0.40:
            continue
        ext, mapped, board, target = map(mean, zip(*estimates))
        yield dict(method=kind, windows=len(estimates), leg_u=block[0]["leg"]/10000,
                   hip_deg=[round(median(x[f"q{i}"] for x in block), 2) for i in range(3,7)],
                   hi91_native_deg=round(ext, 3), hi91_in_chassis_deg=round(mapped, 3),
                   bmi_deg=round(board, 3), target_deg=round(target, 3),
                   candidate_delta_deg=round(mapped-target, 3))

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--alignment", type=Path, help="separate unpowered tilt log from same mounting")
    args = parser.parse_args()
    rows = list(samples(args.log.read_text(encoding="utf-8-sig").splitlines()))
    if not rows:
        raise SystemExit("No paired @I rows")
    if args.csv:
        with args.csv.open("x", encoding="utf-8-sig", newline="") as stream:
            out = csv.DictWriter(stream, list(dict.fromkeys(k for x in rows for k in x)))
            out.writeheader()
            out.writerows(rows)
    print("rows", len(rows), "fresh pairs", sum(x["valid"] for x in rows))
    print("last counters", {k: rows[-1][k] for k in ("frames", "status", "crc", "bad", "uart", "late")})
    data = rows if not args.alignment else list(samples(args.alignment.read_text(encoding="utf-8-sig").splitlines()))
    mount = align(data)
    if mount is None:
        print("No reliable axis match in disarmed PREVIEW. No angle inferred.")
        return
    print("mount", mount)
    results = list(candidates(rows, mount))
    if not results:
        print("No qualifying free-standing window. No angle inferred.")
    for result in results:
        print("Review only. Requires level ground and no external load.", result)


if __name__ == "__main__":
    main()
