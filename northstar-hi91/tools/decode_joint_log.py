"""Decode synchronized MC02 @J samples offline. No motor I/O.

q, qdot and tau are expressed in the signed software frame. Torque is the
controller's estimate using the project's DM range, not ground reaction force.
"""
import argparse
import csv
from pathlib import Path
import re

JOINTS = ("J3", "J4", "J5", "J6")
HEADER = ("pc_time", "mode", "t_ms", "leg_u", "leg_rate_per_s", "rear_release_ms")
COLUMNS = ("target_deg", "angle_deg", "age_ms", "velocity_raw", "torque_raw",
           "speed_rad_s", "reported_Nm", "mos_C", "rotor_C")


def decode_joint(values, sign):
    velocity, torque, mos, rotor = values
    if not (0 <= velocity <= 4095 and 0 <= torque <= 4095):
        raise ValueError("Invalid 12-bit feedback")
    return [velocity, torque, round(sign * 45 * (2 * velocity / 4095 - 1), 5),
            round(sign * 54 * (2 * torque / 4095 - 1), 5), mos, rotor]


def samples(lines):
    frame = None
    stamp = None
    for line in lines:
        time, sep, payload = line.strip().partition("\t")
        if not sep:
            payload, time = time, ""
        if payload.startswith("["):
            frame = stamp = None
            match = re.match(r"\[(HIP_HOLD|BALANCE)\].*? H\(tgt/meas/age\): (.*?) W\(", payload)
            if match:
                frame = time, match[1], match[2].split()
        elif payload.startswith("@V,") and frame:
            stamp = int(payload.split(",")[1])
        elif payload.startswith("@J,") and frame:
            time, mode, hips = frame
            frame = None
            fields = list(map(int, payload.split(",")[1:]))
            if len(fields) != 20 or len(hips) != 4:
                raise ValueError(f"Incomplete @J frame at {time}")
            if mode == "BALANCE" and fields[0] != stamp:
                raise ValueError(f"Unpaired @J at {time}")
            row = [time, mode, fields[0], fields[1]/10000, fields[2]/100000, fields[3]]
            for j, hip in enumerate(hips):
                start = 4 + j*4
                target, angle, age = hip.split("/")
                row.extend([float(target), float(angle), int(age)])
                row.extend(decode_joint(fields[start:start+4], (1, 1, -1, -1)[j]))
            yield row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input_log", type=Path)
    parser.add_argument("output_csv", type=Path)
    args = parser.parse_args()
    with args.input_log.open(encoding="utf-8-sig") as stream:
        rows = list(samples(stream))
    if not rows:
        raise SystemExit("No @J records. Older logs have no hip torque samples.")
    with args.output_csv.open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow([*HEADER, *(f"{j}_{col}" for j in JOINTS for col in COLUMNS)])
        writer.writerows(rows)
    print(f"Decoded {len(rows)} joint samples")


if __name__ == "__main__":
    main()
