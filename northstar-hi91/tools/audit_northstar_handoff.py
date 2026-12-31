#!/usr/bin/env python3
"""Read-only Northstar handoff integrity, null-preservation, and incoming-commit auditor.

1. Verifies all 83 files in northstar-handoff/source-manifest.csv untouched (SHA-256).
2. Verifies rollback baseline recovery/v4-monitor.bin (42,780 B, SHA-256, vector table).
3. Verifies northstar-fw/config/vehicle_config.json preserves null on all uncalibrated items.
4. Summarizes pending Stage 07 field data (ac-measurements.csv, temporary BMI088 stats).
5. Optionally compares a local read-only clone of https://github.com/magixx259/Northstar
   against baseline commit 05f30ddd248a271844e396d58f095fdb9ddd017e without modifying it.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import pathlib
import statistics
import struct
import subprocess

EXPECTED_BASELINE_COMMIT = "05f30ddd248a271844e396d58f095fdb9ddd017e"
EXPECTED_V4_BYTES = 42780
EXPECTED_V4_SHA256 = "305f06e7b37a1d0604727ec6f027d17a5754d86fa1a1e604830f77fab4067623"


def sha256_file(path: pathlib.Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def summarize_bmi088(evidence_dir: pathlib.Path) -> dict:
    with (evidence_dir / "07-bmi088-accel.csv").open(encoding="utf-8-sig") as f:
        arows = list(csv.DictReader(f))
    with (evidence_dir / "07-bmi088-gyro.csv").open(encoding="utf-8-sig") as f:
        grows = list(csv.DictReader(f))

    pitches = [float(r["pitch_deg"]) for r in arows]
    rolls = [float(r["roll_deg"]) for r in arows]
    norms = [float(r["norm_g"]) for r in arows]
    wx = [float(r["wx_dps"]) for r in grows]
    wy = [float(r["wy_dps"]) for r in grows]
    wz = [float(r["wz_dps"]) for r in grows]

    return {
        "provenance": "temporary_mount_static_observation_not_usable_for_bias",
        "accel_samples": len(arows),
        "gyro_samples": len(grows),
        "mean_pitch_deg": round(statistics.mean(pitches), 4),
        "mean_roll_deg": round(statistics.mean(rolls), 4),
        "mean_norm_g": round(statistics.mean(norms), 5),
        "mean_gyro_dps": [
            round(statistics.mean(wx), 4),
            round(statistics.mean(wy), 4),
            round(statistics.mean(wz), 4),
        ],
    }


def summarize_ac_table(data_dir: pathlib.Path) -> dict:
    with (data_dir / "ac-measurements.csv").open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    pending = [r for r in rows if r["status"].strip().lower() == "pending"]
    poses = {}
    for r in rows:
        poses[r["pose"]] = poses.get(r["pose"], 0) + 1
    return {
        "total_slots": len(rows),
        "pending_slots": len(pending),
        "completed_slots": len(rows) - len(pending),
        "poses_breakdown": poses,
    }


def inspect_git_repo_readonly(repo_dir: pathlib.Path) -> dict:
    res = subprocess.run(
        ["git", "-C", str(repo_dir), "rev-parse", "HEAD"],
        capture_output=True,
        text=True,
        check=False,
    )
    if res.returncode != 0:
        return {"available": False, "error": res.stderr.strip()}
    head = res.stdout.strip()
    diff_files: list[str] = []
    if head != EXPECTED_BASELINE_COMMIT:
        d = subprocess.run(
            ["git", "-C", str(repo_dir), "diff", "--name-status", f"{EXPECTED_BASELINE_COMMIT}..{head}"],
            capture_output=True,
            text=True,
            check=False,
        )
        if d.returncode == 0:
            diff_files = [line for line in d.stdout.splitlines() if line.strip()]
    return {
        "available": True,
        "head_commit": head,
        "matches_baseline": head == EXPECTED_BASELINE_COMMIT,
        "new_commit_files": diff_files,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--handoff-dir",
        type=pathlib.Path,
        default=pathlib.Path(__file__).resolve().parents[2] / "northstar-handoff",
    )
    ap.add_argument(
        "--config",
        type=pathlib.Path,
        default=pathlib.Path(__file__).resolve().parents[1] / "config" / "vehicle_config.json",
    )
    ap.add_argument("--check-git-repo", type=pathlib.Path, default=None)
    ap.add_argument("--json-out", type=pathlib.Path, default=None)
    args = ap.parse_args()

    manifest_path = args.handoff_dir / "source-manifest.csv"
    with manifest_path.open(encoding="utf-8-sig") as f:
        manifest_rows = list(csv.DictReader(f))

    mismatches = []
    for r in manifest_rows:
        p = args.handoff_dir / r["local_path"]
        if not p.exists() or sha256_file(p) != r["sha256"]:
            mismatches.append(r["local_path"])

    v4_path = args.handoff_dir / "recovery" / "v4-monitor.bin"
    v4_bytes = v4_path.read_bytes()
    v4_sha = hashlib.sha256(v4_bytes).hexdigest()
    v4_sp, v4_reset = struct.unpack_from("<II", v4_bytes, 0)
    v4_ok = (
        len(v4_bytes) == EXPECTED_V4_BYTES
        and v4_sha == EXPECTED_V4_SHA256
        and (0x20000000 <= v4_sp <= 0x24080000)
        and (0x08000001 <= v4_reset < 0x08020000)
    )

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    null_violations = []
    required_top_nulls = [
        ("board.body_axis_mapping", cfg["board"]["body_axis_mapping"]),
        ("board.body_imu_bias", cfg["board"]["body_imu_bias"]),
        ("chassis.match_ready_mass_kg", cfg["chassis"]["match_ready_mass_kg"]),
        ("chassis.match_ready_com_m", cfg["chassis"]["match_ready_com_m"]),
        ("chassis.installed_force_stroke_curve", cfg["chassis"]["installed_force_stroke_curve"]),
        ("chassis.wheel_gear_ratio_measured", cfg["chassis"]["wheel_gear_ratio_measured"]),
        ("chassis.loaded_wheel_radius_m", cfg["chassis"]["loaded_wheel_radius_m"]),
        ("remote.source_switching", cfg["remote"]["source_switching"]),
    ]
    for k, v in required_top_nulls:
        if v is not None:
            null_violations.append(k)

    for act in cfg["actuators"]:
        ch = act["channel"]
        for field in (
            "output_polarity",
            "encoder_mechanical_zero_rad",
            "kinematic_scale",
            "travel_bounds_rad",
        ):
            if act[field] is not None:
                null_violations.append(f"actuators[{ch}].{field}")

    report = {
        "schema_version": 1,
        "baseline_commit": EXPECTED_BASELINE_COMMIT,
        "handoff_manifest_files": len(manifest_rows),
        "handoff_manifest_mismatches": mismatches,
        "rollback_v4_monitor": {
            "verified": v4_ok,
            "bytes": len(v4_bytes),
            "sha256": v4_sha,
            "initial_sp_hex": f"0x{v4_sp:08X}",
            "reset_handler_hex": f"0x{v4_reset:08X}",
        },
        "config_null_preservation": {
            "verified": len(null_violations) == 0,
            "null_fields_checked": len(required_top_nulls) + 4 * len(cfg["actuators"]),
            "violations": null_violations,
        },
        "bmi088_temporary_static_summary": summarize_bmi088(args.handoff_dir / "evidence"),
        "stage07_ac_measurements_status": summarize_ac_table(args.handoff_dir / "data"),
        "remote_repo_check": (
            inspect_git_repo_readonly(args.check_git_repo)
            if args.check_git_repo is not None
            else {"available": False, "note": "No local Northstar git working tree supplied"}
        ),
    }

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )

    print("=== Northstar Handoff & Null-Safety Audit ===")
    print(f"Manifest files untouched: {len(manifest_rows) - len(mismatches)}/{len(manifest_rows)}")
    print(
        f"Rollback v4-monitor.bin verified: {v4_ok} "
        f"({len(v4_bytes)} B, SP=0x{v4_sp:08X}, Reset=0x{v4_reset:08X})"
    )
    print(
        f"Null preservation verified: {report['config_null_preservation']['verified']} "
        f"({report['config_null_preservation']['null_fields_checked']} nullable fields checked)"
    )
    bmi = report["bmi088_temporary_static_summary"]
    print(
        f"Temporary BMI088 static: pitch={bmi['mean_pitch_deg']} deg, "
        f"roll={bmi['mean_roll_deg']} deg, |a|={bmi['mean_norm_g']} g (calibration=null)"
    )
    ac = report["stage07_ac_measurements_status"]
    print(f"Stage 07 A320/C140/CHECK paired table: {ac['pending_slots']}/{ac['total_slots']} pending")

    if mismatches or not v4_ok or null_violations:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
