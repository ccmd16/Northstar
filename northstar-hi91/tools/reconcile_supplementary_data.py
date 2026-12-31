#!/usr/bin/env python3
"""Reconcile newly supplied 2026-12-22 bench calibration workbook against handoff baseline.

Verifies:
1. Formula consistency of the 320mm zero & 140mm check table against data/ac-model.csv.
2. Consistency between observed_manual_forward_sign (handoff) and URDF model sign (workbook).
3. Single-turn 2*pi wraparound reconciliation on J6 against 04:38/04:50 and 05:23 car logs.
4. Confirm active config/vehicle_config.json still preserves null on all unverified fields.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import pathlib


def wrap_pi(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--fw-dir",
        type=pathlib.Path,
        default=pathlib.Path(__file__).resolve().parents[1],
    )
    ap.add_argument(
        "--handoff-dir",
        type=pathlib.Path,
        default=pathlib.Path(__file__).resolve().parents[2] / "northstar-handoff",
    )
    ap.add_argument("--json-out", type=pathlib.Path, default=None)
    args = ap.parse_args()

    supp = json.loads(
        (args.fw_dir / "data" / "supplementary_bench_20261222.json").read_text(encoding="utf-8")
    )
    baseline = json.loads(
        (args.handoff_dir / "data" / "vehicle-baseline.json").read_text(encoding="utf-8")
    )
    active_cfg = json.loads(
        (args.fw_dir / "config" / "vehicle_config.json").read_text(encoding="utf-8")
    )

    with (args.handoff_dir / "data" / "ac-model.csv").open(encoding="utf-8-sig") as f:
        ac_rows = {r["case"]: r for r in csv.DictReader(f)}

    with (args.handoff_dir / "evidence" / "07-hip-static-unpaired.csv").open(encoding="utf-8-sig") as f:
        static_rows = {f"J{r['id']}": float(r["position_rad"]) for r in csv.DictReader(f)}

    with (args.handoff_dir / "evidence" / "07-hip-manual-swing.csv").open(encoding="utf-8-sig") as f:
        swing_first: dict[str, float] = {}
        for r in csv.DictReader(f):
            if r["outcome"] == "fresh":
                key = f"J{r['id']}"
                if key not in swing_first:
                    swing_first[key] = float(r["position_rad"])

    base_act = {a["channel"]: a for a in baseline["actuators"]}

    model_d117 = float(ac_rows["C140"]["arm117_model_deg"]) - float(ac_rows["A320"]["arm117_model_deg"])
    model_d217 = float(ac_rows["C140"]["arm217_model_deg"]) - float(ac_rows["A320"]["arm217_model_deg"])

    hip_checks = []
    for h in supp["candidate_hips_320mm_zero_and_140mm_check"]:
        ch = h["channel"]
        s_fb = h["feedback_sign_model"]
        z320 = h["zero_320mm_raw_rad"]
        r140 = h["check_140mm_raw_rad"]
        recomputed_140_deg = math.degrees((r140 - z320) * s_fb)
        expected_mod_deg = model_d117 if "117" in h["urdf_axis"] else model_d217

        # Note: forward swing toward car nose is negative URDF model rotation (-q around +Y)
        sign_consistent_with_handoff = (s_fb == -base_act[ch]["observed_manual_forward_sign"])

        sw_0438_unwrapped_deg = math.degrees((static_rows[ch] - z320) * s_fb)
        sw_0438_wrapped_deg = math.degrees(wrap_pi(static_rows[ch] - z320) * s_fb)
        sw_0523_unwrapped_deg = math.degrees((swing_first[ch] - z320) * s_fb)
        sw_0523_wrapped_deg = math.degrees(wrap_pi(swing_first[ch] - z320) * s_fb)

        hip_checks.append({
            "channel": ch,
            "urdf_axis": h["urdf_axis"],
            "sign_consistent_with_handoff_forward_swing": sign_consistent_with_handoff,
            "recomputed_140mm_delta_deg": round(recomputed_140_deg, 4),
            "workbook_140mm_delta_deg": h["measured_140mm_delta_deg"],
            "ac_model_delta_deg": round(expected_mod_deg, 4),
            "amplitude_residual_deg": round(abs(recomputed_140_deg) - abs(expected_mod_deg), 4),
            "car_0438_rel_320_unwrapped_deg": round(sw_0438_unwrapped_deg, 2),
            "car_0438_rel_320_wrapped_deg": round(sw_0438_wrapped_deg, 2),
            "car_0523_rel_320_unwrapped_deg": round(sw_0523_unwrapped_deg, 2),
            "car_0523_rel_320_wrapped_deg": round(sw_0523_wrapped_deg, 2),
            "implied_0523_urdf_arm_deg": round(h["urdf_a320_reference_deg"] + sw_0523_wrapped_deg, 2),
        })

    wheel_checks = []
    for w in supp["candidate_wheels_direction"]:
        ch = w["channel"]
        sign_ok = (w["feedback_sign_forward"] == base_act[ch]["observed_manual_forward_sign"])
        wheel_checks.append({
            "channel": ch,
            "feedback_sign_matches_handoff": sign_ok,
            "candidate_current_cmd_sign_forward": w["current_cmd_sign_forward"],
            "reported_ratio": w["reported_rotor_to_wheel_ratio"],
        })

    active_still_null = all(
        a["output_polarity"] is None
        and a["encoder_mechanical_zero_rad"] is None
        and a["kinematic_scale"] is None
        and a["travel_bounds_rad"] is None
        for a in active_cfg["actuators"]
    )

    out = {
        "schema_version": 1,
        "remote_head_still_baseline": not supp["remote_repository_check"]["new_commit_arrived"],
        "active_firmware_config_still_null_gated": active_still_null,
        "hip_reconciliation": hip_checks,
        "wheel_reconciliation": wheel_checks,
        "right_side_0523_phase_spread_after_2pi_wrap_deg": round(
            abs(hip_checks[2]["car_0523_rel_320_wrapped_deg"] - hip_checks[3]["car_0523_rel_320_wrapped_deg"]),
            4,
        ),
        "left_side_0523_phase_spread_deg": round(
            abs(hip_checks[0]["car_0523_rel_320_wrapped_deg"] - hip_checks[1]["car_0523_rel_320_wrapped_deg"]),
            4,
        ),
        "missing_raw_csv_count": len(supp["remote_repository_check"]["missing_referenced_raw_csvs"]),
        "conflicts_count": len(supp["conflicts_and_gating_notes"]),
    }

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    print("=== Supplementary Bench Data Reconciliation ===")
    print(f"Active firmware config remains null-gated: {active_still_null}")
    for hc in hip_checks:
        print(
            f"  {hc['channel']} ({hc['urdf_axis']}): sign_match={hc['sign_consistent_with_handoff_forward_swing']}, "
            f"d140={hc['recomputed_140mm_delta_deg']:+.2f} deg (model {hc['ac_model_delta_deg']:+.2f} deg), "
            f"05:23_wrapped={hc['car_0523_rel_320_wrapped_deg']:+.2f} deg "
            f"(unwrapped={hc['car_0523_rel_320_unwrapped_deg']:+.2f} deg)"
        )
    print(
        f"05:23 J5/J6 spread after 2*pi wrap: {out['right_side_0523_phase_spread_after_2pi_wrap_deg']:.2f} deg; "
        f"J3/J4 spread: {out['left_side_0523_phase_spread_deg']:.2f} deg"
    )
    print(f"Missing referenced raw CSVs on remote: {out['missing_raw_csv_count']}")

    if not active_still_null:
        return 1
    if not all(h["sign_consistent_with_handoff_forward_swing"] for h in hip_checks):
        return 1
    if not all(w["feedback_sign_matches_handoff"] for w in wheel_checks):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
