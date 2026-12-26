#!/usr/bin/env python3
"""Independent offline validator and gated OpenOCD wrapper for Northstar DM-MC02-H7.

Replaces legacy NS14/InstallVehicle.py profile checks without importing any legacy code.
By default runs 100% OFFLINE (--verify-offline): validates image-manifest.json, ELF/BIN
SHA-256, Sector 0 (128 KiB) bound, OpenOCD scripts, and v4-monitor.bin rollback SHA-256.
Hardware operations require --execute-on-hardware --confirm-power-isolated (NEVER used in Round 1).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import shutil
import subprocess

EXPECTED_V4_BYTES = 42780
EXPECTED_V4_SHA256 = "305f06e7b37a1d0604727ec6f027d17a5754d86fa1a1e604830f77fab4067623"
SECTOR0_LIMIT = 131072


def sha256_file(path: pathlib.Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_offline_bundle(fw_root: pathlib.Path, manifest_path: pathlib.Path) -> dict:
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    bin_dir = manifest_path.parent
    bin_path = bin_dir / manifest["artifacts"]["bin_file"]
    elf_path = bin_dir / manifest["artifacts"]["elf_file"]
    v4_path = fw_root.parent / "northstar-handoff" / "recovery" / "v4-monitor.bin"

    bin_bytes = bin_path.stat().st_size
    bin_sha = sha256_file(bin_path)
    elf_sha = sha256_file(elf_path)
    v4_bytes = v4_path.stat().st_size
    v4_sha = sha256_file(v4_path)

    required_scripts = [
        fw_root / "flash" / "openocd" / "mc02_h7_horco_swd.cfg",
        fw_root / "flash" / "openocd" / "readback_verify.tcl",
        fw_root / "flash" / "openocd" / "flash_sector0_verified.tcl",
        fw_root / "flash" / "openocd" / "rollback_v4_monitor.tcl",
    ]
    scripts_exist = all(p.is_file() for p in required_scripts)
    openocd_exe = shutil.which("openocd")

    checks = {
        "bin_sha256_matches_manifest": bin_sha == manifest["artifacts"]["bin_sha256"],
        "elf_sha256_matches_manifest": elf_sha == manifest["artifacts"]["elf_sha256"],
        "bin_fits_128k_sector0": 0 < bin_bytes <= SECTOR0_LIMIT,
        "rollback_v4_exact_match": (v4_bytes == EXPECTED_V4_BYTES and v4_sha == EXPECTED_V4_SHA256),
        "openocd_scripts_present": scripts_exist,
        "openocd_in_path": openocd_exe is not None,
        "openocd_path": openocd_exe,
        "hardware_touched": False,
    }
    checks["all_passed"] = all(
        checks[k]
        for k in (
            "bin_sha256_matches_manifest",
            "elf_sha256_matches_manifest",
            "bin_fits_128k_sector0",
            "rollback_v4_exact_match",
            "openocd_scripts_present",
            "openocd_in_path",
        )
    )
    return checks


def main() -> int:
    fw_root = pathlib.Path(__file__).resolve().parents[1]
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--manifest",
        type=pathlib.Path,
        default=fw_root / "build" / "firmware" / "image-manifest.json",
    )
    ap.add_argument(
        "--action",
        choices=["verify-offline", "readback", "flash-new", "rollback-v4"],
        default="verify-offline",
    )
    ap.add_argument("--execute-on-hardware", action="store_true")
    ap.add_argument("--confirm-power-isolated", action="store_true")
    ap.add_argument("--json-out", type=pathlib.Path, default=None)
    args = ap.parse_args()

    checks = verify_offline_bundle(fw_root, args.manifest)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(checks, indent=2) + "\n", encoding="utf-8")

    print("=== Northstar Flash & Rollback Chain Offline Check ===")
    for k, v in checks.items():
        print(f"  {k}: {v}")

    if not checks["all_passed"]:
        return 1

    if args.action == "verify-offline":
        return 0

    if not (args.execute_on_hardware and args.confirm_power_isolated):
        print("BLOCKED: Hardware action refused without --execute-on-hardware AND --confirm-power-isolated.")
        return 2

    cfg = fw_root / "flash" / "openocd" / "mc02_h7_horco_swd.cfg"
    if args.action == "readback":
        out_bin = fw_root / "build" / "readback_onboard.bin"
        cmd = [
            "openocd",
            "-f", str(cfg),
            "-c", f"set READBACK_PATH {{{out_bin.as_posix()}}}; set READBACK_LEN 42780",
            "-f", str(fw_root / "flash" / "openocd" / "readback_verify.tcl"),
        ]
    elif args.action == "flash-new":
        manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
        bin_path = args.manifest.parent / manifest["artifacts"]["bin_file"]
        cmd = [
            "openocd",
            "-f", str(cfg),
            "-c", f"set IMAGE_BIN {{{bin_path.as_posix()}}}",
            "-f", str(fw_root / "flash" / "openocd" / "flash_sector0_verified.tcl"),
        ]
    else:
        v4_path = fw_root.parent / "northstar-handoff" / "recovery" / "v4-monitor.bin"
        cmd = [
            "openocd",
            "-f", str(cfg),
            "-c", f"set V4_ROLLBACK_BIN {{{v4_path.as_posix()}}}",
            "-f", str(fw_root / "flash" / "openocd" / "rollback_v4_monitor.tcl"),
        ]

    return subprocess.call(cmd)


if __name__ == "__main__":
    raise SystemExit(main())
