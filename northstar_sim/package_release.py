"""Pack only reproducible project inputs and the published simulation evidence."""
from __future__ import annotations

import argparse
import hashlib
from pathlib import Path
import re
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

ROOT = Path(__file__).resolve().parent
MANIFEST = "SHA256SUMS.txt"
ROOT_FILES = """
.gitignore README.md Northstar.cmd Start-ModelReview.ps1 Start-Northstar.ps1
Stop-Northstar.ps1 measurements.json requirements.txt viewer.html
bridge.py budget.py build_chassis.py calibrate.py check_console.py check_h7.py
check_reset.py check_trials.py console.py contact_sweep.py design.py display.py
endurance.py export_gains.py manual.py mechanism.py motor_budget.py package_release.py
plant.py read_log.py report.py review_model.py sensitivity.py simulation.py telemetry.py
trials.py validate.py verify_vmc.py virtual_bus.py
Northstar-Sim2Real.cmd reality.py sim2real.py transmission.py identify.py check_transfer.py
visual_mounts.py check_mounts.py
""".split()

PUBLISHED = """
audit.json bench_0.csv budget.json chassis_checks.json com_10mm_centered.csv
combined_vmc.csv console_checks.json contact_sweep.json dynamic_validation.json
endurance.json front.png gas_150_as_0.csv ground_cad_0.csv h7_checks.json
imported.xml motor_budget.json native.csv native_combined_turn.csv native_turn.csv
native_vmc.csv northstar_bench.xml northstar_ground.xml ns_sim_cad_0N.c
perspective.png reference_files.json sensitivity.json side.png soft_combined_turn.csv
trial_checks.json validation.json virtual_bus.json vmc_cad_0.csv vmc_validation.json
transmission.svg transmission.json sim2real.json sim2real.csv ratio_trace.csv identification.json
guides_before.jpg guides_after.jpg visual_checks.json northstar_ground_visual.xml northstar_bench_visual.xml
""".split()

def release_files():
    paths = list(ROOT_FILES)
    paths.extend("generated/" + name for name in PUBLISHED)
    paths.extend(f"generated/lqr_{profile}_{gas}N.json"
                 for profile in ("cad", "single", "pair", "split") for gas in (0, 150, 300))
    paths.extend("config/" + name for name in
                 ("bringup_template.json", "joint_poses.csv", "northstar.json", "test_record.csv","as_built.json"))
    paths.extend("docs/" + name + ".md" for name in ("建模与参考", "试验结果", "调试步骤","Sim2Real"))
    paths.extend("web/" + name for name in ("icon.svg", "index.html", "manual.css", "ui.css", "ui.js"))
    for name, suffixes in [("chassis", {".md", ".h", ".c"}), ("source", {".urdf", ".obj", ".txt"})]:
        paths.extend(p.relative_to(ROOT).as_posix() for p in (ROOT/name).rglob("*")
                     if p.is_file() and p.suffix.lower() in suffixes)
    paths.append("chassis/CMakeLists.txt")
    paths.extend(f"build/{arch}/libnorthstar.a" for arch in ("m4f","m7f"))
    if len(paths) != len(set(paths)) or sum(p.startswith("source/") for p in paths) != 59:
        raise ValueError("Unexpected file list. Check original CAD package and project layout.")
    for rel in paths:
        path = ROOT/rel
        if not path.is_file() or path.is_symlink() or not path.resolve().is_relative_to(ROOT):
            raise ValueError(f"Missing or invalid project file: {rel}")
    return sorted(paths)

def validate_files(paths):
    import manual
    import report
    import check_transfer
    check_transfer.check_evidence()
    if report.render() != (ROOT/"docs/试验结果.md").read_text(encoding="utf8"):
        raise ValueError("Outdated report. Verify and regenerate the test evidence before packaging.")
    for route in manual.PAGES:
        manual.render(route, strict=True)
    for name, _ in manual.ASSETS.values():
        if name not in paths:
            raise ValueError("Missing manual resource: " + name)
    for name in paths:
        if not name.endswith(".md"):
            continue
        page = ROOT/name
        for link in re.findall(r"\]\(([^)]+)\)", page.read_text(encoding="utf8")):
            if link.startswith(("https://", "http://", "#")):
                continue
            dst = (page.parent/link.split("#")[0]).resolve().relative_to(ROOT).as_posix()
            if dst not in paths and not any(r.startswith(dst+"/") for r in paths):
                raise ValueError(f"Broken local link: {name} -> {link}")

def digest(data):
    return hashlib.sha256(data).hexdigest()

def verify_extracted():
    rows = (ROOT/MANIFEST).read_text(encoding="utf8").splitlines()
    seen = set()
    for row in rows:
        expected, rel = row.split("  ", 1)
        p = (ROOT/rel).resolve()
        if not p.is_relative_to(ROOT) or rel in seen or digest(p.read_bytes()) != expected:
            raise ValueError("File check failed: " + rel)
        seen.add(rel)
    if set(release_files()) != seen:
        raise ValueError("Manifest does not match this release layout")
    print(f"SHA-256 verified for {len(seen)} files.")

def pack(out):
    paths = release_files()
    validate_files(paths)
    hashes = {}
    prefix = "northstar_sim/"
    with ZipFile(out, mode="x", compression=ZIP_DEFLATED, compresslevel=6) as z:
        def put(rel, data):
            # Do not embed a workstation's permissions or the build clock.
            info = ZipInfo(prefix+rel, date_time=(2026, 12, 14, 0, 0, 0))
            info.create_system = 3
            info.external_attr = 0o100644 << 16
            z.writestr(info, data, compress_type=ZIP_DEFLATED, compresslevel=6)
        for rel in paths:
            data = (ROOT/rel).read_bytes()
            hashes[rel] = digest(data)
            put(rel, data)
        manifest = "".join(f"{value}  {name}\n" for name, value in hashes.items()).encode("utf8")
        put(MANIFEST, manifest)
    with ZipFile(out) as z:
        if len(z.infolist()) != len(paths)+1 or z.read(prefix+MANIFEST) != manifest:
            raise ValueError("Invalid manifest")
        for rel, expected in hashes.items():
            if digest(z.read(prefix+rel)) != expected:
                raise ValueError("ZIP content mismatch: " + rel)
    print(out, len(paths), "files + manifest,", out.stat().st_size, "bytes")
    print("SHA-256", digest(out.read_bytes()))

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--check",action="store_true",help="Verify a fresh extraction before building")
    parser.add_argument("--out", type=Path, default=ROOT.parent/"北极星_Sim2Real_装配显示修正_20261214.zip")
    args = parser.parse_args()
    if args.check:
        verify_extracted()
    else:
        pack(args.out)
