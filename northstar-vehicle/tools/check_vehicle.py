"""Build and test the local vehicle project offline. No board or serial tools are used."""

import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from test_balance_closed_loop import run_closed_loop_verification

ROOT = Path(__file__).resolve().parents[1]
REPORTS = ROOT / "build" / "reports"
R1_SHA256 = "5712fa96870374a39ac10f176f1689fa7a00ce86661f6e46c2e973b7956ee62e"
PREVIEW_SYMBOLS = {
    "ns_vehicle_preview", "ns_vehicle_defaults", "ns_gimbal_preview", "ns_friction_preview",
    "ns_power_status", "ns_feeder_status", "ns_referee_status",
}


def check(stage: Path) -> dict:
    # Some Windows GCC tools cannot open non-ASCII source paths.
    for folder in ("cmake", "include", "src", "firmware", "tools", "tests", "config"):
        shutil.copytree(ROOT / folder, stage / folder, ignore=shutil.ignore_patterns("__pycache__"))
    shutil.copy2(ROOT / "CMakeLists.txt", stage)

    cc = shutil.which(os.environ.get("CC", "gcc"))
    if not cc:
        raise RuntimeError("A native C compiler is required. Set CC or install GCC.")
    env = os.environ.copy()
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env["PATH"]

    def run(*args: str, capture: bool = False) -> str:
        result = subprocess.run(args, check=True, cwd=stage, env=env, text=True, timeout=150,
                                stdout=subprocess.PIPE if capture else None)
        return result.stdout or ""

    def build(folder: str, option: str) -> None:
        run("cmake", "-S", ".", "-B", folder, "-G", "Ninja", option)
        run("cmake", "--build", folder, "--parallel", "3")

    def symbols(path: str) -> set[str]:
        table = run("arm-none-eabi-nm", "--defined-only", "--extern-only", path, capture=True)
        return {row.split()[-1] for row in table.splitlines() if len(row.split()) >= 2}

    build("host", f"-DCMAKE_C_COMPILER={Path(cc).as_posix()}")
    tests = json.loads(run("ctest", "--test-dir", "host", "--show-only=json-v1", capture=True))
    names = [test["name"] for test in tests["tests"]]
    if "vehicle_preview" not in names or "chassis_balance_regression" not in names:
        raise RuntimeError("Missing vehicle or chassis regression.")
    run("ctest", "--test-dir", "host", "--output-on-failure")

    build("arm", "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-toolchain.cmake")
    preview = symbols("arm/libnorthstar_vehicle_preview.a")
    firmware = symbols("arm/northstar_balance_fixed_height.elf")
    if PREVIEW_SYMBOLS - preview:
        raise RuntimeError(f"Missing preview modules: {sorted(PREVIEW_SYMBOLS - preview)}")
    if preview & firmware:
        raise RuntimeError(f"Preview symbols in chassis firmware: {sorted(preview & firmware)}")

    image = (stage / "arm/northstar_balance_fixed_height.bin").read_bytes()
    digest = hashlib.sha256(image).hexdigest()
    reference = ROOT.parent / "northstar-fw/build/stability-r1/northstar_stability_r1.bin"
    if digest != R1_SHA256:
        raise RuntimeError(f"Image differs from stability-r1. Check toolchain and changes. SHA-256 {digest}")
    if reference.is_file() and reference.read_bytes() != image:
        raise RuntimeError("The local stability-r1 binary differs from the rebuilt image.")

    model = run_closed_loop_verification(REPORTS / "balance_closed_loop_report.json")
    return {
        "hardware_tested": False, "host_tests_passed": names, "model_cases_passed": len(model["cases"]),
        "arm_preview_exports": sorted(preview), "preview_in_chassis": False,
        "chassis_bytes": len(image), "chassis_sha256": digest, "matches_r1_digest": True,
        "compared_with_local_r1_binary": reference.is_file(),
    }


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="ns_vehicle_") as folder:
        summary = check(Path(folder))
    report = REPORTS / "vehicle_check.json"
    report.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"PASS: {report}")
