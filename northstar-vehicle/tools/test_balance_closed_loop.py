"""Build the real MC02 control core on the host and run synthetic regressions. No device I/O."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FIELDS = ("fast mass_body_kg current_lag_s pitch_offset_rad base_com_m direction "
          "peak_pitch_deg stand_pitch_deg speed_error_mps yaw_error_rads "
          "stop_speed_mps final_pitch_deg drift_last3s_m peak_wheel_a max_u final_min_u").split()


def run_closed_loop_verification(out_path: Path) -> dict:
    cc = shutil.which(os.environ.get("CC", "gcc"))
    if not cc:
        raise RuntimeError("Set CC to a native GCC or Clang compiler.")
    env = os.environ.copy()
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env["PATH"]
    sources = ["src/core/ns_" + name + ".c" for name in ("config", "protocol", "diag", "can_tx")]
    sources.append("src/chassis/ns_balance.c")
    sources.append("tests/test_chassis_balance.c")
    with tempfile.TemporaryDirectory(prefix="ns_host_test_") as tmp:
        stage = Path(tmp)
        for directory in ("include", "src", "tests"):
            shutil.copytree(ROOT / directory, stage / directory)
        exe = stage / ("chassis_test.exe" if os.name == "nt" else "chassis_test")
        subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Iinclude",
                        *sources, "-lm", "-o", str(exe)], cwd=tmp, env=env, check=True)
        output = subprocess.check_output([str(exe)], cwd=tmp, env=env, text=True)
        files = [stage / file for file in sources] + sorted((stage / "include").rglob("*.h"))
        digests = {path.relative_to(stage).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
                   for path in files}
    metrics, cases = {}, []
    for line in output.splitlines():
        if line.startswith("plant "):
            row = line.split()[1:]
            if len(row) != len(FIELDS):
                raise RuntimeError(line)
            cases.append(dict(zip(FIELDS, map(float, row))))
        else:
            k, v = line.split("=", 1)
            metrics[k] = v if v == "pass" else float(v)
    if len(cases) != 16 or metrics.get("interlocks") != "pass":
        raise RuntimeError("Incomplete controller regression output")
    worst = {k: max(c[k] for c in cases) for k in FIELDS[6:14]}
    report = {
        "schema_version": 2, "controller": "MC02 stability-r1", "hardware_tested": False,
        "model": "2 ms nonlinear rigid pendulum, synthetic wheel and gyro feedback, ideal hip tracking",
        "limits": "No backlash, gas-spring load, static friction, tire slip, bus delays or frame flex.",
        "scenario": "28 s (one extended to 116 s for post-stop hold), initial 2 or 3 deg, forward 0.45 or 1.20 m/s with yaw, stop, reverse, lift and lower, two disturbances",
        "hip_test": "Separate 20 s actuator stress case, assumed inertia 0.045, damping 0.20 and unequal synthetic loads",
        "windows": "stand 2.5-4 s, speed and yaw 5.8-6.3 s, stop 9.7-10.99 s, final 25-28 s",
        "metrics": metrics, "worst": worst, "cases": cases, "sha256": digests,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print("PASS: 16 synthetic motion cases and interlock regressions")
    print(metrics, worst)
    return report


if __name__ == "__main__":
    run_closed_loop_verification(ROOT / "build" / "reports" / "balance_closed_loop_report.json")
