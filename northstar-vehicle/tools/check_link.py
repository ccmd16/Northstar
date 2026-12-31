"""Offline MC02 link validation. Does not import serial, USB or debug tools."""

import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "build" / "link"


def check(stage: Path) -> None:
    env = os.environ.copy()
    for tree in ("firmware", "include", "src/link", "tests", "cmake"):
        shutil.copytree(ROOT / tree, stage / tree)

    def run(*args: str, capture: bool = False) -> str:
        proc = subprocess.run(args, cwd=stage, env=env, timeout=90, check=True, text=True,
                              stdout=subprocess.PIPE if capture else None)
        return proc.stdout or ""

    def build(folder: str, option: str) -> None:
        run("cmake", "-S", "firmware/link", "-B", folder, "-G", "Ninja", option)
        run("cmake", "--build", folder, "--parallel", "3")

    gcc = shutil.which("gcc")
    if not gcc:
        raise RuntimeError("Native gcc is required.")
    env["PATH"] = str(Path(gcc).parent) + os.pathsep + env["PATH"]
    build("host", f"-DCMAKE_C_COMPILER={Path(gcc).as_posix()}")
    run("ctest", "--test-dir", "host", "--output-on-failure", "--no-tests=error")
    suite = json.loads(run("ctest", "--test-dir", "host", "--show-only=json-v1", capture=True))
    tests = [test["name"] for test in suite["tests"]]
    if set(tests) != {"link_" + case for case in ("framing", "wheels", "identity", "commit", "faults")}:
        raise RuntimeError("Incomplete diagnostic test suite.")
    build("arm", "-DCMAKE_TOOLCHAIN_FILE=" + (stage / "cmake/arm-none-eabi-toolchain.cmake").as_posix())
    image = (stage / "arm/mc02_upper_diag.bin").read_bytes()
    sp, pc = struct.unpack_from("<II", image)
    if (len(image) > 128 * 1024 or sp != 0x24020000 or not pc & 1 or
            not 0x08000000 <= pc < 0x08000000 + len(image)):
        raise RuntimeError("Unexpected upper image layout.")
    lower = run("arm-none-eabi-nm", "--defined-only", "arm/libmc02_lower_link.a", capture=True)
    upper = run("arm-none-eabi-nm", "--defined-only", "arm/mc02_upper_diag.elf", capture=True)
    if ("mc02_lower_poll" not in lower or "nsl_handle" in lower or "nsl_handle" not in upper or
            any(sym in upper for sym in ("ns_balance", "ns_friction", "ns_feeder"))):
        raise RuntimeError("Unexpected diagnostic target linkage.")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    files = ("mc02_upper_diag.elf", "mc02_upper_diag.bin", "mc02_upper_diag.map", "libmc02_lower_link.a")
    for name in files:
        shutil.copyfile(stage / "arm" / name, OUTPUT / name)
    summary = dict(scope="offline", hardware_tested=False, flashed=False, tests_passed=tests,
                   upper_bytes=len(image), upper_sha256=hashlib.sha256(image).hexdigest(),
                   reset_vector=hex(pc), initial_sp=hex(sp))
    (OUTPUT / "check.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"PASS {len(tests)} suites, upper {len(image)} bytes. {OUTPUT}")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="northstar_link_") as tmp:
        check(Path(tmp))
