"""Offline regression tests for an existing Debug build. Never opens a probe."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

root = Path(__file__).resolve().parent
build = root / "build"
elf = build / "Debug" / "NorthstarRx.elf"
if not elf.is_file():
    raise SystemExit("Build the Debug preset first.")
gcc = shutil.which("gcc")
nm = shutil.which("arm-none-eabi-nm")
if not gcc or not nm:
    raise SystemExit("PATH must contain host gcc and arm-none-eabi-nm.")
env = dict(os.environ)
env["PATH"] = str(Path(gcc).parent) + os.pathsep + env["PATH"]

def run(*args):
    subprocess.run(args, cwd=root, check=True, env=env)

for test in ("test_measure","test_elrs"):
    binary = build / (test + (".exe" if os.name == "nt" else ""))
    run(gcc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-O2", "-ICore/Inc", "-Irx",
        "-Ithird_party/crsf-c", "tests/"+test+".c", "Core/Src/measure.c", "rx/ns_can.c",
        "rx/ns_sensors.c", "rx/ns_observe.c", "rx/ns_elrs.c", "third_party/crsf-c/crsf.c",
        "-lm", "-o", binary)
    run(binary)
run(sys.executable, "-B", "tests/test_reader.py")
run(sys.executable, "-B", "tools/read_rx.py")
run("cmake", "-DNM="+nm, "-DELF="+str(elf), "-P", "cmake/verify-rx.cmake")
print("PASS offline only. No hardware accessed.")
