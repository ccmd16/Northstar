#!/usr/bin/env python3
"""One-click offline host + STM32H723 firmware builder & test runner for northstar-fw.

Automatically stages compiler temp/object paths in an ASCII directory so MinGW binutils
(`as.exe` / `ld.exe`) never choke on the Chinese workspace directory name `E:/轮腿`,
then copies all built artifacts and JSON verification reports back into `E:/轮腿/northstar-fw/build/`.
"""

from __future__ import annotations

import argparse
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile


def find_ascii_stage_dir() -> pathlib.Path:
    candidates = [
        os.environ.get("NS_ASCII_STAGE_DIR"),
        pathlib.Path.home() / ".gemini" / "antigravity" / "ns_ascii_stage",
        pathlib.Path(tempfile.gettempdir()) / "ns_ascii_stage",
    ]
    for c in candidates:
        if not c:
            continue
        p = pathlib.Path(c)
        try:
            str(p).encode("ascii")
            p.mkdir(parents=True, exist_ok=True)
            probe = p / ".write_probe"
            probe.write_bytes(b"ok")
            probe.unlink()
            return p
        except Exception:
            continue
    raise RuntimeError("Could not find a writable ASCII staging directory")


def build_and_run_host(fw_dir: pathlib.Path, handoff_dir: pathlib.Path, stage_dir: pathlib.Path) -> dict:
    src_stage = stage_dir / "src_tree"
    if src_stage.exists():
        shutil.rmtree(src_stage)
    for sub in ("include", "src", "tests", "tools", "firmware", "cmake"):
        s = fw_dir / sub
        if s.exists():
            shutil.copytree(s, src_stage / sub)
    shutil.copy2(fw_dir / "CMakeLists.txt", src_stage / "CMakeLists.txt")

    ev_stage = stage_dir / "evidence"
    if ev_stage.exists():
        shutil.rmtree(ev_stage)
    shutil.copytree(handoff_dir / "evidence", ev_stage)

    tmp_dir = stage_dir / "tmp"
    out_dir = stage_dir / "host_out"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    out_dir.mkdir(parents=True, exist_ok=True)

    env = os.environ.copy()
    env["TEMP"] = str(tmp_dir)
    env["TMP"] = str(tmp_dir)

    gcc = shutil.which("gcc") or "D:/msys64/mingw64/bin/gcc.exe"
    cflags = ["-pipe", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Iinclude"]

    core_objs = []
    for cfile in ("src/core/ns_config.c", "src/core/ns_protocol.c", "src/core/ns_diag.c"):
        obj = out_dir / (pathlib.Path(cfile).stem + ".o")
        r = subprocess.run([gcc, *cflags, "-c", cfile, "-o", str(obj)], cwd=str(src_stage), env=env, capture_output=True)
        if r.returncode != 0:
            raise RuntimeError(f"Host compile failed ({cfile}):\n" + r.stderr.decode("gbk", "replace"))
        core_objs.append(str(obj))

    for src_rel, exe_name in (
        ("tests/test_protocol_and_diag.c", "ns_test_suite.exe"),
        ("tools/ns_replay_cli.c", "ns_replay_cli.exe"),
    ):
        main_obj = out_dir / (pathlib.Path(src_rel).stem + ".o")
        exe_path = out_dir / exe_name
        r1 = subprocess.run([gcc, *cflags, "-c", src_rel, "-o", str(main_obj)], cwd=str(src_stage), env=env, capture_output=True)
        if r1.returncode != 0:
            raise RuntimeError(f"Host compile failed ({src_rel}):\n" + r1.stderr.decode("gbk", "replace"))
        r2 = subprocess.run([gcc, str(main_obj), *core_objs, "-o", str(exe_path)], cwd=str(src_stage), env=env, capture_output=True)
        if r2.returncode != 0:
            raise RuntimeError(f"Host link failed ({exe_name}):\n" + r2.stderr.decode("gbk", "replace"))

    dest_host = fw_dir / "build" / "host"
    dest_reports = fw_dir / "build" / "reports"
    dest_host.mkdir(parents=True, exist_ok=True)
    dest_reports.mkdir(parents=True, exist_ok=True)
    for exe_name in ("ns_test_suite.exe", "ns_replay_cli.exe"):
        shutil.copy2(out_dir / exe_name, dest_host / exe_name)

    t_res = subprocess.run([str(out_dir / "ns_test_suite.exe")], cwd=str(src_stage), capture_output=True, text=True, encoding="utf-8")
    print(t_res.stdout, end="")
    if t_res.returncode != 0:
        raise RuntimeError(f"ns_test_suite failed:\n{t_res.stderr}")

    rep_json_stage = out_dir / "host_replay_report.json"
    r_res = subprocess.run(
        [str(out_dir / "ns_replay_cli.exe"), "--evidence-dir", str(ev_stage), "--json-out", str(rep_json_stage)],
        cwd=str(src_stage),
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    print(r_res.stdout, end="")
    if r_res.returncode != 0:
        raise RuntimeError(f"ns_replay_cli failed:\n{r_res.stderr}")
    shutil.copy2(rep_json_stage, dest_reports / "host_replay_report.json")

    return {"host_built": True, "host_tests_passed": True}


def try_build_target_firmware(fw_dir: pathlib.Path, handoff_dir: pathlib.Path, stage_dir: pathlib.Path) -> dict:
    src_stage = stage_dir / "src_tree"
    fw_out = stage_dir / "fw_out"
    fw_out.mkdir(parents=True, exist_ok=True)
    tmp_dir = stage_dir / "tmp"

    env = os.environ.copy()
    env["TEMP"] = str(tmp_dir)
    env["TMP"] = str(tmp_dir)

    arm_gcc = shutil.which("arm-none-eabi-gcc") or "D:/tools/arm-gnu-toolchain/bin/arm-none-eabi-gcc.exe"
    arm_objcopy = shutil.which("arm-none-eabi-objcopy") or "D:/tools/arm-gnu-toolchain/bin/arm-none-eabi-objcopy.exe"
    arm_size = shutil.which("arm-none-eabi-size") or "D:/tools/arm-gnu-toolchain/bin/arm-none-eabi-size.exe"

    mcu_flags = [
        "-mcpu=cortex-m7",
        "-mthumb",
        "-mfpu=fpv5-d16",
        "-mfloat-abi=hard",
        "-std=c11",
        "-Os",
        "-ffunction-sections",
        "-fdata-sections",
        "-fno-common",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Iinclude",
        "-Ifirmware",
    ]

    fw_sources = [
        "src/core/ns_config.c",
        "src/core/ns_protocol.c",
        "src/core/ns_diag.c",
        "firmware/startup_stm32h723.c",
        "firmware/main_silent_diag.c",
    ]

    try:
        objs = []
        for s in fw_sources:
            obj = fw_out / (pathlib.Path(s).stem + ".o")
            r = subprocess.run([arm_gcc, *mcu_flags, "-c", s, "-o", str(obj)], cwd=str(src_stage), env=env, capture_output=True)
            if r.returncode != 0:
                return {"firmware_built": False, "reason": r.stderr.decode("gbk", "replace").strip()}
            objs.append(str(obj))

        elf_stage = fw_out / "northstar_silent_diag.elf"
        bin_stage = fw_out / "northstar_silent_diag.bin"
        map_stage = fw_out / "northstar_silent_diag.map"

        link_cmd = [
            arm_gcc,
            "-mcpu=cortex-m7",
            "-mthumb",
            "-mfpu=fpv5-d16",
            "-mfloat-abi=hard",
            "-nostdlib",
            "-Wl,--gc-sections",
            "-Tfirmware/stm32h723vg_sector0.ld",
            f"-Wl,-Map={map_stage.as_posix()}",
            *objs,
            "-lgcc",
            "-o",
            str(elf_stage),
        ]
        rl = subprocess.run(link_cmd, cwd=str(src_stage), env=env, capture_output=True)
        if rl.returncode != 0:
            return {"firmware_built": False, "reason": rl.stderr.decode("gbk", "replace").strip()}

        ro = subprocess.run([arm_objcopy, "-O", "binary", str(elf_stage), str(bin_stage)], cwd=str(src_stage), env=env, capture_output=True)
        if ro.returncode != 0:
            return {"firmware_built": False, "reason": ro.stderr.decode("gbk", "replace").strip()}

        rs = subprocess.run([arm_size, str(elf_stage)], cwd=str(src_stage), env=env, capture_output=True, text=True)
        if rs.returncode == 0:
            print(rs.stdout, end="")

        dest_fw = fw_dir / "build" / "firmware"
        dest_fw.mkdir(parents=True, exist_ok=True)
        for p in (elf_stage, bin_stage, map_stage):
            shutil.copy2(p, dest_fw / p.name)

        subprocess.run(
            [
                sys.executable,
                str(fw_dir / "tools" / "generate_image_manifest.py"),
                "--elf", str(dest_fw / "northstar_silent_diag.elf"),
                "--bin", str(dest_fw / "northstar_silent_diag.bin"),
                "--rollback-bin", str(handoff_dir / "recovery" / "v4-monitor.bin"),
                "--out", str(dest_fw / "image-manifest.json"),
            ],
            check=True,
        )
        return {"firmware_built": True, "reason": "OK"}
    except OSError as exc:
        return {"firmware_built": False, "reason": f"{type(exc).__name__}: {exc}"}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage-dir", type=pathlib.Path, default=None)
    args = ap.parse_args()

    fw_dir = pathlib.Path(__file__).resolve().parents[1]
    handoff_dir = fw_dir.parent / "northstar-handoff"
    stage_dir = args.stage_dir if args.stage_dir else find_ascii_stage_dir()

    host_status = build_and_run_host(fw_dir, handoff_dir, stage_dir)
    fw_status = try_build_target_firmware(fw_dir, handoff_dir, stage_dir)

    print("=== Build Summary ===")
    print(f"Host C11 Diagnostic & Replay Built/Tested: {host_status['host_tests_passed']}")
    print(f"Target STM32H723 Firmware Cross-Compiled:  {fw_status['firmware_built']} ({fw_status['reason']})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
