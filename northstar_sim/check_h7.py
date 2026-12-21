"""Synthetic HAL tests. Optionally compile an RX-only object against an existing CubeH7 export."""
import argparse
from pathlib import Path
import json
import os
from build_chassis import BUILD, ROOT, FLAGS, SOURCES, ARCH, run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cube", type=Path, help="STM32H723 Cube project containing Core/Inc and Drivers")
    args = parser.parse_args()
    BUILD.mkdir(exist_ok=True)
    src = "ports/stm32h7/ns_h7_monitor.c"
    common = ["-Iports/stm32h7", "-Iinclude"]
    results = {"board_tested": False, "host": []}
    for bits in (0, 16):
        program = "test_h7_" + str(bits) + (".exe" if os.name == "nt" else "")
        run(os.getenv("CC", "gcc"), *FLAGS, *common, "-Itests/h7_mock", f"-DNS_MOCK_SHIFT={bits}",
            *SOURCES, src, "tests/test_h7_monitor.c", "-o", "../build/" + program, "-lm")
        results["host"].append(run(str(BUILD / program)))
    if args.cube:
        includes = ["Core/Inc", "Drivers/STM32H7xx_HAL_Driver/Inc",
                    "Drivers/CMSIS/Device/ST/STM32H7xx/Include", "Drivers/CMSIS/Include"]
        flags = ["-I" + str(args.cube.resolve() / part) for part in includes]
        (BUILD / "m7f").mkdir(exist_ok=True)
        obj = "../build/m7f/ns_h7_monitor.o"
        run("arm-none-eabi-gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", *ARCH["m7f"],
            "-mthumb", "-mfloat-abi=hard", "-DUSE_HAL_DRIVER", "-DSTM32H723xx", *common,
            *flags, "-c", src, "-o", obj)
        symbols = sorted(line.split()[-1] for line in run("arm-none-eabi-nm", "-u", obj).splitlines())
        allow = {"HAL_FDCAN_GetState", "HAL_FDCAN_GetRxMessage", "HAL_FDCAN_GetRxFifoFillLevel",
                 "ns_observe_frame", "memcpy", "memset", "__aeabi_memclr", "__aeabi_memcpy"}
        if set(symbols) - allow or "ns_observe_frame" not in symbols:
            raise RuntimeError(f"Unexpected external references: {symbols}")
        results.update(target="STM32H723xx", undefined_symbols=symbols,
                       compiler=run("arm-none-eabi-gcc", "--version").splitlines()[0])
    data = json.dumps(results, ensure_ascii=False, indent=2)
    print(data)
    (ROOT / "generated").mkdir(exist_ok=True)
    (ROOT / "generated" / "h7_checks.json").write_text(data, encoding="utf-8")


if __name__ == "__main__":
    main()
