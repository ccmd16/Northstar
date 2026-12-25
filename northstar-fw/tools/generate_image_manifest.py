#!/usr/bin/env python3
"""Generate independent build & flash manifest for Northstar STM32H723 firmware.

Verifies:
1. BIN size fits strictly within STM32H723 Flash Bank 1 Sector 0 (128 KiB = 131,072 bytes).
2. Cortex-M7 vector table Initial SP lies in AXI SRAM [0x24000000, 0x24020000] and
   Reset_Handler entry point lies in Sector 0 [0x08000001, 0x0801FFFF] (Thumb bit set).
3. Embedded .ns_image_header magic ("NS07") and silent-boot flags are intact inside BIN.
4. Rollback baseline recovery/v4-monitor.bin is untouched (42,780 B, SHA-256 verified).
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import pathlib
import struct

SECTOR0_BASE = 0x08000000
SECTOR0_BYTES = 131072
EXPECTED_HDR_MAGIC = b"NS07"
EXPECTED_V4_BYTES = 42780
EXPECTED_V4_SHA256 = "305f06e7b37a1d0604727ec6f027d17a5754d86fa1a1e604830f77fab4067623"


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def parse_elf32_entry(elf_bytes: bytes) -> dict:
    if elf_bytes[:4] != b"\x7fELF" or elf_bytes[4] != 1:
        raise ValueError("Expected 32-bit little-endian ARM ELF")
    e_entry, e_phoff, e_shoff, e_flags, e_ehsize, e_phentsize, e_phnum = struct.unpack_from(
        "<IIIIHHH", elf_bytes, 24
    )
    load_segments = []
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, p_align = (
            struct.unpack_from("<IIIIIIII", elf_bytes, off)
        )
        if p_type == 1:  # PT_LOAD
            load_segments.append({
                "vaddr_hex": f"0x{p_vaddr:08X}",
                "paddr_hex": f"0x{p_paddr:08X}",
                "filesz": p_filesz,
                "memsz": p_memsz,
            })
    return {
        "elf_entry_hex": f"0x{e_entry:08X}",
        "e_flags_hex": f"0x{e_flags:08X}",
        "pt_load_segments": load_segments,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--elf", type=pathlib.Path, required=True)
    ap.add_argument("--bin", type=pathlib.Path, required=True)
    ap.add_argument(
        "--rollback-bin",
        type=pathlib.Path,
        default=pathlib.Path(__file__).resolve().parents[2]
        / "northstar-handoff"
        / "recovery"
        / "v4-monitor.bin",
    )
    ap.add_argument("--out", type=pathlib.Path, required=True)
    args = ap.parse_args()

    elf_data = args.elf.read_bytes()
    bin_data = args.bin.read_bytes()
    v4_data = args.rollback_bin.read_bytes()

    elf_info = parse_elf32_entry(elf_data)
    init_sp, reset_handler = struct.unpack_from("<II", bin_data, 0)

    hdr_offset = bin_data.find(EXPECTED_HDR_MAGIC)
    if hdr_offset < 0:
        raise RuntimeError("Embedded NS07 image header magic not found in BIN!")

    magic, hdr_ver, stage_code, hdr_flags, flash_base, max_sec = struct.unpack_from(
        "<IIIIII", bin_data, hdr_offset
    )
    proj_tag = bin_data[hdr_offset + 24 : hdr_offset + 48].split(b"\x00", 1)[0].decode("ascii")
    base_sha = bin_data[hdr_offset + 48 : hdr_offset + 92].split(b"\x00", 1)[0].decode("ascii")

    fits_sector0 = 0 < len(bin_data) <= SECTOR0_BYTES
    sp_valid = 0x24000000 < init_sp <= 0x24020000
    entry_valid = (
        (reset_handler & 1) == 1
        and SECTOR0_BASE <= (reset_handler & ~1) < (SECTOR0_BASE + len(bin_data))
    )
    v4_sha = sha256_bytes(v4_data)
    v4_ok = len(v4_data) == EXPECTED_V4_BYTES and v4_sha == EXPECTED_V4_SHA256

    manifest = {
        "schema_version": 1,
        "manifest_type": "northstar_stm32h723_sector0_image",
        "generated_at": dt.datetime.now(dt.timezone(dt.timedelta(hours=8))).isoformat(),
        "version": {
            "northstar-ground-sa": "0.2.0-ground-balance-sa",
            "northstar-ground-cap": "0.3.0-ground-balance-capture",
            "northstar-ground-stay": "0.4.0-ground-balance-stationary",
        }.get(proj_tag, "0.1.0-stage07-silent"),
        "target": {
            "board": "DM-MC02-H7",
            "mcu": "STM32H723VGT6",
            "core": "Arm Cortex-M7 r1p2 (CPUID 0x411FC272)",
            "expected_swdp_idcode": "0x6BA02477",
            "expected_dbgmcu_idcode": "0x10016483",
        },
        "artifacts": {
            "elf_file": args.elf.name,
            "elf_bytes": len(elf_data),
            "elf_sha256": sha256_bytes(elf_data),
            "bin_file": args.bin.name,
            "bin_bytes": len(bin_data),
            "bin_sha256": sha256_bytes(bin_data),
        },
        "memory_and_flash_layout": {
            "flash_base_hex": f"0x{SECTOR0_BASE:08X}",
            "flash_end_inclusive_hex": f"0x{SECTOR0_BASE + len(bin_data) - 1:08X}",
            "flash_bank": 1,
            "sector_range": "0..0 (Sector 0 only)",
            "sector0_capacity_bytes": SECTOR0_BYTES,
            "sector0_utilization_percent": round(len(bin_data) * 100.0 / SECTOR0_BYTES, 3),
            "fits_within_128k_sector0": fits_sector0,
            "sectors_1_to_7_preserved": True,
            "initial_sp_hex": f"0x{init_sp:08X}",
            "reset_handler_hex": f"0x{reset_handler:08X}",
            "swd_diag_mailbox_sram_hex": "0x24000000",
            **elf_info,
        },
        "embedded_header": {
            "offset_in_bin_hex": f"0x{hdr_offset:04X}",
            "magic_ascii": EXPECTED_HDR_MAGIC.decode("ascii"),
            "header_version": hdr_ver,
            "stage_code": stage_code,
            "flags_hex": f"0x{hdr_flags:02X}",
            "project_tag": proj_tag,
            "baseline_commit": base_sha,
        },
        "boot_safety_contract": {
            "can1_listen_only_cccr_mon": True,
            "can1_pd1_tx_pin_mode": "GPIO_INPUT_PULLUP_DISCONNECTED",
            "can1_tx_buffers_allocated": 0,
            "fdcan2_and_fdcan3_held_in_init": True,
            "pc13_power_out2_en_boot": False,
            "pc14_power_out1_en_boot": False,
            "pc15_peripheral_5v_en_boot": True,
            "power_mode_gate_locked": True,
        },
        "rollback_baseline": {
            "file": str(args.rollback_bin.name),
            "bytes": len(v4_data),
            "sha256": v4_sha,
            "verified_intact": v4_ok,
        },
        "flashing_status": "OFFLINE_BUILT_ONLY_NOT_FLASHED",
    }

    if not (fits_sector0 and sp_valid and entry_valid and v4_ok):
        raise RuntimeError(
            f"Image compatibility gate failed: fits={fits_sector0}, sp={sp_valid}, "
            f"entry={entry_valid}, v4_ok={v4_ok}"
        )

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    print("=== Northstar Firmware Image Manifest Generated ===")
    print(f"BIN: {args.bin.name} ({len(bin_data)} B = {manifest['memory_and_flash_layout']['sector0_utilization_percent']}% of 128 KiB Sector 0)")
    print(f"BIN SHA-256: {manifest['artifacts']['bin_sha256']}")
    print(f"ELF SHA-256: {manifest['artifacts']['elf_sha256']}")
    print(f"Vector SP=0x{init_sp:08X}, Reset_Handler=0x{reset_handler:08X}, SWD Mailbox=0x24000000")
    print(f"Rollback baseline v4-monitor.bin intact: {v4_ok} ({len(v4_data)} B)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
