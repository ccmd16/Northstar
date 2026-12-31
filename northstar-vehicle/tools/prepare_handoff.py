"""Verify existing local replay inputs, or prepare them from the original source tree."""

import csv
import hashlib
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[2]
MANIFEST = Path(__file__).resolve().parents[1] / "data" / "replay_sources.csv"
DESTINATION = ROOT / "northstar-handoff"


def prepare() -> None:
    with MANIFEST.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))

    local_manifest = DESTINATION / "source-manifest.csv"
    existing = local_manifest.exists()
    copies = [(MANIFEST, local_manifest)]
    for row in rows:
        target = (DESTINATION / row["local_path"]).resolve()
        source = target if existing else (ROOT / row["source"]).resolve()
        if not source.is_relative_to(ROOT) or not target.is_relative_to(DESTINATION):
            raise ValueError("Unexpected path in replay manifest")
        if hashlib.sha256(source.read_bytes()).hexdigest() != row["sha256"]:
            raise ValueError(f"Hash mismatch: {source}")
        copies.append((source, target))

    if existing:
        print(f"Verified {len(rows)} existing replay inputs without changes.")
        return

    # Never replace field measurements or a recovery image modified on site.
    for source, target in copies:
        if target.exists() and source.read_bytes() != target.read_bytes():
            raise FileExistsError(f"Preserving existing file: {target}")
    for source, target in copies:
        if not target.exists():
            target.parent.mkdir(parents=True, exist_ok=True)
            with source.open("rb") as src, target.open("xb") as dst:
                shutil.copyfileobj(src, dst)
    print(f"Verified {len(rows)} replay inputs in {DESTINATION}")


if __name__ == "__main__":
    prepare()
