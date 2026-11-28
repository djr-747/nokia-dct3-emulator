#!/usr/bin/env python3
"""Package the pinned default 3310/5110 DSP co-simulation runtime images.

The private archive is separate from Git and contains no credentials or captures.
Paths follow `run`, the model profiles and `src/models/dsp_image_catalog.c`.
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import io
import json
import os
from pathlib import Path
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
MANIFEST_PATH = "build/client-inputs/3310-5110.json"
SUMS_PATH = "build/client-inputs/3310-5110.sha256"
IMAGES = {
    "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls":
        "6dcb794862da4d37faad3173ee02cb277a99317b6599ee15c268edc0ad7eb71e",
    "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls":
        "92778c5f51ded38ef395cc45aa5e40abbc51340b3eec9ff30827bfc481647d0c",
    "firmware/dsp/rom4/program.be16":
        "4a7a9ba9b3b90c732dce8b2f36522ea49249a7b0d1ecbb4538f7fdbb9c51504f",
    "firmware/dsp/rom4/drom.txt":
        "998f006dd06c3d73adb1ac7401e50dc42496a95dc3e3a396cf8f0bfad38f5055",
    "firmware/dsp/rom6/program.be16":
        "e6a6da69c466c815bcc99ad33f6479f6a70bf3e2f029229269de96ac608d3a3e",
    "firmware/dsp/rom6/drom.txt":
        "0e64f8b15ccc46dd17eb72995cd3079432af7afe69e284237d7f962f534d8e1b",
}


def collect(root: Path) -> dict[str, bytes]:
    files = {}
    for name, expected in IMAGES.items():
        data = (root / name).read_bytes()
        if hashlib.sha256(data).hexdigest() != expected:
            raise ValueError(f"Image does not match the pinned default: {name}")
        files[name] = data
    manifest = {
        "schema": 1,
        "commands": ["./run 3310 gui DSP54_COSIM=1",
                     "./run 5110 gui DSP54_COSIM=1"],
        "images": [{"path": name, "sha256": IMAGES[name], "bytes": len(data)}
                   for name, data in files.items()],
        "eeprom": {"3310": "EEPROM partition in the full MCU flash",
                   "5110": "compiled EE_NSE1 seed; no external file by default"},
        "rom6_pages": "Both program pages are contained in program.be16",
        "overrides": "Custom FW, DSP54_IMAGE, DSP54_DROM, EEPROM and EE5110 inputs are not included",
    }
    files[MANIFEST_PATH] = (json.dumps(manifest, indent=2) + "\n").encode()
    files[SUMS_PATH] = "".join(f"{digest}  {name}\n" for name, digest in IMAGES.items()).encode()
    return files


def package(root: Path, destination: Path) -> str:
    files = collect(root)  # Validate every input before creating any artifact.
    destination.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(prefix=".firmware-pack-", dir=destination.parent)
    temporary = Path(name)
    try:
        with os.fdopen(fd, "wb") as raw:
            with gzip.GzipFile(fileobj=raw, mode="wb", filename="", mtime=0) as compressed:
                with tarfile.open(fileobj=compressed, mode="w") as archive:
                    for path, data in files.items():
                        entry = tarfile.TarInfo(path)
                        entry.mode = 0o600
                        entry.size = len(data)
                        archive.addfile(entry, io.BytesIO(data))
            raw.flush()
            os.fsync(raw.fileno())
        # Atomic no-clobber publication; never overwrite an existing private pack.
        os.link(temporary, destination)
    finally:
        temporary.unlink(missing_ok=True)
    return hashlib.sha256(destination.read_bytes()).hexdigest()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path,
                        default=ROOT / "build/share/internet-link-3310-5110-inputs.tar.gz")
    args = parser.parse_args()
    try:
        digest = package(ROOT, args.output)
    except (OSError, ValueError) as error:
        parser.exit(2, f"firmware pack: {error}\n")
    print(f"{digest}  {args.output}")


if __name__ == "__main__":
    main()
