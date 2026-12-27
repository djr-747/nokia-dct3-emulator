#!/usr/bin/env python3
"""Run the service project's ARM writers inside the DCT3 emulator core.

The reference is a built service checkout, including the generated
build/payload/{catalogue.mk,crc_table.inc}. All outputs go under TMPDIR.
There is no serial, network or physical handset interface in this test.
"""
import argparse
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


# Additional lab builds for chip models and explicit compatibility aliases. These are never
# installed into the service catalogue or used with a serial endpoint.
# The single-word path is only for already writable, unlocked sectors.
# Each tuple names the array size in MiB, boot polarity and sector map.
CANDIDATES = {
    "00B0004A": (1, 0, 0),
    "00B00060@lrs1319": (1, 0, 0),
    "00B00060@lrs1321": (1, 1, 0),
    "00B00061@alias8893": (1, 1, 0),  # historical software mapping only
    "00B00068": (2, 0, 0),
    "00B000D0": (2, 0, 4),
    "00B000E8": (2, 0, 0),
    "00B000EA": (2, 0, 0),
    "80898896@28f320b3": (4, 0, 0),
}


def run(service, scratch, candidates):
    arm = service / "firmware/handset"
    include = service / "build/payload"
    rows = (include / "catalogue.mk").read_text()
    flags = [
        "arm-none-eabi-gcc", "-mcpu=arm7tdmi", "-marm", "-mbig-endian", "-Os",
        "-Wall", "-Wextra", "-Werror", "-std=c11", "-ffreestanding", "-fno-builtin",
        "-nostdlib", "-fno-stack-protector", "-fno-unwind-tables",
        "-fno-asynchronous-unwind-tables", "-Wl,--build-id=none", "-Wl,-EB",
        "-DRESTORE_ONLY", f"-I{arm}", f"-I{include}", f"-T{arm}/writer.ld",
    ]
    def exercise(chip, defs, mode):
        obj = scratch / "guest.elf"
        payload = scratch / "guest.bin"
        mapping = [] if mode else ["-DDCT3_D3FP"]
        subprocess.run([*flags, *defs, *mapping, arm / "writer_start.S", arm / "writer.c",
                        "-o", obj], check=True, cwd=scratch)
        subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", "-j", ".image",
                        obj, payload], check=True, cwd=scratch)
        subprocess.run([ROOT / "build/dct3_test_flash_writer", chip, payload, str(mode)],
                       timeout=60, check=True, cwd=scratch)

    if candidates:
        for chip, (mib, bottom, shape) in CANDIDATES.items():
            word = chip.partition("@")[0]
            if f"NOR_{word} :=" in rows:
                raise ValueError(f"{word} now has a service writer, review the lab matrix")
            exercise(chip, [f"-DDCT3_DEVICE=0x{word}u", f"-DARRAY_SIZE=0x{mib}00000u",
                            f"-DBOOT_BOTTOM={bottom}", f"-DSECTOR_MAP={shape}",
                            "-DNO_LOCK_BITS", "-DNO_CFI"], 0)
        print(f"Lab-only linear builds passed on {len(CANDIDATES)} emulated fittings")
        return

    tested = set()
    direct_count = 0
    for chip, options in re.findall(r"^NOR_([0-9A-F]{8}) := (.+)$", rows, re.M):
        defs = options.split()
        if not all(re.fullmatch(r"-D[A-Z_0-9]+(?:=(?:0x)?[A-Fa-f0-9]+u?)?", x) for x in defs):
            raise ValueError(f"unrecognised flag in service catalogue for {chip}")
        if chip in tested or f"-DDCT3_DEVICE=0x{chip}u" not in defs:
            raise ValueError(f"duplicate or inconsistent writer for {chip}")
        tested.add(chip)
        # D3FP uses CPU-order flash. The non-resident 4 MiB algorithms
        # also have a direct A21 build. B3 hardware uses the resident path.
        direct = "-DARRAY_SIZE=0x400000u" in defs and "-DNEEDS_RESIDENT" not in defs
        for mode in range(1 + direct):
            exercise(chip, defs, mode)
            direct_count += mode
    if len(tested) != 50 or direct_count != 6:
        raise RuntimeError(f"review service coverage: {len(tested)} linear, {direct_count} direct")
    print(f"ARM guest writers passed: {len(tested)} linear and {direct_count} direct")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--service", type=Path, required=True)
    parser.add_argument("--candidates", action="store_true",
                        help="test additional unshipped combinations on unlocked virtual chips")
    args = parser.parse_args()
    subprocess.run(["make", "-s", "build/dct3_test_flash_writer"], cwd=ROOT, check=True)
    with tempfile.TemporaryDirectory(prefix="nor-arm.", dir=os.environ["TMPDIR"]) as work:
        run(args.service.resolve(), Path(work).resolve(), args.candidates)
