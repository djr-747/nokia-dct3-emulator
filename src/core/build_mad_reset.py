"""Build the project reset page with GNU Arm binutils. No firmware inputs."""

import argparse
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
HEADER = HERE / "mad_arm_boot.h"


def assemble():
    with tempfile.TemporaryDirectory() as tmp:
        def arm(tool, *args):
            subprocess.run(["arm-none-eabi-" + tool, *args], cwd=tmp, check=True)

        arm("as", "-EB", "-mcpu=arm7tdmi", "-o", "reset.o", HERE / "mad_reset.S")
        arm("ld", "-EB", "-Ttext=0", "-e", "mad_reset", "-o", "reset.elf", "reset.o")
        arm("objcopy", "-O", "binary", "-j", ".text", "reset.elf", "reset.bin")
        page = (Path(tmp) / "reset.bin").read_bytes()
    if len(page) != 256:
        raise SystemExit(f"Expected one 256-byte reset page, got {len(page)} bytes")
    return page


def header(page):
    lines = [
        "/* Generated from mad_reset.S by build_mad_reset.py. */",
        "static const uint8_t mad_arm_boot[DCT3_ARM_BOOT_BYTES] = {",
    ]
    for i in range(0, len(page), 12):
        lines.append("    " + ", ".join(f"0x{x:02x}" for x in page[i:i + 12]) + ",")
    return "\n".join([*lines, "};", ""])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Fail on a stale header")
    parser.add_argument("--binary", type=Path, help="Also write a raw 256-byte page")
    args = parser.parse_args()
    image = assemble()
    source = header(image)
    if args.check:
        if HEADER.read_text() != source:
            raise SystemExit("Stale mad_arm_boot.h. Run make mad-reset to regenerate it.")
        print("MAD reset page matches the ARM source (256 bytes)")
    else:
        HEADER.write_text(source)
    if args.binary:
        args.binary.write_bytes(image)
