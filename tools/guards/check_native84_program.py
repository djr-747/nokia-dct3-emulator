#!/usr/bin/env python3
"""Match the supplied ROM4 program to the image checked for the 0x84 path.

This checks the full program, including the channel configuration writers.
It makes no claim that a particular replay reached the message builder.
"""
import hashlib
from pathlib import Path
import sys


ROM4 = Path(__file__).resolve().parents[2] / "firmware/dsp/rom4/program.be16"
ROM4_SHA256 = "4a7a9ba9b3b90c732dce8b2f36522ea49249a7b0d1ecbb4538f7fdbb9c51504f"


def verified_program(path: Path) -> bytes:
    with path.open("rb") as source:
        data = source.read(131070 + 1)
    if len(data) != 131070 or hashlib.sha256(data).hexdigest() != ROM4_SHA256:
        raise ValueError(f"{path} does not match the verified ROM4 program")
    return data


if __name__ == "__main__":
    try:
        verified_program(ROM4)
    except (OSError, ValueError) as exc:
        sys.exit(f"FAIL: {exc}")
    print("PASS ROM4 program matches the image verified for the native 0x84 path")
