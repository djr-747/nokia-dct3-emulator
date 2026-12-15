#!/usr/bin/env python3
"""Carry the 3310 v5.79 Toolkit test card through a stock 5110 v5.30 A."""

import argparse
from pathlib import Path

from test_native_saved_loci import FIRMWARE, ROOT, record_inputs, run_case
from test_sim_toolkit_handset import (
    DAN, EEPROM, first_record, navigate, read_trace, toolkit, verify_message,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolkit", type=Path, required=True,
                        help="output of tests/test_sim_toolkit_handset.py")
    parser.add_argument("--out", type=Path, required=True, help="new evidence directory")
    parser.add_argument("--binary", type=Path, default=ROOT / "build/dct3_boot_trace_gui")
    args = parser.parse_args()
    args.binary = args.binary.resolve()
    source = args.toolkit.resolve()
    out = args.out.resolve()
    original = source / "message.d3sim"
    delivery = read_trace(source / "sms.log")
    before = original.read_bytes()
    out.mkdir(parents=True)
    copy = out / "from-5110.d3sim"
    record_inputs(out, [args.binary, *FIRMWARE.values(), EEPROM, ROOT / "web/dct3.wasm",
                        ROOT / "firmware/dsp/rom4/program.be16", original])
    loci, registered = run_case(args, "5110", "cosim", "saved", out, original, copy)
    assert registered and loci == bytes.fromhex("FF FF FF FF 05 F5 20 00 01 00 00"), loci
    assert original.read_bytes() == before
    returned = copy.read_bytes()
    assert returned == before and not copy.samefile(original)
    trace = navigate(out / "back-on-3310", ["--simload", copy],
                     "menu up up menu down down menu 1 menu wait@45 menu".split())
    verify_message(delivery, trace)
    assert any(record.startswith(DAN) for record in first_record(trace, 30))
    menu = toolkit(trace)
    assert [ins for ins, _ in menu] == [0x25, 0x23, 0x21], menu
    assert b"Optus" in menu[0][1] and b"Dan" in menu[-1][1], menu
    assert copy.read_bytes() == returned and original.read_bytes() == before
    print("PASS 3310 WASM -> 5110 native -> 3310 WASM, Optus attach, contact, SMS and Toolkit")


if __name__ == "__main__":
    main()
