#!/usr/bin/env python3
"""Check the built-in client's final MBUS frames on disposable virtual handsets.

Run under tools/safe_run.sh with an SSD TMPDIR and a current native tracer.
The trace stays in the private test directory. Never print record contents.
"""
from concurrent.futures import ThreadPoolExecutor
from functools import reduce
from operator import xor
import os
from pathlib import Path
import re
import tempfile

from board_boot import replay, require

WRITE_RESET = "with-ui-reset"
ACK = 0x7f
RESET = bytes.fromhex("00 01 65 08 00")
REPORT = bytes.fromhex("01 01 65 00")


def frames(log, direction):
    stream = bytes.fromhex("".join(re.findall(
        r"^\[idprov\]\s+" + direction + r" 0x([A-F0-9]{2})", log, re.M)))
    while stream:
        if len(stream) < 6 or stream[0] != 0x1f:
            raise RuntimeError("truncated MBUS header or out of sync")
        n = 6 if stream[3] == ACK else 8 + int.from_bytes(stream[4:6], "big")
        frame, stream = stream[:n], stream[n:]
        if len(frame) != n or reduce(xor, frame):
            raise RuntimeError("truncated MBUS frame or wrong XOR")
        yield frame


def run(root, model, mode, expected):
    name = model + "-" + mode
    log = replay(root, name, ["./run", model, "boot", "COSIM=1", "80000000"],
                 timeout=305, REPROVISION=mode, REPROVISION_AT="40000000", IDPROVLOG="1")
    require(log, "step=80000000 reset_count=0 ", name)
    require(log, f"[idprov] {expected}:", name)
    tx = list(frames(log, "->phone"))
    rx = [f for f in frames(log, "phone->") if f[1:3] == b"\x10\x00"]
    if expected == "not started":
        if tx or rx:
            raise RuntimeError(name + " unknown mode opened a session")
        print(name, "no service frames", flush=True)
        return
    if len(tx) < 3 or len(rx) < 2 or any(f[1:3] != b"\x00\x10" for f in tx):
        raise RuntimeError(name + " missing or misdirected traffic")
    if tx[-1][3] != ACK or rx[-1][3] != 0x40 or tx[-1][4] != rx[-1][-2]:
        raise RuntimeError(name + " missing final acknowledgement")
    commands = [f[6:-2] for f in tx if f[3] == 0x40]
    ui = [cmd for cmd in commands if cmd[2] == 0x65]
    if mode == "verify" and any(cmd[2] in (0xb6, 0xb8, 0xba) for cmd in commands):
        raise RuntimeError(name + " verify-only sent a write")
    if mode == WRITE_RESET and expected == "DONE":
        if (ui != [RESET] or tx[-2][6:-2] != RESET or tx[-3][3] != ACK or
                tx[-3][4] != tx[-2][-2] or rx[-2][3] != ACK or
                rx[-2][4] != tx[-2][-2] or rx[-1][6:-2] != REPORT):
            raise RuntimeError(name + " unexpected UI reset order, count or result")
        require(log, "Phone reported UI reset (65/00). Persistence unverified", name)
    elif ui or tx[-2][8] != 0x66 or rx[-1][8] != 0x66:
        raise RuntimeError(name + " expected to finish with readback only")
    outcome = "matched" if expected == "DONE" else "expected mismatch"
    print(name, outcome, "final ACK delivered, UI requests", len(ui), flush=True)


if __name__ == "__main__":
    # The stock 3395 control rejects the earlier readback. In this case
    # even an explicit request to restore UI defaults must be skipped.
    cases = [("3350", "1", "DONE"), ("3410", "1", "DONE"),
             ("3350", WRITE_RESET, "DONE"), ("3410", WRITE_RESET, "DONE"),
             ("3395", WRITE_RESET, "FAILED"), ("5210", "verify", "DONE"),
             ("3410", "verify", "FAILED"), ("3410", "typo", "not started")]
    with tempfile.TemporaryDirectory(prefix="mbus-end.", dir=os.environ["TMPDIR"]) as work:
        with ThreadPoolExecutor(max_workers=3) as pool:
            checks = [pool.submit(run, Path(work), *case) for case in cases]
            for check in checks:
                check.result()
