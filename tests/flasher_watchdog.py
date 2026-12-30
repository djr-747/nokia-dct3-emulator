#!/usr/bin/env python3
"""Exercise the offline service CPU through private loopback cables.

Use tools/safe_run.sh with TMPDIR on disk. Only synthetic NOR images are
used. With --service, also repeat identification with the unmodified BT2.
"""
import argparse
from pathlib import Path
import re
import socket
import struct
import time

from flasher_parts import BOARDS, exchange, require, virtual_phone

HZ = 13_000_000
CCONT = b"CCONT watchdog reset"
MAD = b"MAD watchdog reset"
OFF = b"CCONT power-off"


def secondary(port, *, seconds=None, mad=None, after_id=None):
    """A Thumb program loaded by the reset ROM at the serial API window."""
    # Branch over the cable marker. r0 addresses PUP, r3 the serial ports.
    code = [0xe001, 0x4443, 0x5433, 0x2002, 0x0400, 0x1c03, 0x3320]

    # Like the normal secondary, release the reset overlay at BUSC + 2.
    code.extend([0x0045, 0x2100, 0x70a9])  # r5 = r0 << 1, STRB r1, [r5, #2]

    def store(offset, byte):
        base = 3 if offset >= 32 else 0
        code.extend([0x2100 | byte, 0x7001 | ((offset & 31) << 6) | (base << 3)])

    def feed(value):
        store(port, 5 << 3)
        store(port, value)

    def branch(cond, to):
        delta = to - len(code) - 2
        require(-128 <= delta < 128, "branch out of range")
        code.append(cond | (delta & 0xff))

    if seconds is not None:
        feed(seconds)
    if mad is not None:
        store(3, mad)
    if after_id:
        # Clock out an all-zero test frame so execution can cross the
        # RESET/LOAD boundary without a service binary or an attached phone.
        for level in (0x80, 0, 0x80):
            store(0x19, level)
        status = 0x7802 | (0x19 << 6)
        data = 0x7802 | (0x1a << 6)
        code.extend([0x2100, 0x242e])   # r1 = 0, r4 = 46 bytes
        first = len(code)
        for _ in range(8):
            code.extend([status, 0x7001 | (0x19 << 6), status])
        code.extend([data, 0x3c01])     # latch byte, SUBS r4, #1
        branch(0xd100, first)          # BNE
        store(0x19, 0xc7)
        poll = len(code)
        if after_id == "feed":
            feed(1)
        code.extend([status, 0x2a00])  # CMP r2, #0
        branch(0xd000, poll)           # BEQ
        # Consume the entire 1542-byte request. No NOR access.
        code.extend([0x24c0, 0x00e4, 0x3406])
        read = len(code)
        code.extend([data, 0x3c01])
        branch(0xd100, read)
        if after_id == "transfer":
            store(3, 1)
        else:
            feed(0)
    code.append(0xe7fe)                 # B .
    body = struct.pack(f">{len(code)}H", *code)
    return struct.pack(">H", 956) + body.ljust(956, b"\0")


def reset_probe(port):
    # An ordinary boot loops forever. A watchdog boot switches the supply off.
    words = (0xe3a00802, 0xe5d02001, 0xe3520002, 0x1afffffe,  # read MAD reset cause
             0xe3a01028, 0xe5c01000 | port, 0xe3a01000, 0xe5c01000 | port, 0xeafffffe)
    return struct.pack(">9I", *words)


def run(mib, chip, service, extended, gui):
    model, _ = BOARDS[mib]
    port = 0x2a if mib == 1 else 0x2c
    request = bytearray(1542)
    request[:2] = struct.pack(">H", len(request) - 2)
    request[14:18] = b"DR33"

    with virtual_phone(mib, chip, program=reset_probe(port), gui=gui) as (tmp, number, _), \
            socket.create_connection(("127.0.0.1", number), timeout=60) as link:
        require(b"parked" in exchange(link, 1), "virtual handset should be parked")

        def rejected(expected, interval, idle=0, **kwargs):
            frame = secondary(port, **kwargs)
            if kwargs.get("after_id"):
                reply = exchange(link, 2, frame)
                require(reply[16:] == bytes(46), "incomplete test frame")
                if idle:
                    time.sleep(idle)
                error = exchange(link, 3, request, 4108, failure=True)
            else:
                error = exchange(link, 2, frame, failure=True)
            require(error == expected, (error, expected))
            events = re.findall(r"^\[flasher\] (.+?) at MCU cycle (\d+)$",
                                (tmp / "boot.log").read_text(errors="replace"), re.M)
            reason, cycle = events[-1]
            require(reason.encode() == expected, events[-1])
            if interval is not None:
                # The first load follows a 956-byte serial transfer.
                require(0 <= int(cycle) - interval * HZ < 100_000, events[-1])
            print(model, kwargs or "cold", reason, cycle, flush=True)

        rejected(CCONT, 1, seconds=1)
        rejected(MAD, 1, seconds=0x3f, mad=1)
        rejected(OFF, 0, seconds=0)
        rejected(MAD, None, seconds=0x3f, after_id="transfer")
        rejected(CCONT, 1, seconds=1, after_id="starve", idle=1.2)
        rejected(OFF, None, seconds=1, after_id="feed", idle=1.2)
        if extended:
            rejected(CCONT, 32)
            rejected(CCONT, 49, seconds=49)
        if service:
            name = "bt2-d3fp-61.bin" if mib == 1 else "bt2-d3fp.bin"
            bt2 = (service / "build/payload" / name).read_bytes()
            info = exchange(link, 2, struct.pack(">H", len(bt2)) + bt2)
            require(bytes.fromhex(chip) in info[16:], "fresh guest identification")
        require(b"parked" in exchange(link, 1), "no host RUN was sent")
        exchange(link, 4)
        for _ in range(200):
            log = (tmp / "boot.log").read_text(errors="replace")
            if "=== stopped: POWER-OFF" in log:
                break
            time.sleep(0.025)
        require("=== stopped: POWER-OFF" in log, "missing watchdog cause on RUN")
        if gui:
            require("GUI: warm reboot (watchdog)" in log, "GUI resumed the interrupted CPU")
        print("PASS", model, "SDL" if gui else "headless",
              "standalone watchdog and release through the handset reset page", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--service", type=Path)
    parser.add_argument("--gui", action="store_true", help="test the SDL service loop")
    parser.add_argument("--extended", action="store_true", help="include 32- and 49-second stalls")
    args = parser.parse_args()
    for size, part in ((1, "00898892"), (2, "00898890")):
        run(size, part, args.service, args.extended, args.gui)
