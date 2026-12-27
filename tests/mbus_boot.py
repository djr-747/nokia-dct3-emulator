#!/usr/bin/env python3
"""Check stock MBUS startup and a read-only PTY exchange under tools/safe_run.sh."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import reduce
from operator import xor
import os
from pathlib import Path
import re
import select
import shutil
import tempfile
import time

from board_boot import SERIAL_CHIPS, curated_models, replay, require, serial_pages


BEACON = bytes.fromhex("1F FF 00 D0 00 01 01 01 31")


def check(root, model):
    # These builds clear FIQ3 at different points after unmasking the timer.
    # Observe the bytes that the firmware itself submits to the UART.
    log = replay(root, model, ["./run", model, "boot", "COSIM=1", "12000000"],
                 MBUSLOG="440")
    require(log, f"[board] id={model}-legacy ", model)
    require(log, "step=12000000 reset_count=0 ", model)
    require(log, "[mbus] >>> deliver FIQ3 ", model)
    data = bytes.fromhex("".join(re.findall(
        r"^\[mbus\] WR \[2001A\]=([0-9A-F]{2}) ", log, re.M)))
    if data != BEACON * 3:
        raise RuntimeError(f"{model} sent {len(data)} bytes, expected three D0 broadcasts")
    print(f"{model} sent three MBUS startup broadcasts", flush=True)


def read_frame(fd, deadline):
    """Read one complete handset frame, including its XOR byte."""
    data = bytearray()
    size = 6
    while len(data) < size:
        left = deadline - time.monotonic()
        if left <= 0 or not select.select([fd], [], [], left)[0]:
            raise RuntimeError(f"MBUS timed out after {len(data)} of {size} bytes")
        part = os.read(fd, size - len(data))
        if not part:
            raise RuntimeError("MBUS PTY closed during a reply")
        data.extend(part)
        if len(data) == 6 and data[3] != 0x7f:
            size = 8 + int.from_bytes(data[4:6], "big")
    if data[0] != 0x1f or reduce(xor, data):
        raise RuntimeError("invalid MBUS framing or checksum")
    return data


def turnaround(root, pool, model, *, serial=False):
    # Supply our own local PTY so even the first broadcast reaches the peer.
    # No writes to handset settings. ACK and request go in one host write.
    host, phone = os.openpty()
    try:
        # On NSE-6 v6.02 the second reply follows the 12M startup check.
        steps = "45000000" if model == "8810" else "12000000"
        options = {"I2CLOG": "1"} if serial else {}
        run = pool.submit(replay, root, f"{model}-service", ["./run", model, "boot", "COSIM=1", steps],
                          MBUSPORT=os.ttyname(phone), MBUSECHO="0", MBUSLOG="600", **options)
        deadline = time.monotonic() + 60
        for _ in range(3):
            if read_frame(host, deadline) != BEACON:
                raise RuntimeError("expected D0 at MBUS service startup")
        request = bytes.fromhex("1F 00 10 40 00 04 00 01 64 01 00 2F")
        followup = bytes.fromhex("1F 00 10 7F 02 72  1F 00 10 40 00 04 00 01 64 02 02 2E")
        for packet, seq, reply, response_seq in ((request, 0, 3, 2), (followup, 2, 2, 3)):
            if os.write(host, packet) != len(packet):
                raise RuntimeError("short MBUS PTY write")
            ack = read_frame(host, deadline)
            if ack[:5] != bytes((0x1f, 0x10, 0, 0x7f, seq)):
                raise RuntimeError(f"expected ACK {seq}, received header {ack[:6].hex()}")
            frame = read_frame(host, deadline)
            if (frame[:4] != b"\x1f\x10\x00\x40" or frame[-2] != response_seq or
                    frame[6:10] != bytes((1, 1, 0x64, reply))):
                raise RuntimeError(f"expected MBUS 64/{reply:02x} reply")
        if os.write(host, bytes.fromhex("1F 00 10 7F 03 73")) != 6:
            raise RuntimeError("short MBUS PTY acknowledgement")
        log = run.result()
        require(log, f"[board] id={model}-legacy ", model)
        require(log, f"step={steps} reset_count=0 ", model)
        if serial:
            kib, page, _ = SERIAL_CHIPS[model]
            require(log, "[mbus-bridge]   ->phone ", model)
            require(log, "[mbus-bridge] tool<-phone ", model)
            if re.search(r"\[i2c\].*\[mbus-bridge\]", log):
                raise RuntimeError("MBUS message split a serial EEPROM trace event")
            if not serial_pages(log, model, kib, page):
                raise RuntimeError("missing EEPROM page completions during MBUS startup")
        print(f"{model} acknowledged both MBUS requests and sent distinct replies", flush=True)
    except Exception as exc:
        raise RuntimeError(f"{model} service exchange failed") from exc
    finally:
        os.close(host)
        os.close(phone)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--all", action="store_true", help="check the PTY on every curated handset")
    group.add_argument("--serial", action="store_true",
                       help="check the MBUS and I2C traces together on the ten serial boards")
    args = parser.parse_args()
    root = Path(tempfile.mkdtemp(prefix="mbus.", dir=os.environ["TMPDIR"])).resolve()
    try:
        with ThreadPoolExecutor(max_workers=4) as pool:
            if args.all or args.serial:
                models = SERIAL_CHIPS if args.serial else curated_models()
                with ThreadPoolExecutor(max_workers=4) as clients:
                    list(clients.map(lambda model: turnaround(
                        root, pool, model, serial=model in SERIAL_CHIPS), models))
            else:
                list(pool.map(lambda model: check(root, model), ("2100", "3350", "3410", "5210")))
                turnaround(root, pool, "2100")
    except Exception:
        print(f"Retained evidence in {root}")
        raise
    else:
        shutil.rmtree(root)
