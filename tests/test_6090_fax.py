"""Fax a known Group 3 page to the local receiver through the 6090 X80 port.

Run with python3 -B under tools/safe_run.sh after make 6090-trace.
"""

import argparse
from itertools import groupby
import os
from pathlib import Path
import re
import subprocess
import tempfile
import tty

from test_6090_modem import ROOT, exchange, wait_log


# 64 pels per cell, 27 cells per line. Use the handful of T.4 codes
# needed for this pattern independently of the receiver's decoder.
DIGITS = [
    "01110 01110 01110 01110",
    "10000 10001 10001 10001",
    "10000 10001 10001 10001",
    "11110 10001 01111 10001",
    "10001 10001 00001 10001",
    "10001 10001 00001 10001",
    "01110 01110 01110 01110",
]
MAKEUP = {1: ("11011", "0000001111"), 2: ("10010", "000011001000"),
          3: ("010111", "000011001001"), 4: ("0110111", "000001011011"),
          5: ("00110110", "000000110011"), 27: ("010011011", "0000001100101")}
EOL = "000000000001"
OK = b"\r\nOK\r\n"


def page(height=8, damaged=False):
    lines = ["0" * 27] + ["00" + s.replace(" ", "0") + "00" for s in DIGITS] + ["0" * 27]
    packed = f"P4\n1728 {len(lines) * height}\n".encode()
    bits = ""
    # Repeat the motif down a long page, keeping its cells close to
    # square at 8 pels/mm horizontally and 3.85 lines/mm vertically.
    rows = []
    while height > 0:
        rows.extend((row, min(32, height)) for row in lines)
        height -= 32
    for row, count in rows:
        packed += b"".join(bytes([255 * int(pixel)]) * 8 for pixel in row) * count
        code = EOL
        for pixel, group in groupby(row):
            code += MAKEUP[len(list(group))][int(pixel)]
            code += ("00110101", "0000110111")[int(pixel)]
        bits += code * count
    if damaged:
        bits = EOL + "000111" + bits  # A one-pixel row before the valid page.
    bits += EOL * 6
    bits += "0" * (-len(bits) % 8)
    wire = bytes(int(bits[i:i+8][::-1], 2) for i in range(0, len(bits), 8))
    return wire.replace(b"\x10", b"\x10\x10"), packed


def send_class_one(fd, wire):
    connect = b"\r\nCONNECT\r\n"
    end = b"\x10\x03"

    def receive(command, frame):
        # HDLC receive includes the two octets of frame check sequence.
        exchange(fd, command, connect + bytes.fromhex(frame) + end + OK, 45)

    def transmit(command, data):
        exchange(fd, command, connect, 45)
        exchange(fd, data + end, OK, 180)

    receive("ATD12345", "ff 13 80 00 0e 70 d0 67")  # DIS
    transmit("AT+FTH=3", bytes.fromhex("ff 13 83 00 06 70"))  # DCS
    transmit("AT+FTM=96", bytes(1800))  # 1.5 seconds of training check
    receive("AT+FRH=3", "ff 13 84 ea 7d")  # CFR
    transmit("AT+FTM=96", wire)
    transmit("AT+FTH=3", bytes.fromhex("ff 13 2f"))  # EOP
    receive("AT+FRH=3", "ff 13 8c a2 f1")  # MCF
    transmit("AT+FTH=3", bytes.fromhex("ff 13 fb"))  # DCN
    exchange(fd, "ATH", OK)


def send_page(fd, klass, wire, rejected):
    exchange(fd, "ATE0", b"ATE0\r" + OK)
    exchange(fd, f"AT+FCLASS={klass}", OK)
    if klass == "1":
        send_class_one(fd, wire)
    elif klass == "2":
        exchange(fd, "ATD12345", b"\r\n+FCON\r\n\r\n+FDIS:0,3,0,0,0,0,0,0\r\n" + OK, 45)
        exchange(fd, "AT+FDT", b"\r\n+FDCS:0,3,0,0,0,0,0,0\r\n\r\nCONNECT\r\n\x11", 45)
        exchange(fd, wire + b"\x10\x03", OK, 180)
        result = b"\r\n+FPTS:2\r\n" if rejected else b"\r\n+FPTS:1\r\n\r\n+FHNG:0\r\n"
        exchange(fd, "AT+FET=2", result + OK, 45)
    else:
        exchange(fd, "ATD12345", b"\r\n+FCO\r\n" + OK, 45)
        exchange(fd, "AT+FDT", b"\r\nCONNECT\r\n", 45)
        exchange(fd, wire + b"\x10.", b"\r\n+FHS:00\r\n" + OK, 180)
    if not rejected:
        exchange(fd, "AT+CEER", b"\r\n+CEER: Normal\r\n" + OK)


def check(directory, backend, klass, height=8, damaged=False, occupied=False):
    mode = "COSIM=1" if backend == "c54x" else "HLE_COLD_BOOT=1"
    suffix = "-bad" if damaged else "-exists" if occupied else ""
    tmp = directory / (backend + "-" + klass + suffix)
    tmp.mkdir()
    log = tmp / "run.log"
    image = tmp / "page.pbm"
    if occupied:
        image.write_bytes(b"keep this file")
    wire, expected = page(height, damaged)
    steps = 231000000 if backend == "c54x" else 198000000
    if height > 32:
        steps += 146000000
    args = ["tools/cap.sh", "-m", "12", log, "--", "./run", "6090", "boot",
            str(steps), mode, "MODEMPTY=1",
            "GSM_LIVE_PEER=1", f"GSM_FAX_OUT={image}", f"EE5110SAVE={tmp / 'd601.bin'}"]
    env = dict(PATH=os.environ["PATH"], HOME=str(tmp), TMPDIR=str(tmp), GSM_LINK="0",
               MDILOG="1", SIM_OUT=str(tmp / "radio.sim"))
    with subprocess.Popen(args, cwd=ROOT, env=env) as process:
        peer = wait_log(process, log, rb"\[modem\] peer=(\S+) 19200 8N1").group(1)
        fd = os.open(peer, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(fd)
            wait_log(process, log, rb"REG-RESULT verdict=REGISTERED ")
            send_page(fd, klass, wire, damaged or occupied)
            assert process.wait(timeout=120) == 0
        finally:
            os.close(fd)
    trace = log.read_bytes()
    assert b"0407A3B881201563805E04" in trace
    assert re.search(rb"REG-RESULT final verdict=REGISTERED .*reset_count=0 ", trace)
    training = re.search(rb"\[fax\] training=(\d+) errors=0", trace)
    assert training and 203 <= int(training.group(1)) <= 247
    signals = re.findall(rb"\[fax\] (?:send|receive) fcf=(..)", trace)
    assert signals[:4] == [b"80", b"83", b"84", b"2F"], signals
    if damaged or occupied:
        assert signals[4] == b"4C" and b"8C" not in signals
        if occupied:
            assert image.read_bytes() == b"keep this file"
        else:
            assert not image.exists()
    else:
        assert signals[4:] == [b"8C", b"FB"] and image.read_bytes() == expected
    outcome = "existing file preserved" if occupied else "invalid line rejected"
    print(tmp.name, outcome if damaged or occupied else f"all {height * 9} rows matched", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["c54x", "event", "both"], default="both")
    parser.add_argument("--a4", action="store_true", help="send 1,143 lines at standard resolution")
    opts = parser.parse_args()
    root = Path(tempfile.mkdtemp(prefix="6090-fax.", dir=os.environ["TMPDIR"])).resolve()
    print(root, flush=True)
    for backend in ("c54x", "event") if opts.backend == "both" else (opts.backend,):
        for klass in ("1", "2", "2.0"):
            check(root, backend, klass, 127 if opts.a4 else 8)
        check(root, backend, "2", 1, damaged=True)
        if opts.a4:
            check(root, backend, "2", 1, occupied=True)
