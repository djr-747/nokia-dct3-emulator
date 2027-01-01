#!/usr/bin/env python3
"""Boot NME-3 5.13 A and talk to its X80 port. Run under tools/safe_run.sh."""
import argparse
import os
from pathlib import Path
import re
import select
import subprocess
import tempfile
import time
import tty

ROOT = Path(__file__).resolve().parents[1]


def wait_log(process, log, pattern, offset=0):
    limit = time.monotonic() + 120
    tail = b""
    while process.poll() is None and time.monotonic() < limit:
        if log.exists():
            with log.open("rb") as stream:
                stream.seek(offset)
                tail += stream.read(65536)
                offset = stream.tell()
            if match := re.search(pattern, tail):
                return match
            tail = tail[-256:]
        time.sleep(0.03)
    raise AssertionError(f"{pattern!r} not seen in {log}")


def exchange(fd, command, expected, timeout=15):
    request = command if isinstance(command, bytes) else command.encode("ascii") + b"\r"
    label = f"{request[:12]!r} ({len(request)} bytes)" if len(request) > 64 else repr(command)
    limit = time.monotonic() + timeout
    # A full fax page exceeds the nonblocking PTY buffer. CTS may hold
    # the rest of the data at the terminal for several seconds.
    pending = memoryview(request)
    while pending and time.monotonic() < limit:
        if select.select([], [fd], [], 0.2)[1]:
            pending = pending[os.write(fd, pending):]
    if pending:
        raise AssertionError(f"{len(pending)} bytes left sending {label}")
    reply = b""
    while len(reply) < len(expected) and time.monotonic() < limit:
        if select.select([fd], [], [], 0.2)[0]:
            block = os.read(fd, 512)
            reply += block
            if not block or not expected.startswith(reply):
                break
    if reply != expected:
        raise AssertionError(f"{label} returned {reply!r}, expected {expected!r}")


def data_call(process, log, fd, mode, transparent):
    from nme3_data_call import negotiate_and_fetch

    exchange(fd, "ATE0", b"ATE0\r\r\nOK\r\n")
    if transparent:
        selection = "7" if mode == "c54x" else "71"
        exchange(fd, f"AT+CBST={selection},0,0", b"\r\nOK\r\n")
    elif mode == "event":
        exchange(fd, "AT+CBST=71,0,1", b"\r\nOK\r\n")
    exchange(fd, "ATD12345", b"\r\nCARRIER\r\n\r\nCONNECT 9600\r\n", timeout=45)
    if transparent:
        bearer = b"A2B88121156386" if mode == "c54x" else b"A1B88921156380"
        wait_log(process, log, rb"m2d snd op=1B .*0407" + bearer + b"5E04")
        wait_log(process, log, rb"d2m rcv op=80 .*0407" + bearer)
    negotiate_and_fetch(fd)
    # Leave at least 1.5 seconds of modem silence before the escape,
    # measured in 20 ms data indications at the phone's clock rate.
    with log.open("rb") as stream:
        stream.seek(0, os.SEEK_END)
        limit = time.monotonic() + 30
        seen = 0
        while seen < 75 and process.poll() is None and time.monotonic() < limit:
            for line in stream.readlines(65536):
                seen += b"d2m rcv op=9C len=32 " in line
            time.sleep(0.02)
        assert seen >= 75, f"data indications stopped, see {log}"
    exchange(fd, b"+++", b"\r\nOK\r\n")
    exchange(fd, "ATH", b"\r\nOK\r\n")
    exchange(fd, "AT+CEER", b"\r\n+CEER: Normal\r\n\r\nOK\r\n")
    link = "transparent" if transparent else "RLP"
    print(f"{mode} {link} passed CONNECT 9600, PPP, IP, WSP GET, escape and hangup.")


def check(directory, mode, options, data, transparent=False):
    data = data or transparent
    tmp = directory / mode
    tmp.mkdir()
    log = tmp / "run.log"
    if data:
        options = [*options, "GSM_LIVE_PEER=1"]
    args = ["tools/cap.sh", "-m", "12", str(log), "--", "./run", "6090",
            "boot", "195000000" if data else "137000000", "MODEMPTY=1",
            f"EE5110SAVE={tmp / 'd601.bin'}", *options]
    env = dict(PATH=os.environ["PATH"], HOME=str(tmp), TMPDIR=str(tmp), GSM_LINK="0",
               MDILOG="1", SIM_OUT=str(tmp / "radio.sim"))
    with subprocess.Popen(args, cwd=ROOT, env=env) as process:
        peer = wait_log(process, log, rb"\[modem\] peer=(\S+) 19200 8N1").group(1)
        fd = os.open(peer, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(fd)
            wait_log(process, log, rb"REG-RESULT verdict=REGISTERED ")
            exchange(fd, "AT", b"AT\r\r\nOK\r\n")
            exchange(fd, "AT+CGMM",
                     b"AT+CGMM\r\r\nNokia 6090 - GSM900 Fixed Mobile Phone\r\n\r\nOK\r\n")
            exchange(fd, "AT+CGMR", b"AT+CGMR\r\r\nSW5.13\r\n\r\nOK\r\n")
            exchange(fd, "AT+CREG?", b"AT+CREG?\r\r\n+CREG: 0,1\r\n\r\nOK\r\n")
            exchange(fd, "AT+CMGF=?", b"AT+CMGF=?\r\r\n+CMGF: (0,1)\r\n\r\nOK\r\n")
            exchange(fd, "AT+FCLASS=?", b"AT+FCLASS=?\r\r\n0,1,2,2.0\r\n\r\nOK\r\n")
            # Echo and verbose result codes are ARM firmware preferences.
            exchange(fd, "ATE0", b"ATE0\r\r\nOK\r\n")
            exchange(fd, "AT", b"\r\nOK\r\n")
            exchange(fd, "ATV0", b"0\r")
            exchange(fd, "AT", b"0\r")
            exchange(fd, "ATZ", b"\r\nOK\r\n")
            exchange(fd, "AT", b"AT\r\r\nOK\r\n")
            if data:
                data_call(process, log, fd, mode, transparent)
            if process.wait(timeout=100):
                raise AssertionError(f"radio failed, see {log}")
        finally:
            os.close(fd)
    assert (tmp / "d601.bin").stat().st_size == 8192
    assert re.search(rb"REG-RESULT final verdict=REGISTERED .*reset_count=0 ", log.read_bytes())
    print(f"{mode} passed X80 identification, registration, echo, result codes and profile reload.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    calls = parser.add_mutually_exclusive_group()
    calls.add_argument("--data", action="store_true", help="also dial the PPP peer over RLP")
    calls.add_argument("--transparent", action="store_true", help="dial PPP over transparent data")
    args = parser.parse_args()
    output = Path(tempfile.mkdtemp(prefix="6090-modem.", dir=os.environ["TMPDIR"]))
    print(f"6090 serial traces in {output}", flush=True)
    check(output, "c54x", ["COSIM=1", "HS_SIM_PROFILE=telstra",
                           f"HS_SIM_OUT={output / 'c54x/handset.sim'}"], args.data, args.transparent)
    check(output, "event", ["HLE_COLD_BOOT=1"], args.data, args.transparent)
