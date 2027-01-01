#!/usr/bin/env python3
"""NME-3 5.13 A contact storage across cold boots. Use tools/safe_run.sh."""
import json
import os
from pathlib import Path
import re
import select
import subprocess
import tempfile
import time
import tty

from test_6090_modem import ROOT, exchange, wait_log

OK = b"\r\nOK\r\n"


def contact(fd, index, number, kind, name, *, write=False):
    entry = f'{index},"{number}",{kind},"{name}"'
    if write:
        exchange(fd, "AT+CPBW=" + entry, OK)
    exchange(fd, f"AT+CPBR={index}", b"\r\n+CPBR: " + entry.encode("ascii") + b"\r\n" + OK)


def wait_for_sim_book(fd):
    # Registration can precede completion of the 50 EF_ADN reads on the
    # handset link. Retrying CPBS after CME 10 requires no card change.
    limit = time.monotonic() + 30
    while time.monotonic() < limit:
        request = b"AT+CPBR=?\r"
        if os.write(fd, request) != len(request):
            raise AssertionError("short phone book query")
        reply = b""
        while time.monotonic() < limit and len(reply) < 128:
            if select.select([fd], [], [], 0.2)[0]:
                reply += os.read(fd, 256)
                if reply == b"\r\n+CPBR: (1-50),20,8\r\n" + OK:
                    return
                if reply.endswith(b"+CME ERROR: 10\r\n"):
                    break
                if reply.endswith(OK) or reply.endswith(b"ERROR\r\n"):
                    raise AssertionError(f"unexpected SIM reader reply {reply!r}")
        time.sleep(0.2)
    raise AssertionError("phone did not finish loading the SIM phone book")


def inspect_book(fd, name):
    exchange(fd, "ATE0", b"ATE0\r\r\nOK\r\n")
    exchange(fd, "AT+CMEE=1", OK)
    exchange(fd, 'AT+CPBS="SM"', OK)
    wait_for_sim_book(fd)
    if name == "radio":
        contact(fd, 1, "5550202", 129, "FRONT", write=True)
    elif name == "both":
        contact(fd, 1, "5550303", 129, "CAR", write=True)
    else:
        contact(fd, 1, "5550303" if name == "handset" else "5550202", 129,
                "CAR" if name == "handset" else "FRONT")
    if name == "handset":
        contact(fd, 2, "5550234", 129, "ADG")
    exchange(fd, 'AT+CPBS="ME"', OK)
    if name == "radio":
        exchange(fd, "AT+CPBR=1,150", b"\r\n" + OK)
        contact(fd, 150, "+61412345678", 145, "LAST", write=True)
        exchange(fd, "AT+CPBW=150", OK)
        exchange(fd, "AT+CPBR=150", b"\r\n" + OK)
    contact(fd, 1, "5550101", 129, "RADIO", write=name == "radio")
    exchange(fd, "AT+CPBS?", b'\r\n+CPBS: "ME",1,150\r\n' + OK)
    print(f"{name} verified SIM and internal entries", flush=True)


def keys(sequence, start, interval):
    return "REPLAY=" + json.dumps([
        {"key": key, "step": start + i * interval, "hold": 1300000}
        for i, key in enumerate(sequence.split())
    ], separators=(",", ":"))


def boot(root, name, budget, *options):
    tmp = root / name
    tmp.mkdir()
    log = tmp / "run.log"
    args = ["tools/cap.sh", "-m", "12", str(log), "--", "./run", "6090",
            "boot", str(budget), "MODEMPTY=1", f"EE5110SAVE={tmp / 'd601.bin'}",
            f"LCDOUT={tmp / 'end.pgm'}", *options]
    env = dict(PATH=os.environ["PATH"], HOME=str(tmp), TMPDIR=str(tmp),
               GSM_LINK="0", MDILOG="1", SIM_OUT=str(tmp / "radio.sim"))
    if name != "radio":
        env["HS_SIM_OUT"] = str(tmp / "handset.sim")
    with subprocess.Popen(args, cwd=ROOT, env=env) as process:
        peer = wait_log(process, log, rb"\[modem\] peer=(\S+) 19200 8N1").group(1)
        fd = os.open(peer, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            tty.setraw(fd)
            wait_log(process, log, rb"REG-RESULT verdict=REGISTERED ")
            inspect_book(fd, name)
            if name == "handset":
                # Menu 4-2-7-1. The radio leaves service and boots on the
                # other reader. Keep the same open terminal throughout.
                start = log.stat().st_size
                wait_log(process, log, rb"\[reset\] CATCH reason=33 ")
                wait_log(process, log, rb"REG-BTS stage=COMPLETE ", offset=start)
                inspect_book(fd, "switched")
                exchange(fd, 'AT+CPBS="SM"', OK)
                exchange(fd, "AT+CPBR=2", b"\r\n" + OK)
            if process.wait(timeout=120):
                raise AssertionError(f"radio failed, see {log}")
        finally:
            os.close(fd)
    text = log.read_bytes()
    assert (tmp / "d601.bin").stat().st_size == 8192
    if name == "handset":
        assert text.count(b"REG-BTS stage=COMPLETE ") >= 2
        assert re.search(rb"REG-RESULT final .*reset_count=1 reset_reason=33 .*bts=9 handset_stable=1 ", text)
    else:
        assert re.search(rb"REG-RESULT final verdict=REGISTERED .*reset_count=0 ", text)
    return tmp


if __name__ == "__main__":
    directory = Path(tempfile.mkdtemp(prefix="6090-contacts.", dir=os.environ["TMPDIR"]))
    print(f"6090 contact traces in {directory}", flush=True)
    radio = boot(directory, "radio", 133000000, "HLE_COLD_BOOT=1")
    both = boot(directory, "both", 226000000, "COSIM=1", "HS_SIM_PROFILE=telstra",
                f"EE5110={radio / 'd601.bin'}", f"SIM_IN={radio / 'radio.sim'}",
                keys("menu menu down down menu 2 3 4 menu 5 5 5 0 2 3 4 menu",
                     405000000, 8100000))
    boot(directory, "handset", 330000000, "HLE_COLD_BOOT=1",
         f"EE5110={both / 'd601.bin'}", f"SIM_IN={both / 'radio.sim'}",
         f"HS_SIM_IN={both / 'handset.sim'}", keys("menu 4 2 7 1", 423000000, 10100000))
