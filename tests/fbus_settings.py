#!/usr/bin/env python3
"""FBUS UI reset order on two disposable handsets. Never opens an external serial port.

From the emulator checkout, build dct3_boot_trace and use tools/safe_run.sh
with an SSD TMPDIR. Requires the two stock reference images. This is an
application response check. Assess persistence on a separate cold boot.
"""
from concurrent.futures import ThreadPoolExecutor
import io
import os
from pathlib import Path
import re
import sys
import tempfile
import time

from board_boot import ROOT, TRACE, replay

sys.path.insert(0, str(ROOT / "tools"))
from fbus_identify import ACK, Client, DISABLE, ENABLE, VERSION, Wire, check, serial_setup

RESET = (0x40, bytes.fromhex("00 01 65 08 00"))
STOCK = {
    "3410": ("NHM-2", "5.46", "Nokia 3410 NHM-2 v5.46 (assembled).fls",
             "3410 virgin eeprom 00570000.fls"),
    "3395": ("NPB-1BB", "4.03", "Nokia 3395 NPB-1BB v4.03 A.fls",
             "factory-default.bin"),
}


def exchange(client, command, limit, expected=0x40):
    first, seq = client.send_request(command)
    acked = False
    end = time.monotonic() + limit
    while True:
        f = client.next_frame(end)
        if f.kind == ACK:
            check(f.first_ns >= first and f.body == bytes((command[0], seq & 7)),
                  "mismatched acknowledgement")
            acked = True
        elif f.kind == expected:
            check(acked and f.body[-2] == 1, "unacknowledged or fragmented response")
            return f.body[:-2]


def run_one(root, pool, case):
    model, enabled = case
    code, version, filename, nvram = STOCK[model]
    dirname = ROOT / "firmware" / model / code
    name = model + ("-enabled" if enabled else "-disabled")
    master, slave = os.openpty()
    try:
        serial_setup(master)
        serial_setup(slave)
        job = pool.submit(replay, root, name, [TRACE, str(dirname / ("v" + version) / filename),
                          "113000000"], timeout=240, DSP54_COSIM="1",
                          ROM6_IDENTITY="0", BOARD=model + "-legacy",
                          FBUSPORT=os.ttyname(slave), EEPROM=str(dirname / "nvram" / nvram))
        # Keep the short wire log in memory. Only reply codes and counts are reported.
        client = Client(Wire(master, io.StringIO()))
        client.startup(35)
        # The link starts up before the application task can process D1.
        # Retry only this read. Send each settings request exactly once.
        end = time.monotonic() + 30
        while True:
            try:
                product = exchange(client, VERSION, 1.5, 0xd2)
                break
            except TimeoutError:
                if time.monotonic() > end or job.done():
                    raise
        check(code.encode("ascii") in product and version.encode("ascii") in product,
              "unexpected MCU identification")
        check(exchange(client, ENABLE, 8).startswith(bytes.fromhex("01 01 64 03")), "enable failed")
        if not enabled:
            check(exchange(client, DISABLE, 8).startswith(bytes.fromhex("01 01 64 03")), "disable failed")
        result = exchange(client, RESET, 45)
        print(name, "reply", result[:4].hex(" "), flush=True)
        log = job.result()
        stats = re.search(r"FLASH: (\d+) programs", log)
        check(stats is not None and "step=113000000 reset_count=0 " in log,
              "missing NOR statistics or unexpected restart")
        print(name, stats[1], "programs, no restart", flush=True)
        check(result == bytes.fromhex("01 01 65 00" if enabled else "01 01 FF 65"),
              "unexpected reset reply on " + name)
        return int(stats[1])
    except Exception as exc:
        raise RuntimeError(f"{name} {type(exc).__name__} {exc}") from exc
    finally:
        os.close(master)
        os.close(slave)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="ui-fbus.", dir=os.environ["TMPDIR"]) as temp:
        with ThreadPoolExecutor(max_workers=4) as pool, ThreadPoolExecutor(max_workers=4) as peers:
            runs = {(model, enabled): peers.submit(run_one, Path(temp), pool, (model, enabled))
                    for model in STOCK for enabled in (True, False)}
            for model in STOCK:
                check(runs[model, True].result() > runs[model, False].result(),
                      "no extra settings writes on " + model)
