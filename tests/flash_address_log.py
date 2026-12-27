#!/usr/bin/env python3
"""Check FLASHLOG against device counters on 2 MiB and 4 MiB boards.

Run under tools/safe_run.sh with an SSD TMPDIR and build/dct3_boot_trace.
The temporary write traces can contain private settings. Retain counts only.
"""
import os
from pathlib import Path
import re
import tempfile

from board_boot import ROOT, TRACE, replay

CASES = (
    ("2100", "NAM-2/v5.84/Nokia 2100 NAM-2 v5.84 A (registered EEPROM).fls",
     "NAM-2/nvram/factory-default.bin", 0x400000, 25000),
    ("3410", "NHM-2/v5.46/Nokia 3410 NHM-2 v5.46 (assembled).fls",
     "NHM-2/nvram/3410 virgin eeprom 00570000.fls", 0x600000, 240000),
    ("3395", "NPB-1BB/v4.03/Nokia 3395 NPB-1BB v4.03 A.fls",
     "NPB-1BB/nvram/factory-default.bin", 0x600000, 191),
)
WRITE = re.compile(r"\[flash\] WR[bhw] \[([0-9A-F]+)\]=[0-9A-F]+ (\S+) +pc=\S+ \(#(\d+)\)")


def check(root, model, image, settings, end, cap):
    base = ROOT / "firmware" / model
    first = end - (base / settings).stat().st_size
    log = replay(root, model, [TRACE, str(base / image), "21500000"],
                 DSP54_COSIM="1", ROM6_IDENTITY="0", FLASHLOG=str(cap),
                 EEPROM=str(base / settings), BOARD=model + "-legacy")
    observed = re.search(r"FLASH: (\d+) programs \((\d+) in EEPROM partition\)", log)
    if not observed:
        raise RuntimeError(f"{model} missing NOR statistics")
    count = programs = 0
    for match in WRITE.finditer(log):
        addr = int(match[1], 16)
        if not 0x200000 <= addr < end or int(match[3]) != count:
            raise RuntimeError(f"{model} out-of-window or misnumbered write")
        count += 1
        if match[2] == "PROGDATA":
            if addr < first:
                raise RuntimeError(f"{model} programmed outside its settings partition")
            programs += 1
    if not programs or count > cap:
        raise RuntimeError(f"{model} missing settings writes or exceeded the trace cap")
    total, settings_total = map(int, observed.groups())
    if model == "3395":
        if count != cap or programs >= settings_total:
            raise RuntimeError(f"{model} expected an intentionally capped trace")
    elif count == cap or programs != settings_total or programs != total:
        raise RuntimeError(f"{model} trace recorded {programs} of {settings_total} settings writes")
    print(f"{model} {count} commands and data, {programs} settings programs", flush=True)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="nor-window.", dir=os.environ["TMPDIR"]) as work:
        for case in CASES:
            check(Path(work), *case)
