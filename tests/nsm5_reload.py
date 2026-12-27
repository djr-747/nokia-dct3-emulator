#!/usr/bin/env python3
"""Compare NSM-5 v5.40 A cold boots and complete CPU-order reloads.

Run under tools/safe_run.sh with TMPDIR on SSD. Without arguments the
test boots both local settings sources on each receiver and replays the
resulting saves. --settings accepts existing 5210 test saves from the
same virtual handset (full flash or the 80000h-byte partition).
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import os
from pathlib import Path
import re
import shutil
import tempfile

from board_boot import ROOT, TRACE, replay, require, require_single_cell_scan

BASE = ROOT / "firmware/5210/NSM-5"
FW = BASE / "v5.40/Nokia 5210 NSM-5 v5.40 A (EEPROM).fls"
FACTORY = BASE / "nvram/factory-default.bin"
PART = 0x380000
SIZE = 0x400000
STEPS = 80_000_000
BOARDS = {
    "5210-legacy": ("00898896", "linear"),
    "5210-r6-intel": ("008988C4", "direct"),
}


def check(ok, why):
    if not ok:
        raise RuntimeError(why)


def read_settings(path, program):
    data = path.read_bytes()
    if len(data) == SIZE:
        check(data[:PART] == program, f"{path} has a different MCU or PPM")
        data = data[PART:]
    check(len(data) == SIZE - PART, f"{path} is not a complete settings partition")
    return data


def run(root, program, board, label, settings, form, *, initial=False, budget=STEPS):
    name = f"{board}-{label}-{form}" + ("-start" if initial else "")
    dump = root / name / "end.ram"
    steps = 20 if initial else budget
    opts = dict(BOARD=board, DSP54_COSIM="1", RAMDUMP=str(dump),
                RAMDUMPAT=str(1 if initial else steps - 1))
    if form != "new":
        opts.update(ROM6_IDENTITY="0", DSP54_COBBA_REG5="0x521", DSP54_COBBA_REG6="0x42")
    source = FW
    if form == "raw":
        source = root / (name + ".fls")
        source.write_bytes(program + settings)
        opts["FUBU"] = "1"
    else:
        part = root / (name + ".bin")
        part.write_bytes(settings)
        opts["EEPROM"] = str(part)
    log = replay(root, name, [TRACE, str(source), str(steps)],
                 timeout=2400 if steps > STEPS else 480, **opts)
    require(log, f"[board] id={board} type=NSM-5 ", name)
    chip, wiring = BOARDS[board]
    require(log, f"[nor] id={chip} revision=service capacity={SIZE} a21={wiring}", name)
    with dump.open("rb") as f:
        f.seek(0x200000)
        flash = f.read(SIZE)
    dump.unlink()
    check(len(flash) == SIZE and flash[:PART] == program, f"{name} MCU or PPM changed")
    if initial:
        check(flash[PART:] == settings, f"{name} changed settings during load")
        return
    require(log, f"REG-RESULT final verdict=REGISTERED step={steps} reset_count=0 ", name)
    require(log, "bts=9 handset_stable=1 ", name)
    check("verdict=LOST_SERVICE" not in log, f"{name} lost service")
    if board == "5210-r6-intel":
        require_single_cell_scan(log, name)
    first = re.search(r"^REG-RESULT verdict=REGISTERED step=(\d+)", log, re.M)
    check(first, f"{name} missing registration event")
    return flash[PART:], int(first[1]), (root / name / "lcd.pgm").read_bytes()


def reload(root, program, board, label, settings, form, budget):
    run(root, program, board, label, settings, form, initial=True)
    return run(root, program, board, label, settings, form, budget=budget)


def main(args, root):
    image = FW.read_bytes()
    check(hashlib.sha256(image).hexdigest() ==
          "ebfcb4c5e4b09c080a1403b6b36e779215148665ede443e83686690962ca0568",
          "Expected the verified NSM-5 v5.40 A image")
    program = image[:PART]
    items = [(f"save-{i}", path) for i, path in enumerate(args.settings)] if args.settings else [
        ("factory", FACTORY), ("embedded", FW)]
    boards = dict.fromkeys(args.board or BOARDS)
    with ThreadPoolExecutor(max_workers=4) as pool:
        sources = {(b, label): read_settings(path, program)
                   for b in boards for label, path in items}
        if not args.settings:
            new = {key: pool.submit(run, root, program, *key, data, "new")
                   for key, data in sources.items()}
            sources = {key: job.result()[0] for key, job in new.items()}

        pairs = {}
        for (board, label), data in sources.items():
            # With zero input on vacant channels this particular first-boot
            # save scans every band before trying the serving cell again.
            # Keep the short bound for all service fixtures and A1 starts.
            budget = 2_000_000_000 if (board, label) == ("5210-legacy", "embedded") else STEPS
            pairs[board, label] = [
                pool.submit(reload, root, program, board, label, data, form, budget)
                for form in ("part", "raw")]
        for (board, label), pair in pairs.items():
            part, raw = (job.result() for job in pair)
            check(raw == part, f"{board} {label} final bytes, registration step or display differ")
            print(board, label, f"registered at {raw[1]}, matching reloads and zero resets", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", action="append", choices=BOARDS)
    parser.add_argument("--settings", type=Path, nargs="+")
    options = parser.parse_args()
    out = Path(tempfile.mkdtemp(prefix="nsm5.", dir=os.environ["TMPDIR"])).resolve()
    try:
        main(options, out)
    except Exception:
        print(f"Retained evidence in {out}")
        raise
    else:
        shutil.rmtree(out)
