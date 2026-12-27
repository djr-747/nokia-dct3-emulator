#!/usr/bin/env python3
"""NPM-5 v3.50 A, R061. Requires local firmware and the native C54x build.

tools/safe_run.sh --kind run -- env TMPDIR="$PWD/tmp" python3 tests/npm5_reload.py
Add --web-build web/hle to change Keypad tones in the HLE browser first.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import tempfile

from board_boot import ROOT, TRACE, replay, require, require_single_cell_scan

BASE = ROOT / "firmware/5510/NPM-5"
FW = BASE / "v3.50/Nokia 5510 NPM-5 v3.50 A.fls"
MU4 = BASE / "dsp/mu4/R061"
PART = 0x350000
SIZE = 0x400000
STEPS = 104_000_000


def check(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def native(root, name, image, settings=None, raw=False, initial=False):
    work = root / name
    steps = 20 if initial else STEPS
    path = work / "chip.ram"
    opts = dict(BOARD="5510-legacy", DSP54_COSIM="1", RAMDUMP=str(path),
                RAMDUMPAT=str(1 if initial else steps - 1))
    if settings is not None:
        # Keep the original pin values on all raw and partition replays.
        opts.update(ROM6_IDENTITY="0", DSP54_COBBA_REG5="0x551", DSP54_COBBA_REG6="0x42")
    if raw:
        full = root / (name + ".fls")
        full.write_bytes(image[:PART] + settings.read_bytes())
        cmd = [TRACE, str(full), str(steps)]
        opts.update(FUBU="1", MU4_DIR=str(MU4))
    else:
        cmd = ["./run", "5510", "boot", str(steps)]
        opts["EEPROM"] = str(settings) if settings else ""
    log = replay(root, name, cmd, timeout=420, **opts)
    require(log, "[board] id=5510-legacy type=NPM-5", name)
    if not initial:
        require(log, f"REG-RESULT final verdict=REGISTERED step={steps} reset_count=0 ", name)
        require(log, "bts=9 handset_stable=1 ", name)
        require(log, " U301->U101 ", name)
        require_single_cell_scan(log, name)
        check("verdict=LOST_SERVICE" not in log, f"{name} dropped service")
        print(name, "registered with MU4, zero resets", flush=True)
    with path.open("rb") as fp:
        fp.seek(0x200000)
        flash = fp.read(SIZE)
    path.unlink()
    check(len(flash) == SIZE and flash[:PART] == image[:PART], f"{name} MCU or PPM changed")
    if initial:
        check(flash[PART:] == settings.read_bytes(), f"{name} changed storage before execution")
    else:
        check(flash[PART:PART + 65536] != b"\xff" * 65536, f"{name} missing PMM")
    return flash[PART:]


def browser(root, web, settings):
    keys = ["menu", "down", "down", "down", "down"] * 2 + ["menu"]
    for n in range(3):
        name = f"web-{n}"
        work = root / name
        cmd = ["node", "tools/nav.mjs", str(FW), "--model", "5510", "--out", str(work),
               "--simsave", str(work / "sim.swiccfs"), "--web-build", str(web),
               "--radio", "--sim", "1", "--mu4", str(MU4), "--eeprom", str(settings),
               "--eeprom-initial", str(work / "start.bin"), "--eeprom-out", str(work / "end.bin"),
               "--settle", "1460", "--per", "66", "--idle", "340", "--", *keys]
        if n == 0:
            cmd.extend(["down", "menu"])  # Level 3 -> Off
        log = replay(root, name, cmd, timeout=240)
        check((work / "start.bin").read_bytes() == settings.read_bytes(), f"{name} changed input")
        radio = [json.loads(s) for s in re.findall(r"^RADIO (.+)$", log, re.M)]
        nv = [json.loads(s) for s in re.findall(r"^NAV-EEPROM (.+)$", log, re.M)]
        check(radio and radio[-1]["registered"] == 1, f"{name} no service")
        check(nv and nv[-1]["phase"] == "final" and nv[-1]["resets"] == 0, f"{name} reset")
        # Firmware's active selection, independent of write count and journal offsets.
        expected = ("430aa109e29cfb97866732e706317791192adbe48d2dde07e2162dffc1108d18" if not n
                    else "e52c1af1d2dc1bac3fecc763aa9a3fd366f4b6b31ce2cfef9d5c992e40d09ff0")
        check(digest(work / "11_menu.pgm") == expected, f"{name} wrong Keypad tones selection")
        settings = work / "end.bin"
        check(settings.stat().st_size == SIZE - PART, f"{name} incomplete save")
        print(name, "registered, changed Level 3 to Off" if not n else "registered, retained Off", flush=True)
    return settings


def run(root, args):
    image = FW.read_bytes()
    check(digest(FW) == "573969349c5b24453f53c0e350d2872743969aef65a43c8edfa9fb195771ccbb",
          "Expected the verified NPM-5 v3.50 A image")
    settings = args.settings
    if not settings:
        settings = root / "initial.bin"
        settings.write_bytes(native(root, "new", image))
    check(settings.stat().st_size == SIZE - PART, "Expected a complete B0000h-byte partition")
    if args.web_build:
        settings = browser(root, args.web_build.resolve(), settings)
    with ThreadPoolExecutor(max_workers=2) as pool:
        for n in range(2):
            for raw in (False, True):
                native(root, f"start-{n}-{raw}", image, settings, raw, initial=True)
            part, full = pool.map(lambda raw: native(root, f"cold-{n}-{raw}", image, settings, raw),
                                  (False, True))
            check(full == part, f"cycle {n + 1} full and partition saves differ")
            settings = root / f"cycle-{n + 1}.bin"
            settings.write_bytes(full)
            print(f"Cycle {n + 1} identical initial and final flash", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--web-build", type=Path)
    parser.add_argument("--settings", type=Path, help="existing test partition for the same board")
    options = parser.parse_args()
    if options.settings:
        options.settings = options.settings.resolve()
    out = Path(tempfile.mkdtemp(prefix="npm5.", dir=os.environ["TMPDIR"])).resolve()
    try:
        run(out, options)
    except Exception:
        print(f"Retained evidence in {out}")
        raise
    else:
        shutil.rmtree(out)
