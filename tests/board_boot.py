#!/usr/bin/env python3
"""Stock native board checks, run separately from firmware-free unit tests.

tools/safe_run.sh --kind run -- env TMPDIR="$PWD/tmp" python3 tests/board_boot.py
Use --register for three NSM-3 v5.31 A registration replays.
Use --mad for the two reported MAD2 boards and the 3210 GD7 processor changes.
Use --serial to boot and cold-reload the eleven external EEPROM products.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
from pathlib import Path
import os
import re
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
EARLY = "firmware/8210/NSM-3/v5.21/Nokia 8210 NSM-3 v5.21 A.fls"
LATE = "firmware/8210/NSM-3/v5.31/Nokia 8210 NSM-3 v5.31 A (EEPROM).fls"
NSE8 = "firmware/3210/NSE-8/v6.00/Nokia 3210 NSE-8 v6.00 A.fls"
TRACE = "./build/dct3_boot_trace"


def replay(root, name, command, expected=0, *, timeout=120, **options):
    work = root / name
    work.mkdir()
    log = work / "boot.log"
    env = dict(PATH=os.environ["PATH"], HOME=os.environ["HOME"], LC_ALL="C",
               TMPDIR=str(work), LCDOUT=str(work / "lcd.pgm"), GSM_LINK="0", MDILOG="1",
               SIM_OUT=str(work / "sim.swiccfs"), EE5110SAVE=str(work / "serial.bin"))
    env.update(options)
    result = subprocess.run(["tools/cap.sh", "-m", "32", str(log), "--", *command],
                            cwd=ROOT, env=env, timeout=timeout)
    if result.returncode != expected:
        raise RuntimeError(f"{name} returned {result.returncode}, expected {expected}. See {log}")
    return log.read_text(errors="replace")


def require(log, text, name):
    if text not in log:
        raise RuntimeError(f"{name} missing {text!r}")


def require_single_cell_scan(log, name):
    """Ignore the stored network probe. Check the first list after the RF power scan."""
    ranked = False
    for line in log.splitlines():
        if line.startswith("[mdi] cosim d2m rcv op=8B len=162 "):
            ranked = True
        elif ranked and line.startswith("[mdi] cosim m2d snd op=56 "):
            payload = re.search(r"\bdata=([0-9A-Fa-f]+)\b", line)
            if " len=160 " not in line or not payload or payload[1].upper() != "0001" + "FFFF" * 79:
                raise RuntimeError(f"{name} ranked list must contain only ARFCN 1")
            return
    raise RuntimeError(f"{name} missing power scan or ranked channel list")


def mad_boards(root):
    # Cross the transition from a single upload to dual ROM4/ROM6.
    # A rejected combination must stop before the first instruction.
    for version in ("5.01", "5.26", "5.36"):
        fw = f"firmware/3210/NSE-8/v{version}/Nokia 3210 NSE-8 v{version} A.fls"
        for board, mask in (("3210-b103", 4), ("3210-b104", 4), ("3210-b105", 6)):
            name = f"{board}-v{version}"
            compatible = mask == 4 or version == "5.36"
            log = replay(root, name, [TRACE, fw, "1000"], 0 if compatible else 2,
                         BOARD=board, DSP54_COSIM="1")
            require(log, f"mask=rom{mask} (explicit board)" if compatible else "no upload", name)
    print("NSE-8 v5.01 and v5.26 require ROM4, v5.36 accepts both GD7_21 masks", flush=True)
    nse1 = "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls"
    nsm1 = "firmware/6150/NSM-1/v5.23/Nokia 6150 NSM-1 v5.23 A.fls"
    standby = "a29602151818e644989129665d31aa73"
    for name, fw, order, revision, mask, lcd, options in (
        ("5110-up8p-01", nse1, "4370551", "V29", 4, standby, {}),
        ("6150-ug3-11", nsm1, "4370551", "unknown", 4, "f2678728cea5d45c2c2775b008eceb2e", {}),
        ("3210-b103", NSE8, "4370489", "V5", 4, standby, {}),
        ("3210-gd7-21", NSE8, "4370591", "V9", 4, standby, {}),
        ("3210-b105", NSE8, "4370687", "V16", 6, standby, {"DSP54_RF_CELLS": "1:-84"}),
        ("3210-gd7-25-v16", NSE8, "4370687", "V16", 6, standby, {"DSP54_RF_CELLS": "1:-84"}),
    ):
        log = replay(root, name, [TRACE, fw, "90000000"], BOARD=name, DSP54_COSIM="1", **options)
        require(log, f"[board] id={name} ", name)
        require(log, f"mask=rom{mask} (explicit board)", name)
        require(log, f"order={order} version={revision} ", name)
        require(log, "REG-RESULT final verdict=REGISTERED step=90000000 reset_count=0 ", name)
        require(log, "bts=9 handset_stable=1 ", name)
        if hashlib.md5((root / name / "lcd.pgm").read_bytes()).hexdigest() != lcd:
            raise RuntimeError(f"{name} standby display mismatch")
        print(f"{name} D200/D300 {order} ROM{mask} registered, matching display", flush=True)


def serial_pages(log, name, kib, page_size, *, before=None, after=None):
    """Require a completed page for every byte changed in a raw chip save."""
    pending = None
    writes = 0
    touched = bytearray(kib * 1024)
    events = re.findall(
            r"^\[i2c\] (program|commit) page=([0-9A-F]+)(?: mask=([0-9A-F]+))? cycle=(\d+)$",
            log, re.M)
    if len(events) != log.count("[i2c] program ") + log.count("[i2c] commit "):
        raise RuntimeError(f"{name} broken serial trace line")
    for phase, page, mask, cycle in events:
        if phase == "program":
            address = int(page, 16)
            if (pending or not mask or not 0 < int(mask, 16) < 1 << page_size or
                    address % page_size or address >= kib * 1024):
                raise RuntimeError(f"{name} overlapping or invalid serial page")
            pending = page, int(cycle) + 65000, int(mask, 16)
        else:
            if not pending or mask or pending[:2] != (page, int(cycle)):
                raise RuntimeError(f"{name} serial page completion mismatch")
            for bit in range(page_size):
                if pending[2] & (1 << bit):
                    touched[int(page, 16) + bit] = 1
            pending = None
            writes += 1
    # A capture can end during an internal write. Its latch cannot
    # account for a change to the raw exported array until completion.
    if before is not None or after is not None:
        if not before or not after or len(before) != len(after) or len(after) != len(touched):
            raise RuntimeError(f"{name} mismatched raw chip lengths")
        if any(a != b and not written for a, b, written in zip(before, after, touched)):
            raise RuntimeError(f"{name} changed raw bytes without a completed page")
    return writes


# Installed KiB, physical page size and active control line (0 if unassigned).
SERIAL_CHIPS = {
    "5110": (2, 16, 0), "5130": (2, 16, 0), "5110i": (4, 32, 0),
    "5190": (8, 32, 3), "6090": (8, 32, 3), "6110": (8, 32, 3),
    "6130": (8, 32, 0),
    "6190": (8, 32, 0), "3210": (16, 64, 4), "6150": (16, 64, 3),
    "8810": (32, 64, 3),
}


def serial_boards(root):
    """Check a complete cold export, raw re-import and stock registration."""

    def verify(model):
        kib, page, control = SERIAL_CHIPS[model]
        total = 0
        command = ["./run", model, "boot", "COSIM=1"]
        first = root / f"{model}-factory" / "serial.bin"
        for mode, steps in (("factory", 110000000), ("readback", 1000), ("cold", 110000000)):
            name = f"{model}-{mode}"
            options = {} if mode == "factory" else {"EE5110": str(first), "EE5110_RAW": "1"}
            log = replay(root, name, command + [str(steps)], timeout=360, I2CLOG="1", **options)
            clock = 3 if model == "3210" else 2
            require(log, f"KiB={kib} page={page} SCL={clock} control={control}", name)
            result = (root / name / "serial.bin").read_bytes()
            if len(result) != kib * 1024:
                raise RuntimeError(f"{name} wrong chip size")
            if mode == "readback":
                if result != first.read_bytes():
                    raise RuntimeError(f"{name} altered raw input during startup")
                continue
            require(log, f"REG-RESULT final verdict=REGISTERED step={steps} reset_count=0 ", name)
            require(log, "bts=9 handset_stable=1 ", name)
            require(log, "[i2c] devaddr A0 ", name)
            raw = {"before": first.read_bytes(), "after": result} if mode == "cold" else {}
            written = serial_pages(log, name, kib, page, **raw)
            polled = re.search(r"^\[i2c\] NACK A[0-9A-F] busy$", log, re.M)
            if mode == "factory" and (not written or not polled):
                raise RuntimeError(f"{name} missing writes or ACK polling")
            total += written
        print(f"{model} {kib} KiB exact reload, both starts registered, {total} pages", flush=True)

    with ThreadPoolExecutor(max_workers=3) as pool:
        list(pool.map(verify, SERIAL_CHIPS))


def curated_models():
    roster = re.search(r'^PROFILED="([^"]+)"', (ROOT / "run").read_text(), re.M)[1].split()
    models = [m for m in roster if m != "3310v6"]
    if len(set(models)) != 31 or len(models) != len(set(models)):
        raise RuntimeError("Review the curated handset list")
    return models


def check(root, register):
    models = curated_models()
    for m in models:
        log = replay(root, m, ["./run", m, "boot", "COSIM=1", "1000"], ROM6_IDENTITY="0")
        require(log, f"[board] id={m}-legacy ", m)
    print(f"{len(models)} curated product starts selected their compatibility boards", flush=True)

    # A logical arrow, a KEYSEQ detent and another logical arrow share
    # one optical encoder. A recorded matrix coordinate takes precedence.
    events = ('[{"key":"down","cycle":200},'
              '{"key":"up","cycle":600000},'
              '{"key":"down","cycle":880000,"row":2,"col":2,"hold":1000}]')
    log = replay(root, "roller", ["./run", "7110", "boot", "500000"],
                 KEYSEQ="roll-down@300000", REPLAY=events)
    require(log, "REPLAY: roll down phase=2 ", "roller")
    require(log, "[keyseq] ROLL DOWN ", "roller")
    require(log, "REPLAY: roll up phase=2 ", "roller")
    require(log, "REPLAY: key DOWN down (row 2,col 2)", "roller")
    require(log, "REPLAY: key UP (row 2,col 2)", "roller")
    if log.count("REPLAY: key DOWN") != 1:
        raise RuntimeError("7110 arrow unexpectedly entered the matrix")
    log = replay(root, "arrows", ["./run", "8210", "boot", "500000"], REPLAY=events)
    require(log, "REPLAY: key DOWN down (row 3,col 1)", "arrows")
    print("7110 replay and KEYSEQ share roller phase, 8210 uses matrix keys", flush=True)

    for name, fw, board, text, options in (
        ("upload", EARLY, "8210-r6-intel", "no upload", {}),
        ("chip", LATE, "8210-r6-intel", "FLASHCHIP conflicts", {"FLASHCHIP": "00B00048"}),
        ("dsp", LATE, "8210-r5-sharp", "DSP54_IMAGE conflicts",
         {"DSP54_IMAGE": "firmware/dsp/rom6/program.be16"}),
        ("unknown", NSE8, "3210-b096", "no established DSP mask", {}),
        ("other-mad", NSE8, "3210-mad4370593", "MAD order is not recorded", {}),
        ("mad-upload", EARLY, "8210-mad4370687", "no upload", {}),
        ("type", LATE, "8250-legacy", "firmware conflicts", {}),
        ("hle", LATE, "8210-r5-sharp", "cosim-required", {}),
    ):
        # An unusable cable endpoint makes ordering observable without binding a socket.
        if name in ("chip", "dsp"):
            options["FLASHPORT"] = "invalid"
        if name != "hle":
            options["DSP54_COSIM"] = "1"
        log = replay(root, name, [TRACE, fw, "4"], 2, BOARD=board, **options)
        require(log, text, name)
        if "[flasher]" in log:
            raise RuntimeError(f"{name} reached cable setup")
    print("Incompatible selections stopped before cable setup", flush=True)

    # Check the selected image even before the first DSP reset.
    log = replay(root, "early-irda", [TRACE, EARLY, "4"],
                 BOARD="8210-r5-sharp", DSP54_COSIM="1", IRDAPTY="1")
    require(log, "mask=rom5 (explicit board)", "early-irda")
    require(log, "[irda] peer=/dev/pts/", "early-irda")
    log = replay(root, "no-irda", [TRACE, NSE8, "4"], 2, DSP54_COSIM="1", IRDAPTY="1")
    require(log, "[irda] requires an equipped handset", "no-irda")
    if "[irda] peer=" in log:
        raise RuntimeError("Created an optical port on a cable-only handset")
    print("NSM-3 ROM5 exposed the optical port and NSE-8 rejected it", flush=True)

    partial = root / "partial.fls"
    image = bytearray(b"\xff" * (2 << 20))
    image[0x1fc:0x21c] = b"V 05.79\n11-11-02\nNHM-5\n".ljust(32)
    image[0x140004:0x140024] = b"V 05.31\n08-03-02\nNSM-3\n".ljust(32)
    partial.write_bytes(image)
    reject = replay(root, "no-mcu", [TRACE, str(partial), "4"], 2, DSP54_COSIM="1")
    require(reject, "no supported MCU identification", "no-mcu")
    explicit = replay(root, "raw-board", [TRACE, str(partial), "4"], FUBU="1",
                      BOARD="8210-r6-intel", DSP54_COSIM="1")
    require(explicit, "[board] id=8210-r6-intel ", "raw-board")
    print("Unlabelled flash needs explicit hardware", flush=True)

    for name, options in (("auto", {}), ("sharp", {"FUBU": "1", "BOARD": "8210-r5-sharp"})):
        log = replay(root, name, [TRACE, EARLY, "4000000"], ROM6_IDENTITY="0",
                     DSP54_COSIM="1", **options)
        require(log, f"[board] id={options.get('BOARD', '8210-r5')} ", name)
        require(log, "step=4000000 reset_count=0 ", name)
        replies = re.findall(r"^\[mdi\] cosim d2m rcv op=(\w+) len=(\d+) .*model=8210 rom=rom5", log, re.M)
        if replies != [("74", "16"), ("74", "52"), ("74", "2")]:
            raise RuntimeError(f"{name} unexpected upload replies {replies}")
    print("NSM-3 v5.21 A sent all three ROM5 replies", flush=True)
    if not register:
        return

    reference = legacy_cycles = None
    for name in ("8210-legacy", "8210-r5-sharp", "8210-r6-intel"):
        log = replay(root, name, [TRACE, LATE, "60000000"], BOARD=name, DSP54_COSIM="1")
        require(log, f"[board] id={name} ", name)
        require(log, "REG-RESULT final verdict=REGISTERED step=60000000 reset_count=0 ", name)
        require(log, "bts=9 handset_stable=1 ", name)
        # Selecting the correct DSP alone can yield identical standby
        # pixels while a frontend is still using the generic bus.
        cycles = int(re.search(r"^  cycles=(\d+)", log, re.M)[1])
        if name == "8210-legacy":
            legacy_cycles = cycles
        elif cycles <= legacy_cycles:
            raise RuntimeError(f"{name} did not apply the measured transfer times")
        display = (root / name / "lcd.pgm").read_bytes()
        if not display or (reference is not None and reference != display):
            raise RuntimeError(f"{name} changed the standby display")
        reference = display
        print(f"{name} registered with zero resets and matching display", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--register", action="store_true")
    parser.add_argument("--mad", action="store_true")
    parser.add_argument("--serial", action="store_true")
    args = parser.parse_args()
    scratch = Path(tempfile.mkdtemp(prefix="board-boot.", dir=os.environ["TMPDIR"])).resolve()
    try:
        check(scratch, args.register)
        if args.mad:
            mad_boards(scratch)
        if args.serial:
            serial_boards(scratch)
    except Exception:
        print(f"Retained evidence in {scratch}")
        raise
    else:
        shutil.rmtree(scratch)
