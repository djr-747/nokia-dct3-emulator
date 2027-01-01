#!/usr/bin/env python3
"""Cold single-cell power surveys on factory images with C54x.

Run with an SSD TMPDIR under tools/safe_run.sh. Without arguments this
covers the 30 handhelds, the 6090 and eight measured board fittings. The 3390
case ends at the initial prompt and checks only the radio report.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import tempfile

from board_boot import ROOT, TRACE, curated_models, replay, require


FITTINGS = (
    "3310-r6-st", "8210-r5-sharp", "8210-r6-intel", "6110-r4-intel",
    "5110-r4-intel", "6150-r4-sharp", "5210-r6-intel", "6210-r6-intel",
)


def check_ranked(log, after, name, readings):
    ranked = re.compile(r"^\[mdi\] cosim m2d snd op=56 .*", re.M).search(log, after)
    payload = re.search(r"\bdata=([0-9A-Fa-f]+)\b", ranked[0]) if ranked else None
    if not payload or " len=160 " not in ranked[0] or len(payload[1]) != 320:
        raise RuntimeError(f"{name} missing full ranked list after power scan")
    # The NHM-5 and NPM-5 comparison uses the signed low byte. Infer
    # the expected prefix from this run, including a reading of -104.
    # NSB-6 v12.16 takes 30 of the 40 results on its single-band scan.
    limit = 30 if name == "8890" else 40
    expected = []
    for channel, level in readings[:limit]:
        signed_low = ((level + 128) & 0xff) - 128
        if signed_low < -104:
            break
        expected.append(channel)
    n = len(expected)
    if not n:
        raise RuntimeError(f"{name} serving cell below the search threshold")
    expected += [0xffff] * (80 - n)
    if list(struct.unpack(">80H", bytes.fromhex(payload[1]))) != expected:
        raise RuntimeError(f"{name} expected first {n} power report entries and empty tail")


def factory(model, row):
    folder = ROOT / "firmware" / model / row["product"]
    eeprom = folder / "nvram" / "factory-default.bin"
    if hashlib.sha256(eeprom.read_bytes()).hexdigest() != row["sha256"]:
        raise RuntimeError(f"{model} unexpected factory settings")
    if model == "3315":
        folder = ROOT / "firmware/3310/NHM-5"
    for image in (folder / ("v" + row["version"])).glob("*.fls"):
        if hashlib.sha256(image.read_bytes()).hexdigest() == row["flash_sha256"]:
            return image, eeprom
    raise RuntimeError(f"{model} missing pinned v{row['version']} flash")


def check_power(log, name):
    tx = re.search(r"^\[rf\] BTS config install .*?\barfcn=(\d+)\b", log, re.M)
    power = re.search(r"^\[mdi\] cosim d2m rcv op=8B len=162 .*?\bdata=([0-9A-Fa-f]+)\b", log, re.M)
    if not tx or not power or len(power[1]) != 324:
        raise RuntimeError(f"{name} missing carrier or full power report")
    channel = int(tx[1])
    # Two-byte header, then forty (ARFCN, signed DSP reading) pairs.
    readings = list(struct.iter_unpack(">Hh", bytes.fromhex(power[1])[2:]))
    first, *others = readings
    channels = [c for c, _ in readings]
    if any(c > 1023 for c in channels) or len(set(channels)) != 40:
        raise RuntimeError(f"{name} expected 40 distinct measured channels")
    vacant = [level for _, level in others]
    if first[0] != channel or first[1] <= max(vacant):
        raise RuntimeError(f"{name} expected only ARFCN {channel} at the top, got {first}")
    # These are observed raw ranges, not thresholds used by the model.
    if min(vacant) < -140 or max(vacant) > -100 or min(vacant) == max(vacant):
        raise RuntimeError(f"{name} unexpected vacant range {min(vacant)}..{max(vacant)}")
    board = re.search(r"^\[board\] id=\S+ .*?\bmask=rom([456])\b", log, re.M)
    if not board:
        raise RuntimeError(f"{name} missing DSP mask")
    if board[1] in {"5", "6"}:
        check_ranked(log, power.end(), name, readings)
    return channel, first[1], min(vacant), max(vacant)


def survey(root, name, rows):
    model = name.partition("-")[0]
    options = {"BOARD": name} if name != model else {}
    steps = 30_000_000 if model == "3390" else 80_000_000
    if model == "6090":
        # The car radio uses D601. Let the launcher validate the stock image
        # and menu-reset chip against the native installer, outside the
        # handheld manifest. Include the remote handset discovery interval.
        steps = 110_000_000
        chip = ROOT / "firmware/6090/NME-3/nvram/nme-3-v513-canonical.bin"
        command = ["./run", model, "boot", str(steps), f"EE5110={chip}"]
    else:
        image, eeprom = factory(model, rows[model])
        if model == "5510":
            options["MU4_DIR"] = ""
        options["EEPROM"] = str(eeprom)
        command = [TRACE, image, str(steps)]
    log = replay(root, name, command, timeout=360, MODEL=model, DSP54_COSIM="1", **options)
    require(log, "[dspb] DSP backend = C54x", name)
    if name != model:
        mask = name.split("-")[1].removeprefix("r")
        require(log, f"[board] id={name} ", name)
        require(log, f"mask=rom{mask} (explicit board)", name)
    channel, carrier, low, high = check_power(log, name)
    status = "survey only"
    if model == "3390":
        require(log, f"step={steps} reset_count=0 ", name)
    else:
        require(log, f"REG-RESULT final verdict=REGISTERED step={steps} reset_count=0 ", name)
        require(log, "handset_stable=1 ", name)
        reg = re.search(rf"^REG-BTS stage=COMPLETE .*?arfcn={channel} step=(\d+)", log, re.M)
        if not reg:
            raise RuntimeError(f"{name} did not register on ARFCN {channel}")
        status = f"registered at {reg[1]}"
    print(f"PASS {name} carrier={channel} level={carrier} vacant={low}..{high} {status}",
          flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, choices=range(1, 7), default=3)
    parser.add_argument("models", nargs="*")
    args = parser.parse_args()
    roster = [*curated_models(), *FITTINGS]
    names = args.models or roster
    if len(set(names)) != len(names) or set(names) - set(roster):
        parser.error("Specify each supported product or fitted board at most once")
    rows = json.loads((ROOT / "tools/factory_eeprom.json").read_text())["models"]
    scratch = Path(tempfile.mkdtemp(prefix="receiver.", dir=os.environ["TMPDIR"])).resolve()
    try:
        with ThreadPoolExecutor(args.jobs) as pool:
            results = [pool.submit(survey, scratch, name, rows) for name in names]
            errors = [str(error) for job in results if (error := job.exception())]
            if errors:
                raise RuntimeError("\n".join(errors))
    except Exception:
        print(f"Retained evidence in {scratch}")
        raise
    else:
        shutil.rmtree(scratch)


if __name__ == "__main__":
    main()
