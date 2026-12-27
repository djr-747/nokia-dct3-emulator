#!/usr/bin/env python3
"""Stock NOR boot, save and raw cold reload. See docs/flash-drivers.md.

Use tools/safe_run.sh and an SSD TMPDIR. Requires the local MCU, language
pack and DSP images. No physical interfaces or service software are used.
"""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

from board_boot import LATE, ROOT, replay, require

TRACE = "build/dct3_test_flash_stock"
STEPS = 70000000
NAM2 = "firmware/2100/NAM-2/v5.84/Nokia 2100 NAM-2 v5.84 A (registered EEPROM).fls"
NAM2_ALT = "firmware/2100/NAM-2/v5.84/Nokia 2100 NAM-2 v5.84 A (EEPROM).fls"
NHM5 = "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
CASES = {
    "8210-e8": (LATE, "00B000E8", 0x1D0000, dict(BOARD="8210-r5", DSP54_RF_CELLS="1:-84")),
    "2100-ea": (NAM2, "00B000EA", 0x1F0000, {}),
    "3310-e8": (NHM5, "00B000E8", 0x1D0000, {}),
    "3310-68": (NHM5, "00B00068", 0x1D0000, {}),
    "3310-d0": (NHM5, "00B000D0", 0x1D0000, {}),
}


def run(root, name, image, chip, **options):
    dump = root / name / "bus.ram"
    log = replay(root, name, [TRACE, image, str(STEPS)], FLASHCHIP=chip, DSP54_COSIM="1",
                 RAMDUMPAT=str(STEPS - 1), RAMDUMP=str(dump), **options)
    require(log, f"REG-RESULT final verdict=REGISTERED step={STEPS} reset_count=0 ", name)
    require(log, "bts=9 handset_stable=1 ", name)
    require(log, f"NOR-BUS manufacturer={chip[:4]} device={chip[4:]} ", name)
    stats = re.search(r"FLASH: (\d+) programs \((\d+) in EEPROM partition\) / (\d+) erases", log)
    bus = re.search(r"NOR-BUS .*?polls=(\d+) clear=(\d+) setup=(\d+) erase=(\d+) confirm=(\d+)", log)
    if not stats or not bus:
        raise RuntimeError(f"{name} missing operation counts")
    writes, settings, erased = map(int, stats.groups())
    polls, clears, setups, erase_setups, confirms = map(int, bus.groups())
    if not (writes == settings > 0 and polls and clears and setups >= writes and
            erase_setups >= confirms >= erased):
        raise RuntimeError(f"{name} incomplete program or erase trace")
    with dump.open("rb") as source:
        source.seek(0x200000)
        nor = source.read(2 << 20)
    if len(nor) != 2 << 20:
        raise RuntimeError(f"{name} short NOR image")
    print(f"{name} registered, {writes} programs and {erased} erases", flush=True)
    return log, nor, erased


def check_factory_read(root, pins):
    # Compare two complete, unmodified MCU/PPM copies on the same NOR.
    # The alternate settings predate the virtual board's factory data.
    primary = (ROOT / NAM2).read_bytes()
    alternate = (ROOT / NAM2_ALT).read_bytes()
    start = CASES["2100-ea"][2]
    if (len(primary) != len(alternate) or primary[:start] != alternate[:start] or
            primary[start:] == alternate[start:]):
        raise RuntimeError("2100 needs matching MCU/PPM and distinct saved settings")
    name = "2100-ea-service"
    log = replay(root, name, [TRACE, NAM2_ALT, "65000000"], BOARD="2100-legacy", FUBU="1",
                 DSP54_COSIM="1", DSP54_COBBA_REG5=pins[1], DSP54_COBBA_REG6=pins[2],
                 REPROVISION="verify", REPROVISION_AT="20000000")
    require(log, "[idprov] DONE:", name)
    require(log, "NOR-PR user=F locked=F service=F writes=0", name)
    require(log, "step=65000000 reset_count=0 ", name)
    print("2100 read all four locked words during service on alternate settings", flush=True)


def check(root, name):
    image, chip, start, options = CASES[name]
    log, first, erases = run(root, name, image, chip, **options)
    pins = re.search(r"DSP COBBA regs provisioned: REG5=(0x\w+) REG6=(0x\w+)", log)
    if not pins:
        raise RuntimeError(f"{name} missing fitted register pair")
    saved = root / f"{name}.fls"
    saved.write_bytes(first)
    _, second, more = run(root, f"{name}-reload", saved, chip, FUBU="1",
                          DSP54_COBBA_REG5=pins[1], DSP54_COBBA_REG6=pins[2], **options)
    if first[:start] != second[:start] or first[start:] == second[start:]:
        raise RuntimeError(f"{name} expected changes only in the settings partition")
    if name in ("8210-e8", "2100-ea") and not erases + more:
        raise RuntimeError(f"{name} never exercised block erase")
    if name == "2100-ea":
        check_factory_read(root, pins)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, action="append")
    args = parser.parse_args()
    subprocess.run(["make", "-s", TRACE], cwd=ROOT, check=True)
    scratch = Path(tempfile.mkdtemp(prefix="stock-nor.", dir=os.environ["TMPDIR"])).resolve()
    try:
        for key in args.case or CASES:
            check(scratch, key)
    except Exception:
        print(f"Retained evidence in {scratch}")
        raise
    else:
        shutil.rmtree(scratch)
