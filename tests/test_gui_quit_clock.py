#!/usr/bin/env python3
"""Headless smoke check for the GUIQUITAT terminal clock diagnostic."""

import os
import re
import subprocess
from pathlib import Path


ROOT = Path(__file__).resolve().parent.parent
BIN = ROOT / "build/dct3_boot_trace_gui"
FIRMWARE = ROOT / "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
LINE = re.compile(
    r"^\[gui\] GUIQUITAT reached @step (\d+) "
    r"rtc_mono_cycles=(\d+) bts_abs_qs=(\d+) FN=(\d+) TN=(\d+)$"
)


def main() -> None:
    env = os.environ.copy()
    env.update(
        GUI="1",
        GUIQUITAT="1",
        GUIVSYNC="0",
        GUIREALTIME="0",
        SDL_VIDEODRIVER="dummy",
        SDL_AUDIODRIVER="dummy",
    )
    run = subprocess.run(
        [str(BIN), str(FIRMWARE), "1"],
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    if run.returncode != 0:
        raise SystemExit(f"GUI smoke run failed ({run.returncode}):\n{run.stderr}")

    line = next(
        (entry for entry in run.stderr.splitlines() if "GUIQUITAT reached @step" in entry),
        None,
    )
    match = LINE.fullmatch(line or "")
    if not match:
        raise SystemExit(f"missing or malformed GUIQUITAT clock line: {line!r}")

    step, rtc_cycles, qs, fn, tn = map(int, match.groups())
    if step < 1 or rtc_cycles < 1:
        raise SystemExit(f"unexpected terminal counters: step={step} rtc={rtc_cycles}")
    if fn != (qs // 5000) % 2715648 or tn != (qs % 5000) // 625:
        raise SystemExit(f"FN/TN do not match BTS QS {qs}: FN={fn} TN={tn}")

    print(line)
    print("GUIQUITAT terminal clock format and FN/TN arithmetic verified")


if __name__ == "__main__":
    main()
