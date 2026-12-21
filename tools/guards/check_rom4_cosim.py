#!/usr/bin/env python3
"""Range-bound ROM4 cosim hold pin.

Asserts a model's C54x cosim boot REGISTERS and HOLDS without pinning any
exact step: the 0D->02 staging edge and the 02->80 service latch must each
fall inside a calibrated step window, the latch must hold 0x80 to budget,
and the LCD must match the pinned standby hash. A missed window or an
early drop fails. No guest state is changed; the trace is read-only.

Windows are model-specific (firmware timing differs — e.g. 7110 latches
much later than 5130/6130) and carry +/-15-20% margin over the observed
captures. See the ROM4 COSIM GUARD INVENTORY in tools/check_guardrails.sh.
"""

from __future__ import annotations

import argparse
import hashlib
import re
import sys
from pathlib import Path

BUDGET_RE = re.compile(r"^\s*budget\s*:\s*(?P<steps>[0-9]+)\s+insns\s*$")
RESET_RE = re.compile(r"^\[reset\]\s+CATCH\s+reason=", re.IGNORECASE)
POKE_RE = re.compile(r"^POKE(?:2)?\s*:", re.IGNORECASE)
RAMW_RE = re.compile(
    r"^\[ramw\]\s+\[(?P<addr>[0-9A-Fa-f]{8})\]\s+"
    r"(?P<old>[0-9A-Fa-f]{2})\s+->\s+(?P<new>[0-9A-Fa-f]{2})\b.*?"
    r"\(step\s+(?P<step>[0-9]+)\)",
    re.IGNORECASE,
)
STOP_BUDGET_RE = re.compile(r"^=== stopped: budget reached ===$", re.IGNORECASE)
STOP_RE = re.compile(r"^=== stopped:", re.IGNORECASE)


def parse_int(value: str) -> int:
    return int(value, 0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path, help="boot_trace log for the run")
    parser.add_argument("--model", required=True, help="model name (report only)")
    parser.add_argument("--lcd", type=Path, required=True, help="lcd.pgm from the run")
    parser.add_argument("--lcd-md5", required=True, help="pinned LCD hash")
    parser.add_argument("--steps", type=parse_int, required=True, help="step budget")
    parser.add_argument("--serving-addr", type=parse_int, required=True,
                        help="mmi_serving_state byte (e.g. 0x10A8F9)")
    parser.add_argument("--win02", nargs=2, type=parse_int, required=True,
                        metavar=("LO", "HI"),
                        help="window for the 0D->02 staging edge")
    parser.add_argument("--win-latch", nargs=2, type=parse_int, required=True,
                        metavar=("LO", "HI"),
                        help="window for the 02->80 service latch")
    args = parser.parse_args()

    try:
        lines = args.trace.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError as exc:
        print(f"FAIL: cannot read {args.trace}: {exc}", file=sys.stderr)
        return 2
    try:
        lcd_md5 = hashlib.md5(args.lcd.read_bytes()).hexdigest()
    except OSError as exc:
        print(f"FAIL: cannot read {args.lcd}: {exc}", file=sys.stderr)
        return 2

    errors: list[str] = []
    budgets: list[int] = []
    budget_stops = 0
    other_stops: list[int] = []
    stage: list[int] = []
    latch: list[int] = []
    drops: list[tuple[int, int, int]] = []

    for line_number, line in enumerate(lines, 1):
        budget = BUDGET_RE.match(line)
        if budget:
            budgets.append(int(budget["steps"]))
        if RESET_RE.match(line):
            errors.append(f"caught firmware reset at trace line {line_number}")
        if POKE_RE.match(line):
            errors.append(f"diagnostic POKE marker at trace line {line_number}")
        if STOP_BUDGET_RE.match(line):
            budget_stops += 1
        elif STOP_RE.match(line):
            other_stops.append(line_number)
        match = RAMW_RE.match(line)
        if match and int(match["addr"], 16) == args.serving_addr:
            old, new, step = int(match["old"], 16), int(match["new"], 16), int(match["step"])
            if old == 0x0D and new == 0x02:
                stage.append(step)
            elif old == 0x02 and new == 0x80:
                latch.append(step)
            elif old == 0x80 and new != 0x80:
                drops.append((line_number, step, new))

    if budgets != [args.steps]:
        errors.append(f"trace budget is {budgets or 'missing'}; expected [{args.steps}]")
    if budget_stops != 1:
        errors.append(f"budget-reached stop count is {budget_stops}; expected 1")
    if other_stops:
        errors.append(f"trace stopped before budget at line {other_stops[0]}")

    win02_lo, win02_hi = args.win02
    winl_lo, winl_hi = args.win_latch
    if len(stage) != 1:
        errors.append(f"0D->02 staging edges found: {len(stage)}; expected exactly 1")
    elif not (win02_lo <= stage[0] <= win02_hi):
        errors.append(f"0D->02 staging at step {stage[0]} outside window [{win02_lo},{win02_hi}]")
    if len(latch) != 1:
        errors.append(f"02->80 latch edges found: {len(latch)}; expected exactly 1")
    elif not (winl_lo <= latch[0] <= winl_hi):
        errors.append(f"02->80 latch at step {latch[0]} outside window [{winl_lo},{winl_hi}]")
    if len(latch) == 1 and len(stage) == 1 and not stage[0] < latch[0]:
        errors.append("order is wrong: 0D->02 staging must precede the 02->80 latch")
    for line_number, step, new in drops:
        errors.append(f"service latch left 0x80 at line {line_number} (step {step}: 80->{new:02X})")
    if lcd_md5 != args.lcd_md5:
        errors.append(f"LCD md5 is {lcd_md5}; expected {args.lcd_md5}")

    if errors:
        print(f"FAIL {args.trace}")
        for error in errors:
            print(f"- {error}")
        return 1

    print(f"PASS {args.trace}")
    print(f"model={args.model} budget={args.steps} lcd_md5={lcd_md5}")
    print(f"stage02_step={stage[0]} stage_window=[{win02_lo},{win02_hi}]")
    print(f"latch_step={latch[0]} latch_window=[{winl_lo},{winl_hi}]")
    print("invariants=no-reset,no-POKE,staged-registration,service-latch-holds-to-budget")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
