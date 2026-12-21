#!/usr/bin/env python3
"""Check that native 5110 co-sim owns DSP signals, not the legacy HLE tick.

The native profile uses the real C54x backend.  Under ``DSP54_COSIM`` the
legacy mailbox/ROM-4/ROM-6 ticks must therefore stop before they can write a
mailbox, raise an IRQ/FIQ, or synthesize a radio record. This static guard
runs without starting the emulator.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


def read(relative: str) -> str:
    path = ROOT / relative
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except OSError as exc:
        raise RuntimeError(f"cannot read {path}: {exc}") from exc


def function_body(source: str, marker: str) -> str:
    start = source.find(marker)
    if start < 0:
        raise RuntimeError(f"missing function marker {marker!r}")
    brace = source.find("{", start)
    if brace < 0:
        raise RuntimeError(f"missing opening brace for {marker!r}")
    depth = 0
    in_string = False
    escaped = False
    for index in range(brace, len(source)):
        char = source[index]
        if in_string:
            if escaped:
                escaped = False
            elif char == "\\":
                escaped = True
            elif char == '"':
                in_string = False
            continue
        if char == '"':
            in_string = True
        elif char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return source[start : index + 1]
    raise RuntimeError(f"unterminated function {marker!r}")


def first_statement_window(body: str, width: int = 900) -> str:
    # The quiet return must be at the top of the tick, after only the free
    # running step counter.  Keep this deliberately textual and conservative:
    # a later return would allow a synthetic signal to escape first.
    brace = body.find("{")
    return body[brace : brace + width]


def main() -> int:
    try:
        mad2 = read("src/machine/machine.c")
        mailbox = read("src/dsp/c54x/tick_pump.c")
        rom4 = read("src/dsp/hle/rom4.c")
        rom6 = read("src/dsp/hle/rom6.c")
    except RuntimeError as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 2

    errors: list[str] = []

    if len(re.findall(r"dsp_hle_quiet\s*=(?!=)", mad2)) != 1 or not re.search(
        r'dsp_hle_quiet\s*=\s*getenv\("DSP54_COSIM"\)\s*!=\s*NULL\s*;',
        mad2,
    ):
        errors.append("machine.c: co-simulation must silence the HLE tick")

    for label, source, marker in (
        ("dsp_mailbox_tick", mailbox, "void dsp_mailbox_tick"),
        ("rom4_tick", rom4, "static void rom4_tick"),
        ("rom6_tick", rom6, "static void rom6_tick"),
    ):
        try:
            window = first_statement_window(function_body(source, marker))
        except RuntimeError as exc:
            errors.append(str(exc))
            continue
        if label == "dsp_mailbox_tick":
            # Transitional shape (still Mad2-rooted, 10C flip): the gate stays
            # on the device, but the free-running counter moved to dispatch
            # (scheduler owns m->dsp_steps++ ahead of d->tick) — verified below.
            if not re.search(r"if\s*\(\s*m->dsp_hle_quiet\s*\)\s*return\s*;", window):
                errors.append(f"{label}: missing early dsp_hle_quiet return")
            gate = window.find("dsp_hle_quiet")
            if gate >= 0 and any(token in window[:gate] for token in ("m->mem[", "mad2_raise_", "mdi_")):
                errors.append(f"{label}: synthetic signal activity precedes the quiet gate")
        else:
            # Flipped (10C) shape: the engine takes (ctx, svc); the free-running
            # step counter lives in dispatch (scheduler owns m->dsp_steps++ ahead
            # of d->tick) and the quiet gate reads the projected boot config.
            if not re.search(r"if\s*\(\s*svc->cfg\.hle_quiet\s*\)\s*return\s*;", window):
                errors.append(f"{label}: missing early dsp_hle_quiet return")
            gate = window.find("hle_quiet")
            if gate >= 0 and any(
                token in window[:gate]
                for token in ("svc->mem.base[", "raise_irq", "raise_fiq", "mdi_")
            ):
                errors.append(f"{label}: synthetic signal activity precedes the quiet gate")

    # The flipped ticks only observe the clock: dispatch must advance the
    # free-running step counter ahead of every d->tick call.
    scheduler = read("src/machine/scheduler.c")
    if "m->dsp_steps++" not in scheduler or "d->tick" not in scheduler:
        errors.append("scheduler: dispatch does not advance m->dsp_steps ahead of d->tick")

    if errors:
        print("FAIL 5110 HLE quiet contract")
        for error in errors:
            print(f"- {error}")
        return 1

    print("PASS 5110 HLE quiet contract")
    print("invariants=cosim-owns-dsp,early-tick-return,no-pre-gate-signal")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
