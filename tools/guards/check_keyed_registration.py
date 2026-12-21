#!/usr/bin/env python3
"""Run or inspect the native 5110 early-key registration guard.

The run path uses the bare native co-sim binary with only the requested
diagnostic environment.  ``--check-only`` validates a retained trace without
starting the 80M-instruction emulator run.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
FIRMWARE = "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls"
FIXTURE = ROOT / "tests/fixtures/cosim_5110_early_keys.json"
CAPTURE_DIR = ROOT / "cosim-keypad-regression-20260929"
CAPTURE_LOG = CAPTURE_DIR / "guard-5110-early-keys-80m.log"
STEPS = 80_000_000
SERVICE_ADDR = "00109B7D"
SERVICE_PC = "0021FFA0"

BUDGET_RE = re.compile(r"^\s*budget\s*:\s*(\d+)\s+insns\s*$", re.IGNORECASE)
STOP_RE = re.compile(r"^=== stopped: budget reached ===$")
STEP_SUMMARY_RE = re.compile(r"^\s*steps=(\d+)\s+\(")
RESET_RE = re.compile(r"^\[reset\]\s+CATCH\s+reason=", re.IGNORECASE)
POKE_RE = re.compile(r"^POKE(?:2)?\s*:", re.IGNORECASE)
REPLAY_SUMMARY_RE = re.compile(
    r"^REPLAY:\s+(\d+)\s+hardware-cycle event\(s\) parsed "
    r"\(duration=(\d+) cycles\);"
)
REPLAY_EVENT_RE = re.compile(
    r"^\s+\[replay\]\s+@cycle\s+(\d+)\s+key=(\S+)\b"
)
REPLAY_DOWN_RE = re.compile(r"^REPLAY:\s+key DOWN\s+(\S+)\b")
REPLAY_EDGE_RE = re.compile(
    r"^REPLAY:\s+key (DOWN\s+\S+|UP) \(row (\d+),col (\d+)\).* at cycle (\d+)$"
)
RAMWATCH_ADDR_RE = re.compile(r"^\[ramw\]\s+\[00109B7D\]", re.IGNORECASE)
RAMWATCH_RE = re.compile(
    r"^\[ramw\]\s+\[00109B7D\]\s+([0-9A-Fa-f]{2})\s+->\s+"
    r"([0-9A-Fa-f]{2})\b.*?\bPC=([0-9A-Fa-f]+)\b.*?"
    r"\(step\s+(\d+)\)",
    re.IGNORECASE,
)
AUDIT_RE = re.compile(
    r"\[dsp54\]\s+(PRIVATE-OBS|PRIVATE-MUTATION|HOST-OBS)-AUDIT\s+"
    r"count=(\d+)\s+allowed=(\d+)\s*$",
    re.IGNORECASE,
)
AUDIT_NAMES = ("PRIVATE-OBS", "PRIVATE-MUTATION", "HOST-OBS")


def load_fixture(fixture: Path = FIXTURE) -> list[dict[str, object]]:
    try:
        events = json.loads(fixture.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot read replay fixture {fixture}: {exc}") from exc
    if not isinstance(events, list) or not events:
        raise ValueError("replay fixture must be a non-empty JSON array")
    for index, event in enumerate(events):
        if not isinstance(event, dict):
            raise ValueError(f"fixture event {index} is not an object")
        if not isinstance(event.get("key"), str) or not event["key"]:
            raise ValueError(f"fixture event {index} has no key")
        if not isinstance(event.get("cycle"), int) or event["cycle"] < 0:
            raise ValueError(f"fixture event {index} has invalid cycle")
        if not isinstance(event.get("hold"), int) or event["hold"] <= 0:
            raise ValueError(f"fixture event {index} has invalid hold")
    return events


def check_trace(text: str, events: list[dict[str, object]]) -> tuple[list[str], dict[str, object]]:
    lines = text.splitlines()
    errors: list[str] = []

    budgets = [int(match.group(1)) for line in lines if (match := BUDGET_RE.match(line))]
    if budgets != [STEPS]:
        errors.append(f"budget header is {budgets or 'missing'}; expected one {STEPS}-step budget")

    stop_lines = [index for index, line in enumerate(lines) if STOP_RE.match(line)]
    if len(stop_lines) != 1:
        errors.append(f"expected one budget-reached stop marker; found {len(stop_lines)}")

    step_summaries = [
        int(match.group(1))
        for line in lines
        if (match := STEP_SUMMARY_RE.match(line))
    ]
    if step_summaries != [STEPS]:
        errors.append(f"final step summary is {step_summaries or 'missing'}; expected {STEPS}")

    reset_lines = [index + 1 for index, line in enumerate(lines) if RESET_RE.match(line)]
    if reset_lines:
        errors.append(f"caught firmware reset at trace line {reset_lines[0]}")

    poke_lines = [index + 1 for index, line in enumerate(lines) if POKE_RE.match(line)]
    if poke_lines:
        errors.append(f"diagnostic POKE marker at trace line {poke_lines[0]}")

    summaries = [match for line in lines if (match := REPLAY_SUMMARY_RE.match(line))]
    if len(summaries) != 1:
        errors.append(f"expected one parsed replay summary; found {len(summaries)}")
    else:
        parsed_count, parsed_hold = map(int, summaries[0].groups())
        # This duration is the fallback, not an event's explicit hold.
        if parsed_count != len(events) or parsed_hold <= 0:
            errors.append(
                f"trace replay summary is {parsed_count} events/{parsed_hold}-cycle hold; "
                f"fixture requires {len(events)} events and a valid default duration"
            )

    replay_events = [
        (int(match.group(1)), match.group(2))
        for line in lines
        if (match := REPLAY_EVENT_RE.match(line))
    ]
    expected_events = [(int(event["cycle"]), str(event["key"])) for event in events]
    if replay_events != expected_events:
        errors.append(f"parsed replay events do not match fixture: got {replay_events}")

    key_downs = [match.group(1) for line in lines if (match := REPLAY_DOWN_RE.match(line))]
    expected_keys = [str(event["key"]) for event in events]
    if key_downs != expected_keys:
        errors.append(f"delivered key sequence is {key_downs}; expected {expected_keys}")

    edges = [match.groups() for line in lines if (match := REPLAY_EDGE_RE.match(line))]
    if len(edges) != 2*len(events):
        errors.append(f"delivered key edges={len(edges)}; expected {2*len(events)}")
    else:
        for event, down, up in zip(events, edges[::2], edges[1::2]):
            # Replay samples MCU instruction boundaries; bound the small
            # overshoot, and verify actual holds rather than fallback metadata.
            elapsed = int(up[3])-int(down[3])
            lateness = int(down[3])-int(event["cycle"])
            if (down[0] != f"DOWN {event['key']}" or up[0] != "UP" or
                    down[1:3] != up[1:3] or not 0 <= lateness <= 64 or
                    not int(event["hold"]) <= elapsed <= int(event["hold"])+64):
                errors.append(f"incorrect delivered key timing for {event['key']}: {down}, {up}")

    service_transitions: list[tuple[int, int, str, int]] = []
    malformed_service_lines: list[int] = []
    for index, line in enumerate(lines):
        if RAMWATCH_ADDR_RE.match(line):
            match = RAMWATCH_RE.match(line)
            if match is None:
                malformed_service_lines.append(index + 1)
            else:
                old, new, pc, step = match.groups()
                # Entry into 80 at the pinned store site, whatever the from-state:
                # tones-off goes 02->80 directly, tones-on re-enters 0D first
                # (02->0D->80, same PC=0021FFA0). The requirement is serving,
                # not the incidental from-state.
                if new.upper() == "80":
                    service_transitions.append((index, int(step), pc.upper(), index + 1))

    if malformed_service_lines:
        errors.append(
            "malformed RAMWATCH transition for 0x109B7D at trace line "
            f"{malformed_service_lines[0]}"
        )
    if len(service_transitions) != 1:
        errors.append(
            "expected one firmware [00109B7D] entry into 80 service; "
            f"found {len(service_transitions)}"
        )
    service_step: int | None = None
    if service_transitions:
        service_line, service_step, service_pc, printable_line = service_transitions[0]
        if service_pc != SERVICE_PC:
            errors.append(
                f"entry-into-80 service transition at PC {service_pc}; expected {SERVICE_PC}"
            )
        if service_step > STEPS:
            errors.append(f"service transition step {service_step} is after the {STEPS}-step budget")
        if stop_lines and service_line >= stop_lines[0]:
            errors.append(f"service transition at trace line {printable_line} follows the budget stop")

    audit_records: dict[str, list[tuple[int, int]]] = {name: [] for name in AUDIT_NAMES}
    for line in lines:
        match = AUDIT_RE.search(line)
        if match:
            name, count, allowed = match.groups()
            audit_records[name.upper()].append((int(count), int(allowed)))
    for name in AUDIT_NAMES:
        records = audit_records[name]
        if records != [(0, 0)]:
            errors.append(f"{name} audit is {records or 'missing'}; expected exactly count=0 allowed=0")

    summary: dict[str, object] = {
        "service_step": service_step,
        "replay_events": len(replay_events),
        "budget": STEPS,
    }
    return errors, summary


def read_trace(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except OSError as exc:
        raise ValueError(f"cannot read trace {path}: {exc}") from exc


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check-only",
        metavar="TRACE",
        type=Path,
        help="validate an existing trace without starting the native emulator",
    )
    parser.add_argument("--fixture", type=Path, default=FIXTURE)
    parser.add_argument("--binary", type=Path, default=ROOT / "build/dct3_boot_trace")
    parser.add_argument("--log-dir", type=Path, default=CAPTURE_DIR)
    parser.add_argument("--threaded", action="store_true",
                        help="exercise parallel DSP execution with window 64")
    args = parser.parse_args()
    capture_log = args.log_dir / CAPTURE_LOG.name

    try:
        events = load_fixture(args.fixture)
    except ValueError as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 2

    if args.check_only is not None:
        try:
            trace = read_trace(args.check_only)
        except ValueError as exc:
            print(f"FAIL: {exc}", file=sys.stderr)
            return 2
        errors, summary = check_trace(trace, events)
        if errors:
            for error in errors:
                print(f"FAIL: {error}", file=sys.stderr)
            return 1
        print(
            "PASS: check-only keyed 5110 service transition "
            f"at PC 0x{SERVICE_PC}, step {summary['service_step']}; "
            f"replay={summary['replay_events']}, budget=80M, resets=0, audits=0/0/0"
        )
        return 0

    binary = args.binary.resolve()
    firmware = ROOT / FIRMWARE
    if not binary.is_file() or not os.access(binary, os.X_OK):
        print(f"HARNESS ERROR: native binary missing or not executable: {binary}", file=sys.stderr)
        return 2
    if not firmware.is_file():
        print(f"HARNESS ERROR: missing firmware: {firmware}", file=sys.stderr)
        return 2
    try:
        args.log_dir.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"HARNESS ERROR: cannot create capture directory {args.log_dir}: {exc}", file=sys.stderr)
        return 2

    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "LC_ALL": "C",
        "DSP54_COSIM": "1",
        "DSP54_PRIVATE_OBS_AUDIT": "1",
        "DSP54_PRIVATE_MUTATION_AUDIT": "1",
        "DSP54_HOST_OBS_AUDIT": "1",
        "RAMWATCH": "0x109B7D",
        "RAMWATCHLEN": "11",
        "REPLAY": str(args.fixture.resolve()),
    }
    if args.threaded:
        env.update(DSP54_EXEC="threaded", DSP54_THREAD_SCHED="parallel",
                   DSP54_THREAD_WINDOW="64")
    command = [str(binary), FIRMWARE, str(STEPS)]
    try:
        with capture_log.open("w", encoding="utf-8") as log:
            result = subprocess.run(
                command,
                cwd=ROOT,
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                check=False,
            )
    except OSError as exc:
        print(f"HARNESS ERROR: could not run native boot trace: {exc}", file=sys.stderr)
        return 2

    try:
        trace = read_trace(capture_log)
    except ValueError as exc:
        print(f"FAIL: {exc}", file=sys.stderr)
        return 1
    errors, summary = check_trace(trace, events)
    if result.returncode != 0:
        errors.insert(0, f"native emulator exited with status {result.returncode}")
    if errors:
        for error in errors:
            print(f"FAIL: {error}", file=sys.stderr)
        print(f"Failure trace retained at {capture_log}", file=sys.stderr)
        return 1

    try:
        capture_log.unlink()
    except OSError as exc:
        print(f"FAIL: checks passed but could not remove passing trace {capture_log}: {exc}", file=sys.stderr)
        return 1
    print(
        "PASS: keyed 5110 firmware service transition "
        f"at PC 0x{SERVICE_PC}, step {summary['service_step']}; "
        f"replay={summary['replay_events']}, budget=80M, resets=0, audits=0/0/0"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
