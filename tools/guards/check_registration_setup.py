#!/usr/bin/env python3
"""Check organic 5110 setup and 3310 ROM6 registration boundaries.

The 5110 contract observes its firmware-owned transitions. The 3310 contract
observes the ordered ROM6 MDI registration exchange directly. Neither changes
guest state or infers registration from the LCD alone.
"""

from __future__ import annotations

import argparse
import hashlib
import re
import sys
from pathlib import Path


EXPECTED_LCD_MD5 = "a29602151818e644989129665d31aa73"
EXPECTED_STATE_PC = 0x0022205A
EXPECTED_SERVICE_PC = 0x0021FFA0
# NSE-1 v5.30 with factory settings, BLS-2 and the empty connector.
# RAMWATCH with 5 ms serial writes, CCONT ready at PWRONX and the
# PLUSSA P09 receive clock. P04 now clocks the queued divider pair
# for neighbour measurements. The service write moves 16 instructions
# later than with direct writes. The BTS completes at 73,689,518.
EXPECTED_SERVICE_STEP = 69_566_279
EXPECTED_STEPS = 75_000_000
EXPECTED_3310_STEPS = 100_000_000

BUDGET_RE = re.compile(r"^\s*budget\s*:\s*(?P<steps>[0-9]+)\s+insns\s*$")
RESET_RE = re.compile(r"^\[reset\]\s+CATCH\s+reason=", re.IGNORECASE)
POKE_RE = re.compile(r"^POKE(?:2)?\s*:", re.IGNORECASE)
M2D_OP1A_RE = re.compile(
    r"^\[mdi\]\s+(?:mcu|cosim)\s+m2d\s+snd\s+"
    r"op=1A\b.*?\bstep=(?P<step>[0-9]+)\b.*?"
    r"\bdata=(?P<data>[0-9A-Fa-f]+)\b",
    re.IGNORECASE,
)
M2D_OP1A_ANY_RE = re.compile(
    r"^\[mdi\]\s+(?:mcu|cosim)\s+m2d\s+snd\s+op=1A\b", re.IGNORECASE
)
RAMW_ANY_RE = re.compile(
    r"^\[ramw\]\s+\[(?P<addr>00109B7D|00109B87)\]", re.IGNORECASE
)
RAMW_RE = re.compile(
    r"^\[ramw\]\s+\[(?P<addr>[0-9A-Fa-f]{8})\]\s+"
    r"(?P<old>[0-9A-Fa-f]{2})\s+->\s+(?P<new>[0-9A-Fa-f]{2})\b.*?"
    r"\bPC=(?P<pc>[0-9A-Fa-f]+)\b.*?\(step\s+(?P<step>[0-9]+)\)",
    re.IGNORECASE,
)

MDI_3310_RE = re.compile(
    r"^\[mdi\]\s+cosim\s+(?P<direction>m2d|d2m)\s+"
    r"(?P<operation>snd|rcv)\s+op=(?P<op>[0-9A-Fa-f]{2})\s+"
    r"len=(?P<len>[0-9]+)\b.*?\bstep=(?P<step>[0-9]+)\b",
    re.IGNORECASE,
)
STOP_BUDGET_RE = re.compile(r"^=== stopped: budget reached ===$", re.IGNORECASE)
STOP_RE = re.compile(r"^=== stopped:", re.IGNORECASE)
POSTMORTEM_RE = re.compile(r"\bpost[- ]?mortem\b", re.IGNORECASE)
AUDIT_RE = re.compile(
    r"\[dsp54\]\s+(?P<name>PRIVATE-OBS-AUDIT|PRIVATE-MUTATION-AUDIT|HOST-OBS-AUDIT)\s+"
    r"count=(?P<count>[0-9]+)\s+allowed=(?P<allowed>[0-9]+)\s*$",
    re.IGNORECASE,
)
RECOVERY_ON_RE = re.compile(r"\bHARNESS:\s*recovery\s+ON\b", re.IGNORECASE)

_3310_REQUIRED_ENV = {
    "PATH", "LC_ALL", "TZ", "TMPDIR",
    "DSP54_COSIM", "DSP54_LOG", "DSP54_IMAGE",
    "DSP54_PRIVATE_OBS", "DSP54_PRIVATE_OBS_AUDIT",
    "DSP54_PRIVATE_MUTATION_AUDIT", "DSP54_HOST_OBS",
    "DSP54_HOST_OBS_AUDIT", "RAMWATCH", "RAMWATCHLEN", "MDILOG",
}


def check_3310_trace(trace: Path, env_manifest: Path, steps: int) -> int:
    """Check the natural 3310 ROM6 MDI registration exchange."""
    try:
        env_lines = env_manifest.read_text(encoding="utf-8", errors="replace").splitlines()
        trace_file = trace.open(encoding="utf-8", errors="replace")
    except OSError as exc:
        print(f"FAIL: cannot read 3310 guard input: {exc}", file=sys.stderr)
        return 2

    errors: list[str] = []
    env: dict[str, str] = {}
    for line in env_lines:
        if not line or "=" not in line:
            errors.append(f"malformed clean environment record: {line!r}")
            continue
        name, value = line.split("=", 1)
        if name in env:
            errors.append(f"duplicate clean environment variable: {name}")
        env[name] = value
    if set(env) != _3310_REQUIRED_ENV:
        missing = sorted(_3310_REQUIRED_ENV - set(env))
        extra = sorted(set(env) - _3310_REQUIRED_ENV)
        if missing:
            errors.append(f"clean environment missing: {','.join(missing)}")
        if extra:
            errors.append(f"clean environment has unexpected variables: {','.join(extra)}")
    if env.get("DSP54_COSIM") != "1":
        errors.append("clean environment must select DSP54_COSIM=1")
    if env.get("RAMWATCH", "").lower() != "0x11fd09" or env.get("RAMWATCHLEN") != "1":
        errors.append("clean environment must watch exactly 0x11FD09 for one byte")
    for name in ("TMPDIR", "DSP54_IMAGE"):
        if not env.get(name, "").startswith("/"):
            errors.append(f"{name} must be an absolute path")

    first_scan: tuple[int, int] | None = None
    first_list: tuple[int, int] | None = None
    requests: list[tuple[int, int]] = []
    replies: list[tuple[int, int]] = []
    successes: list[tuple[int, int]] = []
    audits: dict[str, list[tuple[int, int]]] = {}
    budgets: list[int] = []
    budget_stops = 0
    with trace_file:
        for line_number, line in enumerate(trace_file, 1):
            # Only the MCU harness's explicit reset catch is a firmware reset.
            # The DSP's ordinary RELEASED/HELD/WARM BOOT messages contain the
            # word "reset" but are part of ROM6 startup and must remain admissible.
            if RESET_RE.match(line):
                errors.append("caught firmware reset")
            if POKE_RE.match(line):
                errors.append("diagnostic POKE marker present")
            if RECOVERY_ON_RE.search(line):
                errors.append("reset recovery was enabled")
            budget = BUDGET_RE.match(line)
            if budget:
                budgets.append(int(budget["steps"]))
            if STOP_BUDGET_RE.match(line):
                budget_stops += 1
            if STOP_RE.match(line) and not STOP_BUDGET_RE.match(line):
                errors.append(f"trace stopped before budget at line {line_number}: {line.rstrip()}")
            if POSTMORTEM_RE.search(line):
                errors.append(f"postmortem present at trace line {line_number}")
            if re.search(r"\b(?:fatal|assert|fault|halt(?:ed)?)\b", line, re.IGNORECASE):
                errors.append(f"halt/fault/assert marker at trace line {line_number}")
            audit = AUDIT_RE.search(line)
            if audit:
                audits.setdefault(audit["name"].upper(), []).append(
                    (int(audit["count"]), int(audit["allowed"]))
                )
            match = MDI_3310_RE.match(line)
            if match:
                event = (line_number, int(match["step"]))
                direction = match["direction"].lower()
                operation = int(match["op"], 16)
                length = int(match["len"])
                # The stored-network search can issue 56h before any power
                # report. Check the first ranked list after 8Bh. This clean
                # fixture transmits on ARFCN 1 alone. A good SCH on the
                # first try can hide a long queue of vacant carriers.
                if direction == "d2m" and operation == 0x8B and length == 162:
                    if first_scan is None:
                        first_scan = event
                elif (direction == "m2d" and operation == 0x56
                      and first_scan is not None and first_list is None):
                    first_list = event
                    data = re.search(r"\bdata=([0-9A-Fa-f]+)\b", line)
                    if length != 160 or not data or data[1].upper() != "0001" + "FFFF" * 79:
                        errors.append(f"line {line_number}: ranked op=56 must contain only ARFCN 1")
                elif direction == "d2m" and operation == 0x80 and length == 14:
                    requests.append(event)
                elif direction == "m2d" and operation == 0x02:
                    replies.append(event)
                elif direction == "d2m" and operation == 0x80 and length == 33:
                    successes.append(event)

    if budgets != [steps]:
        errors.append(f"trace budget is {budgets or 'missing'}; expected [{steps}]")
    if budget_stops != 1:
        errors.append(f"budget-reached stop marker count is {budget_stops}; expected 1")
    if steps <= 0:
        errors.append(f"invalid requested budget {steps}; it must be positive")

    private_audit = audits.get("PRIVATE-OBS-AUDIT", [])
    if len(private_audit) != 1 or private_audit[0][0] != private_audit[0][1]:
        errors.append(
            f"PRIVATE-OBS-AUDIT audit is {private_audit or 'missing'}; "
            "expected one fully accounted observation record"
        )
    for name in ("PRIVATE-MUTATION-AUDIT", "HOST-OBS-AUDIT"):
        if audits.get(name) != [(0, 0)]:
            errors.append(f"{name} audit is {audits.get(name, 'missing')}; expected [(0, 0)]")

    chain = None
    for request in requests:
        reply = next((item for item in replies
                      if item[0] > request[0] and item[1] > request[1]), None)
        if reply is None:
            continue
        success = next((item for item in successes
                        if item[0] > reply[0] and item[1] > reply[1]), None)
        if success is not None:
            chain = request, reply, success
            break
    if first_scan is None or first_list is None:
        errors.append("missing op=8B power report followed by ranked op=56")
    elif first_scan[1] >= first_list[1] or (
        chain is not None and (first_list[0] >= chain[0][0] or first_list[1] >= chain[0][1])
    ):
        errors.append("expected op=8B, ranked op=56, then op=80/14 in step order")
    if chain is None:
        if not requests:
            errors.append("missing D2M op=80 len=14 registration request")
        if not replies:
            errors.append("missing MCU-to-DSP op=02 reply")
        if not successes:
            errors.append("missing D2M op=80 len=33 registration success")
        if requests and replies and successes:
            errors.append("registration order/steps must be op80/14, then op02, then op80/33")

    if errors:
        print(f"FAIL {trace}")
        for error in errors:
            print(f"- {error}")
        return 1
    print(f"PASS {trace}")
    assert chain is not None
    print(f"budget={steps} op80_request_step={chain[0][1]} op02_step={chain[1][1]} op80_success_step={chain[2][1]}")
    print("invariants=single-carrier-search,ordered-MDI-registration,no-reset,no-postmortem,no-halt,budget-reached")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path, help="combined boot_trace output")
    parser.add_argument(
        "--model", choices=("5110", "3310"), default="5110",
        help="registration contract to check (default: 5110)",
    )
    parser.add_argument(
        "--env-manifest", type=Path,
        help="clean env manifest required by the 3310 native contract",
    )
    parser.add_argument(
        "--lcd",
        type=Path,
        default=Path("build/lcd.pgm"),
        help="LCD PGM produced by the same run (default: build/lcd.pgm)",
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=None,
        help="exact trace budget required in the header (default: model-specific)",
    )
    args = parser.parse_args()
    if args.steps is None:
        args.steps = EXPECTED_3310_STEPS if args.model == "3310" else EXPECTED_STEPS

    if args.model == "3310":
        if args.env_manifest is None:
            print("FAIL: --model 3310 requires --env-manifest", file=sys.stderr)
            return 2
        return check_3310_trace(args.trace, args.env_manifest, args.steps)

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
    budgets: list[tuple[int, int]] = []
    resets: list[int] = []
    pokes: list[int] = []
    op1a: list[tuple[int, int, str]] = []
    malformed_op1a: list[int] = []
    state_edges: list[tuple[int, int, int]] = []
    service_edges: list[tuple[int, int, int]] = []
    service_transitions: list[tuple[int, int, int, int]] = []
    malformed_ramw: list[int] = []

    for line_number, line in enumerate(lines, 1):
        match = BUDGET_RE.match(line)
        if match:
            budgets.append((line_number, int(match["steps"])))
        if RESET_RE.match(line):
            resets.append(line_number)
        if POKE_RE.match(line):
            pokes.append(line_number)
        match = M2D_OP1A_RE.match(line)
        if match:
            op1a.append(
                (
                    line_number,
                    int(match["step"]),
                    match["data"].upper(),
                )
            )
        elif M2D_OP1A_ANY_RE.match(line):
            malformed_op1a.append(line_number)
        if RAMW_ANY_RE.match(line):
            ramw = RAMW_RE.match(line)
            if ramw is None:
                malformed_ramw.append(line_number)
            else:
                addr = int(ramw["addr"], 16)
                old = int(ramw["old"], 16)
                new = int(ramw["new"], 16)
                step = int(ramw["step"])
                pc = int(ramw["pc"], 16)
                if addr == 0x109B87 and old == 0x28 and new == 0x2D:
                    state_edges.append((line_number, step, pc))
                if addr == 0x109B7D:
                    service_transitions.append((line_number, step, old, new))
                    if old == 0x02 and new == 0x80:
                        service_edges.append((line_number, step, pc))

    if args.steps <= 0:
        errors.append(f"invalid requested budget {args.steps}; it must be positive")
    if not budgets:
        errors.append("missing boot_trace budget marker")
    elif len({steps for _line, steps in budgets}) != 1:
        errors.append("trace contains conflicting budget markers")
    elif budgets[0][1] != args.steps:
        errors.append(
            f"trace budget is {budgets[0][1]} steps; expected {args.steps}"
        )

    if resets:
        errors.append(f"caught firmware reset at trace line {resets[0]}")
    if pokes:
        errors.append(f"diagnostic POKE marker at trace line {pokes[0]}")
    if malformed_ramw:
        errors.append(
            "malformed RAMWATCH transition for a registration byte at trace "
            f"line {malformed_ramw[0]}"
        )
    if malformed_op1a:
        errors.append(
            "malformed MCU M2D op=1A record at trace "
            f"line {malformed_op1a[0]}"
        )

    matching_op1a = [entry for entry in op1a if entry[2].startswith("001198")]
    if not matching_op1a:
        errors.append("missing canonical M2D op=1A payload prefix 001198")
    if not state_edges:
        errors.append("missing organic [00109B87] 28 -> 2D transition")
    elif len(state_edges) != 1:
        errors.append(
            "conflicting/multiple organic [00109B87] 28 -> 2D transitions "
            f"({len(state_edges)} found)"
        )
    if not service_edges:
        errors.append("missing organic [00109B7D] 02 -> 80 service transition")
    elif len(service_edges) != 1:
        errors.append(
            "conflicting/multiple organic [00109B7D] 02 -> 80 service "
            f"transitions ({len(service_edges)} found)"
        )

    selected_op1a = matching_op1a[0] if matching_op1a else None
    selected_state = state_edges[0] if len(state_edges) == 1 else None
    selected_service = service_edges[0] if len(service_edges) == 1 else None
    if selected_state is not None:
        state_line, state_step, _state_pc = selected_state
        eligible_op1a = [
            entry
            for entry in matching_op1a
            if entry[0] < state_line and entry[1] < state_step
        ]
        if not eligible_op1a:
            errors.append(
                "missing op=1A/001198 record before [00109B87] 28 -> 2D"
            )
        else:
            selected_op1a = eligible_op1a[0]
    if selected_op1a is not None and selected_state is not None:
        op_line, op_step, _data = selected_op1a
        state_line, state_step, state_pc = selected_state
        if not (op_line < state_line and op_step < state_step):
            errors.append(
                "setup order is wrong: op=1A/001198 must precede "
                "[00109B87] 28 -> 2D"
            )
        if state_pc != EXPECTED_STATE_PC:
            errors.append(
                f"28 -> 2D transition at unexpected PC {state_pc:08X}; "
                f"expected {EXPECTED_STATE_PC:08X}"
            )
    if selected_service is not None:
        service_line, service_step, service_pc = selected_service
        if service_pc != EXPECTED_SERVICE_PC:
            errors.append(
                f"02 -> 80 service transition at unexpected PC {service_pc:08X}; "
                f"expected {EXPECTED_SERVICE_PC:08X}"
            )
        if service_step != EXPECTED_SERVICE_STEP:
            errors.append(
                f"02 -> 80 service transition at unexpected step {service_step}; "
                f"expected {EXPECTED_SERVICE_STEP}"
            )
        if selected_state is not None:
            state_line, state_step, _state_pc = selected_state
            if not (state_line < service_line and state_step < service_step):
                errors.append(
                    "registration order is wrong: [109B87] 28 -> 2D must "
                    "precede [109B7D] 02 -> 80"
                )
        later_service_loss = [
            (line, step, old, new)
            for line, step, old, new in service_transitions
            if (step > service_step or line > service_line) and old == 0x80 and new != 0x80
        ]
        if later_service_loss:
            line, step, old, new = later_service_loss[0]
            errors.append(
                f"service latch left 0x80 at trace line {line} "
                f"(step {step}: {old:02X} -> {new:02X})"
            )

    if not any(re.match(r"^REG-BTS stage=COMPLETE .* arfcn=1 step=", line) for line in lines):
        errors.append("missing BTS registration completion on ARFCN 1")
    if not any(re.match(rf"^REG-RESULT final verdict=REGISTERED step={args.steps} "
                        r"reset_count=0 .* handset_stable=1(?: |$)", line) for line in lines):
        errors.append("registration did not hold through the requested budget")

    if lcd_md5 != EXPECTED_LCD_MD5:
        errors.append(
            f"LCD md5 is {lcd_md5}; expected stable factory standby hash "
            f"{EXPECTED_LCD_MD5}"
        )

    if errors:
        print(f"FAIL {args.trace}")
        for error in errors:
            print(f"- {error}")
        return 1

    _op_line, op_step, op_data = selected_op1a  # type: ignore[misc]
    state_line, state_step, state_pc = selected_state  # type: ignore[misc]
    _service_line, service_step, service_pc = selected_service  # type: ignore[misc]
    print(f"PASS {args.trace}")
    print(f"budget={args.steps} lcd_md5={lcd_md5}")
    print(
        f"op1a_step={op_step} data_prefix={op_data[:12]} "
        f"state_edge_step={state_step} state_pc={state_pc:08X} "
        f"service_edge_step={service_step} service_pc={service_pc:08X}"
    )
    print("order=m2d-op1A-001198-before-109B87-28-to-2D-before-109B7D-02-to-80")
    print("invariants=no-reset,no-POKE,organic-registration,service-latch-stays-80")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
